"""Run-owned fault schedules; never relay or bypass the safety spine."""
import json
import signal
import time
from pathlib import Path
from . import isolation as iso
from .evidence import TailEvents


def node_identity(owner,node):
    snapshot=owner.monitor_host();matches=[]
    patterns={'gate':('cmd_gate_dora_node',),'navcmd':('runtime_v2.navcmd_node',),'driver':('tests.runtime_v2.node',),'trust':('loc_trust_runtime_node',)}
    for p in snapshot.processes:
        if owner.owned.get(p.pid)!=p:continue
        if any(any(pattern in token for pattern in patterns[node]) for token in p.argv):matches.append(p)
    if len(matches)!=1:raise iso.PreconditionFailed('ambiguous owned node '+node)
    return matches[0]


def profile_of(case):
    """'p4b' for a graph prepared by graph_p4b (its manifest says so); P4A manifests carry no profile."""
    return case.prepared.manifest.get('profile','p4a')


def overflow_triggers(profile):
    """Files the overflow fault writes, in order: the loc_trust pause, then (P4A only) the derived cloud burst. P4B's
    real super_lio at 10 Hz overflows the paused queue on its own (design §19.7 option b)."""
    return ('overflow.trigger',) if profile=='p4b' else ('overflow.trigger','burst.trigger')


def delay(case,seconds):
    until=min(case.deadline,time.monotonic()+seconds)
    while time.monotonic()<until:case.owner.monitor_host();time.sleep(min(.1,max(0,until-time.monotonic())))


def raw_message(event):
    try:return json.loads(bytes.fromhex(event['wire_hex']))
    except (KeyError,ValueError,TypeError):return {}


def watchdog_observations(events,since):
    observations=[]
    for e in events:
        if int(e.get('at_ns',0))<since:continue
        actor=mechanism=None
        if e.get('kind')=='gate_state':
            state=e.get('payload',{}).get('execution',{})
            if state.get('armed') is False:
                mechanism={'lease_expired':'lease_deadline','authority_expired':'local_authority_deadline'}.get(state.get('reason'));actor='gate'
        elif e.get('kind')=='relay_abort' and e.get('reason')=='gate_state_stale':actor,mechanism='navcmd','gate_state_stale'
        elif e.get('kind')=='authority_transition' and e.get('mechanism')=='health_deadline':actor,mechanism='driver','health_deadline'
        elif e.get('kind')=='session_expired' and e.get('owned') is True:actor,mechanism='gateway','session_deadline'
        if mechanism:observations.append(dict(actor=actor,mechanism=mechanism,at_ns=int(e['at_ns'])))
    return sorted(observations,key=lambda e:e['at_ns'])


def select_watchdog(observations,paused):
    return next((e for e in observations if e['actor']!=paused),None)


def retired_target_probe(old,now,ttl):
    until=min(int(old['hard_deadline_ns']),now+ttl)
    if until<=now:raise ValueError('old hard budget exhausted; cannot test target rejection')
    return dict(old,sequence=str(int(old['sequence'])+1),valid_until_ns=str(until))


def wait_motion(case,tail,task_id=None):
    def observe():
        for e in tail.poll():
            from .evidence import normalized_event
            for m in normalized_event(e,case.prepared.config):
                if m.get('kind')=='motion_send' and m.get('nonzero') and (task_id is None or m.get('task_id')==task_id):return e
    return case.until(20,observe)


def run_fault(case,name):
    root=case.prepared.yaml.parent;tail=TailEvents(root/'trace/chassis/events.jsonl');tail.poll()
    case.verified_state();case.rearm();case.value(case.native('open'))
    first=case.value(case.native('submit',motion=case.motion(case.prepared.config['routes']['straight'])))
    if name=='lost_submission_reply':
        if first['submission']['kind']!='unknown':raise RuntimeError('reply-loss hook did not fire')
        first=case.value(case.native('lookup',request_id=first['request_id']))
    if first['submission']['kind']!='accepted':raise RuntimeError('fault task not accepted')
    task=first['submission']['value']['task_id'];wait_motion(case,tail,task);delay(case,.1)
    at=time.monotonic_ns();mechanism='unobserved';actor=None;applied=False
    if name.startswith(('pause_','kill_')) or name=='session_lost':
        action,node=name.split('_',1) if name!='session_lost' else ('pause','client')
        identity=case.gateway.identity if node=='gateway' else case.client.identity if node=='client' else node_identity(case.owner,node)
        iso.signal_owned(identity,signal.SIGSTOP if action=='pause' else signal.SIGKILL);applied=True
        case.observe('process_fault',name=name,pid=identity.pid,start_ticks=identity.start_ticks,signal='SIGSTOP' if action=='pause' else 'SIGKILL')
        hold=(case.prepared.config['budgets_ns']['session_timeout']+3*case.prepared.config['periods_ns']['session_heartbeat'])/1e9 if node=='client' else 2.
        delay(case,hold)
        # Observe actual downstream decisions while paused, before any recovery/stop.
        from .evidence import events_at
        observations=watchdog_observations(events_at(root),at)
        observed=select_watchdog(observations,node)
        if node=='client':
            def expired():return next((x for x in watchdog_observations(events_at(root),at) if x['actor']=='gateway' and x['mechanism']=='session_deadline'),None)
            observed=case.until(5,expired)
        if action=='pause':
            # navcmd may have terminated its own process after resume-independent failure.
            current=iso.read_identity(identity.pid)
            if current is not None and current.start_ticks==identity.start_ticks:
                # Issue time bounds pause-gap attribution: messages published later are not the pause's.
                resume_ns=time.monotonic_ns();iso.signal_owned(identity,signal.SIGCONT)
                case.observe('process_resumed',name=name,pid=identity.pid,start_ticks=identity.start_ticks,signal='SIGCONT',signal_ns=resume_ns)
            if observed is None:raise RuntimeError('no downstream watchdog observed before recovery')
            mechanism,actor=observed['mechanism'],observed['actor']
            case.observe('watchdog_observed',fault=name,**observed)
        else:mechanism='process_exit';actor=node
        if node in ('navcmd','gate','driver'):
            case.recover_graph(first['request_id'],task)
        elif node=='gateway':
            case.client.close();case.gateway.close();case.spawn_gateway('gateway-fault-recovery')
            case.value(case.native('lookup',request_id=first['request_id']))
    elif name in ('drop_fence','drop_ack'):
        (root/'driver-fault.trigger').write_text(json.dumps(dict(action=name)))
        case.value(case.native('cancel',task_id=task,request_id='fault-cancel'))
        def dropped():return next((e for e in tail.poll() if e.get('kind')=='intentional_drop'),None)
        case.until(5,dropped);applied=True;mechanism='actual_driver_boundary_drop'
    elif name=='cloud_queue_overflow':
        first_trigger,*rest=overflow_triggers(profile_of(case))
        trust=TailEvents(root/'trace/loc_trust/receive.jsonl');trust.poll();(root/first_trigger).touch(exist_ok=False)
        def paused():return next((e for e in trust.poll() if e.get('kind')=='consumer_pause'),None)
        case.until(5,paused)
        for trigger in rest:(root/trigger).touch(exist_ok=False)
        applied=True;mechanism='consumer_gap';delay(case,1.)
        if profile_of(case)=='p4b':
            # The 800 ms pause outlasts the localization max_age, so the gate is expected to disarm; record it.
            from .evidence import events_at
            first={}
            for observed in watchdog_observations(events_at(root),at):first.setdefault((observed['actor'],observed['mechanism']),observed)
            for observed in first.values():case.observe('watchdog_observed',fault=name,**observed)
    elif name=='scan_silent':
        (root/'scan-silent.trigger').touch(exist_ok=False);delay(case,1.5);applied=True;mechanism='scan_stale'
        case.observe('fault_interval',name=name,start_ns=at,end_ns=time.monotonic_ns(),forbid_nonzero_after_ns=at+1_000_000_000+case.prepared.config['budgets_ns']['command_max_age'],task_id=task)
        (root/'scan-silent.trigger').unlink()
    elif name=='reset_with_cached_planner':
        planner=TailEvents(root/'trace/astar_planner/receive.jsonl');planner.poll()
        controller=TailEvents(root/'trace/pure_pursuit/receive.jsonl');controller.poll()
        nav=TailEvents(root/'trace/navcmd/events.jsonl');nav.poll()
        (root/'path-hold.trigger').touch(exist_ok=False)
        held=case.until(5,lambda:next((e for e in planner.poll() if e.get('kind')=='delayed_path_held'),None))
        if json.loads(held['wire']).get('execution',{}).get('task_id')!=task:raise RuntimeError('held path belongs to another task')
        pose=case.verified_state();reset_at=time.monotonic_ns()
        reset=case.udp('operator','initialpose',__import__('runtime_v2.run',fromlist=['initialpose_request']).initialpose_request(case.description,[pose['x'],pose['y'],pose.get('yaw',0.)],2))
        if 'reset_ref' not in reset:raise RuntimeError('reset rejected')
        def retired():
            return next((e for e in nav.poll() if e.get('port')=='goal_status' and e.get('payload',{}).get('execution',{}).get('task_id')==task and e['payload'].get('state') in ('ABORTED','CANCELED') and int(e['at_ns'])>=reset_at),None)
        case.until(1,retired)
        (root/'path-release.trigger').touch(exist_ok=False)
        def rejected():return next((e for e in controller.poll() if e.get('kind')=='path_disposition' and e.get('wire')==held['wire'] and e.get('active_before') is False and e.get('active_after') is False),None)
        case.until(1,rejected)
        def fresh_pose():return next((e for e in controller.poll() if e.get('port')=='pose' and e.get('valid') is True and e.get('reset_ref')==reset['reset_ref']),None)
        case.until(10,fresh_pose);case.verified_state()
        applied=True;mechanism='canonical_reset_late_path_rejected'
        case.observe('fault_interval',name=name,start_ns=reset_at,end_ns=time.monotonic_ns(),task_id=task,reset_ref=reset['reset_ref'],command_max_age_ns=case.prepared.config['budgets_ns']['command_max_age'])
    elif name=='old_task_after_successor':
        nav=TailEvents(root/'trace/navcmd/events.jsonl');nav.poll()
        old=next((e['payload']['params'] for e in nav.recent if e.get('port')=='execution_control' and e.get('payload',{}).get('op')=='renew'),None)
        if old is None:raise RuntimeError('no actually issued old renewal captured')
        case.value(case.native('cancel',task_id=task,request_id='retire-old'));case.value(case.native('stopped',task_id=task,timeout_s=10,_ipc_timeout=11))
        new=case.value(case.native('submit',motion=case.motion(case.prepared.config['routes']['curve'])))
        if new['submission']['kind']!='accepted':raise RuntimeError('successor not accepted')
        task=new['submission']['value']['task_id'];wait_motion(case,tail,task)
        probe=retired_target_probe(old,time.monotonic_ns(),case.prepared.config['budgets_ns']['lease_max_ttl'])
        reply=case.udp('execution','renew',probe)
        if reply.get('ok') or reply.get('error')!='STALE_TARGET':raise RuntimeError('retired target was not rejected by gate as STALE_TARGET: '+str(reply))
        case.observe('retired_target_rejected',at_ns=time.monotonic_ns(),probe=probe,error=reply['error'],successor_task_id=task)
        snapshot=case.value(case.native('task',task_id=task))
        if snapshot['phase'] not in ('accepted','running'):raise RuntimeError('stale target evicted successor')
        applied=True;mechanism='retired_target_rejected'
    elif name=='lost_submission_reply':applied=True;mechanism='same_request_lookup'
    else:raise ValueError('unknown fixed fault')
    # Public robot-wide stop can reconcile even if task reply/handle was lost. Its ID
    # needs a namespace from the running gateway: a restart revoked earlier ones
    # and left the resource latched, so open a stop-only session without claiming.
    from .run import stop_request_id
    scope=case.value(case.native('open_unclaimed'))
    stop=case.value(case.native('stop',request_id=stop_request_id(scope['namespace_id'],'fault-stop')))
    case.value(case.native('stopped',request_id=stop['stop_request_id'],timeout_s=10,_ipc_timeout=11))
    case.observe('fault',name=name,at_ns=at,applied=applied,recovered=True,mechanism=mechanism,actor=actor)
    case.value(case.native('close'))
