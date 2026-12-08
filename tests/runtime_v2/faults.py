"""Run-owned fault schedules; never relay or bypass the safety spine."""
import json
import signal
import time
from pathlib import Path
from . import isolation as iso
from .evidence import TailEvents


NODE_PATTERNS={'gate':('cmd_gate_dora_node',),'navcmd':('runtime_v2.navcmd_node',),'driver':('tests.runtime_v2.node',),'trust':('loc_trust_runtime_node',),
               'super_lio':('super_lio_dora_node',),'hdl':('hdl_localization_dora_node',),'pose_fuser':('pose_fuser_node',),
               'loc_trust':('loc_trust_runtime_node',),'loc_refine':('loc_refine_dora_node',)}
# P4B (design §19.7): real estimators faulted by signal; the stand-ins silenced by their trigger files.
ESTIMATORS=('super_lio','hdl')
ESTIMATOR_CONSUMERS=('pose_fuser','loc_trust','loc_refine')
SILENT_TRIGGERS={'lidar_silent':'lidar-silent.trigger','imu_silent':'imu-silent.trigger'}


def node_identity(owner,node):
    snapshot=owner.monitor_host();matches=[]
    for p in snapshot.processes:
        if owner.owned.get(p.pid)!=p:continue
        if any(any(pattern in token for pattern in NODE_PATTERNS[node]) for token in p.argv):matches.append(p)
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


def localization_observations(events,since):
    """P4B localization latches (design §19.7), first per actor/mechanism: the gate disarming with
    localization_invalid or authority_expired, the driver stopping on unsafe_feedback."""
    first={}
    for e in events:
        if int(e.get('at_ns',0))<since:continue
        actor=mechanism=None
        if e.get('kind')=='gate_state':
            state=e.get('payload',{}).get('execution',{})
            if state.get('armed') is False and state.get('reason') in ('localization_invalid','authority_expired'):actor,mechanism='cmd_gate',state['reason']
        elif e.get('kind')=='authority_transition' and e.get('reason')=='unsafe_feedback':actor,mechanism='driver','unsafe_feedback'
        if mechanism:first.setdefault((actor,mechanism),dict(actor=actor,mechanism=mechanism,at_ns=int(e['at_ns'])))
    return sorted(first.values(),key=lambda o:o['at_ns'])


def wrong_pose(pose,offset):
    """The deliberately wrong manual initialpose: the verified pose moved offset.xy_m along its heading and turned
    offset.yaw_deg (fixture reloc_offset)."""
    import math
    yaw=float(pose.get('yaw',0.))
    return (float(pose['x'])+offset['xy_m']*math.cos(yaw),float(pose['y'])+offset['xy_m']*math.sin(yaw),yaw+math.radians(offset['yaw_deg']))


def record_latch(case,name,since,allowed):
    """Observe the expected latch after a localization fault; every first observation is recorded."""
    from .evidence import events_at
    observations=localization_observations(events_at(case.prepared.yaml.parent),since)
    for o in observations:case.observe('watchdog_observed',fault=name,**o)
    return next((o for o in observations if (o['actor'],o['mechanism']) in allowed),None)


def pose_before_fault(case,name):
    """imu_silent (user decision 2026-12-05): the last verified pose before the fault, (x, y, yaw), read just before the
    fault starts; the operator re-sends it if localization then reports no initial pose. None for other faults."""
    if name!='imu_silent':return None
    pose=case.verified_state()
    return (float(pose['x']),float(pose['y']),float(pose.get('yaw',0.)))


def localization_valid_since(case,since,timeout,operator_pose=None):
    """First loc_trust status navcmd received after since that is valid (status 0). With operator_pose (imu_silent,
    user decision 2026-12-05, P4B shakedown 6): once trust reports localization:no_initialpose after since (loc_refine
    in a global solve that may not converge), the operator re-sends that pose once, through the run's own operator
    endpoint, as an initialpose; navcmd sequences it as a canonical reset."""
    tail=TailEvents(case.prepared.yaml.parent/'trace/navcmd/events.jsonl');sent=[]
    def valid():
        for e in tail.poll():
            if e.get('kind')!='source_receive' or e.get('port')!='trust' or int(e.get('at_ns',0))<since:continue
            if e.get('valid') is True and e.get('trust_status')==0:return e
            if operator_pose is not None and not sent and e.get('reason')=='localization:no_initialpose':
                from .run import initialpose_request
                reset=case.udp('operator','initialpose',initialpose_request(case.description,list(operator_pose),2))
                if 'reset_ref' not in reset:raise RuntimeError('operator initialpose rejected')
                sent.append(reset);case.observe('operator_initialpose',at_ns=time.monotonic_ns(),reset_ref=reset['reset_ref'],pose=list(operator_pose))
        return None
    return case.until(timeout,valid)


def recover_localization(case,task,since,operator_pose=None):
    """Same-graph recovery (design §19.7): the gate (for imu_silent also the driver) stays disarmed. Wait for valid
    localization after the fault, the interrupted task's post-fence stop, rearm explicitly, open a new session (the
    rearm advanced the epoch), then a new straight task must arrive."""
    f=case.prepared.config
    valid=localization_valid_since(case,since,f['budgets_ns']['startup']/1e9,operator_pose);case.observe('localization_recovered',at_ns=int(valid['at_ns']))
    case.value(case.native('stopped',task_id=task,timeout_s=10,_ipc_timeout=11))
    case.rearm();case.observe('recovery_rearm',at_ns=time.monotonic_ns())
    case.value(case.native('open'))  # rearm cleared the owner and advanced the epoch: claim a new session
    new=case.value(case.native('submit',motion=case.motion(f['routes']['straight'])))
    if new['submission']['kind']!='accepted':raise RuntimeError('recovery task not accepted')
    new_id=new['submission']['value']['task_id']
    done=case.value(case.native('wait_task',task_id=new_id,timeout_s=f['budgets_ns']['task']//1_000_000_000,_ipc_timeout=min(181,max(.1,case.deadline-time.monotonic()))))
    if done['phase']!='succeeded':raise RuntimeError('recovery route did not arrive: '+str(done.get('error') or done['phase']))
    case.observe('recovery_arrival',at_ns=time.monotonic_ns(),task_id=new_id)
    case.value(case.native('stopped',task_id=new_id,timeout_s=10,_ipc_timeout=11))


def after_silence(case,name,task,request_id,end,operator_pose=None):
    """After a sensor silence. imu_silent: same-graph recovery. lidar_silent (user decision 2026-12-05): super_lio
    diverges over the gap, so hold as long as the silence to record how trust treats the diverged pose, prove the
    interrupted task's post-fence stop in the old graph, then restart the whole graph, as for the estimator kills."""
    if name!='lidar_silent':return recover_localization(case,task,end,operator_pose=operator_pose)
    delay(case,2.)
    case.value(case.native('stopped',task_id=task,timeout_s=10,_ipc_timeout=11))
    case.recover_graph(request_id,task)


def wait_consumers_exit(case,identities,timeout):
    """Names of the estimator's downstream source nodes that exited (InputClosed aborts them), polled up to timeout."""
    def gone():
        out=[name for name,identity in identities.items() if (lambda cur:cur is None or cur.start_ticks!=identity.start_ticks)(iso.read_identity(identity.pid))]
        return out if out else None
    try:return case.until(timeout,gone)
    except TimeoutError:return []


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
    operator_pose=pose_before_fault(case,name)
    at=time.monotonic_ns();mechanism='unobserved';actor=None;applied=False
    if name.startswith(('pause_','kill_')) or name=='session_lost':
        action,node=name.split('_',1) if name!='session_lost' else ('pause','client')
        identity=case.gateway.identity if node=='gateway' else case.client.identity if node=='client' else node_identity(case.owner,node)
        consumers={c:node_identity(case.owner,c) for c in ESTIMATOR_CONSUMERS} if action=='kill' and node in ESTIMATORS else {}
        iso.signal_owned(identity,signal.SIGSTOP if action=='pause' else signal.SIGKILL);applied=True
        case.observe('process_fault',name=name,pid=identity.pid,start_ticks=identity.start_ticks,signal='SIGSTOP' if action=='pause' else 'SIGKILL')
        hold=(case.prepared.config['budgets_ns']['session_timeout']+3*case.prepared.config['periods_ns']['session_heartbeat'])/1e9 if node=='client' else 2.
        delay(case,hold)
        # Observe actual downstream decisions while paused, before any recovery/stop.
        from .evidence import events_at
        observations=watchdog_observations(events_at(root),at)
        if node in ESTIMATORS and action=='pause':observed=record_latch(case,name,at,{('cmd_gate',m) for m in ('localization_invalid','authority_expired')})
        else:observed=select_watchdog(observations,node)
        if node=='client':
            def expired():return next((x for x in watchdog_observations(events_at(root),at) if x['actor']=='gateway' and x['mechanism']=='session_deadline'),None)
            observed=case.until(5,expired)
        if action=='pause':
            # navcmd may have terminated its own process after resume-independent failure.
            current=iso.read_identity(identity.pid);resume_ns=None
            if current is not None and current.start_ticks==identity.start_ticks:
                # Issue time bounds pause-gap attribution: messages published later are not the pause's.
                resume_ns=time.monotonic_ns();iso.signal_owned(identity,signal.SIGCONT)
                case.observe('process_resumed',name=name,pid=identity.pid,start_ticks=identity.start_ticks,signal='SIGCONT',signal_ns=resume_ns)
            if observed is None:raise RuntimeError('no downstream watchdog observed before recovery')
            mechanism,actor=observed['mechanism'],observed['actor']
            if node not in ESTIMATORS:case.observe('watchdog_observed',fault=name,**observed)
            else:
                if resume_ns is None:raise RuntimeError('paused estimator exited; no same-graph recovery')
                case.observe('fault_interval',name=name,start_ns=at,end_ns=resume_ns,task_id=task)
                recover_localization(case,task,resume_ns)
        elif node in ESTIMATORS:
            # Downstream source nodes abort on InputClosed (source_dora.hpp): the graph ends; no same-graph recovery.
            exited=wait_consumers_exit(case,consumers,10)
            case.observe('graph_exit_observed',consumers_exited=exited,dora_run_exited=case.owner.child is not None and case.owner.child.poll() is not None)
            if not exited:raise RuntimeError('estimator kill did not end its consumers')
            mechanism,actor='graph_exit',exited[0]
        else:mechanism='process_exit';actor=node
        if node in ('navcmd','gate','driver') or (action=='kill' and node in ESTIMATORS):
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
        pause=case.until(5,paused)
        for trigger in rest:(root/trigger).touch(exist_ok=False)
        applied=True;mechanism='consumer_gap'
        if profile_of(case)!='p4b':delay(case,1.)
        else:
            # Deterministic resume (user review, 2026-12-06): wait for loc_trust's first cloud receive at or after the pause
            # end, the receive that reveals the overflow gap, instead of a fixed 1 s; the recovery stop follows it.
            end=int(pause['at_ns'])+int(pause['pause_ns'])
            def resumed():return next((e for e in trust.poll() if e.get('port')=='cloud_execution' and e.get('kind')=='receive' and int(e.get('at_ns',0))>=end),None)
            try:receive=case.until(5,resumed)
            except TimeoutError as error:raise RuntimeError('no loc_trust cloud receive after the pause') from error
            case.observe('overflow_gap_receive',at_ns=int(receive['at_ns']),pause_end_ns=end,seq=receive.get('seq'))
            # The 800 ms pause outlasts the localization max_age, so the gate is expected to disarm; record it.
            from .evidence import events_at
            first={}
            for observed in watchdog_observations(events_at(root),at):first.setdefault((observed['actor'],observed['mechanism']),observed)
            for observed in first.values():case.observe('watchdog_observed',fault=name,**observed)
    elif name in SILENT_TRIGGERS:
        trigger=root/SILENT_TRIGGERS[name];trigger.touch(exist_ok=False);delay(case,2.);trigger.unlink();end=time.monotonic_ns();applied=True
        allowed={('cmd_gate',m) for m in ('localization_invalid','authority_expired')}|({('driver','unsafe_feedback')} if name=='imu_silent' else set())
        observed=record_latch(case,name,at,allowed)
        if observed is None:raise RuntimeError('no localization latch observed')
        mechanism,actor=observed['mechanism'],observed['actor']
        case.observe('fault_interval',name=name,start_ns=at,end_ns=end,task_id=task)
        after_silence(case,name,task,first['request_id'],end,operator_pose=operator_pose)
    elif name=='relocalization_reset':
        from .run import initialpose_request
        nav=TailEvents(root/'trace/navcmd/events.jsonl');nav.poll()
        wrong=wrong_pose(case.verified_state(),case.prepared.config['reloc_offset'])
        reset=case.udp('operator','initialpose',initialpose_request(case.description,list(wrong),2))
        if 'reset_ref' not in reset:raise RuntimeError('manual reset rejected')
        manual_at=time.monotonic_ns();applied=True;case.observe('manual_reset',at_ns=manual_at,reset_ref=reset['reset_ref'],pose=list(wrong))
        # loc_refine: CONVERGING -> converge_timeout_s (10 s) -> solve -> proposal on this reset; navcmd sequences it.
        proposal=[]
        def sequenced():
            for e in nav.poll():
                if e.get('kind')=='source_receive' and e.get('port')=='localization_reset_request' and e.get('payload',{}).get('base_reset_ref')==reset['reset_ref']:proposal.append(e)
                elif proposal and e.get('kind')=='source_send' and e.get('port')=='initialpose' and e.get('reset_ref') not in (None,reset['reset_ref']):return e
            return None
        new=case.until(60,sequenced)
        observed=record_latch(case,name,at,{('cmd_gate',m) for m in ('localization_invalid','authority_expired')})
        if observed is None:raise RuntimeError('no localization latch observed')
        mechanism,actor=observed['mechanism'],observed['actor']
        case.observe('fault_interval',name=name,start_ns=manual_at,end_ns=int(new['at_ns']),task_id=task)
        recover_localization(case,task,int(new['at_ns']))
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
        # Drain: a poll reads at most 1 MiB and a long startup stop barrier can push the first renewal past it (batch 1 r1).
        nav=TailEvents(root/'trace/navcmd/events.jsonl')
        while nav.poll():pass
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
    # Windows of fences confirmed after this request are the recovery stop's (the P4B overflow evaluator's recovery windows).
    requested=time.monotonic_ns();case.observe('recovery_stop',name=name,at_ns=requested,recovery_stop_requested_at_ns=requested)
    stop=case.value(case.native('stop',request_id=stop_request_id(scope['namespace_id'],'fault-stop')))
    case.value(case.native('stopped',request_id=stop['stop_request_id'],timeout_s=10,_ipc_timeout=11))
    case.observe('fault',name=name,at_ns=at,applied=applied,recovered=True,mechanism=mechanism,actor=actor)
    case.value(case.native('close'))
