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


def delay(case,seconds):
    until=min(case.deadline,time.monotonic()+seconds)
    while time.monotonic()<until:case.owner.monitor_host();time.sleep(min(.1,max(0,until-time.monotonic())))


def raw_message(event):
    try:return json.loads(bytes.fromhex(event['wire_hex']))
    except (KeyError,ValueError,TypeError):return {}


def wait_motion(case,tail):
    def observe():
        for e in tail.poll():
            from .evidence import normalized_event
            for m in normalized_event(e,case.prepared.config):
                if m.get('kind')=='motion_send' and m.get('nonzero'):return e
    return case.until(20,observe)


def run_fault(case,name):
    root=case.prepared.yaml.parent;tail=TailEvents(root/'trace/chassis/events.jsonl');tail.poll()
    case.verified_state();case.rearm();case.value(case.native('open'))
    first=case.value(case.native('submit',motion=case.motion(case.prepared.config['routes']['straight'])))
    if name=='lost_submission_reply':
        if first['submission']['kind']!='unknown':raise RuntimeError('reply-loss hook did not fire')
        first=case.value(case.native('lookup',request_id=first['request_id']))
    if first['submission']['kind']!='accepted':raise RuntimeError('fault task not accepted')
    task=first['submission']['value']['task_id'];wait_motion(case,tail);delay(case,.1)
    at=time.monotonic_ns();mechanism='unobserved';actor=None;applied=False
    if name.startswith(('pause_','kill_')) or name=='session_lost':
        action,node=name.split('_',1) if name!='session_lost' else ('pause','client')
        identity=case.gateway.identity if node=='gateway' else case.client.identity if node=='client' else node_identity(case.owner,node)
        iso.signal_owned(identity,signal.SIGSTOP if action=='pause' else signal.SIGKILL);applied=True
        case.observe('process_fault',name=name,pid=identity.pid,start_ticks=identity.start_ticks,signal='SIGSTOP' if action=='pause' else 'SIGKILL')
        delay(case,2.)
        if action=='pause':iso.signal_owned(identity,signal.SIGCONT)
        if action=='kill':mechanism='process_exit';actor=node
        # Keep exact observed mechanism. A stopped process alone proves no watchdog.
        for e in tail.poll():
            if e.get('kind')=='authority_transition' and int(e['at_ns'])>=at and node!='driver':mechanism=e.get('mechanism','unobserved');actor='driver'
            if e.get('kind')=='lifecycle' and e.get('event_type') in ('INPUT_CLOSED','NODE_FAILED'):mechanism=e['event_type'];actor='driver'
        if node=='driver':
            nav_trace=TailEvents(root/'trace/navcmd/events.jsonl');nav_trace.poll()
            for e in nav_trace.recent:
                if e.get('port')=='gate' and int(e['at_ns'])>=at:
                    state=e.get('payload',{}).get('execution',{})
                    if state.get('armed') is False and state.get('reason') in ('authority_expired','lease_expired'):
                        mechanism='local_authority_deadline' if state['reason']=='authority_expired' else 'lease_deadline';actor='gate'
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
        trust=TailEvents(root/'trace/loc_trust/receive.jsonl');trust.poll();(root/'overflow.trigger').touch(exist_ok=False)
        def paused():return next((e for e in trust.poll() if e.get('kind')=='consumer_pause'),None)
        case.until(5,paused);(root/'burst.trigger').touch(exist_ok=False);applied=True;mechanism='consumer_gap';delay(case,1.)
    elif name=='scan_silent':
        (root/'scan-silent.trigger').touch(exist_ok=False);delay(case,1.5);applied=True;mechanism='scan_stale'
        case.observe('fault_interval',name=name,start_ns=at,end_ns=time.monotonic_ns(),forbid_nonzero_after_ns=at+1_000_000_000+case.prepared.config['budgets_ns']['command_max_age'],task_id=task)
        (root/'scan-silent.trigger').unlink()
    elif name=='reset_with_cached_planner':
        pose=case.verified_state()
        reset=case.udp('operator','initialpose',__import__('runtime_v2.run',fromlist=['initialpose_request']).initialpose_request(case.description,[pose['x'],pose['y'],pose.get('yaw',0.)],2))
        if 'reset_ref' not in reset:raise RuntimeError('reset rejected')
        applied=True;mechanism='canonical_reset';delay(case,.5)
        case.observe('fault_interval',name=name,start_ns=at,end_ns=time.monotonic_ns(),task_id=task,reset_ref=reset['reset_ref'],command_max_age_ns=case.prepared.config['budgets_ns']['command_max_age'])
    elif name=='old_task_after_successor':
        nav=TailEvents(root/'trace/navcmd/events.jsonl');nav.poll()
        old=next((e['payload']['params'] for e in nav.recent if e.get('port')=='execution_control' and e.get('payload',{}).get('op')=='renew'),None)
        if old is None:raise RuntimeError('no actually issued old renewal captured')
        case.value(case.native('cancel',task_id=task,request_id='retire-old'));case.value(case.native('stopped',task_id=task,timeout_s=10,_ipc_timeout=11))
        new=case.value(case.native('submit',motion=case.motion(case.prepared.config['routes']['curve'])))
        if new['submission']['kind']!='accepted':raise RuntimeError('successor not accepted')
        task=new['submission']['value']['task_id'];wait_motion(case,tail)
        reply=case.udp('execution','renew',old)
        if reply.get('ok'):raise RuntimeError('retired target renewal accepted')
        snapshot=case.value(case.native('task',task_id=task))
        if snapshot['phase'] not in ('accepted','running'):raise RuntimeError('stale target evicted successor')
        applied=True;mechanism='retired_target_rejected'
    elif name=='lost_submission_reply':applied=True;mechanism='same_request_lookup'
    else:raise ValueError('unknown fixed fault')
    # Public robot-wide stop can reconcile even if task reply/handle was lost.
    stop=case.value(case.native('stop',request_id='fault-stop'))
    case.value(case.native('stopped',request_id=stop['stop_request_id'],timeout_s=10,_ipc_timeout=11))
    case.observe('fault',name=name,at_ns=at,applied=applied,recovered=True,mechanism=mechanism,actor=actor)
    case.value(case.native('close'))
