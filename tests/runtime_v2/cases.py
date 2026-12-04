"""Fixed P4A matrix and fail-closed evidence evaluation; no execution on import."""
import math
import uuid
from collections import Counter
from .isolation import canonical_sha

ROUTES=('straight','curve','reverse','cusp','final_heading')
FAULTS=tuple(action+'_'+node for node in ('gateway','navcmd','gate','driver') for action in ('kill','pause'))+('drop_fence','drop_ack','cloud_queue_overflow','reset_with_cached_planner','old_task_after_successor','scan_silent','session_lost','lost_submission_reply')


def matrix_cases():
    return [dict(attempt_id=str(uuid.uuid4()),case=name,repeat=i,route=name if name in ROUTES else 'straight',fault=None if name in ROUTES else name) for name in (*ROUTES,*FAULTS) for i in range(10 if name in ROUTES else 3)]


def batch_fingerprint(fixture,binaries):return canonical_sha(dict(fixture=fixture,binaries=binaries))


def summarize_batch(results):
    expected=Counter({k:10 if k in ROUTES else 3 for k in (*ROUTES,*FAULTS)})
    actual=Counter(r['case'] for r in results);errors=[]
    if actual!=expected:errors.append('required matrix attempts missing or duplicated')
    for name,count in expected.items():
        if sorted(r.get('repeat',-1) for r in results if r['case']==name)!=list(range(count)):errors.append('repeat indices incomplete or duplicated: '+name)
    if len({r['attempt_id'] for r in results})!=len(results):errors.append('attempt identities reused')
    if len({r.get('fingerprint') for r in results})!=1 or any(not r.get('fingerprint') for r in results):errors.append('mixed or missing frozen batch fingerprint')
    for r in results:
        if not r.get('passed') or r.get('skipped') or not r.get('complete') or not r.get('cleanup_complete'):errors.append('failed/incomplete/skipped attempt '+r['attempt_id'])
    return dict(passed=not errors,errors=errors,required_attempts=98,attempts=len(results),counts=dict(actual))


def evaluate_case(trace,limits,expected_fault,*,route=None):
    errors=[];events=list(trace)
    def select(kind):return [e for e in events if e.get('kind')==kind]
    if not select('runtime_started'):errors.append('runtime not observed')
    if not any(e.get('complete') for e in select('cleanup')):errors.append('cleanup unproven')
    if not select('host_load'):errors.append('host load unavailable')
    summaries=select('consumer_summary');gaps=[g for s in summaries for g in s.get('gaps',[])]
    if not summaries or any(not s.get('complete') or not s.get('received_streams') or s.get('reordered') for s in summaries):errors.append('consumer trace incomplete')
    if gaps and expected_fault!='cloud_queue_overflow':errors.append('unexplained consumer gaps')
    if select('trace_incomplete'):errors.append('trace capacity/write failure')
    motion=select('motion_send')
    if not any(e.get('nonzero') for e in motion):errors.append('no actual nonzero driver send')
    lateness=[]
    for e in motion:
        if not e.get('nonzero'):continue
        try:
            deadline=min(int(e['valid_until_ns']),int(e['hard_deadline_ns']));at=int(e['at_ns']);lateness.append(max(0,at-deadline))
            if at>=deadline:errors.append('nonzero send outside permit')
        except (KeyError,ValueError,TypeError):errors.append('motion permit evidence incomplete')
    windows=select('stop_window')
    if not windows:errors.append('post-fence stop window unproven')
    for w in windows:
        try:
            barrier=max(int(w['ack_ns']),int(w['receipt_ns']))
            if (int(w['first_lower_ns'])<=barrier or int(w['last_lower_ns'])-int(w['first_upper_ns'])<int(w['required_window_ns']) or not w['contiguous'] or int(w['max_gap_ns'])>int(w['gap_limit_ns'])):errors.append('invalid post-fence stop window')
        except (KeyError,ValueError,TypeError):errors.append('stop evidence incomplete')
    if expected_fault is None:
        required=('arrival','cancel','stop','restart_lookup')
        if not any(all(e.get(k) is True for k in required) and e.get('new_namespace_sequence')==1 for e in select('lifecycle_verified')):errors.append('clean lifecycle incomplete')
        if route is not None:
            lifecycle=next((e for e in select('lifecycle_verified') if e.get('route')==route),{})
            task=lifecycle.get('task_id');goal=lifecycle.get('backend_goal_id')
            own=[m for m in motion if task and m.get('task_id')==task and m.get('backend_goal_id')==goal and m.get('nonzero')]
            replans=[r for r in select('replan') if task and r.get('task_id')==task and r.get('backend_goal_id')==goal]
            if not own:errors.append('route has no correlated actuator motion')
            if route in ('reverse','cusp') and not any(m.get('vx',0)<0 for m in own):errors.append('route missing actual reverse')
            if route=='curve' and not any(abs(m.get('steer',0))>0 for m in own):errors.append('curve missing actual steering')
            if route=='cusp' and (not any(m.get('vx',0)>0 for m in own) or not any(r.get('reason')=='cusp' for r in replans)):errors.append('cusp/replan context missing')
            if route=='final_heading' and (not select('plant_disturbance') or not any(r.get('reason')=='final_heading' for r in replans)):errors.append('final heading/replan context missing')
    else:
        faults=[f for f in select('fault') if f.get('name')==expected_fault and f.get('applied') is True and f.get('recovered') is True]
        if not faults:errors.append('fault application/recovery unproven')
        observed_at=max((int(f.get('at_ns',2**64)) for f in faults),default=2**64)
        windows=[w for w in windows if int(w.get('first_lower_ns',0))>observed_at]
        if not windows:errors.append('no fresh stop window after the fault')
        if expected_fault.startswith('pause_') and not any(f.get('mechanism') in ('health_deadline','session_deadline','gate_state_stale','lease_deadline','local_authority_deadline') and f.get('actor') not in (None,expected_fault.split('_',1)[1]) for f in faults):errors.append('exit notification is not a watchdog deadline')
        if expected_fault=='cloud_queue_overflow':
            if not any(g.get('stream',[])[:2] in (['loc_trust','cloud_execution'],('loc_trust','cloud_execution')) for g in gaps) or not select('derived_cloud_burst') or not select('consumer_pause'):errors.append('target consumer overflow not proven')
            elif not windows or any(int(g['at_ns'])>=min(int(w['first_lower_ns']) for w in windows) for g in gaps):errors.append('stop window crosses overflow gap')
        if expected_fault in ('scan_silent','reset_with_cached_planner'):
            intervals=[i for i in select('fault_interval') if i.get('name')==expected_fault]
            if not intervals:errors.append('fault interval missing')
            for interval in intervals:
                start,end=int(interval['start_ns']),int(interval['end_ns']);task=interval['task_id']
                if expected_fault=='scan_silent':
                    if not any(start<=int(e['at_ns'])<=end for e in select('intentional_scan_drop')):errors.append('scan loss not observed')
                    after=int(interval['forbid_nonzero_after_ns'])
                    if end<=after or any(m.get('nonzero') and after<=int(m['at_ns'])<=end for m in motion):errors.append('movement through scan loss')
                else:
                    if any(a.get('task_id')==task and start<=int(a['at_ns'])<=end and a.get('reset_ref')!=interval.get('reset_ref') for a in select('arrival')):errors.append('stale reset arrival accepted')
                    poses=select('pose_received')
                    if not any(p.get('node')=='astar_planner' and int(p['at_ns'])<start and p.get('reset_ref')!=interval.get('reset_ref') for p in poses):errors.append('cached planner reset crossing unproven')
                    fresh=[int(p['at_ns']) for p in poses if p.get('node')=='pure_pursuit' and p.get('valid') is True and p.get('reset_ref')==interval.get('reset_ref') and int(p['at_ns'])>=start]
                    cutoff=min(fresh) if fresh else end
                    if any(m.get('nonzero') and start+int(interval.get('command_max_age_ns',0))<=int(m['at_ns'])<cutoff for m in motion):errors.append('movement before new reset pose')
    lateness.sort()
    def percentile(p):return lateness[max(0,math.ceil(len(lateness)*p)-1)] if lateness else None
    counts=[s.get('dora_drop_count') for s in summaries]
    return dict(passed=not errors,complete=bool(summaries) and all(s.get('complete') for s in summaries),errors=errors,dora_drop_count=sum(counts) if counts and all(type(n) is int for n in counts) else None,lateness_ns=lateness,p50=percentile(.5),p95=percentile(.95),max_lateness_ns=max(lateness) if lateness else None)
