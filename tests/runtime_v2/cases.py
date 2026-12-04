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


def evaluate_case(trace,limits,expected_fault):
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
    else:
        faults=[f for f in select('fault') if f.get('name')==expected_fault and f.get('applied') is True and f.get('recovered') is True]
        if not faults:errors.append('fault application/recovery unproven')
        observed_at=max((int(f.get('at_ns',2**64)) for f in faults),default=2**64)
        windows=[w for w in windows if int(w.get('first_lower_ns',0))>observed_at]
        if not windows:errors.append('no fresh stop window after the fault')
        if expected_fault.startswith('pause_') and not any(f.get('mechanism') in ('health_deadline','session_deadline','gate_state_stale','lease_deadline') for f in faults):errors.append('exit notification is not a watchdog deadline')
        if expected_fault=='cloud_queue_overflow':
            if not gaps:errors.append('forced overflow did not produce observed consumer gap')
            elif not windows or any(int(g['at_ns'])>=min(int(w['first_lower_ns']) for w in windows) for g in gaps):errors.append('stop window crosses overflow gap')
    lateness.sort()
    def percentile(p):return lateness[max(0,math.ceil(len(lateness)*p)-1)] if lateness else None
    counts=[s.get('dora_drop_count') for s in summaries]
    return dict(passed=not errors,complete=bool(summaries) and all(s.get('complete') for s in summaries),errors=errors,dora_drop_count=sum(counts) if counts and all(type(n) is int for n in counts) else None,lateness_ns=lateness,p50=percentile(.5),p95=percentile(.95),max_lateness_ns=max(lateness) if lateness else None)
