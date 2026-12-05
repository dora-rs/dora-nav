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


# The trace node whose own input queue a pause fault overflows.
PAUSED_INPUTS={'pause_navcmd':'navcmd','pause_gate':'cmd_gate','pause_driver':'chassis'}


def in_flight_allowance(gap,gaps,stream,stop_ns):
    """The paused node's own largest pre-stop delivery latency on the stream, or 0."""
    prior,previous_at=gap.get('prior_latency_ns'),gap.get('previous_at_ns')
    if type(prior) is not int or prior<0 or type(previous_at) is not int or previous_at>=stop_ns:return 0
    try:previous=int(gap['previous'])
    except (KeyError,TypeError,ValueError):return 0
    for other in gaps:  # every earlier seq of the stream must have been received
        try:
            if other is not gap and tuple(str(x) for x in other['stream'])==stream and int(other['current'])<=previous:return 0
        except (KeyError,TypeError,ValueError):return 0
    return prior


def pause_attributed_gaps(gaps,summaries,stops,resumes,fault):
    """Gaps explained by a SIGSTOP of the consuming node (user decision 2026-12-04).

    A 2 s pause overflows the paused node's own input queue; Dora drops the oldest queued
    messages. Accepted only when the fault paused that node, the gap is on that node's own
    input, every missing seq has a producer send record strictly inside [SIGSTOP returned,
    SIGCONT issued] of the same process, and the stream received again after SIGCONT.

    In-flight allowance (user decision 2026-12-04, shakedown 6): a seq published shortly
    before SIGSTOP that had not yet reached the paused node is dropped first. The lower bound
    moves back by that node's own largest pre-stop delivery latency on the stream, but only
    when it received every earlier seq of the stream and the last of them before SIGSTOP.
    """
    node=PAUSED_INPUTS.get(fault)
    stops=[e for e in stops if e.get('name')==fault];resumes=[e for e in resumes if e.get('name')==fault]
    if node is None or len(stops)!=1 or len(resumes)!=1:return []
    try:
        if (stops[0]['pid'],stops[0]['start_ticks'])!=(resumes[0]['pid'],resumes[0]['start_ticks']):return []
        lo,hi=int(stops[0]['at_ns']),int(resumes[0]['signal_ns'])
        last={tuple(str(x) for x in s['stream']):int(s['last_at_ns']) for summary in summaries for s in summary.get('streams',[])}
    except (KeyError,TypeError,ValueError):return []
    out=[]
    for g in gaps:
        stream=tuple(str(x) for x in g.get('stream',[]));published=g.get('published_ns')
        if len(stream)!=5 or stream[0]!=node or not lo<hi:continue
        if not isinstance(published,list) or len(published)!=g.get('missing'):continue
        low=lo-in_flight_allowance(g,gaps,stream,lo)
        if not all(isinstance(p,list) and p and all(type(t) is int and low<=t<=hi for t in p) for p in published):continue
        if last.get(stream,-1)<=hi:continue  # contiguous again: received after SIGCONT
        out.append(g)
    return out


OVERFLOW_OBSERVE_NS=1_000_000_000


def p4b_overflow_errors(gaps,summaries,pauses,bursts,observed_at,windows):
    """P4B (design §19.7 option b): loc_trust's one test pause overflows its own cloud queue fed by the real super_lio
    at 10 Hz; no burst is injected. The real producer has no publish trace, so a gap is attributed by time: the last
    receive before it precedes the pause, it is seen within OVERFLOW_OBSERVE_NS after the pause ends, and its stream
    (from super_lio) resumes afterwards. One pause, every gap attributed to it."""
    errors=[]
    if bursts:errors.append('P4B overflow must not inject a burst')
    pauses=[p for p in pauses if p.get('node')=='loc_trust' and int(p.get('at_ns',-1))>=observed_at]
    last={tuple(str(x) for x in s.get('stream',[])):int(s.get('last_at_ns',-1)) for summary in summaries for s in summary.get('streams',[])}
    if len(pauses)!=1:return errors+['P4B overflow needs exactly one loc_trust pause']
    start=int(pauses[0]['at_ns']);end=start+int(pauses[0].get('pause_ns',0))
    matching=[]
    for g in gaps:
        stream=[str(x) for x in g.get('stream',[])]
        try:previous=int(g['previous_at_ns']);at=int(g['at_ns'])
        except (KeyError,TypeError,ValueError):continue
        if len(stream)==5 and stream[:3]==['loc_trust','cloud_execution','super_lio'] and previous<=start and end<=at<=end+OVERFLOW_OBSERVE_NS and last.get(tuple(stream),-1)>at:
            matching.append(g)
    if not matching or len(matching)!=len(gaps):errors.append('target consumer overflow interval/instance not proven')
    elif not windows or any(int(g['at_ns'])>=min(int(w['first_lower_ns']) for w in windows) for g in matching):errors.append('stop window crosses overflow gap')
    return errors


def evaluate_case(trace,limits,expected_fault,*,route=None,profile='p4a'):
    errors=[];events=list(trace)
    def select(kind):return [e for e in events if e.get('kind')==kind]
    if not select('runtime_started'):errors.append('runtime not observed')
    if not any(e.get('complete') for e in select('cleanup')):errors.append('cleanup unproven')
    if not select('host_load'):errors.append('host load unavailable')
    summaries=select('consumer_summary');gaps=[g for s in summaries for g in s.get('gaps',[])]
    if not summaries or any(not s.get('complete') or not s.get('received_streams') or s.get('reordered') for s in summaries):errors.append('consumer trace incomplete')
    if gaps and expected_fault!='cloud_queue_overflow':
        attributed=pause_attributed_gaps(gaps,summaries,select('process_fault'),select('process_resumed'),expected_fault)
        if len(attributed)!=len(gaps):errors.append('unexplained consumer gaps')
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
        lifecycle=next(iter(select('lifecycle_verified')),{})
        pair=lifecycle.get('same_epoch_tasks',[])
        leases={task:sorted((e for e in select('lease_issued') if e.get('task_id')==task),key=lambda e:int(e['at_ns'])) for task in pair}
        if len(pair)!=2 or len(set(pair))!=2 or any(not leases[t] or int(leases[t][0]['sequence'])!=1 for t in pair):errors.append('same-epoch tasks must each start lease sequence 1')
        elif len({str(leases[t][0]['control_epoch']) for t in pair})!=1:errors.append('two tasks did not share epoch')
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
        if expected_fault=='session_lost' and not any(f.get('mechanism')=='session_deadline' and f.get('actor')=='gateway' for f in faults):errors.append('session expiry not observed before explicit stop')
        if expected_fault=='old_task_after_successor' and not any(e.get('error')=='STALE_TARGET' for e in select('retired_target_rejected')):errors.append('retired target not proven at gate')
        if expected_fault=='cloud_queue_overflow' and profile=='p4b':
            errors.extend(p4b_overflow_errors(gaps,summaries,select('consumer_pause'),select('derived_cloud_burst'),observed_at,windows))
        elif expected_fault=='cloud_queue_overflow':
            bursts=select('derived_cloud_burst');pauses=select('consumer_pause')
            matching=[]
            for g in gaps:
                stream=list(g.get('stream',[]));at=int(g['at_ns'])
                for burst in bursts:
                    identity=[str(burst.get(k,'')) for k in ('source_id','source_instance','generation')]
                    if len(stream)==5 and stream[:2]==['loc_trust','cloud_execution'] and stream[2:]==identity and observed_at<=int(burst['at_ns'])<=at:
                        if any(p.get('node')=='loc_trust' and observed_at<=int(p['at_ns'])<=int(burst['at_ns']) for p in pauses):matching.append(g)
            if not matching or len(matching)!=len(gaps):errors.append('target consumer overflow interval/instance not proven')
            elif not windows or any(int(g['at_ns'])>=min(int(w['first_lower_ns']) for w in windows) for g in matching):errors.append('stop window crosses overflow gap')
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
                    crossing=False
                    for held in select('delayed_path_held'):
                        if not int(held['at_ns'])<start or held.get('reset_ref')==interval.get('reset_ref'):continue
                        wire=held.get('wire')
                        received=[p for p in select('path_received') if p.get('message_wire')==wire and start<=int(p['at_ns'])<=end]
                        rejected=[p for p in select('path_disposition') if p.get('wire')==wire and p.get('execution',{}).get('task_id')==task and p.get('active_before') is False and p.get('active_after') is False and start<=int(p['at_ns'])<=end]
                        sent=[p for p in select('delayed_path_sent') if p.get('wire')==wire and start<=int(p['at_ns'])<=end]
                        if received and rejected and sent:crossing=True
                    if not crossing:errors.append('late pre-reset path receipt/rejection unproven')
                    if not fresh:errors.append('fresh controller pose after reset unproven')
                    cutoff=min(fresh) if fresh else end
                    if any(m.get('nonzero') and start+int(interval.get('command_max_age_ns',0))<=int(m['at_ns'])<cutoff for m in motion):errors.append('movement before new reset pose')
    lateness.sort()
    def percentile(p):return lateness[max(0,math.ceil(len(lateness)*p)-1)] if lateness else None
    counts=[s.get('dora_drop_count') for s in summaries]
    # Recorded, never judged: e.g. the P4B overflow pause outlasting localization max_age disarms the gate (§19.7).
    side_effects=[dict(mechanism=w.get('mechanism'),actor=w.get('actor'),at_ns=w.get('at_ns')) for w in select('watchdog_observed') if expected_fault=='cloud_queue_overflow' and w.get('fault')==expected_fault]
    return dict(passed=not errors,side_effects=side_effects,complete=bool(summaries) and all(s.get('complete') for s in summaries),errors=errors,dora_drop_count=sum(counts) if counts and all(type(n) is int for n in counts) else None,lateness_ns=lateness,p50=percentile(.5),p95=percentile(.95),max_lateness_ns=max(lateness) if lateness else None)
