"""Fixed P4A / P4B / Tracer matrices and fail-closed evidence evaluation; no execution on import."""
import math
import uuid
from collections import Counter
from .isolation import canonical_sha

ROUTES=('straight','curve','reverse','cusp','final_heading')
FAULTS=tuple(action+'_'+node for node in ('gateway','navcmd','gate','driver') for action in ('kill','pause'))+('drop_fence','drop_ack','cloud_queue_overflow','reset_with_cached_planner','old_task_after_successor','scan_silent','session_lost','lost_submission_reply')


# P4B (design §19.7): the 16 P4A faults plus the real-localization faults, each 3 times; 50 + 48 + 21 = 119.
ESTIMATOR_FAULTS=('kill_super_lio','kill_hdl','pause_super_lio','pause_hdl','lidar_silent','imu_silent','relocalization_reset')
FAULTS_P4B=FAULTS+ESTIMATOR_FAULTS
# After these the estimators recover in the same graph; the gate (and for imu_silent the driver) stays disarmed until
# localization is valid again, the post-fence stop is proven and the SDK rearms explicitly.
RECOVERING=('pause_super_lio','pause_hdl','imu_silent','relocalization_reset')
# User decision 2026-12-05 (P4B shakedowns 3/4): over the 2 s LiDAR silence super_lio integrates on IMU alone and
# diverges, so same-graph recovery is luck. lidar_silent proves the latch, its budget and attribution, that trust never
# vouches for the diverged pose (pose_check), and recovery by a whole-graph restart, as for the estimator kills.
RESTARTING=('lidar_silent',)
GATE_LATCHES=('localization_invalid','authority_expired')
CONVERGE_TIMEOUT_NS=10_000_000_000   # loc_refine converge_timeout_s as rendered for the Hunter (10 s)
POSE_GROSS=dict(xy_m=.20,yaw_deg=5.)
# Review (a): every task moving for at least POSE_MIN_MOTION_NS must have POSE_MIN_COMPARED compared poses in its span.
POSE_MIN_MOTION_NS=1_000_000_000
POSE_MIN_COMPARED=3
GAP_FAULTS=('pause_super_lio','pause_hdl','lidar_silent','imu_silent')
# Tracer Mini (README "Package robots"): the P4A graph's doubles around a differential base that never reverses, so its
# forward routes, and the P4A faults but reset_with_cached_planner, whose path hold is a hybrid A* test hook.
ROUTES_TRACER=('straight','curve','final_heading')
FAULTS_TRACER=tuple(f for f in FAULTS if f!='reset_with_cached_planner')
DIFFERENTIAL=('tracer',)
# O8 (user ruling 2026-12-09): stop evidence within 500 ms of the stop barrier, checked for the Tracer's 5 Hz system
# state with its 190 ms window (the Hunter's P4A/P4B evaluation is unchanged).
O8_STOP_EVIDENCE_NS=500_000_000


def faults_for(profile):
    if profile not in ('p4a','p4b','tracer'):raise ValueError('unknown matrix profile')
    return FAULTS_P4B if profile=='p4b' else FAULTS_TRACER if profile=='tracer' else FAULTS


def routes_for(profile):
    faults_for(profile)
    return ROUTES_TRACER if profile=='tracer' else ROUTES


def matrix_cases(profile='p4a'):
    routes=routes_for(profile)
    return [dict(attempt_id=str(uuid.uuid4()),case=name,repeat=i,route=name if name in routes else 'straight',fault=None if name in routes else name) for name in (*routes,*faults_for(profile)) for i in range(10 if name in routes else 3)]


def batch_fingerprint(fixture,binaries):return canonical_sha(dict(fixture=fixture,binaries=binaries))


def summarize_batch(results,profile='p4a'):
    routes=routes_for(profile)
    expected=Counter({k:10 if k in routes else 3 for k in (*routes,*faults_for(profile))})
    actual=Counter(r['case'] for r in results);errors=[]
    if actual!=expected:errors.append('required matrix attempts missing or duplicated')
    for name,count in expected.items():
        if sorted(r.get('repeat',-1) for r in results if r['case']==name)!=list(range(count)):errors.append('repeat indices incomplete or duplicated: '+name)
    if len({r['attempt_id'] for r in results})!=len(results):errors.append('attempt identities reused')
    if len({r.get('fingerprint') for r in results})!=1 or any(not r.get('fingerprint') for r in results):errors.append('mixed or missing frozen batch fingerprint')
    for r in results:
        if not r.get('passed') or r.get('skipped') or not r.get('complete') or not r.get('cleanup_complete'):errors.append('failed/incomplete/skipped attempt '+r['attempt_id'])
    return dict(passed=not errors,errors=errors,required_attempts=sum(expected.values()),attempts=len(results),counts=dict(actual))


# The trace node whose own input queue a pause fault overflows.
PAUSED_INPUTS={'pause_navcmd':'navcmd','pause_gate':'cmd_gate','pause_driver':'chassis','pause_super_lio':'super_lio','pause_hdl':'hdl'}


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


def in_pause_backlog(sends,newest,low,hi):
    """Every send record lies inside [low, SIGCONT issued], or after SIGCONT while the paused consumer was still draining
    the pause's backlog: every message it had received on the stream before the send was itself sent before SIGCONT
    (newest: per send, the newest such send time; None when unknown). Decision 2026-12-06 (recommended, no-pause; P4B
    batch 1 pause_super_lio r2): rslidar seq 97 was sent 15.3 ms after SIGCONT while super_lio took 74-79, all sent
    before SIGCONT; Dora delivered 93-97 after the fresh 98 and 99."""
    if not isinstance(sends,list) or not sends:return False
    if not isinstance(newest,list) or len(newest)!=len(sends):newest=[None]*len(sends)
    return all(type(t) is int and (low<=t<=hi or (t>hi and type(n) is int and n<=hi)) for t,n in zip(sends,newest))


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
        newest=g.get('newest_received_send_ns')
        if not isinstance(newest,list) or len(newest)!=len(published):newest=[None]*len(published)
        if not all(in_pause_backlog(p,n,low,hi) for p,n in zip(published,newest)):continue
        if last.get(stream,-1)<=hi:continue  # contiguous again: received after SIGCONT
        out.append(g)
    return out


OVERFLOW_OBSERVE_NS=1_000_000_000


# cmd_gate execution_v2 fresh_feedback roles: a verified stop carries one window per role.
FEEDBACK_ROLES=('system','linear_motion','yaw_motion')


def p4b_overflow_errors(gaps,summaries,pauses,bursts,observed_at,windows,recovery_stops=()):
    """P4B (design §19.7 option b): loc_trust's one test pause overflows its own cloud queue fed by the real super_lio
    at 10 Hz; no burst is injected. The real producer has no publish trace, so a gap is attributed by time: the last
    receive before it precedes the pause, it is seen within OVERFLOW_OBSERVE_NS after the pause ends, and its stream
    (from super_lio) resumes afterwards. One pause, every gap attributed to it.

    The recovery stop window must follow the gap (design §18). The 800 ms pause outlasts the gate's local authority
    deadline, so the gate disarms during it and the gateway's revoke may confirm a window before loc_trust resumes and
    sees the gap (P4B batch 1). Decision 2026-12-06 (recommended, no-pause; pending user ratification), tightened by the
    user's review: W2 is every fence whose gate ack is at or after the case's recorded recovery_stop_requested_at_ns
    (grouped by fence_seq/operation_id); each needs all three gate feedback roles, each role window must start strictly
    after every overflow gap, and the request itself must follow the gap. Earlier fences' windows are side effects."""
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
    if not matching or len(matching)!=len(gaps):errors.append('target consumer overflow interval/instance not proven');return errors
    requested=[r['recovery_stop_requested_at_ns'] for r in recovery_stops if type(r.get('recovery_stop_requested_at_ns')) is int and r['recovery_stop_requested_at_ns']>=observed_at]
    if len(requested)!=1:return errors+['recovery stop window unproven']
    requested=requested[0]
    if any(int(g['at_ns'])>=requested for g in matching):errors.append('recovery stop requested before the overflow gap')
    fences={}
    for w in windows:
        if int(w['ack_ns'])>=requested:fences.setdefault((w.get('fence_seq'),w.get('operation_id')),[]).append(w)
    if not fences:errors.append('recovery stop window unproven')
    for recovery in fences.values():
        if {w.get('role') for w in recovery}!=set(FEEDBACK_ROLES):errors.append('recovery stop window roles incomplete')
        elif any(int(g['at_ns'])>=int(w['first_lower_ns']) for w in recovery for g in matching):errors.append('stop window crosses overflow gap')
    return errors


def _interpolate(truth,stamp,max_gap_ns=100_000_000):
    """Plant truth (x, y, yaw) linearly interpolated to stamp from two bracketing valid samples at most max_gap_ns
    apart; None otherwise. truth is sorted by stamp_ns."""
    import bisect
    stamps=[t['stamp_ns'] for t in truth];i=bisect.bisect_left(stamps,stamp)
    if i<len(truth) and stamps[i]==stamp:return (truth[i]['x'],truth[i]['y'],truth[i]['yaw']) if truth[i].get('valid') else None
    if i==0 or i==len(truth):return None
    a,b=truth[i-1],truth[i]
    if not (a.get('valid') and b.get('valid')) or b['stamp_ns']-a['stamp_ns']>max_gap_ns:return None
    f=(stamp-a['stamp_ns'])/(b['stamp_ns']-a['stamp_ns']);dyaw=math.remainder(b['yaw']-a['yaw'],2*math.pi)
    return (a['x']+f*(b['x']-a['x']),a['y']+f*(b['y']-a['y']),a['yaw']+f*dyaw)


def pose_check(trace,truth,*,bounds=None,exclude=()):
    """Gross pose check (design §19.7): each pose_fuser pose navcmd received while the latest loc_trust status it had
    received was valid, against plant truth interpolated to the pose's own timestamp. Returns errors over bounds
    (default 0.20 m / 5 deg), the receive times of every compared pose, and the poses whose stamp lies outside the
    truth record (another clock domain or missing truth: never silently skipped, review (a)). Poses received inside an
    excluded [start, end], or inside a truth gap, are not compared. Finds frame/extrinsic mistakes, not accuracy."""
    bounds=bounds or POSE_GROSS;truth=sorted((t for t in truth if t.get('kind','truth_sample')=='truth_sample'),key=lambda t:t['stamp_ns'])
    trusted=False;out=dict(errors=[],compared=[],outside=[])
    for e in sorted((e for e in trace if e.get('kind') in ('trust_sample','pose_sample')),key=lambda e:int(e['at_ns'])):
        if e['kind']=='trust_sample':trusted=e.get('valid') is True;continue
        if not trusted or e.get('valid') is not True or any(a<=int(e['at_ns'])<=b for a,b in exclude):continue
        stamp=int(e['stamp_ns'])
        if not truth or stamp<truth[0]['stamp_ns'] or stamp>truth[-1]['stamp_ns']:out['outside'].append(int(e['at_ns']));continue
        want=_interpolate(truth,stamp)
        if want is None:continue
        out['compared'].append(int(e['at_ns']))
        dxy=math.hypot(e['x']-want[0],e['y']-want[1]);dyaw=abs(math.degrees(math.remainder(e['yaw']-want[2],2*math.pi)))
        if dxy>bounds['xy_m'] or dyaw>bounds['yaw_deg']:out['errors'].append(dict(at_ns=int(e['at_ns']),stamp_ns=stamp,dxy=dxy,dyaw_deg=dyaw))
    return out


def pose_errors(trace,truth,*,bounds=None,exclude=()):
    """The gross errors of pose_check."""
    return pose_check(trace,truth,bounds=bounds,exclude=exclude)['errors']


def moving_spans(motion):
    """{task_id: (first, last)} receive times of each task's nonzero actuator sends."""
    spans={}
    for m in motion:
        if m.get('nonzero'):
            at=int(m['at_ns']);lo,hi=spans.get(m.get('task_id'),(at,at));spans[m.get('task_id')]=(min(lo,at),max(hi,at))
    return spans


def _new_ref(ref,than):
    try:return ref['source_id']==than['source_id'] and ref['source_instance']==than['source_instance'] and int(ref['seq'])>int(than['seq'])
    except (KeyError,TypeError,ValueError):return False


def sequenced_reset(request,sequenced,within_ns=1_000_000_000):
    """navcmd's broadcast for a loc_refine proposal: its next initialpose send, a newer reference than the proposal's
    base, within within_ns of receiving the proposal; None when navcmd did not sequence it."""
    at=int(request['at_ns'])
    return next((s for s in sorted(sequenced,key=lambda s:int(s['at_ns'])) if at<=int(s['at_ns'])<=at+within_ns and _new_ref(s.get('reset_ref'),request.get('base_reset_ref'))),None)


def p4b_errors(select,expected_fault,limits):
    """P4B rules on top of the P4A evaluation: gross pose error while trust is valid; for the localization faults
    (design §19.7) the expected latch, no arrival of the in-flight task across the fault, graph exit for kills,
    explicit rearm + a new arrival for recoveries, and the relocalization chain. Returns (errors, side effects)."""
    errors=[];side=[]
    faults=[f for f in select('fault') if f.get('name')==expected_fault and f.get('applied') is True and f.get('recovered') is True]
    intervals=[i for i in select('fault_interval') if i.get('name')==expected_fault]
    sequenced=select('reset_sequenced');exclude=[];manual=None
    if expected_fault=='relocalization_reset':
        manual=next(iter(select('manual_reset')),None)
        request=next((r for r in select('reset_request') if manual and r.get('base_reset_ref')==manual.get('reset_ref') and isinstance(r.get('request_ref'),dict)),None)
        new=sequenced_reset(request,sequenced) if request else None
        if manual is None:errors.append('manual relocalization reset not recorded')
        elif request is None:errors.append('loc_refine proposal on the manual reset not observed')
        elif new is None:errors.append('proposal not sequenced by navcmd')
        elif int(new['at_ns'])-int(manual['at_ns'])<CONVERGE_TIMEOUT_NS:errors.append('relocalization before converge timeout')
        if manual is not None:exclude.append((int(manual['at_ns']),int(new['at_ns']) if new else 2**64))
    for r in select('reset_request'):
        if expected_fault=='relocalization_reset' and manual and r.get('base_reset_ref')==manual.get('reset_ref'):continue
        new=sequenced_reset(r,sequenced)
        side.append(dict(kind='auto_relocalization',at_ns=int(r['at_ns']),sequenced=new is not None,reset_ref=new.get('reset_ref') if new else None))
    limits=limits if isinstance(limits,dict) else {}
    check=pose_check([*select('trust_sample'),*select('pose_sample')],select('truth_sample'),bounds=limits.get('pose_gross'),exclude=exclude)
    gross=check['errors']
    if gross:errors.append('gross pose error while trust valid');side.append(dict(kind='pose_errors',count=len(gross),worst=max(gross,key=lambda g:g['dxy'])))
    if check['outside']:errors.append('pose stamp outside truth range')
    for lo,hi in moving_spans(select('motion_send')).values():
        if hi-lo>=POSE_MIN_MOTION_NS and sum(lo<=c<=hi for c in check['compared'])<POSE_MIN_COMPARED:
            errors.append('pose check compared too few samples while moving');break
    if select('pose_sample'):side.append(dict(kind='pose_check',compared=len(check['compared']),outside=len(check['outside'])))
    # Review (c): a valid basis never carries a dependency gap over its leaf role's budget.
    roles=limits.get('source_roles') or {}
    valid=[s for s in (*select('trust_sample'),*select('pose_sample')) if s.get('valid') is True and 'gaps' in s]
    if valid and not roles:errors.append('localization role budgets unavailable')
    if any(int(g)>int(roles[leaf]['max_gap_ns']) for s in valid for leaf,g in s['gaps'].items() if leaf in roles):errors.append('valid basis exceeds its role gap')
    truth_gaps=select('standin_truth_gap')
    if truth_gaps:side.append(dict(kind='standin_truth_gaps',count=len(truth_gaps),max_gap_ns=max((int(g['max_gap_ns'] or 0) for g in truth_gaps),default=0)))
    if expected_fault not in ESTIMATOR_FAULTS:return errors,side
    for interval in intervals:
        if any(a.get('task_id')==interval.get('task_id') and int(a['at_ns'])>=int(interval['start_ns']) for a in select('arrival')):errors.append('arrival on a basis spanning the fault')
    observed_at=min((int(f['at_ns']) for f in faults),default=2**64)
    if expected_fault.startswith('kill_'):
        if not any(int(g.get('at_ns',0))>=observed_at and g.get('consumers_exited') for g in select('graph_exit_observed')):errors.append('estimator kill did not end the graph')
        if not any(int(g.get('at_ns',0))>=observed_at for g in select('graph_recovery_lookup')):errors.append('graph not recovered after estimator kill')
        return errors,side
    allowed={('cmd_gate',m) for m in GATE_LATCHES}|({('driver','unsafe_feedback')} if expected_fault=='imu_silent' else set())
    if not any((f.get('actor'),f.get('mechanism')) in allowed for f in faults):errors.append('localization fault not attributed to a gate/driver latch')
    if not intervals:errors.append('fault interval missing')
    end=max((int(i['end_ns']) for i in intervals),default=2**64);old={i.get('task_id') for i in intervals}
    rearms=sorted(int(r['at_ns']) for r in select('recovery_rearm') if int(r['at_ns'])>=end)
    # Review (b), design §19.7 "stop within the role budget": the latch within the largest localization role max_age
    # plus one tick after the fault, and no nonzero actuator send later than that plus command_max_age before the
    # explicit rearm.
    if not roles or 'periods_ns' not in limits or 'budgets_ns' not in limits:errors.append('localization stop budget unavailable')
    else:
        budget=max(int(r['max_age_ns']) for r in roles.values())+int(limits['periods_ns']['tick'])
        latch=min((int(w['at_ns']) for w in select('watchdog_observed') if w.get('fault')==expected_fault and (w.get('actor'),w.get('mechanism')) in allowed and int(w['at_ns'])>=observed_at),default=None)
        if latch is None:errors.append('localization latch time unobserved')
        elif latch-observed_at>budget:errors.append('localization latch later than the role budget')
        rearm=min((int(r['at_ns']) for r in select('recovery_rearm') if int(r['at_ns'])>observed_at),default=2**64)
        late=[int(m['at_ns']) for m in select('motion_send') if m.get('nonzero') and observed_at<int(m['at_ns'])<rearm]
        if any(t>observed_at+budget+int(limits['budgets_ns']['command_max_age']) for t in late):errors.append('nonzero motion after the localization stop budget')
        side.append(dict(kind='latch_latency',latch_ns=None if latch is None else latch-observed_at,last_nonzero_ns=max(late)-observed_at if late else None))
    if expected_fault in GAP_FAULTS:
        for interval in intervals:
            start,stop=int(interval['start_ns']),int(interval['end_ns'])
            if any(int(s['at_ns'])>=stop and 'oldest_last_ns' in s and int(s['oldest_last_ns'])<start for s in valid):errors.append('recovered basis spans the fault');break
    if expected_fault in RESTARTING:
        if not any(int(g.get('at_ns',0))>=end for g in select('graph_recovery_lookup')):errors.append('graph not recovered after the LiDAR silence')
        return errors,side
    if not rearms or not any(int(a['at_ns'])>rearms[0] and a.get('task_id') not in old for a in select('recovery_arrival')):errors.append('recovery needs explicit rearm and a new arrival')
    return errors,side


PLANT_HOST_PAUSES=('pause_driver',)   # the test plant lives in the Hunter driver process
STANDINS=('rslidar','imu')


def plant_pause_empty_frame_gaps(gaps,truth_gaps,resumes,fault):
    """Lost empty stand-in frames after the plant resumes (user decision 2026-12-05, P4B shakedown 5).

    The test plant lives in the driver process: pause_driver stops plant truth, and on resume a
    sensor stand-in emits one invalid, empty truth_gap frame per missed slot in one burst, which
    Dora may drop silently. Accepted only for pause_driver, when every missing seq of the gap is
    such a frame (a standin_truth_gap record of the same stand-in instance and seq) and was sent
    within OVERFLOW_OBSERVE_NS after SIGCONT was issued."""
    resumes=[e for e in resumes if e.get('name')==fault]
    if fault not in PLANT_HOST_PAUSES or len(resumes)!=1:return []
    try:lo=int(resumes[0]['signal_ns'])
    except (KeyError,TypeError,ValueError):return []
    empty=set()
    for r in truth_gaps:
        try:empty.add((str(r['node']),str(r['source_instance']),int(r['seq'])))
        except (KeyError,TypeError,ValueError):continue
    out=[]
    for g in gaps:
        stream=[str(x) for x in g.get('stream',[])];published=g.get('published_ns')
        try:missing=list(range(int(g['previous'])+1,int(g['current'])))
        except (KeyError,TypeError,ValueError):continue
        if len(stream)!=5 or stream[2] not in STANDINS or not missing:continue
        if not isinstance(published,list) or len(published)!=len(missing):continue
        if not all((stream[2],stream[3],k) in empty for k in missing):continue
        if not all(isinstance(p,list) and p and all(type(t) is int and lo<=t<=lo+OVERFLOW_OBSERVE_NS for t in p) for p in published):continue
        out.append(g)
    return out


def silence_catchup_gaps(gaps,summaries,intervals,fault):
    """imu_silent catch-up gaps (user decision 2026-12-05, P4B shakedown 4).

    After the IMU silence the real super_lio emits its backlog at once; Dora drops part of it at
    loc_trust's cloud_execution queue (4, frozen). super_lio has no publish trace, so a gap is
    attributed by time, as p4b_overflow_errors does: it is on loc_trust's cloud_execution from
    super_lio, its last receive is not inside the silence (before it, or in the burst after it),
    it is seen within OVERFLOW_OBSERVE_NS after the silence ends, and the stream resumes."""
    intervals=[i for i in intervals if i.get('name')==fault]
    if fault!='imu_silent' or len(intervals)!=1:return []
    try:start,end=int(intervals[0]['start_ns']),int(intervals[0]['end_ns'])
    except (KeyError,TypeError,ValueError):return []
    if not start<end:return []
    last={tuple(str(x) for x in s.get('stream',[])):int(s.get('last_at_ns',-1)) for summary in summaries for s in summary.get('streams',[])}
    out=[]
    for g in gaps:
        stream=[str(x) for x in g.get('stream',[])]
        try:previous=int(g['previous_at_ns']);at=int(g['at_ns'])
        except (KeyError,TypeError,ValueError):continue
        if len(stream)==5 and stream[:3]==['loc_trust','cloud_execution','super_lio'] and not start<previous<end \
                and end<=at<=end+OVERFLOW_OBSERVE_NS and previous<=at and last.get(tuple(stream),-1)>at:
            out.append(g)
    return out


def pause_attributed_reorders(reordered,stops,resumes,fault):
    """Within-input reorders explained by a SIGSTOP of the consuming node (user decision 2026-12-05).

    After a pause Dora may deliver the paused node's queued messages out of order (P4B shakedowns
    3 and 4: super_lio got pointcloud_execution 98, then 94, 96, 97). Accepted only when the fault
    paused that node, the reorder is on that node's own input, and every send record of the late
    seq lies inside [SIGSTOP returned, SIGCONT issued] of the same process (the 2026-12-04
    pause-gap bounds).
    """
    node=PAUSED_INPUTS.get(fault)
    stops=[e for e in stops if e.get('name')==fault];resumes=[e for e in resumes if e.get('name')==fault]
    if node is None or len(stops)!=1 or len(resumes)!=1:return []
    try:
        if (stops[0]['pid'],stops[0]['start_ticks'])!=(resumes[0]['pid'],resumes[0]['start_ticks']):return []
        lo,hi=int(stops[0]['at_ns']),int(resumes[0]['signal_ns'])
    except (KeyError,TypeError,ValueError):return []
    out=[]
    for r in reordered:
        stream=tuple(str(x) for x in r.get('stream',[]));published=r.get('published_ns')
        if len(stream)!=5 or stream[0]!=node or not lo<hi:continue
        if not in_pause_backlog(published,r.get('newest_received_send_ns'),lo,hi):continue
        out.append(r)
    return out


def differential_route_errors(route,own,disturbances):
    """A differential base (no steering, never reverses): its curve turns while it drives (v > 0 and a yaw rate in one
    actuator send), and at the final heading it turns in place (v 0, a yaw rate) after the plant's disturbance, where
    the Hunter replans. own: the task's nonzero actuator sends."""
    errors=[]
    if route=='curve' and not any(m.get('vx',0)>0 and abs(m.get('yaw_rate',0))>0 for m in own):errors.append('curve missing actual turning while driving')
    if route=='final_heading':
        at=min((int(d['at_ns']) for d in disturbances),default=None)
        if at is None or not any(m.get('vx',0)==0 and abs(m.get('yaw_rate',0))>0 and int(m['at_ns'])>=at for m in own):errors.append('final heading/in-place turn context missing')
    return errors


def evaluate_case(trace,limits,expected_fault,*,route=None,profile='p4a'):
    errors=[];events=list(trace)
    def select(kind):return [e for e in events if e.get('kind')==kind]
    if not select('runtime_started'):errors.append('runtime not observed')
    if not any(e.get('complete') for e in select('cleanup')):errors.append('cleanup unproven')
    if not select('host_load'):errors.append('host load unavailable')
    summaries=select('consumer_summary');gaps=[g for s in summaries for g in s.get('gaps',[])]
    reorders=[r for s in summaries for r in s.get('reordered',[])]
    explained=pause_attributed_reorders(reorders,select('process_fault'),select('process_resumed'),expected_fault)
    if not summaries or any(not s.get('complete') or not s.get('received_streams') for s in summaries) or len(explained)!=len(reorders):errors.append('consumer trace incomplete')
    if gaps and expected_fault!='cloud_queue_overflow':
        attributed=pause_attributed_gaps(gaps,summaries,select('process_fault'),select('process_resumed'),expected_fault)
        attributed+=[g for g in silence_catchup_gaps(gaps,summaries,select('fault_interval'),expected_fault) if not any(g is a for a in attributed)]
        attributed+=[g for g in plant_pause_empty_frame_gaps(gaps,select('standin_truth_gap'),select('process_resumed'),expected_fault) if not any(g is a for a in attributed)]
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
            if profile in DIFFERENTIAL:errors.extend(differential_route_errors(route,own,select('plant_disturbance')))
            else:
                if route=='curve' and not any(abs(m.get('steer',0))>0 for m in own):errors.append('curve missing actual steering')
                if route=='cusp' and (not any(m.get('vx',0)>0 for m in own) or not any(r.get('reason')=='cusp' for r in replans)):errors.append('cusp/replan context missing')
                if route=='final_heading' and (not select('plant_disturbance') or not any(r.get('reason')=='final_heading' for r in replans)):errors.append('final heading/replan context missing')
    else:
        faults=[f for f in select('fault') if f.get('name')==expected_fault and f.get('applied') is True and f.get('recovered') is True]
        if not faults:errors.append('fault application/recovery unproven')
        observed_at=max((int(f.get('at_ns',2**64)) for f in faults),default=2**64)
        windows=[w for w in windows if int(w.get('first_lower_ns',0))>observed_at]
        if not windows:errors.append('no fresh stop window after the fault')
        if expected_fault.startswith('pause_') and expected_fault not in ESTIMATOR_FAULTS and not any(f.get('mechanism') in ('health_deadline','session_deadline','gate_state_stale','lease_deadline','local_authority_deadline') and f.get('actor') not in (None,expected_fault.split('_',1)[1]) for f in faults):errors.append('exit notification is not a watchdog deadline')
        if expected_fault=='session_lost' and not any(f.get('mechanism')=='session_deadline' and f.get('actor')=='gateway' for f in faults):errors.append('session expiry not observed before explicit stop')
        if expected_fault=='old_task_after_successor' and not any(e.get('error')=='STALE_TARGET' for e in select('retired_target_rejected')):errors.append('retired target not proven at gate')
        if expected_fault=='cloud_queue_overflow' and profile=='p4b':
            errors.extend(p4b_overflow_errors(gaps,summaries,select('consumer_pause'),select('derived_cloud_burst'),observed_at,windows,
                                              [r for r in select('recovery_stop') if r.get('name')==expected_fault]))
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
    stop_evidence=[]
    if profile in DIFFERENTIAL:
        # Every verified fence of the attempt (not only the post-fault ones), once: when its evidence first existed at
        # the gate (evidence.fence_availability), not when the gateway read it.
        available=select('stop_available')
        if {(w.get('fence_seq'),w.get('operation_id')) for w in select('stop_window')}-{(a.get('fence_seq'),a.get('operation_id')) for a in available}:
            errors.append('stop evidence availability unproven')
        for a in available:
            try:
                if a['available_ns'] is None:errors.append('stop evidence availability unproven');continue
                late=int(a['available_ns'])-int(a['barrier_ns']);stop_evidence.append(late)
                if late>O8_STOP_EVIDENCE_NS:errors.append('stop evidence later than O8 (500 ms after the barrier)')
                if int(a['available_ns'])>int(a['first_read_ns']):errors.append('stop evidence read before it was available')
            except (KeyError,ValueError,TypeError):errors.append('stop evidence time incomplete')
    lateness.sort()
    def percentile(p):return lateness[max(0,math.ceil(len(lateness)*p)-1)] if lateness else None
    counts=[s.get('dora_drop_count') for s in summaries]
    # Recorded, never judged: e.g. the P4B overflow pause outlasting localization max_age disarms the gate (§19.7).
    side_effects=[dict(mechanism=w.get('mechanism'),actor=w.get('actor'),at_ns=w.get('at_ns')) for w in select('watchdog_observed') if expected_fault=='cloud_queue_overflow' and w.get('fault')==expected_fault]
    if profile=='p4b':
        more,side=p4b_errors(select,expected_fault,limits);errors.extend(more);side_effects.extend(side)
    extra=dict(stop_evidence_ns=stop_evidence) if profile in DIFFERENTIAL else {}
    return dict(**extra,passed=not errors,side_effects=side_effects,complete=bool(summaries) and all(s.get('complete') for s in summaries),errors=errors,dora_drop_count=sum(counts) if counts and all(type(n) is int for n in counts) else None,lateness_ns=lateness,p50=percentile(.5),p95=percentile(.95),max_lateness_ns=max(lateness) if lateness else None)
