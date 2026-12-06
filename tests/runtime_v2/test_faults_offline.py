import pytest
from pathlib import Path
from types import SimpleNamespace
from . import faults


def test_deadline_not_overwritten_by_later_revoke_or_input_closed():
    events=[dict(kind='gate_state',at_ns=11,payload=dict(execution=dict(armed=False,reason='lease_expired'))),
            dict(kind='authority_transition',at_ns=12,mechanism='revoke'),dict(kind='lifecycle',at_ns=13,event_type='INPUT_CLOSED')]
    assert faults.watchdog_observations(events,10)==[dict(actor='gate',mechanism='lease_deadline',at_ns=11)]


def test_paused_layer_cannot_prove_its_own_watchdog():
    assert faults.select_watchdog([dict(actor='gate',mechanism='lease_deadline',at_ns=11)],'gate') is None
    expected=dict(actor='navcmd',mechanism='gate_state_stale',at_ns=12)
    assert faults.select_watchdog([expected],'gate')==expected


def test_retired_target_probe_stays_valid_but_preserves_old_identity():
    old=dict(task_id='old',backend_goal_id='goal',control_epoch='2',hard_deadline_ns='10000',sequence='5',valid_until_ns='12')
    probe=faults.retired_target_probe(old,100,500)
    assert probe['valid_until_ns']=='600' and probe['task_id']=='old' and probe['hard_deadline_ns']=='10000'
    assert old['valid_until_ns']=='12'
    with pytest.raises(ValueError):faults.retired_target_probe(old,10001,500)


# P4B overflow (design §19.7 option b): the approved loc_trust pause hook, real super_lio cloud producer, no burst.
FEEDBACK_ROLES=('system','linear_motion','yaw_motion')


def role_windows(window,roles=FEEDBACK_ROLES,fence_seq='9'):
    """One normalized stop_window per gate feedback role of one verified stop (evidence.normalized_event)."""
    return [dict(window,role=role,fence_seq=fence_seq,operation_id='fence-'+fence_seq) for role in roles]


def p4b_overflow_trace(gap_at=1_850_000_000,previous_at=900_000_000,producer='super_lio',burst=False,pauses=1,recovery_stop=2_900_000_000,
                       roles=FEEDBACK_ROLES,recovery_fence=True,requested_field=True):
    from .test_report_offline import clean_trace
    trace=clean_trace()
    if recovery_fence:trace[6].update(ack_ns=2_950_000_000,receipt_ns=2_960_000_000,first_lower_ns=3_000_000_000,first_upper_ns=3_000_000_000,last_lower_ns=3_500_000_000)
    else:trace[6].update(ack_ns=1_750_000_000,receipt_ns=2_950_000_000,first_lower_ns=1_950_000_000,first_upper_ns=1_950_000_000,last_lower_ns=2_600_000_000)
    first,*rest=role_windows(trace[6],roles);trace[6]=first;trace+=rest
    trace+=[dict(kind='fault',name='cloud_queue_overflow',at_ns=500_000_000,applied=True,recovered=True,mechanism='consumer_gap')]
    if recovery_stop is not None:
        trace.append(dict(kind='recovery_stop',name='cloud_queue_overflow',at_ns=recovery_stop,**(dict(recovery_stop_requested_at_ns=recovery_stop) if requested_field else {})))
    trace+=[dict(kind='consumer_pause',node='loc_trust',at_ns=1_000_000_000+k,pause_ns=800_000_000) for k in range(pauses)]
    if burst:trace.append(dict(kind='derived_cloud_burst',at_ns=1_100_000_000,source_id=producer,source_instance='i',generation='0'))
    stream=['loc_trust','cloud_execution',producer,'i','0']
    trace[3]['gaps']=[dict(at_ns=gap_at,stream=stream,previous=10,current=15,missing=4,published_ns=[[],[],[],[]],previous_at_ns=previous_at)]
    trace[3]['streams']=[dict(stream=stream,last_at_ns=2_500_000_000)]
    return trace


def test_p4b_overflow_attributes_gap_to_real_super_lio_cloud():
    from .cases import evaluate_case
    assert evaluate_case(p4b_overflow_trace(),{},'cloud_queue_overflow',profile='p4b')['passed']
    for bad in (dict(producer='rslidar'),dict(burst=True),dict(gap_at=3_000_000_000),dict(gap_at=1_500_000_000),
                dict(previous_at=1_200_000_000),dict(pauses=2),dict(pauses=0)):
        assert not evaluate_case(p4b_overflow_trace(**bad),{},'cloud_queue_overflow',profile='p4b')['passed'],bad


def test_p4a_overflow_evaluation_unchanged():
    from .cases import evaluate_case
    from .test_report_offline import clean_trace
    trace=clean_trace()+[dict(kind='fault',name='cloud_queue_overflow',at_ns=1,applied=True,recovered=True,mechanism='consumer_gap'),
                         dict(kind='derived_cloud_burst',at_ns=2,source_id='cloud',source_instance='i',generation='1'),dict(kind='consumer_pause',node='loc_trust',at_ns=1)]
    trace[3]['gaps']=[dict(at_ns=2,stream=['loc_trust','cloud_execution','cloud','i','1'])]
    assert evaluate_case(trace,{},'cloud_queue_overflow')['passed']
    assert not evaluate_case(trace,{},'cloud_queue_overflow',profile='p4b')['passed']


def test_overflow_triggers_by_profile():
    assert faults.overflow_triggers('p4a')==('overflow.trigger','burst.trigger')
    assert faults.overflow_triggers('p4b')==('overflow.trigger',)


def test_p4b_overflow_records_expected_disarm_without_failing():
    # 800 ms > the 500 ms localization max_age: cmd_gate revokes arm (authority_expired). Recorded, not a failure.
    from .cases import evaluate_case
    trace=p4b_overflow_trace()+[dict(kind='watchdog_observed',fault='cloud_queue_overflow',at_ns=1_600_000_000,mechanism='local_authority_deadline',actor='gate')]
    result=evaluate_case(trace,{},'cloud_queue_overflow',profile='p4b')
    assert result['passed'] and result['side_effects']==[dict(mechanism='local_authority_deadline',actor='gate',at_ns=1_600_000_000)]
    assert evaluate_case(p4b_overflow_trace(),{},'cloud_queue_overflow',profile='p4b')['side_effects']==[]


def test_localization_watchdog_names_gate_and_driver_latches():
    events=[dict(kind='gate_state',at_ns=5,payload=dict(execution=dict(armed=False,reason='localization_invalid'))),
            dict(kind='gate_state',at_ns=6,payload=dict(execution=dict(armed=False,reason='authority_expired'))),
            dict(kind='authority_transition',at_ns=7,reason='unsafe_feedback',mechanism='unsafe_feedback'),
            dict(kind='gate_state',at_ns=8,payload=dict(execution=dict(armed=False,reason='localization_invalid'))),
            dict(kind='gate_state',at_ns=1,payload=dict(execution=dict(armed=False,reason='localization_invalid')))]
    assert faults.localization_observations(events,since=2)==[dict(actor='cmd_gate',mechanism='localization_invalid',at_ns=5),
        dict(actor='cmd_gate',mechanism='authority_expired',at_ns=6),dict(actor='driver',mechanism='unsafe_feedback',at_ns=7)]
    # P4A's attribution is unchanged: authority_expired stays the gate's local_authority_deadline
    assert [o['mechanism'] for o in faults.watchdog_observations(events,since=2)]==['local_authority_deadline']


def test_relocalization_pose_is_offset_along_heading():
    import math
    x,y,yaw=faults.wrong_pose(dict(x=1.,y=2.,yaw=.5),dict(xy_m=.6,yaw_deg=25.))
    assert (x,y)==pytest.approx((1+.6*math.cos(.5),2+.6*math.sin(.5))) and yaw==pytest.approx(.5+math.radians(25))


def test_estimator_identities_and_recovery_set():
    assert faults.NODE_PATTERNS['super_lio']==('super_lio_dora_node',) and faults.NODE_PATTERNS['hdl']==('hdl_localization_dora_node',)
    assert faults.SILENT_TRIGGERS=={'lidar_silent':'lidar-silent.trigger','imu_silent':'imu-silent.trigger'}
    from .cases import PAUSED_INPUTS
    assert PAUSED_INPUTS['pause_super_lio']=='super_lio' and PAUSED_INPUTS['pause_hdl']=='hdl'


def test_lidar_silent_restarts_the_graph_after_the_stop(monkeypatch):
    # User decision 2026-12-05: no same-graph recovery after the LiDAR silence; prove the stop, then restart the graph.
    calls=[]
    class Case:
        def value(self,reply):return reply
        def native(self,op,**kw):calls.append((op,kw.get('task_id')));return {}
        def recover_graph(self,request_id,task_id):calls.append(('recover_graph',request_id,task_id))
    monkeypatch.setattr(faults,'delay',lambda case,seconds:calls.append(('delay',seconds)))
    monkeypatch.setattr(faults,'recover_localization',lambda case,task,since,operator_pose=None:calls.append(('recover_localization',task,since,operator_pose)))
    faults.after_silence(Case(),'lidar_silent','old','req',7)
    assert calls==[('delay',2.),('stopped','old'),('recover_graph','req','old')]
    calls.clear();faults.after_silence(Case(),'imu_silent','old','req',7,operator_pose=(1.,2.,.3))
    assert calls==[('recover_localization','old',7,(1.,2.,.3))]


def test_recover_localization_opens_a_new_session_after_rearm(monkeypatch):
    # P4B shakedown 3: rearm advances the control epoch and clears the owner, so the old session's claim no longer
    # authorizes a submit (NO_CONTROL); like every P4A rearm path, recovery must open (claim) a new session first.
    calls=[]
    class Case:
        prepared=type('P',(),{'config':dict(budgets_ns=dict(startup=20_000_000_000,task=180_000_000_000),routes=dict(straight=[0.91,0.26,0.05]))})()
        deadline=float('inf')
        def observe(self,kind,**kw):calls.append(kind)
        def rearm(self):calls.append('rearm');return 3
        def motion(self,goal):return dict(goal=goal)
        def value(self,reply):return reply
        def native(self,op,**kw):
            calls.append(op)
            if op=='submit':return dict(submission=dict(kind='accepted',value=dict(task_id='new')))
            if op=='wait_task':return dict(phase='succeeded')
            return {}
    monkeypatch.setattr(faults,'localization_valid_since',lambda case,since,timeout,operator_pose=None:dict(at_ns=5))
    faults.recover_localization(Case(),'old',1)
    assert calls.index('rearm')<calls.index('open')<calls.index('submit')


# imu_silent recovery (user decision 2026-12-05, P4B shakedown 6): after the silence loc_refine waits in a global solve
# ("no initial pose") that may not converge; the operator re-sends the last verified pose before the fault, once.
class TrustTail:
    def __init__(self,batches):self.batches=list(batches)
    def poll(self):return self.batches.pop(0) if self.batches else []


def trust(at,valid=False,status=2,reason=None):
    return dict(kind='source_receive',port='trust',at_ns=at,valid=valid,trust_status=status,reason=reason)


class RecoveryCase:
    description=dict(roster=dict(navcmd='nav-instance'))
    prepared=type('P',(),{'yaml':Path('/nonexistent/dataflow.yml')})()
    def __init__(self):self.sent=[];self.observed=[]
    def until(self,timeout,check):
        for _ in range(20):
            got=check()
            if got is not None:return got
        raise TimeoutError
    def udp(self,endpoint,op,params):self.sent.append((endpoint,op,params));return dict(reset_ref=dict(source_id='navcmd',seq='9'))
    def observe(self,kind,**kw):self.observed.append((kind,kw))


def test_imu_silence_recovery_resends_the_last_verified_pose_once_on_no_initialpose(monkeypatch):
    batches=[[trust(5,reason='localization:no_initialpose'),trust(11,reason='localization:converging')],
             [trust(12,reason='localization:no_initialpose'),trust(13,reason='localization:no_initialpose')],
             [trust(14,reason='localization:converging')],[trust(15,True,0)]]
    monkeypatch.setattr(faults,'TailEvents',lambda path:TrustTail(batches))
    case=RecoveryCase()
    assert faults.localization_valid_since(case,10,1,operator_pose=(1.,2.,.3))['at_ns']==15
    ((endpoint,op,params),)=case.sent
    assert (endpoint,op)==('operator','initialpose') and (params['x'],params['y'],params['yaw'])==(1.,2.,.3)
    ((kind,kw),)=case.observed
    assert kind=='operator_initialpose' and kw['reset_ref']==dict(source_id='navcmd',seq='9') and kw['pose']==[1.,2.,.3]


@pytest.mark.parametrize('pose,batches',[
    (None,[[trust(12,reason='localization:no_initialpose')],[trust(15,True,0)]]),        # other faults: never
    ((1.,2.,.3),[[trust(5,reason='localization:no_initialpose')],[trust(15,True,0)]]),  # before the silence ended
    ((1.,2.,.3),[[trust(12,reason='localization:converging')],[trust(15,True,0)]]),     # no "no initial pose"
])
def test_no_operator_pose_without_no_initialpose_after_the_silence(monkeypatch,pose,batches):
    monkeypatch.setattr(faults,'TailEvents',lambda path:TrustTail(batches))
    case=RecoveryCase()
    assert faults.localization_valid_since(case,10,1,operator_pose=pose)['at_ns']==15 and case.sent==[]


def test_operator_pose_is_taken_only_before_the_imu_silence():
    class Case:
        reads=0
        def verified_state(self):self.reads+=1;return dict(x=1.,y=2.,yaw=.3,valid=True)
    case=Case()
    assert faults.pose_before_fault(case,'imu_silent')==(1.,2.,.3) and case.reads==1
    for name in ('lidar_silent','pause_hdl','relocalization_reset'):assert faults.pose_before_fault(case,name) is None
    assert case.reads==1


# P4B batch 1 cloud_queue_overflow r0: the 800 ms pause outlasts the gate's local authority deadline, so the gate disarmed
# at +544 ms and the gateway's revoke confirmed a stop window starting at +771 ms, before loc_trust resumed and saw the
# gap (+812 ms). The case's own recovery stop (fault-stop) was confirmed at +1.59 s, its window after the gap. Design
# §18: the recovery stop window must follow the gap. Decision 2026-12-06 (recommended, no-pause): the recovery windows
# are those of fences confirmed after the recorded recovery stop request; windows of the expected disarm may start earlier.
def disarm_window(first_lower=1_770_000_000):
    return role_windows(dict(kind='stop_window',ack_ns=1_750_000_000,receipt_ns=1_760_000_000,first_lower_ns=first_lower,first_upper_ns=first_lower,
                             last_lower_ns=2_400_000_000,max_gap_ns=2,gap_limit_ns=2,required_window_ns=5,contiguous=True),fence_seq='4')


def test_p4b_overflow_window_of_the_expected_disarm_may_start_before_the_gap():
    from .cases import evaluate_case
    result=evaluate_case(p4b_overflow_trace()+disarm_window(),{},'cloud_queue_overflow',profile='p4b')
    assert result['passed'],result['errors']


@pytest.mark.parametrize('trace,error',[
    (p4b_overflow_trace(recovery_stop=1_700_000_000)+disarm_window(),'stop window crosses overflow gap'),  # recovery window starts before the gap
    (p4b_overflow_trace(recovery_stop=None),'recovery stop window unproven'),           # no recovery stop recorded
    (p4b_overflow_trace(recovery_stop=3_100_000_000),'recovery stop window unproven'),  # no fence confirmed after it
    (p4b_overflow_trace(recovery_stop=400_000_000),'recovery stop window unproven'),    # recorded before the fault
])
def test_p4b_overflow_recovery_window_must_follow_the_gap(trace,error):
    from .cases import evaluate_case
    assert error in evaluate_case(trace,{},'cloud_queue_overflow',profile='p4b')['errors']


# User review of the batch 1 fix (2026-12-06): W2 is the recovery stop's fence, correlated by a gate ack at or after the
# recorded recovery_stop_requested_at_ns; all three gate feedback roles of it must be present and each must start
# strictly after the overflow gap, and the request itself must follow the gap.
@pytest.mark.parametrize('trace,error',[
    (p4b_overflow_trace(roles=('system','linear_motion')),'recovery stop window roles incomplete'),
    (p4b_overflow_trace(roles=('system',)),'recovery stop window roles incomplete'),
    (p4b_overflow_trace(recovery_fence=False),'recovery stop window unproven'),   # acked before the request, received after it
    (p4b_overflow_trace(requested_field=False),'recovery stop window unproven'),  # request time not recorded
    (p4b_overflow_trace(recovery_stop=1_800_000_000),'recovery stop requested before the overflow gap'),
])
def test_p4b_overflow_correlates_all_three_roles_of_the_recovery_stop_window(trace,error):
    from .cases import evaluate_case
    assert error in evaluate_case(trace,{},'cloud_queue_overflow',profile='p4b')['errors']


def test_p4b_overflow_any_role_of_the_recovery_window_before_the_gap_crosses_it():
    from .cases import evaluate_case
    trace=p4b_overflow_trace()+[dict(w,first_lower_ns=1_840_000_000) for w in role_windows(dict(p4b_overflow_trace()[6]),('yaw_motion',))]
    assert 'stop window crosses overflow gap' in evaluate_case(trace,{},'cloud_queue_overflow',profile='p4b')['errors']


def test_evidence_names_the_role_and_fence_of_each_stop_window():
    from .evidence import normalized_event
    stamp=lambda v:dict(clock_domain='b',uncertainty_ns='0',value_ns=str(v))
    role=lambda seq:dict(first_seq=str(seq),last_seq=str(seq+4),first_timestamp=stamp(10),last_timestamp=stamp(20),max_gap_ns='3')
    event=dict(kind='verified_stop',window=dict(
        fence=dict(receipt_ns='7',ack=dict(ack_at_ns='6',fence_seq='9',applied_fence_seq='9',request=dict(operation_id='fence-x',kind='revoke'))),
        evidence=dict(sampled_at=stamp(15),confirmed_at=stamp(30)),roles={r:role(k) for k,r in enumerate(FEEDBACK_ROLES)}))
    fixture=dict(feedback={r:dict(max_gap_ns=50) for r in FEEDBACK_ROLES},budgets_ns=dict(stop_window=5))
    windows=list(normalized_event(event,fixture))
    assert sorted(w['role'] for w in windows)==sorted(FEEDBACK_ROLES)
    assert {(w['fence_seq'],w['operation_id']) for w in windows}=={('9','fence-x')}


# P4B batch 2 (2026-12-06): faults.py recorded recovery_stop, but evidence.normalized_event did not pass it through, so
# every overflow attempt failed 'recovery stop window unproven'. The tests above feed already-normalized events.
def test_collected_evidence_keeps_the_recorded_recovery_stop_request(tmp_path):
    import json
    from .evidence import collect_evidence
    stop=dict(at_ns=179480162672923,kind='recovery_stop',name='cloud_queue_overflow',recovery_stop_requested_at_ns=179480162672923)
    (tmp_path/'case-evidence').mkdir();(tmp_path/'case-evidence/events.jsonl').write_text(json.dumps(stop)+'\n')
    assert [e for e in collect_evidence(tmp_path,{}) if e.get('kind')=='recovery_stop']==[stop]


def test_every_recorded_observation_the_evaluator_reads_reaches_it():
    import re
    from .evidence import normalized_event
    here=Path(__file__).parent
    observed={k for p in here.glob('*.py') if not p.name.startswith('test_') for k in re.findall(r"\.observe\(\s*'([a-z_]+)'",p.read_text())}
    selected=set(re.findall(r"select\('([a-z_]+)'\)",(here/'cases.py').read_text()))
    assert 'recovery_stop' in observed&selected
    for kind in sorted(observed&selected):
        event=dict(kind=kind,at_ns=1,name='x')
        assert list(normalized_event(event,{}))==[event],kind


# P4B batch 1 old_task_after_successor r1 (2026-12-06): a 7.5 s startup stop barrier grew the navcmd trace past 1 MiB
# before the first renewal; TailEvents' first poll reads at most 1 MiB, so the case found no issued renewal. The case
# drains the trace before taking the old task's renewal.
def test_old_task_captures_a_renewal_issued_past_the_first_mib_of_the_navcmd_trace(tmp_path,monkeypatch):
    from .test_stop_namespace_offline import make_case
    import json
    case,gateway,observed=make_case(tmp_path,monkeypatch)
    trace=tmp_path/'graph/trace/navcmd/events.jsonl';trace.parent.mkdir(parents=True)
    filler=json.dumps(dict(kind='source_receive',node='navcmd',port='chassis',at_ns=1))+'\n'
    renew=dict(kind='source_send',node='navcmd',port='execution_control',payload=dict(op='renew',params=dict(task_id='old',sequence='3')))
    trace.write_text(filler*(1_100_000//len(filler))+json.dumps(renew)+'\n'+filler*10)
    class Cancelled(Exception):pass
    native=case.native
    def stop_at_cancel(op,**p):
        if op=='cancel':raise Cancelled
        return native(op,**p)
    case.native=stop_at_cancel
    with pytest.raises(Cancelled):faults.run_fault(case,'old_task_after_successor')


class ScriptedTail:
    """TailEvents stand-in: each poll returns the next scripted batch (the first poll, before the trigger, returns [])."""
    def __init__(self,batches,order):self.batches=list(batches);self.order=order;self.recent=[]
    def poll(self):
        if not self.batches:return []
        batch=self.batches.pop(0)
        for e in batch:
            if e.get('port')=='cloud_execution' and e.get('at_ns',0)>=1_800:self.order.append('post_pause_cloud_receive')
        return batch


def overflow_case(tmp_path,monkeypatch,trust_batches):
    from .test_stop_namespace_offline import make_case
    case,gateway,observed=make_case(tmp_path,monkeypatch)
    case.prepared.manifest=dict(profile='p4b');case.owner=SimpleNamespace(monitor_host=lambda:None)
    order=[];native=case.native;observe=case.observe
    case.native=lambda op,**p:(order.append(op),native(op,**p))[1]
    case.observe=lambda kind,**v:(order.append(kind),observe(kind,**v))[1]
    tails={'receive.jsonl':ScriptedTail([[],*trust_batches],order)}
    monkeypatch.setattr(faults,'TailEvents',lambda path:tails.get(__import__('pathlib').Path(path).name,ScriptedTail([],order)) if 'loc_trust' in str(path) else ScriptedTail([],order))
    return case,observed,order


CLOUD=dict(kind='receive',node='loc_trust',port='cloud_execution',source_id='super_lio')


# P4B batch 1 review (2026-12-06): the recovery stop must not race the pause/resume boundary. After the 800 ms loc_trust
# pause the fault waits for loc_trust's first cloud receive at or after the pause end (the receive that reveals the
# overflow gap) instead of a fixed 1 s delay, and records the recovery stop request only after it.
def test_p4b_overflow_requests_the_recovery_stop_after_the_first_cloud_receive_after_the_pause(tmp_path,monkeypatch):
    case,observed,order=overflow_case(tmp_path,monkeypatch,[[dict(kind='consumer_pause',node='loc_trust',at_ns=1_000,pause_ns=800)],
                                                             [dict(CLOUD,at_ns=900)],[],[dict(CLOUD,at_ns=1_812)]])
    faults.run_fault(case,'cloud_queue_overflow')
    assert order.index('post_pause_cloud_receive')<order.index('recovery_stop')<order.index('stop')
    (stop,)=[v for kind,v in observed if kind=='recovery_stop']
    assert type(stop['recovery_stop_requested_at_ns']) is int
    (receive,)=[v for kind,v in observed if kind=='overflow_gap_receive']
    assert receive['at_ns']==1_812 and receive['pause_end_ns']==1_800


def test_p4b_overflow_without_a_cloud_receive_after_the_pause_fails_the_case(tmp_path,monkeypatch):
    case,observed,order=overflow_case(tmp_path,monkeypatch,[[dict(kind='consumer_pause',node='loc_trust',at_ns=1_000,pause_ns=800)],
                                                             [dict(CLOUD,at_ns=900)]])
    case.deadline=__import__('time').monotonic()+1
    with pytest.raises(RuntimeError,match='no loc_trust cloud receive after the pause'):faults.run_fault(case,'cloud_queue_overflow')
    assert 'stop' not in order


def test_fault_records_the_recovery_stop_request_before_issuing_it(tmp_path,monkeypatch):
    from .test_stop_namespace_offline import make_case
    case,gateway,observed=make_case(tmp_path,monkeypatch)
    order=[];native=case.native;observe=case.observe
    case.native=lambda op,**p:(order.append(op),native(op,**p))[1]
    case.observe=lambda kind,**v:(order.append(kind),observe(kind,**v))[1]
    faults.run_fault(case,'kill_gateway')
    assert order.index('recovery_stop')<order.index('stop') and order.index('open_unclaimed')<order.index('recovery_stop')
    (stop,)=[v for kind,v in observed if kind=='recovery_stop']
    assert stop['name']=='kill_gateway' and type(stop['at_ns']) is int
