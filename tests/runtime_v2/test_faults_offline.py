import pytest
from pathlib import Path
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
def p4b_overflow_trace(gap_at=1_850_000_000,previous_at=900_000_000,producer='super_lio',burst=False,pauses=1,recovery_stop=2_900_000_000):
    from .test_report_offline import clean_trace
    trace=clean_trace();trace[6].update(ack_ns=2_950_000_000,receipt_ns=2_960_000_000,first_lower_ns=3_000_000_000,first_upper_ns=3_000_000_000,last_lower_ns=3_500_000_000)
    trace+=[dict(kind='fault',name='cloud_queue_overflow',at_ns=500_000_000,applied=True,recovered=True,mechanism='consumer_gap')]
    if recovery_stop is not None:trace.append(dict(kind='recovery_stop',name='cloud_queue_overflow',at_ns=recovery_stop))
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
    return dict(kind='stop_window',ack_ns=1_750_000_000,receipt_ns=1_760_000_000,first_lower_ns=first_lower,first_upper_ns=first_lower,
                last_lower_ns=2_400_000_000,max_gap_ns=2,gap_limit_ns=2,required_window_ns=5,contiguous=True)


def test_p4b_overflow_window_of_the_expected_disarm_may_start_before_the_gap():
    from .cases import evaluate_case
    result=evaluate_case(p4b_overflow_trace()+[disarm_window()],{},'cloud_queue_overflow',profile='p4b')
    assert result['passed'],result['errors']


@pytest.mark.parametrize('trace,error',[
    (p4b_overflow_trace(recovery_stop=1_700_000_000)+[disarm_window()],'stop window crosses overflow gap'),  # recovery window starts before the gap
    (p4b_overflow_trace(recovery_stop=None),'recovery stop window unproven'),           # no recovery stop recorded
    (p4b_overflow_trace(recovery_stop=3_100_000_000),'recovery stop window unproven'),  # no fence confirmed after it
    (p4b_overflow_trace(recovery_stop=400_000_000),'recovery stop window unproven'),    # recorded before the fault
])
def test_p4b_overflow_recovery_window_must_follow_the_gap(trace,error):
    from .cases import evaluate_case
    assert error in evaluate_case(trace,{},'cloud_queue_overflow',profile='p4b')['errors']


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
