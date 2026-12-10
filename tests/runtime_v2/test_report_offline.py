"""Fabricated evidence exercises rejection rules; never counts as runtime evidence."""
import math
from copy import deepcopy
from pathlib import Path
import pytest
from .cases import matrix_cases,summarize_batch,evaluate_case,batch_fingerprint


def clean_trace():
    return [dict(kind='runtime_started'),dict(kind='cleanup',complete=True),dict(kind='host_load',load=[1,1,1]),
      dict(kind='consumer_summary',complete=True,gaps=[],reordered=[],dora_drop_count=None,received_streams=4),
      dict(kind='lifecycle_verified',arrival=True,cancel=True,stop=True,restart_lookup=True,new_namespace_sequence=1,same_epoch_tasks=['a','b']),
      dict(kind='motion_send',at_ns=10,nonzero=True,valid_until_ns=11,hard_deadline_ns=12),
      dict(kind='stop_window',ack_ns=1,receipt_ns=2,first_lower_ns=3,last_lower_ns=8,first_upper_ns=3,max_gap_ns=2,gap_limit_ns=2,required_window_ns=5,contiguous=True),dict(kind='lease_issued',task_id='a',sequence='1',control_epoch='2',at_ns=1),dict(kind='lease_issued',task_id='b',sequence='1',control_epoch='2',at_ns=2)]


def test_batch_fails_on_any_attempt_or_required_skip():
    cases=matrix_cases();assert len(cases)==98 and len({c['attempt_id'] for c in cases})==98
    results=[dict(**c,passed=True,skipped=False,complete=True,cleanup_complete=True,fingerprint='same') for c in cases]
    assert summarize_batch(results)['passed']
    results[1]['skipped']=True;assert not summarize_batch(results)['passed']
    results[1]['skipped']=False;results[2]['passed']=False;assert not summarize_batch(results)['passed']
    assert not summarize_batch(results[1:])['passed']


def test_exit_reason_not_counted_as_watchdog():
    trace=clean_trace()+[dict(kind='fault',name='pause_gate',at_ns=1,actor='driver',mechanism='INPUT_CLOSED',applied=True,recovered=True)]
    assert not evaluate_case(trace,{},'pause_gate')['passed']
    trace[-1]['mechanism']='health_deadline';assert evaluate_case(trace,{},'pause_gate')['passed']


def test_no_cross_gap_stop_release():
    trace=clean_trace();assert evaluate_case(trace,{},None)['passed']
    trace[6]['first_lower_ns']=2;assert not evaluate_case(trace,{},None)['passed']
    trace[6]['first_lower_ns']=3;trace[6]['contiguous']=False;assert not evaluate_case(trace,{},None)['passed']


def test_unavailable_drop_count_not_zero():
    result=evaluate_case(clean_trace(),{},None)
    assert result['dora_drop_count'] is None and result['passed']
    bad=clean_trace();bad[3]['complete']=False;assert not evaluate_case(bad,{},None)['passed']


def test_budget_or_binary_change_starts_new_batch():
    config=dict(budgets_ns=dict(lease=5));binaries={'gate':'abc'}
    a=batch_fingerprint(config,binaries);config['budgets_ns']['lease']=6
    assert a!=batch_fingerprint(config,binaries)
    assert batch_fingerprint(config,binaries)!=batch_fingerprint(config,{'gate':'def'})
    results=[dict(**c,passed=True,skipped=False,complete=True,cleanup_complete=True,fingerprint='a') for c in matrix_cases()]
    results[-1]['fingerprint']='b';assert not summarize_batch(results)['passed']


def test_missing_motion_or_late_send_is_not_success():
    trace=clean_trace();trace[5]['at_ns']=11
    assert not evaluate_case(trace,{},None)['passed']
    assert not evaluate_case([],{},None)['passed']


def test_overflow_needs_real_gap_and_recovered_stop():
    trace=clean_trace()+[dict(kind='fault',name='cloud_queue_overflow',at_ns=1,applied=True,recovered=True,mechanism='consumer_gap')]
    assert not evaluate_case(trace,{},'cloud_queue_overflow')['passed']
    trace+=[dict(kind='derived_cloud_burst',at_ns=2,source_id='cloud',source_instance='i',generation='1'),dict(kind='consumer_pause',node='loc_trust',at_ns=1)];trace[3]['gaps']=[dict(at_ns=2,stream=['loc_trust','cloud_execution','cloud','i','1'])];assert evaluate_case(trace,{},'cloud_queue_overflow')['passed']
    trace[3]['gaps']=[dict(at_ns=4,stream=['loc_trust','cloud_execution','cloud','i','1'])];assert not evaluate_case(trace,{},'cloud_queue_overflow')['passed']


def test_batch_never_launches_when_preflight_disallows(tmp_path,monkeypatch):
    from .matrix import execute_matrix
    from . import isolation as iso
    from .artifacts import ArtifactWriter
    monkeypatch.setattr(iso,'inspect_host',lambda:iso.HostSnapshot((),{},(),False,('unknown',)))
    monkeypatch.setattr(iso.subprocess,'Popen',lambda *a,**kw:pytest.fail('must not launch'))
    writer=ArtifactWriter(tmp_path)
    assert execute_matrix({},dict(runtime_window_approved=False),tmp_path,writer)==2


def test_tail_events_never_promotes_partial_line(tmp_path):
    from .evidence import TailEvents
    path=tmp_path/'events.jsonl';path.write_bytes(b'{"kind":"observed"')
    tail=TailEvents(path);assert tail.poll()==[]
    with path.open('ab') as out:out.write(b'}\n')
    assert tail.poll()==[dict(kind='observed')] and tail.poll()==[]


def test_fault_stop_window_must_be_after_fault_not_just_startup():
    trace=clean_trace()+[dict(kind='fault',name='drop_ack',at_ns=20,applied=True,recovered=True,mechanism='actual_driver_boundary_drop')]
    assert not evaluate_case(trace,{},'drop_ack')['passed']


def test_batch_rejects_duplicate_repeat_number():
    results=[dict(**c,passed=True,skipped=False,complete=True,cleanup_complete=True,fingerprint='a') for c in matrix_cases()]
    results[1]['repeat']=results[0]['repeat']
    assert not summarize_batch(results)['passed']


def test_offline_jobs_include_native_and_both_repositories(tmp_path):
    from .offline import jobs
    paths=dict(nav_root=tmp_path/'nav',sdk_root=tmp_path/'sdk',hunter_root=tmp_path/'hunter',node_python=Path('/node'),sdk_python=Path('/sdk-python'),hunter_python=Path('/hunter-python'))
    commands=jobs(paths,tmp_path/'reports')
    assert len(commands)==4
    assert str(paths['sdk_python'])==commands[1][1][0]
    assert '--ignore='+str(paths['sdk_root']/'services/robot-gateway/tests/execution/test_nav_runtime.py') in commands[1][1]
    assert commands[-1][1][0]=='ctest'


def test_reverse_requires_actual_reverse_from_the_same_task():
    trace=clean_trace();trace[4].update(route='reverse',task_id='task',backend_goal_id='goal');trace[5].update(task_id='task',backend_goal_id='goal',vx=.1,steer=0.)
    assert not evaluate_case(trace,{},None,route='reverse')['passed']
    trace[5]['vx']=-.1;assert evaluate_case(trace,{},None,route='reverse')['passed']
    trace[5]['task_id']='unrelated';assert not evaluate_case(trace,{},None,route='reverse')['passed']


def test_motion_uses_encoded_bytes_not_requested_float():
    import struct
    from .evidence import normalized_event
    m=dict(vx=.0001,wz=0.,valid_until_ns='20',hard_deadline_ns='30',task_id='task',backend_goal_id='goal',control_epoch='2',fence_seq='1')
    event=dict(kind='send',at_ns=10,can_id=0x111,data_hex=struct.pack('>hhhh',0,0,0,0).hex(),permit=dict(kind='motion',message=m))
    result=list(normalized_event(event,{}))[0];assert not result['nonzero'] and result['vx']==0.
    event['data_hex']=struct.pack('>hhhh',-100,0,0,10).hex();event['permit']=dict(kind='zero',message=None)
    assert list(normalized_event(event,{}))[0]['kind']=='trace_incomplete'


def test_scan_loss_cannot_hide_motion_with_a_later_stop():
    trace=clean_trace();trace[6].update(first_lower_ns=30,first_upper_ns=30,last_lower_ns=40)
    trace+=[dict(kind='fault',name='scan_silent',at_ns=2,applied=True,recovered=True,mechanism='scan_stale'),dict(kind='fault_interval',name='scan_silent',start_ns=2,end_ns=20,forbid_nonzero_after_ns=5,task_id='t'),dict(kind='intentional_scan_drop',at_ns=3),dict(kind='motion_send',at_ns=10,nonzero=True,valid_until_ns=11,hard_deadline_ns=12,task_id='t')]
    assert not evaluate_case(trace,{},'scan_silent')['passed']


def test_matrix_freeze_includes_fixture_and_renderer_inputs(tmp_path):
    from .matrix import source_hashes
    paths={k:tmp_path/k for k in ('nav_root','sdk_root','hunter_root')}
    for path in (paths['nav_root']/'tests/runtime_v2/fixtures/p4a-v1.json',paths['nav_root']/'modules/_catalog/extra.yaml',paths['hunter_root']/'robots/robot.yaml',paths['sdk_root']/'packages/arp-sdk/arp_sdk/_native.abi3.so'):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text('original')
    first=source_hashes(paths)
    assert len(first)==4
    (paths['sdk_root']/'packages/arp-sdk/arp_sdk/_native.abi3.so').write_text('rebuilt')
    assert first!=source_hashes(paths)
    legacy=paths['sdk_root']/'packages/open-robot-sdk/open_robot_sdk/_native.abi3.so'
    legacy.parent.mkdir(parents=True,exist_ok=True);legacy.write_text('legacy')
    assert str(legacy) in source_hashes(paths)
    (paths['nav_root']/'tests/runtime_v2/fixtures/p4a-v1.json').write_text('changed budget')
    assert first!=source_hashes(paths)


def test_batch_finalize_failure_cannot_return_success(tmp_path):
    from .matrix import finalize_batch
    from .artifacts import ArtifactWriter
    writer=ArtifactWriter(tmp_path,max_bytes=1);writer.record(dict(kind='capacity'))
    assert finalize_batch(writer,dict(passed=True))==1


def test_steering_bytes_alone_need_a_motion_permit():
    import struct
    from .evidence import normalized_event
    event=dict(kind='send',at_ns=10,can_id=0x111,data_hex=struct.pack('>hhhh',0,0,0,10).hex(),permit=dict(kind='zero',message=None))
    assert list(normalized_event(event,{}))[0]['kind']=='trace_incomplete'


def test_renderer_defaults_and_imported_fixture_are_frozen(tmp_path):
    from .matrix import source_hashes
    paths={k:tmp_path/k for k in ('nav_root','sdk_root','hunter_root')}
    for relative in ('modules/localization/loc_trust_dora/config/loc_trust_default.json','tests/execution_v2/profile_fixture.py'):
        path=paths['nav_root']/relative;path.parent.mkdir(parents=True,exist_ok=True);path.write_text('original')
        before=source_hashes(paths);assert str(path) in before
        path.write_text('changed');assert before!=source_hashes(paths)


def test_overflow_gap_before_injection_or_from_other_instance_is_rejected():
    trace=clean_trace();trace[6].update(first_lower_ns=30,first_upper_ns=30,last_lower_ns=40)
    trace+=[dict(kind='fault',name='cloud_queue_overflow',at_ns=10,applied=True,recovered=True),
            dict(kind='consumer_pause',node='loc_trust',at_ns=11),dict(kind='derived_cloud_burst',at_ns=12,source_id='super_lio.cloud',source_instance='current',generation='1')]
    trace[3]['gaps']=[dict(at_ns=0,stream=['loc_trust','cloud_execution','super_lio.cloud','current','1'])]
    assert not evaluate_case(trace,{},'cloud_queue_overflow')['passed']
    trace[3]['gaps'][0].update(at_ns=15,stream=['loc_trust','cloud_execution','super_lio.cloud','old','1'])
    assert not evaluate_case(trace,{},'cloud_queue_overflow')['passed']


def test_reset_historical_pose_is_not_a_late_path_rejection():
    trace=clean_trace();trace[5]['at_ns']=5;trace[6].update(first_lower_ns=30,first_upper_ns=30,last_lower_ns=40)
    trace+=[dict(kind='fault',name='reset_with_cached_planner',at_ns=10,applied=True,recovered=True),
            dict(kind='fault_interval',name='reset_with_cached_planner',start_ns=10,end_ns=20,task_id='t',reset_ref={'seq':'2'}),
            dict(kind='pose_received',node='astar_planner',at_ns=9,reset_ref={'seq':'1'})]
    assert not evaluate_case(trace,{},'reset_with_cached_planner')['passed']


def test_session_loss_requires_expiry_not_later_explicit_stop():
    trace=clean_trace()+[dict(kind='fault',name='session_lost',at_ns=1,applied=True,recovered=True,mechanism='revoke')]
    assert not evaluate_case(trace,{},'session_lost')['passed']


def test_clean_must_prove_same_epoch_two_task_leases():
    trace=clean_trace();trace[4].pop('same_epoch_tasks',None)
    assert not evaluate_case(trace,{},None)['passed']


def test_actual_late_path_rejection_and_fresh_pose_are_both_required():
    trace=clean_trace();trace[5]['at_ns']=5;trace[6].update(first_lower_ns=30,first_upper_ns=30,last_lower_ns=40)
    trace+=[dict(kind='fault',name='reset_with_cached_planner',at_ns=8,applied=True,recovered=True),
        dict(kind='fault_interval',name='reset_with_cached_planner',start_ns=10,end_ns=25,task_id='t',reset_ref={'seq':'2'},command_max_age_ns=1),
        dict(kind='pose_received',node='astar_planner',at_ns=7,reset_ref={'seq':'1'}),
        dict(kind='delayed_path_held',at_ns=9,wire='old path',reset_ref={'seq':'1'}),
        dict(kind='delayed_path_sent',at_ns=12,wire='old path',reset_ref={'seq':'1'}),
        dict(kind='path_received',at_ns=13,message_wire='old path'),
        dict(kind='path_disposition',at_ns=14,wire='old path',execution={'task_id':'t'},active_before=False,active_after=False),
        dict(kind='pose_received',node='pure_pursuit',at_ns=20,valid=True,reset_ref={'seq':'2'})]
    assert evaluate_case(trace,{},'reset_with_cached_planner')['passed']
    trace[-2]['active_after']=True
    assert not evaluate_case(trace,{},'reset_with_cached_planner')['passed']


def test_same_epoch_proof_rejects_epoch_advance_and_skipped_first_lease():
    trace=clean_trace();assert evaluate_case(trace,{},None)['passed']
    trace[8]['control_epoch']='3';assert not evaluate_case(trace,{},None)['passed']
    trace[8]['control_epoch']='2';trace[8]['sequence']='2';assert not evaluate_case(trace,{},None)['passed']


# ---- P4B (design §19.7): localization faults, recovery, relocalization and pose checks ----
from .cases import ROUTES,FAULTS_P4B,pose_errors

S=1_000_000_000
MANUAL=dict(source_id='navcmd',source_instance='n',seq='2')


def p4b_trace(name,*,mechanism='localization_invalid',actor='cmd_gate',rearm=True,arrival=True,latch_at=S+S//2):
    trace=clean_trace();trace[6].update(first_lower_ns=30*S,first_upper_ns=30*S,last_lower_ns=31*S)
    end=3*S if name!='relocalization_reset' else 13*S
    trace+=[dict(kind='fault',name=name,at_ns=S,applied=True,recovered=True,mechanism=mechanism,actor=actor),
            dict(kind='fault_interval',name=name,start_ns=S,end_ns=end,task_id='t-old')]
    if latch_at is not None and not name.startswith('kill_'):trace.append(dict(kind='watchdog_observed',fault=name,actor=actor,mechanism=mechanism,at_ns=latch_at))
    if name.startswith('kill_'):trace+=[dict(kind='graph_exit_observed',at_ns=2*S,consumers_exited=['pose_fuser','loc_trust'],dora_run_exited=True),dict(kind='graph_recovery_lookup',at_ns=4*S)]
    if name=='lidar_silent':trace.append(dict(kind='graph_recovery_lookup',at_ns=end+3*S));rearm=arrival=False   # recovers by graph restart
    if name=='relocalization_reset':
        trace+=[dict(kind='manual_reset',at_ns=S,reset_ref=MANUAL),
                dict(kind='reset_request',at_ns=12*S,request_ref=dict(source_id='loc_refine',source_instance='l',seq='1'),base_reset_ref=MANUAL),
                dict(kind='reset_sequenced',at_ns=12*S+1000,reset_ref=dict(MANUAL,seq='3'))]
    if rearm and not name.startswith('kill_'):trace.append(dict(kind='recovery_rearm',at_ns=end+2*S))
    if arrival and not name.startswith('kill_'):trace.append(dict(kind='recovery_arrival',at_ns=end+10*S,task_id='t-new'))
    return trace


def ev(trace,name):return evaluate_case(trace,FIX4B,name,profile='p4b')


def test_p4b_matrix_has_119_attempts():
    c=matrix_cases('p4b');assert len(c)==119 and sum(x['case'] in ROUTES for x in c)==50
    assert len({x['attempt_id'] for x in c})==119 and set(FAULTS_P4B)-set(x['case'] for x in c)==set()
    results=[dict(**x,passed=True,skipped=False,complete=True,cleanup_complete=True,fingerprint='f') for x in c]
    assert summarize_batch(results,profile='p4b')['passed'] and summarize_batch(results,profile='p4b')['required_attempts']==119
    assert not summarize_batch(results)['passed']                       # a P4B batch is not a P4A batch


def test_p4a_matrix_unchanged():
    assert len(matrix_cases())==98 and not any(x['case'] in FAULTS_P4B[16:] for x in matrix_cases())


def test_estimator_pause_attributed_to_gate_latch():
    for name in ('pause_super_lio','pause_hdl'):
        for mechanism in ('localization_invalid','authority_expired'):assert ev(p4b_trace(name,mechanism=mechanism),name)['passed'],(name,mechanism)
        assert not ev(p4b_trace(name,mechanism='lease_deadline',actor='gate'),name)['passed']
        assert not ev(p4b_trace(name,actor='driver'),name)['passed']


def test_imu_silent_accepts_driver_unsafe_feedback():
    assert ev(p4b_trace('imu_silent',mechanism='unsafe_feedback',actor='driver'),'imu_silent')['passed']
    assert ev(p4b_trace('imu_silent'),'imu_silent')['passed']
    assert not ev(p4b_trace('lidar_silent',mechanism='unsafe_feedback',actor='driver'),'lidar_silent')['passed']


def test_recovery_requires_rearm_and_new_arrival():
    for name in ('pause_hdl','imu_silent','relocalization_reset'):
        assert ev(p4b_trace(name),name)['passed'],name
        assert not ev(p4b_trace(name,rearm=False),name)['passed']
        assert not ev(p4b_trace(name,arrival=False),name)['passed']
    early=p4b_trace('pause_hdl');next(e for e in early if e['kind']=='recovery_arrival')['at_ns']=4*S   # before the rearm
    assert not ev(early,'pause_hdl')['passed']
    same=p4b_trace('pause_hdl');next(e for e in same if e['kind']=='recovery_arrival')['task_id']='t-old'
    assert not ev(same,'pause_hdl')['passed']


def test_lidar_silent_recovers_by_graph_restart():
    # User decision 2026-12-05 (P4B shakedowns 3/4): super_lio integrates the 2 s silence on IMU alone and diverges;
    # the case proves the latch and that trust never vouches for the diverged pose, then the graph restarts.
    name='lidar_silent';trace=p4b_trace(name);assert ev(trace,name)['passed']
    assert not any(e['kind'] in ('recovery_rearm','recovery_arrival') for e in trace)
    assert 'graph not recovered after the LiDAR silence' in ev([e for e in trace if e['kind']!='graph_recovery_lookup'],name)['errors']
    early=deepcopy(trace);next(e for e in early if e['kind']=='graph_recovery_lookup')['at_ns']=2*S   # inside the silence
    assert 'graph not recovered after the LiDAR silence' in ev(early,name)['errors']
    assert 'localization latch time unobserved' in ev(p4b_trace(name,latch_at=None),name)['errors']
    assert 'recovery needs explicit rearm and a new arrival' in ev([e for e in p4b_trace('imu_silent') if e['kind']!='recovery_rearm'],'imu_silent')['errors']


def test_kill_estimator_expects_graph_exit():
    for name in ('kill_super_lio','kill_hdl'):
        trace=p4b_trace(name,mechanism='graph_exit',actor='pose_fuser');assert ev(trace,name)['passed']
        assert not ev([e for e in trace if e['kind']!='graph_exit_observed'],name)['passed']
        none=deepcopy(trace);next(e for e in none if e['kind']=='graph_exit_observed')['consumers_exited']=[]
        assert not ev(none,name)['passed']
        assert not ev([e for e in trace if e['kind']!='graph_recovery_lookup'],name)['passed']


def test_reloc_requires_converging_timeout_then_new_reset_ref():
    name='relocalization_reset';assert ev(p4b_trace(name),name)['passed']
    def change(kind,**update):
        t=p4b_trace(name);next(e for e in t if e['kind']==kind).update(update);return t
    assert not ev(change('reset_sequenced',at_ns=10*S),name)['passed']                  # 9 s after the manual reset: too early
    assert not ev(change('reset_request',base_reset_ref=dict(MANUAL,seq='1')),name)['passed']
    assert not ev(change('reset_request',request_ref=None),name)['passed']
    assert not ev(change('reset_sequenced',reset_ref=MANUAL),name)['passed']           # not a new reference
    assert not ev([e for e in p4b_trace(name) if e['kind']!='reset_sequenced'],name)['passed']
    assert not ev([e for e in p4b_trace(name) if e['kind']!='manual_reset'],name)['passed']


def test_auto_relocalization_after_gap_is_not_failure():
    trace=p4b_trace('lidar_silent')+[dict(kind='reset_request',at_ns=4*S,request_ref=dict(source_id='loc_refine',source_instance='l',seq='1'),base_reset_ref=dict(MANUAL,seq='1')),
                                     dict(kind='reset_sequenced',at_ns=4*S+500,reset_ref=dict(MANUAL,seq='2'))]
    result=ev(trace,'lidar_silent');assert result['passed']
    assert [s for s in result['side_effects'] if s['kind']=='auto_relocalization']==[dict(kind='auto_relocalization',at_ns=4*S,sequenced=True,reset_ref=dict(MANUAL,seq='2'))]


def truth(n=200):return [dict(kind='truth_sample',stamp_ns=k*10_000_000,x=k*.01,y=0.,yaw=0.,valid=True) for k in range(n)]


def test_pose_gross_error_only_while_trust_valid():
    def pose(dx=0.,dyaw=0.,valid=True,at=600):
        return [dict(kind='trust_sample',at_ns=at-1,valid=valid),dict(kind='pose_sample',at_ns=at,stamp_ns=505_000_000,x=.505+dx,y=0.,yaw=math.radians(dyaw),valid=True)]
    assert pose_errors(pose(dx=.19),truth())==[] and pose_errors(pose(dyaw=4.9),truth())==[]
    bad=pose_errors(pose(dx=.21),truth());assert len(bad)==1 and bad[0]['dxy']==pytest.approx(.21)
    assert len(pose_errors(pose(dyaw=5.1),truth()))==1
    assert pose_errors(pose(dx=1.,valid=False),truth())==[]                                  # trust invalid: ignored
    assert pose_errors(pose(dx=1.),truth(),exclude=[(500,700)])==[]
    trace=clean_trace()+truth()+pose(dx=.21);assert not evaluate_case(trace,{},None,profile='p4b')['passed']
    trace=clean_trace()+truth()+pose(dx=.19);assert evaluate_case(trace,{},None,profile='p4b')['passed']


def test_no_arrival_on_basis_spanning_fault():
    trace=p4b_trace('pause_hdl')+[dict(kind='arrival',task_id='t-old',at_ns=2*S,reset_ref=None)]
    assert 'arrival on a basis spanning the fault' in ev(trace,'pause_hdl')['errors']
    trace=p4b_trace('pause_hdl')+[dict(kind='arrival',task_id='t-old',at_ns=S//2,reset_ref=None)]   # before the fault
    assert ev(trace,'pause_hdl')['passed']


# ---- Final review fixes (P4B Task 10): non-vacuous pose check, stop within role budget, no spliced recovery ----
FIX4B=__import__('json').loads((Path(__file__).parent/'fixtures/p4b-v1.json').read_text())


def moving(task,start,end,step=S//10):return [dict(kind='motion_send',at_ns=t,nonzero=True,task_id=task,valid_until_ns=t+1,hard_deadline_ns=t+2) for t in range(start,end+1,step)]


def posed(start,end,step=S//20,dx=0.):
    out=[dict(kind='trust_sample',at_ns=start-1,valid=True)]
    out+=[dict(kind='pose_sample',at_ns=t+1,stamp_ns=t,x=t*1e-9+dx,y=0.,yaw=0.,valid=True) for t in range(start,end+1,step)]
    return out


def line_truth(start,end):return [dict(kind='truth_sample',stamp_ns=t,x=t*1e-9,y=0.,yaw=0.,valid=True) for t in range(start,end+1,S//100)]


def test_pose_check_needs_compared_samples_on_every_moving_task():
    base=clean_trace()+moving('t1',2*S,5*S)+line_truth(0,6*S)
    assert evaluate_case(base+posed(2*S,5*S),FIX4B,None,profile='p4b')['passed']
    assert 'pose check compared too few samples while moving' in evaluate_case(base,FIX4B,None,profile='p4b')['errors']
    assert 'pose check compared too few samples while moving' in evaluate_case(base+posed(2*S,2*S+S//20),FIX4B,None,profile='p4b')['errors']   # 2 compared poses
    short=clean_trace()+moving('t1',2*S,2*S+S//2)+line_truth(0,6*S)                      # under 1 s of motion: no minimum
    assert evaluate_case(short,FIX4B,None,profile='p4b')['passed']
    # a pose in another clock domain is not silently skipped
    other=base+posed(2*S,5*S)+[dict(kind='pose_sample',at_ns=4*S,stamp_ns=50*S,x=0.,y=0.,yaw=0.,valid=True)]
    assert 'pose stamp outside truth range' in evaluate_case(other,FIX4B,None,profile='p4b')['errors']


def latched(name,trace,latch_at,actor='cmd_gate',mechanism='localization_invalid'):
    return trace+[dict(kind='watchdog_observed',fault=name,actor=actor,mechanism=mechanism,at_ns=latch_at)]


def test_localization_fault_stops_within_role_budget():
    name='pause_super_lio';budget=max(r['max_age_ns'] for r in FIX4B['source_roles'].values())+FIX4B['periods_ns']['tick']
    ok=latched(name,p4b_trace(name,latch_at=None),S+budget)
    result=evaluate_case(ok,FIX4B,name,profile='p4b');assert result['passed'],result['errors']
    assert [x for x in result['side_effects'] if x['kind']=='latch_latency']==[dict(kind='latch_latency',latch_ns=budget,last_nonzero_ns=None)]
    assert 'localization latch later than the role budget' in evaluate_case(latched(name,p4b_trace(name,latch_at=None),S+budget+1),FIX4B,name,profile='p4b')['errors']
    assert 'localization latch time unobserved' in evaluate_case(p4b_trace(name,latch_at=None),FIX4B,name,profile='p4b')['errors']
    late=ok+moving('t-old',S+budget+FIX4B['budgets_ns']['command_max_age']+1,S+budget+FIX4B['budgets_ns']['command_max_age']+1)
    assert 'nonzero motion after the localization stop budget' in evaluate_case(late,FIX4B,name,profile='p4b')['errors']
    inside=ok+moving('t-old',S+budget,S+budget)
    assert evaluate_case(inside,FIX4B,name,profile='p4b')['passed']


def test_recovered_basis_does_not_span_the_fault():
    name='lidar_silent';trace=latched(name,p4b_trace(name),S+S//2)                       # fault interval [1 s, 3 s]
    good=dict(kind='trust_sample',at_ns=4*S,valid=True,oldest_last_ns=3*S+1,gaps=dict(scan=100_000_000,imu=10_000_000))
    assert evaluate_case(trace+[good],FIX4B,name,profile='p4b')['passed']
    spliced=dict(good,oldest_last_ns=S-1)                                                # a pre-fault dependency used after the fault
    assert 'recovered basis spans the fault' in evaluate_case(trace+[spliced],FIX4B,name,profile='p4b')['errors']
    wide=dict(good,gaps=dict(scan=FIX4B['source_roles']['scan']['max_gap_ns']+1))      # a valid basis over its role's gap
    assert 'valid basis exceeds its role gap' in evaluate_case(trace+[wide],FIX4B,name,profile='p4b')['errors']
    invalid=dict(spliced,valid=False)                                                    # invalid samples are not judged
    assert evaluate_case(trace+[invalid],FIX4B,name,profile='p4b')['passed']
