"""Fabricated evidence exercises rejection rules; never counts as runtime evidence."""
from copy import deepcopy
from pathlib import Path
import pytest
from .cases import matrix_cases,summarize_batch,evaluate_case,batch_fingerprint


def clean_trace():
    return [dict(kind='runtime_started'),dict(kind='cleanup',complete=True),dict(kind='host_load',load=[1,1,1]),
      dict(kind='consumer_summary',complete=True,gaps=[],reordered=[],dora_drop_count=None,received_streams=4),
      dict(kind='lifecycle_verified',arrival=True,cancel=True,stop=True,restart_lookup=True,new_namespace_sequence=1),
      dict(kind='motion_send',at_ns=10,nonzero=True,valid_until_ns=11,hard_deadline_ns=12),
      dict(kind='stop_window',ack_ns=1,receipt_ns=2,first_lower_ns=3,last_lower_ns=8,first_upper_ns=3,max_gap_ns=2,gap_limit_ns=2,required_window_ns=5,contiguous=True)]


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
    trace[-1]['first_lower_ns']=2;assert not evaluate_case(trace,{},None)['passed']
    trace[-1]['first_lower_ns']=3;trace[-1]['contiguous']=False;assert not evaluate_case(trace,{},None)['passed']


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
    trace=clean_trace();trace[-2]['at_ns']=11
    assert not evaluate_case(trace,{},None)['passed']
    assert not evaluate_case([],{},None)['passed']


def test_overflow_needs_real_gap_and_recovered_stop():
    trace=clean_trace()+[dict(kind='fault',name='cloud_queue_overflow',at_ns=1,applied=True,recovered=True,mechanism='consumer_gap')]
    assert not evaluate_case(trace,{},'cloud_queue_overflow')['passed']
    trace+=[dict(kind='derived_cloud_burst'),dict(kind='consumer_pause')];trace[3]['gaps']=[dict(at_ns=2,stream=['loc_trust','cloud_execution'])];assert evaluate_case(trace,{},'cloud_queue_overflow')['passed']
    trace[3]['gaps']=[dict(at_ns=4,stream=['loc_trust','cloud_execution'])];assert not evaluate_case(trace,{},'cloud_queue_overflow')['passed']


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
    trace=clean_trace();trace[-1].update(first_lower_ns=30,first_upper_ns=30,last_lower_ns=40)
    trace+=[dict(kind='fault',name='scan_silent',at_ns=2,applied=True,recovered=True,mechanism='scan_stale'),dict(kind='fault_interval',name='scan_silent',start_ns=2,end_ns=20,forbid_nonzero_after_ns=5,task_id='t'),dict(kind='intentional_scan_drop',at_ns=3),dict(kind='motion_send',at_ns=10,nonzero=True,valid_until_ns=11,hard_deadline_ns=12,task_id='t')]
    assert not evaluate_case(trace,{},'scan_silent')['passed']


def test_matrix_freeze_includes_fixture_and_renderer_inputs(tmp_path):
    from .matrix import source_hashes
    paths={k:tmp_path/k for k in ('nav_root','sdk_root','hunter_root')}
    for path in (paths['nav_root']/'tests/runtime_v2/fixtures/p4a-v1.json',paths['nav_root']/'modules/_catalog/extra.yaml',paths['hunter_root']/'robots/robot.yaml',paths['sdk_root']/'packages/open-robot-sdk/open_robot_sdk/_native.abi3.so'):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text('original')
    first=source_hashes(paths)
    assert len(first)==4
    (paths['nav_root']/'tests/runtime_v2/fixtures/p4a-v1.json').write_text('changed budget')
    assert first!=source_hashes(paths)


def test_batch_finalize_failure_cannot_return_success(tmp_path):
    from .matrix import finalize_batch
    from .artifacts import ArtifactWriter
    writer=ArtifactWriter(tmp_path,max_bytes=1);writer.record(dict(kind='capacity'))
    assert finalize_batch(writer,dict(passed=True))==1
