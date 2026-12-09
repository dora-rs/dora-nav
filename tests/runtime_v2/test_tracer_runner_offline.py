"""The runtime runner's `tracer` matrix profile (README "Package robots"): fabricated evidence and offline graph
preparation only; nothing here launches Dora or counts as runtime evidence."""
from collections import Counter
import struct
import pytest
from .cases import FAULTS,ROUTES,evaluate_case,faults_for,matrix_cases,routes_for,summarize_batch,O8_STOP_EVIDENCE_NS
from .evidence import normalized_event
from .test_report_offline import clean_trace

MS=1_000_000
TRACER_ROUTES=('straight','curve','final_heading')


def test_the_tracer_matrix_is_its_forward_routes_and_the_p4a_faults_but_the_hybrid_hook():
    assert routes_for('tracer')==TRACER_ROUTES
    assert faults_for('tracer')==tuple(f for f in FAULTS if f!='reset_with_cached_planner')
    cases=matrix_cases('tracer');counts=Counter(c['case'] for c in cases)
    assert len(cases)==75 and len({c['attempt_id'] for c in cases})==75
    assert {r:counts[r] for r in TRACER_ROUTES}=={r:10 for r in TRACER_ROUTES} and not {'reverse','cusp','reset_with_cached_planner'}&set(counts)
    assert all(c['route']=='straight' and c['fault']==c['case'] for c in cases if c['case'] not in TRACER_ROUTES)
    results=[dict(**c,passed=True,skipped=False,complete=True,cleanup_complete=True,fingerprint='a') for c in cases]
    report=summarize_batch(results,profile='tracer');assert report['passed'] and report['required_attempts']==75
    assert not summarize_batch(results[1:],profile='tracer')['passed']


def test_the_hunter_matrices_are_unchanged():
    assert routes_for('p4a')==routes_for('p4b')==ROUTES
    assert len(matrix_cases())==98 and len(matrix_cases('p4b'))==119
    with pytest.raises(ValueError):faults_for('hunter')


def test_the_truth_stream_is_the_robot_imu_doubles():
    truth=dict(kind='source_receive',node='livox',port='plant_truth',source_timestamp=dict(value_ns='5'),truth=dict(pose=dict(x=1.,y=2.,yaw=0.)),valid=True)
    assert [e['kind'] for e in normalized_event(truth,{},truth_node='livox')]==['truth_sample']
    assert list(normalized_event(truth,{}))==[]                 # the Hunter's truth node stays 'imu'
    assert [e['kind'] for e in normalized_event(dict(truth,node='imu'),{})]==['truth_sample']


def motion(v_mm_s,w_mrad_s,task='task',at_ns=10):
    m=dict(valid_until_ns=str(at_ns+1),hard_deadline_ns=str(at_ns+2),task_id=task,backend_goal_id='goal',control_epoch='2',fence_seq='1')
    event=dict(kind='send',at_ns=at_ns,can_id=0x111,data_hex=struct.pack('>hhhh',v_mm_s,w_mrad_s,0,0).hex(),permit=dict(kind='motion',message=m))
    return list(normalized_event(event,{}))[0]


def test_a_motion_send_carries_its_encoded_yaw_rate():
    sent=motion(100,-250);assert sent['nonzero'] and sent['vx']==.1 and sent['yaw_rate']==-.25 and sent['steer']==0.
    assert motion(0,300)['nonzero']                             # a turn in place is motion


def route_trace(route,*sends):
    trace=clean_trace();trace[4].update(route=route,task_id='task',backend_goal_id='goal');del trace[5]
    for event in trace:
        if event['kind']=='stop_window':event['confirmed_upper_ns']=9      # O8: 7 ns after its barrier
    return trace+list(sends)


def test_a_differential_curve_needs_turning_while_driving():
    assert not evaluate_case(route_trace('curve',motion(100,0)),{},None,route='curve',profile='tracer')['passed']
    assert not evaluate_case(route_trace('curve',motion(100,0),motion(0,300,at_ns=12)),{},None,route='curve',profile='tracer')['passed']
    assert evaluate_case(route_trace('curve',motion(100,200)),{},None,route='curve',profile='tracer')['passed']
    other=motion(100,200,task='other');assert not evaluate_case(route_trace('curve',motion(100,0),other),{},None,route='curve',profile='tracer')['passed']
    # The Hunter's curve still needs steering, not a yaw rate.
    assert not evaluate_case(route_trace('curve',motion(100,200)),{},None,route='curve')['passed']


def test_a_differential_final_heading_turns_in_place_after_the_disturbance_without_a_replan():
    disturbed=dict(kind='plant_disturbance',at_ns=20,yaw_delta=.04)
    turn=motion(0,150,at_ns=25)
    assert evaluate_case(route_trace('final_heading',motion(100,0),disturbed,turn),{},None,route='final_heading',profile='tracer')['passed']
    assert not evaluate_case(route_trace('final_heading',motion(100,0),turn),{},None,route='final_heading',profile='tracer')['passed']
    early=motion(0,150,at_ns=15)
    assert not evaluate_case(route_trace('final_heading',early,disturbed,motion(100,0,at_ns=30)),{},None,route='final_heading',profile='tracer')['passed']
    driving=motion(100,150,at_ns=25)
    assert not evaluate_case(route_trace('final_heading',motion(100,0),disturbed,driving),{},None,route='final_heading',profile='tracer')['passed']
    # The Hunter's final heading still needs its replan.
    assert not evaluate_case(route_trace('final_heading',motion(100,0),disturbed,turn),{},None,route='final_heading')['passed']


def window(ack,receipt,confirmed_upper):
    return dict(kind='stop_window',ack_ns=ack,receipt_ns=receipt,first_lower_ns=receipt+1,first_upper_ns=receipt+1,last_lower_ns=receipt+1+190*MS,
                confirmed_upper_ns=confirmed_upper,max_gap_ns=1,gap_limit_ns=2,required_window_ns=190*MS,contiguous=True)


def test_every_tracer_stop_window_meets_o8():
    assert O8_STOP_EVIDENCE_NS==500*MS
    trace=clean_trace();trace[6]=window(10,20,20+O8_STOP_EVIDENCE_NS)
    report=evaluate_case(trace,{},None,profile='tracer');assert report['passed'] and report['stop_evidence_ns']==[O8_STOP_EVIDENCE_NS]
    trace[6]=window(10,20,21+O8_STOP_EVIDENCE_NS)
    report=evaluate_case(trace,{},None,profile='tracer');assert not report['passed'] and 'stop evidence later than O8' in ' '.join(report['errors'])
    trace[6]=dict(window(10,20,0),confirmed_upper_ns=None);assert not evaluate_case(trace,{},None,profile='tracer')['passed']
    # The Hunter's evaluation and report are unchanged (no O8 check: its 50 Hz system state is not the Tracer's 5 Hz).
    trace[6]=window(10,20,21+O8_STOP_EVIDENCE_NS);report=evaluate_case(trace,{},None)
    assert report['passed'] and 'stop_evidence_ns' not in report


def test_the_stop_window_states_when_the_gate_confirmed_it():
    def stamp(value,uncertainty):return dict(value_ns=str(value),uncertainty_ns=str(uncertainty))
    roles={r:dict(first_timestamp=stamp(30,0),first_seq='1',last_seq='3',max_gap_ns='5') for r in ('system',)}
    event=dict(kind='verified_stop',window=dict(fence=dict(ack=dict(ack_at_ns='10',fence_seq='2',request=dict(operation_id='op')),receipt_ns='20'),
        evidence=dict(sampled_at=stamp(31,1),confirmed_at=stamp(400,7)),roles=roles))
    fixture=dict(feedback=dict(system=dict(max_gap_ns=6)),budgets_ns=dict(stop_window=190*MS))
    (out,)=normalized_event(event,fixture);assert out['confirmed_upper_ns']==407 and out['last_lower_ns']==393


def test_the_runner_takes_the_tracer_package_from_its_own_variable(tmp_path,monkeypatch):
    import importlib.util
    from pathlib import Path
    from . import isolation as iso
    spec=importlib.util.spec_from_file_location('runner_cli',Path(__file__).resolve().parents[2]/'tools/sdk/test_runtime_v2.py')
    cli=importlib.util.module_from_spec(spec);spec.loader.exec_module(cli)
    assert cli.parser().parse_args(['--mode','runtime','--output','x','--profile','tracer']).profile=='tracer'
    for env in cli.PATH_ENV:monkeypatch.setenv(env,str(tmp_path/env))
    monkeypatch.delenv('DORA_TRACER_ROOT',raising=False)
    assert 'tracer_root' not in cli.paths_from_env('p4a')
    with pytest.raises(iso.PreconditionFailed):cli.paths_from_env('tracer')
    monkeypatch.setenv('DORA_TRACER_ROOT','relative/tracer')
    with pytest.raises(iso.PreconditionFailed):cli.paths_from_env('tracer')
    monkeypatch.setenv('DORA_TRACER_ROOT',str(tmp_path/'tracer'))
    assert cli.paths_from_env('tracer')['tracer_root']==tmp_path/'tracer'


def test_the_tracer_freeze_includes_its_package(tmp_path):
    from .matrix import source_hashes
    paths={k:tmp_path/k for k in ('nav_root','sdk_root','hunter_root','tracer_root')}
    files=[paths['tracer_root']/rel for rel in ('robots/agilex_tracer_mini/robot.yaml','tracer_mini_node/execution/runtime.py','tests/runtime_v2/node.py','tests/runtime_v2/plant.py')]
    for path in (*files,paths['hunter_root']/'agilex_hunter_node/source.py',paths['nav_root']/'tests/runtime_v2/fixtures/tracer-mini-v1.json'):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text('original')
    frozen=source_hashes(paths,'tracer')
    assert {str(p) for p in files}<=set(frozen) and str(paths['hunter_root']/'agilex_hunter_node/source.py') in frozen
    assert not {str(p) for p in files}&set(source_hashes(paths))
    files[2].write_text('changed node');assert source_hashes(paths,'tracer')!=frozen
    del paths['tracer_root'];source_hashes(paths)               # P4A needs no Tracer package


@pytest.fixture(scope='module')
def tracer_profile():
    from .graph import TRACER_MINI
    from .test_graph_tracer_offline import PATHS
    from .matrix import matrix_profile
    return matrix_profile(PATHS,'tracer'),PATHS,TRACER_MINI


def test_the_tracer_matrix_profile_prepares_the_tracer_graph(tmp_path,tracer_profile):
    from .run import profile_of
    m,paths,spec=tracer_profile
    assert m['fixture'].name=='tracer-mini-v1.json' and len(m['cases'])==75
    prepared=m['prepare'](tmp_path/'g',paths,dict(run_id='r',case='curve',ports=dict(execution=22201,operator=22202,websocket=22203),token='t'))
    assert prepared.robot is spec and profile_of(prepared)=='tracer' and prepared.manifest['fixture_sha256']==m['fixture_sha256']
    assert spec.truth_node=='livox'


def test_the_p4a_graph_manifest_names_no_profile(tmp_path):
    from .graph import HUNTER_SE,prepare_graph
    from .test_graph_offline import PATHS
    from .run import profile_of
    assert HUNTER_SE.truth_node=='imu' and HUNTER_SE.profile=='p4a'
    prepared=prepare_graph(tmp_path/'g',PATHS,dict(run_id='r',case='straight',ports=dict(execution=22201,operator=22202,websocket=22203),token='t'))
    assert 'profile' not in prepared.manifest and profile_of(prepared)=='p4a'


def test_a_case_is_evaluated_on_the_truth_of_its_robots_imu_double(tmp_path,monkeypatch):
    from types import SimpleNamespace
    from .graph import TRACER_MINI
    from .run import RuntimeCase
    seen=[]
    monkeypatch.setattr(RuntimeCase,'start_graph',lambda self,*a,**k:None)
    monkeypatch.setattr(RuntimeCase,'clean',lambda self,name:None)
    monkeypatch.setattr(RuntimeCase,'finish',staticmethod(lambda owner,writer,result,**kw:seen.append(kw) or result))
    for robot,manifest,directory in ((TRACER_MINI,dict(profile='tracer'),'tracer'),(None,{},'p4a')):
        prepared=SimpleNamespace(yaml=tmp_path/directory/'dataflow.yaml',manifest=manifest,config={},robot=robot)
        RuntimeCase().run('straight',prepared,SimpleNamespace(config=dict(graph_seconds=1)))
    assert [(kw['profile'],kw['truth_node']) for kw in seen]==[('tracer','livox'),('p4a','imu')]
