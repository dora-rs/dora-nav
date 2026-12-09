"""The runtime runner's `tracer` matrix profile (README "Package robots"): fabricated evidence and offline graph
preparation only; nothing here launches Dora or counts as runtime evidence."""
from collections import Counter
from pathlib import Path
import json
import struct
import pytest
from .cases import FAULTS,ROUTES,evaluate_case,faults_for,matrix_cases,routes_for,summarize_batch,O8_STOP_EVIDENCE_NS
from .evidence import collect_evidence,normalized_event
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


def available(barrier=2,at=2+300*MS,read=None,fence_seq=None,operation_id=None):
    """A fence's O8 availability (evidence.stop_availability); clean_trace's one stop window has no fence identity."""
    return dict(kind='stop_available',fence_seq=fence_seq,operation_id=operation_id,barrier_ns=barrier,available_ns=at,first_read_ns=at if read is None else read)


def route_trace(route,*sends):
    trace=clean_trace();trace[4].update(route=route,task_id='task',backend_goal_id='goal');del trace[5]
    return trace+[available()]+list(sends)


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


def test_o8_judges_each_fence_once_from_when_its_evidence_first_existed():
    assert O8_STOP_EVIDENCE_NS==500*MS
    def report(*extra,profile='tracer'):return evaluate_case(clean_trace()+list(extra),{},None,profile=profile)
    # The gateway reads a latched fence again and again; a late read (here 2.4 s) is not when the evidence existed.
    on_time=report(available(20,20+O8_STOP_EVIDENCE_NS,read=20+2400*MS))
    assert on_time['passed'] and on_time['stop_evidence_ns']==[O8_STOP_EVIDENCE_NS]
    late=report(available(20,21+O8_STOP_EVIDENCE_NS));assert not late['passed'] and 'stop evidence later than O8' in ' '.join(late['errors'])
    for broken in (available(20,None),available(20,30,read=29)):  # never available; available only after it was read
        assert not report(broken)['passed']
    assert not report()['passed']                                   # a verified fence without its availability
    roles=[dict(clean_trace()[6],role=r) for r in ('system','linear_motion','yaw_motion')]
    assert report(*roles,available())['stop_evidence_ns']==[300*MS]  # one per fence, not one per role
    other=dict(clean_trace()[6],fence_seq='3',operation_id='op');assert not report(other,available())['passed']
    # The Hunter's evaluation and report are unchanged (no O8 check: its 50 Hz system state is not the Tracer's 5 Hz).
    for extra in ((),(available(20,21+O8_STOP_EVIDENCE_NS),)):
        hunter=report(*extra,profile='p4a');assert hunter['passed'] and 'stop_evidence_ns' not in hunter


FIXTURE=Path(__file__).resolve().parent/'fixtures/tracer-mini-v1.json'


def stamp(ns,uncertainty=0):return dict(clock_domain='boot',value_ns=str(ns),uncertainty_ns=str(uncertainty))


def publication(ms,binding,system,motion,valid=True,yaw_valid=True):
    """A chassis DriverFeedback publication at ms: system and motion are (seq, ms) of each role's newest sample."""
    sources={r:dict(source_id=r,seq=str(seq),source_timestamp=stamp(t*MS),valid=r!='yaw_motion' or yaw_valid) for r,(seq,t) in (('system',system),('linear_motion',motion),('yaw_motion',motion))}
    wire=json.dumps(dict(v=2,kind='feedback',binding=binding,valid=valid,sample_seq=str(ms),sources=sources)).encode()
    return dict(kind='output',at_ns=ms*MS,port='state',wire_hex=wire.hex())


def verified_stop(at_ms,binding,fence,barrier_ms,first):
    """The gateway audit's verified_stop for one read of a fence; first: role -> (first_seq, ms) of the gate's run."""
    roles={r:dict(source_id=r,first_seq=str(seq),last_seq=str(seq+1),first_timestamp=stamp(t*MS),last_timestamp=stamp(at_ms*MS),max_gap_ns='1') for r,(seq,t) in first.items()}
    lo,hi=min(t for _,t in first.values()),max(t for _,t in first.values())
    return dict(kind='verified_stop',at_ns=at_ms*MS,window=dict(v=2,binding=binding,fence=dict(ack=dict(ack_at_ns=str((barrier_ms-100)*MS),fence_seq=fence,request=dict(operation_id='op'+fence)),receipt_ns=str(barrier_ms*MS)),
        roles=roles,evidence=dict(sampled_at=stamp((lo+hi)//2*MS,(hi-lo)//2*MS),confirmed_at=stamp(at_ms*MS))))


def test_a_fence_is_available_when_a_feedback_publication_first_satisfies_the_gates_window(tmp_path):
    fixture=json.loads(FIXTURE.read_text());assert fixture['budgets_ns']['stop_window']==190*MS
    graph,old=dict(graph_id='g',driver_instance='d'),dict(graph_id='old',driver_instance='d0')
    # System (5 Hz) samples at 900 (before the 1000 ms barrier), 1100, 1300 and 1500 ms; motion every 20 ms.
    def system(ms):return [s for s in ((4,900),(5,1100),(6,1300),(7,1500)) if s[1]<=ms][-1]
    chassis=[publication(ms,graph,system(ms),(ms//20,ms)) for ms in range(1000,1601,20)]
    chassis.append(publication(1290,old,(6,1290),(64,1290)))     # another graph's driver: would satisfy the window first
    chassis+=[publication(1292,graph,(6,1292),(64,1292),valid=False),publication(1294,graph,(6,1294),(64,1294),yaw_valid=False)]   # invalid
    run=dict(system=(5,1100),linear_motion=(51,1020),yaw_motion=(51,1020))
    audit=[verified_stop(2600,graph,'2',1000,run),verified_stop(1350,graph,'2',1000,run),verified_stop(1800,graph,'2',1000,run),
           verified_stop(1720,graph,'3',1550,dict(system=(8,1700),linear_motion=(78,1560),yaw_motion=(78,1560)))]
    for path,events in ((tmp_path/'trace/chassis/events.jsonl',chassis),(tmp_path/'processes/gateway-audit/events.jsonl',audit)):
        path.parent.mkdir(parents=True);path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    got=[e for e in collect_evidence(tmp_path,fixture,'livox',stop_availability=True) if e['kind']=='stop_available']
    # Fence 2: low(end) - high(start) = 1300 - 1100 >= 190 ms first at the 1300 ms publication, read first at 1350 ms.
    # Fence 3: its run's second system sample (1900 ms) was never published here: unavailable.
    assert sorted(got,key=lambda e:e['fence_seq'])==[
        dict(kind='stop_available',fence_seq='2',operation_id='op2',barrier_ns=1000*MS,available_ns=1300*MS,first_read_ns=1350*MS),
        dict(kind='stop_available',fence_seq='3',operation_id='op3',barrier_ns=1550*MS,available_ns=None,first_read_ns=1720*MS)]
    assert not [e for e in collect_evidence(tmp_path,fixture,'livox') if e['kind']=='stop_available']   # P4A/P4B: off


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
    files=[paths['tracer_root']/rel for rel in ('robots/agilex_tracer_mini/robot.yaml','tracer_mini_node/execution/runtime.py','tests/runtime_v2/node.py','tests/runtime_v2/plant.py',
                                                 'tests/__init__.py','dora_nav_package.yaml')]          # node.py runs as tests.runtime_v2.node; Layout reads requires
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


def test_only_a_differential_case_derives_stop_availability(tmp_path,monkeypatch):
    from types import SimpleNamespace
    from . import cases,evidence
    from .run import CaseResult,RuntimeCase
    seen=[]
    monkeypatch.setattr(evidence,'collect_evidence',lambda root,fixture,truth_node,**kw:seen.append((truth_node,kw)) or [])
    monkeypatch.setattr(cases,'evaluate_case',lambda *a,**k:dict(passed=True,errors=[]))
    writer=SimpleNamespace(record=lambda event:True,finalize=lambda result:None)
    for profile,truth in (('tracer','livox'),('p4a','imu'),('p4b','imu')):
        RuntimeCase.finish(SimpleNamespace(terminate=lambda:True),writer,CaseResult('straight'),evidence_root=tmp_path,fixture={},profile=profile,truth_node=truth)
    assert seen==[('livox',dict(stop_availability=True)),('imu',dict(stop_availability=False)),('imu',dict(stop_availability=False))]
