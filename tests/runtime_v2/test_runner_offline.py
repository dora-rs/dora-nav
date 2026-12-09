"""Runner boundaries only. No real Dora graph, socket or sidecar is launched."""
import json
from pathlib import Path
from types import SimpleNamespace
import pytest
from . import isolation as iso
from .artifacts import ArtifactWriter
from .run import RuntimeCase,CaseResult,read_challenge,initialpose_request,run_runtime


def test_failed_cleanup_retains_artifacts(tmp_path):
    writer=ArtifactWriter(tmp_path/'evidence');writer.record(dict(kind='actual_observation'))
    owner=SimpleNamespace(terminate=lambda:False)
    result=RuntimeCase.finish(owner,writer,CaseResult('straight',False,False,['test failure']))
    assert not result.passed and not result.cleanup_complete
    assert (tmp_path/'evidence/events.jsonl').is_file()
    saved=json.loads((tmp_path/'evidence/manifest.json').read_text())
    assert 'cleanup incomplete' in saved['results']['errors']


def test_challenge_is_from_owned_source_trace(tmp_path):
    root=tmp_path/'trace';(root/'imu').mkdir(parents=True)
    path=root/'imu/events.jsonl'
    path.write_text(json.dumps(dict(binding=dict(kind='install',graph_id='own',manifest_sha256='abc',boot_id='boot',roster={'navcmd':'own'})))+'\n')
    assert read_challenge(root,'run','abc')==dict(run_id='run',graph_id='own',manifest_sha256='abc',boot_id='boot',roster={'navcmd':'own'})
    with pytest.raises(iso.PreconditionFailed):read_challenge(root,'run','different')


def test_initialpose_uses_registered_navcmd_instance():
    d=dict(roster=dict(navcmd='instance'),binding=dict(graph_id='graph'))
    r=initialpose_request(d,[1.,2.,.3],1)
    assert r['cmd']=='initialpose' and r['request_ref']==dict(source_id='navcmd',source_instance='instance',seq='1')
    assert (r['x'],r['y'],r['yaw'])==(1.,2.,.3)


def test_runtime_without_window_cannot_prepare_or_spawn(tmp_path,monkeypatch):
    monkeypatch.setattr(iso,'inspect_host',lambda:pytest.fail('must reject before probing/spawning'))
    writer=ArtifactWriter(tmp_path)
    assert run_runtime({},dict(runtime_window_approved=False),tmp_path,writer)==2
    assert not json.loads((tmp_path/'manifest.json').read_text())['results']['dora_runtime_started']


def test_sidecar_requires_verified_graph_before_spawn(tmp_path,monkeypatch):
    from .run import Sidecar
    monkeypatch.setattr(__import__('subprocess'),'Popen',lambda *a,**k:pytest.fail('unverified spawn'))
    with pytest.raises(iso.PreconditionFailed):Sidecar(SimpleNamespace(verified=False),'peer',tmp_path/'gateway_peer.py',{})


def test_cleanup_reaps_owned_dora_parent(tmp_path,monkeypatch):
    identity=iso.ProcessIdentity(123,5,1,'dora',('dora','run'))
    alive=[True];polled=[]
    class Child:
        def poll(self):polled.append(True);alive[0]=False;return 0
    owner=iso.OwnedRun(tmp_path,{},dict(cleanup_seconds=.01));owner.owned[123]=identity;owner.child=Child()
    monkeypatch.setattr(iso,'read_identity',lambda pid:identity if alive[0] else None)
    monkeypatch.setattr(iso,'signal_owned',lambda *a:None)
    assert owner.terminate() and polled


def test_graph_failure_recovery_keeps_store_and_reconciles_before_rearm(tmp_path,monkeypatch):
    from . import graph
    case=RuntimeCase();case.prepared=SimpleNamespace(yaml=tmp_path/'graph/dataflow.yaml',frozen_sources={'fixed':'sha'},manifest={'binaries':{}})
    from . import matrix
    monkeypatch.setattr(matrix,'source_hashes',lambda paths,profile='p4a':{'fixed':'sha'})
    case.owner=SimpleNamespace(directory=tmp_path/'old',paths={},config=dict(run_id='old',ports={'execution':22001,'operator':22002,'websocket':22003}),terminate=lambda:True)
    case.gateway_config=dict(store_path=str(tmp_path/'durable.sqlite'));case.deadline=__import__('time').monotonic()+30
    case.sidecars=[];calls=[];case.observe=lambda *a,**k:calls.append(a[0])
    prepared=SimpleNamespace(yaml=tmp_path/'new/dataflow.yaml',manifest={'binaries':{}})
    monkeypatch.setattr(graph,'prepare_graph',lambda *a,**k:prepared)
    def start(name,p,owner,store_path=None):
        assert store_path==str(tmp_path/'durable.sqlite');case.owner=owner;calls.append('fresh_graph')
    case.start_graph=start
    case.native=lambda op,**k:(calls.append(op) or dict(ok=True,value=dict(submission=dict(kind='accepted',value=dict(task_id='old-task')))))
    case.recover_graph(dict(namespace_id='ns',sequence=1),'old-task')
    assert calls.index('fresh_graph')<calls.index('lookup') and 'rearm' not in calls and 'submit' not in calls


# Orin P4A shakedown 3 lost_submission_reply: the client sidecar returns right after its
# 'close' reply. Sidecar.close() saw it alive, and then signal_owned read the zombie and
# raised "process identity changed". An unreaped child of ours keeps its PID, so a zombie
# means it already exited: reap it. Any other identity change still fails.
class _Child:
    def __init__(self,polls):self.polls=list(polls);self.waited=[];self.stdin=SimpleNamespace(close=lambda:None);self.stdout=SimpleNamespace(close=lambda:None)
    def poll(self):return self.polls.pop(0) if len(self.polls)>1 else self.polls[0]
    def wait(self,timeout):self.waited.append(timeout);return 0


def _sidecar(child):
    from .run import Sidecar
    s=object.__new__(Sidecar);s.process=child;s.identity=SimpleNamespace(pid=7,start_ticks=9);s.selector=SimpleNamespace(close=lambda:None)
    return s


def test_sidecar_that_exits_by_itself_during_close_is_reaped_not_an_error(monkeypatch):
    signals=[]
    def gone(identity,sig):signals.append(sig);raise iso.PreconditionFailed('process identity changed')
    monkeypatch.setattr(iso,'signal_owned',gone)
    child=_Child([None,0]);_sidecar(child).close()
    assert len(signals)==1 and child.polls==[0] and child.waited==[]


def test_sidecar_identity_change_while_still_running_stays_an_error(monkeypatch):
    def changed(identity,sig):raise iso.PreconditionFailed('process identity changed')
    monkeypatch.setattr(iso,'signal_owned',changed)
    # still running: /proc shows a live task (an exec, not an exit)
    monkeypatch.setattr(iso,'read_identity',lambda pid:iso.ProcessIdentity(pid,9,1,'/usr/bin/other',('other',),1))
    monkeypatch.setattr(iso,'wait_group_exit',lambda *a:pytest.fail('waited for a live process'),raising=False)
    with pytest.raises(iso.PreconditionFailed):_sidecar(_Child([None])).close()


def test_sidecar_alive_at_close_is_terminated_and_waited(monkeypatch):
    import signal
    signals=[];monkeypatch.setattr(iso,'signal_owned',lambda identity,sig:signals.append(sig))
    child=_Child([None]);_sidecar(child).close()
    assert signals==[signal.SIGTERM] and child.waited==[1]


class _StuckChild(_Child):
    def __init__(self,stuck_waits):super().__init__([None]);self.stuck=stuck_waits
    def wait(self,timeout):
        import subprocess
        self.waited.append(timeout)
        if len(self.waited)<=self.stuck:raise subprocess.TimeoutExpired('sidecar',timeout)
        return 0


def test_sidecar_killed_in_d_state_is_awaited_before_reaping(monkeypatch):
    import signal
    signals=[];waits=[]
    monkeypatch.setattr(iso,'signal_owned',lambda identity,sig:signals.append(sig))
    monkeypatch.setattr(iso,'wait_after_kill',lambda identities:waits.append([p.pid for p in identities]) or [])
    child=_StuckChild(2);_sidecar(child).close()
    assert signals==[signal.SIGTERM,signal.SIGKILL] and waits==[[7]] and child.waited==[1,1,1]


def test_sidecar_that_outlives_the_kill_wait_still_fails(monkeypatch):
    import subprocess
    monkeypatch.setattr(iso,'signal_owned',lambda identity,sig:None)
    monkeypatch.setattr(iso,'wait_after_kill',lambda identities:list(identities))
    with pytest.raises(subprocess.TimeoutExpired):_sidecar(_StuckChild(3)).close()


# Orin P4A shakedown 7 curve: the sidecar's leader thread exited first. /proc showed Z, so
# the identity read reported it gone, while waitpid could not reap it until its last thread
# exited. Reproduced with a real child whose main thread calls pthread_exit.
def test_sidecar_whose_leader_thread_exited_first_is_awaited_until_reapable(monkeypatch):
    import os,subprocess,sys,time
    from .run import Sidecar
    def signal_owned(identity,sig):  # the real identity check; os.kill where pidfd is unavailable
        current=iso.read_identity(identity.pid)
        if current is None or current.start_ticks!=identity.start_ticks:raise iso.PreconditionFailed('process identity changed')
        os.kill(identity.pid,sig)
    monkeypatch.setattr(iso,'signal_owned',signal_owned)
    code='import ctypes,threading,time;threading.Thread(target=time.sleep,args=(0.6,)).start();print("ready",flush=True);time.sleep(.05);ctypes.CDLL(None).pthread_exit(None)'
    child=subprocess.Popen([sys.executable,'-c',code],stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    child.stdout.readline();identity=iso.read_identity(child.pid)
    until=time.monotonic()+5
    while iso.read_identity(child.pid) is not None and time.monotonic()<until:time.sleep(.01)
    assert child.poll() is None  # leader is Z, group still exiting
    s=object.__new__(Sidecar);s.process=child;s.identity=identity;s.selector=SimpleNamespace(close=lambda:None)
    s.close()
    assert child.returncode==0


def test_sidecar_whose_exiting_group_never_becomes_reapable_still_fails(monkeypatch):
    import subprocess
    monkeypatch.setattr(iso,'signal_owned',lambda identity,sig:(_ for _ in ()).throw(iso.PreconditionFailed('process identity changed')))
    monkeypatch.setattr(iso,'read_identity',lambda pid:None)
    monkeypatch.setattr(iso,'wait_group_exit',lambda identity,reaped:False,raising=False)
    child=_StuckChild(1)
    with pytest.raises(subprocess.TimeoutExpired):_sidecar(child).close()


# P4A whole-branch review: teardown treated an owned process whose leader thread had
# exited (Z) as gone, never signalled it, and recorded cleanup as proven while its other
# threads kept running. Reproduced with a real child whose main thread calls pthread_exit.
def test_teardown_terminates_a_process_whose_leader_thread_exited_first(tmp_path,monkeypatch):
    import os,signal,subprocess,sys,time
    opened={}
    def pidfd_open(pid,flags=0):fd=os.open('/dev/null',os.O_RDONLY);opened[fd]=pid;return fd
    monkeypatch.setattr(os,'pidfd_open',pidfd_open,raising=False)  # the real identity check; os.kill where pidfd is unavailable
    monkeypatch.setattr(signal,'pidfd_send_signal',lambda fd,sig,*a:os.kill(opened[fd],sig),raising=False)
    code='import ctypes,threading,time;threading.Thread(target=time.sleep,args=(30,)).start();print("ready",flush=True);time.sleep(.05);ctypes.CDLL(None).pthread_exit(None)'
    child=subprocess.Popen([sys.executable,'-c',code],stdout=subprocess.PIPE)
    try:
        child.stdout.readline();identity=iso.read_identity(child.pid)
        until=time.monotonic()+5
        while iso.read_identity(child.pid) is not None and time.monotonic()<until:time.sleep(.01)
        assert child.poll() is None  # leader is Z, the worker thread still runs
        owner=iso.OwnedRun(tmp_path/'run',{},{'cleanup_seconds':2});owner.owned[child.pid]=identity
        assert owner.terminate() and owner.cleanup_complete
        assert child.wait(timeout=2)==-signal.SIGTERM  # the whole group was terminated
    finally:
        if child.poll() is None:child.kill();child.wait()


# ---- P4B startup waits and localization evidence (design §19.6/§19.7) ----
def test_p4b_startup_waits_for_odom_then_hdl_then_trust():
    from .run import localization_ready
    odom=dict(kind='receive',node='pose_fuser',port='odom',valid=True,at_ns=10)
    hdl=dict(kind='receive',node='pose_fuser',port='map_pose',valid=True,at_ns=20)
    trust=dict(kind='source_receive',node='navcmd',port='trust',valid=True,trust_status=0,at_ns=30)
    assert localization_ready([odom,hdl,trust])==dict(odom_valid_ns=10,hdl_corrected_ns=20,trust_valid_ns=30)
    assert localization_ready([hdl,trust]) is None and localization_ready([odom,hdl]) is None
    assert localization_ready([odom,hdl,dict(trust,trust_status=1)]) is None                       # status 0 only
    assert localization_ready([odom,dict(trust,at_ns=15),hdl]) is None                               # trust must follow HDL
    assert localization_ready([dict(trust,at_ns=15),hdl,odom,trust])==dict(odom_valid_ns=10,hdl_corrected_ns=20,trust_valid_ns=30)
    assert localization_ready([odom,dict(hdl,valid=False),trust]) is None
    assert localization_ready([odom,hdl,trust],since=15) is None


def test_localization_samples_are_normalized():
    from .evidence import normalized_event
    from .source_double import trace_value
    import math
    pose=dict(header=dict(frame_id='map',timestamp=9e-7),pose=dict(position=dict(x=1.,y=2.,z=0.),orientation=dict(x=0.,y=0.,z=math.sin(.25),w=math.cos(.25))),
              basis=dict(source_id='pose_fuser',seq='4',valid=True,source_timestamp=dict(value_ns='900',uncertainty_ns='0',clock_domain='boot')))
    e=trace_value('source_receive','navcmd','pose',json.dumps(pose).encode(),1000)
    [s]=list(normalized_event(e,{}));assert s['kind']=='pose_sample' and (s['x'],s['y'],s['stamp_ns'],s['at_ns'])==(1.,2.,900,1000) and s['yaw']==pytest.approx(.5)
    e=trace_value('source_receive','navcmd','trust',json.dumps(dict(status=0,basis=dict(valid=True))).encode(),1001)
    assert list(normalized_event(e,{}))==[dict(kind='trust_sample',at_ns=1001,valid=True)]
    invalid=dict(frame='map',basis=dict(valid=False))                                                  # no pose: no sample
    assert list(normalized_event(trace_value('source_receive','navcmd','pose',json.dumps(invalid).encode(),1),{}))==[]
    e=trace_value('source_receive','navcmd','trust',json.dumps(dict(status=2,basis=dict(valid=True))).encode(),1002)
    assert list(normalized_event(e,{}))==[dict(kind='trust_sample',at_ns=1002,valid=False)]
    truth=dict(schema='test.plant_truth/v1',seq='1',valid=True,source_timestamp=dict(value_ns='800',uncertainty_ns='0',clock_domain='boot'),pose=dict(x=3.,y=4.,yaw=.1))
    e=trace_value('source_receive','imu','plant_truth',json.dumps(truth).encode(),1003)
    assert list(normalized_event(e,{}))==[dict(kind='truth_sample',stamp_ns=800,x=3.,y=4.,yaw=.1,valid=True)]
    assert list(normalized_event(dict(e,node='rslidar'),{}))==[]                                    # one truth stream only
    request=dict(request_ref=dict(source_id='loc_refine',source_instance='l',seq='1'),base_reset_ref=dict(source_id='navcmd',source_instance='n',seq='1'),header={})
    e=trace_value('source_receive','navcmd','localization_reset_request',json.dumps(request).encode(),1004)
    assert list(normalized_event(e,{}))==[dict(kind='reset_request',at_ns=1004,request_ref=request['request_ref'],base_reset_ref=request['base_reset_ref'])]
    sent=dict(header={},reset_ref=dict(source_id='navcmd',source_instance='n',seq='2'))
    e=trace_value('source_send','navcmd','initialpose',json.dumps(sent).encode(),1005)
    assert list(normalized_event(e,{}))==[dict(kind='reset_sequenced',at_ns=1005,reset_ref=sent['reset_ref'])]


def test_finish_evaluates_with_the_graph_profile(tmp_path,monkeypatch):
    from . import cases
    seen=[]
    monkeypatch.setattr(cases,'evaluate_case',lambda trace,fixture,fault,**kw:seen.append((fault,kw)) or dict(passed=True,errors=[]))
    (tmp_path/'graph').mkdir()
    writer=ArtifactWriter(tmp_path/'evidence');owner=SimpleNamespace(terminate=lambda:True)
    RuntimeCase.finish(owner,writer,CaseResult('pause_hdl',True,False,[]),evidence_root=tmp_path/'graph',fixture={},expected_fault='pause_hdl',profile='p4b')
    assert seen==[('pause_hdl',dict(route=None,profile='p4b'))]


# ---- Task 9: --profile runner (design §19.8) ----
def load_tool():
    import importlib.util
    path=Path(__file__).resolve().parents[2]/'tools/sdk/test_runtime_v2.py'
    spec=importlib.util.spec_from_file_location('runtime_v2_tool',path);tool=importlib.util.module_from_spec(spec);spec.loader.exec_module(tool)
    return tool


def run_main(tool,monkeypatch,tmp_path,argv):
    from . import run as run_module
    seen=[]
    monkeypatch.setattr(tool,'paths_from_env',lambda profile='p4a':{'nav_root':Path('/n')})
    monkeypatch.setattr(tool.isolation,'inspect_host',lambda:None)
    monkeypatch.setattr(tool.isolation,'preflight',lambda paths,config,snapshot:iso.PreflightResult(True,[],None,{}))
    monkeypatch.setattr(run_module,'run_runtime',lambda paths,config,output,writer,**kw:seen.append(kw) or 0)
    config=tmp_path/'runtime-config.json';config.write_text('{}')
    assert tool.main(['--mode','runtime','--config',str(config),'--output',str(tmp_path/'out'),*argv])==0
    return seen


def test_default_profile_is_p4a(tmp_path,monkeypatch):
    from .graph import prepare_graph
    from .matrix import matrix_profile
    from .test_graph_p4b_offline import PATHS
    assert run_main(load_tool(),monkeypatch,tmp_path,[])==[dict(profile='p4a')]
    m=matrix_profile(PATHS)
    assert m['profile']=='p4a' and m['fixture'].name=='p4a-v1.json' and m['prepare'] is prepare_graph and len(m['cases'])==98


def test_p4b_profile_selects_p4b(tmp_path,monkeypatch):
    from .cases import batch_fingerprint
    from .graph_p4b import prepare_graph_p4b
    from .matrix import matrix_profile
    from .test_graph_p4b_offline import PATHS
    tool=load_tool()
    assert run_main(tool,monkeypatch,tmp_path,['--profile','p4b'])==[dict(profile='p4b')]
    with pytest.raises(SystemExit):tool.parser().parse_args(['--mode','preflight','--output','o','--profile','p5'])
    m=matrix_profile(PATHS,'p4b');a=matrix_profile(PATHS)
    assert m['fixture'].name=='p4b-v1.json' and m['prepare'] is prepare_graph_p4b and len(m['cases'])==119
    assert m['fixture_sha256']==iso.sha256(m['fixture'])
    # the batch fingerprint carries the profile's fixture
    assert batch_fingerprint(json.loads(m['fixture'].read_text()),{})!=batch_fingerprint(json.loads(a['fixture'].read_text()),{})


def test_run_runtime_passes_profile_to_the_matrix(tmp_path,monkeypatch):
    from . import matrix
    seen=[]
    monkeypatch.setattr(matrix,'execute_matrix',lambda paths,config,output,writer,profile='p4a':seen.append(profile) or 0)
    assert run_runtime({},dict(runtime_window_approved=True),tmp_path,ArtifactWriter(tmp_path/'w'),profile='p4b')==0 and seen==['p4b']


def test_frozen_sources_cover_p4b_files():
    from .matrix import source_hashes
    from .test_graph_p4b_offline import PATHS,N,H
    p4a=source_hashes(PATHS);p4b=source_hashes(PATHS,'p4b');rt=N/'tests/runtime_v2'
    for name in ('site_map.py','sensor_render.py','sensor_standin.py','graph_p4b.py','fixtures/p4b-v1.json'):assert str(rt/name) in p4b,name
    site=str(H/'sites/agilex_hunter_lab_20261127/site.yaml');cpp={str(p) for p in rt.glob('*.cpp')}
    assert site in p4b and site not in p4a and set(p4a)<=set(p4b) and set(p4b)-set(p4a)=={site}|cpp
    with pytest.raises(ValueError):source_hashes(PATHS,'p5')


def test_localization_samples_carry_dependency_coverage():
    # (c): valid trust/pose samples keep, per sample, the oldest dependency end and the largest gap per leaf role.
    from .evidence import normalized_event
    from .source_double import trace_value
    def dep(role,first,last,gap):return dict(role=role,first_timestamp=dict(value_ns=str(first),uncertainty_ns='5',clock_domain='boot'),last_timestamp=dict(value_ns=str(last),uncertainty_ns='5',clock_domain='boot'),max_gap_ns=str(gap))
    trust=dict(status=0,basis=dict(valid=True,dependencies=[dep('odom.scan',100,200,30),dep('odom.imu',150,210,10),dep('cloud.scan',90,190,40)]))
    e=trace_value('source_receive','navcmd','trust',json.dumps(trust).encode(),1000)
    assert list(normalized_event(e,{}))==[dict(kind='trust_sample',at_ns=1000,valid=True,oldest_last_ns=185,gaps=dict(scan=40,imu=10))]


def test_trace_value_records_the_basis_reason():
    # P4B shakedown 1: invalid estimator bases were traced without their reason.
    from .source_double import trace_value
    wire=json.dumps(dict(frame='map',basis=dict(source_id='hdl',seq='4',valid=False,reason='uncorrected_or_incomplete'))).encode()
    e=trace_value('source_receive','navcmd','map_pose',wire,5)
    assert e['valid'] is False and e['reason']=='uncorrected_or_incomplete'
