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
    monkeypatch.setattr(matrix,'source_hashes',lambda paths:{'fixed':'sha'})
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
