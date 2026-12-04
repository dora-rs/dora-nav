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
    path.write_text(json.dumps(dict(binding=dict(kind='challenge',graph_id='own',manifest_sha256='abc')))+'\n')
    assert read_challenge(root,'run','abc')==dict(run_id='run',graph_id='own',manifest_sha256='abc')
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
