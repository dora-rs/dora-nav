import hashlib
import json
import signal
from pathlib import Path
import pytest
from . import isolation as iso
from .artifacts import ArtifactWriter


@pytest.fixture(autouse=True)
def no_external_effects(monkeypatch):
    def forbidden(*a,**k):raise AssertionError('unowned external effect')
    monkeypatch.setattr(iso.subprocess,'Popen',forbidden)
    monkeypatch.setattr(iso.socket,'socket',forbidden)
    monkeypatch.setattr(iso.os,'kill',forbidden)
    monkeypatch.setattr(iso.os,'killpg',forbidden)
    monkeypatch.setattr(iso,'inspect_can',lambda:({},()))


@pytest.fixture
def setup(tmp_path,monkeypatch):
    paths={k:tmp_path/k for k in ('nav_root','sdk_root','hunter_root')}
    for p in paths.values():p.mkdir()
    paths.update(dora_cli=paths['nav_root']/'build-sdk-dora/debug/dora',node_python=paths['sdk_root']/'.venv/nav311/bin/python',sdk_python=paths['sdk_root']/'.venv/sdk311/bin/python',hunter_python=tmp_path/'hunter-python')
    for key in ('dora_cli','node_python','sdk_python','hunter_python'):
        paths[key].parent.mkdir(parents=True,exist_ok=True);paths[key].write_bytes(key.encode())
    config=dict(run_id='test-run',runtime_window_approved=True,ports=dict(execution=12001,operator=12002,websocket=12003),graph_seconds=240,cleanup_seconds=5,
                hashes={k:iso.sha256(paths[k]) for k in ('dora_cli','node_python','sdk_python','hunter_python')},versions=dict(cli='dora-cli 1.2.0',dora_binding='1.2.0'))
    monkeypatch.setattr(iso,'inspect_toolchain',lambda paths:config['versions'].copy())
    monkeypatch.setattr(iso.os, 'pidfd_open', lambda pid: iso.os.open('/dev/null', iso.os.O_RDONLY), raising=False)
    monkeypatch.setattr(iso.signal, 'pidfd_send_signal', lambda fd, sig: None, raising=False)
    snapshot=iso.HostSnapshot((),{},(1.,2.,3.),True,())
    monkeypatch.setattr(iso,'inspect_host',lambda:snapshot)
    return paths,config,snapshot


def test_live_or_unknown_robot_blocks_before_spawn(tmp_path,setup,monkeypatch):
    paths,cfg,clean=setup
    for snapshot in (iso.HostSnapshot((iso.ProcessIdentity(10,1,1,'/x/dora',('dora','daemon')),),{},(0.,0.,0.),True,()),
                     iso.HostSnapshot((),{},(0.,0.,0.),False,('proc unreadable',))):
        monkeypatch.setattr(iso,'inspect_host',lambda:snapshot)
        owner=iso.OwnedRun(tmp_path/'run',paths,cfg)
        flow=tmp_path/'flow.yml';flow.write_text('nodes: []\n')
        with pytest.raises(iso.PreconditionFailed):owner.launch(flow,iso.sha256(flow))
        assert not owner.owned


@pytest.mark.parametrize('change',['reserved','fallback','window','version','binding','hash','port_taken'])
def test_reserved_port_and_default_fallback_rejected(setup,change,monkeypatch):
    paths,cfg,snapshot=setup
    if change=='reserved':cfg['ports']['execution']=9998
    elif change=='fallback':paths['dora_cli']=Path('/home/nvidia/.local/bin/dora')
    elif change=='window':cfg['runtime_window_approved']=False
    elif change=='version':monkeypatch.setattr(iso,'inspect_toolchain',lambda p:dict(cli='dora-cli 1.1.0',dora_binding='1.2.0'))
    elif change=='binding':monkeypatch.setattr(iso,'inspect_toolchain',lambda p:dict(cli='dora-cli 1.2.0',dora_binding='1.1.0'))
    elif change=='hash':cfg['hashes']['node_python']='0'*64
    else:snapshot=iso.HostSnapshot((),{12001:(88,)},(0.,0.,0.),True,())
    assert not iso.preflight(paths,cfg,snapshot).allowed


def test_foreign_describe_sends_no_followup(tmp_path,setup):
    paths,cfg,_=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg)
    challenge=dict(run_id='test-run',graph_id='mine',manifest_sha256=iso.canonical_sha({'v':1}))
    reply=dict(ok=True,value=dict(binding={'graph_id':'foreign'},manifest={'v':1}))
    with pytest.raises(iso.PreconditionFailed):owner.verify_describe(reply,challenge)
    class Sock:
        def sendto(self,*a):raise AssertionError('must not send')
    with pytest.raises(iso.PreconditionFailed):owner.send_datagram(Sock(),b'{}','execution','rearm')
    assert not owner.verified


def test_yaml_changed_after_check_rejected(tmp_path,setup):
    paths,cfg,_=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg)
    flow=tmp_path/'flow.yml';flow.write_text('nodes: []\n');digest=iso.sha256(flow);flow.write_text('nodes: changed\n')
    with pytest.raises(iso.PreconditionFailed):owner.launch(flow,digest)


def test_pid_reuse_not_signalled(tmp_path,setup,monkeypatch):
    paths,cfg,_=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg)
    owner.owned[55]=iso.ProcessIdentity(55,100,1,'dora',('dora','run'))
    monkeypatch.setattr(iso,'read_identity',lambda pid:iso.ProcessIdentity(pid,200,1,'different',('different',)))
    monkeypatch.setattr(iso,'signal_owned',lambda *a:pytest.fail('PID reuse signalled'))
    owner.terminate()
    assert owner.cleanup_complete is False


def test_cleanup_never_invokes_global_dora(tmp_path,setup,monkeypatch):
    paths,cfg,_=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);identity=iso.ProcessIdentity(55,100,1,'dora',('dora','run'))
    owner.owned[55]=identity;alive={55:identity};calls=[]
    monkeypatch.setattr(iso,'read_identity',lambda pid:alive.get(pid));monkeypatch.setattr(iso,'live_task_states',lambda identity,proc_root=None:[])  # faked processes have no /proc entry
    def stop(identity,sig):
        if identity.pid not in alive:raise iso.PreconditionFailed('process identity changed')
        calls.append((identity,sig))
        if sig==signal.SIGTERM:alive.pop(identity.pid,None)
    monkeypatch.setattr(iso,'signal_owned',stop);monkeypatch.setattr(iso,'threads_stopped',lambda pid:True)
    owner.terminate()
    assert calls==[(identity,signal.SIGSTOP),(identity,signal.SIGTERM)] and owner.cleanup_complete


def test_launch_is_only_pinned_bounded_run(tmp_path,setup,monkeypatch):
    paths,cfg,clean=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg)
    flow=tmp_path/'flow.yml';flow.write_text('nodes: []\n');calls=[]
    identity=iso.ProcessIdentity(55,100,1,str(paths['dora_cli']),('dora','run'))
    class Child:pid=55
    def spawn(args,**kwargs):calls.append((args,kwargs));return Child()
    monkeypatch.setattr(iso.subprocess,'Popen',spawn);monkeypatch.setattr(iso,'read_identity',lambda pid:identity)
    owner.launch(flow,iso.sha256(flow))
    assert calls[0][0]==[str(paths['dora_cli']),'run',str(flow),'--stop-after','240s']
    assert calls[0][1]['start_new_session'] is True
    assert owner.owned[55]==identity
    owner.close_logs()


def test_unowned_listener_blocks_even_describe(tmp_path,setup,monkeypatch):
    paths,cfg,clean=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg)
    monkeypatch.setattr(iso,'inspect_host',lambda:iso.HostSnapshot((),{12001:(77,)},(0.,0.,0.),True,()))
    class Sock:
        def sendto(self,*a):raise AssertionError('must not query foreign endpoint')
    with pytest.raises(iso.PreconditionFailed):owner.send_datagram(Sock(),b'{}','execution','describe')


def test_host_activity_monitor_only_terminates_owned_run(tmp_path,setup,monkeypatch):
    paths,cfg,clean=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);stopped=[]
    monkeypatch.setattr(owner,'terminate',lambda:stopped.append(True))
    foreign=iso.ProcessIdentity(66,1,1,'cartographer_node',('cartographer_node',))
    monkeypatch.setattr(iso,'inspect_host',lambda:iso.HostSnapshot((foreign,),{},(0.,0.,0.),True,()))
    with pytest.raises(iso.PreconditionFailed):owner.monitor_host()
    assert stopped==[True]


def test_artifact_overflow_is_incomplete_not_zero_drops(tmp_path):
    writer=ArtifactWriter(tmp_path,max_bytes=50)
    writer.record(dict(kind='input',source='imu',sequence='1'))
    path=writer.finalize(dict(passed=True,drop_count=None))
    result=json.loads(path.read_text())
    assert result['complete'] is False and result['results']['passed'] is False
    assert result['results']['drop_count'] is None and result['errors']


def test_passive_proc_parse_preserves_unknown(tmp_path):
    (tmp_path/'loadavg').write_text('1 2 3 1/1 5\n');(tmp_path/'net').mkdir()
    for name in ('udp','udp6','tcp','tcp6'):(tmp_path/'net'/name).write_text('header\n')
    (tmp_path/'123').mkdir()  # missing stat/cmdline/exe is unknown, never assumed safe
    snapshot=iso.inspect_host(tmp_path)
    assert not snapshot.complete and snapshot.errors


def test_preflight_cli_never_launches_or_sends(tmp_path,setup,monkeypatch):
    import importlib.util
    paths,cfg,clean=setup
    source=Path(__file__).resolve().parents[2]/'tools/sdk/test_runtime_v2.py'
    spec=importlib.util.spec_from_file_location('p4a_cli',source)
    cli=importlib.util.module_from_spec(spec);spec.loader.exec_module(cli)
    cfg['runtime_window_approved']=False
    config_path=tmp_path/'config.json';config_path.write_text(json.dumps(cfg))
    for env,key in cli.PATH_ENV.items():monkeypatch.setenv(env,str(paths[key]))
    out=tmp_path/'preflight'
    assert cli.main(['--mode','preflight','--output',str(out),'--config',str(config_path)])==2
    manifest=json.loads((out/'manifest.json').read_text())
    assert manifest['results']['hardware_used'] is False
    assert manifest['results']['dora_runtime_started'] is False
    assert manifest['results']['allowed'] is False


def test_runner_path_is_not_a_robot_process(setup):
    paths,cfg,clean=setup
    runner=iso.ProcessIdentity(10,1,1,'/usr/bin/python3',('python3','/home/nvidia/nvme/dora-lab/tmp/DORA_NAV-sdk-local/tools/sdk/test_runtime_v2.py','--mode','preflight'))
    snapshot=iso.HostSnapshot((runner,),{},(0.,0.,0.),True,())
    assert iso.preflight(paths,cfg,snapshot).allowed


def test_python_chassis_script_is_a_robot_process(setup):
    paths,cfg,clean=setup
    chassis=iso.ProcessIdentity(10,1,1,'/usr/bin/python3',('python3','/x/chassis.py'))
    assert not iso.preflight(paths,cfg,iso.HostSnapshot((chassis,),{},(0.,0.,0.),True,())).allowed


def test_reused_owned_pid_is_foreign_during_monitor(tmp_path,setup,monkeypatch):
    paths,cfg,clean=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg)
    owner.owned[55]=iso.ProcessIdentity(55,100,1,'dora',('dora','run'))
    reused=iso.ProcessIdentity(55,200,1,'dora',('dora','daemon'))
    monkeypatch.setattr(iso,'inspect_host',lambda:iso.HostSnapshot((reused,),{},(0.,0.,0.),True,()))
    monkeypatch.setattr(owner,'terminate',lambda:False)
    with pytest.raises(iso.PreconditionFailed):owner.monitor_host()


def test_artifacts_redact_credentials_but_keep_budget_evidence(tmp_path):
    writer=ArtifactWriter(tmp_path)
    writer.record(dict(config=dict(navcmd=dict(token='do-not-log'),tick_ns=20000000),authorization=dict(applied_fence_seq='2')))
    manifest=writer.finalize(dict(passed=False,token='do-not-log'))
    assert 'do-not-log' not in manifest.read_text()
    events=(tmp_path/'events.jsonl').read_text()
    assert 'do-not-log' not in events and json.loads(events)['config']['tick_ns']==20000000
    assert json.loads(events)['authorization']['applied_fence_seq']=='2'


def test_artifacts_accept_numeric_port_keys_and_redact_named_tokens(tmp_path):
    writer=ArtifactWriter(tmp_path)
    assert writer.record(dict(snapshot=dict(ports={12345:[99]}),nav_token='hidden',client_token='hidden2'))
    writer.finalize(dict(passed=False))
    value=json.loads((tmp_path/'events.jsonl').read_text())
    assert value['snapshot']['ports']=={'12345':[99]}
    assert value['nav_token']==value['client_token']=='[redacted]'


@pytest.mark.parametrize('change',['ready','boot','robot','resource','roster'])
def test_describe_must_match_full_ready_binding(tmp_path,setup,change):
    from copy import deepcopy
    paths,cfg,_=setup;cfg['expected_scope']=dict(robot_id='p4a-hunter',resource='base',boot_id='boot')
    owner=iso.OwnedRun(tmp_path/'run',paths,cfg)
    roster=dict(navcmd='graph',cmd_gate='gate',chassis='driver')
    challenge=dict(run_id='test-run',graph_id='graph',manifest_sha256=iso.canonical_sha({}),boot_id='boot',roster=roster)
    value=dict(protocol='nav-exec/2',simulated=True,ready=True,source_ready=True,restart_required=False,manifest={},roster=roster,roster_sha256=iso.canonical_sha(roster),binding=dict(robot_id='p4a-hunter',resource='base',boot_id='boot',graph_id='graph',backend_instance='graph',gate_instance='gate',driver_instance='driver'))
    owner.verify_describe(dict(ok=True,value=value),challenge);assert owner.verified
    value=deepcopy(value)
    if change=='ready':value['ready']=False
    elif change=='roster':value['roster']['chassis']='other'
    else:value['binding'][dict(boot='boot_id',robot='robot_id',resource='resource')[change]]='other'
    with pytest.raises(iso.PreconditionFailed):owner.verify_describe(dict(ok=True,value=value),challenge)
    assert not owner.verified


def test_runtime_preflight_requires_pidfd_support(setup,monkeypatch):
    paths, config, snapshot = setup
    monkeypatch.delattr(iso.os, 'pidfd_open', raising=False)
    check = iso.preflight(paths, config, snapshot)
    assert not check.allowed
    assert any('pidfd' in reason for reason in check.reasons)


class FakeProcesses:
    """Owned processes whose threads take a few polls to stop. SIGTERM kills a process
    without a handler even while stopped; one with a handler only exits after SIGCONT."""
    def __init__(self,monkeypatch,owner,handlers=(),stuck=()):
        self.alive={};self.state={};self.pending=set();self.calls=[];self.polls=0;self.handlers=set(handlers);self.stuck=set(stuck)
        for pid in (55,56,57):
            identity=iso.ProcessIdentity(pid,100+pid,1,'node',('node',str(pid)));owner.owned[pid]=identity;self.alive[pid]=identity;self.state[pid]='R'
        monkeypatch.setattr(iso,'read_identity',lambda pid:self.alive.get(pid));monkeypatch.setattr(iso,'live_task_states',lambda identity,proc_root=None:[])  # faked processes have no /proc entry
        monkeypatch.setattr(iso,'threads_stopped',self.stopped);monkeypatch.setattr(iso,'signal_owned',self.send)
    def stopped(self,pid):
        self.polls+=1
        if self.polls>4 and self.state.get(pid)=='stopping' and pid not in self.stuck:self.state[pid]='T'
        return pid not in self.alive or self.state[pid]=='T'
    def send(self,identity,sig):
        if identity.pid not in self.alive:raise iso.PreconditionFailed('process identity changed')
        self.calls.append((identity.pid,sig))
        if sig==signal.SIGSTOP:self.state[identity.pid]='stopping'
        elif sig==signal.SIGTERM:
            self.fatal_while_running=getattr(self,'fatal_while_running',[])+[p for p in self.alive if self.state[p]!='T']
            if identity.pid in self.handlers:self.pending.add(identity.pid)
            else:self.alive.pop(identity.pid)
        elif sig==signal.SIGCONT:
            self.state[identity.pid]='R'
            if identity.pid in self.pending:self.alive.pop(identity.pid)
        elif sig==signal.SIGKILL:self.alive.pop(identity.pid)
    def order(self,sig):return [i for i,(_,s) in enumerate(self.calls) if s==sig]


def test_teardown_freezes_every_owned_process_before_any_fatal_signal(tmp_path,setup,monkeypatch):
    # Orin P4A diagnostic 6: the harness's SIGTERM (default action, fatal) reached the
    # chassis wrapper inside one 5 KB trace write(); the kernel ended that write at a
    # page boundary and the evaluator rejected the cut last line. A stopped process is
    # never inside write(). Offline reproduction (Orin ext4): plain SIGTERM cut 56/200
    # files, all page-aligned; freeze first, then SIGTERM, then SIGCONT cut 0/200.
    paths,cfg,_=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);fake=FakeProcesses(monkeypatch,owner)
    assert owner.terminate() and owner.cleanup_complete
    stops,terms=fake.order(signal.SIGSTOP),fake.order(signal.SIGTERM)
    assert len(stops)==3 and len(terms)==3 and max(stops)<min(terms)
    assert fake.fatal_while_running==[] and signal.SIGKILL not in [s for _,s in fake.calls]


def test_teardown_continues_frozen_processes_so_sigterm_handlers_run(tmp_path,setup,monkeypatch):
    paths,cfg,_=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);fake=FakeProcesses(monkeypatch,owner,handlers={55})
    started=__import__('time').monotonic()
    assert owner.terminate() and owner.cleanup_complete
    assert __import__('time').monotonic()-started<cfg['cleanup_seconds']/2
    assert fake.order(signal.SIGCONT) and min(fake.order(signal.SIGCONT))>max(fake.order(signal.SIGTERM))
    assert signal.SIGKILL not in [s for _,s in fake.calls]


def test_teardown_freeze_wait_is_bounded_and_never_skips_termination(tmp_path,setup,monkeypatch):
    paths,cfg,_=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);fake=FakeProcesses(monkeypatch,owner,stuck={56})
    monkeypatch.setattr(iso,'FREEZE_SECONDS',.05);started=__import__('time').monotonic()
    assert owner.terminate() and owner.cleanup_complete
    assert __import__('time').monotonic()-started<1 and len(fake.order(signal.SIGTERM))==3


def test_threads_stopped_requires_every_thread_stopped_or_gone(tmp_path):
    def proc(pid,*states):
        for tid,state in enumerate(states):
            d=tmp_path/str(pid)/'task'/str(pid+tid);d.mkdir(parents=True);(d/'stat').write_text(f'{pid+tid} (py thr) {state} 1 2 3\n')
    proc(10,'T','t');proc(11,'T','R');proc(12,'Z');proc(13,'T','D')
    assert iso.threads_stopped(10,tmp_path) and iso.threads_stopped(12,tmp_path) and iso.threads_stopped(99,tmp_path)
    assert not iso.threads_stopped(11,tmp_path) and not iso.threads_stopped(13,tmp_path)


def owned_exit_race(tmp_path,setup,monkeypatch,*,gone):
    # Orin P4A shakedown kill_gate: pure_pursuit exited by itself once the gate died.
    # inspect_host() still listed it; the owned-listener pass then saw it gone.
    paths,cfg,clean=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);stopped=[]
    node=iso.ProcessIdentity(77,500,1,'/b/pure_pursuit_dora_node',('/b/pure_pursuit_dora_node',))
    owner.owned[77]=node
    monkeypatch.setattr(iso,'inspect_host',lambda:iso.HostSnapshot((node,),{},(0.,0.,0.),True,()))
    monkeypatch.setattr(iso,'read_identity',lambda pid,root=None:None if pid in gone else node if pid==77 else None)
    monkeypatch.setattr(iso,'read_socket_inodes',lambda root,udp_only=False:({},[]))
    monkeypatch.setattr(owner,'terminate',lambda:stopped.append(True) or True)
    return owner,stopped


def test_owned_process_exiting_during_a_monitor_sample_is_not_foreign(tmp_path,setup,monkeypatch):
    owner,stopped=owned_exit_race(tmp_path,setup,monkeypatch,gone={77})
    snapshot=owner.monitor_host()
    assert stopped==[] and snapshot.complete and not iso.host_reasons(snapshot,{77})


def test_owned_process_still_running_after_a_monitor_sample_stays_owned(tmp_path,setup,monkeypatch):
    owner,stopped=owned_exit_race(tmp_path,setup,monkeypatch,gone=set())
    monkeypatch.setattr(iso.Path,'iterdir',lambda self:iter(()))  # no fds
    owner.monitor_host()
    assert stopped==[]


# Orin P4A shakedown 5: a SIGKILLed task in D state dies only when its I/O completes.
def _stuck_owner(tmp_path,setup,monkeypatch,survivors):
    paths,cfg,_=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);owner.config['cleanup_seconds']=0.05
    identity=iso.ProcessIdentity(55,100,1,'dora',('dora','run'));owner.owned[55]=identity;alive={55:identity};calls=[]
    monkeypatch.setattr(iso,'read_identity',lambda pid:alive.get(pid));monkeypatch.setattr(iso,'live_task_states',lambda identity,proc_root=None:[])  # faked processes have no /proc entry
    monkeypatch.setattr(iso,'signal_owned',lambda identity,sig:calls.append(sig))
    monkeypatch.setattr(iso,'threads_stopped',lambda pid:True)
    def wait_after_kill(identities,proc_root=None):
        calls.append(('wait_after_kill',[p.pid for p in identities]))
        if not survivors:alive.clear()
        return [p for p in identities if p.pid in alive]
    monkeypatch.setattr(iso,'wait_after_kill',wait_after_kill)
    return owner,calls


def test_teardown_waits_for_an_uninterruptible_task_after_sigkill(tmp_path,setup,monkeypatch):
    owner,calls=_stuck_owner(tmp_path,setup,monkeypatch,survivors=False)
    assert owner.terminate() and owner.cleanup_complete
    assert calls[-2:]==[signal.SIGKILL,('wait_after_kill',[55])]


def test_teardown_still_fails_if_the_task_outlives_the_kill_wait(tmp_path,setup,monkeypatch):
    owner,calls=_stuck_owner(tmp_path,setup,monkeypatch,survivors=True)
    assert owner.terminate() is False and owner.cleanup_complete is False


def _spawn_recorder(monkeypatch,paths):
    calls=[];identity=iso.ProcessIdentity(55,100,1,str(paths['dora_cli']),('dora','run'))
    class Child:pid=55
    def spawn(args,**kwargs):calls.append((args,kwargs));return Child()
    monkeypatch.setattr(iso.subprocess,'Popen',spawn);monkeypatch.setattr(iso,'read_identity',lambda pid:identity)
    return calls


def test_launch_without_extra_env_inherits_the_environment_unchanged(tmp_path,setup,monkeypatch):
    # P4A path: no explicit env, exactly as before the P4B zenoh overlay.
    paths,cfg,clean=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);calls=_spawn_recorder(monkeypatch,paths)
    flow=tmp_path/'flow.yml';flow.write_text('nodes: []\n')
    owner.launch(flow,iso.sha256(flow))
    assert 'env' not in calls[0][1]
    owner.close_logs()


def test_launch_passes_the_p4b_zenoh_overlay_to_dora_run(tmp_path,setup,monkeypatch):
    paths,cfg,clean=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);calls=_spawn_recorder(monkeypatch,paths)
    flow=tmp_path/'flow.yml';flow.write_text('nodes: []\n');overlay=tmp_path/'zenoh-overlay.json5';overlay.write_text('{}')
    monkeypatch.delenv('ZENOH_CONFIG',raising=False)
    owner.launch(flow,iso.sha256(flow),extra_env={'DORA_ZENOH_CONFIG_OVERLAY':str(overlay)})
    env=calls[0][1]['env']
    assert env['DORA_ZENOH_CONFIG_OVERLAY']==str(overlay) and env['PATH']==iso.os.environ['PATH']
    assert calls[0][0]==[str(paths['dora_cli']),'run',str(flow),'--stop-after','240s']
    owner.close_logs()


@pytest.mark.parametrize('case',['unknown_key','whole_config','missing_file'])
def test_launch_refuses_other_env_before_spawn(tmp_path,setup,monkeypatch,case):
    paths,cfg,clean=setup;owner=iso.OwnedRun(tmp_path/'run',paths,cfg);calls=_spawn_recorder(monkeypatch,paths)
    flow=tmp_path/'flow.yml';flow.write_text('nodes: []\n');overlay=tmp_path/'zenoh-overlay.json5';overlay.write_text('{}')
    extra={'DORA_ZENOH_CONFIG_OVERLAY':str(overlay)}
    if case=='unknown_key':extra['RUST_LOG']='debug'
    elif case=='whole_config':monkeypatch.setenv('ZENOH_CONFIG',str(overlay))
    else:extra['DORA_ZENOH_CONFIG_OVERLAY']=str(tmp_path/'absent.json5')
    with pytest.raises(iso.PreconditionFailed):owner.launch(flow,iso.sha256(flow),extra_env=extra)
    assert not calls and not owner.owned


# P4B targeted check 2026-12-06 (after fix A): at teardown an owned super_lio, whose 64 MiB SHM pool the kernel was
# still freeing, stayed alive in R with no address space (empty cmdline, same start ticks) for more than the 100 ms
# read_identity settles, and the ValueError escaped terminate as "cleanup ValueError". Teardown knows the owned
# identity: the same task still exiting is present, so it is waited for within the existing bounds, never signalled
# unverified, and cleanup is proven only once it is gone.
def _owned_task_exiting_at_teardown(tmp_path,paths,cfg,monkeypatch,*,live_checks,exiting_from='sigcont'):
    owner=iso.OwnedRun(tmp_path/'run',paths,dict(cfg,cleanup_seconds=0.2))
    identity=iso.ProcessIdentity(55,100,1,'super_lio_dora_node',('super_lio_dora_node',))
    owner.owned[55]=identity;state=dict(phase='exiting' if exiting_from=='start' else 'alive',checks=0);calls=[]
    def read_identity(pid):
        if state['phase']=='alive':return identity
        if state['phase']=='exiting':raise ValueError('live process cmdline unavailable')
        return None
    def live_task_states(ident,proc_root=None):
        if state['phase']=='exiting':
            state['checks']+=1
            if state['checks']>live_checks:state['phase']='gone'
        return {'alive':['S'],'exiting':['R']}.get(state['phase'],[])
    def signal_owned(ident,sig):
        read_identity(ident.pid)  # the real one verifies identity first
        calls.append(sig)
        if sig==signal.SIGCONT:state['phase']='exiting'  # the pending SIGTERM takes effect
    monkeypatch.setattr(iso,'read_identity',read_identity);monkeypatch.setattr(iso,'live_task_states',live_task_states)
    monkeypatch.setattr(iso,'signal_owned',signal_owned);monkeypatch.setattr(iso,'threads_stopped',lambda pid:True)
    return owner,calls


def test_teardown_waits_for_an_owned_task_exiting_without_an_address_space(tmp_path,setup,monkeypatch):
    paths,cfg,_=setup;owner,calls=_owned_task_exiting_at_teardown(tmp_path,paths,cfg,monkeypatch,live_checks=3)
    assert owner.terminate() is True and owner.cleanup_complete
    assert calls==[signal.SIGSTOP,signal.SIGTERM,signal.SIGCONT]


def test_teardown_never_signals_an_unverifiable_exiting_task_and_waits_for_it(tmp_path,setup,monkeypatch):
    paths,cfg,_=setup;owner,calls=_owned_task_exiting_at_teardown(tmp_path,paths,cfg,monkeypatch,live_checks=3,exiting_from='start')
    assert owner.terminate() is True and owner.cleanup_complete
    assert calls==[]


def test_teardown_still_fails_closed_when_the_exiting_task_outlives_the_bound(tmp_path,setup,monkeypatch):
    paths,cfg,_=setup;owner,calls=_owned_task_exiting_at_teardown(tmp_path,paths,cfg,monkeypatch,live_checks=10**9)
    assert owner.terminate() is False and owner.cleanup_complete is False
    assert signal.SIGKILL not in calls  # identity unverifiable: never signalled
