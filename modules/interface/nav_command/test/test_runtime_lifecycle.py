"""Production relay/entrypoint tests; all Dora/socket boundaries are in memory."""
import copy
import json
import sys
import types
from collections import deque
import pytest
from test_execution_v2 import started, rearm, request, gate_reply, prepare, registry, config
from execution_v2 import ExecutionRelayV2
from execution_journal import ExecutionJournal
import nav_command


class DatagramQueue:
    def __init__(self, requests):
        self.requests=deque(requests);self.sent=[]
    def recvfrom(self, size):
        if not self.requests:raise BlockingIOError
        return self.requests.popleft(),('client',1)
    def sendto(self, data, peer):self.sent.append(json.loads(data))


def test_describe_during_bootstrap_is_bounded():
    r=registry();r.ready=False
    j=ExecutionJournal(robot_id='r',resource='base',boot_id='boot',backend_instance='nav',max_goals=32)
    c=ExecutionRelayV2(r,j,config())
    sock=DatagramQueue([request('describe',{},str(i)) for i in range(33)])
    emitted=[]
    nav_command.drain_execution(sock,lambda p,v:emitted.append((p,v)),j,token='secret',now_ns=lambda:4,channel=c)
    assert len(sock.sent)==32 and len(sock.requests)==1
    assert all(x['ok'] and not x['value']['source_ready'] and not x['value']['ready'] for x in sock.sent)
    assert not emitted
    _,replies=c.receive(request('health',{}),'client',5)
    assert not replies[0][1]['ok']


def test_gate_silence_not_renewed_by_local_ticks():
    c,_=started();c.config.update(gate_state_timeout_ns=400_000_000,tick_timeout_ns=500_000_000,health_max_ttl_ns=1_500_000_000)
    for seq,now in enumerate((100_000_009,200_000_009,300_000_009),1):
        c.tick(now)
        pulse=dict(binding=c.binding,simulated=True,sequence=str(seq),issued_at_ns=str(now),valid_until_ns=str(now+1_000_000_000))
        _,replies=c.receive(request('health',pulse),'client',now)
        assert replies[0][1]['ok']
    out,_=c.tick(400_000_009)
    assert c.failed and not c.ready and c.reason=='gate_state_stale'
    assert any(port=='execution_control' and m['op']=='stop_unbound' for port,m in out)
    _,replies=c.receive(request('describe',{}),'client',400_000_010)
    assert replies[0][1]['value']['restart_required']


@pytest.mark.parametrize('port',['execution_reply','gate','pose','trust','chassis','reply_pose',None])
def test_closed_reply_aborts_pending_rearm(port):
    c,f=started();out,_=c.receive(request('rearm',rearm(c,f)),'client',20);command=out[0][1]
    out,replies=c.on_input_closed(port,21)
    assert c.failed and not c.ready and replies and not replies[0][1]['ok']
    assert any(p=='execution_control' and m['op']=='revoke' for p,m in out)
    later,_=c.on_gate_reply(prepare(c,command),22)
    assert not any(p=='arm' for p,_ in later)


def test_optional_debug_closure_does_not_withdraw_binding():
    c,_=started();assert c.on_input_closed('debug_unbound',20)==([],[])
    assert c.ready and not c.failed


@pytest.mark.parametrize('bad',['unknown_reply','foreign','malformed'])
def test_bad_gate_packets_never_refresh_liveness(bad):
    c,_=started();c.config['gate_state_timeout_ns']=40
    c.tick(30)
    if bad=='unknown_reply':c.on_gate_reply(gate_reply({'id':'unknown'},c),40)
    elif bad=='foreign':
        state=gate_reply({'id':'x'},c)['state'];state['binding']['gate_instance']='another'
        c.on_gate_state(state,40)
    else:
        out,_=c.receive(request('state',{}),'client',35)
        malformed=gate_reply(out[0][1],c);malformed['phase']='not-a-phase'
        c.on_gate_reply(malformed,40)
    c.tick(49)
    assert c.failed and not c.ready


def test_fresh_gate_probe_renews_only_its_own_liveness():
    c,_=started();c.config['gate_state_timeout_ns']=40
    out,_=c.tick(30);probe=next(v for port,v in out if port=='execution_control' and v['op']=='state')
    c.on_gate_reply(gate_reply(probe,c),40)
    c.tick(49);assert c.ready
    c.tick(80);assert c.failed and c.reason=='gate_state_stale'


def install_bootstrap_main(tmp_path,monkeypatch,events):
    from source_binding import manifest_hash
    manifest=registry().manifest
    template=dict(source_id='navcmd',frame='map',config_revision='test',simulated=True,policy=dict(bindings={'pose':None,'trust':None}))
    manifest['nodes']['navcmd']['config_sha256']=manifest_hash(template);manifest['timeout_ns']='2000000000'
    cfg=config();cfg.update(protocol='nav-exec/2',port=12001,max_goals=32,startup_timeout_ns=2_000_000_000,tick_timeout_ns=1_000_000_000,gate_state_timeout_ns=1_000_000_000)
    for key,value in [('NAV_SOURCE_CONFIG',template),('NAV_SOURCE_BINDING',dict(manifest=manifest,node_id='navcmd')),('NAV_EXECUTION_CONFIG',cfg)]:
        path=tmp_path/(key+'.json');path.write_text(json.dumps(value));monkeypatch.setenv(key,str(path))
    monkeypatch.setenv('NAV_COMMAND_PORT','12002');monkeypatch.setenv('NAV_API_PORT','off')
    emitted=[];sockets={}
    class Node:
        def __iter__(self):return iter(events)
        def send_output(self,port,value):emitted.append((port,json.loads(value)))
    def fake_socket(port):
        s=DatagramQueue([request('describe',{})] if port==12001 else []);sockets[port]=s;return s
    monkeypatch.setattr(nav_command,'make_socket',fake_socket)
    monkeypatch.setitem(sys.modules,'dora',types.SimpleNamespace(Node=Node))
    monkeypatch.setitem(sys.modules,'numpy',types.SimpleNamespace(frombuffer=lambda data,dtype:data,uint8='u8'))
    monkeypatch.setitem(sys.modules,'pyarrow',types.SimpleNamespace(array=lambda data:data))
    return emitted,sockets


def test_production_main_drains_describe_before_source_activation(tmp_path,monkeypatch):
    _,sockets=install_bootstrap_main(tmp_path,monkeypatch,[dict(type='INPUT',id='tick',value=None)])
    nav_command.main()
    replies=sockets[12001].sent
    assert len(replies)==1 and replies[0]['ok']
    assert not replies[0]['value']['source_ready'] and not replies[0]['value']['ready']


@pytest.mark.parametrize('kind',['INPUT_CLOSED','STOP','ERROR','NODE_FAILED'])
def test_production_main_does_not_process_after_terminal_event(tmp_path,monkeypatch,kind):
    events=[dict(type=kind,id='execution_reply'),dict(type='INPUT',id='tick',value=None)]
    emitted,sockets=install_bootstrap_main(tmp_path,monkeypatch,events)
    nav_command.main()
    assert not any(port=='source_control' and payload['kind']=='challenge' for port,payload in emitted)
    assert not sockets[12001].sent
    assert any(port=='execution_control' and payload['op']=='stop_unbound' for port,payload in emitted)


def test_queued_gate_states_cannot_keep_paused_gate_alive():
    c,_=started();c.config['gate_state_timeout_ns']=40
    state=gate_reply({'id':'state'},c)['state']
    c.tick(30);c.on_gate_state(state,39)
    c.tick(60)
    assert c.failed and c.reason=='gate_state_stale'


def test_fresh_probe_reply_uses_request_time_not_delayed_receive_time():
    c,_=started();c.config['gate_state_timeout_ns']=40
    outputs,_=c.tick(30)
    probe=next(v for p,v in outputs if p=='execution_control' and v['op']=='state')
    c.on_gate_reply(gate_reply(probe,c),39)
    assert c._last_gate_seen==30
    c.on_gate_reply(gate_reply(probe,c),45)
    assert c._last_gate_seen==30
    c.tick(69);c.tick(70)
    assert c.failed and c.reason=='gate_state_stale'
