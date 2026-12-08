import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import copy
import json
import pytest
from source_binding import SourceRegistry
from execution_journal import ExecutionJournal
from execution_v2 import ExecutionRelayV2


def registry():
    nodes={n:dict(reply_port='reply_'+n,source_ids=[n],frame='map',config_revision='test',config_sha256='a'*64) for n in ['navcmd','gate','chassis','pose','trust']}
    r=SourceRegistry(dict(v=1,simulated=True,timeout_ns='100',nodes=nodes,edges=[]),'nav','boot')
    r.tick(0)
    base={k:v for k,v in r.challenge.items() if k not in ['kind','deadline_ns']}
    for n in r.peers:r.on_reply('reply_'+n,dict(base,kind='hello',node_id=n,source_instance=n+'-instance'),1)
    for kind,t in [('installed',2),('activated',3)]:
        for n in r.peers:r.on_reply('reply_'+n,dict(base,kind=kind,node_id=n,source_instance=n+'-instance',roster_sha256=r.description()['roster_sha256']),t)
    assert r.ready
    return r


def config(capacity=4):
    return dict(robot_id='r',resource='base',token='secret',simulated=True,gate_source='gate',driver_source='chassis',relay_timeout_ns=100,startup_timeout_ns=100,tick_timeout_ns=50,max_pending=capacity,max_operations=32,health_max_ttl_ns=200,gate_state_timeout_ns=200)


def request(op,params,rid='rpc'):
    return json.dumps(dict(v='nav-exec/2',id=rid,token='secret',op=op,params=params)).encode()


def gate_reply(command,c,*,phase='final',value=None,armed=False,epoch='1',ok=True):
    return dict(id=command['id'],phase=phase,ok=ok,value=value,state=dict(binding=copy.deepcopy(c.binding),simulated=True,bound=True,armed=armed,control_epoch=epoch,fence_seq='1',reason='awaiting_lease' if armed else 'revoked',attempt_id=None,restart_required=False))


def ack(c,req,at=9):
    receipt=dict(robot_id='r',resource='base',backend_instance='nav',control_epoch=req['control_epoch'])
    receipt.update(dict(revoked=True) if req['kind']=='revoke' else dict(retired=True,backend_goal_id=req['backend_goal_id']))
    return dict(request=req,fence_seq='1',applied_fence_seq='1',ack_at_ns=str(at),receipt=receipt)


def started(capacity=4,**relay_kw):
    r=registry();j=ExecutionJournal(robot_id='r',resource='base',boot_id='boot',backend_instance='nav',max_goals=32,source_protocol='nav-source/1')
    c=ExecutionRelayV2(r,j,config(capacity),**relay_kw)
    out,_=c.tick(4);discover=next(x[1] for x in out if x[0]=='arm')
    d={k:discover[k] for k in ['v','operation_id','robot_id','resource','boot_id','driver_instance','simulated','valid_until_ns']};d.update(kind='discovery',bind_nonce='nonce',state='disarmed')
    out,_=c.on_chassis(d,5);bind=next(x[1] for x in out if x[0]=='arm')
    b={k:bind[k] for k in ['v','operation_id','binding','simulated','bind_nonce']};b.update(kind='bound',state='disarmed')
    out,_=c.on_chassis(b,6);bc=next(x[1] for x in out if x[0]=='execution_control')
    out,_=c.on_gate_reply(gate_reply(bc,c,epoch='0'),7);rev=next(x[1] for x in out if x[0]=='execution_control')
    fence=ack(c,rev['params']);c.on_gate_reply(gate_reply(rev,c,value=fence),9)
    assert c.ready
    return c,dict(ack=fence,receipt_ns='10',receipt_boot_id='boot')


def rearm(c,f):
    a=dict(binding=c.binding,simulated=True,attempt_id='arm',expected_epoch='1',new_epoch='2',stop_revision='0',reason='offline',D_driver='80',D_gate='90',D_relay='100',D_provider='110')
    return dict(attempt=a,fence=f)


def prepare(c,control):
    return gate_reply(control,c,phase='prepare',value=dict(v=2,kind='prepare_arm',binding=c.binding,simulated=True,attempt=control['params']['attempt'],fence_seq='1'),epoch='2')


def test_prepare_is_not_final_reply():
    c,f=started();out,replies=c.receive(request('rearm',rearm(c,f)),('client',1),20)
    assert not replies;ctrl=out[0][1]
    out,replies=c.on_gate_reply(prepare(c,ctrl),21)
    assert not replies and out[0][0]=='arm'
    assert c.on_gate_reply(prepare(c,ctrl),22)==([],[])
    out,replies=c.on_gate_reply(gate_reply(ctrl,c,value=dict(armed=True,control_epoch='2',attempt_id='arm'),armed=True,epoch='2'),23)
    assert not out and replies[0][1]['ok'] and replies[0][1]['id']=='rpc'


def test_expired_rpc_does_not_emit_arm():
    c,f=started();out,_=c.receive(request('rearm',rearm(c,f)),('client',1),20);ctrl=out[0][1]
    out,replies=c.tick(100)
    assert any(x[0]=='execution_control' and x[1]['op']=='revoke' for x in out)
    assert replies and replies[0][1]['error']=='gate_result_unknown'
    out,_=c.on_gate_reply(prepare(c,ctrl),101)
    assert all(x[0]!='arm' for x in out)


def test_stop_between_prepare_and_ack():
    c,f=started();out,_=c.receive(request('rearm',rearm(c,f)),('client',1),20);ctrl=out[0][1];c.on_gate_reply(prepare(c,ctrl),21)
    stop=dict(binding=c.binding,simulated=True,operation_id='stop',kind='revoke',control_epoch='2',stop_revision='1')
    out,replies=c.receive(request('revoke',stop,'stop-rpc'),('client',1),22)
    assert out and replies and not replies[0][1]['ok']
    out,replies=c.on_gate_reply(gate_reply(ctrl,c,armed=True,epoch='2'),23)
    assert not replies and all(x[0]!='arm' for x in out)


def test_lost_final_queries_same_attempt():
    c,f=started();out,_=c.receive(request('rearm',rearm(c,f)),('client',1),20);ctrl=out[0][1];c.on_gate_reply(prepare(c,ctrl),21)
    out,_=c.receive(request('state',dict(attempt_id='arm'),'query'),('client',1),22)
    assert out[0][1]['params']==dict(attempt_id='arm') and out[0][1]['op']=='state'
    assert all(x[0]!='arm' for x in out)


def test_health_preserves_issued_deadline():
    c,f=started();h=dict(binding=c.binding,simulated=True,sequence='1',issued_at_ns='10',valid_until_ns='90')
    out,_=c.receive(request('health',h),('client',1),20)
    assert out[0][1]['params']==h
    c.tick(30);out,_=c.receive(request('health',h,'replay'),('client',1),31)
    assert not out


def test_capacity_preserves_negative_stop_and_wrong_nonce_aborts_startup():
    c,f=started(1);c.receive(request('state',{}),('client',1),20)
    stop=dict(binding=c.binding,simulated=True,operation_id='stop',kind='revoke',control_epoch='1',stop_revision='1')
    out,replies=c.receive(request('revoke',stop,'stop'),('client',1),21)
    assert any(x[1]['op']=='revoke' for x in out)
    r=registry();j=ExecutionJournal(robot_id='r',resource='base',boot_id='boot',backend_instance='nav',max_goals=32)
    c=ExecutionRelayV2(r,j,config());out,_=c.tick(4)
    bad=dict(v=2,kind='bound',binding=c.binding,simulated=True,operation_id='unrequested',bind_nonce='wrong',state='disarmed')
    out,_=c.on_chassis(bad,5)
    assert not c.ready and all(x[0]!='arm' for x in out)


def test_registry_restart_or_closed_input_invalidates_positive_pending():
    for close in (True,False):
        c,f=started();out,_=c.receive(request('rearm',rearm(c,f)),('client',1),20);ctrl=out[0][1]
        if close:out,replies=c.close(21)
        else:c.registry.abort('restarted');out,replies=c.tick(21)
        assert not c.ready and out
        later,_=c.on_gate_reply(prepare(c,ctrl),22)
        assert all(x[0]!='arm' for x in later)


def test_pending_state_query_finishes_without_waiting_for_arm_final():
    c,f=started();out,_=c.receive(request('state',dict(attempt_id='arm'),'query'),('client',1),20)
    state=dict(armed=False,reason='pending_driver_arm',attempt_id='arm',control_epoch='2')
    out,replies=c.on_gate_reply(gate_reply(out[0][1],c,phase='pending',value=state,epoch='2'),21)
    assert not out and replies[0][1]['ok'] and replies[0][1]['value']['recorded']==state and replies[0][1]['value']['pending'] is True


def test_operation_capacity_never_blocks_negative_stop():
    c,f=started();c.config['max_operations']=1
    c.receive(request('rearm',rearm(c,f)),('client',1),20)
    stop=dict(binding=c.binding,simulated=True,operation_id='full-stop',kind='revoke',control_epoch='2',stop_revision='1')
    out,replies=c.receive(request('revoke',stop,'stop'),('client',1),21)
    assert any(x[0]=='execution_control' and x[1]['op']=='revoke' for x in out)


def test_no_positive_prepare_after_tick_stalls_even_with_reply_traffic():
    c,f=started();out,_=c.receive(request('rearm',rearm(c,f)),('client',1),20);ctrl=out[0][1]
    out,replies=c.on_gate_reply(prepare(c,ctrl),60)
    assert all(x[0]!='arm' for x in out) and replies


def test_failed_startup_remains_describable():
    c,f=started();c.close(20)
    out,replies=c.receive(request('describe',{}),('client',1),21)
    assert not out and replies[0][1]['value']['restart_required'] is True


def test_production_main_completes_startup_via_fake_dora_and_fake_datagrams(tmp_path,monkeypatch):
    import collections
    import types
    import time
    import nav_command
    from source_binding import manifest_hash
    graph_manifest=registry().manifest
    template=dict(source_id='navcmd',frame='map',config_revision='test',simulated=True,policy=dict(bindings={'pose':None,'trust':None}))
    graph_manifest['nodes']['navcmd']['config_sha256']=manifest_hash(template)
    cfg=config();cfg.update(protocol='nav-exec/2',port=9997,max_goals=32,relay_timeout_ns=2_000_000_000,startup_timeout_ns=2_000_000_000,tick_timeout_ns=1_000_000_000,gate_state_timeout_ns=1_000_000_000)
    graph_manifest['timeout_ns']='2000000000'
    for name,value in [('source',template),('binding',dict(manifest=graph_manifest,node_id='navcmd')),('execution',cfg)]:
        path=tmp_path/(name+'.json');path.write_text(json.dumps(value));monkeypatch.setenv('NAV_'+('SOURCE_CONFIG' if name=='source' else 'SOURCE_BINDING' if name=='binding' else 'EXECUTION_CONFIG'),str(path))
    class Value:
        def __init__(self,v):self.v=json.dumps(v).encode()
        def to_numpy(self,zero_copy_only=False):return self.v
    events=collections.deque([dict(type='INPUT',id='tick',value=Value(None))]);emitted=[];startup_done=[False]
    def event(port,value):events.append(dict(type='INPUT',id=port,value=Value(value)))
    class Node:
        def __iter__(self):
            while events:yield events.popleft()
        def send_output(self,port,data):
            m=json.loads(data);emitted.append((port,m))
            if port=='source_control':
                kind=m['kind'];base={k:v for k,v in m.items() if k not in ['kind','deadline_ns','roster','roster_sha256','reason']}
                for n in ['gate','chassis','pose','trust']:
                    response=dict(base,node_id=n,source_instance=n+'-instance')
                    if kind=='challenge':response['kind']='hello'
                    elif kind in ('install','activate'):response.update(kind='installed' if kind=='install' else 'activated',roster_sha256=m['roster_sha256'])
                    else:continue
                    event('reply_'+n,response)
                if kind=='activate':event('tick',None)
            elif port=='arm':
                if m['kind']=='discover':
                    answer={k:m[k] for k in ['v','operation_id','robot_id','resource','boot_id','driver_instance','simulated','valid_until_ns']};answer.update(kind='discovery',bind_nonce='nonce',state='disarmed')
                else:
                    assert m['kind']=='bind_disarmed'
                    answer={k:m[k] for k in ['v','operation_id','binding','simulated','bind_nonce']};answer.update(kind='bound',state='disarmed')
                event('chassis',answer)
            elif port=='execution_control' and m['op'] in ('bind','revoke'):
                b=m['params']['ack']['binding'] if m['op']=='bind' else m['params']['binding']
                epoch='0' if m['op']=='bind' else m['params']['control_epoch']
                state=dict(binding=b,simulated=True,bound=True,armed=False,control_epoch=epoch,fence_seq='1',reason='revoked',attempt_id=None,restart_required=False)
                value=None
                if m['op']=='revoke':
                    receipt={k:b[k] for k in ['robot_id','resource','backend_instance']};receipt.update(control_epoch=epoch,revoked=True)
                    value=dict(request=m['params'],fence_seq='1',applied_fence_seq='1',ack_at_ns=str(time.monotonic_ns()),receipt=receipt);startup_done[0]=True
                event('execution_reply',dict(id=m['id'],ok=True,phase='final',value=value,state=state))
                if m['op']=='revoke':event('tick',None)
    class Sock:
        def __init__(self,port):self.port=port;self.used=False;self.sent=[]
        def recvfrom(self,n):
            if self.port==9997 and startup_done[0] and not self.used:self.used=True;return request('describe',{}),('client',1)
            raise BlockingIOError
        def sendto(self,data,peer):self.sent.append(json.loads(data))
    sockets={}
    def fake_socket(port):sockets[port]=Sock(port);return sockets[port]
    monkeypatch.setattr(nav_command,'make_socket',fake_socket)
    monkeypatch.setitem(sys.modules,'dora',types.SimpleNamespace(Node=Node))
    monkeypatch.setitem(sys.modules,'numpy',types.SimpleNamespace(frombuffer=lambda data,dtype:data,uint8='u8'))
    monkeypatch.setitem(sys.modules,'pyarrow',types.SimpleNamespace(array=lambda data:data))
    nav_command.main()
    result=sockets[9997].sent[0]
    assert result['ok'] and result['value']['ready'] and result['value']['source_ready']
    assert result['value']['protocol']=='nav-exec/2'
    assert [m['kind'] for p,m in emitted if p=='arm']==['discover','bind_disarmed']
    assert any(p=='execution_control' and m['op']=='stop_unbound' for p,m in emitted)


def test_journal_capacity_during_retire_forces_negative_withdrawal():
    c,f=started();c.journal.max_goals=1;c.journal.retired_v2['old']={}
    stop=dict(binding=c.binding,simulated=True,operation_id='retire',kind='retire',control_epoch='1',task_id='task',backend_goal_id='new')
    out,replies=c.receive(request('retire',stop),('client',1),20)
    assert any(x[0]=='execution_control' and x[1]['op'] in ('retire','stop_unbound') for x in out)


def test_gate_losing_binding_invalidates_ready_description():
    c,f=started();state=gate_reply({'id':'state'},c)['state'];state['bound']=False
    c.on_gate_state(state,20)
    assert not c.ready


def test_rearm_query_preserves_current_revoked_state_beside_old_success():
    c,f=started();out,_=c.receive(request('state',dict(attempt_id='old'),'query'),('client',1),20)
    recorded=dict(armed=True,attempt_id='old',control_epoch='1')
    raw=gate_reply(out[0][1],c,value=recorded,armed=False,epoch='2')
    _,replies=c.on_gate_reply(raw,21)
    value=replies[0][1]['value']
    assert value['recorded']['armed'] is True and value['current']['armed'] is False
    assert value['pending'] is False


def test_missing_driver_ack_expires_and_late_startup_reply_cannot_bind():
    r=registry();j=ExecutionJournal(robot_id='r',resource='base',boot_id='boot',backend_instance='nav',max_goals=32)
    c=ExecutionRelayV2(r,j,config());out,_=c.tick(4);discover=out[0][1]
    c.tick(50);c.tick(100);out,_=c.tick(104)
    assert c.failed and not c.ready and any(x[1]['op']=='stop_unbound' for x in out)
    late={k:discover[k] for k in ['v','operation_id','robot_id','resource','boot_id','driver_instance','simulated','valid_until_ns']};late.update(kind='discovery',bind_nonce='nonce',state='disarmed')
    out,_=c.on_chassis(late,105)
    assert all(x[0]!='arm' for x in out)


def test_long_valid_attempt_id_still_produces_valid_negative_fence():
    from execution_wire import encode_message
    c,f=started();p=rearm(c,f);p['attempt']['attempt_id']='a'*128
    c.receive(request('rearm',p),('client',1),20)
    out,_=c.tick(100)
    fences=[v['params'] for port,v in out if port=='execution_control' and v['op']=='revoke']
    assert fences
    for value in fences:assert encode_message('FenceRequest',value)


def test_evidence_pending_is_returned_without_waiting_for_rpc_timeout():
    c,f=started()
    outputs,_=c.receive(request('evidence',f),'client',11)
    command=next(value for port,value in outputs if port=='execution_control')
    reply=gate_reply(command,c,phase='pending',ok=False)
    reply['error']='STOP_PENDING'
    _,replies=c.on_gate_reply(reply,12)
    assert replies and replies[0][1]['error']=='STOP_PENDING'
    assert not c.pending
