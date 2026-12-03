import importlib
import json
from test_execution_journal import journal,goal

def channel(capacity=4):
    cls=importlib.import_module('execution_channel').ExecutionChannel
    return cls(journal(),token='secret',timeout_ns=100,max_pending=capacity)

def request(op,params,rid='request',token='secret'):
    return json.dumps(dict(v='nav-exec/1',id=rid,token=token,op=op,params=params)).encode()

def gate_reply(out,ok=True):
    return dict(id=out[0][1]['id'],ok=ok,value=dict(revoked=ok),state=dict(backend_instance='nav-instance',control_epoch='2',armed=False))

def test_no_fence_reply_before_actual_gate_acknowledges():
    c=channel();out,replies=c.receive(request('revoke',dict(control_epoch='2')),('local',1),10)
    assert not replies and out[0][0]=='execution_control'
    replies=c.finish(gate_reply(out),20)
    assert replies[0][0]==('local',1) and replies[0][1]['ok']
    assert replies[0][1]['id']=='request' and replies[0][1]['value']['revoked']
    assert not c.journal.armed
    assert c.finish(gate_reply(out),21)==[]

def test_timeout_is_unknown_and_late_ack_does_not_prove_delivery():
    c=channel();out,replies=c.receive(request('revoke',dict(control_epoch='2')),('local',1),10)
    assert c.expire(109)==[]
    expired=c.expire(110)
    assert expired[0][1]['ok'] is False and expired[0][1]['error']=='gate_result_unknown'
    assert c.finish(gate_reply(out),111)==[]

def test_control_credentials_capacity_and_reply_identity_are_checked():
    c=channel(1)
    out,replies=c.receive(request('revoke',dict(control_epoch='2'),token='wrong'),('local',1),10)
    assert not out and not replies[0][1]['ok']
    out,_=c.receive(request('revoke',dict(control_epoch='2')),('local',1),10)
    denied,replies=c.receive(request('revoke',dict(control_epoch='2'),'another'),('local',2),10)
    assert not denied and not replies[0][1]['ok']
    wrong=gate_reply(out);wrong['id']='unrelated';assert c.finish(wrong,20)==[]
    assert c.finish(gate_reply(out),20)[0][1]['ok']

def test_retirement_prevents_later_dispatch_even_if_goal_was_unknown():
    c=channel();g=goal()
    out,_=c.receive(request('retire',g['execution']),('local',1),10)
    c.finish(gate_reply(out),20)
    outputs,replies=c.receive(request('dispatch',dict(goal=g)),('local',1),21)
    assert outputs==[] and not replies[0][1]['ok']
