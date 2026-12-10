"""Native Nav execution acceptance journal; no SDK dependency and no motion driver."""
import copy
import importlib
import os
import sys
import pytest
sys.path.insert(0,os.path.join(os.path.dirname(__file__),'..'))


def goal(identity='goal-A',epoch='2',instance='nav-instance'):
    return dict(id=identity,source='sdk',frame='map',x=1.0,y=2.0,
                execution=dict(robot_id='r1',resource='base',task_id='task-A',backend_goal_id=identity,
                    backend_instance=instance,control_epoch=epoch,boot_id='boot-A',hard_deadline_ns='1000',
                    limits=dict(linear_speed_m_s=0.2,angular_speed_rad_s=0.3)))


def journal(capacity=4,instance='nav-instance'):
    cls=importlib.import_module('execution_journal').ExecutionJournal
    j=cls(robot_id='r1',resource='base',boot_id='boot-A',backend_instance=instance,max_goals=capacity)
    # Trusted gate input, not a field accepted from an app request.
    j.observe_gate(dict(backend_instance=instance,control_epoch='2',armed=True))
    return j


def test_duplicate_goal_never_emitted_twice_and_changed_goal_rejected():
    j=journal();g=goal()
    outputs,reply=j.dispatch(g,now_ns=10)
    assert outputs==[('goal',g)] and reply['phase']=='accepted'
    assert j.dispatch(copy.deepcopy(g),now_ns=20)==([],reply)
    changed=copy.deepcopy(g);changed['x']=3.0
    with pytest.raises(ValueError,match='conflict'):j.dispatch(changed,now_ns=20)


def test_terminal_query_survives_new_goal_and_replay_does_not_revive():
    j=journal();g=goal('dock-r2')
    j.dispatch(g,now_ns=10)
    j.on_status(dict(id='dock-r2',state='SUCCEEDED',execution=g['execution']))
    j.dispatch(goal('other'),now_ns=20)
    assert j.lookup('dock-r2')['phase']=='succeeded'
    assert j.dispatch(g,now_ns=2000)==([],j.lookup('dock-r2'))
    assert j.lookup('unknown')['phase'] is None
    # Late ACTIVE cannot overwrite a terminal result.
    j.on_status(dict(id='dock-r2',state='ACTIVE',execution=g['execution']))
    assert j.lookup('dock-r2')['phase']=='succeeded'


def test_old_instance_epoch_deadline_and_unarmed_requests_rejected():
    j=journal()
    for g in [goal(epoch='1'),goal(instance='previous')]:
        with pytest.raises(ValueError):j.dispatch(g,now_ns=10)
    with pytest.raises(ValueError):j.dispatch(goal(),now_ns=1000)
    j.observe_gate(dict(backend_instance='nav-instance',control_epoch='2',armed=False))
    with pytest.raises(ValueError):j.dispatch(goal(),now_ns=10)
    restarted=journal(instance='restarted')
    with pytest.raises(ValueError):restarted.dispatch(goal(),now_ns=10)
    assert restarted.lookup('goal-A')['phase'] is None


def test_history_full_refuses_new_goal_instead_of_forgetting_dedup():
    j=journal(capacity=1);g=goal()
    j.dispatch(g,now_ns=10)
    j.on_status(dict(id='goal-A',state='SUCCEEDED',execution=g['execution']))
    with pytest.raises(ValueError,match='capacity'):j.dispatch(goal('B'),now_ns=20)
    assert j.dispatch(g,now_ns=20)[0]==[]


def test_target_cancel_keeps_opaque_identity_and_ignores_unrelated_status():
    j=journal();a=goal('dock-r2');j.dispatch(a,now_ns=10)
    outputs=j.cancel('dock-r2',backend_instance='nav-instance',control_epoch='2')
    assert outputs==[('cancel_request',dict(reason='user',goal_id='dock-r2',execution=a['execution']))]
    assert j.lookup('dock-r2')['phase']=='cancelling'
    j.on_status(dict(id='dock-r2-r1',state='CANCELED',execution=a['execution']))
    assert j.lookup('dock-r2')['phase']=='cancelling'
    assert j.cancel('unknown',backend_instance='nav-instance',control_epoch='2')==[]
    wrong=copy.deepcopy(a['execution']);wrong['control_epoch']='1'
    j.on_status(dict(id='dock-r2',state='CANCELED',execution=wrong))
    assert j.lookup('dock-r2')['phase']=='cancelling'


@pytest.mark.parametrize('field,value',[('control_epoch',True),('control_epoch',2),('control_epoch','02'),
                                       ('hard_deadline_ns',str(2**64)),('hard_deadline_ns','-1')])
def test_execution_integer_wire_values_are_strict(field,value):
    j=journal();g=goal();g['execution'][field]=value
    with pytest.raises(ValueError):j.dispatch(g,now_ns=10)


def test_private_execution_handler_uses_journal_and_authenticates():
    import json
    nc=importlib.import_module('nav_command')
    j=journal();g=goal()
    def call(op,params,token='secret'):
        return nc.handle_execution(json.dumps(dict(v='nav-exec/1',id='call-1',token=token,op=op,params=params)).encode(),j,token='secret',now_ns=10)
    outputs,reply=call('dispatch',dict(goal=g))
    assert outputs==[('goal',g)] and reply['ok'] and reply['value']['phase']=='accepted'
    assert call('dispatch',dict(goal=g))[0]==[]
    assert call('lookup',dict(goal_id='goal-A'))[1]['value']['phase']=='accepted'
    assert not call('lookup',dict(goal_id='goal-A'),token='wrong')[1]['ok']
    assert 'secret' not in json.dumps(call('dispatch',dict(goal=g),token='wrong'))
    # An app cannot forge the trusted dataflow gate acknowledgement.
    assert not call('observe_gate',dict(backend_instance='nav-instance',control_epoch='3',armed=True))[1]['ok']
    assert j.epoch==2
    forged=b'{"v":"nav-exec/1","id":"a","id":"b","token":"secret","op":"describe","params":{}}'
    assert not nc.handle_execution(forged,j,token='secret',now_ns=10)[1]['ok']


def test_execution_udp_dispatch_and_legacy_bypass_are_separate():
    import json,socket
    nc=importlib.import_module('nav_command');j=journal();emitted=[]
    server=nc.make_socket(0)
    client=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);client.settimeout(1)
    try:
        raw=json.dumps(dict(v='nav-exec/1',id='call-1',token='secret',op='dispatch',params=dict(goal=goal()))).encode()
        client.sendto(raw,server.getsockname())
        nc.drain_execution(server,lambda port,value:emitted.append((port,value)),j,token='secret',now_ns=lambda:10)
        response=json.loads(client.recv(65507))
        assert response['ok'] and emitted==[('goal',goal())]
        client.sendto(raw,server.getsockname())
        nc.drain_execution(server,lambda port,value:emitted.append((port,value)),j,token='secret',now_ns=lambda:20)
        assert json.loads(client.recv(65507))['ok'] and len(emitted)==1
        for command in ('goal','arm','release','initialpose','cancel'):
            outputs,response=nc.handle(json.dumps(dict(cmd=command,x=1,y=2,yaw=0)),nc.OPERATOR,None,0,execution_mode=True)
            assert not outputs and not response['ok']
        for command in ('disarm','estop'):
            assert nc.handle(json.dumps(dict(cmd=command)),nc.OPERATOR,None,0,execution_mode=True)[1]['ok']
    finally:client.close();server.close()


def test_execution_rejects_unsupported_frame():
    j=journal();g=goal();g['frame']='odom'
    with pytest.raises(ValueError,match='frame'):j.dispatch(g,now_ns=10)


def test_cancel_identity_crosses_nav_command_gate_planner_and_tracker():
    import json,subprocess
    from pathlib import Path
    nc=importlib.import_module('nav_command');j=journal()
    a=goal('A');b=goal('B');b['execution']['task_id']='task-B'
    def request(op,params):
        raw=json.dumps(dict(v='nav-exec/1',id='call-1',token='secret',op=op,params=params)).encode()
        outputs,reply=nc.handle_execution(raw,j,token='secret',now_ns=10)
        assert reply['ok'];return [dict(event=port,value=value) for port,value in outputs]
    commands=request('dispatch',dict(goal=a))
    commands+=request('cancel',dict(goal_id='A',backend_instance='nav-instance',control_epoch='2'))
    commands+=request('dispatch',dict(goal=b)) # B arrives before the gate emits A's queued cancel.
    commands.append(dict(event='tick'))
    commands+=request('cancel',dict(goal_id='B',backend_instance='nav-instance',control_epoch='2'))
    commands.append(dict(event='tick'))
    probe=Path(__file__).resolve().parents[4]/'build-sdk-contract/tools/sdk/execution_chain_probe'
    if not probe.is_file():pytest.skip('build-sdk-contract/tools/sdk/execution_chain_probe not built (tools/sdk/build_contract_tests.sh)')
    result=subprocess.run([str(probe)],input='\n'.join(map(json.dumps,commands))+'\n',text=True,capture_output=True,timeout=10,check=True)
    outputs=[json.loads(line) for line in result.stdout.splitlines()]
    assert outputs[3]['goal_id']=='B' and outputs[3]['active']
    assert outputs[3]['cancel_goal_id']=='A' and not outputs[3]['planner_cancelled']
    assert outputs[5]['goal_id']=='B' and not outputs[5]['active']
    assert outputs[5]['planner_cancelled']

def test_execution_source_state_preserves_origin_and_never_fills_missing_stamp():
    import json
    from nav_command import handle_execution
    j=journal()
    original=dict(source_id='encoder',valid=True,source_timestamp=dict(value_ns='12',clock_domain='boot-A',uncertainty_ns='3'),linear_speed_m_s=0.0)
    j.observe_source('chassis',original,received_at_ns=50)
    j.observe_source('pose',dict(x=1,y=2),received_at_ns=51)
    original['source_timestamp']['value_ns']='999'
    raw=json.dumps(dict(v='nav-exec/1',id='state-query',token='secret',op='read_state',params={}))
    outputs,reply=handle_execution(raw,j,token='secret',now_ns=60)
    assert outputs==[] and reply['ok']
    sources=reply['value']['sources']
    assert sources['chassis']['value']['source_timestamp']['value_ns']=='12'
    assert sources['chassis']['received_at_ns']=='50'
    assert 'source_timestamp' not in sources['pose']['value']

def test_late_active_does_not_undo_recorded_cancellation():
    j=journal();g=goal();j.dispatch(g,now_ns=10)
    j.cancel(g['id'],backend_instance='nav-instance',control_epoch='2')
    j.on_status(dict(id=g['id'],state='ACTIVE',execution=g['execution']))
    assert j.lookup(g['id'])['phase']=='cancelling'
    j.on_status(dict(id=g['id'],state='SUCCEEDED',execution=g['execution']))
    assert j.lookup(g['id'])['phase']=='cancelled'


def test_instance_bound_control_rejects_delayed_request_after_restart():
    import json
    from nav_command import handle_execution
    j=journal(instance='new-nav')
    for op,params in [('read_state',{}),('rearm',dict(expected_epoch='1',new_epoch='2',reason='old reset'))]:
        raw=json.dumps(dict(v='nav-exec/1',id='old-call',token='secret',op=op,params=dict(params,_backend_instance='old-nav')))
        outputs,reply=handle_execution(raw,j,token='secret',now_ns=60,allow_control=True)
        assert not outputs and not reply['ok']
        current=json.dumps(dict(v='nav-exec/1',id='new-call',token='secret',op=op,params=dict(params,_backend_instance='new-nav')))
        outputs,reply=handle_execution(current,j,token='secret',now_ns=60,allow_control=True)
        assert reply.get('ok') or reply.get('_deferred')


def test_terminal_arrival_basis_is_copied_and_survives_next_goal():
    j=journal();g=goal();j.dispatch(g,now_ns=10)
    result=dict(goal=dict(frame='map',x=1.,y=2.,yaw=None),final_pose=dict(frame='map',x=.99,y=2.,yaw=.2,source_id='odom',source_timestamp=dict(value_ns='20',clock_domain='boot-A',uncertainty_ns='0')),tolerance=dict(position_m=.1,yaw_rad=.2),completed_at=dict(value_ns='21',clock_domain='boot-A',uncertainty_ns='0'),basis='dora-nav/rpp-controller')
    j.on_status(dict(id=g['id'],state='SUCCEEDED',execution=g['execution'],result=result))
    result['final_pose']['x']=999.
    j.dispatch(goal('next'),now_ns=30)
    assert j.lookup(g['id'])['result']['final_pose']['x']==.99

@pytest.mark.parametrize('field,value',[('task_id','other'),('control_epoch','9'),('hard_deadline_ns','900')])
def test_arrival_execution_must_match_accepted_goal(field,value):
    j=journal();j.source_protocol='nav-source/1';g=goal();j.dispatch(g,now_ns=10)
    context=copy.deepcopy(g['execution']);context[field]=value
    j.on_status(dict(id=g['id'],state='SUCCEEDED',execution=g['execution'],result={'completed_at':{'value_ns':'100'}},arrival=dict(execution=context,basis={},completed_at={'value_ns':'100'})))
    assert j.lookup(g['id'])['phase']=='accepted'


def test_source_lookup_atomically_keeps_arrival_and_cancel_response_remains_snapshot():
    j=journal();j.source_protocol='nav-source/1';g=goal();j.dispatch(g,now_ns=10)
    result={'completed_at':{'value_ns':'100'}};arrival=dict(execution=g['execution'],basis={'seq':'1'},completed_at=result['completed_at'])
    j.on_status(dict(id=g['id'],state='SUCCEEDED',execution=g['execution'],result=result,arrival=arrival))
    assert j.source_lookup(g['id'])==dict(source_protocol='nav-source/1',snapshot=j.lookup(g['id']),arrival=arrival)
    j.observe_source('pose',{'basis':{'seq':'2'}},received_at_ns=200)
    assert j.source_lookup(g['id'])['arrival']==arrival
    assert 'arrival' not in j.lookup(g['id'])

def source_packet(seq=1, valid=True):
    import json
    from pathlib import Path
    b=json.loads((Path(__file__).resolve().parents[4]/'contracts/test_vectors/source_basis_v1.json').read_text())['cases'][0]['basis']
    b.update(seq=str(seq),boot_id='boot-A',valid=valid)
    return dict(basis=b,source_id=b['source_id'],valid=valid,simulated=b['simulated'],source_timestamp=b['source_timestamp'])

@pytest.mark.parametrize('part',['pose','localization'])
def test_source_journal_never_restores_replayed_or_conflicting_state(part):
    j=journal();j.source_protocol='nav-source/1';j.source_bindings={'imu':'i1'}
    def feed(v):j.observe_source(part,v,received_at_ns=100)
    feed(source_packet());assert part in j.sources
    feed(source_packet(2,False));feed(source_packet());assert part not in j.sources
    feed(source_packet(3));assert part in j.sources
    v=source_packet(3);v['x']=99;feed(v);assert part not in j.sources
    feed(source_packet(4));assert part not in j.sources

def test_source_journal_malformed_high_sequence_and_instance_conflict():
    j=journal();j.source_protocol='nav-source/1';j.source_bindings={'imu':'i1'}
    def feed(v):j.observe_source('pose',v,received_at_ns=100)
    feed(source_packet(10));bad=source_packet(12);bad['basis']['source_timestamp']=False;feed(bad)
    feed(source_packet(11));assert 'pose' not in j.sources
    feed(source_packet(13));assert 'pose' in j.sources
    bad=source_packet(14);bad['basis']['source_instance']='other';feed(bad);feed(source_packet(14))
    assert 'pose' not in j.sources

def test_source_decode_rejects_duplicate_keys_before_collapse():
    from nav_command import _decode
    class Arrow:
        def to_numpy(self,**kwargs):return b'{"valid":false,"valid":true}'
    assert _decode(Arrow(),strict=True) is None
