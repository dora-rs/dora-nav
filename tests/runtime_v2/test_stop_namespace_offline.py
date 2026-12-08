"""Stop request IDs in the runtime harness (Orin P4A diagnostic 3).

The real gateway store accepts only `namespace_id:opaque_id` stop IDs whose
namespace was issued by the running gateway instance; a gateway restart revokes
every earlier namespace and leaves the resource latched, so it cannot be claimed.
A bare 'p4a-stop' was rejected with INVALID_ARGUMENT before any stop was recorded.
"""
from types import SimpleNamespace
import pytest
from . import faults
from .run import RuntimeCase


class FakeGateway:
    def __init__(self):self.instance=0;self.live=set();self.issued=0;self.calls=[];self.requests={}
    def restart(self):self.instance+=1;self.live=set()  # store reopen revokes namespaces
    def namespace(self):
        self.issued+=1;ns=f'ns-{self.instance}-{self.issued}';self.live.add(ns);return ns
    def __call__(self,op,**p):
        self.calls.append((op,p))
        if op in ('open','open_unclaimed'):
            return dict(ok=True,value=dict(namespace_id=self.namespace(),session_id=f's-{self.issued}',control_epoch=2))
        if op=='submit':
            n=len(self.requests)+1;request=dict(namespace_id=f'req-{n}',sequence=1);self.requests[str(request)]=f'task-{n}'
            return dict(ok=True,value=dict(request_id=request,submission=dict(kind='accepted',value=dict(task_id=f'task-{n}'))))
        if op=='lookup':return dict(ok=True,value=dict(submission=dict(kind='accepted',value=dict(task_id=self.requests[str(p['request_id'])]))))
        if op=='wait_task':return dict(ok=True,value=dict(phase='succeeded',control_epoch=2,backend_goal_id='goal-1'))
        if op=='task':return dict(ok=True,value=dict(phase='running',control_epoch=2))
        if op=='stop':
            ns,separator,label=p['request_id'].rpartition(':')
            if not separator or not label:return dict(ok=False,error=dict(code='INVALID_ARGUMENT',submission='not_submitted'))
            if ns not in self.live:return dict(ok=False,error=dict(code='NAMESPACE_EXPIRED',submission='not_submitted'))
            return dict(ok=True,value=dict(stop_request_id=p['request_id']))
        return dict(ok=True,value={})


def make_case(tmp_path,monkeypatch):
    gateway=FakeGateway();case=RuntimeCase();observed=[]
    root=tmp_path/'graph';(root/'trace/chassis').mkdir(parents=True);(root/'trace/chassis/events.jsonl').touch()
    case.prepared=SimpleNamespace(yaml=root/'dataflow.yaml',config=dict(routes=dict(straight=[2.,1.6,0.]),start=[1.,1.6,0.]))
    case.native=gateway;case.observe=lambda kind,**v:observed.append((kind,v))
    case.deadline=__import__('time').monotonic()+30
    case.verified_state=lambda:dict(x=1.,y=1.6,yaw=0.);case.rearm=lambda:2;case.motion=lambda goal:dict(goal=goal)
    case.gateway=SimpleNamespace(identity=SimpleNamespace(pid=1,start_ticks=1),management=lambda op:None,close=lambda:None)
    case.client=SimpleNamespace(close=lambda:None);case.spawn_gateway=lambda label:gateway.restart()
    monkeypatch.setattr(faults,'wait_motion',lambda *a,**k:None);monkeypatch.setattr(faults,'delay',lambda *a,**k:None)
    monkeypatch.setattr(faults.iso,'signal_owned',lambda *a,**k:None)
    return case,gateway,observed


def stops(gateway):return [p['request_id'] for op,p in gateway.calls if op=='stop']


def test_clean_lifecycle_stops_with_its_claimed_session_namespace(tmp_path,monkeypatch):
    case,gateway,observed=make_case(tmp_path,monkeypatch)
    case.clean('straight')
    assert stops(gateway)==['ns-1-2:p4a-stop'] and gateway.instance==1 and len([c for c in gateway.calls if c[0]=='open'])==2
    assert any(kind=='lifecycle_verified' for kind,_ in observed)


@pytest.mark.parametrize('name',['kill_gateway','lost_submission_reply'])
def test_fault_stop_uses_a_namespace_from_the_current_gateway(tmp_path,monkeypatch,name):
    case,gateway,observed=make_case(tmp_path,monkeypatch)
    if name=='lost_submission_reply':
        original=gateway.__call__
        def lost(op,**p):
            reply=original(op,**p)
            if op=='submit':reply['value']['submission']=dict(kind='unknown')
            return reply
        case.native=lost
    faults.run_fault(case,name)
    (stop,)=stops(gateway);ns,_,label=stop.rpartition(':')
    assert label=='fault-stop' and ns in gateway.live
    assert any(kind=='fault' and v['recovered'] for kind,v in observed)


def test_stop_request_id_rejects_unscoped_or_invalid_values():
    from .run import stop_request_id
    assert stop_request_id('ns-abc','p4a-stop')=='ns-abc:p4a-stop'
    for ns,label in [('','x'),('ns',''),('ns','bad id'),('n'*120,'stop-label')]:
        with pytest.raises(ValueError):stop_request_id(ns,label)
