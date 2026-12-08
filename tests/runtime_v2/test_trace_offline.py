from pathlib import Path
import pytest
from .trace import TraceSummary,FaultSchedule


def test_unobserved_drops_are_not_reported_as_zero():
    s=TraceSummary();r=s.report();assert r['dora_drop_count'] is None and r['gaps']==[]
    for seq in (1,2,5):s.receive(dict(node='trust',port='cloud',source_id='lio',source_instance='instance',generation='1',seq=str(seq),at_ns=seq*10))
    r=s.report();assert r['gaps'][0]['missing']==2 and not r['clean']


def test_same_stream_new_generation_has_separate_sequence():
    s=TraceSummary()
    for gen,seq in ((1,10),(2,1),(2,2)):s.receive(dict(node='trust',port='cloud',source_id='lio',source_instance='i',generation=str(gen),seq=str(seq),at_ns=100+seq))
    assert not s.report()['gaps']


def test_fault_requires_named_barrier_and_is_once():
    f=FaultSchedule('task_active','pause_gate',20)
    assert f.observe('source_ready',10)==[]
    assert f.observe('task_active',100)==[]
    assert f.observe('tick',119)==[]
    assert f.observe('tick',120)==['pause_gate']
    assert f.observe('tick',150)==[]
    with pytest.raises(ValueError):FaultSchedule('task_active','rm -rf /',0)


def test_python_proxy_passes_exact_events_and_outputs():
    from .trace import TracedNode
    class Value:
        def to_pylist(self):return list(b'{"seq":"2","source_id":"sample"}')
    event=dict(type='INPUT',id='pose',value=Value());sent=[];log=[]
    class Node:
        def __iter__(self):return iter([event])
        def send_output(self,*a,**k):sent.append((a,k))
    proxy=TracedNode(Node(),'navcmd',log.append,lambda:10)
    assert list(proxy)==[event];proxy.send_output('goal',event['value'])
    assert sent==[(('goal',event['value']),{})]
    assert log[0]['seq']=='2' and log[0]['kind']=='source_receive'


def test_timer_event_needs_no_arrow_payload():
    from .trace import TracedNode
    event=dict(type='INPUT',id='tick',value=None);records=[]
    proxy=TracedNode(iter([event]),'navcmd',records.append,lambda:10)
    assert list(proxy)==[event] and records[0]['port']=='tick'


def test_control_trace_keeps_actual_renewal_for_delayed_replay():
    import json
    from .source_double import trace_value
    control=dict(op='renew',params=dict(task_id='old',sequence='2'))
    e=trace_value('source_send','navcmd','execution_control',json.dumps(control).encode(),10)
    assert e['payload']==control
    pose=trace_value('source_send','fuser','map_base',json.dumps(dict(basis=dict(seq='1'),big='unused')).encode(),10)
    assert 'payload' not in pose
