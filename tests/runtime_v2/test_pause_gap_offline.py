"""Pause-gap attribution (Orin P4A shakedown 1; user decision 2026-12-04).

A 2 s SIGSTOP overflows the paused node's own 37 Hz loc_trust input (queue 64): Dora drops
the oldest queued messages. A gap is accepted only when the fault paused that node, the gap
is on that node's own input, every missing seq has a producer send record strictly inside
[SIGSTOP returned, SIGCONT issued], and the stream received again after SIGCONT. Every
other stream stays strictly gap-free. Fabricated evidence; never counts as runtime evidence.
"""
import json
import signal
from types import SimpleNamespace
import pytest
from . import faults
from .cases import evaluate_case
from .evidence import collect_evidence
from .test_report_offline import clean_trace
from .test_stop_namespace_offline import make_case

STREAM=['navcmd','trust','loc_trust','i','1']


def pause_trace(fault='pause_navcmd',stream=STREAM,published=([150],[160]),last_at=400,resumed=True,pid=7):
    trace=clean_trace()
    trace[3]=dict(trace[3],gaps=[dict(stream=list(stream),previous=10,current=13,missing=2,at_ns=350,published_ns=[list(p) for p in published])],
                  streams=[dict(stream=list(stream),last_seq=20,last_at_ns=last_at)])
    trace+=[dict(kind='process_fault',name=fault,pid=7,start_ticks=9,signal='SIGSTOP',at_ns=100),
            dict(kind='fault',name=fault,at_ns=1,actor='driver',mechanism='health_deadline',applied=True,recovered=True)]
    if resumed:trace.append(dict(kind='process_resumed',name=fault,pid=pid,start_ticks=9,signal='SIGCONT',signal_ns=300,at_ns=301))
    return trace


def errors(trace,fault='pause_navcmd'):return evaluate_case(trace,{},fault)['errors']


def test_pause_gap_on_the_paused_nodes_input_inside_the_pause_is_attributed():
    assert evaluate_case(pause_trace(),{},'pause_navcmd')['passed'],errors(pause_trace())
    gate=['cmd_gate','status','loc_trust','i','1']
    assert evaluate_case(pause_trace('pause_gate',gate),{},'pause_gate')['passed']


@pytest.mark.parametrize('trace,fault',[
    (pause_trace(stream=['cmd_gate','status','loc_trust','i','1']),'pause_navcmd'),  # another node's input
    (pause_trace(published=([99],[160])),'pause_navcmd'),    # published before SIGSTOP returned
    (pause_trace(published=([150],[301])),'pause_navcmd'),   # published after SIGCONT was issued
    (pause_trace(published=([150],[])),'pause_navcmd'),      # no producer send record
    (pause_trace(published=([150],)),'pause_navcmd'),        # fewer records than missing seqs
    (pause_trace(last_at=300),'pause_navcmd'),               # never received again after SIGCONT
    (pause_trace(resumed=False),'pause_navcmd'),             # no SIGCONT recorded (process gone)
    (pause_trace(pid=8),'pause_navcmd'),                     # resumed a different process
    (pause_trace(fault='kill_navcmd'),'kill_navcmd'),        # not a pause
])
def test_pause_gap_outside_the_decision_stays_unexplained(trace,fault):
    assert 'unexplained consumer gaps' in errors(trace,fault)


def test_route_gaps_stay_unexplained():
    trace=clean_trace();trace[3]['gaps']=[dict(stream=STREAM,previous=1,current=3,missing=1,at_ns=5,published_ns=[[4]])]
    assert 'unexplained consumer gaps' in evaluate_case(trace,{},None)['errors']


def test_evidence_attaches_producer_send_times_and_stream_receive_times(tmp_path):
    def write(path,events):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    ident=dict(source_id='loc_trust',source_instance='i',generation='1')
    write(tmp_path/'trace/navcmd/events.jsonl',[dict(kind='source_receive',node='navcmd',port='trust',seq=str(s),at_ns=t,**ident) for s,t in ((10,50),(13,350),(14,360))])
    # C++ producer send records carry the same basis identity; seq 12 was sent twice.
    write(tmp_path/'trace/loc_trust/receive.jsonl',[dict(kind='source_send',node='loc_trust',port='status',seq=str(s),at_ns=t,**ident) for s,t in ((11,150),(12,170),(12,160),(13,180))])
    write(tmp_path/'case-evidence/events.jsonl',[dict(kind='process_fault',name='pause_navcmd',pid=7,start_ticks=9,at_ns=100),
                                                 dict(kind='process_resumed',name='pause_navcmd',pid=7,start_ticks=9,signal_ns=300,at_ns=301)])
    out=collect_evidence(tmp_path,{})
    (summary,)=[e for e in out if e['kind']=='consumer_summary']
    (gap,)=summary['gaps']
    assert list(gap['stream'])==STREAM and gap['missing']==2 and gap['published_ns']==[[150],[160,170]]
    assert summary['streams']==[dict(stream=STREAM,last_seq=14,last_at_ns=360)]
    assert [e['kind'] for e in out if e['kind'].startswith('process_')]==['process_fault','process_resumed']


def test_evidence_does_not_enumerate_an_unbounded_gap(tmp_path):
    path=tmp_path/'trace/navcmd/events.jsonl';path.parent.mkdir(parents=True)
    path.write_text(''.join(json.dumps(dict(kind='source_receive',node='navcmd',port='trust',source_id='s',source_instance='i',generation='1',seq=str(s),at_ns=s))+'\n' for s in (1,10**9)))
    (summary,)=[e for e in collect_evidence(tmp_path,{}) if e['kind']=='consumer_summary']
    assert summary['gaps'][0]['published_ns'] is None


def test_pause_records_the_sigcont_issue_after_sigstop(tmp_path,monkeypatch):
    case,gateway,observed=make_case(tmp_path,monkeypatch)
    ident=SimpleNamespace(pid=7,start_ticks=9);signals=[]
    monkeypatch.setattr(faults,'node_identity',lambda owner,node:ident)
    monkeypatch.setattr(faults.iso,'read_identity',lambda pid:ident)
    monkeypatch.setattr(faults.iso,'signal_owned',lambda identity,sig:signals.append(sig))
    monkeypatch.setattr(faults,'watchdog_observations',lambda events,since:[dict(actor='driver',mechanism='health_deadline',at_ns=since)])
    case.owner=None;case.recover_graph=lambda request_id,task:None
    faults.run_fault(case,'pause_navcmd')
    assert signals==[signal.SIGSTOP,signal.SIGCONT]
    kinds=[k for k,_ in observed]
    assert kinds.index('process_fault')<kinds.index('process_resumed')
    resumed=dict(observed)['process_resumed']
    assert (resumed['name'],resumed['pid'],resumed['start_ticks'],resumed['signal'])==('pause_navcmd',7,9,'SIGCONT')
    assert type(resumed['signal_ns']) is int
