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


def pause_trace(fault='pause_navcmd',stream=STREAM,published=([150],[160]),last_at=400,resumed=True,pid=7,newest=None):
    trace=clean_trace()
    trace[3]=dict(trace[3],gaps=[dict(stream=list(stream),previous=10,current=13,missing=2,at_ns=350,published_ns=[list(p) for p in published])],
                  streams=[dict(stream=list(stream),last_seq=20,last_at_ns=last_at)])
    if newest is not None:trace[3]['gaps'][0]['newest_received_send_ns']=[list(b) for b in newest]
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


# Orin P4A shakedown 6 pause_gate: loc_trust seq 179 was published 5.08 ms before SIGSTOP and
# had not reached cmd_gate (it received seq 178 at -3.94 ms); the overflow dropped it first.
# User decision 2026-12-04 (in-flight allowance): a missing seq published before SIGSTOP is
# attributed only if the paused node received every earlier seq of that stream, the last of
# them before SIGSTOP, and the seq was published no more than that node's own largest
# pre-stop delivery latency on the stream before SIGSTOP. No constant; nothing else widens.
def in_flight_trace(published=([95],[160]),prior=10,previous_at=97,extra_gap=None,stream=STREAM,fault='pause_navcmd'):
    trace=pause_trace(fault=fault,stream=stream,published=published)
    gap=trace[3]['gaps'][0];gap.update(prior_latency_ns=prior,previous_at_ns=previous_at)
    if extra_gap is not None:trace[3]['gaps'].insert(0,extra_gap)
    return trace


def test_a_seq_in_flight_at_the_stop_is_attributed():
    assert evaluate_case(in_flight_trace(),{},'pause_navcmd')['passed'],errors(in_flight_trace())
    assert evaluate_case(in_flight_trace(published=([90],[160])),{},'pause_navcmd')['passed']  # exactly the latency
    gate=['cmd_gate','status','loc_trust','i','1']
    assert evaluate_case(in_flight_trace(stream=gate,fault='pause_gate'),{},'pause_gate')['passed']


@pytest.mark.parametrize('trace',[
    in_flight_trace(published=([89],[160])),               # earlier than the measured latency allows
    in_flight_trace(prior=None),                           # no pre-stop delivery measured
    in_flight_trace(prior=-1),                             # malformed latency
    in_flight_trace(previous_at=None),                     # previous seq's receive unknown
    in_flight_trace(previous_at=100),                      # previous seq received at/after the stop
    in_flight_trace(published=([95],[301])),               # a seq published after SIGCONT
    in_flight_trace(extra_gap=dict(stream=list(STREAM),previous=3,current=5,missing=1,at_ns=60,published_ns=[[95]],prior_latency_ns=10,previous_at_ns=40)),  # an earlier seq was lost
    in_flight_trace(stream=['cmd_gate','status','loc_trust','i','1']),  # not the paused node's input
])
def test_the_in_flight_allowance_does_not_widen_anything_else(trace):
    assert 'unexplained consumer gaps' in errors(trace)


def test_evidence_measures_the_consumers_delivery_latency_before_the_gap(tmp_path):
    def write(path,events):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    ident=dict(source_id='loc_trust',source_instance='i',generation='1')
    # navcmd receives seq 8, 9, 10, loses 11-12, receives 13; another node's receive is ignored.
    write(tmp_path/'trace/navcmd/events.jsonl',[dict(kind='source_receive',node='navcmd',port='trust',seq=str(s),at_ns=t,**ident) for s,t in ((8,20),(9,45),(10,52),(13,350))])
    write(tmp_path/'trace/hdl/events.jsonl',[dict(kind='source_receive',node='hdl',port='trust',seq='9',at_ns=99,**ident)])
    # seq 9 was sent twice: the later send not after the receive gives the smaller (stricter) latency
    write(tmp_path/'trace/loc_trust/receive.jsonl',[dict(kind='source_send',node='loc_trust',port='status',seq=str(s),at_ns=t,**ident) for s,t in ((8,18),(9,30),(9,38),(9,60),(10,51),(11,95),(12,160),(13,180))])
    (summary,)=[e for e in collect_evidence(tmp_path,{}) if e['kind']=='consumer_summary']
    (gap,)=summary['gaps']
    assert gap['previous_at_ns']==52 and gap['prior_latency_ns']==7 and gap['published_ns']==[[95],[160]]


def test_evidence_has_no_latency_without_a_matched_prior_delivery(tmp_path):
    path=tmp_path/'trace/navcmd/events.jsonl';path.parent.mkdir(parents=True)
    path.write_text(''.join(json.dumps(dict(kind='source_receive',node='navcmd',port='trust',source_id='s',source_instance='i',generation='1',seq=str(s),at_ns=s))+'\n' for s in (1,4)))
    (summary,)=[e for e in collect_evidence(tmp_path,{}) if e['kind']=='consumer_summary']
    assert summary['gaps'][0]['prior_latency_ns'] is None and summary['gaps'][0]['previous_at_ns']==1


# P4B batch 1 pause_super_lio r2: the gap's missing seqs included 97, sent 15.3 ms after SIGCONT was issued while
# super_lio was still taking messages sent before SIGCONT. Decision 2026-12-06 (recommended, no-pause): such a send
# belongs to the pause's backlog when every message the paused node had received on the stream before it was sent
# before SIGCONT.
def test_a_missing_seq_sent_while_the_paused_node_drained_its_backlog_is_attributed():
    trace=pause_trace(published=([150],[301]),newest=([45],[290]))
    assert evaluate_case(trace,{},'pause_navcmd')['passed'],errors(trace)


@pytest.mark.parametrize('published,newest',[
    (([150],[320]),([45],[310])),     # the paused node had already received a message sent after SIGCONT
    (([150],[301]),([45],[None])),    # a received message has no send record
    (([150],[301]),([45],)),          # the evidence does not match the missing seqs
    (([150],[301]),([45],[45,45])),   # nor the send records
])
def test_the_backlog_rule_does_not_widen_other_gaps(published,newest):
    assert 'unexplained consumer gaps' in errors(pause_trace(published=published,newest=newest))


def test_evidence_attaches_the_newest_send_received_before_each_missing_send(tmp_path):
    def write(path,events):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    ident=dict(source_id='loc_trust',source_instance='i',generation='1')
    write(tmp_path/'trace/navcmd/events.jsonl',[dict(kind='source_receive',node='navcmd',port='trust',seq=str(s),at_ns=t,**ident) for s,t in ((9,40),(10,50),(13,350),(14,360))])
    write(tmp_path/'trace/loc_trust/receive.jsonl',[dict(kind='source_send',node='loc_trust',port='status',seq=str(s),at_ns=t,**ident) for s,t in ((9,30),(10,45),(11,150),(12,355),(12,160),(13,340))])
    (summary,)=[e for e in collect_evidence(tmp_path,{}) if e['kind']=='consumer_summary']
    (gap,)=summary['gaps']
    assert gap['published_ns']==[[150],[160,355]] and gap['newest_received_send_ns']==[[45],[45,340]]


def test_a_received_message_without_a_send_record_withholds_the_backlog_evidence(tmp_path):
    def write(path,events):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    ident=dict(source_id='loc_trust',source_instance='i',generation='1')
    write(tmp_path/'trace/navcmd/events.jsonl',[dict(kind='source_receive',node='navcmd',port='trust',seq=str(s),at_ns=t,**ident) for s,t in ((9,40),(10,50),(13,350))])
    write(tmp_path/'trace/loc_trust/receive.jsonl',[dict(kind='source_send',node='loc_trust',port='status',seq=str(s),at_ns=t,**ident) for s,t in ((10,45),(11,150),(12,160),(13,340))])
    (summary,)=[e for e in collect_evidence(tmp_path,{}) if e['kind']=='consumer_summary']
    assert summary['gaps'][0]['newest_received_send_ns']==[[None],[None]]
