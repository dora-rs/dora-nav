"""Pause-reorder attribution (Orin P4B shakedowns 3 and 4; user decision 2026-12-05).

After a 2 s SIGSTOP, Dora delivered the paused super_lio's queued pointcloud_execution out of
order (98, then 94, 96, 97). A reorder is accepted only when the fault paused that node, the
reorder is on that node's own input, and the late seq has a producer send record inside
[SIGSTOP returned, SIGCONT issued] of the same process (the 2026-12-04 pause-gap bounds).
Every other reorder stays 'consumer trace incomplete'. Fabricated evidence; never counts as
runtime evidence.
"""
import json
import pytest
from .cases import evaluate_case
from .evidence import collect_evidence
from .test_report_offline import clean_trace

STREAM=['super_lio','pointcloud_execution','rslidar','r','0']


def reorder_trace(fault='pause_super_lio',stream=STREAM,published=(150,),resumed=True,pid=7,newest=None):
    trace=clean_trace()
    trace[3]=dict(trace[3],reordered=[dict(stream=list(stream),previous=98,current=94,published_ns=list(published))])
    if newest is not None:trace[3]['reordered'][0]['newest_received_send_ns']=list(newest)
    trace+=[dict(kind='process_fault',name=fault,pid=7,start_ticks=9,signal='SIGSTOP',at_ns=100),
            dict(kind='fault',name=fault,at_ns=1,actor='cmd_gate',mechanism='localization_invalid',applied=True,recovered=True)]
    if resumed:trace.append(dict(kind='process_resumed',name=fault,pid=pid,start_ticks=9,signal='SIGCONT',signal_ns=300,at_ns=301))
    return trace


def errors(trace,fault='pause_super_lio'):return evaluate_case(trace,{},fault)['errors']


def test_reorder_on_the_paused_nodes_input_published_inside_the_pause_is_attributed():
    assert 'consumer trace incomplete' not in errors(reorder_trace())
    hdl=['hdl','pointcloud_execution','rslidar','r','0']
    assert 'consumer trace incomplete' not in errors(reorder_trace('pause_hdl',hdl),'pause_hdl')


@pytest.mark.parametrize('trace,fault',[
    (reorder_trace(stream=['hdl','pointcloud_execution','rslidar','r','0']),'pause_super_lio'),  # another node's input
    (reorder_trace(published=(99,)),'pause_super_lio'),      # published before SIGSTOP returned
    (reorder_trace(published=(301,)),'pause_super_lio'),     # published after SIGCONT was issued
    (reorder_trace(published=()),'pause_super_lio'),         # no producer send record
    (reorder_trace(resumed=False),'pause_super_lio'),        # no SIGCONT recorded
    (reorder_trace(pid=8),'pause_super_lio'),                # resumed a different process
    (reorder_trace(fault='kill_super_lio'),'kill_super_lio'),  # not a pause
    (reorder_trace(),None),                                  # a route has no pause at all
])
def test_reorder_outside_the_decision_stays_incomplete(trace,fault):
    assert 'consumer trace incomplete' in errors(trace,fault)


def test_evidence_attaches_the_late_seqs_send_times_to_a_reorder(tmp_path):
    def write(path,events):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    ident=dict(source_id='rslidar',source_instance='r',generation='0')
    write(tmp_path/'trace/super_lio/receive.jsonl',[dict(kind='source_receive',node='super_lio',port='pointcloud_execution',seq=str(s),at_ns=t,**ident) for s,t in ((93,90),(98,310),(94,320))])
    write(tmp_path/'trace/rslidar/events.jsonl',[dict(kind='source_send',node='rslidar',port='pointcloud_execution',seq=str(s),at_ns=t,**ident) for s,t in ((93,80),(94,150),(98,290))])
    (summary,)=[e for e in collect_evidence(tmp_path,{}) if e['kind']=='consumer_summary']
    (reorder,)=summary['reordered']
    assert list(reorder['stream'])==STREAM and (reorder['previous'],reorder['current'])==(98,94) and reorder['published_ns']==[150]


# P4B batch 1 pause_super_lio r2: after SIGCONT super_lio took 74-79 (+1.1..+22.9 ms), all sent before SIGCONT; rslidar
# sent 97 at +15.3 ms, and Dora delivered 93-97 after the fresh 98 and 99. Decision 2026-12-06 (recommended, no-pause):
# a send after SIGCONT belongs to the pause's backlog when every message the paused node had received on that stream
# before the send was itself sent before SIGCONT (newest: the latest such send time; None when one has no record).
def test_a_late_seq_sent_while_the_paused_node_drained_its_backlog_is_attributed():
    assert 'consumer trace incomplete' not in errors(reorder_trace(published=(301,),newest=(250,)))
    assert 'consumer trace incomplete' not in errors(reorder_trace(published=(150,301),newest=(90,300)))


@pytest.mark.parametrize('published,newest',[
    ((320,),(310,)),         # the paused node had already received a message sent after SIGCONT
    ((301,),(None,)),        # a received message has no send record (or nothing was received)
    ((150,301),(90,)),       # the evidence does not match the send records
    ((99,),(90,)),           # still nothing before SIGSTOP returned
])
def test_the_backlog_rule_does_not_widen_anything_else(published,newest):
    assert 'consumer trace incomplete' in errors(reorder_trace(published=published,newest=newest))


def test_evidence_attaches_the_newest_send_received_before_each_send_of_a_late_seq(tmp_path):
    def write(path,events):
        path.parent.mkdir(parents=True,exist_ok=True);path.write_text(''.join(json.dumps(e)+'\n' for e in events))
    ident=dict(source_id='rslidar',source_instance='r',generation='0')
    write(tmp_path/'trace/super_lio/receive.jsonl',[dict(kind='source_receive',node='super_lio',port='pointcloud_execution',seq=str(s),at_ns=t,**ident) for s,t in ((92,85),(93,90),(98,330),(94,340))])
    write(tmp_path/'trace/rslidar/events.jsonl',[dict(kind='source_send',node='rslidar',port='pointcloud_execution',seq=str(s),at_ns=t,**ident) for s,t in ((92,70),(93,80),(94,305),(98,320))])
    (summary,)=[e for e in collect_evidence(tmp_path,{}) if e['kind']=='consumer_summary']
    (reorder,)=summary['reordered']
    assert reorder['published_ns']==[305] and reorder['newest_received_send_ns']==[80]
