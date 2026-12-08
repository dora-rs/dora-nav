"""Lost empty stand-in frames after the plant resumes (Orin P4B shakedown 5; user decision 2026-12-05).

The test plant lives in the Hunter driver process. pause_driver stops plant truth for 2 s; on
resume the LiDAR stand-in emitted one invalid, empty truth_gap frame per missed 100 ms slot in a
single burst, and Dora silently dropped one at super_lio. A gap is accepted only for
pause_driver, when every missing seq is such a frame of the same stand-in instance (its
standin_truth_gap record exists) and was sent within OVERFLOW_OBSERVE_NS after SIGCONT was
issued. Fabricated evidence; never counts as runtime evidence.
"""
import pytest
from .cases import OVERFLOW_OBSERVE_NS,evaluate_case
from .test_report_offline import clean_trace

RESUME=5_000_000_000
STREAM=['super_lio','pointcloud_execution','rslidar','inst','0']


def burst_trace(fault='pause_driver',stream=STREAM,sent=RESUME+80_000_000,records=((86,'rslidar','inst'),),previous=85,current=87,resumes=1):
    trace=clean_trace()
    missing=list(range(previous+1,current))
    trace[3]=dict(trace[3],gaps=[dict(stream=list(stream),previous=previous,current=current,missing=len(missing),at_ns=sent+10_000_000,previous_at_ns=sent+5_000_000,
                                      published_ns=[[sent] for _ in missing])],
                  streams=[dict(stream=list(stream),last_seq=120,last_at_ns=sent+3_000_000_000)])
    trace+=[dict(kind='standin_truth_gap',node=node,source_instance=inst,seq=seq,scan_start_ns=1,max_gap_ns=2_300_000_000,truth_gap_ns=100_000_000,at_ns=sent-1)
            for seq,node,inst in records]
    trace+=[dict(kind='process_resumed',name=fault,pid=7,start_ticks=9,signal='SIGCONT',signal_ns=RESUME,at_ns=RESUME+1) for _ in range(resumes)]
    return trace


def errors(trace,fault='pause_driver'):return evaluate_case(trace,{},fault)['errors']


def test_lost_empty_frame_after_the_plant_resumes_is_attributed():
    assert 'unexplained consumer gaps' not in errors(burst_trace())
    two=burst_trace(records=((86,'rslidar','inst'),(87,'rslidar','inst')),current=88)    # every missing seq an empty frame
    assert 'unexplained consumer gaps' not in errors(two)


@pytest.mark.parametrize('trace,fault',[
    (burst_trace(records=()),'pause_driver'),                                              # not a truth-gap frame
    (burst_trace(records=((86,'rslidar','other'),)),'pause_driver'),                       # another stand-in instance
    (burst_trace(records=((86,'imu','inst'),)),'pause_driver'),                            # another stand-in
    (burst_trace(records=((86,'rslidar','inst'),),current=88),'pause_driver'),             # seq 87 was real data
    (burst_trace(sent=RESUME-1),'pause_driver'),                                           # sent before SIGCONT
    (burst_trace(sent=RESUME+OVERFLOW_OBSERVE_NS+1),'pause_driver'),                      # sent too late
    (burst_trace(fault='pause_gate'),'pause_gate'),                                        # the plant was not paused
    (burst_trace(resumes=0),'pause_driver'),                                               # no SIGCONT recorded
    (burst_trace(resumes=2),'pause_driver'),                                               # ambiguous resume
    (burst_trace(stream=['loc_trust','odom','super_lio','inst','0'],records=((86,'super_lio','inst'),)),'pause_driver'),  # not a stand-in stream
    (burst_trace(),None),                                                                  # a route
])
def test_other_gaps_stay_unexplained(trace,fault):
    assert 'unexplained consumer gaps' in errors(trace,fault)
