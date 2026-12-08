"""imu_silent catch-up gaps (Orin P4B shakedown 4; user decision 2026-12-05).

After the 2 s IMU silence the real super_lio emits its backlog at once and Dora drops some of it
at loc_trust's cloud_execution queue (4, frozen). super_lio has no publish trace, so a gap is
attributed by time, as the P4B cloud_queue_overflow rule does: it is on loc_trust's
cloud_execution from super_lio, its last receive is not inside the silence (before it, or in the
burst after it), it is seen within OVERFLOW_OBSERVE_NS after the silence ends, and the stream
resumes. Fabricated evidence; never counts as runtime evidence.
"""
import pytest
from .cases import OVERFLOW_OBSERVE_NS,evaluate_case
from .test_report_offline import clean_trace

STREAM=['loc_trust','cloud_execution','super_lio','l','0']
START,END=1_000,2_001_000


def silent_trace(fault='imu_silent',stream=STREAM,previous_at=END+200,at=END+217,last_at=END+5_000,intervals=1):
    trace=clean_trace()
    trace[3]=dict(trace[3],gaps=[dict(stream=list(stream),previous=81,current=85,missing=3,at_ns=at,previous_at_ns=previous_at,published_ns=[[],[],[]])],
                  streams=[dict(stream=list(stream),last_seq=120,last_at_ns=last_at)])
    trace+=[dict(kind='fault_interval',name=fault,start_ns=START,end_ns=END,at_ns=END+1) for _ in range(intervals)]
    return trace


def errors(trace,fault='imu_silent'):return evaluate_case(trace,{},fault)['errors']


@pytest.mark.parametrize('previous_at',[END+200,START-50])   # inside the catch-up burst, or the burst's first seqs lost
def test_catch_up_gap_after_the_imu_silence_is_attributed(previous_at):
    assert 'unexplained consumer gaps' not in errors(silent_trace(previous_at=previous_at))


@pytest.mark.parametrize('trace,fault',[
    (silent_trace(stream=['navcmd','trust','loc_trust','t','0']),'imu_silent'),          # another consumer/stream
    (silent_trace(stream=['loc_trust','cloud_execution','hdl','h','0']),'imu_silent'),   # another producer
    (silent_trace(fault='lidar_silent'),'lidar_silent'),                                 # not the IMU silence
    (silent_trace(),None),                                                               # a route
    (silent_trace(previous_at=START+500,at=END+300),'imu_silent'),                      # last receive inside the silence
    (silent_trace(at=END-10,previous_at=START-50),'imu_silent'),                        # seen before the silence ended
    (silent_trace(at=END+OVERFLOW_OBSERVE_NS+1,previous_at=END+OVERFLOW_OBSERVE_NS),'imu_silent'),  # too late
    (silent_trace(last_at=END+217),'imu_silent'),                                       # never resumed
    (silent_trace(intervals=0),'imu_silent'),                                           # no silence recorded
    (silent_trace(intervals=2),'imu_silent'),                                           # ambiguous silence
])
def test_gaps_outside_the_catch_up_stay_unexplained(trace,fault):
    assert 'unexplained consumer gaps' in errors(trace,fault)
