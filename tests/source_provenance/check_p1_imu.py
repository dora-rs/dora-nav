"""Offline boundary check against the existing Hunter P1 strict native DTO decoder."""
import json
import os
from pathlib import Path
import re
import sys

sys.path.insert(0, os.environ['DORA_HUNTER_P1_ROOT'])
from agilex_hunter_node.execution.observations import decode_imu

wire=json.loads(Path(sys.argv[1]).read_text())
def u64(value):
    assert type(value) is str and re.fullmatch(r'0|[1-9][0-9]*',value)
    n=int(value)
    assert 0<=n<2**64
    return n

native=dict(wire)
native['seq']=u64(wire['seq'])
native['source_timestamp']=dict(wire['source_timestamp'])
for key in ('value_ns','uncertainty_ns'):
    native['source_timestamp'][key]=u64(native['source_timestamp'][key])
observation=decode_imu(native,base_rotation=((1.,0.,0.),(0.,1.,0.),(0.,0.,1.)),expected_frame='imu')
assert observation.seq==9007199254740993
assert observation.values['yaw_rad_s']==3.
assert observation.stamp.value_ns==105 and observation.stamp.uncertainty_ns==15
assert observation.simulated is True
print('P1 IMU boundary: strict wire-to-native conversion and measured vector accepted')
