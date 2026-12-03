"""Synthetic chassis/localization for contract tests. Never imports a driver."""
import json
import math
import os
import time
from pathlib import Path
import numpy as np
import pyarrow as pa
from dora import Node

node=Node()
boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
command=(0.,0.)
x=0.
last=time.monotonic_ns()
log=Path(os.environ['SDK_SIM_LOG']).open('a',buffering=1)
def emit(port,value):node.send_output(port,pa.array(np.frombuffer(json.dumps(value).encode(),np.uint8)))
for ev in node:
    if ev['type']!='INPUT':continue
    now=time.monotonic_ns()
    if ev['id']=='cmd_vel':
        value=json.loads(bytes(ev['value'].to_numpy(zero_copy_only=False)))
        command=(float(value['linear']['x']),float(value['angular']['z']))
        log.write(json.dumps(dict(at_ns=now,linear=command[0],angular=command[1],simulated=True))+'\n')
    elif ev['id']=='tick':
        x+=command[0]*(now-last)/1e9;last=now
        source=dict(value_ns=str(now),clock_domain=boot,uncertainty_ns='0')
        emit('state',dict(armed=True,reason='simulation',source_id='simulated-encoder',source_timestamp=source,
             valid=True,linear_speed_m_s=abs(command[0]),angular_speed_rad_s=abs(command[1]),fault_clear=True,local_reset_ready=True,simulated=True))
        emit('trust',dict(status=0,source_id='simulated-localization',source_timestamp=source,valid=True,simulated=True))
        emit('pose',dict(frame='map',pose=dict(position=dict(x=x,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.)),twist=dict(linear=dict(x=command[0])),x=x,y=0.,yaw=0.,source_id='simulated-localization',source_timestamp=source,valid=True,simulated=True))
        emit('refine_state',dict(state='TRACKING'))
