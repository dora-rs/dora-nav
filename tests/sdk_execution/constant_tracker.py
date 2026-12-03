"""A deliberately persistent velocity producer, testing independent gate expiry.

This is not a navigation planner or a hardware feedback implementation.
"""
import json
import numpy as np
import pyarrow as pa
from dora import Node
node=Node();goal=None
def emit(port,value):node.send_output(port,pa.array(np.frombuffer(json.dumps(value).encode(),np.uint8)))
for ev in node:
    if ev['type']!='INPUT':continue
    if ev['id']=='goal':
        goal=json.loads(bytes(ev['value'].to_numpy(zero_copy_only=False)))
        emit('goal_status',dict(id=goal['id'],state='ACTIVE',execution=goal.get('execution')))
    elif ev['id']=='tick' and goal:
        emit('cmd_vel',dict(linear=dict(x=2.,y=0.),angular=dict(z=2.),execution=goal.get('execution')))
    # Deliberately keep sending the old command after cancel: the final gate
    # must enforce its own withdrawal regardless of an upstream malfunction.
