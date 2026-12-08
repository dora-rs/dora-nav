"""Test-only simulated messages, encoded in the existing production formats."""
from copy import deepcopy
import json
import math
import struct


def encode(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
def timestamp(ns,boot):return dict(value_ns=str(ns),uncertainty_ns='0',clock_domain=boot)
def lower(t):return int(t['value_ns'])-int(t['uncertainty_ns'])
def upper(t):return int(t['value_ns'])+int(t['uncertainty_ns'])
def cover(times,boot):
    if not times or any(t['clock_domain']!=boot or lower(t)<0 for t in times):raise ValueError('clock domain')
    lo=min(map(lower,times));hi=max(map(upper,times));mid=(lo+hi)//2
    return dict(value_ns=str(mid),uncertainty_ns=str(hi-mid),clock_domain=boot)


def basis(source,instance,boot,seq,revision,dependencies=(),reset=None,generation=0,valid=True,reason=''):
    deps=deepcopy(list(dependencies));stamp=cover([d['source_timestamp'] for d in deps],boot) if deps else None
    return dict(schema='nav-source/1',source_id=source,source_instance=instance,generation=str(generation),seq=str(seq),boot_id=boot,
                simulated=True,valid=bool(valid and deps and all(d['complete'] for d in deps)),reason=reason,config_revision=revision,
                reset_ref=deepcopy(reset),source_timestamp=stamp,dependencies=deps)


def leaf(source,instance,boot,seq,revision,role,stamp,valid=True):
    dep=dict(role=role,source_id=source,source_instance=instance,generation='0',first_seq=str(seq),last_seq=str(seq),
             source_timestamp=deepcopy(stamp),first_timestamp=deepcopy(stamp),last_timestamp=deepcopy(stamp),max_gap_ns='0',complete=valid)
    return basis(source,instance,boot,seq,revision,[dep],valid=valid,reason='' if valid else 'invalid_plant_truth')


def summarize(samples,boot):
    """Only actually received, contiguous leaf samples may form one interval."""
    if not samples:raise ValueError('missing samples')
    deps=[b['dependencies'][0] for b in samples];first=deps[0];out=deepcopy(first);complete=all(b['valid'] for b in samples)
    gap=0
    for prev,cur in zip(deps,deps[1:]):
        if any(cur[k]!=first[k] for k in ('role','source_id','source_instance','generation')):raise ValueError('mixed source')
        if int(cur['first_seq'])!=int(prev['last_seq'])+1 or lower(cur['first_timestamp'])<=lower(prev['last_timestamp']):complete=False
        gap=max(gap,upper(cur['first_timestamp'])-lower(prev['last_timestamp']))
    out.update(last_seq=deps[-1]['last_seq'],last_timestamp=deepcopy(deps[-1]['last_timestamp']),
               source_timestamp=cover([d['source_timestamp'] for d in deps],boot),max_gap_ns=str(gap),complete=complete)
    return out


def attach(value,b):
    value.update(basis=b,source_id=b['source_id'],source_timestamp=b['source_timestamp'],valid=b['valid'],simulated=True,test_double=True)
    return value


def pose(truth,b,frame):
    p=truth['pose'];yaw=p['yaw'];t=int(truth['source_timestamp']['value_ns'])/1e9
    return attach(dict(header=dict(timestamp=t,seq=int(b['seq']),frame_id=frame,child_frame_id='base_footprint'),frame=frame,
                       x=p['x'],y=p['y'],yaw=yaw,pose=dict(position=dict(x=p['x'],y=p['y'],z=0.),orientation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))),
                       twist=dict(linear=dict(x=truth['v'],y=0.,z=0.),angular=dict(x=0.,y=0.,z=truth['yaw_rate']))),b)


def raw_cloud(stamp,points):return struct.pack('<dI',stamp,len(points))+b''.join(struct.pack('<ffff',*p) for p in points)
def wrap_cloud(raw,b,frame='base_footprint'):
    meta=encode(dict(raw_format='XYZI',frame=frame,basis=b))
    return b'DNAVSRC1'+struct.pack('<I',len(meta))+meta+raw

def unwrap_cloud(wire):
    if len(wire)<12 or wire[:8]!=b'DNAVSRC1':raise ValueError('cloud header')
    n=struct.unpack_from('<I',wire,8)[0]
    if n>65536 or 12+n>len(wire):raise ValueError('cloud metadata')
    meta=json.loads(wire[12:12+n]);raw=wire[12+n:]
    if set(meta)!={'raw_format','frame','basis'} or meta['raw_format']!='XYZI' or len(raw)<12:raise ValueError('cloud format')
    if len(raw)!=12+16*struct.unpack_from('<I',raw,8)[0]:raise ValueError('cloud length')
    return meta,raw


def scan(truth,bounds=(0.,4.6,0.,3.2)):
    """Ray intersections with the fixed room's inner wall faces, in base frame."""
    p=truth['pose'];ranges=[];points=[];xmin,xmax,ymin,ymax=bounds
    if not xmin<p['x']<xmax or not ymin<p['y']<ymax:raise ValueError('plant outside room')
    for i in range(360):
        angle=-math.pi+i*2*math.pi/360;world=angle+p['yaw'];dx=math.cos(world);dy=math.sin(world)
        xs=(xmax-p['x'])/dx if dx>1e-12 else (xmin-p['x'])/dx if dx< -1e-12 else math.inf
        ys=(ymax-p['y'])/dy if dy>1e-12 else (ymin-p['y'])/dy if dy< -1e-12 else math.inf
        r=min(xs,ys);ranges.append(r);points.append((r*math.cos(angle),r*math.sin(angle),0.,1.))
    stamp=int(truth['source_timestamp']['value_ns'])/1e9
    wire=struct.pack('<dffffI',stamp,-math.pi,2*math.pi/360,.01,10.,360)+struct.pack('<360f',*ranges)
    return wire,raw_cloud(stamp,points)
