"""P4B LiDAR and IMU stand-ins (design §19.5): they replace only the rslidar and WIT drivers. Each turns plant truth
into the real driver's output formats and nothing else: no odom, pose, trust or other provenance is produced here.

- imu: one WIT sample per period_ns (10 ms) of source time on a fixed grid, starting at the newest truth (no startup
  backlog): 'imu' (imu/v1 JSON in g with the basis attached, as wit::imuWithBasis) and 'imu_execution' (as
  wit::makeExecutionSample), sharing seq, timestamp and validity. Each sample interpolates the two bracketing truth
  samples (invalid when either is); plant truth runs at about 63 Hz with gaps up to 63 ms (P4B cusp root cause, user
  decision 2026-12-05), the WIT IMU is a regular 100 Hz sensor. Across a truth gap wider than truth_gap_ns no sample is
  made up and none is owed: the grid resumes at the truth after the gap.
- rslidar: one Helios-16P scan per 100 ms, rendered only from tick() once truth covers the whole scan (never while a
  plant_truth event is being handled, Dora fair-scheduler lesson, Hunter b44ccb7; run_standin calls tick() only for
  Dora tick events, see dispatch): 'pointcloud' (FLIO XYZITRR),
  'pointcloud_execution' (DNAVSRC1 envelope, leaf role 'scan' covering the first..last point, as
  rslidar_dora::makeCloudBasis) and the obstacle 'scan'. Each column uses truth interpolated at its own time; a column
  without bracketing valid truth (a truth gap) makes the scan an invalid, empty envelope. Nothing is extrapolated.

Test triggers (files): silent_trigger stops every output of the stand-in while it exists (its sequence then resumes
contiguously, without a backlog); scan_silent_trigger stops only the obstacle scan.
"""
from bisect import bisect_left
from copy import deepcopy
import json
import math
from pathlib import Path
import struct
import numpy as np
from . import source_values as v
from .sensor_render import (Pose3,encode_xyzitrr,obstacle_scan,imu_sample,render_scan,RenderContext,RenderedScan,SurfaceModel,
                            HeliosModel)
from .site_map import floor_attitude,floor_attitudes,floor_z
from .source_double import trace_value

TRUTH_HISTORY_NS=1_500_000_000


def wrap_xyzitrr(raw,basis,frame):
    meta=v.encode(dict(raw_format='XYZITRR',frame=frame,basis=basis))
    return b'DNAVSRC1'+struct.pack('<I',len(meta))+meta+raw


class SensorStandIn:
    KINDS={'imu','rslidar'}

    def __init__(self,kind,template,participant,clock,emit,ctx,record=None):
        if kind not in self.KINDS or template['simulated'] is not True:raise ValueError('simulated sensor stand-in only')
        self.kind=kind;self.cfg=deepcopy(template);self.p=participant;self.clock=clock;self.emit=emit;self.ctx=ctx
        self.record=record or (lambda event:None)
        self.rng=np.random.default_rng(ctx.seed)
        self.times=[];self.truths=[];self.last_truth_seq=0
        self.seq=0;self.last_tick=None;self.next_scan=None;self.next_imu=None;self.silent=False

    def send(self,port,wire):self.emit(port,wire if isinstance(wire,bytes) else v.encode(wire))

    def _trigger(self,key):
        path=self.cfg.get(key)
        return bool(path) and Path(path).is_file()

    def fail(self):self.times.clear();self.truths.clear()

    def on_event(self,port,wire):
        now=self.clock()
        if port=='source_control':
            for reply in self.p.on_control(json.loads(wire),now):self.send('source_reply',reply)
            return
        if port!='plant_truth' or not self.p.ready or self.p.failed:return
        try:
            t=json.loads(wire);stamp=t['source_timestamp'];seq=int(t['seq'])
            if t['schema']!='test.plant_truth/v1' or t['run_id']!=self.cfg['run_id'] or t['boot_id']!=self.p.boot_id or t['simulated'] is not True or type(t['valid']) is not bool:raise ValueError('truth scope')
            v.cover([stamp],self.p.boot_id)
            values=[*t['pose'].values(),t['v'],t['yaw_rate'],*(t.get('accel') or {}).values()]
            if seq<=self.last_truth_seq or int(stamp['uncertainty_ns'])!=0 or any(not math.isfinite(float(x)) for x in values):raise ValueError('truth order/value')
            at=int(stamp['value_ns'])
            if self.times and at<=self.times[-1]:raise ValueError('truth time order')
            self.last_truth_seq=seq;self.times.append(at);self.truths.append(t)
            while self.times and self.times[0]<at-TRUTH_HISTORY_NS:self.times.pop(0);self.truths.pop(0)
        except (KeyError,ValueError,TypeError,OverflowError):self.fail()

    def pose_at(self,t):
        """The plant pose at time t, interpolated between the two bracketing truth samples; None without both, when
        either is invalid, or when they are more than truth_gap_ns apart. Never extrapolates."""
        i=bisect_left(self.times,t)
        if i<len(self.times) and self.times[i]==t:a=b=i
        elif 0<i<len(self.times):a,b=i-1,i
        else:return None
        ta,tb=self.truths[a],self.truths[b]
        if not (ta['valid'] and tb['valid']) or self.times[b]-self.times[a]>int(self.cfg['truth_gap_ns']):return None
        f=0. if a==b else (t-self.times[a])/(self.times[b]-self.times[a])
        pa,pb=ta['pose'],tb['pose']
        dyaw=math.atan2(math.sin(pb['yaw']-pa['yaw']),math.cos(pb['yaw']-pa['yaw']))
        x=pa['x']+f*(pb['x']-pa['x']);y=pa['y']+f*(pb['y']-pa['y']);yaw=pa['yaw']+f*dyaw
        roll,pitch=floor_attitude(self.ctx.plane,yaw)
        return Pose3(x,y,floor_z(self.ctx.plane,x,y),roll,pitch,yaw)

    def poses_at(self,times):
        """pose_at for an int64 array of times in one pass: an (N, 6) array of x, y, z, roll, pitch, yaw, or None when
        any time lacks bracketing valid truth within truth_gap_ns. Same interpolation as pose_at; never extrapolates."""
        if not self.times:return None
        tt=np.asarray(self.times,dtype=np.int64);t=np.asarray(times,dtype=np.int64)
        b=np.searchsorted(tt,t,side='left')
        if (b>=len(tt)).any():return None
        exact=tt[b]==t
        if ((b==0)&~exact).any():return None
        a=np.where(exact,b,b-1)
        valid=np.fromiter((x['valid'] for x in self.truths),dtype=bool,count=len(self.truths))
        if not (valid[a]&valid[b]).all() or ((tt[b]-tt[a])>int(self.cfg['truth_gap_ns'])).any():return None
        pose=np.array([(x['pose']['x'],x['pose']['y'],x['pose']['yaw']) for x in self.truths])
        span=tt[b]-tt[a];f=np.where(exact,0.,(t-tt[a])/np.where(span>0,span,1))
        pa,pb=pose[a],pose[b];d=pb[:,2]-pa[:,2];dyaw=np.arctan2(np.sin(d),np.cos(d))
        x=pa[:,0]+f*(pb[:,0]-pa[:,0]);y=pa[:,1]+f*(pb[:,1]-pa[:,1]);yaw=pa[:,2]+f*dyaw
        roll,pitch=floor_attitudes(self.ctx.plane,yaw);pa_,pb_,pc_=self.ctx.plane
        return np.stack([x,y,pa_*x+pb_*y+pc_,roll,pitch,yaw],axis=1)

    def _truth_gap(self,lo,hi):
        """The largest interval between consecutive truth samples around [lo, hi]."""
        i=max(bisect_left(self.times,lo)-1,0);j=min(bisect_left(self.times,hi)+1,len(self.times));w=self.times[i:j]
        return max((q-p for p,q in zip(w,w[1:])),default=None)

    def tick(self,now):
        self.p.tick(now)
        if not self.p.ready or self.p.failed:return
        if self.last_tick is not None and (now<self.last_tick or now-self.last_tick>int(self.cfg['tick_timeout_ns'])):
            self.p.abort();self.fail();return
        self.last_tick=now
        if not self.truths:return
        silent=self._trigger('silent_trigger')
        if self.kind=='imu':self._imu(silent)
        else:self._lidar(silent)

    def truth_at(self,t):
        """(truth record, valid) interpolated at source time t between the bracketing truth samples; None when t is
        outside the truth record or the bracket is wider than truth_gap_ns. Never extrapolates."""
        i=bisect_left(self.times,t)
        if i<len(self.times) and self.times[i]==t:a=b=i
        elif 0<i<len(self.times):a,b=i-1,i
        else:return None
        if self.times[b]-self.times[a]>int(self.cfg['truth_gap_ns']):return None
        ta,tb=self.truths[a],self.truths[b];f=0. if a==b else (t-self.times[a])/(self.times[b]-self.times[a])
        lerp=lambda x,y:x+f*(y-x)
        pa,pb=ta['pose'],tb['pose'];dyaw=math.atan2(math.sin(pb['yaw']-pa['yaw']),math.cos(pb['yaw']-pa['yaw']))
        zero={'linear_m_s2':0.,'yaw_rad_s2':0.};aa,ab=ta.get('accel') or zero,tb.get('accel') or zero
        out=dict(pose=dict(x=lerp(pa['x'],pb['x']),y=lerp(pa['y'],pb['y']),yaw=pa['yaw']+f*dyaw),v=lerp(ta['v'],tb['v']),
                 yaw_rate=lerp(ta['yaw_rate'],tb['yaw_rate']),accel={k:lerp(aa[k],ab[k]) for k in ('linear_m_s2','yaw_rad_s2')})
        return out,bool(ta['valid'] and tb['valid'])

    def _imu(self,silent):
        newest=self.times[-1];period=int(self.cfg['period_ns'])
        if silent or self.next_imu is None:
            self.next_imu=None if silent else newest   # no backlog of the silence, nor at startup
            if silent:return
        while self.next_imu<=newest:
            t=self.next_imu;sample=self.truth_at(t)
            if sample is None:                           # inside a truth gap: resume at the truth after it, nothing owed
                self.next_imu=self.times[bisect_left(self.times,t)];continue
            self.next_imu=t+period;truth,valid=sample
            self.seq+=1;stamp=v.timestamp(t,self.p.boot_id)
            b=v.leaf(self.cfg['source_id'],self.p.instance,self.p.boot_id,self.seq,self.cfg['config_revision'],'imu',stamp,valid)
            s=imu_sample(truth,self.ctx.plane,self.ctx.imu_mount,self.rng,self.ctx.noise)
            ax,ay,az=s['accel_g'];gx,gy,gz=s['gyro_rad_s'];angular=dict(x=gx,y=gy,z=gz)
            imu=dict(header=dict(timestamp=t/1e9,seq=self.seq,frame_id=self.cfg['frame']),
                     linear_acceleration=dict(x=ax,y=ay,z=az),angular_velocity=angular,
                     basis=b,source_id=b['source_id'],source_timestamp=b['source_timestamp'],valid=b['valid'],simulated=True)
            self.send('imu',imu)
            self.send('imu_execution',dict(source_id=b['source_id'],source_instance=b['source_instance'],seq=b['seq'],source_timestamp=b['source_timestamp'],
                                           simulated=True,valid=b['valid'],frame=self.cfg['frame'],angular_velocity_unit='rad/s',angular_velocity=angular))

    def _lidar(self,silent):
        period=int(self.cfg['period_ns']);helios=self.ctx.helios
        if self.next_scan is None:self.next_scan=self.times[0]
        last_offset=int(helios.offsets_ns[-1])
        while self.times[-1]>=self.next_scan+last_offset:
            start=self.next_scan;self.next_scan+=period
            if silent:continue
            self._scan(start)

    def _scan(self,start):
        self.seq+=1;boot=self.p.boot_id
        scan=render_scan(self.ctx.surface,self.ctx.helios,self.ctx.lidar_mount,self.poses_at,start,self.rng,noise=self.ctx.noise,plane=self.ctx.plane)
        if scan is None:
            # A harness-made invalid frame (review C3): recorded with its cause, apart from localization faults.
            end=start+int(self.ctx.helios.offsets_ns[-1]);event=dict(kind='standin_truth_gap',node=self.kind,source_instance=self.p.instance,seq=self.seq,scan_start_ns=start,
                max_gap_ns=self._truth_gap(start,end),truth_gap_ns=int(self.cfg['truth_gap_ns']),at_ns=self.clock())
            if not all(t['valid'] for t,at in zip(self.truths,self.times) if start-int(self.cfg['truth_gap_ns'])<=at<=end+int(self.cfg['truth_gap_ns'])):event['invalid_truth']=True
            self.record(event)
        if scan is None or not len(scan.points):
            nominal=v.cover([v.timestamp(start,boot),v.timestamp(start+int(self.ctx.helios.offsets_ns[-1]),boot)],boot)
            b=v.leaf(self.cfg['source_id'],self.p.instance,boot,self.seq,self.cfg['config_revision'],'scan',nominal,False)
            b['reason']='truth_gap' if scan is None else 'no_returns'
            empty=RenderedScan(np.zeros((0,6)),start,start,np.zeros((0,2)),np.zeros(0))
            self.send('pointcloud_execution',wrap_xyzitrr(encode_xyzitrr(empty,start/1e9,self.seq),b,self.cfg['frame']))
            return
        cover=v.cover([v.timestamp(scan.first_ns,boot),v.timestamp(scan.last_ns,boot)],boot)
        b=v.leaf(self.cfg['source_id'],self.p.instance,boot,self.seq,self.cfg['config_revision'],'scan',cover,True)
        raw=encode_xyzitrr(scan,start/1e9,self.seq)
        self.send('pointcloud',raw)
        self.send('pointcloud_execution',wrap_xyzitrr(raw,b,self.cfg['frame']))
        if not self._trigger('scan_silent_trigger'):self.send('scan',obstacle_scan(scan,self.cfg['obstacle_band'],start/1e9))
        else:self.record(dict(kind='intentional_scan_drop',node=self.kind,port='scan',at_ns=self.clock()))   # review C1


def dispatch(standin,port,wire,now):
    """One Dora input event. plant_truth and source_control are only taken in; every sensor output (IMU samples, LiDAR
    rendering) is produced on Dora tick events, never while an input is being handled (design §19.5)."""
    if port=='tick':standin.tick(now)
    else:standin.on_event(port,wire)


def to_arrow(wire):
    """A wire as the uint8 Arrow array Dora sends, without the per-byte Python list pa.array(bytes) builds (~48 ms per
    667 KB cloud on the Orin, review C2)."""
    import pyarrow as pa
    return pa.array(np.frombuffer(wire,dtype=np.uint8))


def standin_trace_value(kind,node,port,wire,at):
    """trace_value, plus the envelope metadata of XYZITRR clouds (source_values.unwrap_cloud reads only XYZI)."""
    event=trace_value(kind,node,port,wire,at)
    if event.get('metadata_unparsed') and wire.startswith(b'DNAVSRC1'):
        try:
            meta=json.loads(wire[12:12+struct.unpack_from('<I',wire,8)[0]]);b=meta['basis']
            for k in ('source_id','source_instance','generation','seq','source_timestamp','valid','reset_ref'):
                if k in b:event[k]=b[k]
            event['raw_format']=meta['raw_format'];event.pop('metadata_unparsed')
        except (KeyError,ValueError,TypeError,UnicodeDecodeError,struct.error):pass
    return event


def context_from_config(kind,config):
    """The render context named by an explicit stand-in configuration; refuses a cleaned map with another hash."""
    import hashlib
    site=config['site'];plane=tuple(float(x) for x in site['floor_plane'])
    surface=None
    if kind=='rslidar':
        data=Path(site['clean_pcd']).read_bytes()
        if hashlib.sha256(data).hexdigest()!=site['clean_pcd_sha256']:raise ValueError('map hash mismatch: cleaned map.pcd')
        surface=SurfaceModel.from_pcd(site['clean_pcd'],site['resolution'])
    return RenderContext(surface,HeliosModel(config['helios']),plane,dict(config['mounts']['lidar']),dict(config['mounts']['imu']),
                         dict(config['noise']),int(config['seed']))


def run_standin(kind,config,node_factory=None,clock=None,record=None):
    """Entry point used only by the isolated P4B test graph with explicit configuration."""
    import time
    import uuid
    from agilex_hunter_node.execution.source_binding import SourceParticipant
    if config['standin']['simulated'] is not True or config['source_binding']['manifest']['simulated'] is not True:
        raise ValueError('sensor stand-ins require simulation')
    clock=clock or time.monotonic_ns
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    participant=SourceParticipant(config['source_binding'],str(uuid.uuid4()),boot)
    ctx=context_from_config(kind,config)
    if record:record(dict(kind='standin_seed',node=kind,seed=ctx.seed,at_ns=clock()))
    if node_factory is None:
        from dora import Node
        node_factory=Node
    node=node_factory()
    def send(port,wire):
        node.send_output(port,to_arrow(wire))
        if record:record(standin_trace_value('source_send',kind,port,wire,clock()))
    standin=SensorStandIn(kind,config['standin'],participant,clock,send,ctx,record=record)
    try:
        for event in node:
            if event['type']!='INPUT':participant.abort();break
            port=event['id'];wire=b'' if port=='tick' else bytes(event['value'].to_pylist())
            if record:record(trace_value('source_receive',kind,port,wire,clock()))
            dispatch(standin,port,wire,clock())
            if participant.failed:raise RuntimeError('source restart_required')
    finally:participant.abort()


def main():
    import argparse
    from .artifacts import ArtifactWriter
    parser=argparse.ArgumentParser();parser.add_argument('--kind',choices=sorted(SensorStandIn.KINDS),required=True);parser.add_argument('--config',required=True)
    args=parser.parse_args();config=json.loads(Path(args.config).read_text())
    writer=ArtifactWriter(Path(config['trace_path']).parent)
    completed=False
    try:
        run_standin(args.kind,config,record=writer.record);completed=True
    finally:writer.finalize(dict(passed=False,source_exit_clean=completed,runtime_acceptance=False))

if __name__=='__main__':main()
