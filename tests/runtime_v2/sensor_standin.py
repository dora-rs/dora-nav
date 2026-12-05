"""P4B LiDAR and IMU stand-ins (design §19.5): they replace only the rslidar and WIT drivers. Each turns plant truth
into the real driver's output formats and nothing else: no odom, pose, trust or other provenance is produced here.

- imu: one WIT sample per plant-truth sample (100 Hz), in order, starting at the newest truth (no startup backlog):
  'imu' (imu/v1 JSON in g with the basis attached, as wit::imuWithBasis) and 'imu_execution' (as
  wit::makeExecutionSample), sharing seq, timestamp and validity.
- rslidar: one Helios-16P scan per 100 ms, rendered only from tick() once truth covers the whole scan (never while a
  plant_truth event is being handled, Dora fair-scheduler lesson, Hunter b44ccb7): 'pointcloud' (FLIO XYZITRR),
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
from .site_map import floor_attitude,floor_z
from .source_double import trace_value

TRUTH_HISTORY_NS=1_500_000_000


def wrap_xyzitrr(raw,basis,frame):
    meta=v.encode(dict(raw_format='XYZITRR',frame=frame,basis=basis))
    return b'DNAVSRC1'+struct.pack('<I',len(meta))+meta+raw


class SensorStandIn:
    KINDS={'imu','rslidar'}

    def __init__(self,kind,template,participant,clock,emit,ctx):
        if kind not in self.KINDS or template['simulated'] is not True:raise ValueError('simulated sensor stand-in only')
        self.kind=kind;self.cfg=deepcopy(template);self.p=participant;self.clock=clock;self.emit=emit;self.ctx=ctx
        self.rng=np.random.default_rng(ctx.seed)
        self.times=[];self.truths=[];self.last_truth_seq=0;self.used_truth=0
        self.seq=0;self.last_tick=None;self.next_scan=None;self.silent=False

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

    def _imu(self,silent):
        newest=self.truths[-1]
        if int(newest['seq'])<=self.used_truth:return
        pending=[t for t in self.truths if int(t['seq'])>self.used_truth] if self.used_truth else [newest]
        self.used_truth=int(newest['seq'])
        if silent:return
        for t in pending:
            self.seq+=1;stamp=t['source_timestamp']
            b=v.leaf(self.cfg['source_id'],self.p.instance,self.p.boot_id,self.seq,self.cfg['config_revision'],'imu',stamp,t['valid'])
            s=imu_sample(t,self.ctx.plane,self.ctx.imu_mount,self.rng,self.ctx.noise)
            ax,ay,az=s['accel_g'];gx,gy,gz=s['gyro_rad_s'];angular=dict(x=gx,y=gy,z=gz)
            imu=dict(header=dict(timestamp=int(stamp['value_ns'])/1e9,seq=self.seq,frame_id=self.cfg['frame']),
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
        scan=render_scan(self.ctx.surface,self.ctx.helios,self.ctx.lidar_mount,self.pose_at,start,self.rng,noise=self.ctx.noise,plane=self.ctx.plane)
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
        import pyarrow as pa
        node.send_output(port,pa.array(wire,type=pa.uint8()))
        if record:record(standin_trace_value('source_send',kind,port,wire,clock()))
    standin=SensorStandIn(kind,config['standin'],participant,clock,send,ctx)
    try:
        for event in node:
            if event['type']!='INPUT':participant.abort();break
            port=event['id'];wire=b'' if port=='tick' else bytes(event['value'].to_pylist())
            if record:record(trace_value('source_receive',kind,port,wire,clock()))
            if port!='tick':standin.on_event(port,wire)
            standin.tick(clock())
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
