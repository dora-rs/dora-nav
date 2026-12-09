"""Six opt-in source doubles. No estimator or localization authority is forged.

imu and rslidar are the Hunter's two sensor nodes; livox is the Tracer Mini's one Livox Mid-360 node, the lidar and its
built-in IMU (config source_id and imu_source_id). The estimators take the cloud in config cloud_frame (default
base_footprint, the P4A rslidar double's frame)."""
from collections import deque
from copy import deepcopy
import json
import math
import hashlib
from . import source_values as v


class SourceDouble:
    KINDS={'imu','rslidar','livox','super_lio','hdl','loc_refine'}
    def __init__(self,kind,template,participant,clock,emit):
        if kind not in self.KINDS or template['simulated'] is not True:raise ValueError('simulated source double only')
        self.kind=kind;self.cfg=deepcopy(template);self.p=participant;self.clock=clock;self.emit=emit
        self.truths={};self.truth=None;self.last_truth_seq=0;self.used_truth=0;self.imu=deque(maxlen=400);self.cloud=None
        self.last_cloud=0;self.last_emit=None;self.last_tick=None;self.seq=0;self.imu_seq=0;self.lidar_truth=0;self.cloud_seq=0;self.reset_ref=None;self.generation=0
        self.reset_at=None;self.highwater={};self.last_scan_time=None;self.reset_dirty=False;self.published_cloud=None;self.burst_done=False

    def send(self,port,value):self.emit(port,value if isinstance(value,bytes) else v.encode(value))
    def fail(self):self.truth=None;self.cloud=None;self.imu.clear()
    def next_basis(self,deps=(),valid=True,reason='',source=None):
        self.seq+=1
        return v.basis(source or self.cfg['source_id'],self.p.instance,self.p.boot_id,self.seq,self.cfg['config_revision'],deps,self.reset_ref,self.generation,valid,reason)

    def _accept_basis(self,b,port):
        if b['schema']!='nav-source/1' or b['simulated'] is not True or b['boot_id']!=self.p.boot_id or self.p.roster.get(b['source_id'])!=b['source_instance']:raise ValueError('unbound input')
        key=(b['source_instance'],int(b['generation']),int(b['seq']))
        prev=self.highwater.get(port)
        if prev and (key[0]!=prev[0] or key[1]<prev[1] or key[1]==prev[1] and key[2]<=prev[2]):raise ValueError('source order')
        self.highwater[port]=key
        b=deepcopy(b)
        if prev and key[1]==prev[1] and key[2]!=prev[2]+1:b['valid']=False
        if b['source_timestamp'] is not None:
            v.cover([b['source_timestamp']],self.p.boot_id)
            if self.kind=='hdl' and self.reset_at is not None and v.lower(b['source_timestamp'])<=self.reset_at:raise ValueError('pre-reset acquisition')
        return b

    def on_event(self,port,wire):
        now=self.clock()
        if port=='source_control':
            for reply in self.p.on_control(json.loads(wire),now):self.send('source_reply',reply)
            return
        if not self.p.ready or self.p.failed:return
        try:
            if port=='plant_truth':
                t=json.loads(wire);stamp=t['source_timestamp'];seq=int(t['seq'])
                if t['schema']!='test.plant_truth/v1' or t['run_id']!=self.cfg['run_id'] or t['boot_id']!=self.p.boot_id or t['simulated'] is not True or type(t['valid']) is not bool:raise ValueError('truth scope')
                v.cover([stamp],self.p.boot_id)
                if seq<=self.last_truth_seq or int(stamp['uncertainty_ns'])!=0 or any(not math.isfinite(float(x)) for x in (*t['pose'].values(),t['v'],t['yaw_rate'])):raise ValueError('truth order/value')
                self.last_truth_seq=seq;self.truth=t;self.truths[int(stamp['value_ns'])]=t
                while len(self.truths)>400:self.truths.pop(next(iter(self.truths)))
            elif port in ('initialpose','manual_initialpose'):
                value=json.loads(wire);r=value['reset_ref']
                if self.p.roster.get(r['source_id'])!=r['source_instance'] or r['source_id']!='navcmd' or value['header']['frame_id']!='map':raise ValueError('reset scope')
                if self.reset_ref and int(r['seq'])<=int(self.reset_ref['seq']):return
                self.reset_at=now;self.truth=None;self.truths.clear();self.reset_ref=deepcopy(r);self.generation+=1;self.cloud=None;self.imu.clear();self.last_scan_time=None;self.reset_dirty=True
            elif port=='imu':
                value=json.loads(wire);b=self._accept_basis(value['basis'],'imu')
                if any(value[k]!=b[k] for k in ('source_id','source_timestamp','simulated')) or value['valid']!=value['basis']['valid']:raise ValueError('imu mirror')
                self.imu.append(b)
            elif port=='pointcloud_execution':
                meta,raw=v.unwrap_cloud(wire);b=self._accept_basis(meta['basis'],'cloud')
                if meta['frame']!=self.cfg.get('cloud_frame','base_footprint'):raise ValueError('cloud frame')
                self.cloud=(b,raw)
            elif port=='proposal' and self.kind=='loc_refine':
                if self.reset_ref is None:return
                value=json.loads(wire);value.pop('reset_ref',None);self.seq+=1
                # Same proposal shape/port as real loc_refine; navcmd alone canonicalizes it.
                value.update(request_ref=dict(source_id=self.cfg['source_id'],source_instance=self.p.instance,seq=str(self.seq)),base_reset_ref=deepcopy(self.reset_ref))
                self.send('initialpose',value)
        except (KeyError,ValueError,TypeError,OverflowError):self.fail()

    def tick(self,now):
        self.p.tick(now)
        if not self.p.ready or self.p.failed:return
        if self.last_tick is not None and (now<self.last_tick or now-self.last_tick>int(self.cfg['tick_timeout_ns'])):
            self.p.abort();self.fail();return
        self.last_tick=now
        if self.kind=='loc_refine':return
        if self.kind=='livox':self._livox(now);return
        if self.reset_dirty and self.kind=='hdl':
            self.reset_dirty=False
            self.send('pose',v.attach(dict(frame='map'),self.next_basis(valid=False,reason='reset_pending')))
        if self.last_emit is not None and now-self.last_emit<int(self.cfg['period_ns']):return
        t=self.truth
        if not t or now<v.lower(t['source_timestamp']) or now-v.lower(t['source_timestamp'])>int(self.cfg['tick_timeout_ns']):return
        if self.kind in ('imu','rslidar'):
            if int(t['seq'])<=self.used_truth:return
            # A real IMU samples at fixed times and delivers late samples rather than
            # skipping them: after its first sample, emit every truth sample not yet
            # emitted, in order. LIO/HDL need the IMU sample at each scan's time (Orin
            # P4A diagnostic 6). It starts at the newest truth (no startup backlog), and
            # the LiDAR still scans the newest truth at its own period.
            backlog=self.kind=='imu' and self.used_truth>0
            pending=sorted((x for x in self.truths.values() if int(x['seq'])>self.used_truth),key=lambda x:int(x['seq'])) if backlog else [t]
            self.used_truth=int(t['seq']);self.last_emit=now
            for t in pending:
                self.seq+=1
                (self._imu_sample if self.kind=='imu' else self._lidar_sample)(t,self.cfg['source_id'],self.seq)
            return
        if self.cloud is None or not self.imu:return
        cloud,raw=self.cloud;scan_ns=int(cloud['source_timestamp']['value_ns'])
        if self.kind=='hdl':
            if not self.reset_ref or int(cloud['seq'])<=self.last_cloud:return
            sample_ns=scan_ns
        else:
            # Scan update at the scan time; between scans, prediction at a new IMU time.
            # IMU and LiDAR share the truth grid, so a prediction can already hold a
            # scan's time when its cloud arrives: then update and propagate to a newer
            # IMU sample instead of dropping the scan.
            late=self.last_scan_time is not None and scan_ns<=self.last_scan_time
            sample_ns=scan_ns if int(cloud['seq'])>self.last_cloud and not late else int(self.imu[-1]['source_timestamp']['value_ns'])
        truth=self.truths.get(sample_ns)
        if truth is None or self.last_scan_time is not None and sample_ns<=self.last_scan_time:return
        # The IMU sample at the scan's time can arrive after the cloud (shared truth
        # grid): wait for it. Once a newer sample exists, a missing one stays invalid.
        if int(self.imu[-1]['source_timestamp']['value_ns'])<sample_ns:return
        lower_ns=scan_ns-100_000_000
        consumed=[b for b in self.imu if lower_ns<=v.lower(b['source_timestamp']) and v.upper(b['source_timestamp'])<=sample_ns]
        if not consumed:return
        deps=[v.summarize(consumed,self.p.boot_id),deepcopy(cloud['dependencies'][0])]
        valid=cloud['valid'] and truth['valid'] and consumed[-1]['source_timestamp']['value_ns']==str(sample_ns)
        b=self.next_basis(deps,valid=valid,reason='' if valid else 'incomplete_inputs')
        value=v.pose(truth,b,'map' if self.kind=='hdl' else 'odom');self.last_emit=now;self.last_scan_time=sample_ns
        if self.kind=='hdl':
            value.update(status='CORRECTED' if b['valid'] else 'INVALID',fitness=.01,std_xy=.4,std_yaw_deg=4.)
            self.send('pose',value)
        else:
            self.send('odom',value)
            if int(cloud['seq'])>self.last_cloud:
                self.cloud_seq+=1;cb=deepcopy(b);cb.update(source_id=self.cfg['source_id']+'.cloud',seq=str(self.cloud_seq))
                self.published_cloud=(deepcopy(cb),raw)
                self.send('cloud_body',raw);self.send('cloud_body_execution',v.wrap_cloud(raw,cb))
        self.last_cloud=int(cloud['seq'])


    def _imu_sample(self,t,source_id,seq):
        b=v.leaf(source_id,self.p.instance,self.p.boot_id,seq,self.cfg['config_revision'],'imu',t['source_timestamp'],t['valid'])
        angular=dict(x=0.,y=0.,z=t['yaw_rate'])
        self.send('imu',v.attach(dict(header=dict(timestamp=int(t['source_timestamp']['value_ns'])/1e9,seq=seq,frame_id=self.cfg['frame']),linear_acceleration=dict(x=0.,y=0.,z=1.),angular_velocity=angular),b))
        self.send('imu_execution',dict(source_id=b['source_id'],source_instance=b['source_instance'],seq=b['seq'],source_timestamp=b['source_timestamp'],simulated=True,valid=b['valid'],frame=self.cfg['frame'],angular_velocity_unit='rad/s',angular_velocity=angular))

    def _lidar_sample(self,t,source_id,seq):
        # An invalid truth sample still takes its sequence number: the gap marks the missing scan downstream.
        b=v.leaf(source_id,self.p.instance,self.p.boot_id,seq,self.cfg['config_revision'],'lidar',t['source_timestamp'],t['valid'])
        if t['valid']:
            scan,raw=v.scan(t);self.send('pointcloud',raw);self.send('pointcloud_execution',v.wrap_cloud(raw,b,self.cfg['frame']));self.send('scan',scan)

    def _livox(self,now):
        # The Mid-360: its IMU delivers every truth sample in order (the imu kind's rule, no startup backlog); its lidar
        # scans the newest truth at period_ns. Two sources of one node, each with its own contiguous sequence.
        t=self.truth
        if not t or now<v.lower(t['source_timestamp']) or now-v.lower(t['source_timestamp'])>int(self.cfg['tick_timeout_ns']):return
        if int(t['seq'])>self.used_truth:
            pending=sorted((x for x in self.truths.values() if int(x['seq'])>self.used_truth),key=lambda x:int(x['seq'])) if self.used_truth>0 else [t]
            self.used_truth=int(t['seq'])
            for sample in pending:self.imu_seq+=1;self._imu_sample(sample,self.cfg['imu_source_id'],self.imu_seq)
        if int(t['seq'])>self.lidar_truth and (self.last_emit is None or now-self.last_emit>=int(self.cfg['period_ns'])):
            self.lidar_truth=int(t['seq']);self.last_emit=now;self.seq+=1;self._lidar_sample(t,self.cfg['source_id'],self.seq)

    def burst_cloud(self,count,now):
        # Repeated derived outputs of the SAME acquired scan. Original leaf
        # intervals and bytes are retained; this is not a simulated 320Hz sensor.
        if count!=32:raise ValueError('frozen overflow burst is 32')
        if self.kind!='super_lio' or self.burst_done or not self.p.ready or self.p.failed or not self.published_cloud:return False
        b,raw=self.published_cloud
        if not b['valid'] or now<v.upper(b['source_timestamp']) or now-v.lower(b['source_timestamp'])>600_000_000:return False
        self.burst_done=True
        for _ in range(count):
            self.cloud_seq+=1;value=deepcopy(b);value['seq']=str(self.cloud_seq)
            self.send('cloud_body_execution',v.wrap_cloud(raw,value))
        return True


def trace_value(kind,node,port,wire,at):
    event=dict(kind=kind,node=node,port=port,at_ns=at,bytes=len(wire),wire_sha256=hashlib.sha256(wire).hexdigest())
    try:
        value=v.unwrap_cloud(wire)[0] if wire.startswith(b'DNAVSRC1') else json.loads(wire)
        b=value.get('basis',value)
        for k in ('source_id','source_instance','generation','seq','source_timestamp','valid','reason','reset_ref'):
            if k in b:event[k]=b[k]
        if port in ('source_control','source_reply'):event['binding']=value
        if port in ('execution_control','execution_reply','goal_status','initialpose','replan','gate','localization_reset_request'):event['payload']=value
    except (KeyError,ValueError,TypeError,UnicodeDecodeError):event['metadata_unparsed']=True;return event
    # P4B pose checks (design §19.7): the fused pose with its own (odom) time, loc_trust's status, plant truth. Only
    # these few numbers are kept, not the payload.
    try:
        if port=='pose' and 'pose' in value:
            p=value['pose']['position'];q=value['pose']['orientation']
            yaw=math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2))
            event['pose']=dict(x=float(p['x']),y=float(p['y']),yaw=yaw,timestamp=float(value['header']['timestamp']))
        elif port=='trust' and 'status' in value:event['trust_status']=value['status']
        elif port=='plant_truth' and 'pose' in value:event['truth']={k:float(value['pose'][k]) for k in ('x','y','yaw')}
        if port in ('pose','trust') and b.get('valid') is True and b.get('dependencies'):
            # Review (c): coverage of a valid basis, to prove recovery does not splice across a fault: the oldest
            # dependency end (lower bound) and the largest gap per leaf role.
            deps=b['dependencies'];gaps={}
            event['oldest_last_ns']=min(int(d['last_timestamp']['value_ns'])-int(d['last_timestamp']['uncertainty_ns']) for d in deps)
            for d in deps:leaf=d['role'].rsplit('.',1)[-1];gaps[leaf]=max(gaps.get(leaf,0),int(d['max_gap_ns']))
            event['gaps']=gaps
    except (KeyError,ValueError,TypeError):event['sample_unparsed']=True
    return event


def run_source(kind,config,node_factory=None,clock=None,record=None):
    """Entry point used only by the isolated test graph with explicit configuration."""
    import time
    import uuid
    from pathlib import Path
    from agilex_hunter_node.execution.source_binding import SourceParticipant
    if config['double']['simulated'] is not True or config['source_binding']['manifest']['simulated'] is not True:
        raise ValueError('source doubles require simulation')
    clock=clock or time.monotonic_ns
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    participant=SourceParticipant(config['source_binding'],str(uuid.uuid4()),boot)
    if node_factory is None:
        from dora import Node
        node_factory=Node
    node=node_factory()
    def send(port,wire):
        if port=="scan" and config.get("scan_silent_trigger") and Path(config["scan_silent_trigger"]).is_file():
            if record:record(dict(kind="intentional_scan_drop",at_ns=clock()))
            return
        import pyarrow as pa
        node.send_output(port,pa.array(wire,type=pa.uint8()))
        if record:record(trace_value('source_send',kind,port,wire,clock()))
    double=SourceDouble(kind,config['double'],participant,clock,send)
    try:
        for event in node:
            if event['type']!='INPUT':participant.abort();break
            port=event['id'];wire=b'' if port=='tick' else bytes(event['value'].to_pylist())
            if record:record(trace_value('source_receive',kind,port,wire,clock()))
            if port!='tick':double.on_event(port,wire)
            double.tick(clock())
            if config.get("burst_trigger") and Path(config["burst_trigger"]).is_file():
                start=clock()
                if double.burst_cloud(32,start) and record:
                    b=double.published_cloud[0]
                    record(dict(kind="derived_cloud_burst",count=32,at_ns=start,end_ns=clock(),source_id=b['source_id'],source_instance=b['source_instance'],generation=b['generation'],original_leaf_times=True))
            if participant.failed:raise RuntimeError('source restart_required')
    finally:participant.abort()


def main():
    import argparse
    from pathlib import Path
    from .artifacts import ArtifactWriter
    parser=argparse.ArgumentParser();parser.add_argument('--kind',choices=sorted(SourceDouble.KINDS),required=True);parser.add_argument('--config',required=True)
    args=parser.parse_args();config=json.loads(Path(args.config).read_text())
    writer=ArtifactWriter(Path(config['trace_path']).parent)
    completed=False
    try:
        run_source(args.kind,config,record=writer.record);completed=True
    finally:writer.finalize(dict(passed=False,source_exit_clean=completed,runtime_acceptance=False))

if __name__=='__main__':main()
