"""Source doubles feed real codecs/fuser/trust; no graph, sockets or devices."""
import copy
import json
import os
from pathlib import Path
import subprocess
import pytest
from .source_double import SourceDouble
from . import source_values as values

MS=1_000_000
ROOT=Path(__file__).resolve().parents[2]
PROBE=ROOT/'build-execution-v2/source_values_probe'

class Participant:
    ready=True;failed=False;boot_id='boot';instance='instance'
    roster={'imu':'imu-i','rslidar':'rslidar-i','super_lio':'super_lio-i','super_lio.cloud':'super_lio-i','hdl':'hdl-i','navcmd':'nav-i'}
    def tick(self,now):pass
    def abort(self):self.failed=True;self.ready=False
    def on_control(self,payload,now):return []

class Clock:
    now=1_000*MS
    def __call__(self):return self.now


def make(kind,clock=None):
    clock=clock or Clock();p=Participant();p.instance=kind+'-i';out=[]
    template=dict(source_id=kind,config_revision='p4a-v1',frame='imu' if kind=='imu' else 'base_footprint',simulated=True,
                  run_id='test',tick_timeout_ns=500*MS,period_ns={'imu':10,'rslidar':100,'super_lio':50,'hdl':200,'loc_refine':20}[kind]*MS)
    d=SourceDouble(kind,template,p,clock,lambda port,wire:out.append((port,wire)))
    return d,p,clock,out


def truth(seq,at,**kw):
    v=dict(schema='test.plant_truth/v1',run_id='test',boot_id='boot',seq=str(seq),source_timestamp=dict(value_ns=str(at),uncertainty_ns='0',clock_domain='boot'),simulated=True,valid=True,reason='',pose=dict(x=1.,y=1.6,yaw=0.),v=0.,yaw_rate=0.)
    v.update(kw);return v


def feed(d,port,value):d.on_event(port,json.dumps(value).encode() if isinstance(value,dict) else value)
def messages(out,port):return [json.loads(w) for p,w in out if p==port]
def reset(seq=1):return dict(header=dict(timestamp=1.,frame_id='map'),pose=dict(position=dict(x=1.,y=1.6,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.)),reset_ref=dict(source_id='navcmd',source_instance='nav-i',seq=str(seq)))


def test_handshake_before_samples():
    d,p,c,out=make('imu');p.ready=False
    feed(d,'plant_truth',truth(1,c.now));d.tick(c.now);assert out==[]
    p.ready=True;d.tick(c.now);assert out==[]
    feed(d,'plant_truth',truth(2,c.now+10*MS));c.now+=10*MS;d.tick(c.now)
    assert len(messages(out,'imu_execution'))==1


def test_imu_needs_new_truth_sample():
    d,p,c,out=make('imu');feed(d,'plant_truth',truth(1,c.now));d.tick(c.now)
    first=messages(out,'imu')[0];c.now+=10*MS;d.tick(c.now)
    assert len(messages(out,'imu'))==1
    assert first['basis']['source_timestamp']['value_ns']==str(c.now-10*MS)
    assert messages(out,'imu_execution')[0]['angular_velocity_unit']=='rad/s'
    feed(d,'plant_truth',truth(2,c.now,valid=False));d.tick(c.now)
    assert messages(out,'imu')[-1]['valid'] is False


def stream(duration_ms=5000):
    c=Clock();nodes={k:make(k,c) for k in ('imu','rslidar','super_lio','hdl','loc_refine')};events=[]
    for k in ('hdl','loc_refine'):feed(nodes[k][0],'initialpose',reset())
    cursors={k:0 for k in nodes}
    for i in range(duration_ms//10+1):
        c.now=(1000+i*10)*MS;t=truth(i+1,c.now)
        for d,_,_,_ in nodes.values():feed(d,'plant_truth',t)
        for k in nodes:
            d,p,_,out=nodes[k];d.tick(c.now)
            for port,wire in out[cursors[k]:]:
                if k=='imu' and port=='imu':
                    for dest in ('super_lio','hdl'):feed(nodes[dest][0],'imu',wire)
                if k=='rslidar' and port=='pointcloud_execution':
                    for dest in ('super_lio','hdl'):feed(nodes[dest][0],'pointcloud_execution',wire)
                if k=='super_lio' and port in ('odom','cloud_body_execution'):events.append(dict(at=c.now,port=port,wire=wire.hex()))
                if k=='hdl' and port=='pose':events.append(dict(at=c.now,port='map_pose',wire=wire.hex()))
            cursors[k]=len(out)
    return nodes,events


def test_estimator_basis_uses_received_leaf_intervals():
    nodes,_=stream(400);odom=messages(nodes['super_lio'][3],'odom')
    assert odom and all(m['valid'] for m in odom)
    b=odom[-1]['basis'];deps={d['role']:d for d in b['dependencies']}
    assert set(deps)=={'imu','lidar'}
    assert int(deps['imu']['last_seq'])>int(deps['imu']['first_seq'])
    assert int(deps['imu']['max_gap_ns'])==10*MS
    assert int(b['source_timestamp']['value_ns'])<=nodes['super_lio'][2].now
    d=nodes['super_lio'][0];before=len(odom);d.tick(nodes['super_lio'][2].now+600*MS)
    assert len(messages(nodes['super_lio'][3],'odom'))==before


def test_hdl_and_lio_same_sample_time():
    nodes,_=stream(600);odom=messages(nodes['super_lio'][3],'odom');poses=[p for p in messages(nodes['hdl'][3],'pose') if p['valid']]
    assert poses
    for p in poses:assert any(o['header']['timestamp']==p['header']['timestamp'] for o in odom)
    assert all(p['basis']['reset_ref']==reset()['reset_ref'] for p in poses)


def test_old_reset_cannot_refresh_pose():
    nodes,_=stream(400);d,p,c,out=nodes['hdl'];feed(d,'initialpose',reset(2));c.now+=200*MS;d.tick(c.now)
    assert messages(out,'pose')[-1]['valid'] is False
    feed(d,'initialpose',reset(1));assert d.reset_ref==reset(2)['reset_ref']
    assert not p.failed


def probe(events,**kw):
    assert PROBE.is_file(),'required C++ source_values_probe is not built'
    request=dict(events=events,reset=reset(),**kw)
    result=subprocess.run([str(PROBE)],input=json.dumps(request),text=True,capture_output=True,timeout=30,check=True)
    return json.loads(result.stdout)


def test_actual_fuser_trust_reject_bad_mirrors():
    _,events=stream();good=probe(events)
    assert good['valid'] and good['status']==0
    assert good['first_normal_at_ns']>=3_000*MS  # actual initial-pose settle is two seconds; jump recovery is three
    assert good['pose']['frame']=='map' and good['pose']['basis']['valid']
    bad=copy.deepcopy(events);last=next(e for e in reversed(bad) if e['port']=='odom')
    j=json.loads(bytes.fromhex(last['wire']));j['source_id']='forged';last['wire']=json.dumps(j).encode().hex()
    rejected=probe(bad);assert not rejected['valid'] and rejected['rejected']>=1
    assert not probe(events,expire_ns=2000*MS)['valid']
    assert not probe(events,reset_after=reset(2))['valid']


def test_cloud_codec_and_ray_scan_are_real_formats():
    d,p,c,out=make('rslidar');feed(d,'plant_truth',truth(1,c.now));d.tick(c.now)
    packet=next(w for port,w in out if port=='pointcloud_execution')
    result=probe([],cloud=packet.hex(),scan=next(w.hex() for port,w in out if port=='scan'))
    assert result['cloud_points']>0 and result['scan_points']==360
    assert result['cloud_stamp']==1.0


def test_real_source_participant_requires_install_and_activation(monkeypatch):
    import sys
    hunter=Path(os.environ.get('DORA_HUNTER_ROOT','/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1'))
    monkeypatch.syspath_prepend(str(hunter))
    from agilex_hunter_node.execution.source_binding import SourceParticipant,digest
    d,_,c,out=make('imu');cfg=dict(source_id='imu',frame='imu',config_revision='p4a-v1',simulated=True)
    manifest=dict(v=1,simulated=True,timeout_ns=str(10_000*MS),nodes=dict(imu=dict(reply_port='reply_imu',source_ids=['imu'],frame='imu',config_revision='p4a-v1',config_sha256=digest(cfg))),edges=[])
    p=SourceParticipant(dict(manifest=manifest,node_id='imu',config=cfg),'imu-i','boot');d.p=p
    base=dict(protocol='source.binding/v1',graph_id='graph',boot_id='boot',manifest_sha256=digest(manifest),challenge_id='challenge')
    feed(d,'source_control',dict(base,kind='challenge',deadline_ns=str(c.now+1000*MS)))
    feed(d,'plant_truth',truth(1,c.now));d.tick(c.now);assert not messages(out,'imu')
    roster={'imu':'imu-i'}
    feed(d,'source_control',dict(base,kind='install',roster=roster,roster_sha256=digest(roster)))
    assert not p.ready
    feed(d,'source_control',dict(base,kind='activate',roster_sha256=digest(roster)))
    d.tick(c.now);assert not messages(out,'imu')
    feed(d,'plant_truth',truth(2,c.now));d.tick(c.now);assert messages(out,'imu')[-1]['valid']
    assert [m['kind'] for m in messages(out,'source_reply')]==['hello','installed','activated']


def test_input_gap_and_missing_cloud_never_become_valid():
    nodes,_=stream(400);d,_,c,out=nodes['super_lio'];imu=messages(nodes['imu'][3],'imu')[-1]
    imu=copy.deepcopy(imu);b=imu['basis'];b['seq']=str(int(b['seq'])+2)
    for dep in b['dependencies']:dep.update(first_seq=b['seq'],last_seq=b['seq'])
    c.now+=50*MS;stamp=values.timestamp(c.now,'boot')
    b['source_timestamp']=stamp;imu['source_timestamp']=stamp
    for dep in b['dependencies']:dep.update(source_timestamp=stamp,first_timestamp=stamp,last_timestamp=stamp)
    feed(d,'plant_truth',truth(100,c.now));feed(d,'imu',imu);d.tick(c.now)
    assert messages(out,'odom')[-1]['valid'] is False
    empty,_,ec,eo=make('super_lio');feed(empty,'plant_truth',truth(1,ec.now));feed(empty,'imu',imu);empty.tick(ec.now)
    assert not messages(eo,'odom')


def test_cpp_rejects_gap_invalid_and_old_correction():
    _,events=stream();bad=copy.deepcopy(events);last=next(e for e in reversed(bad) if e['port']=='map_pose')
    j=json.loads(bytes.fromhex(last['wire']));j['basis']['seq']=str(int(j['basis']['seq'])+2);last['wire']=values.encode(j).hex()
    assert not probe(bad)['valid']
    bad=copy.deepcopy(events);last=next(e for e in reversed(bad) if e['port']=='map_pose');j=json.loads(bytes.fromhex(last['wire']))
    j['valid']=False;j['basis']['valid']=False;last['wire']=values.encode(j).hex();assert not probe(bad)['valid']
    replay=probe(events,reset_after=reset(2),replay_correction=True)
    assert not replay['valid'] and not replay['replayed_correction_valid']


def test_loc_refine_proposal_is_only_a_sequenced_request():
    d,p,c,out=make('loc_refine');feed(d,'plant_truth',truth(1,c.now));d.tick(c.now);assert out==[]
    feed(d,'proposal',reset());assert out==[]  # cannot propose before a canonical initialpose
    feed(d,'initialpose',reset());feed(d,'proposal',reset())
    proposal=messages(out,'initialpose')[0]
    assert proposal['request_ref']==dict(source_id='loc_refine',source_instance='loc_refine-i',seq='1')
    assert proposal['base_reset_ref']==reset()['reset_ref']
    assert 'reset_ref' not in proposal and proposal['pose']==reset()['pose']


def test_source_entry_rejects_hardware_before_node_creation(monkeypatch):
    from .source_double import run_source
    hunter=Path(os.environ.get('DORA_HUNTER_ROOT','/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1'));monkeypatch.syspath_prepend(str(hunter))
    def forbidden():raise AssertionError('Node constructed')
    with pytest.raises(ValueError,match='simulation'):run_source('imu',dict(double=dict(simulated=False)),node_factory=forbidden)


def test_overflow_burst_keeps_leaf_times_and_dependencies():
    nodes,_=stream(400);d,_,c,out=nodes['super_lio']
    previous=[w for p,w in out if p=='cloud_body_execution'][-1];meta,raw=values.unwrap_cloud(previous);start=len(out)
    assert d.burst_cloud(32,c.now)
    burst=[w for p,w in out[start:] if p=='cloud_body_execution'];assert len(burst)==32
    for i,wire in enumerate(burst,1):
        m,r=values.unwrap_cloud(wire);assert r==raw
        assert m['basis']['source_timestamp']==meta['basis']['source_timestamp']
        assert m['basis']['dependencies']==meta['basis']['dependencies']
        assert int(m['basis']['seq'])==int(meta['basis']['seq'])+i
    assert not d.burst_cloud(32,c.now)  # one-shot, explicit fixture only


def test_source_trace_keeps_identity_without_full_binary_payload():
    from .source_double import trace_value
    d,_,c,out=make('rslidar');feed(d,'plant_truth',truth(1,c.now));d.tick(c.now)
    packet=next(w for p,w in out if p=='pointcloud_execution');event=trace_value('source_send','rslidar','pointcloud_execution',packet,c.now)
    assert event['seq']=='1' and event['source_id']=='rslidar' and len(event['wire_sha256'])==64
    assert 'wire' not in event and len(json.dumps(event))<1000


def test_hdl_rejects_delayed_pre_reset_acquisition():
    d,p,c,out=make('hdl');at=c.now
    feed(d,'plant_truth',truth(1,at));c.now+=50*MS;feed(d,'initialpose',reset(2))
    def inputs(seq,stamp):
        imu=values.leaf('imu','imu-i','boot',seq,'p4a-v1','imu',values.timestamp(stamp,'boot'))
        lidar=values.leaf('rslidar','rslidar-i','boot',seq,'p4a-v1','lidar',values.timestamp(stamp,'boot'))
        feed(d,'imu',values.attach({},imu));feed(d,'pointcloud_execution',values.wrap_cloud(values.scan(truth(seq,stamp))[1],lidar));d.tick(c.now)
    inputs(1,at)
    assert not any(m['valid'] for m in messages(out,'pose'))
    c.now+=200*MS;feed(d,'plant_truth',truth(2,c.now));inputs(2,c.now)
    assert messages(out,'pose')[-1]['valid'] and messages(out,'pose')[-1]['basis']['reset_ref']['seq']=='2'


def test_lio_consumes_scan_that_arrives_after_a_same_time_prediction():
    # Orin diagnostic 2: IMU and LiDAR share the truth grid, so the IMU sample at a
    # scan's time can reach LIO (and be predicted to) before that scan's cloud.
    c=Clock();imu,_,_,imu_out=make('imu',c);lidar,_,_,lidar_out=make('rslidar',c);lio,_,_,lio_out=make('super_lio',c);held=[]
    upper=lambda b:int(b['source_timestamp']['value_ns'])+int(b['source_timestamp']['uncertainty_ns'])
    for i in range(17):
        c.now=(1000+i*10)*MS;t=truth(i+1,c.now)
        for d in (imu,lidar,lio):feed(d,'plant_truth',t)
        n_imu,n_lidar=len(imu_out),len(lidar_out);imu.tick(c.now);lidar.tick(c.now)
        for port,wire in imu_out[n_imu:]:
            if port=='imu':feed(lio,'imu',wire)
        clouds=[w for port,w in lidar_out[n_lidar:] if port=='pointcloud_execution']
        if c.now==1100*MS:held+=clouds
        else:
            for w in clouds:feed(lio,'pointcloud_execution',w)
        lio.tick(c.now)
        if c.now==1100*MS:
            assert held and upper(messages(lio_out,'odom')[-1]['basis'])==1100*MS  # prediction took the scan time
            for w in held:feed(lio,'pointcloud_execution',w)
    late=[m for m in messages(lio_out,'odom') if any(d['role']=='lidar' and upper(d)==1100*MS for d in m['basis']['dependencies'])]
    assert late and late[0]['valid'] and upper(late[0]['basis'])>1100*MS
    assert lio.last_cloud==2


@pytest.mark.parametrize('kind',['super_lio','hdl'])
def test_scan_waits_for_the_imu_sample_at_its_time_instead_of_publishing_invalid(kind):
    # Orin P4A diagnostics 3 and 4: the cloud for scan time T reached the double
    # before the IMU sample at T (shared truth grid). Its tick in between published
    # an invalid output (incomplete_inputs) and marked the cloud consumed. The fuser
    # reset and the controller aborted the active goal (invalid_source_pose).
    c=Clock();imu,_,_,imu_out=make('imu',c);lidar,_,_,lidar_out=make('rslidar',c);d,_,_,out=make(kind,c);pending=[]
    d.cfg['period_ns']=10*MS  # tick phase is arbitrary at runtime: always land in the gap
    if kind=='hdl':feed(d,'initialpose',reset())
    port='odom' if kind=='super_lio' else 'pose'
    for i in range(23):
        c.now=(1000+i*10)*MS;t=truth(i+1,c.now)
        for x in (imu,lidar,d):feed(x,'plant_truth',t)
        n_imu,n_lidar=len(imu_out),len(lidar_out);imu.tick(c.now);lidar.tick(c.now)
        for _,w in lidar_out[n_lidar:]:
            if _=='pointcloud_execution':feed(d,'pointcloud_execution',w)
        for w in pending:feed(d,'imu',w)
        pending=[w for p,w in imu_out[n_imu:] if p=='imu']
        if c.now%(100*MS):  # the IMU at a scan time arrives after this tick
            for w in pending:feed(d,'imu',w)
            pending=[]
        d.tick(c.now)
    produced=[m for m in messages(out,port) if m['basis']['reason']!='reset_pending']
    assert produced and all(m['valid'] for m in produced),[m['basis']['reason'] for m in produced]
    scan_times={int(dep['source_timestamp']['value_ns']) for m in produced for dep in m['basis']['dependencies'] if dep['role']=='lidar'}
    assert {1100*MS,1200*MS}<=scan_times


@pytest.mark.parametrize('kind',['super_lio','hdl'])
def test_a_missing_imu_sample_at_scan_time_still_yields_invalid(kind):
    # The wait above must not hide a real gap: once a newer IMU sample exists, the
    # scan-time sample is missing and the output stays invalid (incomplete_inputs).
    c=Clock();imu,_,_,imu_out=make('imu',c);lidar,_,_,lidar_out=make('rslidar',c);d,_,_,out=make(kind,c)
    d.cfg['period_ns']=10*MS
    if kind=='hdl':feed(d,'initialpose',reset())
    for i in range(13):
        c.now=(1000+i*10)*MS;t=truth(i+1,c.now)
        for x in (imu,lidar,d):feed(x,'plant_truth',t)
        n_imu,n_lidar=len(imu_out),len(lidar_out);imu.tick(c.now);lidar.tick(c.now)
        for p,w in lidar_out[n_lidar:]:
            if p=='pointcloud_execution':feed(d,'pointcloud_execution',w)
        for p,w in imu_out[n_imu:]:
            if p=='imu' and c.now!=1100*MS:feed(d,'imu',w)
        d.tick(c.now)
    produced=[m for m in messages(out,'odom' if kind=='super_lio' else 'pose') if m['basis']['reason']!='reset_pending']
    late=[m for m in produced if any(dep['role']=='lidar' and int(dep['source_timestamp']['value_ns'])==1100*MS for dep in m['basis']['dependencies'])]
    assert late and not late[0]['valid'] and late[0]['basis']['reason']=='incomplete_inputs'


def test_imu_double_emits_every_truth_sample_even_when_its_tick_is_late():
    # Orin P4A diagnostic 6: under load the IMU double's tick ran after two truth
    # samples had arrived and emitted only the newest. 4 of 799 truth times never
    # became IMU samples; one was a scan time, so LIO and HDL published invalid
    # outputs, trust dropped and the gate stopped the armed session.
    d,p,c,out=make('imu')
    feed(d,'plant_truth',truth(1,1000*MS));c.now=1001*MS;d.tick(c.now)
    for seq,at in ((2,1010),(3,1020)):feed(d,'plant_truth',truth(seq,at*MS))
    c.now=1021*MS;d.tick(c.now)  # late tick: two samples arrived since the last one
    stamps=[int(m['basis']['source_timestamp']['value_ns']) for m in messages(out,'imu')]
    assert stamps==[1000*MS,1010*MS,1020*MS]
    assert [m['basis']['seq'] for m in messages(out,'imu')]==['1','2','3']
    assert [m['seq'] for m in messages(out,'imu_execution')]==['1','2','3']
    feed(d,'plant_truth',truth(4,1030*MS));c.now=1031*MS;d.tick(c.now)
    assert [int(m['basis']['source_timestamp']['value_ns']) for m in messages(out,'imu')][-1]==1030*MS and len(messages(out,'imu'))==4


def test_imu_double_starts_at_the_newest_truth_without_a_startup_backlog():
    # Backlog delivery covers late ticks only: a real IMU does not deliver samples
    # from before it started streaming, and a startup burst would overrun the
    # frozen downstream queue sizes.
    d,p,c,out=make('imu')
    for seq,at in ((1,1000),(2,1010),(3,1020)):feed(d,'plant_truth',truth(seq,at*MS))
    d.used_truth=0;d.last_emit=None
    c.now=1021*MS;d.tick(c.now)
    assert [int(m['basis']['source_timestamp']['value_ns']) for m in messages(out,'imu')][:1]==[1020*MS] and len(messages(out,'imu'))==1
