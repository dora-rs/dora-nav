"""P4B LiDAR/IMU stand-ins (design §19.5): plant truth in, real driver formats out; no graph, sockets or devices."""
import json
import struct
import numpy as np
import pytest
from . import sensor_standin as standin_module
from . import source_values as v
from .sensor_render import SurfaceModel,HeliosModel,RenderContext,native_missing
from .sensor_standin import SensorStandIn
from .site_map import load_fixture
needs_native=pytest.mark.skipif(native_missing() is not None,reason=native_missing() or '')

MS=1_000_000
FIX=load_fixture('p4b-v1')
WIT_KEYS={'header','linear_acceleration','angular_velocity','basis','source_id','source_timestamp','valid','simulated'}


class Participant:
    ready=True;failed=False;boot_id='boot';instance='inst'
    roster={'imu':'inst','rslidar':'inst'}
    def tick(self,now):pass
    def abort(self):self.failed=True;self.ready=False
    def on_control(self,payload,now):return []


def room(half=3.,height=2.,step=.03):
    a=np.arange(-half,half+1e-9,step);z=np.arange(0.,height+1e-9,step);A,Z=np.meshgrid(a,z);A=A.ravel();Z=Z.ravel()
    X,Y=np.meshgrid(a,a);floor=np.c_[X.ravel(),Y.ravel(),np.zeros(X.size)]
    return np.vstack([np.c_[np.full(A.size,half),A,Z],np.c_[np.full(A.size,-half),A,Z],np.c_[A,np.full(A.size,half),Z],np.c_[A,np.full(A.size,-half),Z],floor])


CTX=RenderContext(SurfaceModel.from_points(room()),HeliosModel(FIX['helios']),(0.,0.,0.),{'xyz':[.51,0.,.799],'rpy':[0.,0.,3.141592653589793]},
                  {'xyz':[.51,0.,.41],'rpy':[0.,0.,0.]},dict(FIX['noise']),7)


def template(kind,**extra):
    t=dict(source_id=kind,config_revision='p4b-test',frame='rslidar' if kind=='rslidar' else 'imu',simulated=True,run_id='run',
           tick_timeout_ns=500*MS,truth_gap_ns=30*MS,obstacle_band=FIX['map']['obstacle_band'],period_ns=100*MS if kind=='rslidar' else 10*MS)
    t.update(extra);return t


def truth(seq,t_ns,x=0.,valid=True):
    return v.encode(dict(schema='test.plant_truth/v1',run_id='run',boot_id='boot',seq=str(seq),source_timestamp=v.timestamp(t_ns,'boot'),
                         simulated=True,valid=valid,reason='simulated',pose=dict(x=x,y=0.,yaw=0.),v=0.,yaw_rate=0.,accel=dict(linear_m_s2=0.,yaw_rad_s2=0.)))


def make(kind,**extra):
    out=[];clock=[0]
    s=SensorStandIn(kind,template(kind,**extra),Participant(),lambda:clock[0],lambda port,wire:out.append((port,wire)),CTX)
    return s,out,clock


def feed(s,clock,start_ns,end_ns,period=10*MS,seq0=1,skip=()):
    seq=seq0
    for t in range(start_ns,end_ns+1,period):
        if not any(a<=t<b for a,b in skip):clock[0]=t;s.on_event('plant_truth',truth(seq,t))
        seq+=1
    return seq


@needs_native
def test_render_only_on_lidar_period_tick(monkeypatch):
    calls=[]
    real=standin_module.render_scan
    monkeypatch.setattr(standin_module,'render_scan',lambda *a,**k:calls.append(1) or real(*a,**k))
    s,out,clock=make('rslidar')
    feed(s,clock,1000*MS,1050*MS)
    assert calls==[]                                       # plant_truth handling never renders
    clock[0]=1050*MS;s.tick(clock[0]);assert calls==[]       # the first scan [1000, 1100) is not complete yet
    feed(s,clock,1060*MS,1110*MS,seq0=7)
    assert calls==[]
    clock[0]=1110*MS;s.tick(clock[0]);assert len(calls)==1
    clock[0]=1115*MS;s.tick(clock[0]);assert len(calls)==1
    assert [p for p,_ in out]==['pointcloud','pointcloud_execution','scan']


@needs_native
def test_truth_gap_emits_invalid_not_extrapolated():
    s,out,clock=make('rslidar')
    feed(s,clock,1000*MS,1200*MS,skip=[(1040*MS,1080*MS)])   # truth missing inside the first scan
    clock[0]=1200*MS;s.tick(clock[0])
    first=[(p,w) for p,w in out][:1]
    assert first[0][0]=='pointcloud_execution'
    meta=json.loads(first[0][1][12:12+struct.unpack_from('<I',first[0][1],8)[0]])
    assert meta['basis']['valid'] is False and meta['raw_format']=='XYZITRR'
    raw=first[0][1][12+struct.unpack_from('<I',first[0][1],8)[0]:]
    assert struct.unpack_from('<I',raw,24)[0]==0               # no points were made up
    # the next scan [1100, 1200) has full truth and is valid again
    ports=[p for p,_ in out]
    assert ports==['pointcloud_execution','pointcloud','pointcloud_execution','scan']


@needs_native
def test_lidar_role_and_envelope():
    s,out,clock=make('rslidar')
    feed(s,clock,1000*MS,1110*MS);clock[0]=1110*MS;s.tick(clock[0])
    wires=dict(out);env=wires['pointcloud_execution'];n=struct.unpack_from('<I',env,8)[0]
    meta=json.loads(env[12:12+n]);raw=env[12+n:]
    assert raw==wires['pointcloud'] and raw[:4]==b'FLIO'
    assert (meta['raw_format'],meta['frame'])==('XYZITRR','rslidar')
    b=meta['basis'];dep=b['dependencies'][0]
    assert b['valid'] is True and dep['role']=='scan' and b['source_id']=='rslidar' and b['source_instance']=='inst'
    count=struct.unpack_from('<I',raw,24)[0];pts=np.frombuffer(raw[40:],dtype=[('f','<f4',5),('r','<u2'),('x','<u2')])
    assert count==len(pts)>1000
    stamp=struct.unpack_from('<d',raw,16)[0];assert stamp==pytest.approx(1.0)
    first=1000*MS+round(float(pts['f'][:,4].min())*1e9);last=1000*MS+round(float(pts['f'][:,4].max())*1e9)
    want=v.cover([v.timestamp(first,'boot'),v.timestamp(last,'boot')],'boot');got=b['source_timestamp']
    # the wire carries float32 relative times (~8 ns resolution at 0.1 s); the basis uses the exact column times
    assert got['clock_domain']=='boot' and all(abs(int(got[k])-int(want[k]))<=10 for k in ('value_ns','uncertainty_ns'))


def test_imu_execution_mirrors_imu_identity():
    s,out,clock=make('imu')
    feed(s,clock,1000*MS,1000*MS);clock[0]=1000*MS;s.tick(clock[0])
    feed(s,clock,1010*MS,1030*MS,seq0=2);clock[0]=1030*MS;s.tick(clock[0])
    imus=[json.loads(w) for p,w in out if p=='imu'];execs=[json.loads(w) for p,w in out if p=='imu_execution']
    assert len(imus)==len(execs)==4                            # newest at start, then every truth sample in order
    for imu,e in zip(imus,execs):
        assert set(imu)==WIT_KEYS
        assert (e['seq'],e['source_timestamp'],e['valid'])==(imu['basis']['seq'],imu['source_timestamp'],imu['valid'])
        assert imu['basis']['dependencies'][0]['role']=='imu' and e['angular_velocity_unit']=='rad/s'
        a=imu['linear_acceleration'];assert abs(a['z']-1.)<.01 and abs(a['x'])<.01   # at rest: 1 g up, units g
    assert [int(i['header']['seq']) for i in imus]==[1,2,3,4]


def imu_out(out):return [json.loads(w) for p,w in out if p=='imu']


def feed_at(s,clock,times,seq0=1,**kw):
    for k,t in enumerate(times):clock[0]=t;s.on_event('plant_truth',truth(seq0+k,t,**kw))
    return seq0+len(times)


def test_imu_is_a_regular_100hz_sensor_over_jittery_truth():
    # P4B cusp root cause (user decision 2026-12-05): plant truth runs at ~63 Hz with gaps up to 63 ms; one IMU sample
    # per truth sample left HDL predicting up to 48 ms without IMU. The WIT IMU is a regular 100 Hz sensor.
    s,out,clock=make('imu',truth_gap_ns=100*MS)
    feed_at(s,clock,[1000*MS]);s.tick(1000*MS)
    feed_at(s,clock,[1016*MS,1032*MS,1081*MS,1097*MS,1113*MS],seq0=2);s.tick(1113*MS)
    stamps=[int(i['source_timestamp']['value_ns']) for i in imu_out(out)]
    assert stamps==list(range(1000*MS,1111*MS,10*MS))           # every 10 ms of source time, none past the newest truth
    assert all(i['valid'] for i in imu_out(out)) and [int(i['header']['seq']) for i in imu_out(out)]==list(range(1,13))
    execs=[json.loads(w) for p,w in out if p=='imu_execution'];assert [e['seq'] for e in execs]==[i['basis']['seq'] for i in imu_out(out)]


def test_imu_sample_interpolates_truth_between_samples():
    s,out,clock=make('imu',truth_gap_ns=100*MS)
    for k,(t,w) in enumerate([(1000*MS,0.),(1040*MS,.4)]):
        clock[0]=t;s.on_event('plant_truth',v.encode(dict(schema='test.plant_truth/v1',run_id='run',boot_id='boot',seq=str(k+1),source_timestamp=v.timestamp(t,'boot'),
            simulated=True,valid=True,reason='simulated',pose=dict(x=0.,y=0.,yaw=0.),v=0.,yaw_rate=w,accel=dict(linear_m_s2=0.,yaw_rad_s2=0.))))
        s.tick(t)
    gz=[i['angular_velocity']['z'] for i in imu_out(out)]
    tol=5*FIX['noise']['gyro_rad_s']                              # level IMU mount: gyro z is the yaw rate plus noise
    assert gz==pytest.approx([0.,.1,.2,.3,.4],abs=tol)


def test_imu_never_bridges_a_truth_gap_and_keeps_no_backlog():
    s,out,clock=make('imu',truth_gap_ns=30*MS)
    feed_at(s,clock,[1000*MS]);s.tick(1000*MS)                     # no startup backlog: start at the first tick's truth
    seq=feed(s,clock,1010*MS,1100*MS,seq0=2);s.tick(1100*MS)
    feed(s,clock,1300*MS,1350*MS,seq0=seq);s.tick(1350*MS)        # 200 ms without truth (a paused plant)
    stamps=[int(i['source_timestamp']['value_ns']) for i in imu_out(out)]
    assert stamps==[*range(1000*MS,1101*MS,10*MS),*range(1300*MS,1351*MS,10*MS)]
    assert [int(i['header']['seq']) for i in imu_out(out)]==list(range(1,len(stamps)+1))


def test_imu_sample_is_invalid_when_a_bracketing_truth_is():
    s,out,clock=make('imu',truth_gap_ns=100*MS)
    feed_at(s,clock,[1000*MS]);s.tick(1000*MS)
    feed_at(s,clock,[1015*MS],seq0=2,valid=False);feed_at(s,clock,[1030*MS],seq0=3);s.tick(1030*MS)
    assert [(int(i['source_timestamp']['value_ns'])//MS,i['valid']) for i in imu_out(out)]==[(1000,True),(1010,False),(1020,False),(1030,True)]


@needs_native
def test_silent_trigger_stops_all_outputs_then_resumes(tmp_path):
    trigger=tmp_path/'silent'
    for kind in ('imu','rslidar'):
        s,out,clock=make(kind,silent_trigger=str(trigger))
        seq=feed(s,clock,1000*MS,1110*MS);clock[0]=1110*MS;s.tick(clock[0]);before=len(out);assert before
        trigger.write_text('1')
        seq=feed(s,clock,1120*MS,1320*MS,seq0=seq);clock[0]=1320*MS;s.tick(clock[0])
        assert len(out)==before
        trigger.unlink()
        feed(s,clock,1330*MS,1550*MS,seq0=seq);clock[0]=1550*MS;s.tick(clock[0])
        after=out[before:];assert after
        port='imu' if kind=='imu' else 'pointcloud_execution'
        seqs=[int(json.loads(w)['basis']['seq']) if kind=='imu' else int(json.loads(w[12:12+struct.unpack_from('<I',w,8)[0]])['basis']['seq']) for p,w in out if p==port]
        assert seqs==list(range(1,len(seqs)+1))                # one continuous sequence across the silence
        if kind=='imu':                                        # no backlog of the silent period
            stamps=[int(json.loads(w)['source_timestamp']['value_ns']) for p,w in after if p=='imu']
            assert min(stamps)>=1320*MS


@needs_native
def test_scan_silent_stops_only_scan(tmp_path):
    trigger=tmp_path/'scan_silent';trigger.write_text('1')
    s,out,clock=make('rslidar',scan_silent_trigger=str(trigger))
    feed(s,clock,1000*MS,1210*MS);clock[0]=1210*MS;s.tick(clock[0])
    ports=[p for p,_ in out]
    assert 'scan' not in ports and ports.count('pointcloud_execution')==2 and ports.count('pointcloud')==2


def test_trace_keeps_localization_reset_request_payload():
    from .source_double import trace_value
    request=dict(request_ref=dict(source_id='loc_refine',source_instance='i',seq='3'),base_reset_ref=dict(source_id='navcmd',seq='1'))
    assert trace_value('source_receive','navcmd','localization_reset_request',v.encode(request),1)['payload']==request


# ---- Final review fixes (P4B Task 10) ----
def make_recorded(kind,**extra):
    out=[];clock=[0];events=[]
    s=SensorStandIn(kind,template(kind,**extra),Participant(),lambda:clock[0],lambda port,wire:out.append((port,wire)),CTX,record=events.append)
    return s,out,clock,events


@needs_native
def test_scan_silent_records_intentional_drop(tmp_path):
    # C1: the P4A evaluator proves scan loss from intentional_scan_drop; the stand-in must record each drop it makes.
    from .evidence import normalized_event
    trigger=tmp_path/'scan_silent';trigger.write_text('1')
    s,out,clock,events=make_recorded('rslidar',scan_silent_trigger=str(trigger))
    feed(s,clock,1000*MS,1210*MS);clock[0]=1210*MS;s.tick(clock[0])
    drops=[e for e in events if e['kind']=='intentional_scan_drop']
    assert [p for p,_ in out].count('pointcloud_execution')==2 and len(drops)==2
    assert drops[0]==dict(kind='intentional_scan_drop',node='rslidar',port='scan',at_ns=1210*MS)
    assert list(normalized_event(drops[0],{}))==[drops[0]]


@needs_native
def test_truth_gap_is_recorded_with_its_size():
    # C3: a harness-made invalid frame is recorded with the truth gap that caused it.
    s,out,clock,events=make_recorded('rslidar')
    feed(s,clock,1000*MS,1200*MS,skip=[(1040*MS,1080*MS)]);clock[0]=1200*MS;s.tick(clock[0])
    gaps=[e for e in events if e['kind']=='standin_truth_gap']
    # P4B shakedown 5: the frame's stand-in instance, so a lost empty frame is matched to this instance only.
    assert gaps==[dict(kind='standin_truth_gap',node='rslidar',source_instance='inst',seq=1,scan_start_ns=1000*MS,max_gap_ns=50*MS,truth_gap_ns=30*MS,at_ns=1200*MS)]


@needs_native
def test_dispatch_does_output_work_only_on_tick(monkeypatch):
    # (d): plant_truth is only stored; rendering and IMU samples happen on Dora tick events (design §19.5).
    calls=[];real=standin_module.render_scan
    monkeypatch.setattr(standin_module,'render_scan',lambda *a,**k:calls.append(1) or real(*a,**k))
    for kind in ('rslidar','imu'):
        s,out,clock=make(kind);seq=1;before=len(calls)
        for t in range(1000*MS,1121*MS,10*MS):clock[0]=t;standin_module.dispatch(s,'plant_truth',truth(seq,t),t);seq+=1
        assert out==[] and len(calls)==before
        standin_module.dispatch(s,'tick',b'',1120*MS)
        assert out
    assert len(calls)==1


def test_wire_to_arrow_is_uint8_without_python_lists():
    import time
    pytest.importorskip('pyarrow')
    a=standin_module.to_arrow(b'\x01\x02\xff');assert a.to_pylist()==[1,2,255] and str(a.type)=='uint8'
    wire=bytes(700_000);start=time.perf_counter();standin_module.to_arrow(wire);assert time.perf_counter()-start<.005


def test_vectorized_poses_match_per_column_poses():
    s,out,clock=make('rslidar')
    for k in range(30):
        t=1000*MS+k*10*MS;clock[0]=t
        s.on_event('plant_truth',v.encode(dict(schema='test.plant_truth/v1',run_id='run',boot_id='boot',seq=str(k+1),source_timestamp=v.timestamp(t,'boot'),
            simulated=True,valid=True,reason='simulated',pose=dict(x=.15*k*.01,y=.01*k,yaw=3.1+.02*k),v=.15,yaw_rate=.2,accel=dict(linear_m_s2=0.,yaw_rad_s2=0.))))
    times=np.arange(1000*MS,1290*MS,1_234_567,dtype=np.int64)
    got=s.poses_at(times)
    want=np.array([[p.x,p.y,p.z,p.roll,p.pitch,p.yaw] for p in map(s.pose_at,map(int,times))])
    np.testing.assert_allclose(got,want,rtol=0,atol=1e-12)
    assert s.poses_at(np.array([999*MS],dtype=np.int64)) is None           # before the first truth: no extrapolation
