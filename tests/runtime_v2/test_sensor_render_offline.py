"""P4B sensor rendering (design §19.5): Helios-16P scans and WIT IMU samples from plant truth; pure computation."""
import math
import struct
import time
import numpy as np
import pytest
from .env_paths import require
from .p99_budget import p99_budget_s
from .site_map import load_fixture,floor_attitude,prepare_site,site_map_missing
from .sensor_render import (columns,Pose3,pose3_from_truth,SurfaceModel,HeliosModel,render_scan,encode_xyzitrr,obstacle_scan,
                            imu_sample,make_context,RenderContext,native_missing)

FIX=load_fixture('p4b-v1')
HELIOS=HeliosModel(FIX['helios'])
LEVEL=(0.,0.,0.)
UP={'xyz':[0.,0.,1.],'rpy':[0.,0.,0.]}
QUIET=dict(gyro_rad_s=0.,accel_g=0.,range_m=0.)
IMU_MOUNT={'xyz':[0.51,0.,0.41],'rpy':[0.,0.,0.]}
G=9.80665
needs_native=pytest.mark.skipif(native_missing() is not None,reason=native_missing() or '')


def wall(x=3.,half=1.,height=2.,step=.02):
    ys,zs=np.meshgrid(np.arange(-half,half+1e-9,step),np.arange(0.,height+1e-9,step))
    return np.c_[np.full(ys.size,x),ys.ravel(),zs.ravel()]


def room(half=3.,height=2.,step=.02):
    a=np.arange(-half,half+1e-9,step);z=np.arange(0.,height+1e-9,step)
    A,Z=np.meshgrid(a,z);A=A.ravel();Z=Z.ravel()
    return np.vstack([np.c_[np.full(A.size,half),A,Z],np.c_[np.full(A.size,-half),A,Z],np.c_[A,np.full(A.size,half),Z],np.c_[A,np.full(A.size,-half),Z]])


def still(pose):return lambda t:pose


@needs_native
def test_rays_without_hit_emit_no_point():
    surface=SurfaceModel.from_points(wall())
    scan=render_scan(surface,HELIOS,UP,columns(still(Pose3(0.,0.,0.,0.,0.,0.))),0,np.random.default_rng(1),noise=QUIET,plane=LEVEL)
    assert len(scan.points)>0 and np.isfinite(scan.points).all()
    # every point lies on the wall in the world (sensor at (0, 0, 1), level): x == 3 within one voxel
    assert np.all(np.abs(scan.points[:,0]-3.)<=.06)


@needs_native
def test_point_times_follow_ts_first_point():
    surface=SurfaceModel.from_points(room())
    scan=render_scan(surface,HELIOS,UP,columns(still(Pose3(0.,0.,0.,0.,0.,0.))),5_000_000_000,np.random.default_rng(1),noise=QUIET,plane=LEVEL)
    t=scan.points[:,4];ring=scan.points[:,5]
    assert t.min()>=0 and t.max()<.1 and np.all(np.diff(t)>=0)
    assert set(np.unique(ring).astype(int))<=set(range(16)) and len(np.unique(ring))==16
    assert scan.first_ns==5_000_000_000+round(t.min()*1e9) and scan.last_ns==5_000_000_000+round(t.max()*1e9)


@needs_native
def test_columns_use_their_own_pose():
    surface=SurfaceModel.from_points(wall(half=2.))
    moving=lambda t:Pose3(1.*t*1e-9,0.,0.,0.,0.,0.)          # 1 m/s towards the wall at x = 3
    scan=render_scan(surface,HELIOS,UP,columns(moving),0,np.random.default_rng(1),noise=QUIET,plane=LEVEL)
    p=scan.points;flat=np.abs(np.degrees(np.arcsin(p[:,2]/np.linalg.norm(p[:,:3],axis=1))))<=1.01
    ahead=flat&(np.abs(p[:,1])<.02)
    first=p[ahead&(p[:,4]<.01)];last=p[ahead&(p[:,4]>.09)]
    assert len(first) and len(last)
    assert first[:,0].mean()-last[:,0].mean()==pytest.approx(.1,abs=.03)


def test_render_returns_none_without_a_column_pose():
    surface=SurfaceModel.from_points(wall())
    gap=lambda t:None if t>50_000_000 else Pose3(0.,0.,0.,0.,0.,0.)
    assert render_scan(surface,HELIOS,UP,columns(gap),0,np.random.default_rng(1),noise=QUIET,plane=LEVEL) is None


@needs_native
def test_xyzitrr_layout_matches_driver():
    surface=SurfaceModel.from_points(wall())
    scan=render_scan(surface,HELIOS,UP,columns(still(Pose3(0.,0.,0.,0.,0.,0.))),0,np.random.default_rng(1),noise=QUIET,plane=LEVEL)
    wire=encode_xyzitrr(scan,12.5,seq=7)
    assert wire[:4]==b'FLIO' and wire[4]==1 and wire[6]==1 and wire[7]==3 and wire[32]==3
    hsize,stride,seq,stamp,count,payload=struct.unpack_from('<HHIdII',wire,8)
    assert (hsize,stride,seq,stamp)==(40,24,7,12.5)
    assert count==len(scan.points) and payload==count*24==len(wire)-40
    x,y,z,i,t,ring,reserved=struct.unpack_from('<fffffHH',wire,40)
    assert (x,y,z,t,ring,reserved)==pytest.approx((*scan.points[0,:3],scan.points[0,4],scan.points[0,5],0),abs=1e-6)


def test_imu_at_rest_is_tilted_gravity_in_g():
    plane=tuple(FIX['map']['floor_plane']);rng=np.random.default_rng(3)
    truth=dict(pose=dict(x=1.,y=.2,yaw=.7),v=0.,yaw_rate=0.,accel=dict(linear_m_s2=0.,yaw_rad_s2=0.))
    roll,pitch=floor_attitude(plane,.7)
    cr,sr,cp,sp=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch)
    up_in_body=np.array([-sp,sr*cp,cr*cp])                      # R(roll, pitch)^T e_z
    samples=[imu_sample(truth,plane,IMU_MOUNT,rng,FIX['noise']) for _ in range(200)]
    acc=np.array([s['accel_g'] for s in samples]);gyr=np.array([s['gyro_rad_s'] for s in samples])
    assert np.abs(acc.mean(0)-up_in_body).max()<.001 and np.abs(np.linalg.norm(acc,axis=1)-1).max()<.01
    assert np.abs(gyr).max()<=4*FIX['noise']['gyro_rad_s'] and np.abs(gyr.mean(0)).max()<.0003
    assert acc[:,0].mean()>.01                                    # nose up the +x/+y slope at yaw .7: gravity reaction reads +x


def test_imu_motion_terms_and_lever_arm_in_g():
    truth=dict(pose=dict(x=0.,y=0.,yaw=0.),v=.1,yaw_rate=.1,accel=dict(linear_m_s2=.5,yaw_rad_s2=.2))
    s=imu_sample(truth,LEVEL,IMU_MOUNT,np.random.default_rng(0),QUIET)
    assert s['accel_g']==pytest.approx(((.5-.51*.1**2)/G,(.1*.1+.51*.2)/G,1.),abs=1e-12)
    assert s['gyro_rad_s']==pytest.approx((0.,0.,.1),abs=1e-12)


def test_imu_without_truth_accel_uses_zero_acceleration():
    truth=dict(pose=dict(x=0.,y=0.,yaw=0.),v=0.,yaw_rate=0.)
    assert imu_sample(truth,LEVEL,IMU_MOUNT,np.random.default_rng(0),QUIET)['accel_g']==pytest.approx((0.,0.,1.))


@needs_native
def test_obstacle_scan_has_no_floor_hits_on_slope():
    plane=tuple(FIX['map']['floor_plane'])
    a=np.arange(-6.,6.,.03);X,Y=np.meshgrid(a,a);floor=np.c_[X.ravel(),Y.ravel(),plane[0]*X.ravel()+plane[1]*Y.ravel()+plane[2]]
    bx,by=np.meshgrid(np.arange(1.9,2.1,.02),np.arange(-.1,.1,.02));bz=np.arange(0.,.3,.02)
    box=np.array([(x,y,plane[0]*x+plane[1]*y+plane[2]+z) for x,y in zip(bx.ravel(),by.ravel()) for z in bz])
    surface=SurfaceModel.from_points(np.vstack([floor,box]))
    lidar={'xyz':[0.,0.,.8],'rpy':[0.,0.,0.]}
    pose=pose3_from_truth(dict(pose=dict(x=0.,y=0.,yaw=0.)),plane)
    scan=render_scan(surface,HELIOS,lidar,columns(still(pose)),0,np.random.default_rng(1),noise=QUIET,plane=plane)
    assert (np.abs(scan.z_rel)<.06).sum()>1000                     # the floor is seen
    wire=obstacle_scan(scan,FIX['map']['obstacle_band'],0.)
    stamp,amin,inc,rmin,rmax,n=struct.unpack_from('<dffffI',wire,0);ranges=np.array(struct.unpack_from(f'<{n}f',wire,28))
    hit=np.isfinite(ranges)
    angles=amin+inc*np.arange(n)
    assert hit.any() and np.all(np.abs(angles[hit])<math.radians(6)) and np.all(np.abs(ranges[hit]-1.9)<.12)


@needs_native
def test_noise_reproducible_by_seed():
    surface=SurfaceModel.from_points(room())
    def wire(seed):
        scan=render_scan(surface,HELIOS,UP,columns(still(Pose3(0.,0.,0.,0.,0.,0.))),0,np.random.default_rng(seed),noise=FIX['noise'],plane=LEVEL)
        return encode_xyzitrr(scan,0.)
    assert wire(5)==wire(5) and wire(5)!=wire(6)
    truth=dict(pose=dict(x=0.,y=0.,yaw=0.),v=0.,yaw_rate=0.)
    imu=lambda seed:imu_sample(truth,LEVEL,IMU_MOUNT,np.random.default_rng(seed),FIX['noise'])
    assert imu(5)==imu(5) and imu(5)!=imu(6)


@pytest.fixture(scope='module')
def site_context(tmp_path_factory):
    import yaml
    if site_map_missing(FIX):pytest.skip(site_map_missing(FIX))
    robot=yaml.safe_load((require('DORA_HUNTER_ROOT')/'robots/agilex_hunter_se/robot.yaml').read_text())
    site=prepare_site(tmp_path_factory.mktemp('site'),FIX)
    return make_context(site,FIX,robot,seed=11)


def test_make_context_uses_site_and_robot_mounts(site_context):
    ctx=site_context
    assert isinstance(ctx,RenderContext) and ctx.lidar_mount['xyz']==[0.51,0.0,0.799] and ctx.imu_mount['xyz']==[0.51,0.0,0.41]
    assert ctx.plane==tuple(FIX['map']['floor_plane']) and ctx.seed==11


@pytest.fixture
def budgets(monkeypatch):
    """The budget unit tests below record into their own run summary, not this run's."""
    from . import p99_budget
    monkeypatch.setattr(p99_budget,'USED',{})
    return p99_budget


def test_the_p99_budget_is_the_design_30_ms_unless_the_run_sets_another(monkeypatch,capsys,budgets):
    monkeypatch.delenv('NAV_TEST_P99_BUDGET_MS',raising=False)
    assert p99_budget_s()==.030
    assert 'p99 budget 30 ms (the design budget)' in capsys.readouterr().out


def test_an_explicit_p99_budget_is_used_and_reported(monkeypatch,capsys,budgets):
    monkeypatch.setenv('NAV_TEST_P99_BUDGET_MS','35')
    with pytest.warns(UserWarning,match=r'^NAV_TEST_P99_BUDGET_MS=35: p99 budget 35 ms, not the design 30 ms$'):
        assert p99_budget_s()==pytest.approx(.035)
    assert 'p99 budget 35 ms (NAV_TEST_P99_BUDGET_MS)' in capsys.readouterr().out


@pytest.mark.parametrize('bad',['','30ms','0','-5','nan','inf'])
def test_a_p99_budget_that_is_not_a_positive_number_is_an_error(monkeypatch,bad,budgets):
    monkeypatch.setenv('NAV_TEST_P99_BUDGET_MS',bad)
    with pytest.raises(ValueError,match='NAV_TEST_P99_BUDGET_MS'):
        p99_budget_s()


def test_the_run_summary_names_each_p99_budget_used(monkeypatch,budgets):
    # conftest.py writes these lines at the end of every run, -q included, so a pass never hides its budget
    from . import conftest
    monkeypatch.delenv('NAV_TEST_P99_BUDGET_MS',raising=False)
    p99_budget_s()
    monkeypatch.setenv('NAV_TEST_P99_BUDGET_MS','35')
    with pytest.warns(UserWarning):p99_budget_s()
    lines=[]
    conftest.pytest_terminal_summary(type('Reporter',(),{'write_line':lambda self,line:lines.append(line)})())
    assert lines==['LiDAR tick p99 budget used: 30 ms (the design budget)',
                   'LiDAR tick p99 budget used: 35 ms (NAV_TEST_P99_BUDGET_MS, not the design 30 ms)']


def test_render_p99_within_30ms(site_context):          # 30 ms unless NAV_TEST_P99_BUDGET_MS says otherwise
    ctx=site_context;rng=np.random.default_rng(ctx.seed)
    pose=pose3_from_truth(dict(pose=dict(x=-.09,y=.21,yaw=math.radians(2.9))),ctx.plane)
    render_scan(ctx.surface,ctx.helios,ctx.lidar_mount,columns(still(pose)),0,rng,noise=ctx.noise,plane=ctx.plane)
    times=[]
    for k in range(50):
        start=time.perf_counter()
        scan=render_scan(ctx.surface,ctx.helios,ctx.lidar_mount,columns(still(pose)),k*100_000_000,rng,noise=ctx.noise,plane=ctx.plane)
        encode_xyzitrr(scan,k*.1);obstacle_scan(scan,FIX['map']['obstacle_band'],k*.1)
        times.append(time.perf_counter()-start)
    assert len(scan.points)>10000
    budget=p99_budget_s()
    assert sorted(times)[int(.99*len(times))-1]<=budget,(budget,sorted(times)[-5:])


@needs_native
def test_native_cast_matches_numpy_reference():
    a=np.arange(-3.,3.+1e-9,.02);X,Y=np.meshgrid(a,a);flat=np.c_[X.ravel(),Y.ravel()]
    closed=np.vstack([room(),wall(x=1.5,half=.4),np.c_[flat,np.zeros(len(flat))],np.c_[flat,np.full(len(flat),2.)]])
    surface=SurfaceModel.from_points(closed)
    rng=np.random.default_rng(2);n=20000
    origins=rng.uniform(-2.5,2.5,(n,3));origins[:,2]=rng.uniform(.2,1.8,n)
    origins[:50]=rng.uniform(-9,9,(50,3))                          # some start outside the grid
    d=rng.normal(size=(n,3));d/=np.linalg.norm(d,axis=1,keepdims=True);d[:10]=[1.,0.,0.]   # axis-aligned rays too
    ref=surface.cast_reference(origins,d,.4,20.);native=surface.cast(origins,d,.4,20.)
    assert np.isfinite(ref).sum()>n//2
    np.testing.assert_array_equal(native,ref)


def test_standin_scan_tick_with_sends_p99_within_30ms(site_context):     # likewise
    # C2: the whole LiDAR tick (column poses, render, encode, envelope, obstacle scan and the Arrow conversion of every
    # send) within the design's 30 ms, while the plant moves and turns.
    from . import source_values as v
    from .sensor_standin import SensorStandIn,to_arrow
    from .test_sensor_standin_offline import Participant
    MS=1_000_000;clock=[0];sent=[];ticks=[]
    template=dict(source_id='rslidar',config_revision='p4b-test',frame='rslidar',simulated=True,run_id='run',tick_timeout_ns=500*MS,
                  truth_gap_ns=100*MS,obstacle_band=FIX['map']['obstacle_band'],period_ns=100*MS)
    s=SensorStandIn('rslidar',template,Participant(),lambda:clock[0],lambda port,wire:sent.append(to_arrow(wire)),site_context)
    for k in range(400):
        t=1000*MS+k*10*MS;clock[0]=t;yaw=math.radians(2.9)+.2*k*.01
        s.on_event('plant_truth',v.encode(dict(schema='test.plant_truth/v1',run_id='run',boot_id='boot',seq=str(k+1),source_timestamp=v.timestamp(t,'boot'),
            simulated=True,valid=True,reason='simulated',pose=dict(x=-.09+.15*k*.01,y=.21,yaw=yaw),v=.15,yaw_rate=.2,accel=dict(linear_m_s2=0.,yaw_rad_s2=0.))))
        if k%2==0:
            before=len(sent);start=time.perf_counter();s.tick(t);took=time.perf_counter()-start
            if len(sent)>before:ticks.append(took)
    assert len(ticks)>=35 and len(sent)==3*len(ticks)
    ticks=sorted(ticks[1:]);budget=p99_budget_s()
    assert ticks[int(.99*len(ticks))-1]<=budget,(budget,ticks[-5:])
