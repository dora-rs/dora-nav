"""The Livox Mid-360 stand-in (source_double kind 'livox'): ONE node that is the lidar and its built-in IMU, as the
real Livox driver (modules/drivers/livox_driver) is for the Tracer Mini. The lidar is source 'livox', the IMU source
'livox_imu', both stamped in livox_frame, each with its own contiguous sequence. No graph, sockets or devices."""
from .source_double import SourceDouble
from . import source_values as values
from .test_sources_offline import MS,Clock,Participant,truth,feed,messages,reset

ROSTER=dict(livox='livox-i',livox_imu='livox-i',super_lio='super_lio-i',hdl='hdl-i',navcmd='nav-i')


def livox(clock):
    p=Participant();p.instance='livox-i';p.roster=ROSTER;out=[]
    template=dict(source_id='livox',imu_source_id='livox_imu',config_revision='tracer-mini-v1',frame='livox_frame',
                  simulated=True,run_id='test',tick_timeout_ns=500*MS,period_ns=100*MS)
    return SourceDouble('livox',template,p,clock,lambda port,wire:out.append((port,wire))),out


def estimator(kind,clock):
    p=Participant();p.instance=kind+'-i';p.roster=ROSTER;out=[]
    template=dict(source_id=kind,config_revision='tracer-mini-v1',frame='map',cloud_frame='livox_frame',simulated=True,
                  run_id='test',tick_timeout_ns=500*MS,period_ns={'super_lio':50,'hdl':200}[kind]*MS)
    return SourceDouble(kind,template,p,clock,lambda port,wire:out.append((port,wire))),out


def run(ms,consumers=()):
    """ms of 10 ms plant truth into one livox double; its imu / pointcloud_execution go on to the consumers."""
    c=Clock();d,out=livox(c);sent=0
    for i in range(ms//10+1):
        c.now=(1000+i*10)*MS;t=truth(i+1,c.now);feed(d,'plant_truth',t);d.tick(c.now)
        for port,wire in out[sent:]:
            for consumer,_ in consumers:
                if port in ('imu','pointcloud_execution'):feed(consumer,port,wire)
        sent=len(out)
        for consumer,_ in consumers:feed(consumer,'plant_truth',t);consumer.tick(c.now)
    return out


def clouds(out):return [values.unwrap_cloud(w)[0] for p,w in out if p=='pointcloud_execution']


def test_one_node_emits_the_lidar_and_its_imu():
    ports={p for p,_ in run(500)}
    assert {'imu','imu_execution','pointcloud','pointcloud_execution','scan'}<=ports


def test_the_imu_is_livox_imu_in_livox_frame_for_every_truth_sample():
    out=run(500);imu=messages(out,'imu');execution=messages(out,'imu_execution')
    assert len(imu)==len(execution)==51           # every 10 ms truth sample from 1000 to 1500 ms
    assert {m['basis']['source_id'] for m in imu}=={m['source_id'] for m in execution}=={'livox_imu'}
    assert {m['basis']['source_instance'] for m in imu}=={'livox-i'}
    assert {m['header']['frame_id'] for m in imu}=={m['frame'] for m in execution}=={'livox_frame'}
    assert [m['basis']['seq'] for m in imu]==[m['seq'] for m in execution]==[str(i) for i in range(1,52)]
    assert [int(m['basis']['source_timestamp']['value_ns']) for m in imu]==[(1000+10*i)*MS for i in range(51)]


def test_the_lidar_is_livox_at_its_own_period_with_its_own_sequence():
    out=run(500);meta=clouds(out)
    assert len(meta)==len([p for p,_ in out if p=='scan'])==len([p for p,_ in out if p=='pointcloud'])==6   # 10 Hz
    assert {m['frame'] for m in meta}=={'livox_frame'}
    assert {m['basis']['source_id'] for m in meta}=={'livox'} and [m['basis']['seq'] for m in meta]==[str(i) for i in range(1,7)]
    assert [int(m['basis']['source_timestamp']['value_ns']) for m in meta]==[(1000+100*i)*MS for i in range(6)]


def test_the_estimators_take_both_livox_streams():
    c=Clock();lio,lio_out=estimator('super_lio',c);hdl,hdl_out=estimator('hdl',c);feed(hdl,'initialpose',reset())
    run(600,[(lio,lio_out),(hdl,hdl_out)])
    odom=messages(lio_out,'odom');poses=[p for p in messages(hdl_out,'pose') if 'status' in p]
    assert odom and all(m['valid'] for m in odom)
    assert poses and all(p['basis']['valid'] for p in poses)
    deps={d['role']:d for d in odom[-1]['basis']['dependencies']}
    assert (deps['imu']['source_id'],deps['lidar']['source_id'])==('livox_imu','livox')


def test_an_estimator_still_refuses_a_cloud_in_another_frame():
    c=Clock();lio,lio_out=estimator('super_lio',c);lio.cfg.pop('cloud_frame')   # base_footprint, the P4A default
    run(300,[(lio,lio_out)])
    assert messages(lio_out,'odom')==[]
