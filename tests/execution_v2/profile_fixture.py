"""Explicit synthetic values for offline tests; not a hardware profile."""
from pathlib import Path
import yaml
import math
ROOT=Path(__file__).resolve().parents[2]
CAPS=['execution.feedback/2','execution.arm_ack/2','execution.command_fence/2','execution.mode/1']

def fixture(hunter_root):
    drivers={name:yaml.safe_load(path.read_text()) for name,path in {
        'chassis':Path(hunter_root)/'robots/_drivers/agilex_hunter_v2.yaml',
        'imu':ROOT/'robots/_drivers/wit_hwt9073.yaml','lidar':ROOT/'robots/_drivers/rslidar_helios16p.yaml'}.items()}
    modules=[yaml.safe_load((ROOT/'modules/_catalog'/path).read_text()) for path in ['spine/navcmd.yaml','spine/cmd_gate.yaml','lio3d_hdl.yaml','pure_pursuit.yaml','hybrid_astar.yaml']]
    profile,robot=synthetic_profile()
    return profile,robot,drivers,modules


def synthetic_profile():
    """(profile, robot) of fixture() without reading any file: the complete synthetic /2 schema the offline graphs
    (tests/runtime_v2/graph.py) start from, then overwrite with a robot's values."""
    # Synthetic geometry; the inner cap must fit the centre angle (inner(.4, L 1, T .5) = .4417 < .45).
    robot=dict(robot_id='r',chassis=dict(node_id='chassis',driver='agilex_hunter_v2'),kinematics=dict(type='ackermann',max_linear=.4,max_reverse=.2,max_angular=.16,wheelbase=1.,max_steering_angle=.4,min_turning_radius=1./math.tan(.4)))
    names=['navcmd','cmd_gate','chassis','imu','rslidar','super_lio','hdl','pose_fuser','loc_trust','loc_refine','pure_pursuit']
    aliases={n:[n] for n in names};aliases['chassis']+=['system','linear_motion']
    aliases['imu']+=['yaw_motion']
    templates={}
    for n in names:
        cfg=dict(source_id=n,config_revision='offline-test',frame='map',simulated=True)
        if n in ('imu','rslidar'):
            cfg.update(sample_delay_bound_ns='0',clock_step_bound_ns='1000',mapping=dict(input_domain='mono',offset_ns='0',uncertainty_ns='0',valid_lower_ns='0',valid_upper_ns=str(2**64-1),verified=False))
        elif n!='chassis':
            cfg.update(tick_timeout_ns='100000000',input_frames={'imu':'map','pointcloud_execution':'map','cloud':'map','odom':'map','correction':'map'},
                policy=dict(bindings={a:None for values in aliases.values() for a in values},roles={r:dict(max_age_ns='100000000',max_gap_ns='30000000') for r in ['imu','lidar','odom','correction','localization','cloud']}))
        templates[n]=dict(source_ids=aliases[n],config=cfg)
    sources={r:dict(source_id='imu' if r=='yaw_motion' else r,source_instance=None,max_age_ns='100000000',max_gap_ns='30000000',error_bound=0.) for r in ['system','linear_motion','yaw_motion']}
    gate=dict(binding=dict(robot_id='r',resource='base'),simulated=True,health_max_ttl_ns='300000000',lease_max_ttl_ns='100000000',command_max_age_ns='20000000',tick_timeout_ns='100000000',state_period_ns='20000000',margin_driver_gate_ns='5000000',margin_gate_relay_ns='5000000',margin_relay_provider_ns='5000000',max_records=128,max_linear=.4,max_reverse=.2,max_angular=.16,
        window=dict(simulated=True,feedback_source='chassis',window_ns='20000000',history_capacity=64,stop_linear=.01,stop_angular=.01,sources=sources),
        localization_source='loc_trust',localization_frame='map',source_policy=templates['cmd_gate']['config']['policy'])
    authority=dict(robot_id='r',resource='base',simulated=True,nonce_ttl_ns=500000000,command_max_age_ns=20000000,send_guard_ns=2000000,health_max_ttl_ns=300000000,feedback_max_age_ns=100000000,max_records=128,confirmation='simulated_test',min_battery_v=22.,max_v=.4,max_reverse=.2,max_angular=.16,wheelbase=1.,max_steering_angle=.4,track_width=.5,max_inner_steer=.45,sources={r:dict(source_id=sources[r]['source_id'],source_instance=None) for r in sources})
    driver=dict(authority=authority,feedback=dict(queue_capacity=128,source_id='chassis',sources={r:dict(max_age_ns=100000000,max_gap_ns=30000000,error_bound=0.) for r in sources}),clock=dict(latency_bound_ns=0,max_bracket_ns=1000,max_segments=128),imu=dict(frame='map',rotation=[[1,0,0],[0,1,0],[0,0,1]]),max_frames_per_tick=128,simulation_transport=dict(period_ns=10000000,battery_v=24.))
    navcmd=dict(port=0,token='offline-only',relay_timeout_ns=150000000,startup_timeout_ns=500000000,tick_timeout_ns=100000000,max_pending=16,max_operations=128,health_max_ttl_ns=300000000,max_goals=128,gate_state_timeout_ns=100000000)
    gateway=dict(robot_id='r',resource='base',simulation=True,definition_version='offline-v2',endpoint=dict(host='127.0.0.1',port=12001,timeout_s=.2,token_env='SDK_NAV_TEST_TOKEN'),versions=dict(schema='robot-exec/1',nav_api='nav-exec/2',nav='offline',core='offline',package='offline'),frames=['map'],limits=dict(linear_speed_m_s=.4,angular_speed_rad_s=.16),sources=dict(pose='pose_fuser',localization='loc_trust',chassis='chassis',clock='local_boot_monotonic'),max_state_age_ns=100000000,source_validation=dict(protocol='nav-source/1',policy=dict(pose=templates['pose_fuser']['config']['policy'],localization=templates['loc_trust']['config']['policy'])))
    profile=dict(protocol='nav-exec/2',robot_id='r',resource='base',simulation=True,goal_resume=dict(max_resumes=0),gate=gate,navcmd=navcmd,driver=driver,gateway=gateway,source_templates=templates,startup_timeout_ns='500000000',tick_ns=10000000,rearm_budgets_ns=dict(driver=50000000,gate=70000000,relay=90000000,provider=110000000),bindings=dict(backend='navcmd',gate='cmd_gate',driver='chassis',imu='imu',lidar='rslidar',tracker='pure_pursuit'))
    return profile,robot


def shared_lidar_imu_fixture(hunter_root,driver=None):
    """fixture() with one node producing both the cloud and the IMU (a Livox Mid-360: IMU built into the lidar).

    Node 'livox' replaces 'imu' and 'rslidar'; its sources are the lidar 'livox' (primary) and its IMU 'livox_imu',
    which carries the yaw_motion role. driver: the lidar driver description (default robots/_drivers/livox_mid360.yaml),
    used for both the lidar and the imu slot."""
    profile,robot,drivers,modules=fixture(hunter_root)
    templates=profile['source_templates']
    if driver is None:driver=yaml.safe_load((ROOT/'robots/_drivers/livox_mid360.yaml').read_text())
    drivers['imu']=drivers['lidar']=driver
    templates.pop('imu');lidar=templates.pop('rslidar')
    lidar['config'].update(source_id='livox',frame='livox_frame')        # the driver's own frame; it refuses others
    for consumer in ('super_lio','hdl'):templates[consumer]['config']['input_frames'].update(imu='livox_frame',pointcloud_execution='livox_frame')
    templates['livox']=dict(source_ids=['livox','livox_imu'],config=lidar['config'])
    for entry in templates.values():     # policies (shared with the gate and gateway) name every source
        bindings=entry['config'].get('policy',{}).get('bindings')
        if bindings is None:continue
        for gone in ('imu','yaw_motion','rslidar'):bindings.pop(gone)
        bindings.update(livox=None,livox_imu=None)
    profile['gate']['window']['sources']['yaw_motion']['source_id']='livox_imu'
    profile['driver']['authority']['sources']['yaw_motion']['source_id']='livox_imu'
    profile['driver']['imu']['frame']='livox_frame'      # the chassis driver decodes the IMU in its producer's frame
    profile['bindings'].update(imu='livox',lidar='livox')
    return profile,robot,drivers,modules
