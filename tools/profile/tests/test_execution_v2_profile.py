import copy
import json
import sys
from pathlib import Path
import pytest
from profile_lib.render_configs import render_execution_configs
from profile_lib.schema import ProfileError
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'tests/execution_v2'))
sys.path.insert(0,str(ROOT/'tests'))
from profile_fixture import fixture,shared_lidar_imu_fixture
from runtime_v2.env_paths import require
HUNTER=str(require('DORA_HUNTER_ROOT',module=True))

def render(p=None):
    original,robot,drivers,modules=fixture(HUNTER)
    return render_execution_configs(p or original,robot=robot,drivers=drivers,modules=modules)


def test_render_does_not_pin_process_uuid():
    out=render()
    assert out['manifest']['simulated'] is True
    assert 'boot_id' not in json.dumps(out['manifest'])
    assert out['cmd_gate']['execution']['binding']==dict(robot_id='r',resource='base')
    assert out['source_templates']['cmd_gate']['policy']['bindings']['imu'] is None
    assert out['gateway']['execution']['manifest_sha256']==out['manifest_sha256']
    assert out['driver']['execution']['authority']['confirmation']=='simulated_test'


@pytest.mark.parametrize('change',['legacy','missing_role','capability','uuid'])
def test_v2_rejects_legacy_driver_and_missing_source_role(change):
    p,r,d,m=fixture(HUNTER)
    if change=='legacy':d['chassis'].pop('execution',None)
    elif change=='missing_role':d['chassis'].setdefault('execution',{})['feedback_roles']=['system']
    elif change=='capability':d['chassis'].setdefault('execution',{})['capabilities']=[]
    else:p['source_templates']['cmd_gate']['config']['policy']['bindings']['imu']='fixed-process'
    with pytest.raises(ProfileError):render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('change',['bool','deadline','hardware','mode','tick'])
def test_mode_and_deadline_hierarchy(change):
    p,*_=fixture(HUNTER)
    if change=='bool':p['simulation']=1
    elif change=='deadline':p['rearm_budgets_ns']['driver']=80000000
    elif change=='hardware':p['simulation']=False
    elif change=='mode':p['gate']['simulated']=False
    else:p['tick_ns']=1000000000
    with pytest.raises(ProfileError):render(p)


@pytest.mark.parametrize('field',['max_linear','max_reverse','max_angular'])
def test_ackermann_limits_only_tighten(field):
    p,*_=fixture(HUNTER);p['gate'][field]=10.
    with pytest.raises(ProfileError):render(p)


def test_no_chassis_authority_bypass():
    from profile_lib.wiring import wire_execution_ports,Port
    out=render()
    nodes=[dict(id=n,inputs={},outputs=[]) for n in out['manifest']['nodes']]
    by={n['id']:n for n in nodes};by['cmd_gate']['inputs']['cmd_vel']='pure_pursuit/cmd_vel'
    by['chassis']['inputs']=dict(cmd_vel='cmd_gate/cmd_vel',arm='navcmd/arm',estop='navcmd/estop')
    roles={n:'localization' for n in by};roles.update(navcmd='spine.navcmd',cmd_gate='spine.gate',chassis='chassis',pure_pursuit='tracker',imu='sensor',rslidar='sensor')
    ports={'tracker.cmd_vel':Port('pure_pursuit/cmd_vel','cmd_vel/v1','pure_pursuit')}
    enabled,registered=wire_execution_ports(nodes,roles,'chassis',ports,execution=out)
    actual={n['id']:n for n in enabled}
    assert actual['chassis']['inputs']['feedback_imu']=='imu/imu_execution'
    assert actual['hdl']['inputs']['initialpose']=='navcmd/initialpose'
    assert actual['navcmd']['inputs']['localization_reset_request']=='loc_refine/initialpose'
    assert registered['chassis.state'].type=='chassis.execution_state/v2'
    bad=copy.deepcopy(nodes);bad[2]['inputs']['cmd_vel']='pure_pursuit/cmd_vel'
    with pytest.raises(ProfileError):wire_execution_ports(bad,roles,'chassis',ports,execution=out)


def hunter_fixture(normalized=True):
    import yaml
    from profile_lib.schema import load_robot
    path=Path(HUNTER)/'robots/agilex_hunter_se/robot.yaml'
    p,_,d,m=fixture(HUNTER)
    r=load_robot(path) if normalized else yaml.safe_load(path.read_text())
    r['robot_id']='r';r['chassis']['node_id']='chassis'
    k=r['kinematics'];angular=.14720142987523394
    p['gate'].update(max_linear=.3,max_reverse=.2,max_angular=angular)
    p['driver']['authority'].update(max_v=.3,max_reverse=.2,max_angular=angular,wheelbase=k['wheelbase'],max_steering_angle=k['max_steering_angle'],track_width=.52,max_inner_steer=.3)
    p['gateway']['limits'].update(linear_speed_m_s=.3,angular_speed_rad_s=angular)
    return p,r,d,m


def test_normalized_hunter_geometry():
    p,r,d,m=hunter_fixture()
    assert r['kinematics']['max_angular']==pytest.approx(.14720142987523394)
    out=render_execution_configs(p,robot=r,drivers=d,modules=m)
    assert out['cmd_gate']['execution']['max_angular']==pytest.approx(.14720142987523394)


def test_raw_hunter_geometry_requires_normalization():
    p,r,d,m=hunter_fixture(False)
    with pytest.raises(ProfileError,match='normalized robot kinematics'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


def test_explicit_angular_limit_cannot_exceed_geometry():
    p,r,d,m=hunter_fixture()
    r['kinematics']['max_angular']=.5
    p['gate']['max_angular']=.5;p['driver']['authority']['max_angular']=.5
    with pytest.raises(ProfileError,match='geometric angular envelope'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


def test_gate_state_publication_and_liveness_budget():
    p,r,d,m=fixture(HUNTER)
    p['gate']['state_period_ns']='20000000'
    p['navcmd']['gate_state_timeout_ns']=100000000
    out=render_execution_configs(p,robot=r,drivers=d,modules=m)
    assert out['cmd_gate']['execution']['state_period_ns']=='20000000'
    assert out['navcmd']['gate_state_timeout_ns']==100000000


@pytest.mark.parametrize('period,timeout',[('0',100000000),('20000000',0),('100000000',100000000),('100000001',100000000)])
def test_gate_state_timeout_requires_multiple_publication_opportunities(period,timeout):
    p,r,d,m=fixture(HUNTER)
    p['gate']['state_period_ns']=period;p['navcmd']['gate_state_timeout_ns']=timeout
    with pytest.raises(ProfileError):render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('guard',['missing',0,-1,20000000,True,'2000000',2.5])
def test_driver_send_guard_is_explicit_and_shorter_than_command_age(guard):
    # Orin P4A diagnostic 3: the guard closes the driver's check-to-write gap.
    p,r,d,m=fixture(HUNTER)
    assert render(p)['driver']['execution']['authority']['send_guard_ns']==2000000
    if guard=='missing':p['driver']['authority'].pop('send_guard_ns')
    else:p['driver']['authority']['send_guard_ns']=guard
    with pytest.raises(ProfileError):render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('robot_centre,driver_centre',[(.2636,.2636),(.2636,.26359)])
def test_centre_steering_over_the_driver_inner_cap_is_refused(robot_centre,driver_centre):
    # Orin P4A shakedown curve/cusp: the controller saturates at the robot's centre angle;
    # 0.2636 is an inner wheel angle of 0.3000092 > the /2 driver's 0.30 cap, which disarms.
    p,r,d,m=hunter_fixture()
    r['kinematics']['max_steering_angle']=robot_centre
    p['driver']['authority']['max_steering_angle']=driver_centre
    with pytest.raises(ProfileError,match='inner'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


# P4B (design §19.3): source-mode HDL proves its scan offset only when scan_matching.time_offset is 0
# (hdl_localization_dora_node: offset_proven = scan_time_offset_ == 0.0), so the /2 derive patches it.
def base_render_files():
    import os
    from profile_lib.render_configs import render_configs
    from profile_lib.schema import load_robot,load_site
    repo=str(ROOT)
    rig=load_robot(os.path.join(repo,'robots','sensor_rig_helios_wit','robot.yaml'))
    site=load_site(os.path.join(repo,'sites','garage_20261121','site.yaml'))
    return render_configs(rig,site,{},repo)


def test_source_mode_hdl_time_offset_is_zero():
    from profile_lib.execution_v2 import apply_overlay_files
    base=base_render_files()
    files=apply_overlay_files(base,render()['module_configs'])
    sm=files['hdl.json']['scan_matching']
    assert sm['time_offset']==0.0
    assert sm['input_format']==base['hdl.json']['scan_matching']['input_format']
    assert {k:v for k,v in sm.items() if k!='time_offset'}=={k:v for k,v in base['hdl.json']['scan_matching'].items() if k!='time_offset'}


def test_module_patches_are_not_whole_overlay_files():
    # graph.py (P4A) writes every overlay file it does not already have; a partial hdl.json must not reach it
    assert 'hdl.json' not in render()['files']


def test_legacy_hdl_render_keeps_time_offset():
    assert base_render_files()['hdl.json']['scan_matching']['time_offset']==0.05


def test_apply_overlay_files_deep_merges_without_mutation():
    from profile_lib.execution_v2 import apply_overlay_files
    base={'a.json':{'x':{'k':1,'m':2}}}
    out=apply_overlay_files(base,{'a.json':{'x':{'k':3}},'b.json':{'y':1}})
    assert out=={'a.json':{'x':{'k':3,'m':2}},'b.json':{'y':1}} and base['a.json']['x']['k']==1


# --- T1 (Tracer Mini plan): a differential robot has no Ackermann geometry; an Ackermann one still needs all of it ---

ACKERMANN_KEYS=('wheelbase','max_steering_angle','track_width','max_inner_steer')
LIMIT_KEYS=('max_v','max_reverse','max_angular','min_battery_v')


def differential_fixture():
    p,r,d,m=fixture(HUNTER)
    k=r['kinematics']        # as schema.load_robot normalises a differential robot: no turning radius
    r['kinematics']=dict(type='differential',max_linear=k['max_linear'],max_reverse=k['max_reverse'],max_angular=k['max_angular'],min_turning_radius=None)
    for key in ACKERMANN_KEYS:p['driver']['authority'].pop(key)
    return p,r,d,m


def test_differential_profile_renders():
    p,r,d,m=differential_fixture()
    out=render_execution_configs(p,robot=r,drivers=d,modules=m)
    authority=out['driver']['execution']['authority']
    assert not set(ACKERMANN_KEYS)&set(authority)
    assert {k:authority[k] for k in LIMIT_KEYS}==dict(max_v=.4,max_reverse=.2,max_angular=.16,min_battery_v=22.)
    assert out['gateway']['limits']['angular_speed_rad_s']<=authority['max_angular']


@pytest.mark.parametrize('key',ACKERMANN_KEYS)
def test_differential_rejects_ackermann_keys(key):
    p,r,d,m=differential_fixture()
    p['driver']['authority'][key]=fixture(HUNTER)[0]['driver']['authority'][key]
    with pytest.raises(ProfileError,match='^execution /2: Ackermann geometry on a differential robot$'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('key',LIMIT_KEYS)
def test_differential_requires_the_driver_limits(key):
    p,r,d,m=differential_fixture();p['driver']['authority'].pop(key)
    with pytest.raises(ProfileError,match='^execution /2: driver limit required: '+key+'$'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


def test_differential_accepts_zero_reverse():
    # A differential base that never reverses (Tracer Mini: no kinematics.max_reverse, normalised to 0): the driver
    # and gate may only tighten it, so both are 0. A reverse command then scales to a stop at the gate.
    p,r,d,m=differential_fixture()
    r['kinematics']['max_reverse']=0.;p['driver']['authority']['max_reverse']=0.;p['gate']['max_reverse']=0.
    out=render_execution_configs(p,robot=r,drivers=d,modules=m)
    assert out['driver']['execution']['authority']['max_reverse']==0.


def test_ackermann_reverse_limit_stays_positive():
    p,r,d,m=fixture(HUNTER);p['driver']['authority']['max_reverse']=0.;p['gate']['max_reverse']=0.
    with pytest.raises(ProfileError,match='positive driver geometry/limit'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('key',[k for k in LIMIT_KEYS if k!='max_reverse'])
def test_differential_driver_limits_are_positive(key):
    p,r,d,m=differential_fixture();p['driver']['authority'][key]=0.
    with pytest.raises(ProfileError,match='positive driver geometry/limit'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


def test_differential_driver_limits_only_tighten():
    p,r,d,m=differential_fixture();p['driver']['authority']['max_angular']=1.
    with pytest.raises(ProfileError,match='driver/gate limits must only tighten'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('key',ACKERMANN_KEYS)
def test_ackermann_still_requires_geometry(key):
    p,r,d,m=fixture(HUNTER);p['driver']['authority'].pop(key)
    with pytest.raises(ProfileError,match='^execution /2: Ackermann geometry required: '+key+'$'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


def test_an_unknown_kinematics_type_is_refused():
    p,r,d,m=differential_fixture();r['kinematics']['type']='omni'
    with pytest.raises(ProfileError,match='^execution /2: kinematics type$'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


# --- T2 (Tracer Mini plan): one Livox Mid-360 node is both the lidar and the IMU source; Hunter's two nodes unchanged ---

LIVOX_EXECUTION=dict(protocol='nav-source/1',inputs=dict(source_control='source.binding/v1'),
    outputs=dict(source_reply='source.binding/v1',pointcloud_execution='cloud.execution/v1',imu_execution='sensor.execution_imu/v1'))


def test_livox_mid360_declares_both_execution_outputs():
    import yaml
    from profile_lib.execution_v2 import declaration
    driver=yaml.safe_load((ROOT/'robots/_drivers/livox_mid360.yaml').read_text())
    assert declaration(driver['execution'])==LIVOX_EXECUTION
    assert driver['node']['outputs']==['pointcloud','imu']      # the legacy node block is unchanged


def wire(out):
    from profile_lib.wiring import wire_execution_ports,Port
    nodes=[dict(id=n,inputs={},outputs=[]) for n in out['manifest']['nodes']]
    by={n['id']:n for n in nodes};by['cmd_gate']['inputs']['cmd_vel']='pure_pursuit/cmd_vel'
    by['chassis']['inputs']=dict(cmd_vel='cmd_gate/cmd_vel',arm='navcmd/arm',estop='navcmd/estop')
    roles={n:'localization' for n in by};roles.update(navcmd='spine.navcmd',cmd_gate='spine.gate',chassis='chassis',pure_pursuit='tracker',livox='sensor')
    ports={'tracker.cmd_vel':Port('pure_pursuit/cmd_vel','cmd_vel/v1','pure_pursuit')}
    enabled,_=wire_execution_ports(nodes,roles,'chassis',ports,execution=out)
    return {n['id']:n for n in enabled}


def test_shared_lidar_imu_node_renders_once():
    p,r,d,m=shared_lidar_imu_fixture(HUNTER)
    out=render_execution_configs(p,robot=r,drivers=d,modules=m)
    nodes=out['manifest']['nodes']
    assert 'imu' not in nodes and 'rslidar' not in nodes
    assert nodes['livox']['source_ids']==['livox','livox_imu']
    assert [e['target'] for e in out['manifest']['edges']].count('livox/source_control')==1
    assert [e['source'] for e in out['manifest']['edges']].count('livox/source_reply')==1
    assert out['files']['source.livox.json']['source_id']=='livox'
    assert out['cmd_gate']['execution']['window']['sources']['yaw_motion']['source_id']=='livox_imu'
    actual=wire(out)
    assert {'pointcloud_execution','imu_execution','source_reply'}<=set(actual['livox']['outputs'])
    assert actual['livox']['inputs']['source_control']=='navcmd/source_control'
    assert actual['chassis']['inputs']['feedback_imu']=='livox/imu_execution'
    for node in ('super_lio','hdl'):
        assert actual[node]['inputs']['pointcloud_execution']=='livox/pointcloud_execution'
        assert actual[node]['inputs']['imu']=='livox/imu'


def shared(change):
    p,r,d,m=shared_lidar_imu_fixture(HUNTER)
    change(p,d)
    return lambda:render_execution_configs(p,robot=r,drivers=d,modules=m)


def livox_beside_a_separate_imu(source_ids):
    """fixture() with the Livox driver on the lidar slot, its own IMU unused: the IMU slot keeps the separate WIT."""
    import yaml
    p,r,d,m=fixture(HUNTER)
    d['lidar']=yaml.safe_load((ROOT/'robots/_drivers/livox_mid360.yaml').read_text())
    p['source_templates']['rslidar']['source_ids']=source_ids
    for entry in p['source_templates'].values():
        bindings=entry['config'].get('policy',{}).get('bindings')
        if bindings is not None:bindings.update({source:None for source in source_ids[1:]})
    return lambda:render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('source_ids',[['rslidar'],['rslidar','rslidar_imu']])
def test_a_lidar_with_a_built_in_imu_is_not_bound_beside_a_separate_imu(source_ids):
    # livox_driver always sends its IMU (as the node's second source); nothing would consume it
    with pytest.raises(ProfileError,match='bound as both the lidar and the IMU'):livox_beside_a_separate_imu(source_ids)()


def test_a_lidar_with_a_built_in_imu_is_not_bound_as_the_imu_alone():
    import yaml
    p,r,d,m=fixture(HUNTER)        # it would stamp its cloud with the IMU node's first source ID
    d['imu']=yaml.safe_load((ROOT/'robots/_drivers/livox_mid360.yaml').read_text())
    with pytest.raises(ProfileError,match='bound as both the lidar and the IMU'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


def test_shared_node_keeps_the_driver_frame():
    p,r,d,m=shared_lidar_imu_fixture(HUNTER)
    out=render_execution_configs(p,robot=r,drivers=d,modules=m)
    assert out['manifest']['nodes']['livox']['frame']=='livox_frame'      # livox_driver refuses any other


def test_driver_imu_frame_is_its_producer_frame():
    # the chassis driver refuses IMU samples in another frame: yaw_motion would never be valid, nor the robot armed
    def change(p,d):p['driver']['imu']['frame']='map'
    with pytest.raises(ProfileError,match='driver IMU frame'):shared(change)()


@pytest.mark.parametrize('imu',['other_frame','missing','not_a_dict'])
def test_driver_imu_is_required_in_its_producer_frame(imu):
    p,r,d,m=fixture(HUNTER)        # a separate IMU node (WIT), frame map
    if imu=='other_frame':p['driver']['imu']['frame']='imu_link'
    elif imu=='missing':p['driver'].pop('imu')
    else:p['driver']['imu']='map'
    with pytest.raises(ProfileError,match='driver IMU frame'):render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('consumer',['super_lio','hdl'])
@pytest.mark.parametrize('port',['imu','pointcloud_execution'])
def test_consumer_input_frames_match_their_producers(consumer,port):
    def change(p,d):p['source_templates'][consumer]['config']['input_frames'][port]='map'
    with pytest.raises(ProfileError,match='input frame'):shared(change)()


def test_shared_node_without_imu_execution_is_refused():
    def change(p,d):
        lidar=copy.deepcopy(d['lidar']);lidar['execution']['outputs'].pop('imu_execution')
        d['imu']=d['lidar']=lidar
    with pytest.raises(ProfileError,match='IMU producer'):shared(change)()


def test_shared_node_without_cloud_execution_is_refused():
    def change(p,d):
        lidar=copy.deepcopy(d['lidar']);lidar['execution']['outputs'].pop('pointcloud_execution')
        d['imu']=d['lidar']=lidar
    with pytest.raises(ProfileError,match='atomic cloud producer'):shared(change)()


def test_shared_node_has_one_driver():
    def change(p,d):d['imu']=copy.deepcopy(d['lidar']);d['imu']['name']='another'
    with pytest.raises(ProfileError,match='^execution /2: one driver produces both the lidar and the IMU$'):shared(change)()


def test_shared_node_driver_may_be_given_once():
    p,r,d,m=shared_lidar_imu_fixture(HUNTER);d.pop('imu')
    assert render_execution_configs(p,robot=r,drivers=d,modules=m)['manifest']['nodes']['livox']['source_ids']==['livox','livox_imu']


def test_separate_imu_driver_is_still_required():
    p,r,d,m=fixture(HUNTER);d.pop('imu')
    with pytest.raises(ProfileError,match='selected driver declarations required'):render_execution_configs(p,robot=r,drivers=d,modules=m)


@pytest.mark.parametrize('ids',[['livox'],['livox','livox_imu','livox_extra']])
def test_shared_node_lists_exactly_its_lidar_then_its_imu(ids):
    def change(p,d):
        p['source_templates']['livox']['source_ids']=ids
        for extra in set(ids)-{'livox','livox_imu'}:
            for entry in p['source_templates'].values():
                if 'policy' in entry['config']:entry['config']['policy']['bindings'][extra]=None
    with pytest.raises(ProfileError,match='^execution /2: a lidar with a built-in IMU lists its lidar source, then its IMU source$'):shared(change)()


def test_shared_node_yaw_motion_is_its_imu_not_its_lidar():
    def change(p,d):
        p['gate']['window']['sources']['yaw_motion']['source_id']='livox'
        p['driver']['authority']['sources']['yaw_motion']['source_id']='livox'
    with pytest.raises(ProfileError,match='wrong measured feedback producer'):shared(change)()


def test_hunter_two_node_render_is_unchanged():
    # digests of the 4e7e875b render: T2 leaves the separate rslidar + wit nodes byte for byte as they were
    import hashlib
    out=render()
    assert out['manifest_sha256']=='2c374cf6f4295fd96222d2e61a4170be6ceb97fbc5986e6ad36f2cc4221f1a5c'
    assert hashlib.sha256(json.dumps(out,sort_keys=True,separators=(',',':')).encode()).hexdigest()==\
        '4675cf8c00791800cb37723a2763e574261d6996897cbbbcf5fc1147de1fcbbf'


# --- the gate's stop window reads the driver's feedback roles (EPYC #117 follow-up (a), O8) ---------------------------
# A profile states each role's freshness twice: for the driver (driver.feedback.sources) and for the gate's post-stop
# window (gate.window.sources). A /2 profile that changes one and forgets the other (5 Hz system feedback needs a
# max_gap over 200 ms) must be refused, not render a gate that never sees a stop or trusts stale evidence.
ROLE_KEYS=('max_age_ns','max_gap_ns','error_bound')

@pytest.mark.parametrize('role',['system','linear_motion','yaw_motion'])
@pytest.mark.parametrize('key',ROLE_KEYS)
@pytest.mark.parametrize('side',['gate','driver'])
def test_gate_window_thresholds_are_the_driver_feedback_thresholds(role,key,side):
    p,r,d,m=fixture(HUNTER)
    rules=p['gate']['window']['sources'][role] if side=='gate' else p['driver']['feedback']['sources'][role]
    rules[key]=(str(int(rules[key])+1) if isinstance(rules[key],str) else rules[key]+1) if key!='error_bound' else .001
    with pytest.raises(ProfileError,match='gate window '+role+' '+key+' is not the driver feedback '+key):
        render_execution_configs(p,robot=r,drivers=d,modules=m)


def test_gate_window_and_driver_feedback_change_together():
    p,r,d,m=fixture(HUNTER)
    p['gate']['window']['sources']['system'].update(max_age_ns='500000000',max_gap_ns='300000000')   # 5 Hz system
    p['driver']['feedback']['sources']['system'].update(max_age_ns=500000000,max_gap_ns=300000000)
    out=render_execution_configs(p,robot=r,drivers=d,modules=m)
    assert out['gateway']['execution']['window']['sources']['system']['max_gap_ns']==300000000


def test_driver_feedback_names_every_role():
    p,r,d,m=fixture(HUNTER)
    p['driver']['feedback']['sources'].pop('yaw_motion')
    with pytest.raises(ProfileError,match='all measured roles required'):
        render_execution_configs(p,robot=r,drivers=d,modules=m)
