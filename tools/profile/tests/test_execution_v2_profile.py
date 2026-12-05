import copy
import json
import sys
from pathlib import Path
import pytest
from profile_lib.render_configs import render_execution_configs
from profile_lib.schema import ProfileError
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'tests/execution_v2'))
from profile_fixture import fixture
HUNTER='/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1'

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
