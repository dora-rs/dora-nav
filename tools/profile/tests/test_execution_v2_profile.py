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
