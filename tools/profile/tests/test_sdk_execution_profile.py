import copy
import importlib
import json
from pathlib import Path
import pytest
import yaml
from profile_lib.schema import ProfileError

REPO=Path(__file__).resolve().parents[3]
def profile():return yaml.safe_load((REPO/'tests/sdk_execution/profile.yaml').read_text())

def test_explicit_sdk_profile_disables_resume_and_preserves_limits():
    render=importlib.import_module('profile_lib.render_configs').render_execution_configs
    p=profile();configs=render(p)
    assert configs['goal_resume']['max_resumes']==0
    assert configs['cmd_gate']['execution']['lease_ns']=='100000000'
    assert configs['cmd_gate']['execution']['max_linear_m_s']==0.5
    assert configs['navcmd']['robot_id']==p['robot_id']
    assert configs['navcmd']['resource']=='base'

def test_sdk_profile_never_guesses_hardware_thresholds_or_enables_resume():
    render=importlib.import_module('profile_lib.render_configs').render_execution_configs
    p=profile();del p['gate']['stop_linear_m_s']
    with pytest.raises(ProfileError):render(p)
    p=profile();p['goal_resume']['max_resumes']=1
    with pytest.raises(ProfileError):render(p)

def test_execution_wiring_is_opt_in_and_still_passes_safety_rules():
    from test_wiring import _safety_nodes,ROLES,SAFE_PORTS
    from profile_lib import wiring
    original=_safety_nodes('ok');before=copy.deepcopy(original)
    enabled,ports=wiring.wire_execution_ports(original,ROLES,'drv',SAFE_PORTS)
    assert original==before
    assert enabled[1]['inputs']['execution_control']=='navcmd/execution_control'
    assert enabled[2]['inputs']['execution_reply']=='cmd_gate/execution_reply'
    wiring.check_safety(enabled,ROLES,'drv',ports)
    bad=_safety_nodes('module_feeds_chassis_cmd_vel')
    with pytest.raises(ProfileError):wiring.wire_execution_ports(bad,ROLES,'drv',SAFE_PORTS)
