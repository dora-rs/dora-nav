"""graph.py for a package robot other than the Hunter: agilex_tracer_mini (differential, never reverses, one Livox
Mid-360 node is the lidar and its IMU), from the package DORA_TRACER_ROOT (default: the in-tree stand-in, which has
the robot and driver descriptions but no chassis node; the graph prepares and validates, nothing runs)."""
import json
import re
import shlex
from pathlib import Path
import pytest
import yaml
from . import env_paths
from .graph import HUNTER_SE,TRACER_MINI,prepare_graph,validate_graph,qualify_routes

env_paths.require('DORA_HUNTER_ROOT',module=True)     # the source doubles' nav-source/1 participant
env_paths.require('DORA_NODE_PYTHON',module=True)
PATHS=dict(env_paths.graph_paths(),tracer_root=env_paths.tracer_root());N=PATHS['nav_root'];T=PATHS['tracer_root']
FIXTURE=json.loads((N/'tests/runtime_v2/fixtures/tracer-mini-v1.json').read_text())
README=(N/'tests/runtime_v2/README.md').read_text()
MS=1_000_000


def scenario(case='straight'):
    return dict(run_id='offline-tracer',case=case,ports=dict(execution=22201,operator=22202,websocket=22203),token='private-fixture-only')


@pytest.fixture
def graph(tmp_path):return prepare_graph(tmp_path/'graph',PATHS,scenario(),robot=TRACER_MINI)

def nodes(g):return {n['id']:n for n in yaml.safe_load(g.yaml.read_text())['nodes']}
def gen(g,name):return json.loads((g.yaml.parent/'gen'/name).read_text())
def source(node,port):return node['inputs'][port]['source']


def test_one_livox_node_is_the_lidar_and_its_imu(graph):
    n=nodes(graph)
    assert set(n)=={'livox','super_lio','hdl','loc_refine','pose_fuser','loc_trust','pure_pursuit','astar_planner','cmd_gate',
                    'goal_resume','navcmd','chassis'}
    assert {'pointcloud','pointcloud_execution','imu','imu_execution','scan'}<=set(n['livox']['outputs'])
    assert '--kind livox ' in n['livox']['args']
    for estimator in ('super_lio','hdl'):
        assert (source(n[estimator],'imu'),source(n[estimator],'pointcloud_execution'))==('livox/imu','livox/pointcloud_execution')
    assert source(n['chassis'],'feedback_imu')=='livox/imu_execution'
    assert source(n['pure_pursuit'],'scan')==source(n['astar_planner'],'scan')=='livox/scan'
    assert set(graph.manifest['doubles'])=={'livox','super_lio','hdl','loc_refine','chassis.transport'}
    entry=graph.overlay['manifest']['nodes']['livox']
    assert (entry['source_ids'],entry['frame'])==(['livox','livox_imu'],'livox_frame')
    double=gen(graph,'double.livox.json')['double']
    assert (double['source_id'],double['imu_source_id'],double['frame'],double['period_ns'])==('livox','livox_imu','livox_frame',100*MS)
    for estimator in ('super_lio','hdl'):assert gen(graph,'double.'+estimator+'.json')['double']['cloud_frame']=='livox_frame'


def test_the_imu_carries_yaw_motion_in_livox_frame(graph):
    p=graph.overlay;execution=p['driver']['execution']
    assert p['files']['cmd_gate.json']['execution']['window']['sources']['yaw_motion']['source_id']=='livox_imu'
    assert execution['authority']['sources']['yaw_motion']['source_id']=='livox_imu'
    assert execution['imu']['frame']=='livox_frame'


@pytest.mark.parametrize('case',['reverse','cusp'])
def test_a_robot_that_never_reverses_has_no_reversing_route(tmp_path,case):
    with pytest.raises(ValueError,match='never reverses'):prepare_graph(tmp_path/'graph',PATHS,scenario(case),robot=TRACER_MINI)


def test_no_reverse_anywhere(graph):
    assert set(graph.config['routes'])=={'straight','curve','final_heading'}
    assert gen(graph,'cmd_gate.json')['min_vx']==0 and not str(gen(graph,'cmd_gate.json')['min_vx']).startswith('-')
    assert graph.overlay['driver']['execution']['authority']['max_reverse']==graph.overlay['files']['cmd_gate.json']['execution']['max_reverse']==0


def test_the_chassis_is_the_package_node_on_a_differential_plant(graph):
    n=nodes(graph)['chassis'];g=graph.yaml.parent/'gen'
    assert n['path']==str(PATHS['node_python'])
    assert n['args']=='-m tests.runtime_v2.node --config '+shlex.quote(str(g/'chassis-wrapper.json'))+' --faults '+shlex.quote(str(g/'chassis-faults.json'))
    assert n['env']['PYTHONPATH']==str(T) and source(n,'tick')=='dora/timer/millis/10' and 'plant_truth' in n['outputs']
    wrapper=gen(graph,'chassis-wrapper.json');plant=wrapper['plant']
    assert set(wrapper)=={'execution','plant','trace_path','fault_trigger','trace_limit_bytes'}
    assert wrapper['execution']==graph.overlay['driver']['execution'] and gen(graph,'chassis-faults.json')=={}
    assert set(plant)=={'run_id','simulated','kinematics','pose','battery_v','system_period_ns','linear_period_ns','truth_period_ns',
                        'tick_timeout_ns','substep_ns','realtime_offset_ns'}
    assert plant['kinematics']=='differential' and plant['simulated'] is True
    assert (plant['system_period_ns'],plant['linear_period_ns'],plant['truth_period_ns'])==(200*MS,20*MS,10*MS)
    assert not {'wheelbase','track_width','max_steering_angle','max_inner_steer'}&set(wrapper['execution']['authority'])


def test_final_heading_disturbs_the_differential_plant_too(tmp_path):
    g=prepare_graph(tmp_path/'graph',PATHS,scenario('final_heading'),robot=TRACER_MINI)
    plant=gen(g,'chassis-wrapper.json')['plant']
    assert plant['heading_disturbance']==dict(goal=FIXTURE['routes']['final_heading'][:2],within_m=.1,yaw_delta=.04)
    assert gen(g,'pure_pursuit.json')['yaw_goal_tolerance']==FIXTURE['controller']['final_heading_yaw_tolerance']


def test_the_planner_is_the_grid_astar_of_a_differential_robot(graph):
    n=nodes(graph)['astar_planner'];g=graph.yaml.parent/'gen'
    assert n['path']==str(N/'build-execution-v2/astar/astar_planner_dora_node') and n['args']==str(g/'astar_planner.json')
    assert gen(graph,'astar_planner.json')['map_yaml']==str(g/'map.yaml') and not (g/'hybrid_astar.json').exists()
    assert 'NAV_RUNTIME_PATH_FAULT_CONFIG' not in n['env']       # the hybrid planner's test hook
    controller=gen(graph,'pure_pursuit.json')
    assert 'replan_at_cusp' not in controller and 'final_heading_replans' not in controller


def test_the_feedback_limits_are_the_tracer_rates(graph):
    window=graph.overlay['files']['cmd_gate.json']['execution']['window']['sources'];driver=graph.overlay['driver']['execution']['feedback']['sources']
    for role,rule in FIXTURE['feedback'].items():
        assert {k:int(window[role][k]) for k in ('max_age_ns','max_gap_ns')}=={k:rule[k] for k in ('max_age_ns','max_gap_ns')}
        assert {k:driver[role][k] for k in ('max_age_ns','max_gap_ns')}=={k:rule[k] for k in ('max_age_ns','max_gap_ns')}
    assert window['system']['max_gap_ns']=='300000000'         # 5 Hz system state (O8)


def test_the_stop_window_meets_o8_at_the_5hz_system_rate(graph):
    """User ruling 2026-12-09: window_ns 190 ms, so stop evidence at the 5 Hz system rate arrives within O8's 500 ms
    with real timestamp uncertainty (worst 401 ms, tests/execution_v2/test_stop_window.cpp). The example profile states
    the same window."""
    assert FIXTURE['budgets_ns']['stop_window']==190*MS and FIXTURE['periods_ns']['system']==200*MS
    assert graph.overlay['files']['cmd_gate.json']['execution']['window']['window_ns']==str(190*MS)
    profile=yaml.safe_load((N/'tests/execution_v2/profiles/agilex_tracer_mini.yaml').read_text())
    assert profile['gate']['window']['window_ns']==str(190*MS)


def test_the_tracer_graph_passes_unmodified_safety(graph):
    validate_graph(graph);flow=yaml.safe_load(graph.yaml.read_text())
    for node in flow['nodes']:
        if node['id']=='chassis':node['inputs']['cmd_vel']['source']='pure_pursuit/cmd_vel'
    from .isolation import sha256
    from profile_lib.schema import ProfileError
    graph.yaml.write_text(yaml.safe_dump(flow));graph.manifest['yaml_sha256']=sha256(graph.yaml)
    with pytest.raises(ProfileError):validate_graph(graph)


def test_the_launch_allowlist_is_the_robots(graph):
    from .isolation import sha256
    flow=yaml.safe_load(graph.yaml.read_text())
    flow['nodes'].append(dict(id='imu',path=str(PATHS['node_python']),args='-m runtime_v2.source_double --kind imu',inputs={},outputs=[],restart_policy='never'))
    graph.yaml.write_text(yaml.safe_dump(flow));graph.manifest['yaml_sha256']=sha256(graph.yaml)
    with pytest.raises(ValueError,match='launch'):validate_graph(graph)


def test_the_manifest_names_the_package_robot(graph):
    m=graph.manifest
    assert (m['robot'],m['fixture_sha256'])==('agilex_tracer_mini',__import__('hashlib').sha256((N/'tests/runtime_v2/fixtures/tracer-mini-v1.json').read_bytes()).hexdigest())
    assert m['robot_sha256']==__import__('hashlib').sha256((T/'robots/agilex_tracer_mini/robot.yaml').read_bytes()).hexdigest()
    assert json.loads((graph.yaml.parent/'prepared.json').read_text())==m and graph.robot is TRACER_MINI


def test_routes_qualify_forward_only_on_the_grid_planner(graph):
    report=qualify_routes(graph)
    assert report['planner']=='grid' and report['minimum_turning_radius']==0
    assert set(report['routes'])=={'straight','curve','final_heading'}
    assert all(r['succeeded'] for r in report['routes'].values()),report
    assert all(r['min_v']>=0 and r['direction_changes']==0 for r in report['routes'].values()),report
    assert report['routes']['final_heading']['perturbed']


def test_the_hunter_stays_the_default_robot(tmp_path):
    g=prepare_graph(tmp_path/'graph',PATHS,scenario())
    assert g.robot is HUNTER_SE and 'robot' not in g.manifest and {'imu','rslidar','chassis'}<=set(nodes(g))


def test_readme_documents_every_adapter_key(graph):
    # The chassis adapter contract (README "Package robots"): every key the graph hands the package's node is named.
    section=README.split('## Package robots',1)[1]
    wrapper=gen(graph,'chassis-wrapper.json')
    named=set(re.findall(r'`([a-z_]+)`',section))
    missing=(set(wrapper)|set(wrapper['plant'])|{'heading_disturbance','plant_truth','feedback_imu','tick','cmd_vel','state','run_fixture','node_factory'})-named
    assert not missing,missing
