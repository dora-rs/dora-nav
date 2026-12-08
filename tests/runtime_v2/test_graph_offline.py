import json
from pathlib import Path
import pytest
import yaml
from .graph import prepare_graph,validate_graph,qualify_routes

N=Path(__file__).resolve().parents[2];S=Path('/home/nvidia/.codex/worktrees/123c/open-robot-stack');H=Path('/home/nvidia/nvme/dora-lab/tmp/hunter-sdk-p1')
PATHS=dict(nav_root=N,sdk_root=S,hunter_root=H,node_python=S/'.venv/nav311/bin/python',sdk_python=S/'.venv/sdk311/bin/python',hunter_python=Path('/home/nvidia/nvme/dora-lab/tmp/hunter-p1-test-venv/bin/python'),dora_cli=N/'build-sdk-dora/debug/dora')
SCENARIO=dict(run_id='offline-test',case='straight',ports=dict(execution=22101,operator=22102,websocket=22103),token='private-fixture-only')

@pytest.fixture
def graph(tmp_path):return prepare_graph(tmp_path/'graph',PATHS,SCENARIO)

def nodes(g):return {n['id']:n for n in yaml.safe_load(g.yaml.read_text())['nodes']}

def test_final_graph_passes_unmodified_safety(graph):
    validate_graph(graph);n=nodes(graph);n['chassis']['inputs']['cmd_vel']['source']='pure_pursuit/cmd_vel'
    graph.yaml.write_text(yaml.safe_dump(dict(nodes=list(n.values()))))
    with pytest.raises(ValueError):validate_graph(graph)
    from .isolation import sha256
    from profile_lib.schema import ProfileError
    graph.manifest['yaml_sha256']=sha256(graph.yaml)
    with pytest.raises(ProfileError):validate_graph(graph)

def test_real_fuser_trust_binary_paths(graph):
    n=nodes(graph)
    assert n['pose_fuser']['path']==str(N/'build-execution-v2/source_provenance/pose_fuser/pose_fuser_node')
    assert 'loc_trust_runtime_node' in n['loc_trust']['path']
    assert n['chassis']['path']==str(PATHS['node_python'])
    assert 'tests.runtime_v2.node' in n['chassis']['args']

def test_no_hardware_entry_or_build_field(graph):
    for n in nodes(graph).values():
        assert n['restart_policy']=='never' and 'build' not in n
        assert not any(x in n.get('args','') for x in ('can0','/dev/','chassis.py'))
    assert set(graph.manifest['doubles'])=={'imu','rslidar','super_lio','hdl','loc_refine','chassis.transport'}

def test_all_queue_capacities_explicit(graph):
    for n in nodes(graph).values():
        for port,v in n['inputs'].items():assert type(v['queue_size']) is int and v['queue_size']>0
    assert nodes(graph)['loc_trust']['inputs']['cloud_execution']['queue_size']==4
    assert graph.queue_map

def test_canonical_reset_fanout(graph):
    n=nodes(graph)
    for key in ('hdl','loc_refine','loc_trust','pose_fuser','pure_pursuit'):assert n[key]['inputs']['initialpose']['source']=='navcmd/initialpose'
    assert n['navcmd']['env']['NAV_COMMAND_PORT']=='22102'
    assert '9998' not in json.dumps(n) and '9999' not in json.dumps(n)

def test_real_routes_use_hunter_geometry(graph):
    report=qualify_routes(graph)
    assert report['minimum_turning_radius']==pytest.approx(.55/__import__('math').tan(.26359))
    assert report['routes']['cusp']['direction_changes']>=1
    assert 'final_heading' in report['routes']['final_heading']['replans']
    assert all(r['succeeded'] for r in report['routes'].values()),report


def test_rendered_configs_cannot_change_after_validation(graph):
    (graph.yaml.parent/'gen/cmd_gate.json').write_text('{}')
    with pytest.raises(ValueError,match='config'):validate_graph(graph)


@pytest.mark.parametrize('change',['extra','replace','missing'])
def test_launch_allowlist_rejects_even_rehashed_graph(graph,change):
    from .isolation import sha256
    flow=yaml.safe_load(graph.yaml.read_text())
    if change=='extra':flow['nodes'].append(dict(id='unapproved',path='/usr/bin/python3',args='hardware.py',inputs={},outputs=[],restart_policy='never'))
    elif change=='replace':flow['nodes'][0]['path']='/usr/bin/python3';flow['nodes'][0]['args']='hardware.py'
    else:graph.manifest['binaries'].clear()
    graph.yaml.write_text(yaml.safe_dump(flow));graph.manifest['yaml_sha256']=sha256(graph.yaml)
    with pytest.raises(ValueError,match='launch'):validate_graph(graph)


def test_gateway_state_age_cap_is_explicit_and_never_preempts_a_role(graph):
    # User decision 2026-12-04 (Orin diagnostic 2): the global cap bounds the whole
    # envelope, map corrections included, so it must not be shorter than any
    # per-role budget. The 500 ms odom value expired leases every few HDL cycles.
    cap=graph.config['budgets_ns']['state_max_age']
    assert cap==1_000_000_000 and graph.overlay['gateway']['max_state_age_ns']==cap
    roles=[r for part in graph.overlay['gateway']['source_validation']['policy'].values() for r in part['roles'].values()]
    assert roles and max(int(r['max_age_ns']) for r in roles)==cap


def test_driver_send_guard_is_the_explicit_frozen_budget(graph):
    # Orin P4A diagnostic 3: one nonzero frame reached the transport 20 us after
    # its permit. The Hunter driver now needs send_guard_ns of permit left at its
    # pre-send check; P4A freezes it at 2 ms, well below the command age.
    b=graph.config['budgets_ns']
    authority=graph.overlay['driver']['execution']['authority']
    assert b['send_guard']==2_000_000 and authority['send_guard_ns']==b['send_guard']<b['command_max_age']


def test_odom_and_cloud_role_ages_are_the_user_decided_750ms_for_every_consumer(graph):
    # User decision 2026-12-04 (Orin diagnostics 3-8): odom's oldest input is the
    # previous scan, already 81-228 ms old at super_lio publish and ~100 ms older at
    # renewal, so 500 ms left 143-330 ms of lease against an 80-240 ms renewal
    # cadence; diagnostic 8's lease expired 54 ms before its renewal.
    # User decision 2026-12-04 (shakedown 2 final_heading): the cloud role then bound
    # the lease. A cloud's lower bound is also the previous scan; one renewal lived
    # 177 ms and the next came 208 ms later, 31 ms after expiry. Only odom and cloud
    # change; the global cap and every other role stay as frozen.
    roles=graph.config['source_roles']
    assert roles['odom']['max_age_ns']==roles['cloud']['max_age_ns']==750_000_000
    assert {k:v['max_age_ns'] for k,v in roles.items() if k not in ('odom','cloud')}==dict(imu=500_000_000,lidar=600_000_000,correction=1_000_000_000,
        transform=1_000_000_000,localization=500_000_000)
    assert roles['cloud']['max_gap_ns']==300_000_000 and roles['odom']['max_gap_ns']==200_000_000
    assert graph.config['budgets_ns']['state_max_age']==1_000_000_000
    gateway=graph.overlay['gateway']['source_validation']['policy']
    nodes=graph.overlay['source_templates']
    policies=[gateway['pose'],gateway['localization']]+[nodes[n]['policy'] for n in ('pose_fuser','pure_pursuit','navcmd','loc_trust','cmd_gate')]
    decided=('odom.','cloud.')
    for policy in policies:
        odom={k:v for k,v in policy['roles'].items() if k.startswith('odom.')}
        assert set(odom)=={'odom.imu','odom.lidar'}
        assert all(v['max_age_ns']=='750000000' for k,v in policy['roles'].items() if k.startswith(decided))
        assert all(v['max_age_ns']!='750000000' for k,v in policy['roles'].items() if not k.startswith(decided))
    for policy in (gateway['localization'],nodes['loc_trust']['policy']):
        assert {k for k in policy['roles'] if k.startswith('cloud.')}=={'cloud.imu','cloud.lidar'}
