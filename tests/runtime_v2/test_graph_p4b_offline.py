"""P4B static graph (design §19.4): real super_lio/HDL/loc_refine, IMU/LiDAR stand-ins. Never launches Dora."""
import hashlib
import json
import math
import tempfile
from pathlib import Path
import pytest
import yaml
from . import env_paths,graph_p4b
from .graph import BINARIES,prepare_graph,qualify_routes
from .graph_p4b import ESTIMATORS,STANDINS,validate_graph_p4b
from .site_map import load_fixture,site_map_missing

env_paths.require('DORA_HUNTER_ROOT',module=True);env_paths.require('DORA_NODE_PYTHON',module=True)
PATHS=env_paths.graph_paths();N=PATHS['nav_root'];H=PATHS['hunter_root']     # N, H: test_runner_offline imports them
SCENARIO=dict(run_id='offline-p4b',case='final_heading',ports=dict(execution=22111,operator=22112,websocket=22113),token='private-fixture-only')
FIX=load_fixture('p4b-v1')
# Recorded before Task 7 as b2b74bd3190c4a267dd581cf7895eae0e01b817ce8705e100dda3afd9b8e7e67 with only the graph dir
# normalised, so it held only in the DORA_NAV-sdk-local checkout. Re-recorded (merge prep, 2026-12-08) with the Nav root
# normalised too: the same graph, whose old-normalisation digest at that root is still b2b74bd3...
P4A_FINAL_HEADING_DIGEST_NAV_ONLY='88aec9afa781106336e433f1fc579dabf341af06812d271a5501ccb41ad9d03c'
# Portability (2026-12-08): the Hunter checkout, the nodes' interpreter and the SDK root are masked too, so the digest
# holds wherever the checkouts are (Xavier's dnx); on Orin's default checkouts the same graph still gives the digest
# above under the old normalisation (test_p4a_prepare_graph_unchanged checks both).
P4A_FINAL_HEADING_DIGEST='bf11d2c9e3ecdaac53a31481549d46e15759d2bdd7cad5d19b276895a15640d3'


def prepare_graph_p4b(directory,paths,scenario):
    """graph_p4b.prepare_graph_p4b, skipping the test on a host without the P4B site map (DORA_P4B_SITE_MAP)."""
    if site_map_missing(FIX):pytest.skip(site_map_missing(FIX))
    return graph_p4b.prepare_graph_p4b(directory,paths,scenario)


@pytest.fixture(scope='module')
def graph(tmp_path_factory):return prepare_graph_p4b(tmp_path_factory.mktemp('p4b')/'graph',PATHS,SCENARIO)


def nodes(g):return {n['id']:n for n in yaml.safe_load(g.yaml.read_text())['nodes']}
def gen(g,name):return g.yaml.parent/'gen'/name
def config(g,name):return json.loads(gen(g,name).read_text())


def test_p4b_node_allowlist(graph):
    by=nodes(graph)
    assert set(by)==set(BINARIES)|set(ESTIMATORS)|STANDINS|{'navcmd','chassis'}
    assert all(n['restart_policy']=='never' and 'build' not in n for n in by.values())
    assert all(Path(n['path']).is_file() for n in by.values())
    for key,binary in ESTIMATORS.items():assert by[key]['path']==str(N/'build-execution-v2'/binary)
    assert by['loc_trust']['path'].endswith('loc_trust_runtime_node')   # Task 6: the approved pause hook stays
    for key in STANDINS:
        assert by[key]['args']=='-m runtime_v2.sensor_standin --kind '+key+' --config '+str(gen(graph,'standin.'+key+'.json'))
        assert by[key]['inputs']['plant_truth']['source']=='chassis/plant_truth'
    assert set(by['rslidar']['outputs'])>={'pointcloud','pointcloud_execution','scan','source_reply'}
    assert set(by['imu']['outputs'])>={'imu','imu_execution','source_reply'}
    assert by['pure_pursuit']['inputs']['scan']['source']=='rslidar/scan'
    assert graph.manifest['profile']=='p4b' and graph.manifest['schema']=='test.p4b.graph/v1'
    assert graph.manifest['standins']==['imu','rslidar'] and graph.manifest['estimators']==['hdl','loc_refine','super_lio']


def test_estimator_configs(graph):
    by=nodes(graph);clean=gen(graph,'map.pcd')
    assert hashlib.sha256(clean.read_bytes()).hexdigest()==FIX['map']['sha256']['clean_pcd']
    hdl=config(graph,'hdl.json')
    assert hdl['scan_matching']['time_offset']==0.0 and hdl['scan_matching']['input_format']=='XYZITRR'
    assert hdl['map']['pcd_file']==str(clean) and hdl['imu']['acceleration_unit']=='g'
    assert by['loc_refine']['env']['MAP_PCD']==str(clean)
    assert by['hdl']['args']==str(gen(graph,'hdl.json')) and by['super_lio']['args']==str(gen(graph,'super_lio.yaml'))
    lio=yaml.safe_load(gen(graph,'super_lio.yaml').read_text())['/**']['ros__parameters']
    assert lio['lio.extrinsic.lidar_imu']==pytest.approx([0,0,.389,-1,0,0,0,-1,0,0,0,1],abs=1e-9)
    assert lio['lio.extrinsic.odom_robo']==pytest.approx([.51,0,.41,0,0,0])
    assert (lio['lio.ros.global_frame'],lio['lio.ros.robot_frame'],lio['lio.dora.point_format'])==('odom','base_footprint','XYZITRR')
    assert by['super_lio']['env']['CLOUD_BODY']=='1'
    grid=gen(graph,'map.yaml');assert config(graph,'hybrid_astar.json')['map_yaml']==str(grid)
    assert hashlib.sha256(grid.read_bytes()).hexdigest()==FIX['map']['sha256']['yaml']
    assert hashlib.sha256(gen(graph,'map.pgm').read_bytes()).hexdigest()==FIX['map']['sha256']['pgm']


def test_source_identities_follow_real_nodes(graph):
    p4a=json.loads((N/'tests/runtime_v2/fixtures/p4a-v1.json').read_text())['source_roles']
    manifest=config(graph,'source_manifest.json')['nodes']
    assert manifest['super_lio']['source_ids']==['super_lio','super_lio.prediction']
    assert all('super_lio.cloud' not in n['source_ids'] for n in manifest.values())
    fuser=config(graph,'source.pose_fuser.json')['policy']['roles'];trust=config(graph,'source.loc_trust.json')['policy']['roles']
    for roles in (fuser,trust):
        assert not any(r.endswith('.lidar') for r in roles)
        assert roles['odom.scan']==dict(max_age_ns=str(FIX['source_roles']['odom']['max_age_ns']),max_gap_ns=str(p4a['lidar']['max_gap_ns']))
        assert roles['odom.imu']['max_gap_ns']==str(p4a['imu']['max_gap_ns'])
    assert {'cloud.scan','transform.correction.scan','robot_at_transform.scan'}<=set(trust)
    for key in ('super_lio','hdl'):
        cfg=config(graph,'source.'+key+'.json')
        assert cfg['input_frames']=={'pointcloud_execution':'rslidar','imu':'imu'}
        assert cfg['policy']['roles']=={'scan':{k:str(v) for k,v in p4a['lidar'].items()},'imu':{k:str(v) for k,v in p4a['imu'].items()}}
    assert config(graph,'standin.rslidar.json')['standin']['frame']=='rslidar' and config(graph,'standin.imu.json')['standin']['frame']=='imu'
    assert config(graph,'chassis.json')['execution']['imu']['frame']=='imu'


def test_standin_configs_bind_the_frozen_site(graph):
    for key in STANDINS:
        cfg=config(graph,'standin.'+key+'.json')
        assert cfg['site']==dict(clean_pcd=str(gen(graph,'map.pcd')),clean_pcd_sha256=FIX['map']['sha256']['clean_pcd'],floor_plane=FIX['map']['floor_plane'],resolution=FIX['map']['resolution'])
        assert cfg['helios']==FIX['helios'] and cfg['noise']==FIX['noise'] and type(cfg['seed']) is int
        assert cfg['mounts']==dict(lidar=dict(xyz=[.51,0.,.799],rpy=[0.,0.,math.pi]),imu=dict(xyz=[.51,0.,.41],rpy=[0.,0.,0.]))
        assert cfg['standin']['silent_trigger']==str(graph.yaml.parent/(('lidar' if key=='rslidar' else 'imu')+'-silent.trigger'))
        assert cfg['standin']['period_ns']==FIX['periods_ns'][key]
    assert config(graph,'standin.rslidar.json')['standin']['scan_silent_trigger']==str(graph.yaml.parent/'scan-silent.trigger')
    assert config(graph,'standin.rslidar.json')['standin']['obstacle_band']==FIX['map']['obstacle_band']


def test_plant_uses_accel_limits_and_heading_pulse(graph):
    plant=config(graph,'hunter-wrapper.json')['plant']
    assert plant['accel_limits']==FIX['plant']['accel_limits'] and 'heading_disturbance' not in plant
    assert plant['heading_pulse']==dict(goal=FIX['routes']['final_heading'][:2],**FIX['plant']['heading_pulse'])
    # Own trigger distance (route qualification): at P4A's 0.10 m an 800 ms pulse starts only at arrival.
    assert plant['heading_pulse']['within_m']==.30 and FIX['controller']['perturb_at_xy']==.1
    # User decisions 2026-12-05: the robot approaches ~0.045 rad below the goal yaw, so the pulse pushes further away
    # (-0.06 rad over 0.9 s gave 2/2 final_heading replans; +0.04: 0/2, -0.04: 1/2). Shakedown 7 (5 runs, real
    # localization yaw error up to 2 deg): -0.10 rad, over 1.2 s to stay within the plant's yaw acceleration limit.
    pulse=FIX['plant']['heading_pulse'];assert (pulse['yaw_delta'],pulse['duration_ns'])==(-.10,1_200_000_000)
    assert 2*math.pi*abs(pulse['yaw_delta'])/(pulse['duration_ns']*1e-9)**2<=FIX['plant']['accel_limits']['yaw_rate_rad_s2']
    assert [plant['pose'][k] for k in ('x','y','yaw')]==FIX['start']


def test_final_heading_tolerance_matches_the_real_localization(graph,tmp_path):
    # User decision 2026-12-05 (shakedown 7): 0.02 rad was set in P4A with exact simulated localization; the real
    # localization's heading is off by up to 2 deg, so the final_heading case uses 0.04 rad (controller and planner).
    assert (FIX['controller']['final_heading_yaw_tolerance'],FIX['controller']['final_heading_planner_yaw_tolerance'])==(.04,.04)
    assert config(graph,'pure_pursuit.json')['yaw_goal_tolerance']==.04 and config(graph,'hybrid_astar.json')['goal_tolerance_yaw']==.04
    # The ~5.7 deg pulse clears the tolerance plus 2 deg of localization error.
    assert abs(FIX['plant']['heading_pulse']['yaw_delta'])-FIX['controller']['final_heading_yaw_tolerance']>math.radians(2)
    other=prepare_graph_p4b(tmp_path/'graph',PATHS,dict(SCENARIO,case='straight'))
    assert config(other,'pure_pursuit.json')['yaw_goal_tolerance']!=.04 and config(other,'hybrid_astar.json')['goal_tolerance_yaw']!=.04


def test_p4b_graph_passes_check_safety(tmp_path):
    own=prepare_graph_p4b(tmp_path/'graph',PATHS,dict(SCENARIO,case='straight'))
    validate_graph_p4b(own)
    gen(own,'standin.imu.json').write_text('{}')
    with pytest.raises(ValueError):validate_graph_p4b(own)


def p4a_digest(paths,masks):
    """The P4A final_heading graph's digest: every file of the graph and its gen/, with each root in masks replaced by
    its token (the graph directory first, then the masks, longest path first)."""
    with tempfile.TemporaryDirectory() as tmp:
        g=prepare_graph(Path(tmp)/'graph',paths,
                        dict(run_id='offline-test',case='final_heading',ports=dict(execution=22101,operator=22102,websocket=22103),token='private-fixture-only'))
        subs=[(str(g.yaml.parent).encode(),b'<DIR>')]+sorted(((str(paths[k]).encode(),t) for k,t in masks),key=lambda s:-len(s[0]))
        h=hashlib.sha256()
        for path in [g.yaml]+sorted((g.yaml.parent/'gen').iterdir()):
            data=path.read_bytes()
            for root,token in subs:data=data.replace(root,token)
            h.update(path.name.encode()+b'\0'+data+b'\0')
        return h.hexdigest()


ROOT_MASKS=(('nav_root',b'<NAV>'),('hunter_root',b'<HUNTER>'),('node_python',b'<NODE_PYTHON>'),('sdk_root',b'<SDK>'))
P4A_PATHS=('nav_root','sdk_root','hunter_root','node_python')


def test_p4a_prepare_graph_unchanged():
    paths={k:PATHS[k] for k in P4A_PATHS}
    assert p4a_digest(paths,ROOT_MASKS)==P4A_FINAL_HEADING_DIGEST
    if all(str(paths[k])==str(v) for k,v in env_paths.orin_graph_paths().items() if k in P4A_PATHS):
        # on the Orin checkouts it was recorded with: the same graph under the earlier normalisation (graph dir and Nav
        # root only), i.e. the new digest only masks more roots
        assert p4a_digest(paths,ROOT_MASKS[:1])==P4A_FINAL_HEADING_DIGEST_NAV_ONLY


def test_p4a_digest_does_not_depend_on_where_the_checkouts_are(tmp_path):
    # the same checkouts and interpreter under other names, as another host would have them
    (tmp_path/'bin').mkdir()
    for name,key in (('hunter','hunter_root'),('sdk','sdk_root'),('bin/python3','node_python')):(tmp_path/name).symlink_to(PATHS[key])
    moved=dict({k:PATHS[k] for k in P4A_PATHS},hunter_root=tmp_path/'hunter',sdk_root=tmp_path/'sdk',node_python=tmp_path/'bin/python3')
    assert p4a_digest(moved,ROOT_MASKS)==P4A_FINAL_HEADING_DIGEST
    assert p4a_digest(moved,ROOT_MASKS[:1])!=P4A_FINAL_HEADING_DIGEST_NAV_ONLY      # the old normalisation would not hold


def test_routes_match_site_poses():
    deg=math.radians
    assert FIX['start']==pytest.approx([-.09,.21,deg(2.9)])
    want=dict(straight=[.91,.26,deg(2.9)],curve=[2.39,.83,deg(2.9)],cusp=[1.21,.27,deg(92.9)],reverse=[-.24,.50,deg(2.9)],final_heading=[.91,.26,deg(2.9)])
    assert set(FIX['routes'])==set(want) and all(FIX['routes'][k]==pytest.approx(v) for k,v in want.items())


def test_routes_qualify_on_real_map(graph):
    report=qualify_routes(graph)
    assert report['scan']=='occupancy_grid' and report['heading_pulse'] is True
    assert report['sdk_goal'] is True   # the controller holds an SDK execution: arrival is checked against the goal
    assert all(r['succeeded'] for r in report['routes'].values()),report
    for name,r in report['routes'].items():   # runtime arrival rule (Nav 60de90cd): within tolerance of the request
        goal=FIX['routes'][name];assert math.hypot(r['final_pose'][0]-goal[0],r['final_pose'][1]-goal[1])<=.1,(name,r)
    assert 'cusp' in report['routes']['cusp']['replans'] and report['routes']['cusp']['direction_changes']>=1
    assert 'final_heading' in report['routes']['final_heading']['replans'] and report['routes']['final_heading']['perturbed']
    rev=report['routes']['reverse'];start=FIX['start']
    assert rev['min_v']<0 and math.hypot(rev['final_pose'][0]-start[0],rev['final_pose'][1]-start[1])>=.25   # actually backs up


def test_reloc_evaluator_uses_rendered_converge_timeout(graph):
    from .cases import CONVERGE_TIMEOUT_NS
    lines=[l.split(':',1)[1] for l in gen(graph,'loc_refine.yaml').read_text().splitlines() if l.strip().startswith('converge_timeout_s:')]
    assert len(lines)==1 and round(float(lines[0])*1e9)==CONVERGE_TIMEOUT_NS


def test_truth_gap_matches_the_imu_gap_budget(graph):
    # C3: P4A chassis traces show 50-60 ms plant-truth intervals while moving; the stand-ins interpolate across gaps up
    # to the system's own IMU max_gap (100 ms) and never beyond.
    for key in STANDINS:
        assert config(graph,'standin.'+key+'.json')['standin']['truth_gap_ns']==FIX['source_roles']['imu']['max_gap_ns']==100_000_000


def test_ray_cast_library_is_frozen(graph):
    # (e): the rendered scans depend on the native ray caster; it is in the graph binaries (fingerprint) and its source
    # in the P4B freeze.
    from .matrix import source_hashes
    from .sensor_render import NATIVE
    assert graph.manifest['binaries'][str(NATIVE)]==hashlib.sha256(NATIVE.read_bytes()).hexdigest()
    validate_graph_p4b(graph)
    frozen=source_hashes(PATHS,'p4b')
    assert str(N/'tests/runtime_v2/sensor_ray_cast.cpp') in frozen and str(N/'tests/runtime_v2/sensor_ray_cast.cpp') not in source_hashes(PATHS)


# User decisions 2026-12-06 (Dora root cause of the batch 2 pause failures), P4B graph only.
MIB64=64*1024*1024
OVERLAY={'transport':{'link':{'tx':{'queue':{'size':{'real_time':16},'congestion_control':{'drop':{'wait_before_drop':1000}}}}}}}


def test_fix_a_large_output_producers_get_a_64_mib_shm_pool(graph):
    # A stalled consumer pins the producer's SHM chunks; with the 8 MiB default the pool ran out ~0.8 s into a pause and
    # clouds fell back to the daemon path, so a later direct cloud overtook them (sibling reorder).
    by=nodes(graph)
    assert {k:n['shared_memory_pool_size'] for k,n in by.items() if 'shared_memory_pool_size' in n}=={'rslidar':MIB64,'super_lio':MIB64}
    assert graph.manifest['shm_pool_bytes']=={'rslidar':MIB64,'super_lio':MIB64}


def test_fix_b_zenoh_overlay_is_a_hashed_launch_env(graph):
    path=gen(graph,'zenoh-overlay.json5')
    assert json.loads(path.read_text())==OVERLAY
    assert graph.manifest['launch_env']=={'DORA_ZENOH_CONFIG_OVERLAY':str(path)}
    assert graph.manifest['config_sha256']['zenoh-overlay.json5']==hashlib.sha256(path.read_bytes()).hexdigest()
    # Dora refuses the overlay in a descriptor env: it is process-tree wiring, inherited from `dora run`.
    assert all('DORA_ZENOH_CONFIG_OVERLAY' not in n.get('env',{}) for n in nodes(graph).values())


def test_p4a_graph_keeps_dora_delivery_defaults(tmp_path):
    g=prepare_graph(tmp_path/'p4a',PATHS,dict(SCENARIO,run_id='p4a-defaults',case='straight'))
    assert all('shared_memory_pool_size' not in n for n in nodes(g).values())
    assert 'launch_env' not in g.manifest and 'shm_pool_bytes' not in g.manifest


@pytest.mark.parametrize('change',['pool','overlay','env'])
def test_validate_refuses_changed_dora_delivery_settings(tmp_path,change):
    g=prepare_graph_p4b(tmp_path/'graph',PATHS,dict(SCENARIO,run_id='tamper-'+change))
    validate_graph_p4b(g)
    if change=='pool':
        flow=yaml.safe_load(g.yaml.read_text())
        for n in flow['nodes']:
            if n['id']=='rslidar':n['shared_memory_pool_size']=8*1024*1024
        g.yaml.write_text(yaml.safe_dump(flow,sort_keys=False));g.manifest['yaml_sha256']=hashlib.sha256(g.yaml.read_bytes()).hexdigest()
    elif change=='overlay':
        p=gen(g,'zenoh-overlay.json5');p.write_text(json.dumps({'transport':{'link':{'tx':{'queue':{'size':{'real_time':2}}}}}}))
        g.manifest['config_sha256']['zenoh-overlay.json5']=hashlib.sha256(p.read_bytes()).hexdigest()
    else:g.manifest['launch_env']={}
    with pytest.raises(ValueError):validate_graph_p4b(g)
