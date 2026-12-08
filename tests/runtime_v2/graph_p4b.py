"""P4B static, run-owned assembly (design §19.4). Never launches Dora or opens sockets.

P4A's graph (graph.py, unchanged) with the real source-mode super_lio, HDL and loc_refine on the pinned Hunter lab
map, and IMU/LiDAR stand-ins (sensor_standin) that turn plant truth into the real driver formats. Source identities,
roles and frames follow the real nodes, not P4A's doubles.
"""
from copy import deepcopy
import hashlib
import json
import math
import shlex
from pathlib import Path
import yaml
from .isolation import canonical_sha,sha256,validate_ports
from .graph import ROOT,BINARIES,PreparedGraph,queue_for
from .site_map import load_fixture,prepare_site
from profile_lib.layout import Layout
from profile_lib.schema import load_robot,load_site
from profile_lib.assemble import assemble_dataflow,plan as catalog_plan
from profile_lib.render_configs import render_configs,render_execution_configs,dumps_config
from profile_lib.wiring import wire_execution_ports,check_safety
from profile_lib.execution_v2 import apply_overlay_files

ESTIMATORS={'super_lio':'source_provenance/super_lio/super_lio_dora_node','hdl':'source_provenance/hdl/hdl_localization_dora_node',
            'loc_refine':'source_provenance/loc_refine/loc_refine_dora_node'}
STANDINS={'imu','rslidar'}
ROUTES={'straight','curve','reverse','cusp','final_heading'}
ESTIMATOR_FILES={'super_lio':'super_lio.yaml','hdl':'hdl.json','loc_refine':'loc_refine.yaml'}
# Leaf roles the real drivers emit: WIT 'imu', rslidar 'scan' (execution_source.hpp).
LEAVES=('imu','scan')
# Capture frames of the two leaves; the estimators' input_frames name them explicitly (design §19.4).
FRAMES={'imu':'imu','rslidar':'rslidar','chassis':'base_footprint','super_lio':'odom'}
SILENT={'imu':'imu-silent.trigger','rslidar':'lidar-silent.trigger'}
SITE='sites/agilex_hunter_lab_20261127/site.yaml'
# User decisions 2026-12-06 (Dora root cause of the batch 2 pause failures; P4B only, P4A keeps Dora's defaults).
# Fix A: a stalled consumer pins the producer's SHM chunks. The 8 MiB default ran out ~0.8 s into a pause, so large
# outputs fell back to the daemon path and a later direct one overtook them. 64 MiB holds ~100 LiDAR clouds.
SHM_POOL_BYTES={'rslidar':64*1024*1024,'super_lio':64*1024*1024}
# Fix B: small outputs are zenoh express/Drop; 2 real-time batches per link dropped loc_trust status 395 on two links.
# 16 is zenoh's maximum; the 1 ms wait before a drop stays as it was. Layered onto Dora's computed config by
# DORA_ZENOH_CONFIG_OVERLAY, which `dora run` passes to every node it spawns.
ZENOH_OVERLAY={'transport':{'link':{'tx':{'queue':{'size':{'real_time':16},'congestion_control':{'drop':{'wait_before_drop':1000}}}}}}}
OVERLAY_FILE='zenoh-overlay.json5'
FIXTURE=ROOT/'tests/runtime_v2/fixtures/p4b-v1.json'
ROBOT_ID='p4b-hunter'


def policies_p4b(frozen,aliases):
    """graph.policies with the real leaf roles: each branch-qualified role takes its branch's max age and its leaf's
    max gap; super_lio/HDL/loc_refine consume the leaves directly."""
    def roles(prefixes):
        out={}
        for prefix,role in prefixes.items():
            for leaf in LEAVES:
                out[prefix+'.'+leaf]=dict(max_age_ns=str(frozen['source_roles'][role]['max_age_ns']),max_gap_ns=str(frozen['source_roles'][leaf]['max_gap_ns']))
        return out
    pose=roles(dict(odom='odom',correction='correction',alignment='correction'))
    trust=roles({'odom':'odom','cloud':'cloud','correction':'correction','transform.correction':'transform','transform.alignment':'transform','robot_at_transform':'transform'})
    leaf={k:{n:str(v) for n,v in frozen['source_roles'][k].items()} for k in LEAVES}
    return {k:dict(bindings={a:None for a in aliases},roles=v) for k,v in [('pose',pose),('trust',trust),('leaf',leaf)]}


def overlay_config_p4b(frozen,robot,drivers,modules,scenario):
    """graph.overlay_config with the real nodes' identities: super_lio's prediction alias (no P4A cloud alias), the
    scan leaf role, real frames and explicit estimator input_frames. Budgets and the spine are P4A's."""
    import sys
    sys.path.insert(0,str(ROOT/'tests/execution_v2'))
    from profile_fixture import fixture
    p,_,_,_=fixture(scenario['hunter_root']);b=frozen['budgets_ns'];period=frozen['periods_ns'];g=frozen['geometry']
    p.update(robot_id=ROBOT_ID,tick_ns=period['tick'],startup_timeout_ns=str(b['source_bootstrap']),
             rearm_budgets_ns={k:b['rearm_'+k] for k in ('driver','gate','relay','provider')})
    names=p['source_templates'];aliases={n:[n] for n in names}
    aliases['chassis']+=['system','linear_motion'];aliases['super_lio']+=['super_lio.prediction'];aliases['pose_fuser']+=['pose_fuser.transform']
    all_aliases=[a for values in aliases.values() for a in values];policy=policies_p4b(frozen,all_aliases)
    for n in names:
        cfg=dict(source_id=n,config_revision=frozen['revision'],frame=FRAMES.get(n,'map'),simulated=True)
        if n not in ('imu','rslidar','chassis'):
            key='pose' if n in ('pose_fuser','pure_pursuit','navcmd') else 'trust' if n in ('loc_trust','cmd_gate') else 'leaf'
            cfg.update(policy=deepcopy(policy[key]),tick_timeout_ns=str(b['tick_timeout']))
        if n in ('super_lio','hdl'):cfg['input_frames']={'pointcloud_execution':FRAMES['rslidar'],'imu':FRAMES['imu']}
        p['source_templates'][n]=dict(source_ids=aliases[n],config=cfg)
    gate=p['gate'];gate.update(binding=dict(robot_id=p['robot_id'],resource='base'),max_linear=g['max_linear'],max_reverse=g['max_reverse'],max_angular=g['max_angular'],source_policy=deepcopy(policy['trust']))
    for k in ('health_max_ttl','lease_max_ttl','command_max_age','tick_timeout'):gate[k+'_ns']=str(b[k])
    gate['state_period_ns']=str(period['gate_state'])
    for k in ('margin_driver_gate_ns','margin_gate_relay_ns','margin_relay_provider_ns'):gate[k]=str(b['rearm_margin'])
    gate['window'].update(window_ns=str(b['stop_window']),history_capacity=512,stop_linear=frozen['stop']['linear'],stop_angular=frozen['stop']['angular'])
    for role,rule in frozen['feedback'].items():gate['window']['sources'][role].update({k:str(v) if k.endswith('_ns') else v for k,v in rule.items()})
    authority=p['driver']['authority'];authority.update(robot_id=p['robot_id'],nonce_ttl_ns=b['rearm_provider'],command_max_age_ns=b['command_max_age'],send_guard_ns=b['send_guard'],health_max_ttl_ns=b['health_max_ttl'],feedback_max_age_ns=frozen['feedback']['system']['max_age_ns'],max_v=g['max_linear'],max_reverse=g['max_reverse'],max_angular=g['max_angular'],wheelbase=g['wheelbase'],track_width=g['track_width'],max_steering_angle=g['max_steering_angle'],max_inner_steer=g['max_inner_steer'])
    driver=p['driver'];driver['feedback'].update(queue_capacity=1024,sources=deepcopy(frozen['feedback']));driver['clock'].update(max_segments=1024);driver['imu']['frame']=FRAMES['imu'];driver['simulation_transport']['period_ns']=period['plant']
    p['navcmd'].update(port=scenario['ports']['execution'],token=scenario['token'],relay_timeout_ns=b['relay_outer'],startup_timeout_ns=b['source_bootstrap'],tick_timeout_ns=b['tick_timeout'],health_max_ttl_ns=b['health_max_ttl'],gate_state_timeout_ns=b['gate_state_timeout'])
    gateway=p['gateway'];gateway.update(robot_id=p['robot_id'],definition_version=frozen['revision'],limits=dict(linear_speed_m_s=g['max_linear'],angular_speed_rad_s=g['max_angular']),max_state_age_ns=b['state_max_age'])
    gateway['endpoint'].update(port=scenario['ports']['execution'],timeout_s=b['udp_timeout']/1e9)
    gateway['source_validation']['policy']=dict(pose=deepcopy(policy['pose']),localization=deepcopy(policy['trust']))
    return render_execution_configs(p,robot=robot,drivers=drivers,modules=modules)


def standin_seed(run_id,key):
    """Fixed per run and stand-in, recorded in its config and trace (design §19.5: a seed per attempt)."""
    return int(hashlib.sha256(f'{run_id}:{key}'.encode()).hexdigest()[:8],16)


def standin_args(gen,key):return '-m runtime_v2.sensor_standin --kind '+key+' --config '+shlex.quote(str(gen/('standin.'+key+'.json')))
def chassis_args(gen):return '-m tests.runtime_v2.node --config '+shlex.quote(str(gen/'hunter-wrapper.json'))+' --faults '+shlex.quote(str(gen/'hunter-faults.json'))


def write_file(gen,name,value):
    # Estimator files keep the production renderer's bytes; harness files are P4A's JSON.
    text=dumps_config(name,value) if name in ESTIMATOR_FILES.values() else json.dumps(value,indent=2)+'\n'
    path=gen/name;path.write_text(text);path.chmod(0o600)


def prepare_graph_p4b(directory,paths,scenario):
    directory=Path(directory).resolve();directory.mkdir(parents=True,exist_ok=False);gen=directory/'gen';gen.mkdir()
    scenario=deepcopy(scenario);validate_ports(scenario)
    if scenario.get('case') not in ROUTES:raise ValueError('unknown route')
    frozen=load_fixture('p4b-v1');n=Path(paths['nav_root']);h=Path(paths['hunter_root']);scenario['hunter_root']=str(h)
    site_files=prepare_site(gen,frozen)
    layout=Layout(n,h,directory);robot=load_robot(h/'robots/agilex_hunter_se/robot.yaml');robot['chassis']['node_id']='chassis';robot['robot_id']=ROBOT_ID;robot['nav_api'].update(operator_port=scenario['ports']['operator'],app_port=scenario['ports']['execution'])
    if abs(robot['kinematics']['min_turning_radius']-frozen['geometry']['wheelbase']/math.tan(frozen['geometry']['max_steering_angle']))>1e-12:raise ValueError('frozen Hunter geometry changed')
    # The Hunter lab site, with its map paths pointed at this run's verified copies (cleaned cloud, pinned grid).
    site_doc=yaml.safe_load((h/SITE).read_text());site_doc['map']=dict(pcd=str(site_files.clean_pcd),grid_yaml=str(site_files.yaml))
    (gen/'site.yaml').write_text(yaml.safe_dump(site_doc,sort_keys=False));site=load_site(str(gen/'site.yaml'))
    base=render_configs(robot,site,{},layout)
    selection=catalog_plan(robot,layout,'nav');ports=selection.ports()
    flow=yaml.safe_load(assemble_dataflow(robot,site,layout));nodes=[x for x in flow['nodes'] if x['id'] not in ('cloud_to_scan','nav_logger','nav_api_zenoh')]
    allowed=set(BINARIES)|set(ESTIMATORS)|STANDINS|{'navcmd','chassis'}
    if len(nodes)!=len(allowed) or {x['id'] for x in nodes}!=allowed:raise ValueError('launch node allowlist')
    roles={x['id']:'sensor' for x in nodes};roles.update(navcmd='spine.navcmd',cmd_gate='spine.gate',goal_resume='spine.resume',pure_pursuit='tracker',astar_planner='path_source',chassis='chassis')
    drivers={k:yaml.safe_load(Path(layout.driver(name)[0]).read_text()) for k,name in [('chassis','agilex_hunter_v2'),('imu','wit_hwt9073'),('lidar','rslidar_helios16p')]}
    modules=[yaml.safe_load((n/'modules/_catalog'/x).read_text()) for x in ('spine/navcmd.yaml','spine/cmd_gate.yaml','lio3d_hdl.yaml','pure_pursuit.yaml','hybrid_astar.yaml')]
    overlay=overlay_config_p4b(frozen,robot,drivers,modules,scenario)
    for node in nodes:
        for key,value in node.get('inputs',{}).items():
            source=value if isinstance(value,str) else value['source']
            if source=='cloud_to_scan/scan':node['inputs'][key]='rslidar/scan'
    nodes,ports=wire_execution_ports(nodes,roles,'chassis',ports,execution=overlay)
    keep={'loc_trust.json','goal_resume.json','hybrid_astar.json','pure_pursuit.json','cmd_gate.json',*ESTIMATOR_FILES.values()}
    # Source-mode module patches (hdl time_offset 0) through the production overlay merge.
    files={k:deepcopy(v) for k,v in apply_overlay_files(base,overlay['module_configs']).items() if k in keep}
    for key,value in overlay['files'].items():
        if key in files:files[key].update(value)
        else:files[key]=deepcopy(value)
    files['cmd_gate.json']['min_vx']=-frozen['geometry']['max_reverse']
    files['pure_pursuit.json'].update(replan_at_cusp=True,final_heading_replans=2)
    if scenario['case']=='final_heading':
        files['pure_pursuit.json']['yaw_goal_tolerance']=frozen['controller']['final_heading_yaw_tolerance']
        files['hybrid_astar.json']['goal_tolerance_yaw']=frozen['controller']['final_heading_planner_yaw_tolerance']
    files['hybrid_astar.json']['map_yaml']=str(site_files.yaml)
    if files['hdl.json']['map']['pcd_file']!=str(site_files.clean_pcd):raise ValueError('HDL map is not the cleaned cloud')
    sensors=robot['sensors'];mounts=dict(lidar=deepcopy(sensors['lidar']['mount']),imu=deepcopy(sensors['imu']['mount']))
    seeds={key:standin_seed(scenario['run_id'],key) for key in sorted(STANDINS)}
    qmap={};manifest=dict(schema='test.p4b.graph/v1',profile='p4b',run_id=scenario['run_id'],fixture_sha256=sha256(FIXTURE),source_manifest_sha256=overlay['manifest_sha256'],
                          standins=sorted(STANDINS),estimators=sorted(ESTIMATORS),doubles=['chassis.transport'],instrumented=['loc_trust'],map_sha256=site_files.sha256,seeds=seeds,runtime_qualified=False)
    for node in nodes:
        key=node['id'];(directory/'trace'/key).mkdir(parents=True,exist_ok=True);node['restart_policy']='never';node.pop('restart_delay',None);node.pop('max_restart_delay',None)
        env=node.setdefault('env',{})
        if key!='loc_refine':env.pop('MAP_PCD',None)
        for k,value in list(env.items()):
            if isinstance(value,str) and value.startswith('gen/'):env[k]=str(directory/value)
        if key in BINARIES:
            node['path']=str(n/'build-execution-v2'/BINARIES[key])
            if key=='pose_fuser':node.pop('args',None)
            if key!='pose_fuser':node['args']=str(gen/('hybrid_astar.json' if key=='astar_planner' else key+'.json'))
        elif key in ESTIMATORS:
            node.update(path=str(n/'build-execution-v2'/ESTIMATORS[key]),args=str(gen/ESTIMATOR_FILES[key]))
        elif key=='navcmd':
            node.update(path=str(paths['node_python']),args='-m runtime_v2.navcmd_node')
            env['PYTHONPATH']=str(n/'tests')+':'+str(n/'modules/interface/nav_command')
            env.update(NAV_COMMAND_PORT=str(scenario['ports']['operator']),NAV_API_PORT='off')
        elif key in STANDINS:
            cfg=deepcopy(overlay['source_templates'][key])
            cfg.update(run_id=scenario['run_id'],period_ns=frozen['periods_ns'][key],tick_timeout_ns=frozen['budgets_ns']['tick_timeout'],
                       truth_gap_ns=frozen['source_roles']['imu']['max_gap_ns'],silent_trigger=str(directory/SILENT[key]))
            if key=='rslidar':cfg.update(scan_silent_trigger=str(directory/'scan-silent.trigger'),obstacle_band=frozen['map']['obstacle_band'])
            files['standin.'+key+'.json']=dict(standin=cfg,source_binding=dict(manifest=overlay['manifest'],node_id=key,config=overlay['source_templates'][key]),
                trace_path=str(directory/'trace'/key/'events.jsonl'),
                site=dict(clean_pcd=str(site_files.clean_pcd),clean_pcd_sha256=site_files.sha256['clean_pcd'],floor_plane=frozen['map']['floor_plane'],resolution=frozen['map']['resolution']),
                helios=deepcopy(frozen['helios']),mounts=deepcopy(mounts),noise=deepcopy(frozen['noise']),seed=seeds[key])
            node.update(path=str(paths['node_python']),args=standin_args(gen,key))
            env['PYTHONPATH']=str(n/'tests')+':'+str(h)
            node['inputs']['plant_truth']='chassis/plant_truth'
            if key=='rslidar' and 'scan' not in node['outputs']:node['outputs'].append('scan')
        elif key=='chassis':
            plant=dict(run_id=scenario['run_id'],simulated=True,**{k:frozen['geometry'][k] for k in ('wheelbase','track_width')},pose=dict(zip(('x','y','yaw'),frozen['start'])),battery_v=24.,system_period_ns=frozen['periods_ns']['system'],linear_period_ns=frozen['periods_ns']['linear'],truth_period_ns=frozen['periods_ns']['plant'],tick_timeout_ns=frozen['budgets_ns']['tick_timeout'],substep_ns=10_000_000,realtime_offset_ns=1000,
                       accel_limits=deepcopy(frozen['plant']['accel_limits']))
            if scenario['case']=='final_heading':plant['heading_pulse']=dict(goal=frozen['routes']['final_heading'][:2],**frozen['plant']['heading_pulse'])
            files['hunter-wrapper.json']=dict(execution=overlay['driver']['execution'],plant=plant,trace_path=str(directory/'trace/chassis/events.jsonl'),fault_trigger=str(directory/'driver-fault.trigger'),trace_limit_bytes=frozen['trace_caps_bytes']['hunter'])
            files['hunter-faults.json']={}
            node.update(path=str(paths['node_python']),args=chassis_args(gen))
            env['PYTHONPATH']=str(h);node['inputs']['tick']='dora/timer/millis/10';node['outputs'].append('plant_truth')
        env.update(NAV_TEST_NODE_ID=key,NAV_TEST_TRACE_PATH=str(directory/'trace'/key/'receive.jsonl'))
        if key=='loc_trust':env['NAV_RUNTIME_FAULT_CONFIG']=str(gen/'overflow.json')
        if key=='astar_planner':env['NAV_RUNTIME_PATH_FAULT_CONFIG']=str(gen/'delayed-path.json')
        if key in SHM_POOL_BYTES:node['shared_memory_pool_size']=SHM_POOL_BYTES[key]
        for port,value in list(node['inputs'].items()):
            source=value if isinstance(value,str) else value['source'];capacity=queue_for(port,source,frozen['queues'])
            node['inputs'][port]=dict(source=source,queue_size=capacity);qmap[key+'/'+port]=dict(source=source,queue_size=capacity)
    files[OVERLAY_FILE]=deepcopy(ZENOH_OVERLAY)
    manifest.update(shm_pool_bytes=dict(SHM_POOL_BYTES),launch_env={'DORA_ZENOH_CONFIG_OVERLAY':str(gen/OVERLAY_FILE)})
    files['delayed-path.json']=dict(simulated=True,max_hold_ns=2_000_000_000,trigger_path=str(directory/'path-hold.trigger'),release_path=str(directory/'path-release.trigger'))
    files['overflow.json']=dict(simulated=True,pause_ns=frozen['overflow']['consumer_pause_ns'],trigger_path=str(directory/'overflow.trigger'))
    for name,value in files.items():write_file(gen,name,value)
    flowpath=directory/'dataflow.yaml';flowpath.write_text(yaml.safe_dump(dict(nodes=nodes),sort_keys=False))
    if any(not Path(node['path']).is_file() for node in nodes):raise ValueError('launch binary missing')
    manifest['binaries']={node['path']:sha256(node['path']) for node in nodes}
    # The stand-ins' scans come from the native ray caster (review (e)): it is part of the batch fingerprint.
    from .sensor_render import NATIVE
    if not NATIVE.is_file():raise ValueError('ray cast library missing')
    manifest['binaries'][str(NATIVE)]=sha256(NATIVE)
    manifest.update(yaml_sha256=sha256(flowpath),config_sha256={k:sha256(gen/k) for k in (*files,'map.yaml','map.pgm','map.pcd','raw.pcd','site.yaml')},queue_map=qmap,types_sha256=sha256(n/'types/types.yaml'),contracts_sha256=sha256(n/'contracts/versions.yaml'),robot_sha256=sha256(h/'robots/agilex_hunter_se/robot.yaml'),site_sha256=sha256(h/SITE))
    scenario_hash=canonical_sha(dict(fixture=manifest['fixture_sha256'],case=scenario['case']))
    prepared=PreparedGraph(flowpath,overlay,qmap,scenario_hash,manifest,roles,ports,frozen,paths)
    validate_graph_p4b(prepared);(directory/'prepared.json').write_text(json.dumps(manifest,indent=2)+'\n');return prepared


def validate_graph_p4b(prepared):
    if prepared.manifest.get('profile')!='p4b':raise ValueError('not a P4B graph')
    if sha256(prepared.yaml)!=prepared.manifest['yaml_sha256']:raise ValueError('final YAML changed')
    for name,digest in prepared.manifest['config_sha256'].items():
        if sha256(prepared.yaml.parent/'gen'/name)!=digest:raise ValueError('rendered config changed: '+name)
    for path,digest in prepared.manifest.get('binaries',{}).items():
        if sha256(path)!=digest:raise ValueError('binary changed: '+path)
    nodes=yaml.safe_load(prepared.yaml.read_text())['nodes'];by={n['id']:n for n in nodes}
    allowed=set(BINARIES)|set(ESTIMATORS)|STANDINS|{'navcmd','chassis'}
    if len(nodes)!=len(allowed) or set(by)!=allowed:raise ValueError('launch node allowlist')
    gen=prepared.yaml.parent/'gen';nav=Path(prepared.paths['nav_root'])
    if {k:n['shared_memory_pool_size'] for k,n in by.items() if 'shared_memory_pool_size' in n}!=SHM_POOL_BYTES or prepared.manifest.get('shm_pool_bytes')!=SHM_POOL_BYTES:raise ValueError('SHM pool sizes changed')
    if prepared.manifest.get('launch_env')!={'DORA_ZENOH_CONFIG_OVERLAY':str(gen/OVERLAY_FILE)} or OVERLAY_FILE not in prepared.manifest['config_sha256']:raise ValueError('zenoh overlay launch env changed')
    if json.loads((gen/OVERLAY_FILE).read_text())!=ZENOH_OVERLAY:raise ValueError('zenoh overlay changed')
    if any('DORA_ZENOH_CONFIG_OVERLAY' in n.get('env',{}) or 'ZENOH_CONFIG' in n.get('env',{}) for n in nodes):raise ValueError('zenoh config in a node env')
    for n in nodes:
        key=n['id']
        if key in BINARIES:
            expected_path=str(nav/'build-execution-v2'/BINARIES[key])
            expected_args=None if key=='pose_fuser' else str(gen/('hybrid_astar.json' if key=='astar_planner' else key+'.json'))
        elif key in ESTIMATORS:expected_path,expected_args=str(nav/'build-execution-v2'/ESTIMATORS[key]),str(gen/ESTIMATOR_FILES[key])
        else:
            expected_path=str(prepared.paths['node_python'])
            expected_args='-m runtime_v2.navcmd_node' if key=='navcmd' else chassis_args(gen) if key=='chassis' else standin_args(gen,key)
        if n['path']!=expected_path or n.get('args')!=expected_args or expected_path not in prepared.manifest['binaries']:raise ValueError('launch entrypoint allowlist')
        if n['restart_policy']!='never' or 'build' in n:raise ValueError('runtime launch fields')
        for port,v in n['inputs'].items():
            source=v['source']
            if not source.startswith('dora/timer/'):
                producer,output=source.split('/')
                if producer not in by or output not in by[producer]['outputs']:raise ValueError('dangling edge '+source)
            if v.get('queue_size',0)<=0:raise ValueError('queue missing')
    check_safety(nodes,prepared.roles,'chassis',prepared.ports,execution=prepared.overlay)
