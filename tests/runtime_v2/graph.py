"""Static, run-owned assembly. This module never launches Dora or opens sockets.

One graph per package robot (GraphRobot): HUNTER_SE, the P4A graph and the default, and TRACER_MINI. The package's own
chassis node runs on a simulated plant; everything else is Nav's (README "Package robots" states the node contract)."""
from dataclasses import dataclass
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import shlex
import subprocess
import sys
import yaml
from .isolation import canonical_sha,sha256,validate_ports

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools/profile'))
from profile_lib.layout import Layout
from profile_lib.schema import load_robot,load_site
from profile_lib.assemble import assemble_dataflow,plan as catalog_plan
from profile_lib.render_configs import render_configs,render_execution_configs
from profile_lib.wiring import wire_execution_ports,check_safety
from profile_lib.execution_v2 import digest

DOUBLES={'imu','rslidar','super_lio','hdl','loc_refine'}
BINARIES={'pose_fuser':'source_provenance/pose_fuser/pose_fuser_node','loc_trust':'loc_trust_runtime_node',
          'pure_pursuit':'source_provenance/pure_pursuit/pure_pursuit_dora_node','astar_planner':'hybrid_astar_runtime_node',
          'cmd_gate':'cmd_gate/cmd_gate_dora_node','goal_resume':'goal_resume/goal_resume_dora_node'}

# The sensor doubles' frames (one node may be the lidar and its IMU) and the chassis's; any other source is in map.
FRAMES={'imu':'imu','rslidar':'base_footprint','livox':'livox_frame','chassis':'base_footprint'}
ACKERMANN_KEYS=('wheelbase','track_width','max_steering_angle','max_inner_steer')


@dataclass(frozen=True)
class GraphRobot:
    """A package robot the offline graph runs, from its package checkout paths[package_key]: the robot profile
    robots/<robot>/robot.yaml (kinematics, chassis driver, sensors) and the chassis node, the package's
    tests/runtime_v2/node.py, configured by gen/<wrapper>-wrapper.json and gen/<wrapper>-faults.json.
    fixture: tests/runtime_v2/fixtures/<fixture>.json (budgets, periods, geometry, routes; a robot whose max_reverse is
    0 has no reverse or cusp route). sensors: the sensor double nodes, the lidar first; one node is the lidar and its
    IMU (source ids <node> and <node>_imu). kinematics picks the planner: ackermann the hybrid A* with its runtime test
    hooks, differential the production grid A*. profile: the runtime runner's matrix profile (cases.py)."""
    robot:str
    package_key:str
    robot_id:str
    fixture:str
    kinematics:str
    sensors:tuple
    wrapper:str
    trace_cap:str
    profile:str

    @property
    def shared_imu(self):return len(self.sensors)==1
    @property
    def scan_node(self):return self.sensors[0]
    @property
    def truth_node(self):return self.sensors[-1]     # the IMU double: its plant_truth input is the evidence's truth stream
    @property
    def doubles(self):return set(self.sensors)|{'super_lio','hdl','loc_refine'}
    @property
    def planner_config(self):return 'hybrid_astar.json' if self.kinematics=='ackermann' else 'astar_planner.json'
    def binaries(self):
        return BINARIES if self.kinematics=='ackermann' else dict(BINARIES,astar_planner='astar/astar_planner_dora_node')


HUNTER_SE=GraphRobot('agilex_hunter_se','hunter_root','p4a-hunter','p4a-v1','ackermann',('rslidar','imu'),'hunter','hunter','p4a')
TRACER_MINI=GraphRobot('agilex_tracer_mini','tracer_root','tracer-mini','tracer-mini-v1','differential',('livox',),'chassis','chassis','tracer')


def package_robot(package,name):
    """A package's robot profile as the P4A/P4B graphs take it: without its dora: block (robot_profile 1.5, the
    production render's delivery settings), so P4A keeps Dora's defaults and P4B the settings it was accepted with
    (graph_p4b: its own pools, the overlay in `dora run`'s launch env)."""
    robot=load_robot(Path(package)/'robots'/name/'robot.yaml');robot['dora']=None;return robot


def hunter_robot(h):return package_robot(h,'agilex_hunter_se')


def share_lidar_imu(p,node):
    """The synthetic profile with one node as the lidar and its IMU (a Livox Mid-360): it replaces imu and rslidar,
    and its IMU source <node>_imu carries the yaw_motion role."""
    p['source_templates']={(node if k=='rslidar' else k):v for k,v in p['source_templates'].items() if k!='imu'}
    p['bindings'].update(imu=node,lidar=node)
    p['gate']['window']['sources']['yaw_motion']['source_id']=p['driver']['authority']['sources']['yaw_motion']['source_id']=node+'_imu'


@dataclass
class PreparedGraph:
    yaml:Path
    overlay:dict
    queue_map:dict
    scenario_hash:str
    manifest:dict
    roles:dict
    ports:dict
    config:dict
    paths:dict
    frozen_sources:dict=None
    robot:GraphRobot=None       # None: HUNTER_SE


def policies(frozen,aliases):
    def roles(prefixes):
        out={}
        for prefix,role in prefixes.items():
            for leaf in ('imu','lidar'):
                rule=frozen['source_roles'][role];gap=frozen['source_roles'][leaf]['max_gap_ns']
                out[prefix+'.'+leaf]=dict(max_age_ns=str(rule['max_age_ns']),max_gap_ns=str(gap))
        return out
    pose=roles(dict(odom='odom',correction='correction',alignment='correction'))
    trust=roles({'odom':'odom','cloud':'cloud','correction':'correction','transform.correction':'transform','transform.alignment':'transform','robot_at_transform':'transform'})
    leaf={k:{n:str(v) for n,v in frozen['source_roles'][k].items()} for k in ('imu','lidar')}
    return {k:dict(bindings={a:None for a in aliases},roles=v) for k,v in [('pose',pose),('trust',trust),('leaf',leaf)]}


def overlay_config(frozen,robot,drivers,modules,scenario,spec=None):
    spec=spec or HUNTER_SE
    # The older pipe fixture supplies the complete schema, not its simulation budgets.
    sys.path.insert(0,str(ROOT/'tests/execution_v2'))
    from profile_fixture import synthetic_profile
    p,_=synthetic_profile();b=frozen['budgets_ns'];period=frozen['periods_ns'];g=frozen['geometry']
    p.update(robot_id=spec.robot_id,tick_ns=period['tick'],startup_timeout_ns=str(b['source_bootstrap']),
             rearm_budgets_ns={k:b['rearm_'+k] for k in ('driver','gate','relay','provider')})
    if spec.shared_imu:share_lidar_imu(p,spec.sensors[0])
    names=p['source_templates'];aliases={n:[n] for n in names};aliases['chassis']+=['system','linear_motion'];aliases['super_lio']+=['super_lio.cloud'];aliases['pose_fuser']+=['pose_fuser.transform']
    if spec.shared_imu:aliases[spec.sensors[0]].append(spec.sensors[0]+'_imu')
    all_aliases=[a for values in aliases.values() for a in values];policy=policies(frozen,all_aliases)
    for n in names:
        cfg=dict(source_id=n,config_revision=frozen['revision'],frame=FRAMES.get(n,'map'),simulated=True)
        if n not in FRAMES:
            key='pose' if n in ('pose_fuser','pure_pursuit','navcmd') else 'trust' if n in ('loc_trust','cmd_gate') else 'leaf'
            cfg.update(policy=deepcopy(policy[key]),tick_timeout_ns=str(b['tick_timeout']))
        p['source_templates'][n]=dict(source_ids=aliases[n],config=cfg)
    gate=p['gate'];gate.update(binding=dict(robot_id=p['robot_id'],resource='base'),max_linear=g['max_linear'],max_reverse=g['max_reverse'],max_angular=g['max_angular'],source_policy=deepcopy(policy['trust']))
    for k in ('health_max_ttl','lease_max_ttl','command_max_age','tick_timeout'):gate[k+'_ns']=str(b[k])
    gate['state_period_ns']=str(period['gate_state'])
    for k in ('margin_driver_gate_ns','margin_gate_relay_ns','margin_relay_provider_ns'):gate[k]=str(b['rearm_margin'])
    gate['window'].update(window_ns=str(b['stop_window']),history_capacity=512,stop_linear=frozen['stop']['linear'],stop_angular=frozen['stop']['angular'])
    for role,rule in frozen['feedback'].items():gate['window']['sources'][role].update({k:str(v) if k.endswith('_ns') else v for k,v in rule.items()})
    authority=p['driver']['authority'];authority.update(robot_id=p['robot_id'],nonce_ttl_ns=b['rearm_provider'],command_max_age_ns=b['command_max_age'],send_guard_ns=b['send_guard'],health_max_ttl_ns=b['health_max_ttl'],feedback_max_age_ns=frozen['feedback']['system']['max_age_ns'],max_v=g['max_linear'],max_reverse=g['max_reverse'],max_angular=g['max_angular'])
    for k in ACKERMANN_KEYS:
        if spec.kinematics=='ackermann':authority[k]=g[k]
        else:authority.pop(k)      # a differential driver with Ackermann geometry is refused
    driver=p['driver'];driver['feedback'].update(queue_capacity=1024,sources=deepcopy(frozen['feedback']));driver['clock'].update(max_segments=1024);driver['imu']['frame']=FRAMES[p['bindings']['imu']];driver['simulation_transport']['period_ns']=period['plant']
    p['navcmd'].update(port=scenario['ports']['execution'],token=scenario['token'],relay_timeout_ns=b['relay_outer'],startup_timeout_ns=b['source_bootstrap'],tick_timeout_ns=b['tick_timeout'],health_max_ttl_ns=b['health_max_ttl'],gate_state_timeout_ns=b['gate_state_timeout'])
    gateway=p['gateway'];gateway.update(robot_id=p['robot_id'],definition_version=frozen['revision'],limits=dict(linear_speed_m_s=g['max_linear'],angular_speed_rad_s=g['max_angular']),max_state_age_ns=b['state_max_age'])
    gateway['endpoint'].update(port=scenario['ports']['execution'],timeout_s=b['udp_timeout']/1e9)
    gateway['source_validation']['policy']=dict(pose=deepcopy(policy['pose']),localization=deepcopy(policy['trust']))
    return render_execution_configs(p,robot=robot,drivers=drivers,modules=modules)


def queue_for(port,source,q):
    if port=='tick':key='tick'
    elif port.startswith('source_'):key='source_binding'
    elif port in ('execution_control','execution_reply'):key='execution'
    elif port in ('initialpose','manual_initialpose','arm','estop','cancel','cancel_request','goal'):key='control'
    elif source=='chassis/state':key='chassis'
    elif 'cloud' in port:key='cloud'
    elif port in ('imu','feedback_imu'):key='imu'
    elif port=='odom':key='odom'
    elif port in ('map_pose','map_odom'):key='correction'
    elif port=='plant_truth':key='truth'
    elif port=='scan':key='scan'
    elif port in ('pose','trust','status'):key='pose'
    else:key='default'
    return q[key]


def prepare_graph(directory,paths,scenario,robot=None):
    """The run-owned graph of one robot (default HUNTER_SE, the P4A graph) in directory, from paths: nav_root,
    hunter_root (the source doubles' nav-source/1 participant), node_python and the robot's package_key."""
    spec=robot or HUNTER_SE
    directory=Path(directory).resolve();directory.mkdir(parents=True,exist_ok=False);gen=directory/'gen';gen.mkdir()
    scenario=deepcopy(scenario);validate_ports(scenario)
    fixture_path=ROOT/'tests/runtime_v2/fixtures'/(spec.fixture+'.json');frozen=json.loads(fixture_path.read_text());g=frozen['geometry']
    if g['max_reverse']==0 and {'reverse','cusp'}&set(frozen['routes']):raise ValueError('a robot that never reverses has no reversing route')
    if scenario.get('case') not in frozen['routes']:
        if g['max_reverse']==0 and scenario.get('case') in ('reverse','cusp'):raise ValueError(spec.robot+' never reverses (max_reverse 0): no route '+scenario['case'])
        raise ValueError('unknown route')
    n=Path(paths['nav_root']);h=Path(paths['hunter_root']);package=Path(paths[spec.package_key]);scenario['hunter_root']=str(h)
    layout=Layout(n,package,directory);robot=package_robot(package,spec.robot);robot['chassis']['node_id']='chassis';robot['robot_id']=spec.robot_id;robot['nav_api'].update(operator_port=scenario['ports']['operator'],app_port=scenario['ports']['execution'])
    kin=robot['kinematics']
    if kin['type']!=spec.kinematics:raise ValueError('package robot kinematics changed')
    if spec.kinematics=='ackermann' and abs(kin['min_turning_radius']-g['wheelbase']/math.tan(g['max_steering_angle']))>1e-12:raise ValueError('frozen Hunter geometry changed')
    if spec.kinematics=='differential' and any(kin[k]!=g[k] for k in ('max_linear','max_reverse','max_angular')):raise ValueError('frozen '+spec.robot+' geometry changed')
    site=load_site(n/'sites/sim_box_3p2x4p6/site.yaml');base=render_configs(robot,site,{},layout)
    selection=catalog_plan(robot,layout,'nav');ports=selection.ports();binaries=spec.binaries();doubles=spec.doubles
    flow=yaml.safe_load(assemble_dataflow(robot,site,layout));nodes=[x for x in flow['nodes'] if x['id'] not in ('cloud_to_scan','nav_logger','nav_api_zenoh')]
    if len(nodes)!=len(binaries)+len(doubles)+2 or {x['id'] for x in nodes}!=set(binaries)|doubles|{'navcmd','chassis'}:raise ValueError('launch node allowlist')
    roles={x['id']:'sensor' for x in nodes};roles.update(navcmd='spine.navcmd',cmd_gate='spine.gate',goal_resume='spine.resume',pure_pursuit='tracker',astar_planner='path_source',chassis='chassis')
    sensors=robot['sensors'];lidar=sensors['lidar']['driver'];imu=(sensors.get('imu') or sensors['lidar'])['driver']
    drivers={k:yaml.safe_load(Path(layout.driver(name)[0]).read_text()) for k,name in [('chassis',robot['chassis']['driver']),('imu',imu),('lidar',lidar)]}
    modules=[yaml.safe_load((n/'modules/_catalog'/x).read_text()) for x in ('spine/navcmd.yaml','spine/cmd_gate.yaml','lio3d_hdl.yaml','pure_pursuit.yaml',*(('hybrid_astar.yaml',) if spec.kinematics=='ackermann' else ()))]
    overlay=overlay_config(frozen,robot,drivers,modules,scenario,spec)
    # Replaces only the scan producer, before the execution overlay is validated.
    for node in nodes:
        for key,value in node.get('inputs',{}).items():
            source=value if isinstance(value,str) else value['source']
            if source=='cloud_to_scan/scan':node['inputs'][key]=spec.scan_node+'/scan'
    nodes,ports=wire_execution_ports(nodes,roles,'chassis',ports,execution=overlay)
    keep={'loc_trust.json','goal_resume.json',spec.planner_config,'pure_pursuit.json','cmd_gate.json'};files={k:deepcopy(v) for k,v in base.items() if k in keep}
    for key,value in overlay['files'].items():
        if key in files:files[key].update(value)
        else:files[key]=deepcopy(value)
    files['cmd_gate.json']['min_vx']=-g['max_reverse'] or 0.     # not -0.0 for a robot that never reverses
    if spec.kinematics=='ackermann':files['pure_pursuit.json'].update(replan_at_cusp=True,final_heading_replans=2)
    if scenario['case']=='final_heading':
        files['pure_pursuit.json']['yaw_goal_tolerance']=frozen['controller']['final_heading_yaw_tolerance']
        if spec.kinematics=='ackermann':files['hybrid_astar.json']['goal_tolerance_yaw']=frozen['controller']['final_heading_planner_yaw_tolerance']
    # Write the same bounded box as route qualification; no map-server or device dependency.
    m=frozen['map'];width=round(m['width']/m['resolution']);height=round(m['height']/m['resolution']);cells=[]
    for row in range(height-1,-1,-1):
        for col in range(width):
            x=m['origin'][0]+(col+.5)*m['resolution'];y=m['origin'][1]+(row+.5)*m['resolution']
            cells.append(254 if 0<x<4.6 and 0<y<3.2 else 0 if -.1<x<4.7 and -.1<y<3.3 else 205)
    (gen/'map.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode()+bytes(cells))
    map_meta=dict(image='map.pgm',resolution=m['resolution'],negate=0,occupied_thresh=.65,free_thresh=.196)
    # The production map reader parses origin from the value on a single line.
    (gen/'map.yaml').write_text(yaml.safe_dump(map_meta) + 'origin: ' + json.dumps([*m['origin'],0.]) + '\n')
    files[spec.planner_config]['map_yaml']=str(gen/'map.yaml')
    qmap={};manifest=dict(schema='test.p4a.graph/v1',run_id=scenario['run_id'],fixture_sha256=sha256(fixture_path),source_manifest_sha256=overlay['manifest_sha256'],doubles=sorted(doubles|{'chassis.transport'}),instrumented=['loc_trust'],runtime_qualified=False)
    if spec is not HUNTER_SE:manifest.update(robot=spec.robot,profile=spec.profile)      # the P4A graph is the unnamed default
    lidar_frame=overlay['source_templates'][spec.scan_node]['frame']
    for node in nodes:
        key=node['id'];(directory/'trace'/key).mkdir(parents=True,exist_ok=True);node['restart_policy']='never';node.pop('restart_delay',None);node.pop('max_restart_delay',None)
        env=node.setdefault('env',{});env.pop('MAP_PCD',None)
        for k,value in list(env.items()):
            if isinstance(value,str) and value.startswith('gen/'):env[k]=str(directory/value)
        if key in binaries:
            node['path']=str(n/'build-execution-v2'/binaries[key])
            if key=='pose_fuser':node.pop('args',None)
            if key!='pose_fuser':node['args']=str(gen/(spec.planner_config if key=='astar_planner' else key+'.json'))
        elif key=='navcmd':
            node.update(path=str(paths['node_python']),args='-m runtime_v2.navcmd_node')
            env['PYTHONPATH']=str(n/'tests')+':'+str(n/'modules/interface/nav_command')
            env.update(NAV_COMMAND_PORT=str(scenario['ports']['operator']),NAV_API_PORT='off')
        elif key in doubles:
            cfg=deepcopy(overlay['source_templates'][key]);cfg.update(run_id=scenario['run_id'],period_ns=frozen['periods_ns'].get(key,20_000_000),tick_timeout_ns=frozen['budgets_ns']['tick_timeout'])
            if spec.shared_imu and key==spec.scan_node:cfg['imu_source_id']=overlay['manifest']['nodes'][key]['source_ids'][1]
            if key in ('super_lio','hdl') and lidar_frame!='base_footprint':cfg['cloud_frame']=lidar_frame
            files['double.'+key+'.json']=dict(double=cfg,source_binding=dict(manifest=overlay['manifest'],node_id=key,config=overlay['source_templates'][key]),trace_path=str(directory/'trace'/key/'events.jsonl'))
            if key==spec.scan_node:files['double.'+key+'.json']['scan_silent_trigger']=str(directory/'scan-silent.trigger')
            if key=='super_lio':files['double.'+key+'.json']['burst_trigger']=str(directory/'burst.trigger')
            node.update(path=str(paths['node_python']),args='-m runtime_v2.source_double --kind '+key+' --config '+shlex.quote(str(gen/('double.'+key+'.json'))))
            env['PYTHONPATH']=str(n/'tests')+':'+str(h)
            node['inputs']['plant_truth']='chassis/plant_truth'
            if key==spec.scan_node:node['outputs'].append('scan')
        elif key=='chassis':
            # The plant's kinematics: the Hunter's bicycle by its geometry, a differential base by name (README).
            geometry={k:g[k] for k in ('wheelbase','track_width')} if spec.kinematics=='ackermann' else dict(kinematics='differential')
            plant=dict(run_id=scenario['run_id'],simulated=True,**geometry,pose=dict(zip(('x','y','yaw'),frozen['start'])),battery_v=24.,system_period_ns=frozen['periods_ns']['system'],linear_period_ns=frozen['periods_ns']['linear'],truth_period_ns=frozen['periods_ns']['plant'],tick_timeout_ns=frozen['budgets_ns']['tick_timeout'],substep_ns=10_000_000,realtime_offset_ns=1000)
            if scenario['case']=='final_heading':plant['heading_disturbance']=dict(goal=frozen['routes']['final_heading'][:2],within_m=frozen['controller']['perturb_at_xy'],yaw_delta=frozen['controller']['final_heading_perturbation'])
            files[spec.wrapper+'-wrapper.json']=dict(execution=overlay['driver']['execution'],plant=plant,trace_path=str(directory/'trace/chassis/events.jsonl'),fault_trigger=str(directory/'driver-fault.trigger'),trace_limit_bytes=frozen['trace_caps_bytes'][spec.trace_cap])
            files[spec.wrapper+'-faults.json']={}
            node.update(path=str(paths['node_python']),args=chassis_args(gen,spec))
            env['PYTHONPATH']=str(package);node['inputs']['tick']='dora/timer/millis/10';node['outputs'].append('plant_truth')
        env.update(NAV_TEST_NODE_ID=key,NAV_TEST_TRACE_PATH=str(directory/'trace'/key/'receive.jsonl'))
        if key=='loc_trust':env['NAV_RUNTIME_FAULT_CONFIG']=str(gen/'overflow.json')
        if key=='astar_planner' and spec.kinematics=='ackermann':env['NAV_RUNTIME_PATH_FAULT_CONFIG']=str(gen/'delayed-path.json')
        for port,value in list(node['inputs'].items()):
            source=value if isinstance(value,str) else value['source'];capacity=queue_for(port,source,frozen['queues'])
            node['inputs'][port]=dict(source=source,queue_size=capacity);qmap[key+'/'+port]=dict(source=source,queue_size=capacity)
    if spec.kinematics=='ackermann':files['delayed-path.json']=dict(simulated=True,max_hold_ns=2_000_000_000,trigger_path=str(directory/'path-hold.trigger'),release_path=str(directory/'path-release.trigger'))
    files['overflow.json']=dict(simulated=True,pause_ns=frozen['overflow']['consumer_pause_ns'],trigger_path=str(directory/'overflow.trigger'))
    for name,value in files.items():
        path=gen/name;path.write_text(json.dumps(value,indent=2)+'\n');path.chmod(0o600)
    flowpath=directory/'dataflow.yaml';flowpath.write_text(yaml.safe_dump(dict(nodes=nodes),sort_keys=False))
    if any(not Path(node['path']).is_file() for node in nodes):raise ValueError('launch binary missing')
    manifest['binaries']={node['path']:sha256(node['path']) for node in nodes}
    manifest.update(yaml_sha256=sha256(flowpath),config_sha256={k:sha256(gen/k) for k in (*files, 'map.yaml', 'map.pgm')},queue_map=qmap,types_sha256=sha256(n/'types/types.yaml'),contracts_sha256=sha256(n/'contracts/versions.yaml'),robot_sha256=sha256(package/'robots'/spec.robot/'robot.yaml'))
    scenario_hash=canonical_sha(dict(fixture=manifest['fixture_sha256'],case=scenario['case']))
    prepared=PreparedGraph(flowpath,overlay,qmap,scenario_hash,manifest,roles,ports,frozen,paths,robot=spec)
    validate_graph(prepared);(directory/'prepared.json').write_text(json.dumps(manifest,indent=2)+'\n');return prepared


def chassis_args(gen,spec):
    return '-m tests.runtime_v2.node --config '+shlex.quote(str(gen/(spec.wrapper+'-wrapper.json')))+' --faults '+shlex.quote(str(gen/(spec.wrapper+'-faults.json')))


def validate_graph(prepared):
    spec=prepared.robot or HUNTER_SE;binaries=spec.binaries();doubles=spec.doubles
    if sha256(prepared.yaml)!=prepared.manifest['yaml_sha256']:raise ValueError('final YAML changed')
    for name,digest in prepared.manifest['config_sha256'].items():
        if sha256(prepared.yaml.parent/'gen'/name)!=digest:raise ValueError('rendered config changed: '+name)
    for path,digest in prepared.manifest.get('binaries',{}).items():
        if sha256(path)!=digest:raise ValueError('binary changed: '+path)
    nodes=yaml.safe_load(prepared.yaml.read_text())['nodes'];by={n['id']:n for n in nodes}
    if len(nodes)!=len(binaries)+len(doubles)+2 or set(by)!=set(binaries)|doubles|{'navcmd','chassis'}:raise ValueError('launch node allowlist')
    gen=prepared.yaml.parent/'gen'
    for n in nodes:
        key=n['id']
        if key in binaries:
            expected_path=str(Path(prepared.paths['nav_root'])/'build-execution-v2'/binaries[key])
            expected_args=None if key=='pose_fuser' else str(gen/(spec.planner_config if key=='astar_planner' else key+'.json'))
        else:
            expected_path=str(prepared.paths['node_python'])
            if key=='navcmd':expected_args='-m runtime_v2.navcmd_node'
            elif key=='chassis':expected_args=chassis_args(gen,spec)
            else:expected_args='-m runtime_v2.source_double --kind '+key+' --config '+shlex.quote(str(gen/('double.'+key+'.json')))
        if n['path']!=expected_path or n.get('args')!=expected_args or expected_path not in prepared.manifest['binaries']:raise ValueError('launch entrypoint allowlist')
        if n['restart_policy']!='never' or 'build' in n:raise ValueError('runtime launch fields')
        for port,v in n['inputs'].items():
            source=v['source']
            if not source.startswith('dora/timer/'):
                producer,output=source.split('/')
                if producer not in by or output not in by[producer]['outputs']:raise ValueError('dangling edge '+source)
            if v.get('queue_size',0)<=0:raise ValueError('queue missing')
    check_safety(nodes,prepared.roles,'chassis',prepared.ports,execution=prepared.overlay)


def qualify_routes(prepared):
    spec=prepared.robot or HUNTER_SE;gen=prepared.yaml.parent/'gen'
    request=dict(fixture=prepared.config,planner=str(gen/spec.planner_config),controller=str(gen/'pure_pursuit.json'))
    if spec.kinematics=='differential':request['planner_kind']='grid'     # route_probe: the grid A*, no replans
    binary=Path(prepared.paths['nav_root'])/'build-execution-v2/route_probe'
    result=subprocess.run([str(binary)],input=json.dumps(request),text=True,capture_output=True,timeout=60,check=True)
    return json.loads(result.stdout)
