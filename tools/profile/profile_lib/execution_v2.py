"""Opt-in, explicit /2 overlay. No device discovery or hardware parameter defaults."""
import copy
import hashlib
import json
import math
import re
from pathlib import Path
import yaml
from .geometry import ackermann_inner_angle
from .schema import ProfileError

CAPABILITIES={'execution.feedback/2','execution.arm_ack/2','execution.command_fence/2','execution.mode/1'}
ROLES={'system','linear_motion','yaw_motion'}
EXECUTION_DECL_KEYS=('protocol','nodes','inputs','outputs','capabilities','feedback_roles')
DRIVER_LIMIT_KEYS=('min_battery_v','max_v','max_reverse','max_angular')     # every /2 driver
ACKERMANN_KEYS=('wheelbase','max_steering_angle','track_width','max_inner_steer')   # an Ackermann driver only

def fail(text):raise ProfileError('execution /2: '+text)
def exact(value,keys):
    if not isinstance(value,dict) or set(value)!=set(keys.split()):fail('expected '+keys)
def ident(x):
    if not isinstance(x,str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,128}',x):fail('identity')
    return x
def duration(x):
    if not isinstance(x,str) or not re.fullmatch(r'[1-9][0-9]{0,19}',x) or int(x)>=2**64:fail('canonical positive duration')
    return int(x)
def number(x):
    if type(x) not in (int,float) or not math.isfinite(x) or x<0:fail('finite nonnegative number')
    return x
def digest(x):return hashlib.sha256(json.dumps(x,sort_keys=True,separators=(',',':'),ensure_ascii=False).encode()).hexdigest()

def declaration(value,*,chassis=False):
    allowed=set(EXECUTION_DECL_KEYS)
    if not isinstance(value,dict) or set(value)-allowed or value.get('protocol') not in ('nav-exec/2','nav-source/1'):fail('execution declaration')
    if chassis and (value.get('protocol')!='nav-exec/2' or set(value.get('capabilities',[]))!=CAPABILITIES or set(value.get('feedback_roles',[]))!=ROLES):fail('driver lacks exact execution capabilities/roles')
    for direction in ('inputs','outputs'):
        if not isinstance(value.get(direction),dict):fail('declared execution port types required')
        for port,kind in value[direction].items():
            ident(port)
            if not isinstance(kind,str) or '/' not in kind:fail('execution type')
    return value

def apply_overlay_files(base,overlay_files):
    """base files ({name: dict}) with each overlay file deep-merged in; new dicts, inputs unchanged."""
    def merge(a,b):
        out=copy.deepcopy(a)
        for k,v in b.items():out[k]=merge(out[k],v) if isinstance(v,dict) and isinstance(out.get(k),dict) else copy.deepcopy(v)
        return out
    out={k:copy.deepcopy(v) for k,v in base.items()}
    for name,value in overlay_files.items():out[name]=merge(out.get(name,{}),value)
    return out

def render(profile,*,robot,drivers,modules):
    try:return _render(copy.deepcopy(profile),robot,drivers,modules)
    except (KeyError,TypeError,ValueError,OverflowError) as error:raise ProfileError('execution /2 configuration: '+str(error)) from error

def _render(p,robot,drivers,modules):
    exact(p,'protocol robot_id resource simulation goal_resume gate navcmd driver gateway source_templates startup_timeout_ns tick_ns rearm_budgets_ns bindings')
    if p['protocol']!='nav-exec/2' or robot is None or drivers is None or modules is None:fail('complete static inputs required')
    if type(p['simulation']) is not bool or not p['simulation']:fail('hardware evidence/local confirmation are not admitted')
    if p['goal_resume']!={'max_resumes':0} or type(p['goal_resume']['max_resumes']) is not int:fail('goal recovery must be disabled')
    if robot['robot_id']!=p['robot_id']:fail('robot identity')
    ident(p['robot_id']);ident(p['resource'])
    binding=p['bindings'];exact(binding,'backend gate driver imu lidar tracker')
    if binding['backend']!='navcmd' or binding['gate']!='cmd_gate' or binding['driver']!=robot['chassis']['node_id']:fail('spine/driver identities')
    for v in binding.values():ident(v)
    # One node may be both the lidar and the IMU (a lidar with a built-in IMU, such as the Livox Mid-360): its one
    # driver declares both outputs and is given as drivers['lidar'] (drivers['imu'] absent or the same description).
    shared=binding['imu']==binding['lidar']
    if shared and 'imu' in drivers and drivers['imu']!=drivers.get('lidar'):fail('one driver produces both the lidar and the IMU')
    if shared and set(drivers)=={'chassis','lidar'}:drivers={**drivers,'imu':drivers['lidar']}
    if set(drivers)!= {'chassis','imu','lidar'}:fail('selected driver declarations required')
    chassis=declaration(drivers['chassis'].get('execution'),chassis=True)
    if drivers['chassis'].get('chassis_contract_version')!=1:fail('chassis contract major')
    if chassis['inputs'].get('feedback_imu')!='sensor.execution_imu/v1':fail('measured IMU input required')
    if declaration(drivers['imu'].get('execution'))['outputs'].get('imu_execution')!='sensor.execution_imu/v1':fail('IMU producer')
    if declaration(drivers['lidar'].get('execution'))['outputs'].get('pointcloud_execution')!='cloud.execution/v1':fail('atomic cloud producer')
    # A lidar with a built-in IMU (livox_driver) always sends both streams, the IMU as its node's second source: it is
    # bound as both, never beside a separate IMU (its IMU unconsumed) or as the IMU alone (its cloud misnamed).
    both={'pointcloud_execution','imu_execution'}
    if not shared and any(both<=set(drivers[slot]['execution']['outputs']) for slot in ('imu','lidar')):
        fail('a lidar with a built-in IMU is bound as both the lidar and the IMU')
    grid=robot['kinematics']['type']=='differential'
    if grid:
        # Some overlay callers pass only the original source participants.
        # Resolve the selected grid module's declaration from the same catalog.
        planners=[m for m in modules if m.get('module')=='astar_planner']
        if not planners:
            path=Path(__file__).resolve().parents[3]/'modules/_catalog/astar_planner.yaml'
            planners=[yaml.safe_load(path.read_text())]
            modules=[*modules,*planners]
        if len(planners)!=1 or planners[0].get('execution')!=dict(
                protocol='nav-source/1',nodes=['astar_planner'],
                inputs=dict(source_control='source.binding/v1',initialpose='initialpose/v1'),
                outputs=dict(source_reply='source.binding/v1')):
            fail('grid planner source declaration')
    supported=set(binding[k] for k in ('driver','imu','lidar'))
    for module in modules:
        declaration(module.get('execution'))
        declared=set(module['execution'].get('nodes',[]));actual={n['id'] for n in module['nodes']}
        if not declared<=actual:fail('module execution node declaration')
        supported.update(declared)
    templates=p['source_templates']
    required={*binding.values(),'super_lio','hdl','pose_fuser','loc_trust','loc_refine'}
    if set(templates)!=required or not required<=supported:fail('complete implemented provenance chain required')
    if grid:
        # Keep the exact external template set. Derive a separate consumer
        # before checking alias uniqueness, null bindings and config digests.
        tracker=templates[binding['tracker']]['config']
        policy=copy.deepcopy(tracker['policy'])
        for producer in ('pose_fuser',binding['backend']):
            if templates[producer]['config']['source_id'] not in policy['bindings']:
                fail('missing planner source binding')
        cfg=dict(source_id='astar_planner',frame='map',simulated=True,policy=policy,
                 config_revision=tracker['config_revision'],tick_timeout_ns=tracker['tick_timeout_ns'])
        templates['astar_planner']=dict(source_ids=['astar_planner'],config=cfg)
        required.add('astar_planner')
        if not required<=supported:fail('missing grid planner')
    aliases=set();manifest_nodes={};configs={}
    for node,entry in templates.items():
        exact(entry,'source_ids config');cfg=entry['config']
        if not entry['source_ids'] or entry['source_ids'][0]!=cfg['source_id']:fail('source aliases')
        # The shared node stamps its cloud with the first source ID and its IMU with the second (livox_driver).
        if shared and node==binding['lidar'] and len(entry['source_ids'])!=2:fail('a lidar with a built-in IMU lists its lidar source, then its IMU source')
        for source in entry['source_ids']:
            ident(source)
            if source in aliases:fail('duplicate source alias')
            aliases.add(source)
        if cfg['simulated'] is not True:fail('source mode mismatch')
        for name in ('source_id','frame','config_revision'):ident(cfg[name])
        if any(name in cfg for name in ('source_instance','boot_id','graph_id')):fail('runtime identity pinned in source config')
        if 'policy' in cfg:
            exact(cfg['policy'],'bindings roles')
            if any(value is not None for value in cfg['policy']['bindings'].values()):fail('runtime source UUID pinned')
            for role,rule in cfg['policy']['roles'].items():
                ident(role);exact(rule,'max_age_ns max_gap_ns');duration(rule['max_age_ns']);duration(rule['max_gap_ns'])
            duration(cfg['tick_timeout_ns'])
        manifest_nodes[node]=dict(reply_port='source_reply_'+node,source_ids=entry['source_ids'],frame=cfg['frame'],config_revision=cfg['config_revision'],config_sha256=digest(cfg))
        configs[node]=cfg
    for cfg in configs.values():
        if 'policy' in cfg and not set(cfg['policy']['bindings'])<=aliases:fail('undeclared source dependency')
    # The estimators and the chassis driver read their sensor inputs in a configured frame: it must be the one their
    # producer stamps. A profile that names no input frame for a port (the P4A graph) is left to the node's startup.
    imu=p['driver'].get('imu')    # the chassis driver's measured IMU input (feedback_imu, required above)
    if not isinstance(imu,dict) or imu.get('frame')!=configs[binding['imu']]['frame']:fail('driver IMU frame is not its producer frame')
    for cfg in (configs['super_lio'],configs['hdl']):
        for port,producer in (('imu','imu'),('pointcloud_execution','lidar')):
            if port in cfg.get('input_frames',{}) and cfg['input_frames'][port]!=configs[binding[producer]]['frame']:
                fail('input frame of '+port+' is not its producer frame')
    gate=p['gate'];nav=p['navcmd'];driver=p['driver'];authority=driver['authority'];kin=robot['kinematics']
    required_kin={'type','max_linear','max_reverse','max_angular','min_turning_radius'}
    if not required_kin<=set(kin):fail('normalized robot kinematics required (use schema.load_robot)')
    if kin['type'] not in ('ackermann','differential'):fail('kinematics type')
    if kin['type']=='ackermann':
        radius=number(kin['min_turning_radius'])
        if radius<=0:fail('normalized robot kinematics requires positive turning radius')
        if number(kin['max_angular'])>number(kin['max_linear'])/radius:
            fail('robot exceeds geometric angular envelope')
    exact(gate,'binding simulated health_max_ttl_ns lease_max_ttl_ns command_max_age_ns tick_timeout_ns state_period_ns margin_driver_gate_ns margin_gate_relay_ns margin_relay_provider_ns max_records max_linear max_reverse max_angular window localization_source localization_frame source_policy')
    for key in ('health_max_ttl_ns','lease_max_ttl_ns','command_max_age_ns','tick_timeout_ns','state_period_ns'):duration(gate[key])
    if type(gate['max_records']) is not int or not 1<=gate['max_records']<=4096:fail('gate record capacity')
    exact(nav,'port token relay_timeout_ns startup_timeout_ns tick_timeout_ns max_pending max_operations health_max_ttl_ns max_goals gate_state_timeout_ns')
    if type(nav['port']) is not int or not 0<=nav['port']<=65535 or not isinstance(nav['token'],str) or not 0<len(nav['token'])<=8192:fail('explicit private endpoint/credential')
    for key in ('relay_timeout_ns','startup_timeout_ns','tick_timeout_ns','health_max_ttl_ns','max_pending','max_operations','max_goals','gate_state_timeout_ns'):
        if type(nav[key]) is not int or not 0<nav[key]<2**64:fail('navcmd bounds')
    if duration(gate['state_period_ns'])>=nav['gate_state_timeout_ns']:fail('gate state period must be shorter than liveness timeout')
    if nav['max_pending']>64 or nav['max_operations']>4096:fail('navcmd capacity')
    if nav['health_max_ttl_ns']!=int(gate['health_max_ttl_ns']):fail('health TTL mismatch')
    for key in ('nonce_ttl_ns','command_max_age_ns','health_max_ttl_ns','feedback_max_age_ns','max_records'):
        if type(authority[key]) is not int or not 0<authority[key]<2**64:fail('driver bounds')
    # Permit left at the driver's pre-send check; covers its check-to-write gap.
    if type(authority.get('send_guard_ns')) is not int or not 0<authority['send_guard_ns']<authority['command_max_age_ns']:fail('driver send guard')
    # Every driver states its limits; only an Ackermann driver states steering geometry (Tracer Mini plan T1): a
    # differential driver with any of it is refused rather than ignored.
    geometry=ACKERMANN_KEYS if kin['type']=='ackermann' else ()
    if kin['type']=='differential' and any(key in authority for key in ACKERMANN_KEYS):fail('Ackermann geometry on a differential robot')
    for key in DRIVER_LIMIT_KEYS+geometry:
        if key not in authority:fail(('Ackermann geometry required: ' if key in geometry else 'driver limit required: ')+key)
        # A differential base may never reverse (max_reverse 0, as nav_command and the gate read it).
        if number(authority[key])<=0 and not (key=='max_reverse' and kin['type']=='differential'):fail('positive driver geometry/limit')
    exact(gate['window'],'simulated feedback_source window_ns history_capacity stop_linear stop_angular sources')
    duration(gate['window']['window_ns']);number(gate['window']['stop_linear']);number(gate['window']['stop_angular'])
    if type(gate['window']['history_capacity']) is not int or not 2<=gate['window']['history_capacity']<=65536:fail('bounded observation history')
    if gate['window']['feedback_source']!=configs[binding['driver']]['source_id']:fail('feedback source')
    if gate['localization_source']!=configs['loc_trust']['source_id'] or gate['localization_frame']!='map':fail('localization identity/frame')
    if set(gate['window']['sources'])!=ROLES or set(authority['sources'])!=ROLES or set(driver['feedback']['sources'])!=ROLES:fail('all measured roles required')
    if gate['binding']!=dict(robot_id=p['robot_id'],resource=p['resource']):fail('runtime gate instances must not be configured')
    if gate['simulated'] is not True or gate['window']['simulated'] is not True or authority['simulated'] is not True:fail('execution mode mismatch')
    for key in ('max_linear','max_reverse','max_angular'):
        if number(gate[key])>number(kin[key]):fail('gate exceeds robot '+key)
    for d,k,g in [('max_v','max_linear','max_linear'),('max_reverse','max_reverse','max_reverse'),('max_angular','max_angular','max_angular')]:
        if number(authority[d])>number(kin[k]) or gate[g]>authority[d]:fail('driver/gate limits must only tighten')
    if kin['type']=='ackermann':
        if authority['wheelbase']!=kin['wheelbase'] or authority['max_steering_angle']>kin['max_steering_angle']:fail('Ackermann geometry/steering')
        if not 0<authority['max_inner_steer']<math.pi/2:fail('inner steering cap')
        # The controller saturates at the robot's centre angle; a /2 driver refuses (and disarms on) an inner wheel
        # angle over its cap (Orin P4A shakedown 2026-12-04: 0.2636 was an inner 0.3000092 > 0.30).
        for centre in (kin['max_steering_angle'],authority['max_steering_angle']):
            if ackermann_inner_angle(centre,authority['wheelbase'],authority['track_width'])>authority['max_inner_steer']:fail('centre steering exceeds the driver inner cap')
    if authority['confirmation']!='simulated_test':fail('simulation confirmation must be explicit')
    if (authority['robot_id'],authority['resource'])!=(p['robot_id'],p['resource']):fail('driver scope')
    if 'boot_id' in authority:fail('driver boot identity must be runtime-owned')
    for role in ROLES:
        source=gate['window']['sources'][role]
        if source['source_instance'] is not None or source['source_id'] not in aliases:fail('window role binding')
        if authority['sources'][role]!=dict(source_id=source['source_id'],source_instance=None):fail('driver source role mismatch')
        expected_node=binding['imu'] if role=='yaw_motion' else binding['driver']
        producers=templates[expected_node]['source_ids'][1:] if shared and role=='yaw_motion' else templates[expected_node]['source_ids']
        if source['source_id'] not in producers:fail('wrong measured feedback producer')
        duration(source['max_age_ns']);duration(source['max_gap_ns']);number(source['error_bound'])
        # The gate's stop window judges the driver's feedback roles by the driver's own limits (O8: 5 Hz system feedback
        # needs both over 200 ms): one stated twice must not drift apart (EPYC #117 follow-up (a)).
        feedback=driver['feedback']['sources'][role]
        for key in ('max_age_ns','max_gap_ns','error_bound'):
            value=number(feedback[key]) if key=='error_bound' else feedback[key]
            if key!='error_bound' and (type(value) is not int or not 0<value<2**64):fail('driver feedback bounds')
            if (number(source[key]) if key=='error_bound' else int(source[key]))!=value:fail('gate window '+role+' '+key+' is not the driver feedback '+key)
    if gate['source_policy']!=configs[binding['gate']]['policy']:fail('gate source policy mismatch')
    budgets=p['rearm_budgets_ns'];exact(budgets,'driver gate relay provider')
    ds=[budgets[k] for k in ('driver','gate','relay','provider')]
    if any(type(n) is not int or not 0<n<2**64 for n in ds) or ds!=sorted(set(ds)):fail('deadline hierarchy')
    for i,key in enumerate(('margin_driver_gate_ns','margin_gate_relay_ns','margin_relay_provider_ns')):
        if ds[i+1]-ds[i]<duration(gate[key]):fail('deadline margin')
    if nav['relay_timeout_ns']<budgets['relay'] or p['gateway']['endpoint']['timeout_s']*1e9<=budgets['provider']:fail('transport deadline hierarchy')
    tick=p['tick_ns']
    if type(tick) is not int or tick<=0 or tick%1000000:fail('millisecond tick required')
    if tick>=min(duration(gate['tick_timeout_ns']),nav['tick_timeout_ns'],duration(gate['command_max_age_ns'])):fail('tick exceeds supervision budget')
    if authority['command_max_age_ns']!=int(gate['command_max_age_ns']) or authority['health_max_ttl_ns']<int(gate['health_max_ttl_ns']):fail('driver deadline bounds')
    if grid and tick>=duration(configs['astar_planner']['tick_timeout_ns']):fail('planner tick timeout')
    startup=duration(p['startup_timeout_ns'])
    if startup!=nav['startup_timeout_ns']:fail('startup timeout mismatch')
    edges=[dict(source=binding['backend']+'/source_control',target=node+'/source_control',type='source.binding/v1') for node in templates if node!=binding['backend']]
    edges += [dict(source=node+'/source_reply',target=binding['backend']+'/'+d['reply_port'],type='source.binding/v1') for node,d in manifest_nodes.items() if node!=binding['backend']]
    manifest=dict(v=1,simulated=True,timeout_ns=str(startup),nodes=manifest_nodes,edges=edges)
    gate.update(protocol='nav-exec/2',backend_source=configs[binding['backend']]['source_id'],driver_source=configs[binding['driver']]['source_id'])
    nav.update(protocol='nav-exec/2',robot_id=p['robot_id'],resource=p['resource'],simulated=True,gate_source=configs[binding['gate']]['source_id'],driver_source=configs[binding['driver']]['source_id'])
    driver['source_binding']=dict(manifest=manifest,node_id=binding['driver'],config=configs[binding['driver']],backend_source=gate['backend_source'],gate_source=nav['gate_source'])
    gateway=p['gateway'];window=gate['window']
    if gateway['simulation'] is not True or (gateway['robot_id'],gateway['resource'])!=(p['robot_id'],p['resource']):fail('gateway scope/mode')
    if gateway['limits']['linear_speed_m_s']>gate['max_linear'] or gateway['limits']['angular_speed_rad_s']>gate['max_angular']:fail('gateway exceeds gate limits')
    gateway['execution']=dict(manifest_sha256=digest(manifest),capabilities=sorted(CAPABILITIES),gate_source=nav['gate_source'],driver_source=nav['driver_source'],backend_source=gate['backend_source'],health_ttl_ns=int(gate['health_max_ttl_ns']),rearm_budgets_ns=budgets,
        window=dict(window_ns=int(window['window_ns']),stop_linear=window['stop_linear'],stop_angular=window['stop_angular'],sources={r:dict(source, max_age_ns=int(source['max_age_ns']),max_gap_ns=int(source['max_gap_ns'])) for r,source in window['sources'].items()}))
    files={'cmd_gate.json':dict(execution=gate),'nav_execution.json':nav,'chassis.json':dict(execution=driver),'gateway_execution.json':gateway,'source_manifest.json':manifest,'goal_resume.json':p['goal_resume']}
    if grid:files['astar_planner.json']=dict(require_source_binding=True)
    for name,cfg in configs.items():
        files['source.'+name+'.json']=cfg
        files['binding.'+name+'.json']=dict(manifest=manifest,node_id=name)
    # Patches deep-merged over render_configs' module files (apply_overlay_files), not whole files: source-mode HDL
    # marks a pose's scan offset proven only when scan_matching.time_offset is 0 (hdl_localization_dora_node
    # offset_proven), so a non-zero default would make every source-mode pose invalid. Cost: HDL's yaw lags by about
    # yaw_rate x 50 ms (under 0.4 deg on a Hunter), the bound the P2 source contract accepts. Legacy render unchanged.
    module_configs={'hdl.json':{'scan_matching':{'time_offset':0.0}}}
    return dict(files=files,module_configs=module_configs,protocol='nav-exec/2',bindings=binding,tick_ns=tick,cmd_gate=dict(execution=gate),navcmd=nav,driver=dict(execution=driver),gateway=gateway,goal_resume=p['goal_resume'],source_templates=configs,manifest=manifest,manifest_sha256=digest(manifest))
