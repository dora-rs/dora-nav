"""What the template renderer gave, for the cases the render baseline does not hold (nav modules P1b, Task 6).

Before render.py switched to the assembler, its template path (tools/profile/templates/dataflow_*.yml, rendered by
render_dataflow; the configs by render_configs' per-module code) rendered the render baseline byte for byte. These
values were captured from that renderer at c8a3328 (base db066e4, the U-turn commits), the commit before the switch, so
the tests can keep holding the assembler to it once the templates are gone. Catch-up with feature/hunter-se 1bdb95d
(nav modules C1): CONFIG_DELTAS and CONFIG_ERRORS were captured again from 1bdb95d's own template renderer (its
render_configs, in a worktree of 1bdb95d; the same profile variants and refused cases), which changed the
'hunter_se margins' deltas (hybrid_astar's start_escape_footprint, pure_pursuit's self_filter) and added the self
filter / start escape cases; every other config value came out the same. Catch-up with feature/hunter-se 131b7fe
(nav modules C3): captured again from 131b7fe's own renderer; the only changes are pure_pursuit.json's hunk line numbers
(one line more, carrot_extend) in the Ackermann deltas, and ACKERMANN_DEFAULTS gained carrot_extend. Catch-up with
feature/hunter-se 90c80de (nav modules C4): captured again from 90c80de's own renderer (a throwaway clone of 90c80de);
every refused case's message is the same, the deltas differ only in hunk line numbers (pure_pursuit.json four lines
more, the near-goal feedback_* keys; hybrid_astar.json one more, final_approach_m), and ACKERMANN_DEFAULTS gained
feedback_tracking, feedback_k_heading, feedback_k_lateral and feedback_preview_s. 1bdb95d changed neither render.py,
render_dataflow.py nor the dataflow templates, and its dataflows equal db066e4's byte for byte; 90c80de changed
render.py (R1: a package manifest's warnings are printed first) and render_dataflow.py (bridge.json's "format") but no
dataflow (its 21 equal 131b7fe's byte for byte) and no message of an in-tree robot; so DATAFLOW_ERRORS, CLI_ERRORS and
DATAFLOW_DELTAS stay as captured at c8a3328:

DATAFLOW_ERRORS / CONFIG_ERRORS  the exact ProfileError message of each refused case (test_assemble_dataflow,
                                 test_assemble_configs; keys name the case)
CLI_ERRORS                       render.py's last stderr line for each refused command line (exit status 2 for all;
                                 test_render_switch.test_cli_errors_unchanged)
DATAFLOW_DELTAS                  for a profile variant outside the baseline: the unified diff (no context, comments
                                 stripped, workspace paths as @CORE@) from the baseline case's render to the variant's
CONFIG_DELTAS                    the same for the gen/ files a variant changes ({file: diff}; the others are equal)
ACKERMANN_DEFAULTS               render_configs.ACKERMANN_DEFAULTS: the keys an Ackermann robot's module got on top of
                                 its default file (now the pure_pursuit description's extra_defaults)
"""

DATAFLOW_ERRORS = {
    "driver tracer_agilex node.restart_polcy='on-failure'":
        'robots/_drivers/tracer_agilex.yaml: node.restart_polcy: unknown field (known: id, path, restart_policy, '
        'restart_delay, max_restart_delay, args, env, inputs, outputs)',
    "driver tracer_agilex node.id='tracer'":
        "robots/_drivers/tracer_agilex.yaml: node.id: the chassis node's id is the robot profile's "
        'chassis.node_id; leave it out',
    'driver tracer_agilex node.path=None':
        'robots/_drivers/tracer_agilex.yaml: node.path: missing required field',
    "driver tracer_agilex node.outputs=['odom']":
        "robots/_drivers/tracer_agilex.yaml: node.outputs: the dataflow's input navcmd.chassis needs tracer/state, "
        "which the driver's node does not output",
    "driver tracer_agilex node.inputs.cmd_vel='cmd_gate'":
        'robots/_drivers/tracer_agilex.yaml: node.inputs.cmd_vel: expected <node>/<output> or '
        "dora/timer/millis/<n>, got 'cmd_gate'",
    "driver tracer_agilex node.inputs.cmd_vel='cmd_gate/cmd_vell'":
        'robots/_drivers/tracer_agilex.yaml: node.inputs.cmd_vel: cmd_gate/cmd_vell is not an output of the '
        'dataflow',
    "driver tracer_agilex node.restart_policy='sometimes'":
        "robots/_drivers/tracer_agilex.yaml: node.restart_policy: expected one of ['never', 'on-failure', "
        "'always'], got 'sometimes'",
    "driver tracer_agilex node.args='@GENN@/chassis.json'":
        'robots/_drivers/tracer_agilex.yaml: node.args: unknown placeholder @GENN@ (known: @CHASSIS@, @GEN@, '
        '@IMU@, @LIDAR@, @PLANNER_CONFIG@, @PLANNER_PATH@)',
    'driver livox_mid360 node.id=None':
        "robots/_drivers/livox_mid360.yaml: node.id: expected the lidar node's id (letters, digits, _ and -), got "
        'None',
    "driver livox_mid360 node.env.POINT_CLOUD_FORMAT=['MID360']":
        'robots/_drivers/livox_mid360.yaml: node.env.POINT_CLOUD_FORMAT: expected a string, number or true/false, '
        "got ['MID360']",
    "driver livox_mid360 node.outputs=['pointcloud']":
        'robots/tracer_mini/robot.yaml: sensors.imu: missing -- robots/_drivers/livox_mid360.yaml: node.outputs '
        'has no imu (the lidar livox_mid360 has no built-in IMU), so livox/imu, which super_lio and hdl read, does '
        'not exist; a robot with this lidar needs a separate IMU (sensors.imu)',
    "driver livox_mid360 node.id='hdl'":
        "robots/_drivers/livox_mid360.yaml: node.id: 'hdl' is already a node of the dataflow (hdl, super_lio, hdl, "
        'pose_fuser, loc_refine, loc_trust, cloud_to_scan, navcmd, goal_resume, astar_planner, pure_pursuit, '
        'cmd_gate, tracer, nav_logger)',
    'driver livox_mid360 nodes={}':
        'robots/_drivers/livox_mid360.yaml: nodes: unknown field (known: name, kind, implemented, config, node, '
        'bringup_link_param, double, point_format, chassis_contract_version, odom_type)',
    'unimplemented tracer_agilex':
        'robots/tracer_mini/robot.yaml: chassis.driver: driver tracer_agilex is not implemented '
        '(robots/_drivers/tracer_agilex.yaml: implemented: false)',
    'unimplemented livox_mid360':
        'robots/tracer_mini/robot.yaml: sensors.lidar.driver: driver livox_mid360 is not implemented '
        '(robots/_drivers/livox_mid360.yaml: implemented: false)',
    "names [('chassis__node_id', 'navcmd')]":
        "robots/tracer_mini/robot.yaml: chassis.node_id: 'navcmd' is already a node of the dataflow (livox, "
        'super_lio, hdl, pose_fuser, loc_refine, loc_trust, cloud_to_scan, navcmd, goal_resume, astar_planner, '
        'pure_pursuit, cmd_gate, navcmd, nav_logger)',
    "names [('chassis__node_id', 'a/b')]":
        "robots/tracer_mini/robot.yaml: chassis.node_id: 'a/b': only letters, digits and _-, not starting with a "
        'digit or -',
    "names [('apps_dir', '../x')]":
        "robots/tracer_mini/robot.yaml: apps_dir: '../x': only letters, digits and _.-, not starting with . or -",
    "names [('dataflow_name', 'tracer nav')]":
        "robots/tracer_mini/robot.yaml: dataflow_name: 'tracer nav': only letters, digits and _.-, not starting "
        'with . or -',
    'flow sim':
        "--flow: expected one of nav, mapping, localization, got 'sim'",
    'mapping relative map_dir':
        "--map-dir: expected an absolute directory path, got 'rel/dir'",
    'mapping with a site':
        '--site: a mapping render has no site',
    'localization relative log_dir':
        "--log-dir: expected an absolute directory path, got 'x'",
    'rig without imu nav':
        'robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- robots/_drivers/rslidar_helios16p.yaml: '
        'node.outputs has no imu (the lidar rslidar_helios16p has no built-in IMU), so rslidar/imu, which '
        'super_lio and hdl read, does not exist; a robot with this lidar needs a separate IMU (sensors.imu)',
    'rig without imu localization':
        'robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- robots/_drivers/rslidar_helios16p.yaml: '
        'node.outputs has no imu (the lidar rslidar_helios16p has no built-in IMU), so rslidar/imu, which '
        'super_lio and hdl read, does not exist; a robot with this lidar needs a separate IMU (sensors.imu)',
    'rig without imu mapping':
        'robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- robots/_drivers/rslidar_helios16p.yaml: '
        'node.outputs has no imu (the lidar rslidar_helios16p has no built-in IMU), so rslidar/imu, which '
        'super_lio and hdl read, does not exist; a robot with this lidar needs a separate IMU (sensors.imu)',
    'xyzi nav':
        'robots/xyzi_bot/robot.yaml: sensors.lidar.driver: xyzi_lidar declares point_format XYZI, which '
        'super_lio_dora (the odometry of every flow) cannot use: it needs a per-point time to deskew each scan '
        "(XYZI carries none); make the lidar node output one of ['MID360', 'XYZITRR']",
    'xyzi localization':
        'robots/xyzi_bot/robot.yaml: sensors.lidar.driver: xyzi_lidar declares point_format XYZI, which '
        'super_lio_dora (the odometry of every flow) cannot use: it needs a per-point time to deskew each scan '
        "(XYZI carries none); make the lidar node output one of ['MID360', 'XYZITRR']",
    'xyzi mapping':
        'robots/xyzi_bot/robot.yaml: sensors.lidar.driver: xyzi_lidar declares point_format XYZI, which '
        'super_lio_dora (the odometry of every flow) cannot use: it needs a per-point time to deskew each scan '
        "(XYZI carries none); make the lidar node output one of ['MID360', 'XYZITRR']",
}

CONFIG_ERRORS = {
    'rig without imu nav':
        'robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- robots/_drivers/rslidar_helios16p.yaml: '
        'node.outputs has no imu (the lidar rslidar_helios16p has no built-in IMU), so rslidar/imu, which '
        'super_lio and hdl read, does not exist; a robot with this lidar needs a separate IMU (sensors.imu)',
    'rig without imu localization':
        'robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- robots/_drivers/rslidar_helios16p.yaml: '
        'node.outputs has no imu (the lidar rslidar_helios16p has no built-in IMU), so rslidar/imu, which '
        'super_lio and hdl read, does not exist; a robot with this lidar needs a separate IMU (sensors.imu)',
    'rig without imu mapping':
        'robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- robots/_drivers/rslidar_helios16p.yaml: '
        'node.outputs has no imu (the lidar rslidar_helios16p has no built-in IMU), so rslidar/imu, which '
        'super_lio and hdl read, does not exist; a robot with this lidar needs a separate IMU (sensors.imu)',
    'xyzi nav':
        'robots/xyzi_bot/robot.yaml: sensors.lidar.driver: xyzi_lidar declares point_format XYZI, which '
        'super_lio_dora (the odometry of every flow) cannot use: it needs a per-point time to deskew each scan '
        "(XYZI carries none); make the lidar node output one of ['MID360', 'XYZITRR']",
    'xyzi mapping':
        'robots/xyzi_bot/robot.yaml: sensors.lidar.driver: xyzi_lidar declares point_format XYZI, which '
        'super_lio_dora (the odometry of every flow) cannot use: it needs a per-point time to deskew each scan '
        "(XYZI carries none); make the lidar node output one of ['MID360', 'XYZITRR']",
    'override modules.pure_pursuit.max_angular_vel':
        'robots/tracer_mini/robot.yaml: modules.pure_pursuit.max_angular_vel: is derived from the profile; set '
        'kinematics.max_angular instead',
    'override modules.cmd_gate.max_vx':
        'robots/tracer_mini/robot.yaml: modules.cmd_gate.max_vx: is derived from the profile; set '
        'kinematics.max_linear instead',
    'override modules.hdl.transform.lidar_to_base_link':
        'robots/tracer_mini/robot.yaml: modules.hdl.transform.lidar_to_base_link: is derived from the profile; set '
        'sensors.lidar.mount instead',
    'override modules.super_lio.lio.extrinsic.odom_robo':
        'robots/tracer_mini/robot.yaml: modules.super_lio.lio.extrinsic.odom_robo: is derived from the profile; '
        'set sensors.lidar.mount / sensors.lidar.imu_in_lidar instead',
    'override modules.astar_planner.robot_radius':
        'robots/tracer_mini/robot.yaml: modules.astar_planner.robot_radius: is derived from the profile; set '
        'base.footprint instead',
    'override modules.loc_refine.map_pcd':
        "robots/tracer_mini/robot.yaml: modules.loc_refine.map_pcd: is derived from the profile; set the site's "
        'map.pcd (the dataflow passes it in env MAP_PCD) instead',
    'override chassis.params.max_v':
        'robots/tracer_mini/robot.yaml: chassis.params.max_v: is derived from the profile; set '
        'kinematics.max_linear instead',
    'other planner tracer':
        "robots/tracer_mini/robot.yaml: modules.hybrid_astar: this robot's planner is astar_planner "
        '(kinematics.type: differential); set modules.astar_planner instead',
    'other planner hunter':
        "robots/hunter_se/robot.yaml: modules.astar_planner: this robot's planner is hybrid_astar "
        '(kinematics.type: ackermann); set modules.hybrid_astar instead',
    'mapping map_dir None':
        '--map-dir: expected an absolute directory path, got None',
    "mapping map_dir 'relative/dir'":
        "--map-dir: expected an absolute directory path, got 'relative/dir'",
    "mapping map_dir '/a\\nb'":
        "--map-dir: expected an absolute directory path, got '/a\\nb'",
    'ackermann key on a differential robot replan_at_cusp':
        'robots/tracer_mini/robot.yaml: modules.pure_pursuit.replan_at_cusp: only an Ackermann robot '
        '(kinematics.type: ackermann) has this key',
    'ackermann key on a differential robot publish_phase':
        'robots/tracer_mini/robot.yaml: modules.pure_pursuit.publish_phase: only an Ackermann robot '
        '(kinematics.type: ackermann) has this key',
    'ackermann key on a differential robot cusp_dwell_s':
        'robots/tracer_mini/robot.yaml: modules.pure_pursuit.cusp_dwell_s: only an Ackermann robot '
        '(kinematics.type: ackermann) has this key',
    'hunter_se ackermann key of another kind nav':
        'robots/hunter_se/robot.yaml: modules.pure_pursuit.cusp_latch: expected true/false as in '
        'modules/planner/local_planner/pure_pursuit_dora/config/pure_pursuit_default.json, got 1',
    'hunter_se ackermann key of another kind localization':
        'robots/hunter_se/robot.yaml: modules.pure_pursuit.cusp_latch: expected true/false as in '
        'modules/planner/local_planner/pure_pursuit_dora/config/pure_pursuit_default.json, got 1',
    'hunter_se modules.hybrid_astar.start_escape_footprint':
        'robots/hunter_se/robot.yaml: modules.hybrid_astar.start_escape_footprint: is derived from the profile; '
        'set base.footprint / base.stop_zone_margin instead',
    'ref_ackermann modules.hybrid_astar.start_escape_footprint':
        'robots/ref_ackermann/robot.yaml: modules.hybrid_astar.start_escape_footprint: is derived from the '
        'profile; set base.footprint / base.stop_zone_margin instead',
    'hunter_se modules.pure_pursuit.self_filter':
        'robots/hunter_se/robot.yaml: modules.pure_pursuit.self_filter: is derived from the profile; set '
        'base.footprint / obstacles.self_filter_margin instead',
    'tracer_mini with self_filter_margin modules.pure_pursuit.self_filter':
        'robots/tracer_mini/robot.yaml: modules.pure_pursuit.self_filter: is derived from the profile; set '
        'base.footprint / obstacles.self_filter_margin instead',
    'hunter_se without self_filter_margin modules.pure_pursuit.self_filter':
        'robots/hunter_se/robot.yaml: modules.pure_pursuit.self_filter: unknown key '
        '(modules/planner/local_planner/pure_pursuit_dora/config/pure_pursuit_default.json has no such key)',
    'tracer_mini modules.pure_pursuit.self_filter':
        'robots/tracer_mini/robot.yaml: modules.pure_pursuit.self_filter: unknown key '
        '(modules/planner/local_planner/pure_pursuit_dora/config/pure_pursuit_default.json has no such key)',
}

CLI_ERRORS = {
    "driver tracer_agilex node.restart_polcy='on-failure'":
        'render.py: robots/_drivers/tracer_agilex.yaml: node.restart_polcy: unknown field (known: id, path, '
        'restart_policy, restart_delay, max_restart_delay, args, env, inputs, outputs)',
    "driver tracer_agilex node.id='tracer'":
        "render.py: robots/_drivers/tracer_agilex.yaml: node.id: the chassis node's id is the robot profile's "
        'chassis.node_id; leave it out',
    'driver tracer_agilex node.path=None':
        'render.py: robots/_drivers/tracer_agilex.yaml: node.path: missing required field',
    "driver tracer_agilex node.outputs=['odom']":
        "render.py: robots/_drivers/tracer_agilex.yaml: node.outputs: the dataflow's input navcmd.chassis needs "
        "tracer/state, which the driver's node does not output",
    "driver tracer_agilex node.inputs.cmd_vel='cmd_gate'":
        'render.py: robots/_drivers/tracer_agilex.yaml: node.inputs.cmd_vel: expected <node>/<output> or '
        "dora/timer/millis/<n>, got 'cmd_gate'",
    "driver tracer_agilex node.inputs.cmd_vel='cmd_gate/cmd_vell'":
        'render.py: robots/_drivers/tracer_agilex.yaml: node.inputs.cmd_vel: cmd_gate/cmd_vell is not an output of '
        'the dataflow',
    "driver tracer_agilex node.restart_policy='sometimes'":
        "render.py: robots/_drivers/tracer_agilex.yaml: node.restart_policy: expected one of ['never', "
        "'on-failure', 'always'], got 'sometimes'",
    "driver tracer_agilex node.args='@GENN@/chassis.json'":
        'render.py: robots/_drivers/tracer_agilex.yaml: node.args: unknown placeholder @GENN@ (known: @CHASSIS@, '
        '@GEN@, @IMU@, @LIDAR@, @PLANNER_CONFIG@, @PLANNER_PATH@)',
    'driver livox_mid360 node.id=None':
        "render.py: robots/_drivers/livox_mid360.yaml: node.id: expected the lidar node's id (letters, digits, _ "
        'and -), got None',
    "driver livox_mid360 node.env.POINT_CLOUD_FORMAT=['MID360']":
        'render.py: robots/_drivers/livox_mid360.yaml: node.env.POINT_CLOUD_FORMAT: expected a string, number or '
        "true/false, got ['MID360']",
    "driver livox_mid360 node.outputs=['pointcloud']":
        'render.py: robots/tracer_mini/robot.yaml: sensors.imu: missing -- robots/_drivers/livox_mid360.yaml: '
        'node.outputs has no imu (the lidar livox_mid360 has no built-in IMU), so livox/imu, which super_lio and '
        'hdl read, does not exist; a robot with this lidar needs a separate IMU (sensors.imu)',
    "driver livox_mid360 node.id='hdl'":
        "render.py: robots/_drivers/livox_mid360.yaml: node.id: 'hdl' is already a node of the dataflow (hdl, "
        'super_lio, hdl, pose_fuser, loc_refine, loc_trust, cloud_to_scan, navcmd, goal_resume, astar_planner, '
        'pure_pursuit, cmd_gate, tracer, nav_logger)',
    'driver livox_mid360 nodes={}':
        'render.py: robots/_drivers/livox_mid360.yaml: nodes: unknown field (known: name, kind, implemented, '
        'config, node, bringup_link_param, double, point_format, chassis_contract_version, odom_type)',
    'unimplemented tracer_agilex':
        'render.py: robots/tracer_mini/robot.yaml: chassis.driver: driver tracer_agilex is not implemented '
        '(robots/_drivers/tracer_agilex.yaml: implemented: false)',
    'unimplemented livox_mid360':
        'render.py: robots/tracer_mini/robot.yaml: sensors.lidar.driver: driver livox_mid360 is not implemented '
        '(robots/_drivers/livox_mid360.yaml: implemented: false)',
    "names [('chassis__node_id', 'navcmd')]":
        "render.py: robots/tracer_mini/robot.yaml: chassis.node_id: 'navcmd' is already a node of the dataflow "
        '(livox, super_lio, hdl, pose_fuser, loc_refine, loc_trust, cloud_to_scan, navcmd, goal_resume, '
        'astar_planner, pure_pursuit, cmd_gate, navcmd, nav_logger)',
    "names [('chassis__node_id', 'a/b')]":
        "render.py: robots/tracer_mini/robot.yaml: chassis.node_id: 'a/b': only letters, digits and _-, not "
        'starting with a digit or -',
    "names [('apps_dir', '../x')]":
        "render.py: robots/tracer_mini/robot.yaml: apps_dir: '../x': only letters, digits and _.-, not starting "
        'with . or -',
    "names [('dataflow_name', 'tracer nav')]":
        "render.py: robots/tracer_mini/robot.yaml: dataflow_name: 'tracer nav': only letters, digits and _.-, not "
        'starting with . or -',
    'mapping without --map-dir':
        'render.py: error: --flow mapping needs --map-dir DIR (an absolute directory for the map)',
    'mapping relative --map-dir':
        "render.py: --map-dir: expected an absolute directory path, got 'rel/dir'",
    'localization without --site':
        'render.py: error: the following arguments are required: --site',
    'mapping --configs-only':
        'render.py: error: --configs-only does not go with --flow mapping (that flow renders its dataflow and the '
        'configs it needs together)',
    'localization --configs-only':
        'render.py: error: --configs-only does not go with --flow localization (that flow renders its dataflow and '
        'the configs it needs together)',
    'nav with --map-dir':
        'render.py: error: --map-dir goes with --flow mapping only',
    'mapping with --site':
        'render.py: error: --site: not with --flow mapping (no site exists before a map is made)',
    'localization relative --log-dir':
        "render.py: --log-dir: expected an absolute directory path, got 'logs'",
    'rig without imu nav':
        'render.py: robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- '
        'robots/_drivers/rslidar_helios16p.yaml: node.outputs has no imu (the lidar rslidar_helios16p has no '
        'built-in IMU), so rslidar/imu, which super_lio and hdl read, does not exist; a robot with this lidar '
        'needs a separate IMU (sensors.imu)',
    'rig without imu localization':
        'render.py: robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- '
        'robots/_drivers/rslidar_helios16p.yaml: node.outputs has no imu (the lidar rslidar_helios16p has no '
        'built-in IMU), so rslidar/imu, which super_lio and hdl read, does not exist; a robot with this lidar '
        'needs a separate IMU (sensors.imu)',
    'rig without imu mapping':
        'render.py: robots/sensor_rig_helios_wit/robot.yaml: sensors.imu: missing -- '
        'robots/_drivers/rslidar_helios16p.yaml: node.outputs has no imu (the lidar rslidar_helios16p has no '
        'built-in IMU), so rslidar/imu, which super_lio and hdl read, does not exist; a robot with this lidar '
        'needs a separate IMU (sensors.imu)',
}

DATAFLOW_DELTAS = {
    'gateway': [
        '@@ -164,0 +165,12 @@',
        '+  - id: nav_api_zenoh',
        '+    path: @CORE@/modules/interface/nav_api_zenoh/nav_api_zenoh.py',
        '+    restart_policy: on-failure',
        '+    restart_delay: 1.0',
        '+    max_restart_delay: 10.0',
        '+    env:',
        '+      NAV_ROBOT_ID: hunter',
        '+      NAV_ZENOH_LISTEN: tcp/0.0.0.0:7460,tcp/127.0.0.1:7460',
        '+      NAV_ZENOH_TOKEN_FILE: ~/.config/dora-nav/nav_api_token',
        "+      NAV_ZENOH_MAX_GOAL_PER_S: '2.0'",
        '+    inputs:',
        '+      tick: dora/timer/millis/1000',
    ],
    'chassis-id': [
        '@@ -75 +75 @@',
        '-      chassis: tracer/state',
        '+      chassis: base/state',
        '@@ -118 +118 @@',
        '-      chassis: tracer/state',
        '+      chassis: base/state',
        '@@ -122 +122 @@',
        '-  - id: tracer',
        '+  - id: base',
        '@@ -146 +146 @@',
        '-      chassis_state: tracer/state',
        '+      chassis_state: base/state',
    ],
    'tracer-log-dir': [
        '@@ -69,0 +70,2 @@',
        '+    env:',
        '+      NAV_LOG_DIR: /data/logs/loc',
    ],
    'rig-log-dir': [
        '@@ -77 +77 @@',
        '-      NAV_LOG_DIR: ~/nvme/rig_nav/dora_logs',
        '+      NAV_LOG_DIR: /data/logs/loc',
    ],
    'nav-log-dir': [
        '@@ -137 +137 @@',
        '-      NAV_LOG_DIR: ~/nvme/go2_nav/dora_logs',
        '+      NAV_LOG_DIR: /data/logs/nav',
    ],
    'plan4 tracer_mini both-ports': [
        '@@ -68,0 +69,2 @@',
        '+      NAV_COMMAND_PORT: "19998"',
        '+      NAV_API_PORT: "19999"',
    ],
    'plan4 tracer_mini operator-port': [
        '@@ -68,0 +69 @@',
        '+      NAV_COMMAND_PORT: "19998"',
    ],
    'plan4 tracer_mini gateway-app-port': [
        '@@ -68,0 +69 @@',
        '+      NAV_API_PORT: "19999"',
        '@@ -152,0 +154,13 @@',
        '+  - id: nav_api_zenoh',
        '+    path: @CORE@/modules/interface/nav_api_zenoh/nav_api_zenoh.py',
        '+    restart_policy: on-failure',
        '+    restart_delay: 1.0',
        '+    max_restart_delay: 10.0',
        '+    env:',
        '+      NAV_ROBOT_ID: tracer',
        '+      NAV_ZENOH_LISTEN: tcp/0.0.0.0:7460',
        '+      NAV_ZENOH_TOKEN_FILE: ~/.config/dora-nav/nav_api_token',
        "+      NAV_ZENOH_MAX_GOAL_PER_S: '2.0'",
        "+      NAV_API_PORT: '19999'",
        '+    inputs:',
        '+      tick: dora/timer/millis/1000',
    ],
    'plan4 hunter_se both-ports': [
        '@@ -74,0 +75,2 @@',
        '+      NAV_COMMAND_PORT: "19998"',
        '+      NAV_API_PORT: "19999"',
    ],
    'plan4 hunter_se operator-port': [
        '@@ -74,0 +75 @@',
        '+      NAV_COMMAND_PORT: "19998"',
    ],
    'plan4 hunter_se gateway-app-port': [
        '@@ -74,0 +75 @@',
        '+      NAV_API_PORT: "19999"',
        '@@ -164,0 +166,13 @@',
        '+  - id: nav_api_zenoh',
        '+    path: @CORE@/modules/interface/nav_api_zenoh/nav_api_zenoh.py',
        '+    restart_policy: on-failure',
        '+    restart_delay: 1.0',
        '+    max_restart_delay: 10.0',
        '+    env:',
        '+      NAV_ROBOT_ID: hunter',
        '+      NAV_ZENOH_LISTEN: tcp/0.0.0.0:7460',
        '+      NAV_ZENOH_TOKEN_FILE: ~/.config/dora-nav/nav_api_token',
        "+      NAV_ZENOH_MAX_GOAL_PER_S: '2.0'",
        "+      NAV_API_PORT: '19999'",
        '+    inputs:',
        '+      tick: dora/timer/millis/1000',
    ],
}

CONFIG_DELTAS = {
    'tracer_mini margins nav': {
        'pure_pursuit.json': [
            '@@ -44,2 +44,2 @@',
            '-      0.19,',
            '-      0.3',
            '+      0.29,',
            '+      0.4',
            '@@ -48,2 +48,2 @@',
            '-      0.19,',
            '-      -0.3',
            '+      0.29,',
            '+      -0.4',
            '@@ -52,2 +52,2 @@',
            '-      -0.41,',
            '-      -0.3',
            '+      -0.51,',
            '+      -0.4',
            '@@ -56,2 +56,2 @@',
            '-      -0.41,',
            '-      0.3',
            '+      -0.51,',
            '+      0.4',
        ],
    },
    'tracer_mini margins localization': {
        'pure_pursuit.json': [
            '@@ -44,2 +44,2 @@',
            '-      0.19,',
            '-      0.3',
            '+      0.29,',
            '+      0.4',
            '@@ -48,2 +48,2 @@',
            '-      0.19,',
            '-      -0.3',
            '+      0.29,',
            '+      -0.4',
            '@@ -52,2 +52,2 @@',
            '-      -0.41,',
            '-      -0.3',
            '+      -0.51,',
            '+      -0.4',
            '@@ -56,2 +56,2 @@',
            '-      -0.41,',
            '-      0.3',
            '+      -0.51,',
            '+      0.4',
        ],
    },
    'tracer_mini max-reverse nav': {
        'cmd_gate.json': [
            '@@ -5,0 +6 @@',
            '+  "min_vx": -0.2,',
        ],
    },
    'tracer_mini max-reverse localization': {
        'cmd_gate.json': [
            '@@ -5,0 +6 @@',
            '+  "min_vx": -0.2,',
        ],
    },
    'tracer_mini obstacle-angles nav': {
        'cloud_to_scan.json': [
            '@@ -2,0 +3,2 @@',
            '+  "angle_max": 2.0,',
            '+  "angle_min": -2.0,',
        ],
    },
    'tracer_mini obstacle-angles localization': {
        'cloud_to_scan.json': [
            '@@ -2,0 +3,2 @@',
            '+  "angle_max": 2.0,',
            '+  "angle_min": -2.0,',
        ],
    },
    'hunter_se margins nav': {
        'hybrid_astar.json': [
            '@@ -12,2 +12,2 @@',
            '-      0.82,',
            '-      0.47',
            '+      0.97,',
            '+      0.62',
            '@@ -16,2 +16,2 @@',
            '-      0.82,',
            '-      -0.47',
            '+      0.97,',
            '+      -0.62',
            '@@ -20,2 +20,2 @@',
            '-      -0.3,',
            '-      -0.47',
            '+      -0.45,',
            '+      -0.62',
            '@@ -24,2 +24,2 @@',
            '-      -0.3,',
            '-      0.47',
            '+      -0.45,',
            '+      0.62',
            '@@ -47,2 +47,2 @@',
            '-      0.77,',
            '-      0.42',
            '+      0.87,',
            '+      0.52',
            '@@ -51,2 +51,2 @@',
            '-      0.77,',
            '-      -0.42',
            '+      0.87,',
            '+      -0.52',
            '@@ -55,2 +55,2 @@',
            '-      -0.25,',
            '-      -0.42',
            '+      -0.35,',
            '+      -0.52',
            '@@ -59,2 +59,2 @@',
            '-      -0.25,',
            '-      0.42',
            '+      -0.35,',
            '+      0.52',
        ],
        'pure_pursuit.json': [
            '@@ -82,2 +82,2 @@',
            '-      0.77,',
            '-      0.42',
            '+      0.87,',
            '+      0.52',
            '@@ -86,2 +86,2 @@',
            '-      0.77,',
            '-      -0.42',
            '+      0.87,',
            '+      -0.52',
            '@@ -90,2 +90,2 @@',
            '-      -0.25,',
            '-      -0.42',
            '+      -0.35,',
            '+      -0.52',
            '@@ -94,2 +94,2 @@',
            '-      -0.25,',
            '-      0.42',
            '+      -0.35,',
            '+      0.52',
        ],
    },
    'hunter_se margins localization': {
        'hybrid_astar.json': [
            '@@ -12,2 +12,2 @@',
            '-      0.82,',
            '-      0.47',
            '+      0.97,',
            '+      0.62',
            '@@ -16,2 +16,2 @@',
            '-      0.82,',
            '-      -0.47',
            '+      0.97,',
            '+      -0.62',
            '@@ -20,2 +20,2 @@',
            '-      -0.3,',
            '-      -0.47',
            '+      -0.45,',
            '+      -0.62',
            '@@ -24,2 +24,2 @@',
            '-      -0.3,',
            '-      0.47',
            '+      -0.45,',
            '+      0.62',
            '@@ -47,2 +47,2 @@',
            '-      0.77,',
            '-      0.42',
            '+      0.87,',
            '+      0.52',
            '@@ -51,2 +51,2 @@',
            '-      0.77,',
            '-      -0.42',
            '+      0.87,',
            '+      -0.52',
            '@@ -55,2 +55,2 @@',
            '-      -0.25,',
            '-      -0.42',
            '+      -0.35,',
            '+      -0.52',
            '@@ -59,2 +59,2 @@',
            '-      -0.25,',
            '-      0.42',
            '+      -0.35,',
            '+      0.52',
        ],
        'pure_pursuit.json': [
            '@@ -82,2 +82,2 @@',
            '-      0.77,',
            '-      0.42',
            '+      0.87,',
            '+      0.52',
            '@@ -86,2 +86,2 @@',
            '-      0.77,',
            '-      -0.42',
            '+      0.87,',
            '+      -0.52',
            '@@ -90,2 +90,2 @@',
            '-      -0.25,',
            '-      -0.42',
            '+      -0.35,',
            '+      -0.52',
            '@@ -94,2 +94,2 @@',
            '-      -0.25,',
            '-      0.42',
            '+      -0.35,',
            '+      0.52',
        ],
    },
    'hunter_se max-reverse nav': {
    },
    'hunter_se max-reverse localization': {
    },
    'hunter_se obstacle-angles nav': {
        'cloud_to_scan.json': [
            '@@ -2,0 +3,2 @@',
            '+  "angle_max": 2.0,',
            '+  "angle_min": -2.0,',
        ],
    },
    'hunter_se obstacle-angles localization': {
        'cloud_to_scan.json': [
            '@@ -2,0 +3,2 @@',
            '+  "angle_max": 2.0,',
            '+  "angle_min": -2.0,',
        ],
    },
    'hunter_se ackermann-tuning nav': {
        'pure_pursuit.json': [
            '@@ -6 +6 @@',
            '-  "cusp_dwell_s": 0.5,',
            '+  "cusp_dwell_s": 0.8,',
            '@@ -18 +18 @@',
            '-  "final_heading_replans": 3,',
            '+  "final_heading_replans": 1,',
            '@@ -55 +55 @@',
            '-  "replan_at_cusp": true,',
            '+  "replan_at_cusp": false,',
        ],
    },
    'hunter_se ackermann-tuning localization': {
        'pure_pursuit.json': [
            '@@ -6 +6 @@',
            '-  "cusp_dwell_s": 0.5,',
            '+  "cusp_dwell_s": 0.8,',
            '@@ -18 +18 @@',
            '-  "final_heading_replans": 3,',
            '+  "final_heading_replans": 1,',
            '@@ -55 +55 @@',
            '-  "replan_at_cusp": true,',
            '+  "replan_at_cusp": false,',
        ],
    },
    'go2_mid360 sim2d-realism nav': {
        'sim2d.json': [
            '@@ -2,0 +3,5 @@',
            '+  "actuator": {',
            '+    "latency_s": 0.1,',
            '+    "steer_zero_at_stop": true,',
            '+    "v_gain": 0.9',
            '+  },',
            '@@ -24,0 +30,5 @@',
            '+  "pose_error": {',
            '+    "drift_xy": 0.025,',
            '+    "seed": 3,',
            '+    "tau_s": 1.0',
            '+  },',
        ],
    },
    'hunter_se sim2d-realism nav': {
        'sim2d.json': [
            '@@ -2,0 +3,5 @@',
            '+  "actuator": {',
            '+    "latency_s": 0.1,',
            '+    "steer_zero_at_stop": true,',
            '+    "v_gain": 0.9',
            '+  },',
            '@@ -29,0 +35,5 @@',
            '+  "pose_error": {',
            '+    "drift_xy": 0.025,',
            '+    "seed": 3,',
            '+    "tau_s": 1.0',
            '+  },',
        ],
    },
    'ref_ackermann sim2d-realism nav': {
        'sim2d.json': [
            '@@ -2,0 +3,5 @@',
            '+  "actuator": {',
            '+    "latency_s": 0.1,',
            '+    "steer_zero_at_stop": true,',
            '+    "v_gain": 0.9',
            '+  },',
            '@@ -29,0 +35,5 @@',
            '+  "pose_error": {',
            '+    "drift_xy": 0.025,',
            '+    "seed": 3,',
            '+    "tau_s": 1.0',
            '+  },',
        ],
    },
    'sensor_rig_helios_wit sim2d-realism nav': {
        'sim2d.json': [
            '@@ -2,0 +3,5 @@',
            '+  "actuator": {',
            '+    "latency_s": 0.1,',
            '+    "steer_zero_at_stop": true,',
            '+    "v_gain": 0.9',
            '+  },',
            '@@ -24,0 +30,5 @@',
            '+  "pose_error": {',
            '+    "drift_xy": 0.025,',
            '+    "seed": 3,',
            '+    "tau_s": 1.0',
            '+  },',
        ],
    },
    'tracer_mini sim2d-realism nav': {
        'sim2d.json': [
            '@@ -2,0 +3,5 @@',
            '+  "actuator": {',
            '+    "latency_s": 0.1,',
            '+    "steer_zero_at_stop": true,',
            '+    "v_gain": 0.9',
            '+  },',
            '@@ -24,0 +30,5 @@',
            '+  "pose_error": {',
            '+    "drift_xy": 0.025,',
            '+    "seed": 3,',
            '+    "tau_s": 1.0',
            '+  },',
        ],
    },
    'tracer_mini self-filter-margin nav': {
        'cloud_to_scan.json': [
            '@@ -4,0 +5,18 @@',
            '+  "self_filter": [',
            '+    [',
            '+      0.14,',
            '+      0.25',
            '+    ],',
            '+    [',
            '+      0.14,',
            '+      -0.25',
            '+    ],',
            '+    [',
            '+      -0.36,',
            '+      -0.25',
            '+    ],',
            '+    [',
            '+      -0.36,',
            '+      0.25',
            '+    ]',
            '+  ],',
        ],
        'pure_pursuit.json': [
            '@@ -41,0 +42,18 @@',
            '+  "self_filter": [',
            '+    [',
            '+      0.14,',
            '+      0.25',
            '+    ],',
            '+    [',
            '+      0.14,',
            '+      -0.25',
            '+    ],',
            '+    [',
            '+      -0.36,',
            '+      -0.25',
            '+    ],',
            '+    [',
            '+      -0.36,',
            '+      0.25',
            '+    ]',
            '+  ],',
        ],
        'sim2d.json': [
            '@@ -24,0 +25,20 @@',
            '+  "scan": {',
            '+    "self_filter": [',
            '+      [',
            '+        0.14,',
            '+        0.25',
            '+      ],',
            '+      [',
            '+        0.14,',
            '+        -0.25',
            '+      ],',
            '+      [',
            '+        -0.36,',
            '+        -0.25',
            '+      ],',
            '+      [',
            '+        -0.36,',
            '+        0.25',
            '+      ]',
            '+    ]',
            '+  },',
        ],
    },
    'hunter_se no-self-filter-margin nav': {
        'cloud_to_scan.json': [
            '@@ -5,18 +4,0 @@',
            '-  "self_filter": [',
            '-    [',
            '-      0.72,',
            '-      0.37',
            '-    ],',
            '-    [',
            '-      0.72,',
            '-      -0.37',
            '-    ],',
            '-    [',
            '-      -0.2,',
            '-      -0.37',
            '-    ],',
            '-    [',
            '-      -0.2,',
            '-      0.37',
            '-    ]',
            '-  ],',
        ],
        'pure_pursuit.json': [
            '@@ -61,18 +60,0 @@',
            '-  "self_filter": [',
            '-    [',
            '-      0.72,',
            '-      0.37',
            '-    ],',
            '-    [',
            '-      0.72,',
            '-      -0.37',
            '-    ],',
            '-    [',
            '-      -0.2,',
            '-      -0.37',
            '-    ],',
            '-    [',
            '-      -0.2,',
            '-      0.37',
            '-    ]',
            '-  ],',
        ],
        'sim2d.json': [
            '@@ -30,20 +29,0 @@',
            '-  "scan": {',
            '-    "self_filter": [',
            '-      [',
            '-        0.72,',
            '-        0.37',
            '-      ],',
            '-      [',
            '-        0.72,',
            '-        -0.37',
            '-      ],',
            '-      [',
            '-        -0.2,',
            '-        -0.37',
            '-      ],',
            '-      [',
            '-        -0.2,',
            '-        0.37',
            '-      ]',
            '-    ]',
            '-  },',
        ],
    },
    'hunter_se sim2d-self-points nav': {
        'sim2d.json': [
            '@@ -49,0 +50,9 @@',
            '+  "self_points": {',
            '+    "dropout": 0.5,',
            '+    "points": [',
            '+      [',
            '+        -0.16,',
            '+        -0.08',
            '+      ]',
            '+    ]',
            '+  },',
        ],
    },
    'hunter_se start-escape-off nav': {
        'hybrid_astar.json': [
            '@@ -63 +63 @@',
            '-  "start_escape_m": 1.0,',
            '+  "start_escape_m": 0.0,',
        ],
    },
}

ACKERMANN_DEFAULTS = {
    'pure_pursuit': {
        'cusp_dwell_s': 0.5,
        'cusp_tolerance': 0.03,
        'cusp_latch': True,
        'cusp_standstill_vel': 0.03,
        'standstill_timeout_s': 2.0,
        'progress_heading_rad': 0.17,
        'replan_at_cusp': True,
        'replan_timeout_s': 3.0,
        'replan_min_move_m': 0.05,
        'final_heading_replans': 3,
        'publish_phase': True,
        'carrot_extend': True,
        'feedback_tracking': True,
        'feedback_k_heading': 3.0,
        'feedback_k_lateral': 4.0,
        'feedback_preview_s': 0.4,
    },
}
