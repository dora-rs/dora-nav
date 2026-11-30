# 导航模块：角色、端口、模块描述

本文是 Dora Nav 模块机制的总览，版本 **v1**，日期 2026-11-29。设计依据：`docs/superpowers/specs/2026-11-29-nav-modules-design.md`。

核心是一个装配导航模块的运行时：核心管导航任务、模块之间的接线、控制权和安全；定位、障碍物、路径来源、跟踪器、传感器都是模块。每类模块实现一份契约，由机器人档案选择，由渲染器按描述接线。加一个新模块，是写一份描述、在档案里选它，不是改核心模板。模块可以放在核心里，也可以放在树外的包里，和底盘包一样。

相关文档：

- 机器人档案：`docs/ROBOT_PROFILE.md`
- 底盘契约：`docs/CHASSIS_CONTRACT.md`
- 定位契约：`docs/LOCALIZATION_CONTRACT.md`
- 传感器契约：`docs/SENSOR_CONTRACT.md`
- 导航接口：`docs/NAV_API.md`
- 端口类型注册表：`types/types.yaml`

## 名词

- **角色：** 一类模块在导航里的位置，比如定位、传感器、跟踪器。
- **契约：** 一个角色必须提供什么端口、什么频率、什么语义，以及怎么测。每份契约是一个有版本号的文档。
- **端口类型：** 一种数据的名字加版本，比如 `pose.map_base/v1`。注册表 `types/types.yaml` 写明编码、坐标系、时钟和单位。
- **模块：** 实现某个角色的一个或几个节点。
- **模块描述：** 一个 YAML 文件，写模块的节点、端口、配置和需求，推广自 `robots/_drivers/*.yaml`。
- **流程：** nav、mapping、localization 三种。流程决定哪些角色参与。
- **骨干：** navcmd、goal_resume、cmd_gate、底盘绑定、nav_logger、nav_api 网关。写在核心里，不能被模块替换；它们的端口也按角色绑定。

## 角色

| 角色 | 数量 | 提供的端口（类型） | 消费的端口 | 契约 | 状态 |
|---|---|---|---|---|---|
| `chassis` 底盘 | 1 | `state`、`odom`（可选） | `cmd_vel`、`arm`、`estop`、`tick` | `CHASSIS_CONTRACT.md` v1 | 已有，不改 |
| `sensor` 传感器 | 多个，按名字 | 按种类：`cloud.<格式>/v1`、`scan.sensor/v1`、`imu/v1`；以后加 `image.*` | 无 | `SENSOR_CONTRACT.md` v1 | 已写 |
| `localization` 定位 | 1 | `localization.pose`、`.trust`、`.state`，可选 `.map_odom`、`.initialpose_auto` | 它需要的传感器端口、可选的底盘 `odom`、`task.initialpose`；场地资源 | `LOCALIZATION_CONTRACT.md` v1 | 已写 |
| `mapper` 建图器（mapping 流程用） | 1 | 结束时写出地图文件（声明类型：`pcd`、`pbstream`、`grid_yaml`…） | 传感器、可选的 `odom` | `LOCALIZATION_CONTRACT.md` 的"建图"一节 | 已写 |
| `obstacle` 障碍物 | 1（以后可多个） | `obstacle.scan`：`scan.base/v1`，base_footprint 坐标系 | 传感器端口 | `SENSOR_CONTRACT.md` 的"障碍物扫描"一节 | 已写 |
| `world_model` 世界模型 | 多个 | `grid.costmap/v1`，以后加 gridmap、esdf、semantic 等（类型还没登记） | 位姿、障碍物、传感器 | 以后 | 只定端口名 |
| `path_source` 路径来源 | 多个（现在只有一个） | `path/v1`（带 goal_id），可选 `path_source.plan_info` | `task.goal`（按 `kind` 分）、位姿、障碍物或世界模型 | 以后 | 只定端口名 |
| `tracker` 跟踪器 | 1 | `tracker.cmd_vel`、`tracker.goal_status`，可选 `.replan`、`.phase` | `path`、位姿、障碍物、`cancel` | 以后 | 只定端口名 |
| 骨干 | 固定 | `task.goal`、`task.initialpose`、`gate.*`、`navcmd.*` | 上面这些角色 | `NAV_API.md`，以及本文 | 按角色绑定 |

骨干分成四个角色，对应四个核心描述（决定 1，见下）：

| 骨干角色 | 节点 | 提供 |
|---|---|---|
| `spine.navcmd` | navcmd | `task.initialpose`、`navcmd.goal`、`navcmd.arm`、`navcmd.estop`、`navcmd.cancel_request` |
| `spine.resume` | goal_resume | `task.goal` |
| `spine.gate` | cmd_gate | `gate.cmd_vel`、`gate.state`、`gate.cancel` |
| `spine.logger` | nav_logger（黑匣子） | 无 |

## 安全规则

核心检查，渲染时报错（L0 `static.safety_wiring`）：

1. **只有跟踪器的 `cmd_vel` 进 cmd_gate**，只有 cmd_gate 的输出进底盘。没有哪个模块能直接连底盘的 `cmd_vel`、`arm`、`estop`。
2. **`arm`、`estop`、`release` 只从骨干（navcmd）出来。** 模块的描述里不能声明消费它们，也不能声明产生它们。
3. **学习型策略不例外。**
   - 输出轨迹的（比如 NavDP 的轨迹模式）是路径来源，经过跟踪器。
   - 直接输出速度的，是一个跟踪器模块，照样经过 cmd_gate。
   - 无论哪种，模块都拿不到武装权。
4. **每个角色端口最多一个生产者**，除非它属于多实例角色；多实例的端口由消费者按实例名选。

## 端口命名

- 角色端口写成 `<角色>.<名字>`，比如 `localization.pose`、`obstacle.scan`、`tracker.cmd_vel`、`gate.state`。
- 传感器槽位端口写成 `sensor.<槽位>.<输出>`，比如 `sensor.lidar3d.cloud`、`sensor.imu.imu`（"传感器槽位"一节）。
- 底盘端口是 `chassis.state`、`chassis.odom`。
- `odom.*`、`cloud.*`、`viz.*` 这几组是模块提供给观察者（黑匣子、Studio 桥）和别的模块的端口，不是某份契约的一部分。

**类型都是具体的，不用通配：**

- 每个输出在描述里声明一个具体类型（`type:`）；
- 每个输入声明它接受的具体类型清单（`accepts:`）；
- 渲染时按"输出的类型在输入的清单里"检查（L0 `static.types`）。
- 只看角色名、或者用 `cloud.*` 这种通配都不算数。例：super_lio 只解析 MID360 和 XYZITRR，所以它的点云输入写 `accepts: [cloud.MID360/v1, cloud.XYZITRR/v1]`；接一个 XYZI 雷达，渲染时就报错，不会等到运行时才被丢掉。
- 版本规则：v1 一旦发布，不改字段的意义，JSON 可以加可选字段；二进制布局一变，就是 v2。
- 包可以加类型，但名字要带包的前缀。核心的契约只引用核心类型。

### 核心目录的端口

下表是核心目录里的模块用到的全部端口，括号里是角色和参与的流程。"节点/输出"是端口在描述里的来源。

| 模块（角色；流程） | 端口 | 节点/输出 | 类型 |
|---|---|---|---|
| `lio3d_hdl`（`localization`；nav、localization） | `localization.pose` | pose_fuser/map_base | `pose.map_base/v1` |
| | `localization.trust` | loc_trust/status | `loc.trust/v1` |
| | `localization.state` | loc_refine/state | `loc.state/v1` |
| | `localization.map_odom` | pose_fuser/map_odom | `pose.map_odom/v1` |
| | `odom.lio` | super_lio/odom | `odom.lio/v1` |
| | `cloud.body` | super_lio/cloud_body | `cloud.XYZI/v1` |
| | `viz.cloud` | super_lio/cloud_body | `cloud.XYZI/v1` |
| `super_lio_map`（`mapper`；mapping） | `odom.lio` | super_lio/odom | `odom.lio/v1` |
| `cloud_to_scan`（`obstacle`；nav） | `obstacle.scan` | cloud_to_scan/scan | `scan.base/v1` |
| | 输入 | 端口 `cloud.body` | `cloud.XYZI/v1` |
| `astar_planner`、`hybrid_astar`（`path_source`；nav；节点 id 都是 `astar_planner`） | `path_source.path` | astar_planner/path | `path/v1` |
| | `viz.costmap` | astar_planner/costmap | `grid.costmap/v1` |
| `hybrid_astar`（只有 Ackermann 机器人） | `path_source.plan_info` | astar_planner/plan_info | `plan_info/v1` |
| | 输入（只有 Ackermann 机器人，可选） | 端口 `tracker.replan` | `replan_request/v1` |
| `pure_pursuit`（`tracker`；nav） | `tracker.cmd_vel` | pure_pursuit/cmd_vel | `cmd_vel/v1` |
| | `tracker.goal_status` | pure_pursuit/goal_status | `goal_status/v1` |
| | `tracker.replan`（只有 Ackermann 机器人） | pure_pursuit/replan | `replan_request/v1` |
| | `tracker.phase`（只有 Ackermann 机器人） | pure_pursuit/phase | `tracker.phase/v1` |
| `spine/navcmd`（`spine.navcmd`；nav、localization） | `task.initialpose` | navcmd/initialpose | `initialpose/v1` |
| | `navcmd.goal` | navcmd/goal | `goal/v1` |
| | `navcmd.arm` | navcmd/arm | `arm/v1` |
| | `navcmd.estop` | navcmd/estop | `estop/v1` |
| | `navcmd.cancel_request` | navcmd/cancel_request | `cancel_request/v1` |
| `spine/goal_resume`（`spine.resume`；nav） | `task.goal` | goal_resume/goal | `goal/v1` |
| `spine/cmd_gate`（`spine.gate`；nav） | `gate.cmd_vel` | cmd_gate/cmd_vel | `cmd_vel/v1` |
| | `gate.state` | cmd_gate/state | `gate.state/v1` |
| | `gate.cancel` | cmd_gate/cancel | `gate.cancel/v1` |
| `spine/nav_logger`（`spine.logger`；所有流程） | 无 | | |
| 旧驱动描述（底盘） | `chassis.state` | 底盘节点/state | `chassis.state/v1` |
| | `chassis.odom`（驱动输出 odom 时） | 底盘节点/odom | `odom.wheel/v1` |
| 传感器槽位 | `sensor.<槽位>.<输出>` | 传感器实例的输出 | 按种类，见 `SENSOR_CONTRACT.md` |

槽位端口的例子：`sensor.lidar3d.cloud`、`sensor.imu.imu`。

## 模块描述

模块描述放在 `modules/_catalog/<模块名>.yaml`（核心），或者包里的同样位置，由 `dora_nav_package.yaml` 的 `provides: modules:` 列出。旧的 `robots/_drivers/<名字>.yaml` 照样作为模块描述读进来（"旧驱动描述的兼容"一节）。查找顺序：先包，后核心，同名报错。

### 字段

| 字段 | 必填 | 含义 |
|---|---|---|
| `module` | 是 | 名字，包内唯一，不能和核心重名 |
| `role` | 是 | 上面角色表里的一个；`also` 列出它还能当的角色 |
| `contract` | 按角色 | 实现的契约版本，键由角色定：`localization`、`mapper` 写 `{localization: N}`，`obstacle`、`sensor` 写 `{sensor: N}`，`chassis` 写 `{chassis: N}`，必填，键写错报错。`path_source`、`tracker`、`world_model` 还没有契约，不写或写 `{}`。骨干不写。版本要在核心支持的范围内 |
| `flows` | 是 | 参与哪些流程（nav、mapping、localization） |
| `requires` | 否 | 需要的传感器槽位（`slots`）、场地资源（`site`：列表对所有流程，或按流程写 `{nav: […], localization: […]}`，没写的流程不需要；资源是 `pcd`、`grid_yaml` 或某个 `bundles` 声明的类型） |
| `bundles` | 否 | 版本化地图包：`{<资源类型>: {files: [文件名…], provides: {grid_yaml: <文件名>}}}`。场地写 `map: {<资源类型>: <地图目录>/current}`；渲染器解析一次 `current`、核对清单（`bundle`、`bundle_version: 1`、每个文件的 sha256 和大小），占位符 `@MAP_<类型大写，. 和 - 换成 _>@` 取版本目录的绝对路径。`provides.grid_yaml` 指的文件在场地没写 `map.grid_yaml` 时当作栅格地图。核心代码不认任何具体的类型名 |
| `provides` | 是 | 角色端口 → `{from: 节点/输出, type: 具体类型}`；一个输出可以同时是好几个端口 |
| `observe` | 否 | 黑匣子要额外记录的输出：`{<黑匣子的输入名>: <节点/输出或提供的端口>}`；带条件的写成 `{from: …, when: …}`（"运动学条件"一节） |
| `nodes` | 是 | 节点块，键和模板里的节点块一样；外部输入写成 `{port: <角色端口或传感器槽位>, accepts: [具体类型…], queue_size?, optional?, flows?, when?}`；带条件的输出写成 `{name: <输出>, when: …}` |
| `config` | 否 | 每个调参名字一项：`node`、`gen`、`default`、`from_profile`、`required_params`、`extra_defaults`（带条件的额外默认值，"运动学条件"一节），再加 `derive`（引用核心有名字的派生函数）。整个文件由核心生成的配置写 `build: <名字>` 代替 `default`（现有：`cloud_to_scan`，见 `derive.py` 的 `BUILDS`），不带参数 |
| `double` / `replay` | 按角色 | 一致性测试用的替身或回放数据 |
| `fixed` | 否 | `true` / `false`；只有核心的骨干模块（`spine.*`）写 `fixed: true`，包里的模块不能写 |
| `sim` | 否 | 在 L2 里能不能跑：`{slots: [lidar2d], odom: true}`；没有这一项就用 `sim_truth` |

**占位符：** `@GEN@`、`@ROBOT_ID@`、`@MAP_<资源>@`、`@FLOW_MODE@`、`@MAP_OUT@`、`@MAP_ORIGIN@`，以及模板里已有的那些。由渲染器填写。

**节点路径：** 树内的描述写相对 `apps/<apps_dir>/` 的路径；包里的描述写相对包根的路径，渲染时在工作区里写成绝对路径，规则和底盘包相同。

**派生（`derive`）：** 有名字的、可以引用的函数，比如 `footprint_stop_zone`、`lio_imu_extrinsics`、`map_pcd`、`grid_yaml`、`lidar_initial_pose`、`lidar_to_base`、`sensor_mount`、`sensor_params`（全表见 `tools/profile/profile_lib/derive.py` 的 `DERIVES`）。包不能往核心里加 Python 派生代码，但可以引用核心提供的这些，也可以用 `from_profile` 直接取档案字段。

**按槽位取值：** 和传感器有关的值一律按槽位取。

- 模块描述里不许直接写 `sensors.<实例名>.…` 这种路径。要外参、参数时，用按槽位的派生：`sensor_mount(slot)`、`sensor_params(slot)`、`lio_imu_extrinsics(lidar_slot, imu_slot)`、`lidar_initial_pose(slot)`、`lidar_to_base(slot)`。它们取的是这个槽位实际绑定的那个实例的值。
- 所以槽位通过 `pipeline.bindings` 换绑到另一个实例时，扫描和外参一起换过去。

**`self.*`：** 新格式的驱动描述引用自己实例的字段，写 `self.mount`、`self.params.port`。旧格式的驱动描述照今天写死 `sensors.lidar.…`，因为旧档案里那个实例就叫 `lidar`，仍然对。

**配置项的键（决定 4）：** `config` 的键是调参名字，每项写明 `node:` 和 `gen:`。比如 `hybrid_astar: {node: astar_planner, gen: hybrid_astar.json, ...}`：节点 id 照今天叫 `astar_planner`，档案里调参写 `modules.hybrid_astar`。

**配置保护和合并顺序：**

- 档案里的 `modules.<模块名或节点名>.*` 不是一张封闭的表，但保留原有的保护规则：
  - 只能调默认文件里有的键，值的种类要相同；
  - 由档案拥有的物理参数不能调：凡是 `derive` 或 `from_profile` 写的键（车体轮廓、停车区、速度上限、外参、地图、网络……），调它就报错，信息是 `… is derived from the profile; set <字段> instead`。
- 合并顺序：`default ← modules.<名字>（只有可调的键）← derive / from_profile（最后写，覆盖一切）`。
- 单元测试：对每个核心模块描述，试着在 `modules.*` 里调它派生的每个键，都必须被拒绝。
- `modules.sim2d` 不是模块的调参，是 2D 仿真的真实度（`schema.SIM2D_SPEC`），原样写进 `gen/sim2d.json`；装配器不把它当调参（`schema.NOT_MODULE_TUNINGS`）。

### 运动学条件（`when`）

有些端口和配置键只有某种运动学的机器人才有。例：U 形掉头的 `replan`、`phase`、`plan_info` 三个输出，以及 pure_pursuit 的尖点参数，只有 Ackermann 车有。描述里用 `when: {kinematics: [<类型>, …]}` 写这个条件，类型是 `kinematics.type` 的取值（`differential`、`ackermann`）。`kinematics` 是唯一的条件键；写别的键、或者写不认识的类型，都是描述错误。

`when` 可以写在四个地方：

| 位置 | 写法 |
|---|---|
| 输入 | `{port: …, accepts: […], when: {…}}`，或 `{source: …, when: {…}}` |
| 输出 | `outputs` 里写 `{name: <输出>, when: {…}}`，代替只写名字 |
| `observe` 条目 | `{from: <节点/输出或提供的端口>, when: {…}}`，代替只写来源 |
| 额外的配置默认值 | `config.<调参名>.extra_defaults: [{when: {…}, values: {<键>: <值>}}]` |

- 条件不成立时，这一项就不存在。来自这个输出的 `provides` 端口和 `observe` 条目也一起去掉。
- `extra_defaults` 的键是默认文件里没有的。条件成立时，在合并档案的 `modules.<调参名>` 之前加进去（已有的键不覆盖），所以这种机器人可以调它们。条件不成立的机器人在档案里写了其中一个键，报 `<档案>: modules.<调参名>.<键>: only an Ackermann robot (kinematics.type: ackermann) has this key`。一个键只能在一个块里。
- 装配器的代码里不出现任何模块或机器人的名字，条件全写在描述里（`modules.py` 的 `resolve_when`）。

### 骨干的描述（决定 1）

骨干也写成描述，放在 `modules/_catalog/spine/`：`navcmd`、`goal_resume`、`cmd_gate`、`nav_logger`，角色分别是 `spine.navcmd`、`spine.resume`、`spine.gate`、`spine.logger`。它们标成**核心固定**：档案不能选、不能换。

- 网关 `nav_api_zenoh` 不写描述，照今天由 `render_dataflow.nav_api_node()` 生成整块（它的字段全来自档案）。
- 黑匣子的路径和 env 也由装配器算，照 `nav_logger_path`、`nav_log_dir`、`nav_logger_env`。
- 这些是骨干内部的特例，不涉及任何模块的名字。

### 黑匣子输入的顺序（决定 3）

黑匣子 nav_logger 的输入按下面的顺序排：

1. 先是选中的模块的 `observe`，按角色顺序。`observe` 是一个**有序**映射，键就是黑匣子的输入名，可以用固定名字列出角色端口，比如 `refine_state: localization.state`。定位或建图模块没列到的角色端口，排在它的 `observe` 后面。
2. 然后是骨干黑匣子自己的输入，按它的描述里的顺序。其中可选的角色端口（`optional: true`），只有流程里有模块提供这个端口时才记：`tracker.replan` 记成 `replan`，`tracker.phase` 记成 `controller_phase`，`path_source.plan_info` 记成 `plan_info`，排在 navcmd 的 `cmd_*` 输入之后。所以 Ackermann 机器人记这三项，差速机器人没有。

一个模块想让黑匣子用固定的名字、在固定的位置记录它的某个输出，就提供对应的角色端口，由骨干黑匣子的描述给名字和位置；装配器不需要知道是哪个模块。

固定名字是：`localization.state` 记成 `refine_state`，`localization.trust` 记成 `trust`，`localization.pose` 记成 `map_base`。L4 检查读的就是这些名字。`lio3d_hdl` 把今天的顺序原样写出来，以后的模块不写也行。

### 例：`lio3d_hdl`

今天的 3D 定位链写成一个多节点模块。节点 id、顺序、每个键都和今天的模板一样：

```yaml
module: lio3d_hdl
role: localization
contract: {localization: 1}
flows: [nav, localization]
requires:
  slots: [lidar3d, imu]
  site: [pcd, grid_yaml]
provides:
  localization.pose: {from: pose_fuser/map_base, type: pose.map_base/v1}
  localization.trust: {from: loc_trust/status, type: loc.trust/v1}
  localization.state: {from: loc_refine/state, type: loc.state/v1}
  localization.map_odom: {from: pose_fuser/map_odom, type: pose.map_odom/v1}
  odom.lio: {from: super_lio/odom, type: odom.lio/v1}
  cloud.body: {from: super_lio/cloud_body, type: cloud.XYZI/v1}
  viz.cloud: {from: super_lio/cloud_body, type: cloud.XYZI/v1}
observe:
  refine_state: localization.state
  refine_initialpose: loc_refine/initialpose
  trust: localization.trust
  map_base: localization.pose
  hdl_pose: hdl/pose
  lio_odom: super_lio/odom
nodes:
  - id: super_lio
    inputs:
      pointcloud: {port: sensor.lidar3d.cloud, accepts: [cloud.MID360/v1, cloud.XYZITRR/v1], queue_size: 4}
      imu: {port: sensor.imu.imu, accepts: [imu/v1], queue_size: 400}
    outputs: [odom, odom_imu, cloud_world, cloud_body]
    # ...
```

## 旧驱动描述的兼容

`robots/_drivers/*.yaml` 照样读，按下面的规则当成模块：

| 旧的 `kind` | 角色 | 提供的端口 |
|---|---|---|
| chassis | `chassis` | `chassis.state`、`chassis.odom` |
| lidar | `sensor`，种类 lidar3d | 实例的 `cloud`，类型 `cloud.<point_format>/v1`；输出里有 imu 的，再提供 `imu`（`imu/v1`），可以供 `imu` 槽位用 |
| imu | `sensor`，种类 imu | 实例的 `imu`（`imu/v1`） |

`node.id` 和占位符的规则照今天。所以 Hunter 包、Tracer 包一个字不改。新写的驱动用新格式，比如 `role: sensor`、`kind: lidar2d`。

## 传感器槽位和 IMU 规则

消费者不写具体传感器的名字，而是写**槽位**，比如 `{port: sensor.lidar3d.cloud}`、`{port: sensor.imu.imu}`。渲染器按下面的规则把槽位绑到档案里的传感器实例：

| 槽位 | 绑定规则 |
|---|---|
| `lidar3d`、`lidar2d`、`camera`… | 档案里这个种类只有一个，就绑它。有好几个时，必须在 `pipeline.bindings` 里写明：`{<模块>.<槽位>: <传感器名>}`。 |
| `imu` | 有单独的 IMU（档案里 kind 是 imu 的传感器）就用它；没有，就用已绑定的 3D 雷达的内置 IMU。外参随之而定：用单独 IMU 时取它的 `mount`，用内置 IMU 时取雷达的 `imu_in_lidar`。外参由核心派生函数交给消费者，比如 super_lio 的 `lio_imu_extrinsics`、hdl 的 `lidar_to_base`。 |

- 旧的驱动描述按上一节变成实例：`lidar` 实例提供 `cloud`，输出里有 imu 的再提供 `imu`。
- 所以 Tracer（没有单独 IMU，用 Mid-360 内置 IMU）和 Hunter（有单独的 WIT IMU）都照原样接上。
- 没有单独的 IMU，而雷达也没有 `imu` 输出时，报 `check_imu_source` 那条同样的错，不静默接一个不存在的端口。

## 一致性检查

L0 对模块的新增检查（编号用于报告）：

- `static.modules`：每个选中的模块描述合乎格式，`contract` 版本核心支持，`requires` 满足。
- `static.types`：接线按类型对得上。
- `static.safety_wiring`：上面的安全规则。
- `static.no_ros`：渲染出来的每个节点二进制的 `ldd` 结果和 RPATH / RUNPATH 里没有 `/opt/ros`；Python 节点不 import `rclpy` 或 `rospy`；节点环境里没有 `ROS_*` / `AMENT_*` 变量；包的编译缓存（`CMakeCache.txt`）不引用 `/opt/ros`。

定位模块的回放检查见 `LOCALIZATION_CONTRACT.md`。
