# 导航模块：角色、端口、模块描述

本文是 Dora Nav 模块机制的总览，版本 **v1**，日期 2026-11-29。设计依据：`docs/superpowers/specs/2026-11-29-nav-modules-design.md`。

**接口版本：`module_description` 1.2（模块描述，"模块描述"一节）、`port_types` 1.4（端口类型注册表 `types/types.yaml`，"端口命名"一节）**（`contracts/versions.yaml`；规则见 `contracts/README.md`；变化记录 `contracts/CHANGELOG.md`）。每个端口类型自己的版本写在名字里（`/vN`）；`port_types` 的版本管注册表本身：条目格式和核心有哪些类型。包里有模块描述、或者用了核心的端口类型时，在清单的 `requires` 里写 `module_description: ">=1.0,<2"`、`port_types: ">=1.0,<2"`（`docs/INTEGRATION.md` 第 9 节）。

核心是一个装配导航模块的运行时：核心管导航任务、模块之间的接线、控制权和安全；定位、障碍物、路径来源、跟踪器、传感器都是模块。每类模块实现一份契约，由机器人档案选择，由渲染器按描述接线。加一个新模块，是写一份描述、在档案里选它：数据流和每个节点的配置都由渲染器按描述装配，没有核心模板可改。模块可以放在核心里，也可以放在树外的包里，和底盘包一样（可以同时用几个包，见 `docs/INTEGRATION.md` 第 9 节）。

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

模块描述放在 `modules/_catalog/<模块名>.yaml`（核心），或者包里的同样位置，由 `dora_nav_package.yaml` 的 `provides: modules:` 列出（列了却没有这个文件报错，有文件没列警告）。旧的 `robots/_drivers/<名字>.yaml` 照样作为模块描述读进来（"旧驱动描述的兼容"一节），新格式的传感器描述也放在那里。查找顺序：按 `--package` 给出的顺序先查各个包，最后查核心；同一个名字出现在两个地方（两个包，或者包和核心）报错，列出全部位置，不会悄悄选一个。

### 字段

| 字段 | 必填 | 含义 |
|---|---|---|
| `module` | 是 | 名字，包内唯一，不能和核心重名 |
| `role` | 是 | 上面角色表里的一个（骨干角色只有核心的描述能写） |
| `also` | 否 | 它还能当的角色清单；`pipeline` 选它当那个角色时也认 |
| `kind` | 只有 `sensor` | 传感器的种类，即槽位名：`lidar3d`、`lidar2d`、`imu`、`camera`。别的角色写了报错 |
| `contract` | 按角色 | 实现的契约版本，键由角色定：`localization`、`mapper` 写 `{localization: N}`，`obstacle`、`sensor` 写 `{sensor: N}`，`chassis` 写 `{chassis: N}`，必填，键写错报错。`path_source`、`tracker`、`world_model` 还没有契约，不写或写 `{}`。骨干不写。版本要在核心支持的范围内 |
| `flows` | 是 | 参与哪些流程（nav、mapping、localization） |
| `requires` | 否 | 需要的传感器槽位（`slots`）、场地资源（`site`：列表对所有流程，或按流程写 `{nav: […], localization: […]}`，没写的流程不需要；资源是 `pcd`、`grid_yaml` 或某个 `bundles` 声明的类型） |
| `writes_maps` | 否 | 建图器结束时写出的地图类型清单（`pcd`、`pbstream`、`grid_yaml`…），见 `LOCALIZATION_CONTRACT.md` 的"建图"一节 |
| `bundles` | 否 | 版本化地图包：`{<资源类型>: {files: [文件名…], provides: {grid_yaml: <文件名>}}}`。场地写 `map: {<资源类型>: <地图目录>/current}`；渲染器解析一次 `current`、核对清单（`bundle`、`bundle_version: 1`、每个文件的 sha256 和大小），占位符 `@MAP_<类型大写，. 和 - 换成 _>@` 取版本目录的绝对路径。`provides.grid_yaml` 指的文件在场地没写 `map.grid_yaml` 时当作栅格地图。核心代码不认任何具体的类型名 |
| `provides` | 是 | 角色端口 → `{from: 节点/输出, type: 具体类型}`；一个输出可以同时是好几个端口 |
| `observe` | 否 | 黑匣子要额外记录的输出：`{<黑匣子的输入名>: <节点/输出或提供的端口>}`；带条件的写成 `{from: …, when: …}`（"运动学条件"一节） |
| `nodes` | 是 | 节点块，键和数据流里的节点块一样：`id`、`path`、`restart_policy`、`restart_delay`、`max_restart_delay`、`args`、`env`、`inputs`、`outputs`。输入有三种写法：节点之间的连线写 `<节点>/<输出>`，或 `{source: <节点>/<输出>, queue_size?, when?}`；外部输入写成 `{port: <角色端口或传感器槽位>, accepts: [具体类型…], queue_size?, optional?, flows?, when?}`（`optional: true` 的端口没有生产者时这个输入不连；`flows` 限定在哪些流程里连）。带条件的输出写成 `{name: <输出>, when: …}` |
| `config` | 否 | 每个调参名字一项：`node`（描述里的节点 id）、`gen`（写进 `gen/` 的文件名）、`default`（中性默认配置，相对提供它的根）、`from_profile`（`配置里的路径: 档案字段`）、`required_params`（传感器实例的 `params` 必须有的键）、`extra_defaults`（带条件的额外默认值，"运动学条件"一节），再加 `derive`（引用核心有名字的派生函数，见"派生函数"一节）。`default` 和 `build` 二选一：整个文件由核心生成的配置写 `build: <名字>`（现有：`cloud_to_scan`，见 `derive.py` 的 `BUILDS`），不带参数 |
| `double` / `replay` | 按角色 | 一致性测试用的替身或回放数据 |
| `execution` | 否 | 可选执行协议能力、节点与具名端口声明；只在显式 execution overlay 中使用，见文末说明 |
| `fixed` | 否 | `true` / `false`；只有核心的骨干模块（`spine.*`）写 `fixed: true`，包里的模块不能写 |
| `sim` | 否 | 在 L2 里能不能跑：`{slots: [lidar2d], odom: true}`（槽位只支持 `lidar2d`）；没有这一项就用 `sim_truth`（"仿真和回放"一节） |

**占位符：** 见下面"占位符"一节。

**节点路径：** 树内的描述写相对 `apps/<apps_dir>/` 的路径；包里的描述写相对包根的路径，渲染时在工作区里写成绝对路径，规则和底盘包相同。

**派生（`derive`）：** 有名字的、可以引用的函数，全表见下面"派生函数"一节（`tools/profile/profile_lib/derive.py` 的 `DERIVES`）。包不能往核心里加 Python 派生代码，但可以引用核心提供的这些，也可以用 `from_profile` 直接取档案字段。

**按槽位取值：** 和传感器有关的值一律按槽位取。

- 模块描述里不许直接写 `sensors.<实例名>.…` 这种路径。要外参、参数时，用按槽位的派生：`sensor_mount(slot)`、`sensor_params(slot)`、`lio_imu_extrinsics(lidar_slot, imu_slot)`、`lidar_initial_pose(slot)`、`lidar_to_base(slot)`。它们取的是这个槽位实际绑定的那个实例的值。
- 所以槽位通过 `pipeline.bindings` 换绑到另一个实例时，扫描和外参一起换过去。

**`@SELF@` 和 `self.*`：** 新格式的传感器描述（`role: sensor`）可以被档案里的好几个实例用，所以它用 `@SELF@` 代表实例名，用 `self.<字段>` 引用自己实例在档案里的字段。渲染时 `@SELF@` 换成实例名（节点 id、`args`、`env`、`provides`、`config` 的 `node` 和 `gen`），`config` 里 `from_profile` 和 `derive` 参数中的 `self.mount`、`self.params.port` 换成 `sensors.<实例>.mount`、`sensors.<实例>.params.port`。别的角色写 `@SELF@` 报错；节点 id 由 `@SELF@` 构成时，由档案的实例名决定。旧格式的驱动描述照今天写死 `sensors.lidar.…`，因为旧档案里那个实例就叫 `lidar`，仍然对。

**配置项的键（决定 4）：** `config` 的键是调参名字，每项写明 `node:` 和 `gen:`。比如 `hybrid_astar: {node: astar_planner, gen: hybrid_astar.json, ...}`：节点 id 照今天叫 `astar_planner`，档案里调参写 `modules.hybrid_astar`。

**配置保护和合并顺序：**

- 档案里的 `modules.<模块名或节点名>.*` 不是一张封闭的表，但保留原有的保护规则：
  - 只能调默认文件里有的键，值的种类要相同；
  - 由档案拥有的物理参数不能调：凡是 `derive` 或 `from_profile` 写的键（车体轮廓、停车区、速度上限、外参、地图、网络……），调它就报错，信息是 `… is derived from the profile; set <字段> instead`。
- 合并顺序：`default ← modules.<名字>（只有可调的键）← derive / from_profile（最后写，覆盖一切）`。
- 单元测试：对每个核心模块描述，试着在 `modules.*` 里调它派生的每个键，都必须被拒绝。
- 调参名字是 `config` 的键（有 `default` 的那些）。写了一个既不是这个机器人选中的模块的调参名、也不是 `modules.sim2d` 的名字，报 `<档案>: modules.<名字>: unknown module (known: …)`，括号里只列这个机器人用得上的调参名（另一种运动学的规划器的名字，则指出该写哪个）。
- **一个调参名对这个模块的所有实例都生效。** 同一份传感器描述被两个实例用时，`modules.<调参名>` 同时调两个实例的配置（配置文件按 `@SELF@` 各写一份，调参的部分一样）。要两个实例调得不同，写成两份描述。
- `modules.sim2d` 不是模块的调参，是 2D 仿真的真实度（`schema.SIM2D_SPEC`），原样写进 `gen/sim2d.json`；装配器不把它当调参（`schema.NOT_MODULE_TUNINGS`）。

### 占位符

描述里的路径、`args`、`env` 和 `config.gen` 可以写下面这些占位符，由渲染器填写（`assemble.py`、`modules.py`）。

| 占位符 | 值 |
|---|---|
| `@GEN@` | 配置目录 `gen`（相对数据流所在目录） |
| `@ROBOT_ID@` | 档案的 `robot_id` |
| `@NAV_LOGGER@` | 黑匣子脚本的路径（骨干的黑匣子用） |
| `@FLOW_MODE@` | 正在渲染的流程名：`nav`、`mapping` 或 `localization` |
| `@MAP_OUT@` | mapping 流程：`--map-dir` 的目录（建图器把地图写到这里）；别的流程是空串 |
| `@MAP_ORIGIN@` | `x,y,yaw_deg`：建图开始的位姿在新地图坐标系里的值，来自 `render.py --flow mapping --map-origin X,Y,YAW_DEG`（米、度），不给就是 `0,0,0`。`--map-origin` 只给 mapping 流程；别的流程带它报错。描述里没有用 `@MAP_ORIGIN@` 的建图器（旧的建图描述就是）不理会它 |
| `@MAP_PCD@` | 场地的 `map.pcd`（场地写了才有；mapping 流程没有场地） |
| `@MAP_<类型>@` | 场地里 `bundles` 声明的资源类型的地图包：已核对过的版本目录的绝对路径。`<类型>` 是资源类型大写，`.` 和 `-` 换成 `_`（`bundles.py` 的 `placeholder`）。在这个模块不需要它的流程里（`requires.site` 对该流程没写它，以及 mapping 流程）是空串 |
| `@SELF@` | 传感器实例的名字（只有 `role: sensor` 的描述能写，见上） |
| `@LIDAR@`、`@IMU@`、`@CHASSIS@` | 旧格式驱动描述的节点块里：雷达、IMU（没有单独 IMU 时是雷达的 id）和底盘节点的 id |

写了渲染器不认的占位符，报 `unknown placeholder @…@ (known: …)`，不会原样留在数据流里。`@PORT:<端口>@` 不是描述里的占位符，是 Studio 桥配置里的（"Studio 桥按角色端口取来源"一节）。

### 派生函数

`config.<调参名>.derive` 的每一项写一个名字，带参数时写成 `{名字: {参数…}}`；参数必须是下表列的，一个也不能少。`key`、`*_key` 是配置文件里的键路径（一个名字或名字的列表）。

| 名字 | 参数 | 写进配置的值 |
|---|---|---|
| `map_pcd` | `key` | 场地的 `map.pcd` |
| `grid_yaml` | `key` | 场地的 `map.grid_yaml`；没写时是地图包的 `provides.grid_yaml` 指的文件 |
| `lidar_initial_pose` | `key`、`slot` | 槽位绑的传感器在地图里的初始位姿：场地 `start_pose` 复合它的 `mount` |
| `lidar_to_base` | `key`、`slot` | 槽位绑的传感器到 `base_footprint` 的变换（`mount` 的逆） |
| `imu_accel_unit` | `key`、`slot` | IMU 的加速度单位：槽位绑的是独立 IMU 时取它的 `accel_unit`，是雷达内置 IMU 时取雷达的 `imu_accel_unit` |
| `point_format` | `key`、`slot` | 槽位绑的雷达驱动声明的 `point_format` |
| `super_lio_point_format` | `key` | 同上，但 MID360 是节点的默认，所以去掉这个键 |
| `lio_imu_extrinsics` | `lidar_imu_key`、`odom_robo_key`、`lidar_slot`、`imu_slot` | super_lio 要的两组外参：雷达到 IMU（平移加按列写的旋转）和 IMU 在 `base_footprint` 下的位姿（平移加度） |
| `sensor_mount` | `slot`、`key` | 槽位绑的实例的 `mount` |
| `sensor_params` | `slot`、`key` | 槽位绑的实例的 `params` |
| `footprint` | `key` | `base.footprint` |
| `footprint_stop_zone` | `key` | 轮廓外扩 `stop_zone_margin`（停车区；pure_pursuit 的 `stop_zone`，hybrid_astar 起步脱困用的 `start_escape_footprint`） |
| `footprint_plan_zone` | `key` | 轮廓外扩 `stop_zone_margin + plan_clearance` |
| `footprint_self_filter` | `key` | 轮廓外扩 `obstacles.self_filter_margin`（自身点过滤的多边形，和 `cloud_to_scan.json`、`sim2d.json` 的同一个）；档案没写 `self_filter_margin` 时什么也不写（这时在 `modules.*` 里写这个键，报的是默认配置里没有这个键） |
| `min_turning_radius` | `key` | `kinematics.min_turning_radius` |
| `allow_reverse` | `key` | `kinematics.max_reverse > 0` |
| `reverse_cap` | `key` | `-max_reverse`；差速车 `max_reverse` 为 0 时不写 |
| `kinematics` | `key`、`from` | `kinematics.<from>` 的值（`from` 可以是 `rotate_to_heading.min_angle` 这样的路径） |
| `ackermann_rpp` | 无 | 阿克曼车的跟踪器那一组键（倒车、最大曲率、不原地转）；差速车什么也不写 |
| `mapping_save` | `dir_key` | mapping 流程：建图器保存地图的目录（`--map-dir`）和固定的保存选项 |
| `owned` | `key`、`field` | 不写值，只把这个键标成"由档案的 `field` 决定"，档案里不许调它 |
| `remove` | `key`、`field` | 从默认配置里去掉这个键，也标成由档案决定 |
| `port_wired` | `port`、`key` | 真或假：这个角色端口在**正在渲染的流程**里有没有生产者。是模块给可选输入的开关，比如有 `chassis.odom` 才打开 `use_odom`。端口表是这个流程自己的：nav 渲染读 nav 流程的，localization 渲染读 localization 流程的，mapping 读 mapping 流程的。（localization 渲染的配置是 nav 和 localization 两个流程的模块的并集，端口表读的是 localization 流程的，所以只在 nav 流程里有生产者的端口，在那里算作没接。）核心目录里现在没有模块用它 |

槽位没有绑传感器、或者传感器的条目里缺这个字段，渲染报错，写明哪个文件、哪个字段。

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

今天的 3D 定位链写成一个多节点模块。节点 id、顺序、每个键都和以前模板渲染出的数据流一样：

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

## 只听的底盘

localization 和 mapping 流程本来没有底盘（车由遥控器开）。选中的模块有一个输入读 `chassis.odom`（包括 `optional: true` 的）时，这个流程里多一个底盘节点，但只听：

- 底盘节点只保留 `dora/` 开头的输入（定时器）；`cmd_vel`、`arm`、`estop` 都没有来源，没有谁给它命令，也没有谁武装它。输出不变，所以 `chassis.odom` 和 `chassis.state` 照常。
- 底盘的配置 `chassis.json` 在 nav 和 localization 渲染里照常写；mapping 渲染平时只写建图器的配置，有只听的底盘时也写底盘的 `chassis.json`（节点读它）。
- 没有模块读 `chassis.odom` 的流程（核心目录里的模块都不读）没有底盘节点，数据流和以前一样。
- L0 `static.safety_wiring` 对这两个流程检查：底盘节点的输入除了定时器没有别的，没有 `cmd_vel`、`arm`、`estop` 的来源。

## Studio 桥按角色端口取来源

渲染 nav 流程时（不是 `--configs-only`）多写一个 `gen/ports.json`：

```json
{"ports": {"<角色端口>": "<节点>/<输出>", ...}, "chassis": "<底盘节点 id>"}
```

它是装配器接这个数据流用的端口表（角色端口和传感器槽位端口，`sensor.<槽位>.<输出>`），一个端口一个生产者。Studio 桥的叠加 `apps/common/viz_bridge.yml.in` 不写死节点名，输入的来源写成 `@PORT:<角色端口>@`；可选的写 `@PORT?:<角色端口>@`，没有生产者时整行去掉，`@PORT:…@` 没有生产者就拒绝（`apps/common/viz_overlay.py`）。`@CHASSIS@` 是 `gen/ports.json` 里的底盘节点 id。

**升级注意：** 在这之前渲染出来的 `gen/` 没有 `ports.json`。`viz_overlay.py` 对它报错（"port table not found … run tools/profile/render.py again"），开机脚本 `autostart.sh` 就退回启动不带 Studio 桥的纯数据流。重新渲染一次就好。

## 旧驱动描述的兼容

`robots/_drivers/*.yaml` 照样读，按下面的规则当成模块：

| 旧的 `kind` | 角色 | 提供的端口 |
|---|---|---|
| chassis | `chassis` | `chassis.state`、`chassis.odom` |
| lidar | `sensor`，种类 lidar3d | 实例的 `cloud`，类型 `cloud.<point_format>/v1`；输出里有 imu 的，再提供 `imu`（`imu/v1`），可以供 `imu` 槽位用 |
| imu | `sensor`，种类 imu | 实例的 `imu`（`imu/v1`） |

`node.id` 和占位符的规则照今天。所以 Hunter 包、Tracer 包一个字不改。新写的驱动用新格式，比如 `role: sensor`、`kind: lidar2d`（顶层有 `module:` 键的文件就是新格式，放在 `robots/_drivers/`，由档案的 `sensors.<名字>.driver` 选；旧格式只有 `sensors.lidar` 和 `sensors.imu` 能用）。

旧格式的底盘描述有一个可选字段 `odom_type`：`odom.wheel/v1`（默认）或 `odom.wheel/v2`（多一个 `header.stamp_mono`），决定 `chassis.odom` 的类型。输出 odom 的 2D 变体底盘要声明 v2。

新格式的传感器描述例子（2D 雷达，一个实例）：

```yaml
module: lidar2d_example
role: sensor
kind: lidar2d
contract: {sensor: 1}
flows: [nav, localization, mapping]
provides:
  scan: {from: "@SELF@/scan", type: scan.sensor/v1}
nodes:
  - id: "@SELF@"
    path: build/example/lidar_node          # 相对提供它的包的根
    args: "@GEN@/@SELF@.json"
    outputs: [scan]
config:
  lidar: {node: "@SELF@", gen: "@SELF@.json", default: drivers/example/default.json,
          from_profile: {port: self.params.port}, required_params: [port]}
```

档案里 `sensors: {front: {driver: lidar2d_example, mount: {…}, params: {port: /dev/ttyUSB0}}}`，节点 id 和配置文件就是 `front`、`front.json`。

## 传感器槽位和 IMU 规则

消费者不写具体传感器的名字，而是写**槽位**，比如 `{port: sensor.lidar3d.cloud}`、`{port: sensor.imu.imu}`。渲染器按下面的规则把槽位绑到档案里的传感器实例：

| 槽位 | 绑定规则 |
|---|---|
| `lidar3d`、`lidar2d`、`camera`… | 档案里这个种类只有一个，就绑它。有好几个时，必须在 `pipeline.bindings` 里写明：`{<模块>.<槽位>: <传感器名>}`；一条只对写的那个模块有效，不会绑到别的模块的槽位。 |
| `imu` | 有单独的 IMU（档案里 kind 是 imu 的传感器）就用它；没有，就用已绑定的 3D 雷达的内置 IMU。外参随之而定：用单独 IMU 时取它的 `mount`，用内置 IMU 时取雷达的 `imu_in_lidar`。外参由核心派生函数交给消费者，比如 super_lio 的 `lio_imu_extrinsics`、hdl 的 `lidar_to_base`。 |

- 旧的驱动描述按上一节变成实例：`lidar` 实例提供 `cloud`，输出里有 imu 的再提供 `imu`。
- 所以 Tracer（没有单独 IMU，用 Mid-360 内置 IMU）和 Hunter（有单独的 WIT IMU）都照原样接上。
- 没有单独的 IMU，而雷达也没有 `imu` 输出时，报 `check_imu_source` 那条同样的错，不静默接一个不存在的端口。

## 一致性检查

L0 对模块的新增检查（编号用于报告）：

- `static.modules`：每个选中的模块描述合乎格式，`contract` 版本核心支持，需要的槽位都绑了，场地给了 `requires.site` 要的资源（三个流程都查）。
- `static.types`：三个流程里每个端口输入都接得上、输出的类型在输入的 `accepts` 里。
- `static.safety_wiring`：上面的安全规则，三个流程都渲染一遍；localization 和 mapping 流程里的底盘（有的话）只听（"只听的底盘"一节）。
- `static.site_replay`（只在场地有 `replay:` 时出现，P4）：场地给选中的定位模块写了数据集，而这个模块的描述没有 `replay:`（L1-loc 不会回放它）时 FAIL；只写了别的模块时 PASS。
- `static.map_bundle`：场地给了某个选中模块声明的资源类型的地图包时，`current` 能解析到一个版本，清单和每个文件的 sha256、大小都对得上；没有地图包就通过，写"没有地图包"。
- `static.no_ros`：渲染出来的每个节点二进制的 `ldd` 结果和 RPATH / RUNPATH 里没有 `/opt/ros`；Python 节点不 import `rclpy` 或 `rospy`；节点环境里没有 `ROS_*` / `AMENT_*` 变量；包的编译缓存（`CMakeCache.txt`）不引用 `/opt/ros`。

定位模块的回放检查见 `LOCALIZATION_CONTRACT.md`。

## 仿真和回放（导航模块 P2）

- **L2 的数据流按描述装配**（`tools/profile/profile_lib/assemble_sim.py`）：
  - 用 nav 流程选出的模块：骨干、路径来源、跟踪器；
  - sim2d 顶替传感器、底盘和障碍物扫描；
  - 定位模块的描述有 `sim:` 就在环里真的跑，没有就由核心的 `sim_truth` 顶替。`sim_truth` 原样转发 sim2d 的位姿，trust 恒为 0，state 恒为 TRACKING，和 P2 以前空闲的 `sim_mission` 一样。
- **sim2d 的端口：**
  - `obstacle.scan` = `sim2d/scan`；
  - `sim.truth` = `sim2d/map_base`；
  - 模块要 `lidar2d` 时，`sensor.lidar2d.scan` = `sim2d/scan_sensor`；
  - 模块要 odom 时，`chassis.odom` = `sim2d/odom`。
  - 渲染器按同样的规则给 `gen/sim2d.json` 写 `scan_sensor`、`odom` 两组（`ROBOT_PROFILE.md` 的 `modules.sim2d`）。
- **仿真里没有的端口：** 只有 `chassis.state` 可以不接（今天的 L2 也没有底盘），`cmd_gate`、`navcmd` 的这个输入在仿真里不写。别的输入缺来源照样报错。
- **`sim.*` 端口：** 只有仿真器（L2）和回放（L1-loc）提供，任何模块都不能 `provides`。
  - 模块对 `sim.*` 的输入是可选的，正常渲染里就不接线。例：测试模块的 `truth`。
  - 不是可选的（例：`sim_truth` 的 `pose`），这个模块就只能在仿真里跑：档案的 `pipeline` 选它是渲染错误，`kit.yaml` 的 `stack` 也不能写它。
- **L1-loc 也用这一套：** 被测模块的节点由 `assemble_sim.expand_module` 按回放的端口表展开（`LOCALIZATION_CONTRACT.md`）。
- **在环的定位模块先拿起点位姿（导航模块 P3）：** L2 在上电之前用 `nav_ctl initialpose` 发场地的 `start_pose`，等模块
  trust 变 0，最多 30 s（`LOCALIZATION_CONTRACT.md`"一致性检查"）。`sim_truth` 不用，L2 也不发。
- **在仿真里建图（导航模块 P3）：** `tools/conformance/make_sim_map.py --robot <车> --site <场地> [--package <包>]...
  --out <地图目录> [--waypoints "x,y;..."] [--final-yaw-deg D]`。
  - 场地是"世界"：sim2d 按它的 `map.grid_yaml` 合成扫描，从它的 `start_pose` 出发；场地的地图包不读（要建的那张图可以还不存在，
    `assemble.sim2d_config`）。
  - 建图模块是档案 mapping 流程选的那个（`assemble_sim.assemble_sim_mapping`），它的描述必须有 `sim:`，否则报
    `… has no sim: -- it cannot map in the simulator`。输入接 sim2d 的端口，规则同上；`@MAP_OUT@` 是 `--out`，
    `@MAP_ORIGIN@` 是场地的 `start_pose`，所以新地图的坐标系 T 把它放进场地坐标系。
  - `sim_tour` 开路点（默认场地的 `test_goals` 再回起点），最后原地转到 `--final-yaw-deg`（默认起点朝向），地图的最后一个
    节点就在起点，定位模块不给初始位姿时也从这里开始。撞过墙是环境错误。
  - `sim_tour` 先停在起点（发零速度），等建图模块就绪再走：建图模块有 `localization.state` 输出时，等它第一次说 `TRACKING`，
    再多停 1 s（`READY_HOLD_S`）；没有这个输出时，从第一个 `sim_state` 起停 5 s（`BLIND_HOLD_S`）。这样地图的第一个节点
    也在起点：P3 里 carto2d 比 sim2d 晚 0.6 s 才开始建图，`sim_tour` 已经开始转向，地图整体转了约 11 度，而 T 仍是起点。
    日志里有 `sim_tour: start after <秒> s (...)`。
  - 然后停数据流，给建图模块 `--save-timeout`（默认 180 s）存图（它收到 Stop 才存）。只有 `<地图目录>/current` 换成了一个
    新版本、并且这个版本过得了地图包的核对（manifest、sha256），才算成功；没写新版本、写了不完整的版本，都是退出码 2。
  - 失败了（撞墙、没走完、版本不完整）而建图模块照样存了一版：这一版留在 `versions/` 里供查看，`current` 改回原来指的版本
    （原来没有就删掉），用这张图的场地读到的还是上一张好图。
  - 例：Tracer 包的 `sim_garage_carto`（`tools/sim_garage_carto.sh` 先建图、再录 L1-loc 的数据集）。
- **场地的回放数据**（导航模块 P4，`robot_profile` 1.4）：数据集录的是一个场地的世界，和地图一样属于场地。场地用
  `replay: {<模块>: <文件>}` 写它给某个定位模块的数据集；L1-loc 先用它，没写才用模块描述的 `replay.dataset`
  （`docs/LOCALIZATION_CONTRACT.md`）。例：Tracer 包的实车场地 `tracer_garage_carto` 和仿真场地 `sim_garage_carto` 各写各的。

## Opt-in execution /2

See [execution_v2 contract](../contracts/execution_v2.md). Registration of the optional schema does not imply a driver implements its capabilities; profiles must explicitly select and validate /2. Legacy ports remain unchanged.


### Optional execution /2 overlay

The optional descriptor field `execution` declares `protocol`, `nodes` (module-owned implemented nodes), `inputs`/`outputs` (concrete registered types), and chassis `capabilities` plus `feedback_roles`. It does not change the legacy `node`/`nodes` blocks. The render_execution_configs function requires the complete static selection for /2. The returned `files` mapping can be written by `write_configs`; the wire_execution_ports function applies source startup, canonical reset and private typed edges. No renderer operation launches a graph.

Every process UUID and boot identity comes from the activated runtime roster. Explicit source templates, measured roles, limits, task/health budgets and rearm margins are mandatory. The initial /2 overlay accepts simulation only; physical confirmation and latency evidence remain unverified. The external robot package owns protocol/driver behavior. Legacy /1 configurations retain their separate software semantics.
