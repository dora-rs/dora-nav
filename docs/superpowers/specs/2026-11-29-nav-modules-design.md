# 导航模块化：角色、端口类型、模块描述（设计）

- 日期：2026-11-29
- 分支：DORA_NAV `feature/nav-modules`（Orin 上开，基于 `fd24411`；只在用户同意后推到私有库）
- 前置：
  - 机器人档案：`docs/ROBOT_PROFILE.md`
  - 底盘契约 v1：`docs/CHASSIS_CONTRACT.md`
  - 树外机器人包（M2）：`docs/INTEGRATION.md`
  - 导航接口 v1：`docs/NAV_API.md`
- 第一个实用对象：Tracer Mini 加 RPLIDAR A2M8（USB），跑 Cartographer 2D 建图和定位

## 1. 目的

Dora Nav 的核心要变成一个**装配导航模块的运行时**：
- 核心管导航任务、模块之间的接线、控制权和安全。
- 定位、世界模型、路径来源、跟踪器、传感器都是模块。每类模块实现一份明确的契约，由机器人档案选择、由渲染器接线。
- 加一个新模块，是写一份描述、在档案里选它，**不是改核心模板**。
- 模块可以放在核心里，也可以放在树外的包里，和今天的底盘包一样。

路线图上已经排了这些模块，它们要的数据类型差别很大，而且同一类可能同时有好几个：

| 类别 | 模块 |
|---|---|
| 定位 / SLAM | FAST-LIO2、Atlas-SLAM、Cartographer |
| 世界模型 | costmap2D、Grid Map / 2.5D、ESDF、语义地图 |
| 路径来源 / 策略 | LightNav-0、NavDP |
| 传感器 | 2D 雷达、3D 雷达、相机 |

**今天为什么做不到**（`fd24411`，Orin 上逐条核过）：
1. **定位链写死在核心模板里。** super_lio → hdl → pose_fuser → loc_refine → loc_trust → cloud_to_scan 全是 `tools/profile/templates/dataflow_common.yml` 里的字面文本，`dataflow_localization.yml` 又复制了一份。包不能提供模板。
2. **`stack:` 不切换任何东西。** 它只出现在 `kit.yaml`，`conflib/kit.py:82` 只接受 `lio3d`。
3. **驱动描述只有三种。** `kind` 只能是 chassis、lidar、imu，每种只有一个节点（`schema.py:263`）。包加不了别的节点，也加不了自己的模块配置：`_MODULES` 是一张封闭的表（`render_configs.py:30-44`）。
4. **雷达默认是 3D 点云。** 模板把 `@LIDAR@/pointcloud` 接给 super_lio 和 hdl。2D LaserScan 雷达在接线检查那一步就失败（`render_dataflow.py:375`）。
5. **场地必须有 `map.pcd`。** 没有放 `.pbstream` 之类别的地图的字段。
6. **好几处消费者绑定了定位节点的名字，而不是它的角色：**
   - Studio 桥：`viz_bridge.yml.in` 写死了 `pose_fuser/map_base`、`loc_trust/status`、`super_lio/cloud_body` 等；
   - 黑匣子 `nav_logger` 的输入名，L4 检查会读这些名字；
   - goal_resume 依赖 loc_refine 的状态语义。
7. **没有定位契约。** 有底盘契约、导航接口，但没有一份文档规定定位要给出什么。
8. **L2 绕开了定位。** `sim_suite` 自己搭数据流，sim2d 直接给真值位姿，`sim_mission` 伪造 trust 和 state。换一个定位模块，L2 测不到它。

**成功的标准：**
1. Tracer、Hunter、ref_ackermann 的树内渲染，加上两个树外包的渲染，和改之前**完全一样**：golden 照过，Tracer L2、selftest 照过。
2. **Cartographer 2D 整个放在一个树外包里，核心里不出现 "cartographer" 这个词。**
   - Tracer Mini 2D 变体：L0–L2 通过，L2 跑的是真的 Cartographer，喂的是仿真扫描。
   - 实车：A2M8 建图、定位、导航到 L4。
3. 有一份写成文的**定位契约 v1**，配一致性检查。
   - Cartographer 2D 通过 L0、L1-loc（回放）、L2（在环）、L4。
   - 现有的 lio3d 链满足契约，靠的是 L0、L2（`sim_truth` 替身）和实车 L4 预检。它的 L1-loc 要等 P4 在车上录到 Mid-360 的数据（第 11.2 节）。
4. 路线图上每一项都能指出放在哪个角色、用哪些端口类型（第 13 节）。设计里不能有"到时候再改核心模板"的地方。

## 2. 目标、非目标、反目标

**目标**
- **角色**和每个角色的**契约**。这次写全的是：定位、传感器、障碍物（给代价地图的扫描）、建图器；底盘契约 v1 已经有了。路径来源、跟踪器、世界模型这次只定角色和端口，契约留到对应模块进来时再写。
- **端口类型注册表：** 有名字、有版本、写明编码和坐标系。
- **模块描述：** 推广今天的驱动描述。一个模块可以有多个节点，声明自己的端口、配置、需求和测试夹具。
- **渲染器按描述装配数据流**，取代手写的模板文本；模板只保留不可替换的"骨干"（navcmd、cmd_gate、底盘、黑匣子、导航接口网关）。
- **现有核心节点全部写成模块描述。** 渲染结果和今天逐字一样。
- **包可以提供任何角色的模块**，以及它自己命名空间里的新端口类型。
- **一致性测试：**
  - L0 检查描述、类型和"没有 ROS"；
  - 新增 L1-loc：把回放数据喂给定位模块，检查契约；
  - L2 能跑真的定位模块。
- **Cartographer 2D 包、RPLIDAR A2M8 驱动、Tracer Mini 2D 变体：** 仿真通过以后上实车。

**非目标（这个项目不做）**
- 运行时热切换模块，或者在一个会话里同时跑两套定位。
- 动态加载 `.so` 插件。
- 改现有消息的线上编码：JSON 和二进制照旧，不迁到 Arrow 结构。
- 坐标变换（TF）服务。
- 行为树。
- 3D Cartographer。
- 多台车。
- 把现有的代价地图从规划器里拆出来：costmap2D 作为世界模型模块，留到路线图的下一步。
- 写路径来源、跟踪器、世界模型的完整契约。

**反目标（即使能跑，出现了也算失败）**
- 运行 Dora Nav 需要 ROS，或者任何东西 include、链接、source 了 `/opt/ros`。这台 Orin 恰好装了 ROS humble（包括 `ros-humble-cartographer`），但**一律不用**。
- Tracer 或 Hunter 的行为变了，或者现有的包要改了才能用。
- 某个模块能绕过 cmd_gate 给底盘发命令，或者能武装、松开急停。
- 核心代码或核心文档里出现某个具体模块的名字和特例，比如 `if module == "cartographer"`。

## 3. 约束

- **运行环境：** dora-rs 1.1.0（Dora Nav 钉住的版本），Python 3.10，C++17。Orin 是 Ubuntu 22.04 aarch64，12 核，29 GB 内存。
- **没有 ROS：** 见上面的反目标。Cartographer 从上游源码编译，用 `/home/nvidia/nvme/cartographer`（上游 `877157a`）。依赖全部来自系统包（abseil、Ceres 2.0、protobuf 3.12、Lua 5.2、Cairo、Eigen、glog、gflags、boost-iostreams），不碰 `/opt/ros`。
- **Tracer 行为不变：** golden 逐项比较节点顺序和每个键（`test_golden_dataflow.py:198-205`、`test_golden_configs.py`）。Tracer L2 和 selftest 照过。L4 读的黑匣子输入名（`trust`、`refine_state`、`map_base`）不能变。
- **兼容：** 现有的 `robots/_drivers/*.yaml`、`robot.yaml`、`site.yaml`、`kit.yaml` 和两个树外包（Hunter、Tracer）不改就照样能用。
- **和 Xavier 并行：** Xavier 正在做计划 4 收尾，改的就是 `schema.py`、`render_configs.py`、`render_dataflow.py`（点云格式、视场角、`max_vy`……）。这个项目在 Orin 的分支上做，等它推上私有库再变基过去（第 14 节）。
- **推送：** 只在用户同意后推到私有库，而且用 Orin 自己的分支，不推 `feature/hunter-se`。
- **硬件：** RPLIDAR A2M8 接 USB，是 CP210x 串口，115200 波特（内核自带 `cp210x.ko`）；约 10 Hz，8k 点/秒，量程 12 m。Tracer 上原来的 Mid-360 不拆，2D 变体不用它。

## 4. 方案（用户 2026-11-29 选了 2）

1. **可替换的栈片段：** 把定位链从模板里剪成片段，由档案选，核心模板通过固定名字（pose、trust、state、scan）接它。
   - 好处：改动最少，Cartographer 最快能跑。
   - 问题：只有定位能换。costmap、ESDF、NavDP 这些每一类都得再开一个特殊的口子，模板越来越乱，契约还是隐含的。
2. **角色 + 有类型的端口 + 模块描述（选中）：**
   - 每个角色有成文、有版本的契约，端口有类型；
   - 每个节点都有描述；档案按角色选模块，渲染器按类型接线；
   - 消费者绑定角色而不是节点名字；
   - 包能提供任何角色的模块。

   这其实就是底盘已经验证过的那套做法（契约 + 驱动描述 + 替身 + L1），推广到所有角色。Hunter 包、Tracer 包能接进来不改核心，靠的就是它。
3. **角色服务器 + 进程内插件（Nav2 / autonomy 的做法）：**
   - 问题：在 dora 里，一个进程本来就是一个插件，数据流文件本来就是装配配置。再在进程里做插件，会丢掉每个模块单独崩溃、单独重启的隔离；Python 和 GPU 模块（NavDP、LightNav-0）放不进 C++ 宿主；安全也会变弱。autonomy 自己的插件加载也只做了一半。

**借鉴的东西：**
- **Nav2：**
  - 定位可以换，靠的是输出契约（地图坐标系下的位姿，加上地图），不是插件 API；
  - 每个角色一个窄接口；
  - 障碍物来源可以配置（scan 或点云）；
  - 坐标系名字沿用 REP-105：`map`、`odom`、`base_footprint`。
- **autonomy：**
  - 结果码有类型（规划和跟踪为什么失败）；
  - 请求 id 一路对应（导航接口里的 goal_id 已经有了）；
  - 每个端口声明期望频率，以后的健康监测把超时和频率汇总成一个危险等级，交给 cmd_gate，而不是自己发零速去和控制器抢。

**不学的东西：** `.so` 插件管理；整套 Nav2 克隆（行为树、生命周期、规划器和控制器各带一份代价地图）；ROS 式的大消息集；把 SLAM 代码放进核心仓库。

## 5. 总览

```
                 上层应用 / Octos Skill / Studio
                              │ 导航接口 v1（navcmd、nav_api_zenoh）            ┐
                    任务（navcmd、goal_resume：目标按 kind 分给路径来源）           │ 骨干
     ┌───────────────┬────────┴────────┬────────────────┐                        │（核心固定，
 传感器（多个）  定位（一个）   世界模型（多个，以后）  路径来源（多个，P1 只有一个）     │ 不可替换）
 lidar3d/2d,imu  pose/trust/state  costmap/esdf/...    A* / Hybrid-A* / LightNav-0 │
     │              │                    │                  │ path               │
     └──→ 障碍物（多个）：给代价地图的 base 坐标系扫描      跟踪器（一个）：路径验证与跟踪 │
                                                            │ cmd_vel            │
                                      cmd_gate ─────────────┘ → 底盘适配器 → 厂商 SDK ┘
   观察者：黑匣子 nav_logger、Studio 桥（按角色端口订阅）
```

**名词：**
- **角色：** 一类模块在导航里的位置，比如定位、传感器、跟踪器。
- **契约：** 一个角色必须提供什么端口、什么频率、什么语义，以及怎么测。每份契约是一个文档，有版本号，像 `CHASSIS_CONTRACT.md`。
- **端口类型：** 一种数据的名字加版本，比如 `pose.map_base/v1`。注册表里写明编码、坐标系和单位。
- **模块：** 实现某个角色的一个或几个节点。
- **模块描述：** 一个 YAML 文件，写模块的节点、端口、配置和需求。推广自 `robots/_drivers/*.yaml`。
- **流程：** nav、mapping、localization 三种，今天就有。流程决定哪些角色参与。
- **骨干：** navcmd、goal_resume、cmd_gate、底盘绑定、nav_logger、nav_api 网关。这些写在核心里，不能被模块替换；它们的端口也按角色绑定。

## 6. 角色和契约

| 角色 | 数量 | 提供的端口（类型） | 消费的端口 | 契约 | 这次 |
|---|---|---|---|---|---|
| `chassis` 底盘 | 1 | `state`、`odom`（可选） | `cmd_vel`、`arm`、`estop`、`tick` | `CHASSIS_CONTRACT.md` v1 | 已有，不改 |
| `sensor` 传感器 | 多个，按名字 | 按种类：`cloud.<格式>/v1`、`scan.sensor/v1`、`imu/v1`；以后加 `image.*` | 无 | `SENSOR_CONTRACT.md` v1 | 写 |
| `localization` 定位 | 1 | `localization.pose`、`.trust`、`.state`，可选 `.map_odom`、`.initialpose_auto` | 它需要的传感器端口、可选的底盘 `odom`、`task.initialpose`；场地资源 | `LOCALIZATION_CONTRACT.md` v1 | 写，并做测试 |
| `mapper` 建图器（mapping 流程用） | 1 | 结束时写出地图文件（声明类型：`pcd`、`pbstream`、`grid_yaml`…） | 传感器、可选的 `odom` | 同上，"建图"一节 | 写 |
| `obstacle` 障碍物 | 1（以后可多个） | `obstacle.scan`：`scan.base/v1`，base_footprint 坐标系 | 传感器端口 | `SENSOR_CONTRACT.md` 的"障碍物扫描"一节 | 写 |
| `world_model` 世界模型 | 多个 | `grid.costmap/v1`、`gridmap/v1`、`esdf/v1`、`semantic/v1`… | 位姿、障碍物、传感器 | 以后 | 只定端口名 |
| `path_source` 路径来源 | 多个（P1 只有一个） | `path/v1`（带 goal_id） | `task.goal`（按 `kind` 分）、位姿、障碍物或世界模型 | 以后 | 只定端口名 |
| `tracker` 跟踪器 | 1 | `tracker.cmd_vel`、`tracker.goal_status` | `path`、位姿、障碍物、`cancel` | 以后 | 只定端口名 |
| 骨干 | 固定 | `task.goal`、`task.initialpose`、`gate.*`、`navcmd.*` | 上面这些角色 | `NAV_API.md`，以及本设计 | 改成按角色绑定 |

### 6.1 安全规则（核心检查，渲染时报错）

1. **只有跟踪器的 `cmd_vel` 进 cmd_gate**，只有 cmd_gate 的输出进底盘。没有哪个模块能直接连底盘的 `cmd_vel`、`arm`、`estop`。
2. **`arm`、`estop`、`release` 只从骨干（navcmd）出来。** 模块的描述里不能声明消费它们，也不能声明产生它们。
3. **学习型策略不例外。**
   - 输出轨迹的（比如 NavDP 的轨迹模式）是路径来源，经过跟踪器。
   - 直接输出速度的，是一个跟踪器模块，照样经过 cmd_gate。
   - 无论哪种，模块都拿不到武装权。
4. **每个角色端口最多一个生产者**，除非它属于多实例角色；多实例的端口由消费者按实例名选。

### 6.2 定位契约 v1（`docs/LOCALIZATION_CONTRACT.md`，这次写全）

| 端口 | 类型 | 要求 |
|---|---|---|
| `localization.pose` | `pose.map_base/v1` | 今天 `pose_fuser/map_base` 那种 JSON：`header.timestamp`（秒），`pose.position`，`pose.orientation`，可选 `twist`。表示 map → base_footprint。≥ 5 Hz，相邻两条间隔 ≤ 0.3 s，从传感器数据到发出 ≤ 0.2 s。 |
| `localization.trust` | `loc.trust/v1` | `{"timestamp","status":0\|2,"reason",...}`。0 表示可以用来导航。≥ 5 Hz，间隔 ≤ 0.3 s：要稳稳低于 cmd_gate 的 `stale_status_s`（0.5 s），超过这个时间没更新就算不可信。模块只能在位姿真的可用时报 0。 |
| `localization.state` | `loc.state/v1` | `{"timestamp","state","reason"}`。状态取 WAIT_DATA、RELOCALIZING、CONVERGING、TRACKING、FAILED；变化时立即发，平时 ≥ 1 Hz，间隔 ≤ 1.0 s。丢失后恢复的顺序是先 RELOCALIZING 或 CONVERGING，再 TRACKING（goal_resume 依赖这个，`goal_resume_dora/README.md:10`）。 |
| `localization.map_odom` | `pose.map_odom/v1` | 可选。 |
| 输入 `task.initialpose` | `initialpose/v1` | 人工给的初始位姿。收到后 ≤ 5 s 内进入 RELOCALIZING 或 CONVERGING，在它附近重新定位。 |
| 输入 `chassis.odom` | `odom.wheel/v2` | 可选。底盘契约的 `odom`，加上 `stamp_mono`（6.3 节）。 |

- **频率只在输入数据在流的时候才要求。** 传感器停了，模块可以不再发；**不发就等于不可信**，所有消费者都必须这样理解（cmd_gate 今天就是这样）。lio3d 的 loc_trust、loc_refine 没有定时器，所以它们就是这样工作的。lio3d 的实测（2026-11-29 实车 A 部分）：pose 10.0 Hz（最大间隔 0.133 s），trust 10.0 Hz（0.134 s），state 1.7 Hz（0.61 s），都满足。
- **地图坐标系：** `localization.pose` 用的 `map` 坐标系，必须就是场地的地图坐标系：也就是 `grid_yaml`、`start_pose`、`test_goals` 所在的那个。模块自己的地图原点不同，就由模块把输出转换过来（12.1 节 carto2d 的偏移）。
- **场地资源：** 模块在描述里声明需要哪些（比如 lio3d 要 `pcd`，carto2d 要 `pbstream`）。场地缺了就在渲染时报错。
- **建图（mapper）：**
  - 在 mapping 流程里运行，收到 dora 的 Stop（或者 `navcmd` 的 `save_map` 命令，以后加）时，把声明的地图文件写到 `NAV_MAP_OUT` 目录。
  - 要能用来导航，至少要能导出 `grid_yaml`：planner 和 sim2d 现在都读这个。如果建图器自己导不出来，就要有一个工具来导。
- **一致性检查：** L0 检查描述和类型；L1-loc 回放（11.2 节）；L2 在仿真里跑。

### 6.3 传感器契约 v1（`docs/SENSOR_CONTRACT.md`，这次写全）

- **时间基准（审阅后加，新类型都要遵守）：**
  - 新的传感器类型和里程计类型，时间戳一律是**本机 CLOCK_MONOTONIC 的秒数**：全系统同一个时钟，不是"进程启动以来"。Python 的 `time.monotonic()`、C++ 的 `std::chrono::steady_clock` 在 Linux 上都是它，**不要减去进程自己的起点**。
  - 今天的类型照原样登记，注册表的"时钟"一栏写明：
    - 底盘 `odom` 的 `header.timestamp` 是进程内的时间（C++ 节点和 Python 包节点都这样），记为 `proc`，不能和别的时钟比；
    - `state` 用墙上时间，记为 `wall`；
    - 雷达链各类型照它们今天的语义登记。
  - 要做融合的模块（比如 carto2d 用轮速里程计）只接受 `mono` 时钟的类型。所以新加 `odom.wheel/v2` = v1 加 `header.stamp_mono`（CLOCK_MONOTONIC 秒）。这只是在 JSON 里加一个字段，旧的消费者不受影响。树内 C++ 底盘节点和 Tracer 包的节点都加上它。
  - 判断"数据新不新"，消费者一律用自己的接收时间，不用消息里的时间戳。今天就是这样。
  - `localization.pose` 的 `header.timestamp` 照今天，是生产者自己的时钟；消费者不拿它和别的时钟比。
- **`scan.sensor/v1`（新）：** 2D 雷达在传感器坐标系下的一圈扫描。
  - 二进制，小端：`f64 stamp, f64 scan_time, f32 angle_min, f32 angle_increment, f32 time_increment, f32 range_min, f32 range_max, u32 n, n×f32 ranges`。
    - `stamp`：这一圈**第一条射线**的时间（CLOCK_MONOTONIC）；
    - `scan_time`：这一圈的时长；
    - `time_increment`：相邻射线的时间差。第 i 条射线的时间是 `stamp + i·time_increment`。
  - 没有回波为 +inf。角度 0 是传感器的 +x 方向，逆时针为正。
  - 安装位置不放在消息里，写在档案的 `sensors.<名字>.mount`，渲染时交给需要它的模块。
  - 驱动怎么打时间戳：
    - RPLIDAR 没有硬件时间，就用收到这一圈最后一个采样点时的本机时间，减去 `scan_time`，作为 `stamp`；
    - `scan_time` 用 SDK 报的转速算，没有就用相邻两圈的间隔；
    - 误差上限写进驱动的 README。
  - Cartographer 要的 `TimedPointCloudData`：时间取一圈的**结束**时刻，每个点的相对时间是负数（照 cartographer_ros 的 `sensor_bridge`），在 carto2d 节点里转换。
  - **回放：** 录制节点存下原来的 CLOCK_MONOTONIC 时间戳；回放时所有端口统一平移同一个偏移量（`现在 − 第一条的时间`），保住相对时序。**sim2d：** 用本机 CLOCK_MONOTONIC 打时间戳。
- **`scan.base/v1`：** 今天的格式，base_footprint 坐标系。`obstacle.scan` 用的就是它。
- **`cloud.<格式>/v1`：** 点云。格式就是驱动描述里的 `point_format`（MID360、XYZITRR、XYZI），和 Xavier 计划 4 的 B3/W12 是同一个东西，变基时对上。
- **`imu/v1`：** 今天 super_lio 和 hdl 读的 IMU JSON。
- **障碍物扫描：** `obstacle.scan` 在 base_footprint 坐标系，范围在档案的 `obstacles.range` 之内。
  - 3D：今天的 cloud_to_scan。
  - 2D：新的核心模块 `scan_to_base`，把 `scan.sensor/v1` 按安装位置转成 `scan.base/v1`，可选裁掉车体看到的角度。它是通用模块，不属于 Cartographer。

## 7. 端口类型注册表

- **位置：** 核心 `types/types.yaml`，每个类型一项：名字、版本、编码（`json` 或 `binary`）、字段或二进制布局、坐标系、单位、指向文档的链接。
- **初始内容：** 今天已有的全部，加上这次新加的。

| 类型 | 编码 | 坐标系 | 今天谁产生 |
|---|---|---|---|
| `pose.map_base/v1` | json | map → base_footprint | pose_fuser/map_base、sim2d/map_base |
| `pose.map_odom/v1` | json | map → odom | pose_fuser/map_odom |
| `loc.trust/v1` | json | — | loc_trust/status |
| `loc.state/v1` | json | — | loc_refine/state |
| `initialpose/v1` | json | map | navcmd/initialpose、loc_refine/initialpose |
| `odom.lio/v1` | json | odom → body | super_lio/odom |
| `odom.wheel/v1` | json | wheel_odom → wheel_base_footprint；时钟 `proc` | 底盘 `odom`（今天） |
| `odom.wheel/v2` | json | 同上，加 `header.stamp_mono`（`mono`） | **新**：两个 Tracer 底盘节点 |
| `cloud.MID360/v1`、`cloud.XYZITRR/v1`、`cloud.XYZI/v1` | binary | 传感器 / body | livox、rslidar、super_lio/cloud_body |
| `imu/v1` | json | 传感器 | livox、wit_imu |
| `scan.base/v1` | binary | base_footprint | cloud_to_scan、sim2d |
| `scan.sensor/v1` | binary（布局见 6.3 节） | 传感器；时钟 `mono` | **新**：rplidar、sim2d（新输出） |
| `goal/v1` | json | map | navcmd、goal_resume（加一个可选的 `kind`，默认 `"map"`） |
| `goal_status/v1` | json | — | pure_pursuit |
| `path/v1` | json | map | astar / hybrid |
| `grid.costmap/v1` | binary | map | astar `costmap`（`nav_costmap/costmap_wire.h`） |
| `cmd_vel/v1` | json | base | pure_pursuit、cmd_gate |
| `chassis.state/v1`、`gate.state/v1`、`gate.cancel/v1`、`arm/v1`、`estop/v1`、`cancel_request/v1` | json | — | 底盘、cmd_gate、navcmd |

- **版本规则：**
  - v1 一旦发布，不改字段的意义。JSON 可以加可选字段。
  - 二进制布局一变，就是 v2。
  - **类型都是具体的，不用通配：**
    - 每个输出在描述里声明一个具体类型（`type:`）；
    - 每个输入声明它接受的具体类型清单（`accepts:`）；
    - 渲染时按"输出的类型在输入的清单里"检查。
  - 只看角色名、或者用 `cloud.*` 这种通配都不算数。例：super_lio 今天只解析 MID360 和 XYZITRR（`super_lio_dora_node.cpp:104-114`），所以它的 `pointcloud` 输入写 `accepts: [cloud.MID360/v1, cloud.XYZITRR/v1]`；接一个 XYZI 雷达，在渲染时就报错，不会等到运行时才被丢掉。
- **包可以加类型，** 但名字要带包的前缀（比如 `mypkg.esdf/v1`）。核心的契约只引用核心类型。
- **以后：** 大数据类型（图像、ESDF）可以用 Arrow 的结构化格式，记在注册表的编码一栏里。这次不做。

## 8. 模块描述

### 8.1 位置和查找

- **核心：** 模块描述放在 `modules/_catalog/<模块名>.yaml`。旧的 `robots/_drivers/<名字>.yaml` 照样作为模块描述读进来（8.4 节）。
- **包：** 同样的两个目录。`dora_nav_package.yaml` 的 `provides:` 加一个 `modules:`。
- **查找顺序不变：** 先包，后核心，同名就报错（`layout.py:53-59`）。

### 8.1a 一次渲染用几个包（我的决定）

Tracer 2D 变体在 tracer-mini-dora-node 包里，carto2d 在 dora-nav-cartographer 包里，所以一次渲染要能用几个包：
- `render.py` 和 `run.py` 的 `--package` 可以写多次，按给出的顺序查找，最后才查核心。所有包和核心之间都不许重名。
- 节点路径相对于**提供它的那个包**（`node_path` 改成按来源的包算）。
- `dora_nav_package.yaml` 可以写 `depends: [{package: dora-nav-cartographer, commit: ...}]`：渲染时检查这些包都给了；版本不同只是警告。不会自动下载。
- 报告里的 `package_provenance` 改成每个包一项。

### 8.2 格式

例一，现有的 3D 定位链写成一个多节点模块。节点 id、顺序、每个键都和今天的模板一样：

```yaml
module: lio3d_hdl
role: localization
contract: {localization: 1}
flows: [nav, localization]          # 参与哪些流程
requires:
  slots: [lidar3d, imu]               # 传感器槽位，按 8.5 节绑定
  site: [pcd, grid_yaml]
provides:                             # 角色端口 → 本模块的 节点/输出，加上具体类型
  localization.pose: {from: pose_fuser/map_base, type: pose.map_base/v1}
  localization.trust: {from: loc_trust/status, type: loc.trust/v1}
  localization.state: {from: loc_refine/state, type: loc.state/v1}
  localization.map_odom: {from: pose_fuser/map_odom, type: pose.map_odom/v1}
  odom.lio: {from: super_lio/odom, type: odom.lio/v1}          # 给观察者和别的模块；不是定位契约的一部分
  viz.cloud: {from: super_lio/cloud_body, type: cloud.XYZI/v1}
observe:                              # 黑匣子另外要记的（输入名: 节点/输出），名字照今天的
  refine_initialpose: loc_refine/initialpose
  hdl_pose: hdl/pose
  lio_odom: super_lio/odom
nodes:                                # 就是今天模板里的节点块；外部来源写成 {port: ...}
  - id: super_lio
    path: ../../build/modules/odometry/super_lio_dora/super_lio_dora_node
    restart_policy: on-failure
    args: "@GEN@/super_lio.yaml"
    env: {CLOUD_BODY: "1"}
    inputs:
      pointcloud: {port: sensor.lidar3d.cloud, accepts: [cloud.MID360/v1, cloud.XYZITRR/v1], queue_size: 4}
      imu: {port: sensor.imu.imu, accepts: [imu/v1], queue_size: 400}
    outputs: [odom, odom_imu, cloud_world, cloud_body]
  - id: hdl
    ...
      initialpose: loc_refine/initialpose          # 模块内部：照写 节点/输出
      manual_initialpose: {port: task.initialpose, accepts: [initialpose/v1]}
  ...
config:                               # 每个节点一份 gen 文件，规则照今天的 _MODULES / _DERIVE
  super_lio: {default: ..., derive: [lidar_extrinsics, imu_units]}
  hdl: {default: ..., derive: [map_pcd, point_format, start_pose]}
  ...
```

例二，树外包里的 Cartographer 2D：

```yaml
module: carto2d
role: localization
also: [mapper]                        # 同一个模块在 mapping 流程里当建图器
contract: {localization: 1}
flows: [nav, localization, mapping]
requires:
  slots: [lidar2d]
  site: {nav: [carto2d_map], localization: [carto2d_map], mapping: []}
provides:
  localization.pose: {from: carto/map_base, type: pose.map_base/v1}
  localization.trust: {from: carto/trust, type: loc.trust/v1}
  localization.state: {from: carto/state, type: loc.state/v1}
  viz.grid: {from: carto/grid, type: grid.costmap/v1}
writes_maps: [carto2d_map]            # 建图时写出的地图包（12.1 节）
nodes:
  - id: carto
    path: build/carto2d_dora_node     # 包里的相对路径（照 M2 的规则）
    args: "@GEN@/carto2d.json"
    env: {CARTO_MODE: "@FLOW_MODE@", NAV_MAP_OUT: "@MAP_OUT@", CARTO_MAP_ORIGIN: "@MAP_ORIGIN@"}
    inputs:
      scan: {port: sensor.lidar2d.scan, accepts: [scan.sensor/v1], queue_size: 4}
      odom: {port: chassis.odom, accepts: [odom.wheel/v2], queue_size: 100, optional: true}
      initialpose: {port: task.initialpose, accepts: [initialpose/v1], flows: [nav, localization]}
      tick: dora/timer/millis/100
    outputs: [map_base, trust, state, grid]
config:
  carto: {default: config/carto2d_default.json, derive: [{sensor_mount: {slot: lidar2d, key: lidar_mount}}], required_params: []}
```

### 8.3 字段

| 字段 | 必填 | 含义 |
|---|---|---|
| `module` | 是 | 名字，包内唯一，不能和核心重名 |
| `role` | 是 | 第 6 节的角色之一；`also` 列出它还能当的角色 |
| `contract` | 是 | 实现的契约版本，比如 `{localization: 1}` |
| `flows` | 是 | 参与哪些流程 |
| `requires` | 否 | 需要的传感器槽位（`slots`）、场地资源（可以按流程分开写） |
| `provides` | 是 | 角色端口 → `{from: 节点/输出, type: 具体类型}`；一个输出可以同时是好几个端口 |
| `observe` | 否 | 黑匣子要额外记录的输出 |
| `nodes` | 是 | 节点块，键和今天的 `NODE_KEYS` 一样；外部输入写成 `{port: <角色端口或传感器槽位>, accepts: [具体类型…], queue_size?, optional?, flows?}` |
| `config` | 否 | 每个节点：`default`、`from_profile`、`required_params`，再加 `derive`（引用核心有名字的派生函数） |
| `double` / `replay` | 按角色 | 一致性测试用的替身或回放数据（11.2 节） |
| `sim` | 否 | 在 L2 里能不能跑：`{slots: [lidar2d], odom: true}`；没有这一项就用 `sim_truth`（11.3 节） |

**占位符：** `@GEN@`、`@ROBOT_ID@`、`@MAP_<资源>@`、`@FLOW_MODE@`、`@MAP_OUT@`、`@MAP_ORIGIN@`，以及今天已有的那些。由渲染器填写。

**派生（`derive`）：** 今天 `_DERIVE` 里的函数改成有名字的、可以引用的条目，比如 `footprint_stop_zone`、`lidar_extrinsics`、`map_pcd`、`grid_yaml`、`start_pose`、`sensor_mount`。

**和传感器有关的值一律按槽位取**（第三轮审阅后加）：
- 模块描述里不许直接写 `sensors.<实例名>.…` 这种路径。要外参、参数时，用按槽位的派生：`sensor_mount(slot)`、`sensor_params(slot)`、`imu_extrinsics(slot=imu)`。它们取的是**这个槽位实际绑定的那个实例**（8.5 节）的值。
- 所以槽位通过 `pipeline.bindings` 换绑到 `rear_scan` 时，扫描和外参一起换过去。
- 驱动描述（新格式）引用自己实例的字段，写 `self.mount`、`self.params.port`。旧格式的驱动描述照今天写死 `sensors.lidar.…`，因为旧档案里那个实例就叫 `lidar`，仍然对。

- 包不能往核心里加 Python 派生代码，但可以引用核心提供的这些，也可以用 `from_profile` 直接取档案字段。
- 档案里的 `modules.<模块名或节点名>.*` 不再是一张封闭的表，但**保留今天的保护规则**（审阅后改）：
  - 只能调默认文件里有的键，值的种类要相同；
  - **由档案拥有的物理参数不能调：** 凡是 `derive` 或 `from_profile` 写的键（车体轮廓、停车区、速度上限、外参、地图、网络……），调它就报错，报错信息照今天：`… is derived from the profile; set <字段> instead`（`render_configs.py:265-280`）；
  - 合并顺序照今天：`default ← modules.<名字>（只有可调的键）← derive / from_profile（最后写，覆盖一切）`。
- 加一个单元测试：对每个核心模块描述，试着在 `modules.*` 里调它派生的每个键，都必须被拒绝。

### 8.4 兼容旧的驱动描述

`robots/_drivers/*.yaml` 照样读，按下面的规则当成模块：

| 旧的 `kind` | 角色 | 提供的端口 |
|---|---|---|
| chassis | `chassis` | `chassis.state`、`chassis.odom` |
| lidar | `sensor`，种类 lidar3d | 实例的 `cloud`，类型 `cloud.<point_format>/v1`；输出里有 imu 的，再提供 `imu`（`imu/v1`），可以供 `imu` 槽位用 |
| imu | `sensor`，种类 imu | 实例的 `imu`（`imu/v1`） |

`node.id` 和占位符的规则照今天。所以 Hunter 包、Tracer 包一个字不改。新写的驱动用新格式，比如 `role: sensor`、`kind: lidar2d`。

### 8.5 传感器槽位（审阅后加）

消费者不写具体传感器的名字，而是写**槽位**，比如 `{port: sensor.lidar3d.cloud}`、`{port: sensor.imu.imu}`。渲染器按下面的规则把槽位绑到档案里的传感器实例：

| 槽位 | 绑定规则 |
|---|---|
| `lidar3d`、`lidar2d`、`camera`… | 档案里这个种类只有一个，就绑它。有好几个时，必须在 `pipeline.bindings` 里写明：`{<模块>.<槽位>: <传感器名>}`。 |
| `imu` | **照今天的规则：有单独的 IMU（档案里 kind 是 imu 的传感器）就用它；没有，就用已绑定的 3D 雷达的内置 IMU。** 外参随之而定：用单独 IMU 时取它的 `mount`，用内置 IMU 时取雷达的 `imu_in_lidar`。外参由核心派生函数交给消费者，比如 super_lio、hdl 的 `lidar_extrinsics`。 |

- 旧的驱动描述按 8.4 节变成实例：`lidar` 实例提供 `cloud`，输出里有 imu 的再提供 `imu`。
- 所以今天 Tracer（没有单独 IMU，用 Mid-360 内置 IMU）和 Hunter（有单独的 WIT IMU）都照原样接上。

## 9. 档案和场地

### 9.1 `robot.yaml`

1. **`sensors:` 变成按名字的表。** 每一项是 `{driver, mount, params...}`。今天的 `sensors.lidar` / `sensors.imu` 就是名字为 `lidar` 和 `imu` 的两项，兼容。
2. **新加 `pipeline:`，可选，每个角色选一个模块：**

   ```yaml
   pipeline:
     localization: carto2d          # 不写时：有 3D 雷达就是 lio3d_hdl（今天的行为）
     mapper: carto2d                # 不写时：super_lio_map（今天 mapping 流程）
     obstacle: scan_to_base         # 不写时：cloud_to_scan
     path_source: grid_planner      # 不写时按 kinematics 选：differential → astar，ackermann → hybrid（今天的规则）
     tracker: pure_pursuit
   ```

   不写 `pipeline` 的档案，渲染结果和今天一样。

Tracer 2D 变体 `agilex_tracer_mini_2d`（放在 tracer-mini-dora-node 包里）：

```yaml
sensors:
  lidar2d:
    driver: rplidar_a2m8
    mount: {xyz: [TODO, TODO, TODO], rpy: [0, 0, TODO]}   # 装好以后量
    params: {port: /dev/serial/by-id/usb-Silicon_Labs_CP2102...}   # 按 by-id，不用 ttyUSB0
pipeline: {localization: carto2d, mapper: carto2d, obstacle: scan_to_base}
```

### 9.2 `site.yaml`

- `map:` 变成资源表：`{pcd?, grid_yaml?, pbstream?, ...}`。
- `pcd` 不再总是必填，只有选中的模块要它时才必填。
- 旧的写法（`pcd` 加 `grid_yaml`）照样读。

### 9.3 `kit.yaml`

`stack:` 改成从 `pipeline` 算出来，只用来显示。旧值 `lio3d` 照样接受，`conflib/kit.py:82` 不再只认这一个值。

## 10. 渲染：按描述装配

1. **算出要哪些模块。** 由流程决定角色集合：
   - nav：传感器、定位、障碍物、任务、路径来源、跟踪器，加上骨干；
   - localization：传感器、定位、navcmd（只给 `initialpose` 和状态；今天的 `dataflow_localization.yml` 就有它）、黑匣子；
   - mapping：传感器、建图器、黑匣子。mapping 流程里没有 navcmd，也没有场地。

   **输入可以按流程声明**（审阅后加）：描述里的输入可以带 `flows: [...]`，不在这些流程里时，这个输入不接线，也不算"必需输入缺来源"。例：carto2d 的 `initialpose` 写 `flows: [nav, localization]`。

   **mapping 的起始坐标**（审阅后加）：
   - mapping 照今天不接受 `--site`，因为建图之前还没有场地。
   - 加一个可选参数 `--map-origin x,y,yaw_deg`，意思是：建图起点在将来地图坐标系里的位姿。渲染器把它交给建图器。
   - 不给的话就是 (0, 0, 0)：新地图自己定义坐标系，新场地的 `start_pose` 写 (0, 0, 0)，`test_goals` 按这张图写。
   - 想和一张已有场地的坐标系对齐时才给，比如仿真里给世界坐标系的起点。

   **只听的底盘（我的决定）：**
   - localization 和 mapping 流程里，只要选中的模块消费 `chassis.odom`（比如 carto2d 用轮速里程计），底盘节点就也加进来，但只接 `tick`。
   - 它没有 `cmd_vel`、`arm`、`estop` 的来源，所以永远是撤防，什么都不发；建图时车照样用遥控开。
   - L0 的 `static.safety_wiring` 检查：这两个流程里底盘没有武装来源。
   - Tracer 的 lio3d 不消费 `chassis.odom`，所以它这两个流程的节点集合不变（`test_flows.py`）。

   每个角色的模块从 `pipeline` 或默认规则选，检查它的 `requires`：传感器种类、场地资源、`contract` 版本。
2. **展开节点块。** 填占位符，把 `{port: X}` 解析成 `节点/输出`，按类型检查。
   - 渲染结果里，有 `queue_size` 的输入写成 `{source, queue_size}`，没有的写成字符串，和今天的文本一样。
   - 可选端口没有生产者时，这个输入整个不写。
3. **排节点顺序**（golden 要求）：传感器（档案里的顺序）→ 定位 → 障碍物 → 骨干的任务部分（navcmd、goal_resume）→ 路径来源 → 跟踪器 → cmd_gate → 底盘 → 黑匣子 → 网关。这正是今天 Tracer 的顺序。
4. **骨干**还是核心里的一小段模板，只有那几个节点；它们的输入写成 `{port: ...}`，和模块一样解析。
5. **黑匣子的输入：**
   - 角色端口用固定的名字：`trust`、`refine_state`、`map_base`。L4 和今天的日志都认这些名字，所以 `localization.state` 在黑匣子里仍然叫 `refine_state`。
   - 再加上各模块 `observe` 里的项，加上骨干自己的项。
6. **配置文件：** 每个节点一份 gen 文件。合并顺序和保护规则见 8.3 节"派生"一段：物理参数由档案拥有，最后写，`modules.*` 碰不到。
7. **检查：** 今天的 `_check_graph` 照留；加上类型检查、安全规则（6.1 节）、每个角色端口只有一个生产者、必需的输入都有来源。错误信息要写清楚是哪个模块、哪个端口、什么类型。
8. **Studio 桥**（`viz_bridge.yml.in`）和 `viz_overlay.py` 改成按角色端口取来源。可选的显示端口没有就不订阅：
   - `viz.cloud`：lio3d 提供 `super_lio/cloud_body`；
   - `viz.grid`：carto2d 提供它的地图。

**验证改写没走样：**
- 改写前后，对每个树内机器人（tracer_mini、hunter_se、ref_ackermann、go2…）和两个树外包，各在三个流程里渲染一遍，逐个文件比较 `gen/` 和数据流：除了 render id 和注释，一个字都不能差。
- golden 测试原样照过。

## 11. 一致性测试

### 11.1 L0（静态）新增

- **`static.modules`：** 每个选中的模块描述合乎格式，`contract` 版本核心支持，`requires` 满足。
- **`static.types`：** 接线按类型对得上。
- **`static.safety_wiring`：** 6.1 节的规则。
- **`static.no_ros`：**
  - 渲染出来的每个节点二进制：`ldd` 的结果和 RPATH / RUNPATH 里没有 `/opt/ros`；
  - Python 节点不 import `rclpy` 或 `rospy`；
  - 节点环境里没有 `ROS_*` / `AMENT_*` 变量；
  - 包的编译缓存（`CMakeCache.txt`）里不引用 `/opt/ros`。

### 11.2 L1-loc（新，回放）

- 把回放数据喂给定位模块，单独跑，不跑别的导航模块。回放数据是一段录下来的传感器流，可选带底盘 odom，最好带真值：仿真里有真值，实车录的数据没有。
- **检查项：**
  - `loc.pose_rate`、`loc.trust_rate`、`loc.state_rate`：按契约的最低频率；
  - `loc.formats`：每条消息按注册表解析得了；
  - `loc.converges`：从给定的初始位姿出发，规定时间内 trust 变成 0、state 变成 TRACKING；
  - `loc.accuracy`：有真值时，位置和朝向误差在限度内（限度写在套件里，按模块和数据来定）；
  - `loc.initialpose`：中途给一个初始位姿，规定时间内进入 RELOCALIZING 或 CONVERGING；
  - `loc.lost`：中途把传感器停掉，1 s 内 trust 变成 2，或者已经 0.5 s 不再发（不发也算不可信，见 6.2 节）。
- **数据集放哪：** 包里，或者 `NAV_DATASETS` 指向的目录。
- **怎么录：** `nav_logger` 的日志不行，它把二进制消息只记成 `{"raw_bytes": n}`，点云和扫描都没了。所以核心加一个录制节点 `tools/conformance/recorder`：按端口把原始字节和接收时间写进文件，二进制也照存。回放工具 `tools/conformance/replay.py` 按原来的时间把它们发回去。
- **lio3d 的回放数据：**
  - 这台机器上只有旧的 ROS 2 bag（`~/nvme/tracer_slam/bags`），这次不去转换它们。
  - P4 上车时，顺便用录制节点录一段 Mid-360 加 IMU，之后再给 lio3d 补上 L1-loc。
  - 这次 lio3d 只要求 L0、L2 和实车预检（第 1 节的成功标准 3）。

### 11.3 L2（仿真）改动

- **sim2d 多出两个输出：**
  - `scan_sensor`：`scan.sensor/v1`，按档案里 2D 雷达的安装位置；
  - `odom`：`odom.wheel/v2`（带 `stamp_mono`），带可以配置的噪声。录下来的回放夹具也一律用 v2。

  原来的 `map_base` 和 `scan` 照留，作为真值。
- **描述里有 `sim:` 的定位模块，** 在 L2 里真的跑。没有的（比如 lio3d：仿真不出 3D 点云），就用核心的 `sim_truth` 模块。它把 sim2d 的真值转成契约的三个端口，取代今天在 `sim_mission` 里伪造 trust 和 state 的做法，行为不变。
- **L2 的数据流也按描述装配**（今天是 `sim_suite.py:165-211` 手写的）：sim2d 当传感器和底盘的替身，其余模块照选。
- **加两项：**
  - `S.loc_in_loop`：真定位在环时，目标照样能到；
  - `S.loc_accuracy`：全程的定位误差。

Tracer 现有的 L2 检查项和结果不变：它的 lio3d 在 L2 里用的是 `sim_truth`，和今天等价。

## 12. Cartographer 2D 包，RPLIDAR 驱动，Tracer 2D 变体

### 12.1 新包 `dora-nav-cartographer`

- 结构照 Hunter 包、Tracer 包。
- 先只在本地。GitHub 上的仓库由用户建，建好之后再推。
- 包里有：
  - `modules/_catalog/carto2d.yaml`；
  - `carto2d_dora_node`（C++）；
  - Lua 配置；
  - `tools/pbstream_to_grid`（把 pbstream 导成 pgm 和 yaml）；
  - 测试和回放数据。
- **编译：** CMake 先从 `CARTOGRAPHER_SRC`（默认 `/home/nvidia/nvme/cartographer`，钉在 `877157a`）把 Cartographer 编成静态库，装到包自己的 prefix 下，再编节点。
  - 依赖只用系统包。CMake 里显式把 `/opt/ros` 排除在搜索路径之外；L0 的 `no_ros` 会检查。
  - 上游的测试和 gRPC 关掉。

**节点 `carto2d_dora_node`：**
- **输入：**
  - `scan`：`scan.sensor/v1`，按安装位置转换到 tracking 坐标系（base_footprint）；
  - `odom`：`odom.wheel/v2`，可选（`optional` 只表示"没有生产者时不接"；有生产者但类型不在 `accepts` 里，照样报错）；
  - `initialpose`；
  - `tick`。
- **SLAM 模式**（mapping 流程）：用 `MapBuilder`，一条轨迹。保存（收到 Stop，或者以后的 `save_map` 命令）**严格按这个顺序**（审阅后改）：
  1. 对当前轨迹 `FinishTrajectory`；从这时起不再加任何数据。
  2. 调 `pose_graph()->RunFinalOptimization()`。它会等后台所有计算做完（`WaitForAllComputations`，`pose_graph_2d.cc:841-858`），最后的回环才算进去。
  3. 从**同一个**优化后的状态导出所有产物，都先写到临时文件：
     - `SerializeStateToFile` 写 pbstream；
     - 按同一组子图位姿，用 `io/submap_painter` 画占据栅格，写 pgm 和 yaml；
     - 写坐标系偏移文件 `map.carto.yaml`。
  4. **按版本目录写，最后只切换一个指针**（第三轮审阅后改：几个文件分别改名，做不到整套原子替换，rename(2) 只对单个路径是原子的）：
     - 所有产物写进一个新的版本目录 `<地图目录>/versions/<UTC 时间>/`，最后写清单 `manifest.yaml`（每个文件的名字和 sha256）。逐个文件 fsync，再 fsync 这个目录。
     - 然后只做一次原子切换：在旁边新建符号链接 `current.tmp` 指向这个版本目录，再 `rename("current.tmp", "current")`。
     - 切换之前任何一步失败：`current` 还指向旧版本，没有清单的版本目录算不完整、一律忽略；`state` 报 FAILED 并写明原因，节点以非零码退出。
     - 旧版本留着，由地图工具按需清理（默认保留最近 5 个）。
  5. 最终优化可能要几秒到几十秒。停 mapping 流程的工具要给足等待时间（`dora stop --grace-duration`，默认 120 s），并且在日志里等到"已保存"再结束。
- **定位模式**（nav 和 localization 流程）：
  - 加载 pbstream，把它冻结（`LoadState(frozen=true)`），再开一条带 `pure_localization_trimmer` 的轨迹。
  - 选项里设 `collate_by_trajectory: true`，让每条轨迹有自己的排序队列，作为第二道保险。
  - **重定位，严格按这个顺序**（收到初始位姿时，审阅后改）：
    1. 立即发 trust = 2、state = RELOCALIZING；
    2. 对旧轨迹 `FinishTrajectory`。共享排序器会把它的队列标记为结束，不再等它的数据（`ordered_multi_queue.cc`）；
    3. 用 `initial_trajectory_pose` 开新轨迹。这个接口要的是**相对于一条参考轨迹、在某个时刻的位姿**：新轨迹的全局位姿 = 参考轨迹在该时刻的全局位姿 × `relative_pose`（`pose_graph_2d.cc:1117-1119`）。所以要明确给出参考和时刻（第三轮审阅后改）：
       - 参考轨迹：冻结地图那条轨迹（`LoadState` 返回的 id 映射里取）；
       - 时刻：这条轨迹**最后一个节点**的时间；它的全局位姿 `ref` 从 `pose_graph()->GetTrajectoryNodePoses()` 取。这样插值是确定的，不会落到轨迹时间范围之外被钳住；
       - `relative_pose = ref⁻¹ × T⁻¹ × 请求的场地位姿`（T 见下面的坐标系对齐），`to_trajectory_id` 填参考轨迹的 id，`timestamp` 填上面那个时刻；
       - 单元测试：参考位姿不是单位变换（比如 (3, −2, 30°)）时，新轨迹的第一个全局位姿和 T⁻¹ × 请求的位姿相差不超过 1 cm、0.5°。
    4. 把"当前轨迹 id"切到新轨迹，之后的扫描和里程计只喂给它；
    5. 旧轨迹 id 的回调（局部 SLAM 结果）一律丢掉。
  - 验收（L1-loc 和 P4）：连续给至少三次初始位姿，包括一次在附近、一次远处（"绑架"），每次都要在规定时间内**重新收敛到真值的误差限度以内**；只看到 state 变成 RELOCALIZING 不算。
- **地图包 `carto2d_map`**（第三轮审阅后加）：定位需要的不只是 pbstream，所以三样东西定义成一个完整的地图包，作为一种场地资源：
  - `map.pbstream`；
  - 栅格 `map.pgm` 加 `map.yaml`：trust 的扫描贴合度要用它，规划器也用它；
  - `map.carto.yaml`：保存坐标系变换 T。

  再加一份 `manifest.yaml`（文件名和 sha256）。
  - 场地里写 `map: {carto2d_map: <地图目录>/current}`。规划器要的 `grid_yaml` 不单独写，由渲染器从这个包里取。
  - **渲染时只解析一次 `current`**，把版本目录的绝对路径写进所有 gen 配置（carto2d、规划器、Studio）。所以一次运行里所有读取者都固定用同一个版本；建图中途切换了版本，也不影响正在跑的导航。
  - L0 检查地图包：清单在、文件齐、sha256 对得上。
- **地图坐标系对齐（审阅后改成完整的平面刚体变换）：**
  - Cartographer 的 map 原点是建图开始的地方。建图时 `--map-origin` 给出 T = (x, y, yaw)，也就是 carto 坐标系在地图（场地）坐标系里的位姿，完整写进 `map.carto.yaml`；不给就是单位变换。
  - **输出位姿：** pose_site = T ∘ pose_carto，朝向一起转。
  - **输入的初始位姿：** pose_carto = T⁻¹ ∘ pose_site。
  - **导出的栅格：** 今天的栅格加载器只读原点的 x、y，不读 yaw（`occupancy_grid.cpp:49`）。所以栅格**直接在场地坐标系里画**：每个子图的位姿先乘上 T 再交给 `submap_painter`，画出来的 pgm 和场地坐标轴对齐，yaml 的 yaw 永远是 0。光在 yaml 里写 yaw 没有用。
  - **为什么必须连朝向一起：** 车库场地的 `start_pose` 朝向是 4.4°；只平移不转，离起点 5 m 处会差约 0.38 m。
  - **单元测试：** 非零 yaw（比如 4.4° 和 90°）下，输出位姿、初始位姿、栅格三者一致：栅格上一个已知的墙角，换算出来的位置误差小于一个格子。
- **输出：**
  - `map_base`：pose.map_base/v1，取最新的局部 SLAM 结果，乘上全局优化给出的 map ← local 变换；按扫描帧率发，约 10 Hz。
  - `trust`（我的决定，不按"最近几秒有没有约束"判断）：
    - **理由：** 车停着的时候，Cartographer 几乎不加新节点（运动过滤器默认最多 5 s 一个），也就不出新约束。按时间窗判断，trust 会在起点掉成 2，预检过不了，cmd_gate 也会把静止时发的目标全拦下。而且公开 API 拿不到局部匹配得分和约束得分。
    - **改成：** status 0 要同时满足三条：
      1. 自从这次（重新）定位开始，已经有过至少一条到冻结地图的约束，所以位姿和地图对上了；
      2. 节点自己算的**扫描贴合度**不低于 `min_match_ratio`：扫描端点落在地图占据格（导出的栅格）附近 `match_dist_m` 之内的比例，每一帧都算，不依赖 Cartographer 的内部；
      3. 车移动以后，每走 `max_dist_without_constraint_m` 就要有一条新约束；车停着的时候不要求，trust 保持。
    - 否则 status 是 2，reason 写清楚是哪一条。
  - `state`：WAIT_DATA（没有扫描）→ RELOCALIZING（有扫描，还没有约束）→ CONVERGING（有了第一条约束）→ TRACKING（trust 为 0）。丢失时回到 RELOCALIZING。
  - `grid`：可选，给 Studio 看。
- **测试：**
  - 单元测试；
  - 用仿真扫描做的回放（L1-loc）；
  - L2 在环；
  - 拿实车录的 A2M8 数据离线建图、离线定位。

### 12.2 RPLIDAR A2M8 驱动（放在 tracer-mini-dora-node 包里）

- **描述：** `role: sensor`，`kind: lidar2d`，节点 `rplidar` 输出 `scan`，类型 `scan.sensor/v1`。
- **实现：** C++，用 Slamtec 官方的无 ROS SDK（`rplidar_sdk`，BSD-2，钉一个版本，编译时下载到包的 build 目录）。
  - 扫描模式：A2M8 的标准或 express 模式，约 10 Hz。
  - 起动时检查设备健康，坏了就退出（码 2）。
  - 退出时停止扫描、停电机。
- **端口：** 档案的 `params.port`，用 `/dev/serial/by-id/...`。
- **权限：** 用户 `nvidia` 已经在 dialout 组里，要核实；没有就加，属于系统改动，要先问。
- **替身：** `fake_rplidar` 按一张场景栅格合成扫描，给 L0/L1 用。

### 12.3 Tracer Mini 2D 变体

- 机器人 `agilex_tracer_mini_2d`，在 tracer-mini-dora-node 包里。
  - 底盘、运动学、车体轮廓和 `agilex_tracer_mini` 一样。
  - `robot_id`、`apps_dir`、`dataflow_name` 用新的值，免得和现有的 `tracer` 撞上。
  - 套件 `kit.yaml` 单独一份。
- 场地 `tracer_garage_carto`：资源是 `pbstream` 加 `grid_yaml`，由 mapping 流程在实车上建出来（P4）。
- **仿真（我的决定）：**
  - 世界用今天的 `garage_20261121` 栅格，sim2d 按它合成扫描。
  - **先建一张仿真图：** mapping 流程里没有规划器，所以由测试工具里的 `sim_tour` 夹具开车。它按真值沿着场地的一圈路点给 sim2d 发速度。它只是测试工具，不属于导航，也不经过 cmd_gate，因为仿真里没有真底盘。
    - carto2d 当建图器，`--map-origin` 给世界坐标系里的起点，**带朝向**。
    - 产出 `pbstream`、栅格和 `map.carto.yaml`，作为夹具存下来（场地 `sim_garage_carto`）。
  - **L2 在环：** 规划器用 carto 导出的那张栅格，和实车一样；sim2d 照用原来的世界栅格合成扫描。两者在同一个坐标系里（见 12.1 节）。

## 13. 路线图里的每一项放在哪

| 模块 | 角色 | 主要端口类型（新加的会写进注册表） | 还要的核心改动 |
|---|---|---|---|
| FAST-LIO2 | localization（或者 lio3d 模块里的里程计节点） | `cloud.*`、`imu/v1` → 契约的三个端口 | 无 |
| Atlas-SLAM（视觉） | localization | 新的 `image.rgb/v1`、`image.depth/v1`、`camera_info/v1` | 只是在注册表里加相机类型 |
| costmap2D（单独的节点） | world_model | `grid.costmap/v1`；规划器、跟踪器改成消费它 | 写世界模型契约；规划器和跟踪器的描述改用它 |
| Grid Map / 2.5D | world_model | 新的 `gridmap/v1`（多层） | 加类型 |
| ESDF | world_model | 新的 `esdf/v1` | 加类型 |
| 语义地图 | world_model | 新的 `semantic/v1`，加上相机类型 | 加类型 |
| LightNav-0 | path_source，`goal.kind = "instruction"` | 相机类型 → `path/v1` | 写路径来源契约；任务层按 `kind` 分发（`goal/v1` 已经留了 `kind`） |
| NavDP | path_source（输出轨迹）或 tracker（输出速度） | 相机类型、位姿 → `path/v1` 或 `cmd_vel/v1` | 写跟踪器契约；安全规则已经覆盖 |
| 健康监测（借鉴 autonomy） | 观察者，喂给 cmd_gate | 读每个端口在描述里声明的频率 | cmd_gate 加一个 `hazard` 输入，以后做 |

## 14. 分阶段交付

每一阶段结束都要过两道检查：Tracer 的 golden、L2、selftest，以及两个树外包的 L2。

| 阶段 | 内容 | 验收 |
|---|---|---|
| **P1a 核心机制，不碰计划 4 改的文件**（现在开始） | 类型注册表；三份契约文档（定位、传感器、角色总览）；模块描述的格式、加载和检查（含旧驱动描述的兼容），放在新文件里；核心现有节点全部写成描述（新文件）；"渲染前后逐字比较"的测试工具，以及今天的基准渲染；录制节点和回放工具；L0 的 `no_ros` 检查 | 描述加载后再拼出来的数据流，和今天的模板渲染逐字一样（先在测试里比）；现有测试全过 |
| **P1b 渲染器换成按描述装配**（等 Xavier 把计划 4 阶段 1 推上私有库，变基以后做） | 按描述装配的渲染器，取代模板（骨干除外）；`pipeline`、`sensors` 表、场地资源表；几个包一起用（8.1a 节）；黑匣子、Studio 桥、L4 改成按角色绑定；其余 L0 检查项；包的 `provides.modules` | 所有树内机器人加两个包、三个流程渲染前后逐字一样（基准改成计划 4 阶段 1 之后的渲染）；golden、ctest、pytest、Tracer L2、selftest、两个包的 L2 都过 |
| **P2 仿真里的定位** | sim2d 输出 `scan_sensor` 和 `odom`；`sim_truth` 模块；L2 按描述装配，能在环跑真定位；L1-loc 回放工具；`scan_to_base` 模块；`fake_rplidar` | Tracer L2 结果不变；拿一个简单的测试定位模块（核心测试里的"带噪真值"模块）跑通 L1-loc 和 L2 在环 |
| **P3 Cartographer 包**（编译、节点核心逻辑、rplidar 驱动可以和 P1a 同时开始） | 编译（没有 ROS，`no_ros` 通过）；carto2d 节点的两个模式；pbstream 导栅格的工具；rplidar 驱动；Tracer 2D 变体；仿真建图，然后 L1-loc 和 L2 在环 | `agilex_tracer_mini_2d` 在仿真里 L0–L2 通过，定位真的在环；核心里搜不到 "cartographer" |
| **P4 实车** | 装 A2M8，量安装位置；只读台架；录数据；用 mapping 流程建车库的图；导出 `grid_yaml`；定位；L4（预检、武装、短目标、急停）。每一步都要现场的人 go | `agilex_tracer_mini_2d` 实车 L4 通过；包的 `claims: 4` |
| 以后 | costmap2D 拆成世界模型模块；多个路径来源和按 `kind` 分发；健康监测；路线图其余各项 | 各自另写设计 |

**和 Xavier 的配合：**
- P1 动的文件和计划 4 收尾重合。计划 4 的阶段 1 推上私有库以后，Orin 的分支变基过去，再推上 `feature/nav-modules`（要用户同意），由 Xavier 合并或者提意见。
- 计划 4 加的字段（`point_format`、`angle_min/max`、`max_vy`、`rc`…）都落到模块描述和类型里：`point_format` 就是 `cloud.<格式>/v1`。

## 15. 风险

- **渲染器改写，细节容易走样：** 比如引号、字符串和映射两种输入写法、注释。靠"三个流程、所有机器人、两个包，前后逐字比较"兜住，P1 一开始就把这个比较做成测试。
- **和计划 4 冲突：** 见第 14 节。P1 尽量做成新文件加小改动，旧函数保留一层薄的转发，方便变基。
- **Cartographer 在 aarch64 上用系统库编译：** abseil 20210324 和 protobuf 3.12 的组合，ROS 的发行版就是这么编的，说明可行；万一卡住，在包里打最小的补丁，并记下来。
- **仿真扫描太理想：** sim2d 的扫描没有噪声，carto 在仿真里会显得过好。P2 给 sim2d 加可以配置的距离噪声和丢点；实车数据集是最后的判据。
- **A2M8 的串口：** ttyUSB 编号会变（用 by-id），dialout 权限要核实，USB 供电要稳定（A2 的电机要电）。
- **算力：** carto2d 加 Mid-360 那条链不会同时跑（变体里只有一套定位）。

## 16. 留给实现者决定的

- `types.yaml` 和描述的 schema 具体写法；检查用 jsonschema 还是手写。
- 渲染器内部怎么组织，只要满足第 10 节的规则和逐字一致。
- 骨干模板剩下的形式：保留一小段模板文本，或者也写成描述、只是标成"核心固定"。
- carto2d 的 Lua 参数的初值，参照上游的 `trajectory_builder_2d.lua` 和 cartographer_ros 的 2D 示例，按 A2M8 调；`trust` 判据里阈值的初值。
- rplidar 驱动用标准模式还是 express 模式。
- L1-loc 回放数据的文件格式。
- 名字：模块名、节点 id、新的契约文档的标题。

## 17. 审阅后补的

独立审阅（2026-11-29）问了七个问题。其中六个是我的决定，已经写进上面各节：
- 几个包一起用：8.1a 节；
- 契约的频率和"不发等于不可信"：6.2 节；
- lio3d 的回放数据：11.2 节；
- carto2d 的 trust 判据：12.1 节；
- 只听的底盘：第 10 节；
- 地图坐标系对齐和仿真建图：12.1、12.3 节。

第二轮审阅（2026-11-29，用户转来，8 条，逐条在代码里核过，都成立），已经改进上面各节：
1. 配置保护：物理参数由档案拥有，`modules.*` 不能调（8.3 节，第 10 节第 6 步）；
2. 地图对齐用完整的平面刚体变换，栅格直接在场地坐标系里画（12.1 节）；
3. 重定位的顺序：撤销 trust → 结束旧轨迹 → 开新轨迹 → 切换 → 丢掉旧回调；验收要求每次都重新收敛（12.1 节）；
4. 流程的角色集合：localization 流程有 navcmd；输入可以按流程声明；mapping 的起点用 `--map-origin`（第 10 节）；
5. 传感器槽位和 IMU 规则（8.5 节）；
6. 具体类型加 `accepts`，不用通配（第 7 节）；
7. 时间基准：CLOCK_MONOTONIC、扫描的开始时刻和时长、`odom.wheel/v2`（6.3 节、第 7 节）；
8. 保存地图前必须等最终优化做完，产物原子落盘（12.1 节）。

第三轮审阅（2026-11-29，用户转来，5 条 P2，都成立；第 1 条在上游源码里核过），已经改进上面各节：
1. 初始位姿相对参考轨迹：`relative_pose = ref⁻¹ × T⁻¹ × 请求的场地位姿`，参考轨迹和时刻都明确（12.1 节）；
2. 仿真轮速和回放夹具统一用 `odom.wheel/v2`（11.3、12.1 节）；
3. 和传感器有关的配置按槽位取：`sensor_mount(slot)` 等（8.3 节）；
4. 地图包 `carto2d_map`：pbstream、栅格、变换文件加清单，整体声明、整体检查（8.2、12.1 节）；
5. 地图按版本目录写，最后原子切换一个 `current` 指针；渲染时固定版本（12.1 节）。

**用户决定（2026-11-29）：和 Xavier 的计划 4 怎么排，选了 A。**
- 现在就开始，先做不碰 `render_dataflow.py`、`render_configs.py`、`schema.py` 的部分（P1a），以及 P3 里能单独做的部分。
- 渲染器换成按描述装配（P1b），等 Xavier 把计划 4 的阶段 1 推上私有库以后，先变基再做。
- 两边都不用等，只有最后一步需要返工。
