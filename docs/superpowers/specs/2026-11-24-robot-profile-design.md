# DORA_NAV 和 Studio 与硬件解耦：机器人档案 设计

日期：2026-11-24。仓库：DORA_NAV（分支 `feature/robot-profile`，从 `feature/viz-costmap` 的 `06fac01` 开）和 dorobot-studio（新分支，从 `feat/dviz-p2-cmd` 开）。

## 用户决定

- **目标：** DORA_NAV 和 Studio（RViz 的替代）要像 ROS 2 Nav2 那样按机器人配置，同一套代码适配不同硬件。
- **参照硬件：**
  - 下一台车是 Unitree Go2（Air）加 Mid-360，用来衡量"硬件差异能有多大"，但这次不换车；
  - AgileX Hunter SE 加 RoboSense Helios-16 是另一个目标，优先级低，不在这次范围。
- **这次的范围：** 先在 Tracer Mini 上按这个目标重构，重构后验证功能不变。
- **做法：** 选 A，"一份机器人档案加生成器"。不选 B（每个节点运行时读档案）和 C（URDF/TF 路线）。
- **Go2 参照资料：** 用户 2026-09-16 在 epyc 上用 DDDMR 让 Go2 走了起来。资料在 epyc 的 `~/Public/go2_project/`：测试总结 `context/go2-2026-09-16-test-summary.md`、设计 `docs/dddmr-go2-design.md`、运行参数 `dddmr_maps/2026_09_16_23_41_19/runtime/navigation.yaml`。

## 意图

换一台车时，只需要：
1. 写一份这台车的档案；
2. 必要时加一个底盘驱动节点，或者一个雷达驱动节点。

共用的导航模块、启动脚本和 Studio 都不改，也不再复制一套 `apps/tracer`。这次先用 Tracer 证明"档案化之后行为完全不变"；同时让档案的格式能装下 Go2 的差异。差异来源是 Go2 的实测资料。

## 现状

审计结论在 2026-11-24 的会话里，要点如下：

- **节点之间的数据格式基本通用**：里程计 JSON、`cmd_vel` JSON、LaserScan 二进制、XYZI 点云。
- **车和雷达的参数散在每个节点各自的 `*_tracer.*` 配置里，好几处重复：**
  - 车身轮廓 3 份；
  - 限速 0.2 / 0.6 有 3 份配置，另有 2 处代码默认值；
  - 地图路径 4 份；
  - 雷达外参在 hdl 和 super_lio 里各写一份，靠手工保持一致。
- **启动只有 `apps/tracer/` 一套：**
  - 数据流文件里有绝对路径；
  - `autostart.sh` 里写着雷达 IP、CAN 口和旧 ROS 单元名；
  - 可视化叠加模板写死了底盘节点名 `tracer`。
- **写死在代码里、配置改不了的：**
  - `cloud_to_scan` 的高度范围和距离（`cloud_to_scan.h:14`）；
  - hdl 把 IMU 当作以 g 为单位（`json_serialization.cpp:73`）；
  - RPP 控制器原地转向的最小角速度 0.15 和增益 1.5（`rpp_controller.cpp:98`）；
  - RPP 只前进（`rpp_controller.cpp:87`）；
  - 坐标系名 `base_footprint` 和 `map`；
  - super_lio 和 hdl 只认 Mid-360 的点格式。
- **外参已经支持转角：**
  - hdl 的 `transform.lidar_to_base_link` 有 x / y / z / roll / pitch / yaw；
  - super_lio 的 `lio.extrinsic.odom_robo` 有 6 个值，`lio.extrinsic.lidar_imu` 是平移加 3×3 旋转。
- **Studio：**
  - 车身轮廓、机器人编号、模型名来自桥节点配置（Studio 仓库 `runtime/nav-bridge/config/tracer.json`）；
  - 3D 模型只有嵌在插件里的 Tracer STL（`plugins/dviz/src/robot_model.rs`）。

## Go2 带来的差异（档案必须能写下）

| 项 | Tracer Mini | Go2（参照） |
|---|---|---|
| 底盘控制 | CAN（AgileX ugv_sdk），有 RC 档、武装、电量状态 | 主机上的 `twist_bridge` 把 ROS 2 `/cmd_vel` 转成 Unitree 运动请求（API 1008）。走 CycloneDDS 加证书，domain 0，要指定网卡。里程计来自运动状态 |
| `base_link` | 在 `base_footprint` 的 (−0.11, 0, 0.065) | 机身中心，离地约 0.3 m |
| 雷达安装 | `livox_frame` 在 `base_footprint` 的 (0.03, 0, 0.414)，无转角 | 在 `base_link` 的 (0.158, 0, 0.145)，**俯仰 0.2618 rad（15°）** |
| 车身轮廓 | x ∈ [−0.31, 0.09]，y ∈ ±0.20 | 约 0.70 × 0.31 m |
| 速度 | 0.2 m/s，0.6 rad/s | 0.2 m/s 是**最低**起步速度（0.1 基本不走） |
| 运动学 | 差速，只前进 | 能横移、原地转；这次仍按差速用 |
| 雷达网络 | 雷达 192.168.2.158，本机 192.168.2.50 | 雷达 .20，本机 .101，Go2 .161（192.168.123.0/24） |
| 机身晃动 | 小 | 行走时有横滚和俯仰 |
| 安全 | RC 档接管，CAN 武装 | 杀掉转换进程不等于停车，要明确发零速度，命令要有超时保护 |

## 目标 / 非目标 / 反目标

**目标**

1. **两份档案。**
   - 机器人档案 `robots/<机器人>/robot.yaml`：车体、运动、底盘、传感器、按模块的调参、Studio 模型；
   - 场地档案 `sites/<场地>/site.yaml`：地图、冷启动位姿。
   - 一台车、一个场地，各自只写一处。
2. **生成器。** 由（机器人，场地）生成数据流文件、每个节点的配置、桥节点配置和开机参数。
3. **Tracer 迁移后行为完全不变。** 用"生成结果与现在手写的文件一致"的测试证明，再上车验证。
4. **把阻碍换车的写死值改成配置。** 默认值等于现在的值，所以 Tracer 行为不变：`cloud_to_scan` 的范围、hdl 的 IMU 单位、RPP 的最低线速度和原地转向常数。
5. **开机脚本通用化。** 用 `~/.config/dora-nav/env` 里的 `ROBOT` / `SITE` 选档案；雷达 IP、底盘链路这类开机前的等待条件来自档案。
6. **Studio 不需要任何按机器人的本地文件。**
   - 桥节点配置由档案生成；
   - 3D 模型由桥节点按需发给 Studio，Studio 收到后缓存。
7. **写一份 Go2 草稿档案。** 能通过格式校验，能生成全部节点配置，以此证明档案装得下 Go2 的差异。底盘驱动还没实现，生成数据流时要明确报"未实现"。
8. **写一份底盘接口约定文档。** 内容：输入 `cmd_vel`、`arm`、`estop`，输出 `odom`、`state`，以及各项语义。Tracer 节点已经符合。

**非目标**（以后单独做）
- Go2 底盘节点（DDS 加证书）、控制器真正输出横向速度 vy、倒车、阿克曼。
- 建图流程。
- RoboSense / Helios 前端和非 Mid-360 点格式。
- URDF 渲染和 TF 树。
- 按档案换规划器或控制器。这次规划器和控制器固定，只按档案调参。
- 多台车同时运行。

**反目标（做出来也算失败）**
- Tracer 的行为、数据流、节点名、日志位置、话题有任何变化，除非文档写明而且测试覆盖。
- 档案把模块的调参原样复制一份，又出现两处来源。
- 生成器出错时车起不来。开机脚本必须报清原因；能用上次成功生成的结果时就用它，并说明。
- Studio 要为每台车装文件或重新编译。
- 破坏现有测试、`--locked` 构建、可视化叠加的兜底启动。

## 约束

- DORA_NAV：C++17 / CMake / gtest、Python 3（PyYAML 5.4.1 已装）。Orin 上不装包、不动 dpkg。构建和测试用单独的构建目录 `$HOME/nvme/dora-lab/tmp/dora-nav-build`，不碰 `build/`（车上正在用）。
- Studio：沿用 dviz 的约束：Zenoh `=1.10.2`、`--locked`、不加新依赖、桥节点是独立工作区。
- 提交身份：
  - DORA_NAV 用 `bobd988 <dingxinmin.bob@gmail.com>`；
  - Studio 用 `bobdingai <dingxinmin@gmail.com>`；
  - 尾行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`；
  - 只在本地提交。
- 车上 dora-nav 在跑。部署、重启、动车都按惯例先问；子代理不跑 dora、不碰 systemd 和 CAN。

## 方案（已选 A）

1. **A（选定）：档案加生成器。** 由档案生成数据流文件和各节点的配置文件，节点照旧读自己的配置。
   - 改动最小；
   - 能用"生成结果和现在一致"证明 Tracer 行为不变；
   - 代价是多一个生成器要维护。
2. **B（不选）：每个节点运行时读档案。** C++、Python、Rust 三种语言都要解析同一个格式，所有模块和档案格式绑死，很难证明行为不变。
3. **C（不选）：URDF 加 TF。** Dora 没有 TF，凡用到外参的节点都要加查询代码，改动最大，现在用不上。档案里可以引用 URDF 给 Studio 用，这一点留到以后。

## 设计

### 1. 约定（固定，不进档案）

- **坐标系：**
  - 全局坐标系叫 `map`；
  - 导航用的车体坐标系叫 `base_footprint`，定义为车体参考点在地面上的投影。差速车取转向中心，腿式机器人取机身中心正下方；
  - 所有车体相关的量（轮廓、传感器安装、障碍物高度范围）都相对 `base_footprint`。
  - 理由：现在的代码和日志全按这个约定写，固定下来就不用改节点，Go2 也套得上。
- **两个名字，各管各的（审查后定，我的决定）：**
  - 档案名，比如 `tracer_mini`，只用来选档案；
  - `robot_id`，比如 `tracer`，用于 Studio、Zenoh 话题前缀 `dviz/<robot_id>/…` 和数据流名的默认前缀。
  - Tracer 的 `robot_id` 保持 `tracer`，话题不变。
- **底盘节点的接口**按"底盘接口约定"（见 §6），节点 id 由档案给出。

### 2. 机器人档案 `robots/<机器人>/robot.yaml`

格式示意如下。最终字段名由实现者定，但每一类都必须有：

```yaml
robot: tracer_mini                # 档案名
robot_id: tracer                  # Studio / Zenoh 用的机器人编号
apps_dir: tracer                  # 生成的数据流放在 apps/<apps_dir>/（见 §5）
dataflow_name: tracer-nav         # 默认 <robot_id>-nav；Tracer 保持现名
base:
  footprint: [[0.09, 0.20], [0.09, -0.20], [-0.31, -0.20], [-0.31, 0.20]]
  base_link: {xyz: [-0.11, 0, 0.065], rpy: [0, 0, 0]}     # base_link 在 base_footprint 下（Studio 模型、Go2 机身高度用）
kinematics:
  type: differential              # 这次只接受 differential；omni / ackermann 校验时报"未实现"
  max_linear: 0.2                 # m/s，限速的唯一来源：控制器、安全门、底盘节点都从这里取
  max_angular: 0.6                # rad/s
  min_linear: 0.0                 # 行走最低线速度（死区），Go2 是 0.2
  rotate_to_heading: {min_angle: 0.785, angular_vel: 0.6}       # 行进中先原地转向（现有配置项）
  final_heading: {min_angular_vel: 0.15, gain: 1.5}             # 到点后原地转到目标朝向（现在写死在 rpp_controller.cpp:98）
chassis:
  driver: tracer_agilex           # 驱动描述（见 §3）
  node_id: tracer
  params: {port: can_usb}         # 原样并入底盘节点配置
sensors:
  lidar:
    driver: livox_mid360
    mount: {xyz: [0.03, 0, 0.414], rpy: [0, 0, 0]}        # livox_frame 在 base_footprint 下
    imu_in_lidar: {xyz: [0.011, 0.02329, -0.04412], rpy: [0, 0, 0]}   # Mid-360 手册
    imu_accel_unit: g
    network: {nic: eno1, host_ip: 192.168.2.50, lidar_ip: 192.168.2.158}
obstacles:
  z_band: [0.10, 0.60]            # cloud_to_scan，相对 base_footprint
  range: [0.15, 8.0]
modules:                          # 按模块的调参覆盖（Nav2 参数文件式）；没写的取模块的中性默认值
  pure_pursuit: { ... }
  astar_planner: { ... }
  loc_trust: { ... }
  loc_refine: { ... }
  hdl: { ... }
  super_lio: { ... }
  cmd_gate: { ... }
  goal_resume: { ... }
bringup:
  wait_for: [{ping: 192.168.2.158}, {link_up: can_usb}]
  conflicting_user_units: [superlio-loc, tracer-loc]
studio:
  model: {file: model/tracer_mini.stl, color: [64, 64, 64, 255],   # 相对档案目录；STL / OBJ / GLB
          pose: {xyz: [0, 0, 0], rpy: [0, 0, 0]}}                   # 模型在 base_footprint 下的位姿（Tracer 的 STL 本来就在 base_footprint 下）
```

- **派生值由生成器算，不允许手写第二份：**
  - hdl 的 `lidar_to_base_link`：`mount` 的逆变换；
  - super_lio 的 `odom_robo`：`mount` 和 `imu_in_lidar` 复合，得到 IMU 在 `base_footprint` 下的位姿。
    - 注意 `odom_robo` 的角度单位是**度**，按 ZYX 顺序，加载时转置（`param_loader.cpp:82-86`）；档案里的 rpy 是弧度，生成器负责换算。
    - **已知的微小变化（审查发现，我的决定）：** 现在的 (0.041, 0.023, 0.370) 是从 URDF 四舍五入来的，派生出的精确值是 (0.041, 0.02329, 0.36988)，差 0.29 mm 和 0.12 mm。采用派生值；一致性测试对这一项放宽到 1 mm，并在测试和变更说明里写明。
  - super_lio 的 `lidar_imu`：`imu_in_lidar` 的逆；
  - 停车区：`footprint` 外扩 0.10 m。现在是手写的多边形，改为派生，结果要与现值一致；
  - 规划器的 `clearance_radius`：现为 0.35，派生规则由实现者从现值反推并写进文档；
  - 各处限速。
- **按模块覆盖里只放调参**（前视距离、可信度阈值、NDT 分辨率等），不放上面这些物理量。实现者把现在的 `*_tracer.*` 拆成两部分："模块中性默认"留在模块目录里，"Tracer 调参"移进档案。

### 3. 驱动描述

驱动描述放在 `robots/_drivers/<驱动>.yaml`（我的决定：不和机器人混在一起）。每个驱动描述写明：

- 数据流里的节点块模板：可执行路径、环境变量、输入输出、重启策略。Tracer 的底盘块要和现在的 `tracer` 节点逐字段一致。
- 它的配置文件由哪些档案字段生成。
- 是否已实现。Go2 的 `go2_twist` 驱动先写成"未实现"。

雷达驱动同理：`livox_mid360` 对应现在的 `livox` 节点块，`MID360_tracer.json` 里的网络段由档案 `sensors.lidar.network` 生成。

### 4. 场地档案 `sites/<场地>/site.yaml`

```yaml
site: garage_20261121
map: {pcd: /home/nvidia/nvme/tracer_slam/maps/garage_20261121/map.pcd,
      grid_yaml: /home/nvidia/nvme/tracer_slam/maps/garage_20261121/map.yaml}
start_pose: {x: -0.06, y: 0.015, yaw_deg: 4.4}    # 车体冷启动位姿；hdl 的 initial_pose（雷达位姿）由它和 mount 复合得到
```

现在的 hdl `initial_pose` 是 (−0.0301, 0.0173, 0.414)，四元数 z 为 0.03839。它就是 `start_pose` 和 `mount` 复合的结果，生成结果要在 1e-6 内一致。

### 5. 生成器

- **位置和形式：**
  - `tools/profile/`（Python 3，只用标准库加 PyYAML）；
  - 命令行 `render.py --robot <r> --site <s>`。
- **输出位置（审查后定，我的决定）：** Dora 按数据流文件所在目录解析相对路径、写日志（`out/<uuid>`），所以：
  - 生成的数据流写在 `apps/<apps_dir>/<dataflow_name>.gen.yml`。Tracer 就在现在的 `apps/tracer/`，所以 `../../build/...` 这类相对路径、`nav_logger.py`、日志目录 `apps/tracer/out/<uuid>`、`autostart.sh` 和桥节点读日志的位置都不变；
  - 节点配置写在同一目录的 `gen/` 子目录；
  - 两者都不进版本库，和现在的 `tracer_nav.viz.yml` 一样。
  - 一致性比较时，可执行路径必须逐字相同，只有配置文件路径允许指向 `gen/`。
- **输出：**
  - 数据流文件：现在 `tracer_nav.yml` 的通用部分做成模板，加上驱动描述里的节点块；
  - 每个节点的配置文件；
  - 桥节点配置 `bridge.json`；
  - `bringup.env`：等待条件、数据流名、要拒绝的 ROS 单元。
- **校验：**
  - 未知字段、缺字段、类型错、未实现的运动学或驱动，都报清楚是哪个文件、哪个字段，以非零退出；
  - 只生成配置时（`--configs-only`），未实现的驱动不报错。
- **输出要确定**：同样的输入，逐字节相同的输出。用排好序的键、固定的浮点格式。
- **可视化叠加：**
  - `viz_overlay.py` 继续负责把桥节点加进数据流，输入改为生成的数据流和 `bridge.json`；
  - `viz_bridge.yml.in` 里的 `tracer/state` 改为占位符，由档案的 `chassis.node_id` 填。

### 6. 底盘接口约定（文档：`docs/CHASSIS_CONTRACT.md`）

- **输入：**
  - `cmd_vel`：`{linear{x,y,z}, angular{x,y,z}}`，机体系。差速车只用 x 和角速度 z；
  - `arm`：`{"arm":bool}`；
  - `estop`：`{"estop":bool}`，电平信号；
  - `tick`。
- **输出：**
  - `odom`：可选，里程计 JSON；
  - `state`：`{"armed":bool,"reason":str, ...}`，安全门会读它。
- **必须做到：**
  - 撤防、急停、命令超时这三种情况下，持续向硬件发零速度；
  - 节点重启后处于撤防状态；
  - 底盘自己撤防时（比如 RC 接管、故障），在 `state` 里报出来。
- **腿式机器人：** 急停的意思是"停止行走、站稳"，不是断电机。

### 7. 节点代码改动（默认值都等于现在的值）

| 模块 | 改动 |
|---|---|
| `cloud_to_scan` | **代码不用改**：它已经接受可选的 argv[1] JSON（z、距离、角度、步长，见 `cloud_to_scan_node.cpp:3,24-35`）。只需在生成的数据流里传参数，值来自档案的 `obstacles` |
| `hdl_localization_dora` | 配置 `imu.acceleration_unit`：`g`（默认，乘 9.80665）或 `mps2`（不乘） |
| `pure_pursuit_dora` | 配置 `min_linear_vel`（默认 0，不限）：车要动时线速度不低于它，但到点停车和碰撞停车仍输出 0；配置 `final_heading_min_angular_vel`（默认 0.15）和 `final_heading_gain`（默认 1.5）。这两项只用于到点后转到目标朝向，见 `rpp_controller.cpp:98` |
| 所有节点 | 生成的数据流给每个节点都明确传配置路径。super_lio、loc_refine、loc_trust、cmd_gate、goal_resume、tracer 都已接受 argv[1]，不用加参数。代码里默认的 `*_tracer.*` 文件名改为指向模块的中性默认文件；只影响不带参数的运行，部署的数据流都带参数。`apps/super_lio.yml` 改为明确传参数 |
| 单元测试 | `test_param_loader.cpp:21`、`test_driver.cpp:52`、`test_planner.cpp:234`、`test_rpp.cpp:22` 读的 tracer 配置改为读 `tests/golden/tracer_mini/` 里内容相同的文件。只改路径，不算破坏测试 |

### 8. 开机和部署

- **`autostart.sh` 通用化：**
  - 从环境文件读 `ROBOT`（默认 `tracer_mini`）和 `SITE`（默认 `garage_20261121`）；
  - 运行生成器，读 `bringup.env`，按其中的条件等待；
  - 启动生成的数据流（加或不加桥节点的逻辑不变）。
- **生成失败时：** 打印原因。如果上次成功生成的目录还在，就用它并说明；否则退出，车不启动，和现在配置错时一样。
- **少改动：** systemd 单元、`install_autostart.sh`、`autostop.sh` 尽量不动；位置可以留在 `apps/tracer/`，也可以挪到 `apps/robot/`，由实现者定，但现有的 `dora-nav.service` 必须继续可用。
- **旧文件的去留：**
  - 现在的 `*_tracer.*` 配置、`apps/tracer/hdl_tracer_live.json`（hdl 实际用的是这一份）和 `tracer_nav.yml`，在一致性测试通过后搬进基准目录 `tests/golden/tracer_mini/`，只给测试用；
  - 模块目录里没被现场使用的 `hdl_localization_tracer.json` 留作模块示例，不进一致性比较；
  - 还引用它们的地方（`apps/nav_sim2d.yml`、Studio 仓库的 `tests/sim` 和 `tests/replay` 模板）改为用 `apps/tracer/gen/` 里生成的配置。跑这些之前，脚本先运行一次生成器。
- **仿真（审查后定，我的决定）：** 这次不生成 sim2d 自己的配置（`sim2d_garage.json`、`mission_garage.json` 留在原处）。从派生量里去掉 `sensor_xy`，按档案生成仿真配置以后再做。
- **桥节点配置的来源（审查后定，我的决定）：**
  - 生成器在 DORA_NAV 里自带一份 `bridge.json` 模板，监听地址、频率、颜色、线宽等默认值照抄现在的 `tracer.json`；机器人相关的字段来自档案。不跨仓库读 Studio 的文件。
  - **命令通道开关**按 P2 设计的规则，"仓库默认关闭，由车上显式打开"：档案里不写；生成器读 `~/.config/dora-nav/env` 的 `NAV_VIZ_CMD_GOAL_ENABLED=1`，有这一行时才打开。
  - `NAV_VIZ_BRIDGE_CONFIG` 设了就照旧以它为准，便于兼容。部署时（经用户同意）从环境文件里去掉这一行，改用生成的 `bridge.json`。
- **重新编译 `build/`：** 第 7 节的代码改动要上车，就得重新编译车上用的 `build/`。这一步属于部署，按惯例先问用户（交付③时做过同样的操作）。

### 9. Studio（dorobot-studio）

- **桥节点：**
  - 配置由生成器写进 `apps/<apps_dir>/gen/bridge.json`，内容包括 `robot_id`、`footprint`、模型信息；
  - 仓库里的 `config/tracer.json` 留作示例和默认值。
- **模型由桥节点提供：**
  - 新增配置 `robot_model_file`（STL / OBJ / GLB，≤ 4 MB）、`robot_model_color`、`robot_model_pose`（模型在 `base_footprint` 下的位姿，默认不变换），以及 `robot_model_sha256`。
  - sha256 由生成器用 Python 的 `hashlib` 算好写进 `bridge.json`，桥节点只转发，不在 Rust 里算哈希，所以不加新依赖。
  - 新增 Zenoh queryable `dviz/<robot_id>/model`，回复格式为 `{sha256, media_type, color, pose}` 加文件内容；
  - `nav/status` 里加上 `robot_model_sha256`。
- **Studio 插件：**
  - 收到带新 sha 的状态时查询一次模型，按 sha 缓存在内存里，交给 Rerun 作 `Asset3D` 显示；
  - 桥节点没有提供模型时（旧版桥节点），仍用嵌在插件里的 `tracer_mini`。
- **2D 视图**本来就用桥节点给的车身轮廓，不用改。
- **Tracer 模型文件**从 Studio 仓库的 `plugins/dviz/assets/tracer_mini.stl` 复制到 `robots/tracer_mini/model/`，连同 Apache-2.0 的说明。
- **Go2 模型**留到 Go2 项目再做：要把官方 DAE 转成 STL / GLB，许可证 BSD-3。

## 验证

1. **一致性（核心）：**
   - `render(tracer_mini, garage_20261121)` 生成的每个节点配置，和基准目录里现在的文件在语义上相等（解析后比较，忽略 `_comment`；浮点在 1e-6 内）；
   - 生成的数据流和现在的 `tracer_nav.yml` 比较：节点 id、可执行路径、环境变量、输入来源、输出、重启策略逐项相等；只允许配置路径指向生成目录；
   - 生成的 `bridge.json`（在 `NAV_VIZ_CMD_GOAL_ENABLED=1` 下）和现在车上装的桥节点配置相等，模型字段除外。
   - 允许的唯一数值差异是 `odom_robo` 的 ≤ 0.3 mm（见 §2），测试里单独列出。
2. **单元测试：**
   - 生成器的校验和派生计算，包括带转角的安装：用 Go2 的 15° 俯仰算 `lidar_to_base_link`、`odom_robo`，和手算结果比对；
   - 输出逐字节可重复；
   - 第 7 节每项改动：默认值等于现在的行为，新值生效。
3. **Go2 草稿档案**：通过校验，`--configs-only` 能生成全部节点配置；生成数据流时报"驱动 go2_twist 未实现"。
4. **离线**（主控在用户同意后运行 dora）：Studio 仓库的回放和仿真两套测试，改用生成的配置后照样全部通过（回放 PASS，命令核对 10 项 PASS）。
5. **实车**（部署和重启先问；动车每次等用户说 go）：
   - 用生成的数据流重启 dora-nav：15 个节点，桥节点命令通道开着，车前检查通过；
   - Studio 连上后，模型通过查询拿到并显示；
   - `2D Pose Estimate`；一个短目标；
   - E-STOP 在车静止时测，用户可以选择跳过。

## 工作量（粗估）

- DORA_NAV（档案、生成器、驱动描述、节点改动、开机、测试）：5–7 人日。
- Studio（桥节点模型查询、插件取模型和缓存）：2–3 人日。
- 离线和实车验证：1 人日。

## 留给实现者

- 档案和驱动描述的确切字段名、文件布局、模板写法。
- 把现在的 `*_tracer.*` 拆成"模块中性默认"和"Tracer 调参"的具体分法。约束只有一条：一致性测试通过，物理量不重复。
- `clearance_radius`、停车区的派生规则（以现值为准）。
- `autostart.sh` 放在哪个目录，以及"用上次成功生成的结果"怎么记录。
- 模型查询的报文细节和缓存策略。
