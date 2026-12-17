# 机器人档案和场地档案

DORA_NAV 按"机器人档案 + 场地档案"配置：一台车的物理量只写一处，一个场地的地图只写一处，生成器 `tools/profile/render.py` 由它们生成数据流、每个节点的配置、可视化桥的配置和开机参数。节点照旧读自己的配置文件；共用的导航模块、开机脚本和 Studio 都不按车改。

**接口版本：`robot_profile` 1.6（档案和场地）、`driver_description` 1.2（驱动描述）、`bridge_json` 1.0（生成的 `bridge.json`）**（`contracts/versions.yaml`；什么时候升小版本、大版本，见 `contracts/README.md`；变化记录 `contracts/CHANGELOG.md`）。车型包在清单里声明它需要的范围（`docs/INTEGRATION.md` 第 9 节）。

接入一台新车的完整步骤和两个真车例子：`docs/INTEGRATION.md`。底盘节点要守的接口：`docs/CHASSIS_CONTRACT.md`。（设计过程的记录在 `docs/superpowers/specs/2026-11-24-robot-profile-design.md`，字段和行为以本文为准。）

## 文件

| 文件 | 内容 |
|---|---|
| `robots/<档案名>/robot.yaml` | 机器人档案：车体、运动、底盘、传感器、按模块的调参、开机条件、Studio 模型 |
| `sites/<场地名>/site.yaml` | 场地档案：地图、冷启动位姿 |
| `robots/_drivers/<驱动>.yaml` | 驱动描述：底盘或雷达驱动在数据流里的节点块、它的配置怎么生成、是否已实现 |
| 各模块的 `config/*_default.*` | 模块的中性默认配置（不含任何车或场地的值）。`astar_planner` 的是 `astar_planner_config.json`，`hybrid_astar` 的是 `modules/planner/global_planner/hybrid_astar_dora/config/hybrid_astar_default.json` |
| `modules/_catalog/` | 模块描述：数据流按它们装配（`tools/profile/profile_lib/assemble.py`，没有数据流模板了）。`tools/profile/templates/bridge.json` 是桥配置模板 |
| `tests/golden/tracer_mini/` | 档案化以前 Tracer 手写的配置和数据流（06fac01 的原样拷贝）和车上装的桥配置。只给一致性测试用 |

现有档案：`robots/tracer_mini`（AgileX Tracer Mini + Mid-360，Orin，车上在用，L4 通过：**真车的差速例子**）、`robots/hunter_se`（AgileX Hunter SE + RoboSense Helios-16P + WitMotion HWT9073 独立 IMU，Xavier，驱动 `hunter_v2`：**真车的阿克曼例子**；L0–L2 通过，实车到过 A′、B、C，掉头 D 还没到）、`robots/sensor_rig_helios_wit`（Hunter 上的传感器组，只用来建图，不是套件）、`robots/go2_mid360`（Unitree Go2 + Mid-360，第二期做成的套件：替身和仿真上过了 L0–L2，L4 还没做）、`robots/ref_ackermann`（一致性工具的阿克曼**参考车**：车和它的底盘协议都是自编的，不对应任何真实硬件，所有数都是测试值，只用来跑阿克曼的检查，不是真车的模板）。现有场地：`sites/garage_20261121`（Tracer 的车库，Orin 上的路径）、`sites/garage_20261121_opt5`（同一张地图，opt5 上的路径）、`sites/area_3p2x4p6_20261127`（Hunter 的测试区，地图在 Xavier 上，不在仓库里；不用 ROS 建的图，做法写在它的 `site.yaml` 开头）、`sites/sim_box_3p2x4p6`（自编的 3.2 × 4.6 m 方盒子房间，只在仿真里用，`ref_ackermann` 的 L2 用它；地图是生成的，放在仓库里、和 `site.yaml` 同目录（相对路径），任何检出上都能直接用；`python3 tools/profile/make_box_site.py sites/sim_box_3p2x4p6` 重新生成同样的字节）。

## 约定（不进档案）

- 全局坐标系 `map`。车体坐标系 `base_footprint`：车体参考点在地面上的投影。差速车取转向中心，阿克曼车取**后轴中点**在地面上的投影（阿克曼车绕后轴线上的一点转弯，规划器和仿真都按这个原点算外廓和转弯），腿式机器人取机身中心正下方。轮廓、传感器安装、障碍物高度范围都相对 `base_footprint`。
- 档案里的角度都是**弧度**，位姿写成 `{xyz: [x, y, z], rpy: [roll, pitch, yaw]}`，旋转 R = Rz(yaw)·Ry(pitch)·Rx(roll)。`pitch` 为正是机头朝下。
- 两个名字：档案名（`tracer_mini`）只用来选档案，必须和目录名相同；`robot_id`（`tracer`）用于 Studio、Zenoh 话题前缀 `dviz/<robot_id>/…` 和数据流名的默认前缀。

## 机器人档案 `robot.yaml` 的字段

写错字段名、类型不对、缺必填字段、重复的键、非有限的数，都报出文件和字段路径，退出码 2，不会悄悄取默认值。

| 字段 | 必填 / 默认 | 说明 |
|---|---|---|
| `robot` | 必填 | 档案名，等于目录名 |
| `robot_id` | 必填 | Studio / Zenoh 用的机器人编号 |
| `apps_dir` | 默认 `robot_id` | 生成结果放在 `apps/<apps_dir>/`。Tracer 是 `tracer` |
| `dataflow_name` | 默认 `<robot_id>-nav` | 数据流名（`dora start --name`），也是文件名 `<dataflow_name>.gen.yml` |
| `base.footprint` | 必填 | 车体轮廓，凸多边形，≥ 3 个点 `[x, y]` |
| `base.base_link` | 默认不变换 | `base_link` 在 `base_footprint` 下的位姿（Go2：机身中心离地 0.30 m） |
| `base.stop_zone_margin` | 默认 0.10，≥ 0 | m，控制器的停车区 = 轮廓外扩这么多（`pure_pursuit.json` 的 `stop_zone`）。车更快、更大时加大 |
| `base.plan_clearance` | 默认 0.05，≥ 0 | m，阿克曼规划器（Hybrid-A*）的碰撞轮廓 = 轮廓外扩 `stop_zone_margin + plan_clearance`，让路径离障碍至少一个停车区再多这么多 |
| `kinematics.type` | 必填 | `differential` 或 `ackermann`（全向报"未实现"） |
| `kinematics.max_linear` / `max_angular` | `max_linear` 必填，> 0；`max_angular` 差速车必填，阿克曼车可不写 | m/s、rad/s。限速的唯一来源：控制器、安全门、底盘节点都从这里取。阿克曼车不写 `max_angular` 时派生为 `max_linear / min_turning_radius`（写了就用写的） |
| `kinematics.wheelbase` | 阿克曼必填，> 0 | m，前后轴距。差速车写了报错 |
| `kinematics.max_steering_angle` | 阿克曼必填，(0, π/2) | rad，**等效单车模型的中心角**（不是内轮角、方向盘角）。硬件的转向量怎么换成它由驱动负责（`docs/CHASSIS_CONTRACT.md` "阿克曼"）。差速车写了报错 |
| `kinematics.max_reverse` | 默认 0，范围 0 ≤ … ≤ `max_linear` | m/s，最大倒车速度；0 = 不倒车。阿克曼车：规划器可倒车、控制器跟倒车段、`cmd_gate` 的下限 `min_vx`。差速车也可以写（> 0 时只放开 `cmd_gate` 的倒车下限 `min_vx`；A* 和差速控制器本来就不规划倒车，它们的配置不变；底盘驱动要自己能倒车）；不写或 0 时生成结果和以前一样 |
| `kinematics.min_turning_radius` | 派生，不能写 | `wheelbase / tan(max_steering_angle)`，只在加载档案时算这一处；差速车没有。写了会报字段未知 |
| `kinematics.min_linear` | 默认 0 | 行走的最低线速度（死区），≤ `max_linear`。Go2 是 0.2 |
| `kinematics.rotate_to_heading` | `{min_angle: 0.785, angular_vel: max_angular}` | 行进中先原地转向的角度门限和角速度 |
| `kinematics.final_heading` | `{min_angular_vel: 0.15, gain: 1.5}` | 到点后原地转到目标朝向 |
| `chassis.driver` | 必填 | 底盘驱动描述的名字 |
| `chassis.node_id` | 必填 | 数据流里底盘节点的 id |
| `chassis.params` | 默认 `{}` | 原样并入底盘节点的配置（Tracer：`port: can_usb`） |
| `sensors` | 默认 `{}` | 机器人的传感器，**按名字的表**：`sensors.<名字>`。名字用字母、数字、`_`、`-`，不以数字或 `-` 开头（它成为节点 id 和配置文件名）。`lidar` 和 `imu` 这两个名字保留今天的专用字段（下面几行）；别的名字是通用实例，写 `{driver, mount, params}`（下面两行）。`sensors.lidar` 不再必填：选中的模块需要哪些槽位，就必须绑上哪些，没有就报错，写明缺哪个槽位（"传感器槽位和 IMU 规则"，`docs/NAV_MODULES.md`）。只写 `sensors.<名字>` 的新档案没有 `sensors.lidar`，开机要 ping 的雷达 IP（`bringup.env` 的 `WAIT_PING`）没有，`sim2d.json` 的 `sensor_xy` 取绑到 `lidar3d`、其次 `lidar2d` 槽位的传感器的 `mount` 的 x、y，都没有时是 `[0, 0]` |
| `sensors.<名字>.driver` | 通用实例必填 | 驱动描述的名字：`robots/_drivers/` 里**新格式**的描述（顶层有 `module:`，`role: sensor`，见"驱动描述"一节和 `docs/NAV_MODULES.md`）。旧格式的描述只有 `sensors.lidar` 和 `sensors.imu` 能用 |
| `sensors.<名字>.mount` / `.params` | `mount` 必填；`params` 默认 `{}` | 传感器坐标系在 `base_footprint` 下的位姿；`params` 并入这个实例的节点配置，描述的 `config.required_params` 里的键必须有。描述里用 `self.mount`、`self.params.<键>` 引用它们 |
| `sensors.lidar.driver` | 写了 `sensors.lidar` 时必填 | 雷达驱动描述的名字 |
| `sensors.lidar.mount` | 写了 `sensors.lidar` 时必填 | 雷达坐标系（`livox_frame`）在 `base_footprint` 下的位姿 |
| `sensors.lidar.imu_in_lidar` | 默认不变换 | 雷达内置 IMU 在雷达坐标系下的位姿（Mid-360 手册：(0.011, 0.02329, −0.04412)）。写了 `sensors.imu` 就不能再写它（两个来源，报错） |
| `sensors.lidar.imu_accel_unit` | 默认 `g` | 雷达内置 IMU 的加速度单位：`g` 或 `mps2`（独立 IMU 用 `sensors.imu.accel_unit`） |
| `sensors.lidar.network` | 默认 `{}` | `nic`、`host_ip`、`lidar_ip`，驱动要的话还有别的键（比如 `msop_port`、`difop_port`）。驱动描述的 `config.from_profile` 用到哪些就写哪些进雷达配置；`lidar_ip` 也是开机要 ping 的地址；`nic` 现在只作说明 |
| `sensors.imu` | 可不写 | **独立 IMU**（雷达没有内置 IMU 时必须写：雷达驱动的 `node.outputs` 里没有 `imu`，又没写 `sensors.imu`，生成时报错）。没有这一项时 IMU 就是雷达内置的那个（`sensors.lidar.imu_in_lidar`） |
| `sensors.imu.driver` | 必填 | IMU 驱动描述的名字（`kind: imu`） |
| `sensors.imu.mount` | 必填 | IMU 坐标系在 `base_footprint` 下的位姿（和 `sensors.lidar.mount` 一样的写法）。生成器由它和 `sensors.lidar.mount` 算出雷达到 IMU 的外参 |
| `sensors.imu.accel_unit` | 默认 `g` | IMU 的加速度单位：`g` 或 `mps2` |
| `sensors.imu.params` | 默认 `{}` | 原样并入 IMU 节点的配置（像 `chassis.params`）：串口、波特率等。驱动描述的 `config.required_params` 里的键必须有 |
| `pipeline` | 默认 `{}`（今天的数据流） | 每个角色用哪个模块，和传感器槽位绑哪个实例。没写的角色用默认：`localization: lio3d_hdl`、`mapper: super_lio_map`、`obstacle: cloud_to_scan`、`tracker: pure_pursuit`，`path_source` 看运动学（差速 `astar_planner`，阿克曼 `hybrid_astar`）。骨干（navcmd、goal_resume、cmd_gate、nav_logger、网关）、底盘和传感器不在这里选：骨干由核心固定，底盘是 `chassis.driver`，传感器是 `sensors` |
| `pipeline.<角色>` | 可不写 | 角色是 `localization`、`mapper`、`obstacle`、`path_source`、`tracker` 之一，值是模块名（核心的 `modules/_catalog/` 或包里的）。别的角色名报错；模块不存在、角色不对（它的 `role` 和 `also` 里没有这个角色）、不参与某个流程，都报错并写明文件。每一项在所有流程里都检查，`pipeline.mapper` 写错 nav 渲染也报错 |
| `pipeline.bindings` | 可不写 | `{<模块>.<槽位>: <传感器名>}`：同一种传感器有好几个时，模块的槽位（`lidar3d`、`lidar2d`、`imu`、`camera`）绑哪一个。只有一个的种类自动绑。每一项只对写的那个模块生效，模块要在 pipeline 里，槽位是它用的，传感器是档案里的、种类对得上（`imu` 槽位可以是 `imu` 种类，或者带 imu 输出的 3D 雷达）。规则全文见 `docs/NAV_MODULES.md` 的"传感器槽位和 IMU 规则" |
| `obstacles.z_band` | 默认 `[0.10, 0.60]` | 点云转激光的高度范围（相对 `base_footprint`） |
| `obstacles.range` | 默认 `[0.15, 8.0]` | 点云转激光的距离范围 |
| `obstacles.angle_min` / `obstacles.angle_max` | 可不写（= −π / π），−π ≤ `angle_min` < `angle_max` ≤ π | rad，`base_footprint` 下（x 向前、逆时针为正）点云转激光保留的扇区：视场不到 360° 的雷达，或车身挡住一部分视野时用。不写时不进 `cloud_to_scan.json`（节点按 ±π） |
| `obstacles.self_filter_margin` | 可不写（= 不滤自身点），0 ≤ 它 < `base.stop_zone_margin` | m，**自身点过滤**：雷达看到的车身自己的点（Hunter SE 前装 Helios 看到车尾边缘，2026-11-29）不算障碍。`cloud_to_scan` 在分扇区之前丢掉落在轮廓外扩这么多的多边形里的点，所以停车区、碰撞预测、规划器的实时障碍 / `start_in_lethal`、Studio 看到的激光都没有它们；同一个多边形也写给 `pure_pursuit`（第二道防线：不经过 `cloud_to_scan` 的激光）和仿真的激光。**必须小于 `stop_zone_margin`**：离车身 `self_filter_margin` 到 `stop_zone_margin` 之间的真实障碍仍然让车停下；等于时整个停车区都被滤掉，所以拒绝。取值按实测：车静止、周围无人时记录激光，取自身点离轮廓的最大距离再留一点余量（Hunter：最远 0.041 m → 0.05）。不写时三个文件和以前逐字节相同 |
| `modules.<模块>` | 默认无 | 按模块的调参，见下 |
| `bringup.wait_for` | 默认派生 | 开机前等什么：`[{ping: <ip>}, {link_up: <网口>}]`。不写时由 `lidar_ip` 和底盘驱动的链路参数派生（推荐）。写了就照用，但和档案里的 IP、链路不一致时报错 |
| `bringup.conflicting_user_units` | 默认 `[]` | 运行时要拒绝启动的 systemd 用户单元（Tracer：旧 ROS 版自启 `superlio-loc`、`tracer-loc`） |
| `studio.model` | 可不写 | `{file, color, pose}`：Studio 显示的 3D 模型（STL / OBJ / GLB，路径相对档案目录）、颜色 RGBA、模型在 `base_footprint` 下的位姿。不写时 Studio 不画模型 |
| `nav_api.operator_port` / `nav_api.app_port` | 默认 9998 / 9999，1–65535，两者不同 | `nav_command` 在本机回环上的 UDP 端口：操作端口（所有命令，Studio 的桥转发到这里）和应用端口（`docs/NAV_API.md`）。同一个值同时进数据流里 `navcmd` 的 `NAV_COMMAND_PORT` / `NAV_API_PORT`、Zenoh 网关的 `NAV_API_PORT` 和 `bridge.json` 的 `cmd.forward`；是默认值时不写进数据流（生成结果不变）。改了以后 `tools/nav_ctl.py`、`run.py live` 要带 `--port`（或设 `NAV_COMMAND_PORT`），应用用新的应用端口 |
| `nav_api.zenoh` | 可不写 | `{listen: [Zenoh 端点], token_file, max_goal_per_s}`：导航接口的远程网关（`docs/NAV_API.md`"远程传输"），写了导航数据流就多一个 `nav_api_zenoh` 节点。不写时没有远程访问，只有本机的应用端口 9999 |
| `dora.shared_memory_pool_size` | 可不写（= Dora 的默认 8 MiB） | `{<节点 id>: <N>MiB}`，整数 MiB，8 到 256（`robot_profile` 1.5）：Dora 给这个节点的输出用的共享内存池。每个流程里的这些节点都写成 Dora 的 `shared_memory_pool_size`（字节）；流程里没有这个节点就报错。模块描述、驱动描述不能自己写这个键。P4B 的修复 A：消费者停顿时，生产者的块被占住，8 MiB 的池子大约 0.8 s 用完，大的输出退回 daemon 路径、被后来的直连输出超过；64 MiB 能放大约 100 帧雷达点云。代价：节点退出慢约 19 ms（`autostop.sh` 的 10 s 宽限够）。池子在 `/dev/shm` 里：Dora 提醒，池子比 `/dev/shm` 大时大的输出会送不出去。P4B 只在 Orin 宿主机（`/dev/shm` 15 GB）上验证过；在容器里（Docker 默认 64 MB）要先确认 `/dev/shm` 放得下 |
| `dora.zenoh_real_time_queue` | 可不写（= zenoh 的默认 2） | 整数 2 到 16（`robot_profile` 1.5）：zenoh 每条链路的实时发送队列（批）。P4B 的修复 B：小输出走 express/Drop，2 批的队列在停顿时悄悄丢了 `loc_trust` 的状态。写了就生成 `gen/zenoh-overlay.json5`，`bringup.env` 多一行 `ZENOH_OVERLAY`。**它只能通过 Dora 的 daemon 生效**：Dora 只认 daemon 自己环境里的 `DORA_ZENOH_CONFIG_OVERLAY`，节点 env 里的会被丢掉（所以描述、驱动的 env 写了它、`ZENOH_CONFIG` 或其他 Dora 会丢掉的 zenoh 部署变量、控制面变量就报错，见 `contracts/CHANGELOG.md` 的 robot_profile 1.5）。`autostart.sh` 在 `dora up` 前导出它，并在启动前检查运行中的 daemon 带着它（见"开机"） |
| `safety.collision_monitor` | 可不写（= 关闭） | `robot_profile` 1.6：`{enabled, scan_timeout_s, zones}`。启用时在 `nav` 流程为 `cmd_gate` 自动接上 `obstacle.scan`（`scan.base/v1`，无生产者时报错）并向 `gen/cmd_gate.json` 派生 `collision_monitor`（多边形由 `base.footprint` 外扩 `margin_m` 或用 `radius` 圆形，`approach` 默认用 `base.footprint`，距离范围取 `obstacles.range`，有 `obstacles.self_filter_margin` 时同步派生 `self_filter` 并校验 `stop`/`slowdown` 的 `margin_m > self_filter_margin`）。不写时存量数据流与配置逐字节不变 |
| `safety.velocity_smoother` | 可不写（= 关闭） | `robot_profile` 1.6：`{enabled, scale_velocities, max_accel, max_decel, deadband_velocity, default_dt_s?, max_dt_s?}`。启用时由 `kinematics` 派生 `max_velocity` / `min_velocity` 写入 `gen/cmd_gate.json` 的 `velocity_smoother`；急停/撤防/丢定位/碰撞停时同拍立即归零并复位状态，不走减速斜坡 |

### `modules`：只放调参

`modules.<模块>` 覆盖该模块中性默认配置里的键（Nav2 参数文件式的深合并）。模块名（调参名，即模块描述 `config` 的键）：核心的有 `hdl`、`super_lio`、`loc_refine`、`loc_trust`、`goal_resume`、`astar_planner`、`hybrid_astar`、`pure_pursuit`、`cmd_gate`；包里的模块、传感器有它们自己描述里写的名字；另有仿真用的 `sim2d`（不是深合并，见下）。写了这个机器人用不上的名字报 `modules.<名字>: unknown module (known: …)`，括号里只列用得上的。一个调参名对这个模块的所有实例都生效（同一份传感器描述的两个实例一起调）。

**全局规划器按运动学二选一：** 差速车用 `astar_planner`，阿克曼车用 `hybrid_astar`（Hybrid-A*，会倒车，终点带朝向）。只能写自己那一个的调参：阿克曼车写 `modules.astar_planner`（或差速车写 `modules.hybrid_astar`）报错，并指出该写哪个。数据流里规划器的节点 id 不变，仍是 `astar_planner`，只有可执行文件和配置文件（`gen/hybrid_astar.json`，差速车是 `gen/astar_planner.json`）换了，下游接线不用动（生成器的 `render_configs.planner_for` 决定）。键见 `modules/planner/global_planner/hybrid_astar_dora/README.md` 和 `config/hybrid_astar_default.json`，常调的有：`turning_radius_margin`（默认 0.2 m：规划按 `min_turning_radius + 这个余量` 转弯，给控制器的曲率限幅留余地）、`resend_period_s`（默认 1 s：没有重规划时每隔这么久把同一条路径重发一次，让控制器的 `path_timeout_s` 检查通过，所以档案的 `modules.pure_pursuit.path_timeout_s`（2.5 s）要大于它）、`reverse_penalty` / `change_penalty` / `non_straight_penalty` / `cost_penalty`（搜索代价；Hunter SE 的档案把 `change_penalty` 从 1.0 调到 3.0，3.2 × 4.6 m 场地里的掉头少一半换向点）、`max_iterations` / `max_planning_time_s`（搜索上限，到了发 `search_limit`）、`inflation_radius`、`goal_tolerance_xy` / `goal_tolerance_yaw`。`allow_reverse` 不能写，它由 `max_reverse` 派生。已知限制：`max_reverse` 为 0（`allow_reverse` 为假）时，需要倒车才能到的目标，规划器直接报 `no_path`，没有只前进的搜索。

- 只能写默认配置里已有的键，值的类型要相同（拼错键名会报错）。要加新的可调参数，先把它按代码默认值加进模块的默认配置。
- **物理量不许写在这里。** 下面"派生值"里的键由档案的物理字段决定，写了就报错，并告诉你该改哪个字段，比如 `modules.pure_pursuit.max_angular_vel: is derived from the profile; set kinematics.max_angular instead`。这样同一个量不会有两处来源。
- 阿克曼车的控制器 `modules.pure_pursuit` 照常写（安全项、前视距离等）。**目标容差要放宽**：Hybrid-A* 的路径终点是一段按转弯半径走的动作，差速车的 0.05 m / 0.1396 rad 太紧，会让掉头类目标以 `ABORTED` 结束；`robots/ref_ackermann/robot.yaml` 用 `xy_goal_tolerance: 0.10`、`yaw_goal_tolerance: 0.20`，在它的仿真里直行、横移、90° 转、掉头四种都能到，新的阿克曼车从这两个值起步再按实车调。**只有阿克曼车有的控制器键**（不在模块默认文件里，差速车的生成结果不变，差速车在 `modules.pure_pursuit` 里写了报错；阿克曼车生成时先补上这些值，再合并档案，所以能调；值写在 `modules/_catalog/pure_pursuit.yaml` 的 `extra_defaults` 里）：`cusp_dwell_s`（换向点停多久，0.5 s）、`cusp_tolerance`（离换向点多近算到，0.03 m），以及掉头那一组（`docs/superpowers/plans/2026-11-29-uturn.md`，含义见 `modules/planner/local_planner/pure_pursuit_dora/README.md`）：`cusp_latch`（true）、`cusp_standstill_vel`（0.03 m/s，按实测静止算停顿）、`standstill_timeout_s`（2.0 s）、`progress_heading_rad`（0.17 rad，朝向的进展也算进度）、`replan_at_cusp`（true，每个换向点从实际位姿重规划）、`replan_timeout_s`（3.0 s）、`replan_min_move_m`（0.05 m）、`final_heading_replans`（3，朝向差修不过来时最多重规划几次再中止）、`publish_phase`（true，控制阶段给 nav_logger）、`carrot_extend`（true，段尾在前视距离以内时前视点沿段尾方向延伸到前视圆上，不停在换向点 / 终点上；2026-11-30 离目标 0.2–0.5 m 的短动作，`docs/superpowers/plans/2026-11-29-uturn.md` 的"近目标短动作"）、`feedback_tracking`（true，每个方向段用后轮反馈跟踪：路径曲率前馈 + 朝向差 + 横向偏差，增益 `feedback_k_heading` 3.0、`feedback_k_lateral` 4.0、前馈提前 `feedback_preview_s` 0.4 s；2026-12-01 的"近目标短动作二"）。规划器 `modules.hybrid_astar` 的 `final_approach_m`（0.8 m，0 = 关）：离目标 0.8 m 以内、路径最后一段太短时经"进场位姿"直线进场。阿克曼车的数据流另外把控制器的 `replan` 接到规划器，nav_logger 多记 `replan`、`controller_phase`（控制器的 `phase`）和 `plan_info`（规划器每次规划的长度、换向点数）。
- **`modules.sim2d`（可选）不是调参，是仿真的逼真度**：只影响 L2 / 场景用的 `sim2d`，车上什么也不变。两组都可不写（= 理想仿真：位姿是真值、执行器瞬时响应，所有车原来都这样）。`actuator`：`latency_s`（指令到底盘的延迟）、`start_delay_s`（静止起步、包括每次换向后要多久才动）、`accel` / `decel`（加速 / 减速上限 m/s²，0 = 瞬时）、`steer_rate`（阿克曼转向速率 rad/s，0 = 瞬时）、`steer_zero_at_stop`（v = 0 时转向回正）、`v_gain`（实际 / 指令速度）。`pose_error`：发布的 `map_base` = 真值 + AR(1) 漂移（`drift_xy` m / `drift_yaw` rad 的稳态标准差，时间常数 `tau_s`，只在车动时推进）+ 白噪声（`white_xy` / `white_yaw`），`seed` 是随机种子；`sim_state` 和碰撞仍用真值。`self_points`：车身自己的点（`points`：`base_footprint` 下的 `[x, y]` 列表，至少 1 个；`dropout`：每个点每帧缺席的概率，0 ≤ p < 1，默认 0），加进每帧仿真激光，模拟雷达看到的车身；`obstacles.self_filter_margin` 把它们滤掉。键写错、负数、`v_gain` / `tau_s` 不大于 0 都报错（`profile_lib/schema.py` 的 `SIM2D_SPEC`）。Hunter 的标定值（包括车尾的自身点）不写在它的档案里（标准 L2 保持理想仿真），在场景 `tools/conformance/scenarios/hunter_uturn.yaml`、`hunter_c_from_b.yaml` 里。
- **`modules.sim2d` 的另外两组**（`robot_profile` 1.2，导航模块 P2）只在选中的定位模块能在仿真里在环跑时才能写，也就是它的描述里有 `sim:`：
  - `scan_sensor`：`n`（默认 720）、`range_min`（0.15）、`range_max`（12.0）、`noise_sigma`（0）、`dropout`（0，`robot_profile` 1.3：有回波的射线读成没有回波的概率，`0 <= dropout < 1`）、`period_ticks`（2，即 10 Hz）。仿真的 2D 雷达，要描述里有 `sim.slots: [lidar2d]`。安装位置不能调：它来自绑给这个模块的 2D 雷达的 `sensors.<名字>.mount`（`gen/sim2d.json` 的 `scan_sensor.mount` = `[x, y, yaw_deg]`）。
  - `odom`：`w_gain`（报告的转角速度 / 真值，默认 1.0）、`sigma_v`、`sigma_w`（白噪声，默认 0）、`seed`（1）。仿真的轮速里程计（`odom.wheel/v2`），要描述里有 `sim.odom: true`。
  - 模块不在环里却写了这两组，渲染报错。
- Tracer 的 `modules` 只有 `pure_pursuit` 和 `astar_planner` 的调参。规划器的 `clearance_radius`（0.35 m）属于调参：停车区伸到车侧 0.30 m（半宽 0.20 + 外扩 0.10），再加一个栅格 0.05 m。改了轮廓要按这个规则重算。

### 派生值（生成器算，不许手写第二份）

| 节点配置（`gen/`） | 键 | 来源 |
|---|---|---|
| `hdl.json` | `transform.lidar_to_base_link` | `mount` 的逆变换 |
| | `initial_pose` | 场地 `start_pose` 和 `mount` 复合（雷达在地图下的位姿） |
| | `map.pcd_file` | 场地 `map.pcd` |
| | `imu.acceleration_unit` | `imu_accel_unit`（有 `sensors.imu` 时是它的 `accel_unit`） |
| | `scan_matching.input_format` | 雷达驱动描述的 `point_format`（雷达驱动必填） |
| `super_lio.yaml` | `lio.extrinsic.lidar_imu` | `imu_in_lidar` 的逆：平移 + 3×3 旋转（按列写，Eigen 的读法）。有 `sensors.imu` 时，IMU 在雷达下的位姿由 `sensors.lidar.mount` 和 `sensors.imu.mount` 算（`mount` 的逆乘 `sensors.imu.mount`） |
| | `lio.extrinsic.odom_robo` | `mount` 和 `imu_in_lidar` 复合，即 IMU 在 `base_footprint` 下的位姿：平移 + roll/pitch/yaw（**度**）。有 `sensors.imu` 时就是 `sensors.imu.mount` |
| | `lio.dora.point_format` | 雷达驱动描述的 `point_format`；super_lio 只按它解点云，不再按数据猜。`MID360` 是节点没有这个键时的默认，这时不写（MID360 的车生成结果不变） |
| `loc_refine.yaml` | （地图） | 数据流的环境变量 `MAP_PCD` = 场地 `map.pcd` |
| `astar_planner.json` | `map_yaml`、`footprint` | 场地 `map.grid_yaml`、`base.footprint`（删掉默认配置的 `robot_radius`，否则规划器优先用圆） |
| `hybrid_astar.json`（阿克曼） | `map_yaml`、`footprint`、`minimum_turning_radius`、`allow_reverse` | 场地 `map.grid_yaml`；`base.footprint` **外扩 `base.stop_zone_margin + base.plan_clearance`**（默认 0.10 + 0.05 = 0.15 m，让规划出的路径离障碍至少一个停车区，控制器不会一上路就在墙前停住）；`min_turning_radius`；`max_reverse > 0` |
| `pure_pursuit.json` | `footprint`、`stop_zone` | `base.footprint`；停车区 = 轮廓外扩 `base.stop_zone_margin`（默认 0.10 m，尖角延长） |
| | 写了 `obstacles.self_filter_margin` 才有 `self_filter` | 轮廓外扩 `self_filter_margin`：里面的扫描点既不计入停车区点数，也不参加碰撞预测 |
| | `desired_linear_vel`、`max_angular_vel`、`min_linear_vel`、`rotate_to_heading_*`、`final_heading_*` | `kinematics` |
| | 只给阿克曼车：`allow_reversing`（true）、`max_reverse_vel`、`max_curvature`（= 1 / `min_turning_radius`）、`use_rotate_to_heading`（false）、`final_heading_in_place`（false） | `kinematics`；只写给阿克曼车，差速车的生成结果不变（前三个和 `final_heading_in_place` 差速车的配置里没有，`use_rotate_to_heading` 差速车保持模块默认的 true）。这些键写在 `modules.pure_pursuit` 里报错 |
| `cmd_gate.json` | `max_vx`、`max_wz` | `kinematics.max_linear` / `max_angular` |
| | `min_vx`（阿克曼车；差速车只在 `max_reverse` > 0 时） | `-kinematics.max_reverse`；不倒车的差速车配置里没有这个键，下限仍是 0 |
| | （`max_vy`，不生成） | 横向速度上限，节点默认 0 = 输出的 `vy` 恒为 0（现在没有能横移的运动学类型；以后加全向车时由档案派生） |
| | `collision_monitor` / `velocity_smoother`（启用 `safety` 对应子块时） | `safety.*`、`base.footprint`、`obstacles.range` / `self_filter_margin`、`kinematics`；禁止在 `modules.cmd_gate` 中覆盖 |
| `cloud_to_scan.json` | `z_min`、`z_max`、`range_min`、`range_max`；写了才有 `angle_min`、`angle_max`、`self_filter` | `obstacles`；`self_filter` = `base.footprint` 外扩 `obstacles.self_filter_margin` |
| `chassis.json` | 驱动描述 `config.from_profile` 列的键 | Tracer：`max_v`、`max_w` ← `kinematics`；`port` ← `chassis.params`。阿克曼参考驱动：`max_v`、`max_reverse`、`wheelbase`、`max_steering_angle` ← `kinematics` |
| `imu.json`（有 `sensors.imu` 时） | 驱动的默认配置，并入 `sensors.imu.params` | `sensors.imu.params`；`accel_unit` 不进这个文件，进 `hdl.json` |
| `lidar.json` | 主机和雷达 IP | `sensors.lidar.network`。默认配置的 `_comment` 不写进去：解析它的是预编译的 Livox SDK2，没核对过它怎么对待未知成员 |
| `sim2d.json` | `map_yaml`、`start`、`footprint`、`sensor_xy`、`cmd_timeout_s`，阿克曼车还有 `kinematics: {type, wheelbase, max_steering_angle}`（仿真按单车模型积分，δ = atan(L·w / v) 限幅到最大转向角，v ≈ 0 时不动） | 场地 `map.grid_yaml`；场地 `start_pose`（`[x, y, yaw_deg]`，仿真从冷启动位姿出发，不是手写文件的 P5 原点）；`base.footprint`；`sensors.lidar.mount` 的 xy；`chassis.json` 的 `cmd_timeout_s`（没有就用默认 0.5）。可选的 `modules.sim2d`（`actuator`、`pose_error`、`self_points` 三组，见下）原样写进 `sim2d.json`；写了 `obstacles.self_filter_margin` 时另有 `scan: {self_filter}`（和 `cloud_to_scan.json` 同一个多边形）；都不写时文件和以前逐字节相同 |
| `bridge.json` | `robot_id`、`map_yaml`、`map_pcd`、`footprint`、`robot_model*` | 档案和场地；模型的 sha256 由生成器算 |
| | `cmd.goal_enabled` | 只有环境里 `NAV_VIZ_CMD_GOAL_ENABLED=1` 时为 true |
| | `format` | 这个文件的格式版本，`contracts/versions.yaml` 的 `bridge_json`（现在 `"1.0"`）。Studio 的 nav 桥读到它不认识的大版本就拒绝启动；没有 `format`（R1 以前生成的）照读 |

## 场地档案 `site.yaml`

| 字段 | 说明 |
|---|---|
| `site` | 场地名，等于目录名 |
| `map.pcd` | 点云地图，**绝对路径，或相对场地目录 `sites/<场地>/` 的路径（加载时换成绝对路径；不认 `~`）**（hdl、`loc_refine`、Studio） |
| `map.grid_yaml` | 栅格地图的 yaml，**绝对路径，或相对场地目录 `sites/<场地>/` 的路径（加载时换成绝对路径；不认 `~`）**（规划器、Studio）；**可以不写**：场地有地图包、且选中的模块的 `bundles` 声明了 `provides: {grid_yaml: …}` 时，取包里那个文件；两边都没有而某个模块需要时报错 |
| `map.<资源类型>` | 版本化地图包：`<地图目录>/current`（绝对路径或相对场地目录；`current` 必须是指向 `versions/<名>` 的相对符号链接）。资源类型由模块描述的 `bundles` 声明，名字用小写字母、数字、`_`、`.`、`-`。渲染时只解析一次 `current`、按 `manifest.yaml` 核对每个文件的 sha256 和大小，把版本目录的绝对路径写进所有配置（占位符 `@MAP_<类型大写，. 和 - 换成 _>@`、规划器、Studio 的 `map_yaml`）。清单不对、文件缺失或 sha256 不符就报错，写明是哪个文件。`map.pcd` 只在选中的模块 `requires.site` 里要求时才必须有；没有时 `bridge.json` 的 `map_pcd` 是 `null` |
| `start_pose` | 车体冷启动位姿 `{x, y, yaw_deg}`（角度单位是度）。hdl 的初始位姿由它和雷达安装复合得到 |
| `test_goals` | 可不写，默认 `[]`。一致性仿真用的目标点列表 `[{id, x, y, yaw_deg}]`（地图坐标系，`id` 不重复，`yaw_deg` 默认 0，单位度） |
| `replay` | 可不写，默认 `{}`（`robot_profile` 1.4，导航模块 P4）。L1-loc 用的回放数据集，按定位模块的名字：`{<模块描述的 module>: <数据集文件>}`，**绝对路径，或相对场地目录（加载时换成绝对路径；不认 `~`）**。选中的定位模块在表里：L1-loc 只用这个文件（不在就是环境错误，不再去找模块自己的 `replay.dataset`）；不在表里：照旧用模块的 `replay.dataset`。数据集和地图一样属于一个场地，用 `tools/conformance/make_dataset.py --robot <车> --site <场地>` 录（见 `docs/LOCALIZATION_CONTRACT.md`）。写了选中的定位模块、而它的描述没有 `replay:` 时，L0 `static.site_replay` FAIL |

## 做一个新场地（不用 ROS）

没有现成的地图、也没有 ROS 的建图工具时，用传感器档案自己建图：建图数据流只有雷达（和独立 IMU）、`super_lio`（里程计，同时存点云地图）和 `nav_logger`（记轨迹）；没有底盘节点，也没有任何节点输出 `cmd_vel`，**车只由遥控器开**。再用 `tools/map/` 的两个工具做栅格地图、检查定位（工具本身的用法和判据见 `tools/map/README.md`）。下面的 `<档案>` 是装了雷达（和 IMU）的机器人档案，`<地图目录>` 是你选的**绝对路径**目录，`<场地>` 是新场地名。

1. **生成建图数据流。**
   ```bash
   python3 tools/profile/render.py --robot <档案> --flow mapping --map-dir <地图目录>
   ```
   写 `apps/<apps_dir>/<dataflow_name>-mapping.gen.yml` 和 `apps/<apps_dir>/gen/` 里建图要的配置（雷达、IMU、`super_lio_mapping.yaml`）；没有 `bringup.env`。不要带 `--site`（建图时还没有场地）和 `--configs-only`（只给 `nav` 流用），带了退出码 2。
   - **`lio.map.*` 五个键由生成器强制：** `save_map: true`、`save_map_dir: <地图目录>`、`map_name: map.pcd`、`if_filter: true`、`ds_size: 0.05`。`robot.yaml` 里 `modules.super_lio` 对这五个键写的任何值，建图流里都**不起作用**（不报错也不提示）；别的 `super_lio` 参数照常生效。
   - **`if_filter: true` 存的是 LIO 降采样后的扫描**（体素 `lio.sensor.voxel_fliter_size`），所以地图的点密度跟着这个体素走，不是雷达的原始密度。做完栅格要看 `map.pgm` 里的墙连不连续。
   - **一次建图一个 `--map-dir`**：每次重试换一个新的地图目录，这样失败的重试不会留下上一次的 `map.pcd`（要复用同一个目录，就对一下 `map.pcd` 的修改时间是不是在这次运行的时间之后）。
   - 里程计轨迹由 `nav_logger`（`apps/common/nav_logger.py`，数据流里写成 `../common/nav_logger.py`）写到 `<地图目录>/log/<YYYYmmdd_HHMMSS>/lio_odom.jsonl`。
2. **车停在起点标记上，启动。** 在 `apps/<apps_dir>/` 里：
   ```bash
   dora start <dataflow_name>-mapping.gen.yml --name <dataflow_name>-mapping
   ```
   车停的这一点就是建图起点：**地图原点 (0, 0) 和朝向就是这时 `base_footprint` 的位置和朝向**，不是别的什么点。之后每次定位运行都要从同一个标记出发，`site.yaml` 的 `start_pose` 才是 `{x: 0, y: 0, yaw_deg: 0}`。
3. **遥控慢开一两圈，回到标记。** 慢（里程计靠匹配，快了会漂），把要用的区域都扫到，最后回到起点标记停住（闭环误差就是这时的回位偏差）。
4. **用 `dora stop` 停，不要用 `dora kill`。**
   ```bash
   dora stop --name <dataflow_name>-mapping
   ```
   `super_lio` 只在收到正常的停止时才合并并写 `<地图目录>/map.pcd`；`dora kill`、进程崩溃、断电都不会存。别给 `dora stop` 加很短的 `--grace-duration`：超时会强杀，也存不下来。停完先看 `ls -l <地图目录>/map.pcd`，并看它的修改时间是这次的。
   - **建图流里的 `super_lio` 不会被自动重启。** 重启会删掉 `<地图目录>/PCD/`、在车当时的位置开一个新的里程计坐标系，最后只存重启之后那一段的 `map.pcd`，而且不报错。所以建图中 `super_lio` 退出了（比如 IMU 时钟往回跳，退出码 3），这次建图作废：重做，或者只用它退出前留下的分段文件。第 5 步 `pcd_to_grid` 打印的轨迹汇总里相邻位姿相距超过 0.5 m 就是这种情况（退出码 2）。
   - **没有 `map.pcd` 时：** 建图期间 `super_lio` 把分段点云写在 `<地图目录>/PCD/scans_<N>.pcd`。第 5 步的 `--pcd` 可以一次给好几个，合并着用：`--pcd <地图目录>/PCD/scans_*.pcd`。轨迹还在 `log/` 里，所以栅格照样能做。**只有分段文件的地图缺最后一段**（最后不到 `save_interval` 帧，也就是开车的末尾，回到标记那一段）：看一看那一段的墙是不是在地图里。
5. **点云地图 → 栅格地图。**
   ```bash
   python3 tools/map/pcd_to_grid.py --pcd <地图目录>/map.pcd --out <地图目录> --z-min <m> --z-max <m> \
       --trajectory <地图目录>/log/<YYYYmmdd_HHMMSS>/lio_odom.jsonl
   ```
   写 `<地图目录>/map.pgm` 和 `map.yaml`。**高度带 `--z-min` / `--z-max` 是地图坐标系的高度，相对地面**（地图原点在建图起点的地面上，不是在雷达上）。先随便给个高度带跑一遍，读打印的 `floor estimate: z = … m` 那一行：地面应在 z ≈ 0（±0.05 m）；差得多说明传感器档案里的安装量不对，要先改档案再重新建图。然后 `--z-min` 取地面以上、高过地面起伏和噪声的一点，`--z-max` 取略高于车体的高度，再跑一遍。打印的孤立障碍格要看一眼：是噪点就加 `--drop-isolated`。把栅格打开看（`map.pgm` 是普通的 PGM 图），不对就调高度带。
6. **写 `sites/<场地>/site.yaml`。** 字段见上面"场地档案"。`map.pcd` 和 `map.grid_yaml` 写第 4、5 步的绝对路径（小的、能重新生成的地图也可以放进场地目录，写相对路径，例子见 `sites/sim_box_3p2x4p6`）；`start_pose: {x: 0.0, y: 0.0, yaw_deg: 0.0}`（原点就是建图起点）。注释里写怎么重新生成这张地图（第 1–5 步的命令）。地图不进仓库。
7. **生成定位数据流，跑，检查。**
   ```bash
   python3 tools/profile/render.py --robot <档案> --flow localization --site <场地> [--log-dir <运行记录目录>]
   ```
   写 `apps/<apps_dir>/<dataflow_name>-localization.gen.yml` 和它要的 `gen/` 配置。数据流里有定位（`hdl`、`loc_refine`、`loc_trust`）、位姿融合和 `nav_logger`，没有底盘、规划器、控制器。`--log-dir` 是 `nav_logger` 的记录目录（绝对路径），不写就用 `nav_logger` 自己的默认目录。在 `apps/<apps_dir>/` 里 `dora start <dataflow_name>-localization.gen.yml --name <dataflow_name>-localization`，车停在建图起点标记上，先**不开车**，让数据流一直跑；`still` 在它还在跑、车还没开的时候判（要等到 `TRACKING` 之后 ≥ 70 s：窗口 ≥ 60 s，再加 5 s 的稳定时间，留点余量）。然后遥控开一圈回到标记，`dora stop --name <dataflow_name>-localization`，对记录目录下最新的 `<YYYYmmdd_HHMMSS>/`（还是同一个运行目录）判定：
   ```bash
   python3 tools/map/loc_check.py <运行记录目录>/<YYYYmmdd_HHMMSS> --phase still                  # 车不动，TRACKING 之后 ≥ 70 s，数据流还在跑的时候
   python3 tools/map/loc_check.py <运行记录目录>/<YYYYmmdd_HHMMSS> --phase drive --expect 0 0 0   # 开完一圈、dora stop 之后；只看开车那一段，路程 ≥ 2 m
   ```
   全部 PASS（退出码 0）才算这个场地能用。判据见 `tools/map/README.md`。

`dora start` / `dora stop` 要接真的传感器，先要有协调器（`dora up`）；其余命令不碰硬件，可以先拿合成数据走一遍（`python3 tools/profile/make_box_site.py <目录>` 生成一个盒子房间的点云）。

## 驱动描述 `robots/_drivers/<驱动>.yaml`

| 字段 | 说明 |
|---|---|
| `name` | 驱动名，等于文件名 |
| `kind` | `chassis`、`lidar` 或 `imu`（这是旧格式。**新格式**的描述顶层写 `module:`、`role: sensor`、`kind: lidar3d / lidar2d / imu / camera`，字段见 `docs/NAV_MODULES.md`，用 `@SELF@` 和 `self.<字段>` 代表被选中的那个 `sensors.<名字>` 实例；本表是旧格式） |
| `point_format` | **雷达驱动必填**（别的驱动写了报错）：`pointcloud` 输出的点云格式，取 `MID360`、`XYZITRR`、`XYZI` 之一（清单只有一份：`tools/profile/profile_lib/schema.py` 的 `POINT_FORMATS`；hdl 和 super_lio 接受的格式由 `tools/profile/tests/test_point_formats.py` 对着它们的源码检查）。生成器把它写进 `hdl.json` 的 `scan_matching.input_format` 和 `super_lio.yaml` 的 `lio.dora.point_format`，两个节点都只按声明的格式解点云。雷达节点自己输出的格式要和它一致（`node.env` 里按驱动的约定设，比如 `POINT_CLOUD_FORMAT`）。`MID360` 是 Livox 的格式（每点相对时间 ns、tag、线号）；`XYZITRR` 是 x, y, z, 强度, 每个点相对帧时间戳的时间, 线号；`XYZI` 只有 x, y, z, 强度，**没有每个点的时间**。super_lio（每个数据流里的里程计）要靠每点时间去畸变，所以声明 `XYZI` 的雷达在档案检查 / 生成时就报错（`SUPER_LIO_POINT_FORMATS` = `MID360`、`XYZITRR`）：这种雷达要让节点输出 `MID360` 或 `XYZITRR` |
| `implemented` | `false` 时生成数据流会拒绝（"driver X is not implemented"），`--configs-only` 照常 |
| `node` | 数据流里的节点块：`id`（雷达和 IMU 写；底盘的 id 是档案的 `chassis.node_id`；雷达、IMU、底盘的 id 互不相同）、`path`、`restart_policy`、`restart_delay`、`max_restart_delay`、`args`、`env`、`inputs`、`outputs`。占位符：`@GEN@`（`gen`）、`@LIDAR@`、`@CHASSIS@`（两个节点的 id）、`@IMU@`（IMU 节点的 id：有 `sensors.imu` 时是它，没有时是雷达的 id，因为 IMU 就是雷达的 `imu` 输出）。未知字段报错 |
| `config` | 节点配置怎么生成：`default`（默认配置，相对仓库）、`from_profile`（`配置里的路径: 档案字段`，列表元素写 `[0]` 或 `[*]`）、`required_params`（底盘：`chassis.params` 必须有的键；IMU：`sensors.imu.params` 必须有的键）。没写 `config` 的驱动不生成配置文件；已实现的驱动必须有 |
| `odom_type` | 只有底盘驱动可写（别的驱动写了报错）：`odom.wheel/v1`（默认）或 `odom.wheel/v2`（多 `header.stamp_mono`），底盘节点 `odom` 输出的类型，即 `chassis.odom` 端口的类型。2D 变体的底盘要声明 v2 |
| `chassis_contract_version` | 只有底盘驱动写：它守的 `docs/CHASSIS_CONTRACT.md` 的**大版本**，现在只有 `1`（约定现在是 1.1，小版本只加可选项，所以驱动只写大版本）。没写按 1 读（L0 `static.chassis_contract` 提示补上），写了别的值档案加载报错 |
| `bringup_link_param` | 底盘：`chassis.params` 里哪个参数是开机要等 UP 的网口（Tracer：`port`） |
| `double` | 底盘：一致性测试（`tools/conformance`）用的硬件替身。`program`（相对仓库）、`args`、`bind.params`（测试时覆盖 `chassis.params` 的每个键，不许等于真实值）、`requires`（现在只认 `vcan0`）、`events`（`{事件: 驱动对它报的 reason}`，reason 互不相同）、`not_ready`（至少 `no_feedback`）。只是测试用，不进生成结果。详见 `docs/ROBOT_KIT.md` 的 3b |

## 命令行

```bash
python3 tools/profile/render.py --robot <档案名> --site <场地名> [--configs-only [--out DIR]] [--repo DIR] [--env-file FILE]
python3 tools/profile/render.py --robot <档案名> --flow mapping --map-dir <目录> [--map-origin X,Y,YAW_DEG]
python3 tools/profile/render.py --robot <档案名> --site <场地名> --execution <执行 /2 档案> [--configs-only [--out DIR]] [--package DIR --workspace DIR]
```

- **完整生成**写到 `apps/<apps_dir>/`：
  - `<dataflow_name>.gen.yml`：数据流。在这个目录里运行：`dora start tracer-nav.gen.yml --name tracer-nav`（开机时由 `autostart.sh` 做）；
  - `gen/`：各节点配置（`hdl.json`、`super_lio.yaml`、`loc_refine.yaml`、`loc_trust.json`、`goal_resume.json`、`astar_planner.json`（阿克曼车是 `hybrid_astar.json`，二选一）、`pure_pursuit.json`、`cmd_gate.json`、`cloud_to_scan.json`、`chassis.json`、`lidar.json`，有 `sensors.imu` 时还有 `imu.json`，通用传感器实例各有 `<名字>.json`（描述里写的名字），以及仿真 `sim2d` 用的 `sim2d.json`）、桥配置 `bridge.json`、`ports.json`、开机参数 `bringup.env`。具体有哪些，由选中的模块描述的 `config` 决定。
  - `gen/ports.json`：`{"ports": {<角色端口>: "<节点>/<输出>"}, "chassis": <底盘节点 id>}`，装配器接 nav 数据流用的端口表。Studio 桥的叠加（`apps/common/viz_bridge.yml.in`）把输入的来源写成 `@PORT:<角色端口>@`（可选的写 `@PORT?:<角色端口>@`，没有生产者时整行去掉），`apps/common/viz_overlay.py` 从它取值。**只在 nav 完整渲染时写**（`--configs-only` 和别的流程不写）。**升级：** 这个文件出现以前渲染出的 `gen/` 没有它，`viz_overlay.py` 拒绝，开机脚本退回启动没有 Studio 桥的纯数据流；重新渲染一次。
  - 都是生成文件，不进版本库，不要手改：下次生成会覆盖。
- `--configs-only`：只生成节点配置和 `bridge.json`，不生成数据流和 `bringup.env`；底盘驱动没实现也不报错。
- `--out DIR`：只能和 `--configs-only` 一起用，写到 `DIR` 而不是 `apps/<apps_dir>/gen/`。仿真和测试用它，不碰车上用的 `gen/`。比如 `apps/nav_sim2d.yml` 和 `apps/super_lio.yml` 读 `apps/sim_gen/`，运行前在 `apps/` 下先跑：
  ```bash
  python3 ../tools/profile/render.py --robot tracer_mini --site garage_20261121 --configs-only --out sim_gen
  ```
- `--flow nav|mapping|localization`：默认 `nav`，上面说的完整生成。`mapping` 和 `localization` 生成没有底盘、规划器、控制器的数据流，用法见"做一个新场地（不用 ROS）"；`mapping` 要 `--map-dir`、不要 `--site`，`localization` 要 `--site`、可带 `--log-dir`；`--configs-only` 只给 `nav`。选中的模块有读 `chassis.odom` 的（核心的模块都不读），这两个流程里多一个**只听的**底盘节点：只有定时器输入，没有 `cmd_vel`、`arm`、`estop` 的来源（`docs/NAV_MODULES.md` "只听的底盘"）；mapping 渲染这时也写 `gen/chassis.json`。
- `--map-origin X,Y,YAW_DEG`：只和 `--flow mapping` 一起用（别的流程带它，退出码 2）。建图开始的位姿在新地图坐标系里的值（米、度，三个有限的数），默认 `0,0,0`；模块描述里的 `@MAP_ORIGIN@` 得到 `x,y,yaw_deg` 文本。不用 `@MAP_ORIGIN@` 的建图描述不理会它（核心的 `super_lio_map` 就不用：它的地图原点是车停的起点，见上面"做一个新场地"）。
- `--execution <执行 /2 档案>`：只和 nav 流程一起用（别的流程带它，退出码 2）。生成这台车的**执行 /2 渲染**（`tools/profile/profile_lib/render_execution.py`）：nav 渲染，加上档案里显式的 /2 叠加（`execution_v2.py` 检查：只接受仿真档案，`simulation: true`；底盘驱动只走仿真传输，不动底盘。传感器驱动仍是车上真的，用车上的设备（雷达网络、IMU 串口）：车的 /1 图在跑时不要启动它），叠加写进节点配置、接进数据流（`wire_execution_ports` 前后各查一遍安全规则）。档案是一个 YAML 映射，例子：`tests/execution_v2/profiles/agilex_hunter_se.yaml`（阿克曼，雷达 + 单独的 IMU）、`agilex_tracer_mini.yaml`（差速，不倒车 `max_reverse: 0`，一个 Livox Mid-360 节点同时是雷达和它的 IMU，帧 `livox_frame`）。`bindings` 里写图里的节点 id：`driver` 是底盘节点，`lidar` / `imu` 是传感器节点（内置 IMU 的雷达两个写同一个），驱动描述从车自己的 `robots/_drivers/` 取。
  - 写成**一个单独的应用**：`apps/<apps_dir>-execution/<dataflow_name>-execution.gen.yml` 和它的 `gen/`（/1 的配置，加 /2 的 `nav_execution.json`、`source_manifest.json`、`gateway_execution.json`、每个源节点的 `source.<节点>.json` / `binding.<节点>.json`，`cmd_gate.json`、`chassis.json` 多一个 `execution` 键）。**不写 `bringup.env`**，`autostart.sh` 永远不启动它；/1 渲染（`apps/<apps_dir>/`）一个字节都不动。
  - 同一份档案里，网关的停车窗口 `gate.window.sources` 和底盘驱动的 `driver.feedback.sources` 每个角色的 `max_age_ns`、`max_gap_ns`、`error_bound` 必须一样（不一样就拒绝）：比如 5 Hz 的 `system` 反馈，两边的 `max_gap_ns` 都要大于 200 ms（例子里 300 ms）。
- `--repo DIR`：从哪个 DORA_NAV 目录读、往哪写，默认是脚本所在的仓库。
- `--package DIR`（可以写多次）、`--workspace DIR`：树外的机器人包和输出的工作区，见 `docs/INTEGRATION.md` 第 9 节。包按给出的顺序查找，最后查 Dora Nav，同名报错。
- `--env-file FILE`：从 KEY=VALUE 文件读 `NAV_VIZ_CMD_GOAL_ENABLED`；不给时从环境变量读。开机时不给：systemd 单元已经把 `~/.config/dora-nav/env` 读进环境。
- **在车上手动生成**（车上的 `apps/tracer/` 就是正在用的结果）：
  - 一定带 `--env-file ~/.config/dora-nav/env`：
    ```bash
    cd ~/nvme/DORA_NAV && python3 tools/profile/render.py --robot tracer_mini --site garage_20261121 --env-file ~/.config/dora-nav/env
    ```
    不带的话，交互终端里没有 `NAV_VIZ_CMD_GOAL_ENABLED`，`gen/bridge.json` 会写成 `goal_enabled: false`。到下次 `dora-nav` 启动重新生成之前，用这份结果启动的桥（手动 `dora start`，或者开机生成失败时用的"上次的结果"）都关着 Studio 的目标和初始位姿命令。正在运行的桥不受影响（它只在启动时读配置）。
  - `--configs-only` 不带 `--out` 时，写的就是车上正在用的 `apps/tracer/gen/`。只想看结果时一律加 `--out /tmp/<目录>`。
- **退出码：** 0 写好了；2 档案错或参数错（stderr 一行 `<文件>: <字段>: <原因>`）；1 写不进去。
- **一组写入：** 先全部生成，再一起写：先把每个文件写成临时文件，最后一起改名；改名中途出错就恢复原来的文件。所以档案错或写入错时，上次的结果原样保留。
- **render id：** 数据流开头的 `# render id: <16 位十六进制>` 和 `bringup.env` 的 `RENDER_ID` 是同一次生成的指纹（全部输出的 sha256）。两个不等说明上次生成中途断电，开机脚本就不把它当作"上次成功生成的结果"。
- **输出确定：** 同样的输入逐字节相同。除了 `NAV_VIZ_CMD_GOAL_ENABLED`，别的环境变量都不影响输出（`NAV_VIZ_BRIDGE_CONFIG` 由开机脚本处理，不进生成结果）。

## 开机

开机脚本是所有车共用的，在 `apps/common/`：`autostart.sh`（`dora-nav.service` 的 ExecStart）每次启动先生成，再按 `gen/bringup.env` 等待、启动；`autostop.sh` 是 ExecStop。它们从环境（`~/.config/dora-nav/env`，单元的 `EnvironmentFile=`）读：
- `ROBOT`、`SITE`：档案和场地，必须写；
- `NAV_APPS_DIR`：档案的 `apps_dir`（`apps/` 下的目录名，或绝对路径），单元里已经写好（见下面"装单元"），手动运行时要给；
- `NAV_ENV_SH`：`dora up` 前要 source 的环境脚本，默认 `$HOME/dora-lab/env.sh`（Orin）；Xavier 的容器里是 `/home/demo/dora_nav_x/scripts/env.sh`。

`apps/tracer/autostart.sh`、`autostop.sh`、`install_autostart.sh` 是 Tracer 的薄包装：`ROBOT`、`SITE` 不写时仍是 `tracer_mini` 和 `garage_20261121`，`NAV_APPS_DIR` 是 `apps/tracer`。Orin 上已装的单元用的就是这两个路径，行为和以前一样。

- **生成限时：** `render.py` 在 `timeout -k 5 60` 下运行，60 s 没结束就发 SIGTERM，再过 5 s 发 SIGKILL，按生成失败处理（原因写 `render.py timed out after 60 s`），不会卡住开机直到 systemd 的 `TimeoutStartSec`。
- **生成失败时**用上次成功生成的结果（完整、而且是同一档案和场地的），stderr 打印 `dora-nav: profile render failed (<原因>) -- using the last good render <RENDER_ID> for <档案>/<场地> (file time <时间>, may predate NTP)`。开机时还没对时（没有 RTC 电池），文件时间可能是 1970 年那段时间写的，所以以 render id 为准。没有可用的结果就不启动，退出码 1。
- **等时钟：** 要年份 ≥ 2026 且 `timedatectl` 报 `NTPSynchronized=yes`（Orin 没有 RTC 电池，对时前是 1970 年）。`timedatectl` 答不上来时（没有 systemd，比如在容器里）只看年份，stderr 说一次。
- **停止：** `autostart.sh` 在第一次 `dora start` 之前把数据流名写进 `<app 目录>/.started_name`（不进版本库）。`autostop.sh` 停这个名字，再 `dora destroy`。记录不在、读不了、或者不是一个只含字母、数字、`_`、`-`（不以 `-` 开头）的名字时，停 `<app 目录>/gen/bringup.env` 里的 `DATAFLOW_NAME`；那个也没有才停 `tracer-nav`，都在 stderr 说明。`autostop.sh` 在 `dora destroy` 之前不会因为任何错误退出。
- **zenoh overlay（档案写了 `dora.zenoh_real_time_queue`）：** `gen/bringup.env` 的 `ZENOH_OVERLAY` 只能是 `gen/zenoh-overlay.json5`，文件要在，否则这次生成不可用。`autostart.sh` 在 `dora up` 之前导出 `DORA_ZENOH_CONFIG_OVERLAY=<app 目录>/gen/zenoh-overlay.json5`，这样它启动的 daemon 和 daemon 启动的每个节点都带着它。`dora up` 遇到已经在跑的 daemon 什么也不改，所以之后 `apps/common/daemon_overlay.py` 检查：本用户正好有一个 `dora daemon`，它的环境（或 `--zenoh-config-overlay` 参数）指向同一个文件。同一个文件指同一个绝对路径（符号链接解开后相同）；相对路径不算，因为每个进程按自己的工作目录读它。不是就不启动，退出码 1，stderr 写明 daemon 的 pid 和它带的值；要先 `dora stop` 这个 daemon 上的数据流，再 `dora destroy`，然后重新启动。没写这一项的档案，开机和以前一样，不检查 daemon。
  - **手动启动（`dora up` 再 `dora start`，不经过 `autostart.sh`）：** 只有 `autostart.sh` 会检查，手动启动不会。用默认环境起的 daemon，节点照样能启动，只是用 zenoh 默认的 2 个批次，不报错。所以每个带 overlay 的流程（导航、定位、建图），生成的数据流开头都写了做法：先停掉别的 daemon（`dora stop`、`dora destroy`），然后在数据流目录里粘贴开头写好的命令。第一条是 `DORA_ZENOH_CONFIG_OVERLAY=$PWD/gen/zenoh-overlay.json5 dora up`。第二条用 `daemon_overlay.py` 检查，接着是 `dora start`，两者用 `&&` 连着：daemon 不带 overlay 就不启动。检查程序的路径，在树里生成时是 `../common/daemon_overlay.py`，在工作区里生成时是 Dora Nav 检出目录里的绝对路径。
  - **daemon 带着旧的 overlay：** 如果档案去掉了 `zenoh_real_time_queue`，`autostart.sh` 不检查 daemon。`autostop.sh` 每次都会 `dora destroy`，正常情况下下次开机的 daemon 是新的。但如果旧的 daemon 还活着（`dora destroy` 因为还有数据流在跑而失败，或者有人手动启动过它），它会把旧的 overlay 文件继续交给节点，这个文件被删了节点就启动不了。改档案以后先确认没有旧的 daemon（`dora list`、`dora destroy`）。
- **装单元：** `bash apps/common/install_autostart.sh <apps_dir> [--enable]`（Tracer：`bash apps/tracer/install_autostart.sh`）。要先生成过（它读 `apps/<apps_dir>/gen/bringup.env`）：单元的描述写 `robot_id`，`Environment=NAV_APPS_DIR=<apps_dir>`，`Conflicts=` 和 `--enable` 的检查来自 `bringup.conflicting_user_units`。改了这一项要重新生成，再重新装单元。要用户级 systemd；容器里没有 systemd 时，由宿主机自己的服务（比如 `docker exec`）带同样的环境运行 `autostart.sh` / `autostop.sh`。

`apps_dir` 和 `dataflow_name` 可以按车来写（默认 `robot_id` 和 `<robot_id>-nav`）。`nav_logger.py`、`viz_overlay.py`、`viz_bridge.yml.in` 也在 `apps/common/`（`apps/tracer/nav_logger.py` 是指过去的链接，Tracer 的数据流写的是不带目录的名字）。详见 `apps/common/README.md`。

## 怎么加一台车

**一台新车要交一整套"套件"（档案、驱动、硬件替身、场地目标点），并通过一致性测试。步骤、规则、"做完"的定义和审查员检查表见 `docs/ROBOT_KIT.md`；脚手架：`python3 tools/conformance/new_kit.py <车> [--new-driver <驱动>]`；测试工具：`tools/conformance/README.md`。** 下面是档案本身的要点，`ROBOT_KIT.md` 以它们为基础。

1. **机器人档案。** 复制 `robots/tracer_mini/robot.yaml`（差速；腿式看 `robots/go2_mid360/robot.yaml`，阿克曼看 `robots/hunter_se/robot.yaml`；Tracer 的 `modules.super_lio` 三项是旧值，只为它的生成结果不变，不要抄）到 `robots/<新档案名>/robot.yaml`，改 `robot`、`robot_id` 和物理量：
   - 选好 `base_footprint` 参考点，所有车体量都相对它；
   - 雷达安装量的是雷达坐标系的原点和朝向。资料给的是相对 `base_link` 的值时，先换算到 `base_footprint`（Go2 档案的注释里有算法）；
   - **`modules` 至少写 `pure_pursuit` 的安全项。** 模块的中性默认值是给仿真和单元测试用的：`pure_pursuit_default.json` 不做碰撞检查（`use_collision_detection: false`，也就没有停车区），也不检查路径和激光是否过期（`path_timeout_s`、`scan_timeout_s` 是 0）。照抄 Tracer 生成的 `pure_pursuit.json` 里的这几项（Go2 的档案就是这么写的）：
     ```yaml
     modules:
       pure_pursuit:
         use_collision_detection: true    # 停车区 = 轮廓外扩 0.10 m（派生）
         stop_zone_max_points: 3
         max_allowed_time_to_collision: 1.0
         path_timeout_s: 2.5
         scan_timeout_s: 1.0
         pose_timeout_s: 0.5
     ```
     其中 `stop_zone_max_points` 和 `max_allowed_time_to_collision` 和默认值相同，也写出来，免得默认值改了悄悄影响这台车。
   - **阿克曼车**：`kinematics.type: ackermann`，写 `wheelbase`、`max_steering_angle`、`max_reverse`（`max_angular` 可不写），`base_footprint` 取后轴中点；规划器的调参写 `modules.hybrid_astar`（不是 `astar_planner`）；目标容差放宽（见上）。真车的例子是 `robots/hunter_se/robot.yaml`（轴距、等效中心转角、倒车限速都有出处，注释里写了）；`robots/ref_ackermann/robot.yaml` 是测试用的参考车，结构一样，数值是测试值，不要抄进真车；
   - **独立 IMU**：雷达没有内置 IMU 时写 `sensors.imu`（驱动、`mount`、`accel_unit`、`params`），并去掉 `sensors.lidar.imu_in_lidar` / `imu_accel_unit`（例子：`robots/hunter_se`）；新的雷达驱动描述必须写 `point_format`（见"驱动描述"）；
   - 再逐个看要用的模块的默认配置（`modules/.../config/*_default.*`、`astar_planner_config.json`，里面的 `_comment` 或注释说明了这些值的来历），和 Tracer 档案的 `modules` 对比：超时、容差、膨胀半径之类按新车定；物理量（限速、轮廓、外参）不在这里写，由档案派生。
2. **驱动。** 底盘或雷达和现有的不同，就加一个驱动描述 `robots/_drivers/<驱动>.yaml`（先 `implemented: false`），实现底盘节点时守 `docs/CHASSIS_CONTRACT.md`，再补 `config:` 和节点块，改成 `implemented: true`。
3. **场地。** 新地图就加 `sites/<场地>/site.yaml`（地图用绝对路径，或相对场地目录）；没有地图、也没有 ROS 时，先按"做一个新场地（不用 ROS）"建图。
4. **检查。**
   ```bash
   python3 tools/profile/render.py --robot <新档案名> --site <场地> --configs-only --out /tmp/check   # 校验 + 节点配置
   python3 tools/profile/render.py --robot <新档案名> --site <场地>                                   # 数据流（驱动都实现了才行）
   ```
   对照生成的配置看派生值（雷达外参、限速、轮廓、IP）是否合理。第二条写进 `apps/<apps_dir>/`：不要在车上正在用的检出里对 `apps_dir: tracer` 的档案这样检查（会换掉车上的生成结果，见"命令行"的"在车上手动生成"），在开发用的检出里做。
5. **上车。** 生成一次，`bash apps/common/install_autostart.sh <apps_dir>`，在 `~/.config/dora-nav/env` 写 `ROBOT=<新档案名>`、`SITE=<场地>`，`systemctl --user start dora-nav`（见上面"开机"）。

## 一致性测试

```bash
python3 -m pytest -q tools/profile/tests                    # 档案、生成器、Go2 档案、切换
cd apps/common && python3 -m pytest -q test_viz_overlay.py  # 开机脚本（干跑）、单元、等时钟和可视化桥叠加
ctest --test-dir <构建目录>                                  # 节点单元测试；4 个读 tests/golden/tracer_mini/
```

- `test_golden_configs.py`：`tracer_mini` + `garage_20261121` 生成的每个节点配置和 `tests/golden/tracer_mini/` 里档案化以前的手写文件**语义相等**：解析后比较，忽略以 `_` 开头的键，数值差 ≤ 1e-6。允许的差别只有两项，测试里单独列出：
  - `super_lio` 的 `odom_robo` 平移：以前的 (0.041, 0.023, 0.370) 是从 URDF 四舍五入来的，派生值是 (0.041, 0.02329, 0.36988)，按 1 mm 比较；
  - 任务 1 新加的键（`pure_pursuit` 的 `min_linear_vel`、`final_heading_*`，hdl 的 `imu.acceleration_unit`）只能出现在生成结果里，而且必须是代码默认值。
- `test_golden_dataflow.py`：生成的数据流和以前的 `tracer_nav.yml` 逐个节点比较（id、可执行路径、环境变量、输入来源和队列、输出、重启策略），只允许配置路径改成 `gen/…`，以及 `super_lio`、`loc_refine`、`loc_trust`、`cloud_to_scan` 多了 `args`；`bridge.json` 在 `NAV_VIZ_CMD_GOAL_ENABLED=1` 下等于车上装的桥配置（模型字段和 R1 加的 `format` 除外）；`bringup.env` 的值；命令行、一组写入、render id。
- `test_schema.py`、`test_geometry.py`：字段校验；位姿复合、求逆和带转角的安装（Go2 的 15° 俯仰按 4×4 矩阵手算比对）。
- `test_go2_draft.py`：Go2 档案（第一期是草稿，第二期起是 Go2 套件的档案）能通过校验，`--configs-only` 生成全部节点配置，包括 `chassis.json`（链路参数来自档案，`max_v`、`max_w` 来自 `kinematics`），斜装雷达一路带到 hdl 和 super_lio（hdl 的 `lidar_to_base_link` 俯仰是 −0.2618）；生成的 `pure_pursuit.json` 打开碰撞检查、有停车区，安全项和 Tracer 相同（`go2_draft_has_collision_stop`）。完整生成拒绝未实现的驱动由 `test_golden_dataflow.py`（`tracer_agilex`）测。
- `test_switch.py`：以前的手写配置只在 `tests/golden/tracer_mini/`；节点不带参数时读模块的中性默认文件；gtest 读基准文件；仿真读 `apps/sim_gen/`。
- `apps/common/test_viz_overlay.py`：开机脚本先生成再启动生成的数据流（经 Tracer 的包装，也直接给另一台车：`go2_mid360` 从 `apps/go2/` 启动和停止）；`NAV_APPS_DIR` 指错目录时拒绝；没有 systemd 时等时钟只看年份；单元按生成结果写；生成失败或超时（`timeout -k 5 60`）时用或不用上次的结果（提示里有 render id）；名字、等待条件、要拒绝的单元都来自 `bringup.env`；`.started_name` 的记录和 `autostop.sh` 停的名字（干跑）；可视化桥叠加和各种回退。
- `test_golden_configs.py::test_rendered_lidar_json_has_no_comment`：生成的 `lidar.json` 没有 `_comment`。

改了档案、模块描述或模块默认值以后，`test_golden_*` 会指出和以前 Tracer 配置的每一处差别。Tracer 的行为有意改变时，要同时改测试并写明原因。

Execution /2 capability fields and complete static overlay validation are added with the P3 renderer milestone. Their schema reservation does not authorize old drivers. See [private execution contract](../contracts/execution_v2.md).


### Optional execution /2 overlay

The optional descriptor field `execution` declares `protocol`, `nodes` (module-owned implemented nodes), `inputs`/`outputs` (concrete registered types), and chassis `capabilities` plus `feedback_roles`. It does not change the legacy `node`/`nodes` blocks. The render_execution_configs function requires the complete static selection for /2. The returned `files` mapping can be written by `write_configs`; the wire_execution_ports function applies source startup, canonical reset and private typed edges. No renderer operation launches a graph.

Every process UUID and boot identity comes from the activated runtime roster. Explicit source templates, measured roles, limits, task/health budgets and rearm margins are mandatory. The initial /2 overlay accepts simulation only; physical confirmation and latency evidence remain unverified. The external robot package owns protocol/driver behavior. Legacy /1 configurations retain their separate software semantics.
