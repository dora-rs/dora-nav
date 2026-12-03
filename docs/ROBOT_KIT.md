# 机器人套件：给 AI 的生成指南

这份文件给一个 AI 代理：你只拿到这份文件、仓库和厂商资料，要做出一台新车的**套件**，不用问任何人。做不到的事（批准例外、上实车）这里都写明了谁来做。

背景：`docs/INTEGRATION.md`（接入指南，从头到尾的步骤）、`docs/ROBOT_PROFILE.md`（档案）、`docs/CHASSIS_CONTRACT.md`（底盘接口约定）、`tools/conformance/README.md`（测试工具）。（设计过程的记录在 `docs/superpowers/specs/2026-11-25-robot-kit-conformance-design.md`，规则以本文为准。）两台真车是照着做的例子：差速 `tracer_mini`（AgileX Tracer Mini + Livox Mid-360，C++ 驱动 `tracer_agilex`，L4 已通过）；阿克曼 `hunter_se`（AgileX Hunter SE + RoboSense Helios-16P + WitMotion HWT9073 独立 IMU，Python 驱动 `hunter_v2` = `modules/chassis/hunter_dora/`，替身在它的 `double/`，L0–L2 已通过、实车到过 A′、B、C）。另外：腿式机器人：`go2_mid360` + 驱动 `go2_twist`（L0–L2 已通过，L4 还没做）；阿克曼：`ref_ackermann` + 驱动 `ref_ackermann`（一致性工具的**参考车**：车和它的底盘协议 `tools/conformance/selftest/ackermann_can.py` 都是自编的测试协议，不对应任何真实硬件，只用于测试，数值不要抄进真车。看它是怎么满足阿克曼要求的：档案 `robots/ref_ackermann/robot.yaml`、驱动描述 `robots/_drivers/ref_ackermann.yaml`、驱动 `tools/conformance/selftest/minimal_ackermann_driver.py`、替身 `tools/conformance/selftest/fake_ackermann_base.py`、场地 `sites/sim_box_3p2x4p6`）。

## 套件是什么

| 文件 | 内容 | 谁写 |
|---|---|---|
| `robots/<车>/robot.yaml` | 机器人档案：物理量、底盘、雷达、调参 | 你（`new_kit.py` 给模板） |
| `robots/<车>/kit.yaml` | 声称的等级、L4 参数、例外 | 你（例外的批准人不是你） |
| `robots/<车>/model/` | Studio 模型，可选，≤ 4 MiB，`.stl` / `.obj` / `.glb` | 你，要有许可说明 |
| `robots/_drivers/<驱动>.yaml` | 驱动描述，带 `double:` | 你（驱动已有时复用） |
| `modules/chassis/<驱动>_dora/` | 底盘节点，守 `CHASSIS_CONTRACT.md` | 你 |
| `modules/chassis/<驱动>_dora/double/` | 硬件替身程序 | 你 |
| `sites/<场地>/site.yaml` 的 `test_goals` | 仿真用目标点 | 你 |

默认管线：`stack: lio3d`（三维雷达 + LIO 三维定位 + Nav2 式导航）。底盘运动学是差速（`kinematics.type: differential`，腿式机器人也按差速用）或阿克曼（`kinematics.type: ackermann`，见 3a 的"阿克曼车"）；全向不在范围内：先停下来问用户。雷达和 IMU 用 `robots/_drivers/` 里已有的驱动描述（`kind: lidar` / `kind: imu`）；要用的传感器没有驱动描述，就停下来问用户。

## 第 0 步：收集资料

先把下面每一项找全，每个值记下**出处**（文件名和页码、或"实测，日期"）。找不到的值不许猜：写进最后的"待用户确认"清单。

| 要的资料 | 用在哪 |
|---|---|
| 车体尺寸和轮廓（URDF 或手册） | `base.footprint`（凸多边形，相对 `base_footprint`） |
| 转向中心或身体参考点的位置 | `base_footprint` 的定义，所有车体量都相对它 |
| 最大线速度、最大角速度（厂商限值；先按保守值）。阿克曼车不需要最大角速度，由转弯半径推出 | `kinematics.max_linear` / `max_angular` |
| 阿克曼车：轴距（前后轴距）、最大转向角（要知道是内轮角、外轮角还是等效中心角，以及它怎么换算）、最大倒车速度、后轴中点在车体上的位置 | `kinematics.wheelbase`、`max_steering_angle`（**等效中心角**）、`max_reverse`；`base_footprint` 取后轴中点 |
| 独立 IMU（雷达没有内置 IMU 时）：型号、接口和参数、安装位置和姿态（相对 `base_footprint`）、加速度单位 | `sensors.imu` |
| 雷达安装位置和姿态（相对 `base_footprint`） | `sensors.lidar.mount` |
| 雷达和主机的 IP、网口 | `sensors.lidar.network` |
| 底盘怎么通信：协议、接口名、波特率或网络参数 | `chassis.params`、驱动 |
| 底盘报什么状态：遥控模式、故障码、电量、是否失联 | 驱动的"不能动"判断、替身的事件 |
| 底盘怎么进入和退出"接受运动指令"状态，指令超时多久自己停 | 驱动、替身 |
| 遥控器和急停按钮有没有 | 替身要不要模拟 `rc_override`（见"例外"） |
| 场地地图（`map.pcd`、栅格 yaml，绝对路径或相对场地目录）和冷启动位姿 | `sites/<场地>/site.yaml` |
| 模型文件和它的许可 | `studio.model`、`model/NOTICE.md` |

## 第 1 步：脚手架

```bash
python3 tools/conformance/new_kit.py <车> --new-driver <驱动>     # 驱动已有就不带 --new-driver
# 阿克曼车、不带 IMU 的雷达，例如：
python3 tools/conformance/new_kit.py <车> --new-driver <驱动> --kinematics ackermann --lidar rslidar_helios16p
```

- 生成 `robots/<车>/robot.yaml`（所有物理量是 `TODO`）和 `robots/<车>/kit.yaml`（`claims: 0`）。
- 带 `--new-driver` 时再生成 `robots/_drivers/<驱动>.yaml`（`implemented: false`，有 `double:` 骨架）、`modules/chassis/<驱动>_dora/README.md` 和 `modules/chassis/<驱动>_dora/double/fake_<驱动>.py`（stdin / stdout 协议写好了，硬件部分是 `TODO`）。
- 目标已存在就什么也不写，退出码 2。名字只能用字母、数字、`_`、`-`，不以数字或 `-` 开头。
- **车已经有草稿**（`robots/<车>/` 已经存在）：不用 `new_kit.py` 生成档案，直接在草稿上填。要对照模板，就生成到一个只有空 `robots/` 目录的临时目录（`mkdir -p <临时目录>/robots`，再 `new_kit.py <车> --new-driver <驱动> --repo <临时目录>`），把需要的部分合进草稿。
- 草稿有自己的共享测试时（比如第一期的 `tools/profile/tests/test_go2_draft.py`，写死了"驱动未实现"），填完草稿它会失败。规则 7 不许你改它：停下来写进报告，由用户更新（计入人工改动）。写草稿测试的人不要写死"未实现"这类草稿状态。
- 此时 `python3 tools/conformance/run.py check --robot <车> --site <场地> --level 0` 必然失败：`static.profile` 的证据是 `TODO left: kinematics.max_linear, chassis.params, ...`，列出的就是你要填的字段。`robot.yaml` 的字段写原路径，`kit.yaml` 的前面有 `kit.yaml:`，驱动的前面有 `<驱动>:`。
- 模板按两个选项生成：
  - `--kinematics differential`（默认）：结构照 `robots/tracer_mini`，`modules` 里有 `astar_planner`，驱动输出 `[odom, state]`。
  - `--kinematics ackermann`：结构照 `robots/hunter_se`，要填 `wheelbase`、`max_steering_angle`（中心角）、`max_reverse`，不写 `max_angular`；规划器是 Hybrid-A*，`pure_pursuit` 带上阿克曼车用过的到点容差；驱动输出 `[state]`，`from_profile` 带上轴距、转角和倒车上限。
  - `--lidar <驱动>`（默认 `livox_mid360`）：必须是 `robots/_drivers/` 里已有的雷达驱动。`network` 的字段按驱动要读的生成（比如 Helios 要 `msop_port`、`difop_port`）。雷达自带 IMU 时生成 `imu_in_lidar`，不带时生成独立的 `sensors.imu` 块（填一个 `kind: imu` 的驱动）。新型号的雷达要先写驱动，见第 2 步。
- 填完 YAML 里的 `TODO` 以后，再对 `double/fake_<驱动>.py` 和节点源码执行 `grep -rn TODO`：这些 `TODO` 工具扫不到，要自己清掉。

## 第 2 步：档案 `robot.yaml`

字段表见 `docs/ROBOT_PROFILE.md`。你要做的：

1. 填 `base.footprint`、`kinematics.max_linear` / `max_angular`、`chassis.params`、`sensors.lidar.mount` 和 `network`、`obstacles`。角度用弧度，位姿写 `{xyz: [x, y, z], rpy: [r, p, y]}`。
   - **阿克曼车**（`new_kit.py --kinematics ackermann` 生成的模板已经是这样，只填 `TODO`；从差速模板改时照这里）：`kinematics.type` 改成 `ackermann`，加 `wheelbase`（m）、`max_steering_angle`（rad，**等效中心角**，范围 (0, π/2)）、`max_reverse`（m/s，0 ≤ … ≤ `max_linear`，不写 = 0 = 不倒车）；`max_angular` 可以删掉（派生为 `max_linear / min_turning_radius`），不要自己写最小转弯半径（派生值 `min_turning_radius = wheelbase / tan(max_steering_angle)`，写了报错）。`base_footprint` 取**后轴中点**在地面上的投影，`base.footprint` 的坐标都相对它（车头在 +x）。差速车写 `wheelbase` / `max_steering_angle`，或阿克曼车缺任何一个必填字段，都报错；差速车可以写 `max_reverse`（> 0 时只放开安全门的倒车下限，A* 和差速控制器不规划倒车）。
   - **规划器**：把 `modules.astar_planner`（差速模板里有，阿克曼模板没有）**换成** `modules.hybrid_astar`，或者直接删掉：阿克曼车写 `astar_planner` 报错（它的规划器是 Hybrid-A*）。`hybrid_astar` 的键见 `modules/planner/global_planner/hybrid_astar_dora/README.md`，多数车不用调，默认值就能用（`turning_radius_margin` 默认 0.2 m、`resend_period_s` 默认 1 s）。
   - **目标容差**：阿克曼车的 `modules.pure_pursuit` 要放宽到 `xy_goal_tolerance: 0.10`、`yaw_goal_tolerance: 0.20`（`robots/ref_ackermann/robot.yaml` 的值，那里写了为什么），不然掉头类目标会 `ABORTED`；`path_timeout_s` 保持 2.5（规划器每 1 s 重发一次路径）。`cusp_dwell_s`、`cusp_tolerance` 用代码默认值，档案不能调。
   - **已知限制**：`max_reverse` 为 0 的阿克曼车，规划器对需要倒车才能到的目标直接报 `no_path`（没有只前进的搜索），所以 `test_goals`（第 5 步）只能选不用倒车就能到的点。
   - **独立 IMU**：雷达没有内置 IMU（雷达驱动描述的 `node.outputs` 里没有 `imu`）时，必须写 `sensors.imu: {driver, mount, accel_unit, params}`（`mount` 在 `base_footprint` 下；`params` 是 IMU 驱动要的键，如串口），并**去掉** `sensors.lidar.imu_in_lidar`（同时写两个是错误）；没写时生成报错，指出缺 `sensors.imu`。雷达到 IMU 的外参、super_lio 和 hdl 的外参都由两个 `mount` 派生，不要手写。
   - **非 Livox 的雷达**：`sensors.lidar.driver` 写它的驱动描述名；该驱动描述的 `point_format`（`MID360`、`XYZITRR`、`XYZI`）决定 hdl 和 super_lio 按什么格式读点云，已有的驱动描述写好了。写新的雷达驱动描述时必须写 `point_format`（必填，漏写档案加载报错），并且雷达节点输出的格式要和它一致；super_lio 只能用 `MID360` 和 `XYZITRR`（要每点时间去畸变），声明 `XYZI` 的雷达档案检查时就报错。`sensors.lidar.network` 里要写哪些键（比如端口）看驱动描述的 `config.from_profile`。
   - 脚手架里的 `imu_in_lidar` 是 Mid-360 手册的值，只适用于内置 IMU 的 Mid-360；别的雷达要去掉它。
2. `chassis.driver` 写驱动描述的名字；`chassis.node_id` 是数据流里底盘节点的 id（字母或 `_` 开头）。
3. `modules` 的安全项**一项不能少**（模板里已有）：`use_collision_detection: true`、`stop_zone_max_points`、`max_allowed_time_to_collision`、`path_timeout_s`、`scan_timeout_s`、`pose_timeout_s`。模块的中性默认值不做碰撞检查、不查路径和激光是否过期，只给仿真用。`static.rpp_safety` 会检查。
4. 差速车：`astar_planner` 的 `inflation_radius`、`goal_tolerance` 按车体和通道定，对照 `robots/tracer_mini/robot.yaml` 里的注释。阿克曼车：见上面的 `hybrid_astar` 和目标容差，对照 `robots/ref_ackermann/robot.yaml`。
5. 有模型就加 `studio.model`（模板里是注释）。
6. `apps_dir` 和 `dataflow_name` 可以不写（默认 `robot_id` 和 `<robot_id>-nav`）。开机脚本是共用的（`apps/common/`，见 `ROBOT_PROFILE.md` "开机"）。

**物理量只写在档案里。** 限速、轮廓、轴距、最大转向角、倒车限速、安装位姿、IP 都只有这一处；`modules.*` 里写了派生值（比如 `pure_pursuit.max_angular_vel`）生成器会报错，并告诉你该改哪个字段。别在驱动配置、节点代码或脚本里再写一份。

### `kit.yaml` 的字段

`conflib/kit.py` 校验。未知字段是错误。

| 字段 | 类型 | 默认 | 说明 |
|---|---|---|---|
| `kit_version` | 整数 | 必填 | 只能是 `1` |
| `robot` | 字符串 | 必填 | 等于目录名 |
| `stack` | 字符串 | 必填 | `lio3d`，或核心 / 机器人包里任何 `localization` 角色的模块名（只用来显示，不影响渲染）；写别的会报错并列出可选的值 |
| `claims` | `0`、`1`、`2` 或 `4` | 必填 | 套件声称达到的等级（L3 不能声称）。审查员拿它和报告里的 `level` 对照；`run.py` 不检查它是否达到。新车 `0`，做完 `2` |
| `live.max_goal_dist_m` | 数 > 0 | `1.0` | L4 的 `live goal` 拒绝比这更远的目标 |
| `exceptions` | 列表 | `[]` | 每项 `{check, reason, approved_by, date}`：`check`、`reason` 是非空字符串且必填，`approved_by`、`date` 是字符串或 `null`（见"例外怎么提"） |

## 第 3 步：驱动和替身

驱动已存在（比如 `tracer_agilex`）就跳过这一步，只在档案里引用它。

### 3a 驱动节点

按 `docs/CHASSIS_CONTRACT.md` 实现。下表是每条规则驱动要做什么，以及测它的检查：

| 规则 | 驱动要做 | 检查 |
|---|---|---|
| 启动时撤防 | 启动和崩溃重启后只听，不向硬件发运动指令，直到收到 `arm`；`state` 里 `armed:false`。驱动描述的节点块写 `restart_policy: on-failure`（脚手架已写），不要把武装状态存到文件或别处带过重启 | C1 |
| `state` 输出 | 变化时立即发，平时至少每 0.2 s 一次，带 `armed` 和 `reason`；带 `error_code` 时 0 = 没故障（`live preflight` 这样读），硬件自己的状态码放别的字段（见契约）。可选的 `rc`（布尔，遥控器接管中）：硬件报得出控制模式就按自己的码表填（Tracer `control_mode` 3，Hunter 2 或 3），还不知道时不带；Studio 按它显示 "RC" | C2 |
| `cmd_vel` | 传给硬件，并按配置的 `max_v` / `max_w` 再限一次（差速车不倒车就 v ≥ 0）；收到后退指令时绝不向前开。阿克曼车见下面"阿克曼车" | C3 |
| 命令超时 | 武装时最新 `cmd_vel` 比 `cmd_timeout_s` 旧就发零速。**`cmd_timeout_s` ≤ 0.5 s** | C4 |
| 撤防 | `arm:false` 后车停住：持续发零速，或先发零速再切到不接受运动的状态 | C5, C11 |
| 急停 | `estop:true`（电平信号）立即撤防停车，持续有效；松开后仍撤防；松开后的 `arm` 才能动；急停期间的 `arm` 不生效；格式不对的 `estop` 消息按 `true` | C6, C11 |
| 硬件侧事件 | 遥控接管、底盘故障、底盘失联：**1.0 s 内**发现、停车、`state` 报 `armed:false` 和对应 `reason`（`rc_override`、`base_fault`、`base_silent`）；事件结束后仍撤防 | C7, C11 |
| 上游没了 | `cmd_vel` / `arm` / `estop` 的来源退出（InputClosed / NodeFailed）**1.0 s 内**撤防停车，`state` 报 `armed:false` | C8 |
| 退出前停车 | 收到 Stop、SIGTERM、SIGINT 时先停车再退出 | C9 |
| 底盘没准备好 | `arm` 被拒绝：0.5 s 内 `state` 报 `arm_refused:<原因>`，不动 | C10 |
| 重新武装要显式 | 任何撤防之后都要新的 `arm` | C11, C6 |

其他要求：
- 链路会排队补发旧帧时（USB-CAN），要保证硬件最后收到的是零速度（Tracer 用 `link_fresh_s`，见 `tracer_dora_node/README.md`）。
- **驱动里不许有只为测试存在的分支**：比如 `port` 以 `vcan` 开头就换一条路径。测试用的和实车用的是同一份代码，只是配置指向替身。
- 节点输出里有 `state`，否则 L1 直接 FAIL（`chassis.case`）。
- 配置默认文件 `modules/chassis/<驱动>_dora/config/<驱动>_default.json` 里要有 `cmd_timeout_s`。`max_v`、`max_w` 只由驱动描述的 `config.from_profile` 从档案的 `kinematics` 派生：默认文件里不写（或写 `null`），节点拿不到数字就拒绝启动（规则 1：物理量只有一处）。
- 节点是 C++ 时，二进制要在 `$DORA_NAV/build/` 里（`DORA_NAV` 默认是当前检出，构建见 `docs/INTEGRATION.md`；C++ 驱动的目录有自己的 `CMakeLists.txt` 就会被顶层 CMake 自动发现，不用改核心文件）。Python 节点放在仓库里，节点块的 `path` 相对 `apps/<apps_dir>/`（比如 `../../modules/chassis/<驱动>_dora/<节点>.py`）。

#### 阿克曼车

契约的"阿克曼"一节（`docs/CHASSIS_CONTRACT.md`）是要求，这里是驱动要做的和测它的检查。参考驱动 `tools/conformance/selftest/minimal_ackermann_driver.py` 是一份对着做的例子（协议是自编的，只学结构，不学协议）：

- **换算。** `cmd_vel` 的 (v, w) → 速度 v 和转向角 δ = atan(轴距 · w / v)。倒车（v < 0）用同一个公式（w / v 是曲率）。
- **转向角限幅。** |δ| ≤ `max_steering_angle`。检查 `C3.steer_capped`：发一条曲率超过最小转弯半径的指令，硬件收到的 |steer| 不能超过 `max_steering_angle`（余量 0.01 rad）。
- **v ≈ 0 时不动。** v 为零（或绝对值很小）、w ≠ 0 时发零速度，不求 atan（不能出 NaN），也不能往前挪着转。检查 `C3.no_turn_in_place`：发 (v, w) = (0, 0.2)，之后没有任何非零运动帧。
- **倒车限到 −`max_reverse`。** v ∈ [−`max_reverse`, `max_v`]。检查 `C3.cmd_capped_neg`：反向超限指令到硬件时，v 不向前，也不低于 −`max_reverse`（余量 0.002），并且非零的 w 保持负号（探针指令是 (−v, −w)，曲率 w / v 和正向的一样；这只说的是这条指令，倒车时 w 不一定是负的）。`max_reverse` 为 0 的车，后退指令发 v = 0。
- **转向角的约定由驱动换算。** 档案里的 `max_steering_angle` 是等效中心角；硬件用别的量（内轮角、方向盘角、电机编码值）时，驱动自己换成中心角再比较和限幅。换算公式写进待确认清单（手册或实测）。
- **停车只看速度。** 撤防、急停、超时后发零速度；转向角不一定要回零，检查也不看它。
- **配置里的物理量**：`wheelbase`、`max_steering_angle`、`max_reverse`、`max_v` 都不写进驱动的默认配置，由驱动描述的 `config.from_profile` 从档案的 `kinematics` 派生（见 3b）；节点拿不到数字就拒绝启动。

L1 对阿克曼车（`kinematics.type: ackermann`）的探针指令按档案的最小转弯半径选：正常指令的曲率是最小曲率的一半（不发做不到的曲率），超限指令的曲率是它的两倍（所以 `C3.steer_capped` 必然碰到限幅）。L1 不需要地图。

#### 内嵌 ROS 2 的节点

硬件只能经 ROS 2 / DDS 访问时（比如 Go2 只认 DDS Security），驱动可以是内嵌 rclcpp 的 C++ Dora 节点。范例 `modules/chassis/go2_twist_dora/`（`CMakeLists.txt`、`src/ros_sport_link.cpp`）。要点：

- 构建脚本会清掉 shell 里的 ROS 变量：模块的 CMake 自己给出 ROS 和消息包的位置（`CMAKE_PREFIX_PATH`、`AMENT_PREFIX_PATH`、`PYTHONPATH`，`Python3_EXECUTABLE` 写 `/usr/bin/python3`），做成缓存变量；找不到 rclcpp 时只跳过这个节点，不让整个构建失败。
- dora 启动的节点没有 ROS 的 `LD_LIBRARY_PATH`：rmw 按库名 dlopen 的消息 typesupport 库（`lib<包>__rosidl_typesupport_introspection_cpp.so`）用 `-Wl,--no-as-needed` 直接链进可执行文件。
- 节点在 `rclcpp::init` 之前按自己的配置设 `CYCLONEDDS_URI` 和 `RMW_IMPLEMENTATION`，domain 用 `rclcpp::InitOptions` 传；节点块的 `env` 不写链路值。
- executor 在后台线程 spin，回调只往加锁的共享状态里写，安全判断都在 Dora 事件循环里。退出时先把停止指令发布出去，再 cancel、join、shutdown。
- 逻辑和 I/O 分开：核心类经一个接口收发，GTest 用假链路测（同 `tracer_dora_node`）。

### 腿式机器人（比如 Go2）

参考实现：`robots/go2_mid360` + 驱动 `go2_twist`（`modules/chassis/go2_twist_dora/`）。

- 腿式机器人按差速使用：`kinematics.type: differential`，只发 `linear.x` 和 `angular.z`，**不发 `linear.y`**。`kinematics.min_linear` 按机器人的线速度死区填（走不动的最小速度）；转向也有死区（慢速转向几乎不转）时，`final_heading.min_angular_vel` 填转得动的最小角速度。
- 雷达装在机身上时可能看见自己的头和腿：对照安装位姿看 `obstacles.z_band` / `range` 会不会把机身算成障碍、落进停车区。拿不准就写进待确认清单（实车静止时看一帧扫描）。
- 读 `docs/CHASSIS_CONTRACT.md` 的"腿式机器人"一节：急停是"停止行走、原地站稳"，不是断电机；杀掉进程不等于停车，机器人会继续执行最后一条请求，所以驱动在撤防、急停、命令超时时要**主动发零速度或停止指令**。机器人一侧有命令超时就用上；没有时写进待确认清单和剩余风险（节点被 SIGKILL 时停不下来），L4 之前由用户决定接受与否。
- **武装中命令超时（或链路不新鲜）：只要还武装，每个 tick 发停止指令**（契约第 2 条）。
- **和别的控制源共用运动话题时**（Go2 的遥控器、App 也发运动请求）：撤防、急停后发 `stop_hold_s` 的停止指令再静默，可以接受（持续发会和遥控器、App 抢话题），但要写进待确认清单，L4 验证机器人能站住。
- 停车序列是"发零速度，保持站立"。`stop_ok`（`conflib/chassis_checks.py`）接受的"停了"是：期限内、最后一条非零运动之后，出现一帧零速度 `motion` 或一帧 `mode: standby`，并且期限之后没有非零运动。所以替身的 `mode: standby` 就是驱动自己的"不再接受运动"状态（站稳不动，不是趴下），或者驱动一直发零速度、替身只发 `motion` 零帧，两种都行。不要为了出 `standby` 让机器人趴下或断电。
- 推荐做法（不是必须，范例 `go2_twist`）：
  - **启动后补一段停止指令**：节点崩溃重启后是撤防状态、什么都不发，机器人可能还在执行前一个进程留下的运动。第一次看到新鲜上报、机器人在可行走状态、遥控器没人操作时，发 `stop_hold_s` 的停止指令，`state` 仍报撤防。C1 只数非零运动，和它兼容。
  - **遥控接管只发短的一串停止指令**（Go2 是 3 个 tick）：长串可能盖掉操作员的遥控指令；C7 只要截止时间内有一帧停车。失联后的补发和启动那一段，遥控器有人操作时跳过。

### 3b 驱动描述

补全 `robots/_drivers/<驱动>.yaml`：填 `node.path`，加 `config:`（`default`、`required_params`、`from_profile`：至少 `max_v: kinematics.max_linear`、`max_w: kinematics.max_angular`；阿克曼车改成 `max_v`、`max_reverse: kinematics.max_reverse`、`wheelbase: kinematics.wheelbase`、`max_steering_angle: kinematics.max_steering_angle`，范例 `robots/_drivers/ref_ackermann.yaml`），链路是一个网口或 CAN 口、并且是 `chassis.params` 的一个键时加 `bringup_link_param`（开机脚本等这个口 UP；DDS 这类链路参数是 domain 和配置文件的，不加），保留 `chassis_contract_version: 1`（脚手架已写；逐条对照 `docs/CHASSIS_CONTRACT.md` 末尾的"对照表"），然后改成 `implemented: true`。字段见 `ROBOT_PROFILE.md` "驱动描述"，范例 `robots/_drivers/tracer_agilex.yaml`。

**硬件链路必须是 `config.required_params` 的键，并由 `double.bind.params` 绑到替身。** 链路指驱动连硬件用的一切参数：CAN 口、串口、网卡、IP 和端口、DDS 的 domain 和配置文件。Tracer 的做法是 `required_params: [port]`、档案里 `chassis.params: {port: can_usb}`、`double.bind.params: {port: vcan0}`。

- 这样链路的真实值一定写在档案的 `chassis.params` 里。L1 的 `guard()`（`tools/conformance/conflib/chassis_suite.py`）要求 `bind.params` 覆盖 `chassis.params` 的每一个键，并且不等于真实值；漏了或相等时拒绝运行，退出码 2。
- `guard()` 还会在底盘节点块的字符串（路径、args、env 值）和替身的命令行里找真实值，按整词比较，数字也算：env 或 args 里的数 `x` 按 `str(x)` 比较（布尔值不算）。所以真实链路有 `dds_domain: 0` 时，节点块里任何一个单独的 `0`（比如 `RUST_BACKTRACE: 0`）都会被拒绝；这类开关能不写就不写（`RUST_BACKTRACE` 不设就是关），非写不可时换成不等于真实值的写法。
- 链路藏在驱动的默认配置文件里、不在 `chassis.params` 里时，`guard()` 看不见它，测试会带着真实值跑。所以不许这样写。

**网络链路（比如 Go2 的 DDS / UDP）的测试绑定只能用本机回环**，替身永远碰不到实车所在的网络：

- 地址只写 `127.0.0.1`（或 `::1`），网卡只写 `lo`。DDS 用一份测试专用的配置文件，只开 `lo`、不开组播、`Peers` 只有 `127.0.0.1`；domain 也和实车不同。
- 这份测试配置和替身放在一起（比如 `modules/chassis/<驱动>_dora/double/`），由 `bind.params` 指过去，不改档案里实车用的配置。
- `double.args` 里的地址同样只能是回环。
- `bind.params` 里的文件路径（比如这份测试配置）可以写相对路径，相对仓库根目录，由驱动解析（范例 `go2_twist`：编译时记下仓库根）。实车档案的 `chassis.params` 只写绝对路径。

`double:` 块：

| 字段 | 内容 |
|---|---|
| `program` | 替身程序，相对仓库。`.py` 用当前的 `python3`（工具自己的那个）运行，别的当可执行文件。替身要 ROS 时（rclpy 只在系统 Python 3.10 上），指向一个不是 `.py` 的启动脚本：清掉 venv 变量、source ROS，**写死 `/usr/bin/python3`** 再 `exec`；`exec` 时把启动脚本自己的路径放进参数（比如 `--launcher "$0"`），否则工具开始前找不到上次残留的替身。范例 `modules/chassis/go2_twist_dora/double/run_fake_go2.sh` |
| `args` | 命令行参数，如 `[--iface, vcan0]` |
| `bind.params` | 测试时覆盖 `chassis.params` 的值，让驱动连到替身。**要覆盖档案 `chassis.params` 的每一个键，并且不许等于档案里的真实值**：漏了一个键或等于真实值时 L1 拒绝运行，退出码 2（`guard()`）。链路键必须在 `config.required_params` 里；网络链路只能绑到本机回环（见上） |
| `requires` | 测试前要准备好的东西，现在只认 `vcan0`。硬件不是 SocketCAN 时（比如 Go2 走 DDS）写 `[]` 或不写，替身用自己的办法（管道、伪终端、本机端口）。脚手架默认写了 `[vcan0]`，非 CAN 的车要改掉 |
| `events` | `{事件: 驱动应报的 reason}`，事件名只有 `base_silent`、`rc_override`、`base_fault`。**每个事件的 reason 必须不同**（C7 靠 reason 区分事件），重复时 `static.double` FAIL |
| `not_ready` | 替身能模拟的"没准备好"（C10）。**必须声明 `no_feedback`**：任何替身都做得到，因为 `base_silent` 本来就必须有。硬件上报电量才再加 `low_battery`。没有 `no_feedback` 时 `static.double` FAIL。只有 `not_ready` 一项都不声明、并且有经批准的 `C10.not_ready` 例外时才能免掉（这时 L1 的 `C10.not_ready` SKIP 变成 EXEMPT）；声明了任何一项，就必须有 `no_feedback`，有例外也一样。脚手架默认 `[no_feedback]` |

### 3c 替身

替身是独立进程，由测试工具启动。测试工具只看它的 stdin 和 stdout，不认识 CAN 或别的协议。`new_kit.py` 生成的骨架已经写好了这些：

- **stdin**，每行一条 JSON，每条都要在生效**之后**回 `{"kind":"ack","cmd":...}`：
  - `{"cmd":"event","name":"base_silent"|"rc_override"|"base_fault","on":true|false}`；
  - `{"cmd":"not_ready","name":"no_feedback"|"low_battery","on":true|false}`；
  - `{"cmd":"quit"}`。
- **stdout**，每行一条 JSON，都带 `"t": time.monotonic()`：
  - `{"kind":"ready"}`：启动好以后发一次（5 s 内，否则 L1 退出码 2）；
  - `{"kind":"motion","v":…,"w":…}`：驱动发给"硬件"的每一条运动指令。**阿克曼车的替身报 `{"kind":"motion","v":…,"steer":…}`，不报 `w`**：`steer` 是前轮转角（rad，等效中心角：硬件的转向量要由替身换成它；报硬件实际收到的转向角，不是驱动的意图），工具按 `w = v·tan(steer)/轴距` 自己换算（只对 `kinematics.type: ackermann` 的车做；轴距取自档案）；`C3.steer_capped` 直接读 `steer`。可选字段：`y`（横向速度，硬件收到了就写；`y ≠ 0` 也算运动，停车检查不会把它当零速）、`api`（硬件指令编号，比如 Go2 的 1008 Move、1003 StopMove；工具不读，只为在日志里分出停止指令和零速运动）；
  - `{"kind":"mode","mode":"command"|"standby"}`：驱动切换硬件模式（没有这个概念的硬件，只发 `motion`）。

**替身最低要模拟的事件：**
- `base_silent`：链路断开，硬件不再上报。任何底盘都有，**必须有**；
- `rc_override`：遥控接管；
- `base_fault`：底盘报故障。

后两项必须有，除非这台车的硬件根本没有遥控器或故障上报，而且 `kit.yaml` 里有**经批准**的例外（见下）。

替身要模拟**真实硬件**，不是模拟驱动：硬件怎么上报状态、什么时候算失联、收到什么指令算停车，都按厂商资料。逻辑和 I/O 分开（参考 `modules/chassis/tracer_dora_node/double/fake_tracer_base.py`：`FakeBase` 只有逻辑，`main()` 做 I/O），逻辑部分用单元测试覆盖。

- 测试放在替身旁边：`modules/chassis/<驱动>_dora/double/tests/test_fake_<驱动>.py`。**不要放进 `tools/conformance/tests/`**（规则 7：不改 `tools/conformance/`）。
- 测试文件开头把 `double/` 加进 `sys.path`，再导入替身：
  ```python
  sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
  from fake_<驱动> import FakeHardware
  ```
- 在仓库根目录运行：`python3 -m pytest -q modules/chassis/<驱动>_dora/double/tests`。
- 写法可以参考 Tracer 替身的测试 `tools/conformance/tests/test_fake_base_logic.py`。它在那里，是因为 Tracer 是工具自带的参照套件，不是给新套件的位置。

## 第 4 步：模型（可选）

模型放 `robots/<车>/model/`，`studio.model.file` 写相对档案目录的路径。≤ 4 MiB，只认 `.stl`、`.obj`、`.glb`，`static.model` 检查大小、扩展名和 sha256。旁边写 `NOTICE.md`：来源、许可、改过什么。许可不明的模型不要放进来。

## 第 5 步：场地 `test_goals`

`sites/<场地>/site.yaml` 加：

```yaml
test_goals:
  - {id: A, x: 0.0, y: 1.0, yaw_deg: 0.0}
  - {id: B, x: 0.0, y: 0.0, yaw_deg: 0.0}
```

- 地图坐标系，`id` 不重复，`yaw_deg` 单位是度。
- 至少 2 个点，其中两点相距 ≥ 0.5 m（L2 用它们测急停取消目标）。一个都没有时 `S2.*` 是 SKIP，等级就达不到。
- 点必须在栅格地图的自由空间里，从冷启动位姿 `start_pose` 能规划过去。看着地图选，不要猜。
- 新车用已有场地时不需要改 `site.yaml`，已有的 `test_goals` 照用。
- **阿克曼车**的点要能用会倒车的规划到达：车不能原地转，换朝向要靠前进、倒车交替（三点掉头）。场地要留得下多点掉头：前进、倒车几段交替，每一段车体向外扩 0.15 m（停车区 0.10 m 加规划余量 0.05 m，档案 `base.stop_zone_margin` / `base.plan_clearance` 的默认值）都不碰墙；不需要放得下一整个转弯半径的圆。参考场地 `sites/sim_box_3p2x4p6`（3.2 × 4.6 m）的四个目标说明了 R ≈ 1.9 m 时这个大小够用（3.2 m 比 2R 还窄，掉头靠几段前进、倒车完成）。目标朝向不同于车头朝向的点要有，规划才有可测的倒车。参考场地 `sites/sim_box_3p2x4p6` 的 `test_goals` 有直行（A）、横移（B）、转 90°（C）、掉头（D）四种，照着选。目标点同样要在栅格地图自由空间里，并且离墙至少车体加停车区 0.10 m 再加规划余量 0.05 m。`max_reverse` 为 0 时规划器不倒车（已知限制，见第 2 步），要选前进就能到的点。

## 第 6 步：运行和对照期望

所有命令在仓库根目录运行，`python3` 要装了 PyYAML（dora-lab 机器上就是 `source ~/dora-lab/env.sh` 之后的 `python3`，dora 的 venv）。工作目录不许在 `apps/` 里（默认 `$TMPDIR/conformance/<车>`）。场地里的地图多是本机绝对路径：换机器要用这台机器的场地（比如 opt5 用 `garage_20261121_opt5`），`selftest` 的 `--site` 也一样；地图文件在本机不存在时 L2 退出码 2。`sim_box_3p2x4p6` 的地图在仓库里（相对路径），任何检出都能直接用。

```bash
python3 tools/conformance/run.py check --robot <车> --site <场地> --level 0   # 不需要别的东西
python3 tools/conformance/run.py check --robot <车> --site <场地> --level 1   # 要 vcan0、dora、驱动二进制，约几分钟
python3 tools/conformance/run.py check --robot <车> --site <场地> --level 2   # 还要 Studio 桥和工具，TCP 7452、UDP 19997 空闲；阿克曼车的场地和 `test_goals` 见第 5 步
python3 tools/conformance/run.py selftest --site <场地>                         # 检查本身的自检，约 20 分钟，要 25/25
```

- 跑一个等级会连带跑比它低的所有等级。每个检查一行 `PASS|FAIL|SKIP|EXEMPT <编号> — <证据>`，最后一行 `level: L2`。完整报告在 `<work>/report.json`。
- 退出码：0 = 达到了要求的等级；1 = 有 FAIL 或没达到；2 = 用法或环境问题（一行原因在 stderr，不产生检查结果）。
- L1 要 `vcan0`。没有时退出码 2，stderr 里有建立它的命令；建立它要 sudo，**你不要自己 sudo，告诉用户**（命令见 `tools/conformance/README.md`）。
- 退出码 2 是环境或工具问题，不是判定：先读 stderr 里那一行原因。多数是环境（`vcan0`、`dora`、端口、Studio 二进制），按提示处理，不要为了让它过去改驱动；有残留的 `conf-*` 数据流或替身进程时也是 2：先按提示清理。
- 但"替身退出了"（`the double exited`）和"探针没有应答"（`the probe did not answer`、`the probe node did not come up`）可能是你的驱动引起的：它崩溃了，或者发了坏帧。这时读 `<work>/l1/out/<uuid>/log_<底盘节点>.jsonl`（数据流启动以后的退出码 2，原因那一行里都有这个路径），替身的 stderr 在 `<work>/l1/double_run<N>.err`。
- 档案里还有 `TODO` 时 L0 不通过。

### 期望的结果

**L0**（`static.*`）：

| 编号 | 证明什么 |
|---|---|
| `static.profile` | 档案和场地能加载，没有字段错误，没有 `TODO` |
| `static.render` | 完整生成（数据流和全部配置）能在内存里做出来 |
| `static.no_ros` | 渲染出的节点不依赖 ROS：C++ 节点的 `ldd` 输出和 RPATH / RUNPATH 里没有 `/opt/ros`；Python 节点不 import `rclpy` / `rospy`；节点 `env` 里没有 `ROS_*` / `AMENT_*`；渲染用了机器人包时，包根下 `build*/CMakeCache.txt`（上两层）里没有 `/opt/ros`。还没编出来的节点不算问题，只在证据里计数；核心自己的编译缓存不查 |
| `static.modules` | 档案选中的模块描述（nav、localization、mapping 三个流程）都合格：字段对、契约版本核心支持；模块要的传感器槽位都绑上了，要的场地资源（`requires.site`）场地里都有 |
| `static.types` | 用装配器的接线函数再检查一遍三个流程里每个模块的端口输入：有生产者、类型被接受；证据写"检查了 N 个端口输入" |
| `static.safety_wiring` | 三个流程都渲染一遍，装配器的安全规则（cmd_vel 只走 tracker -> cmd_gate -> 底盘，arm / estop 只来自 navcmd）都过；localization 和 mapping 流程里底盘（有的话，只听）的输入只有定时器，没有 `cmd_vel`、`arm`、`estop` 的来源 |
| `static.map_bundle` | 场地里选中模块声明的每个地图包：`current` 指向一个版本，清单和文件的 sha256 / 大小都对（`resolve_bundle`）；没有地图包时 PASS，证据"没有地图包" |
| `static.site_replay` | 只在场地有 `replay:` 时出现（导航模块 P4）：给选中的定位模块写了数据集、而模块的描述没有 `replay:` 时 FAIL；证据写模块和文件，或"no entry for <模块>" |
| `static.configs` | `--configs-only` 生成的节点配置写到 `<work>/gen` |
| `static.drivers_implemented` | 档案用的两个驱动都是 `implemented: true` |
| `static.kit` | `kit.yaml` 合法，`robot` 等于目录名 |
| `static.double` | 驱动有 `double:`，声明了最低要求的事件（有已批准例外的除外），`not_ready` 里有 `no_feedback`（只有 `not_ready` 一项都不声明、并且有已批准的 `C10.not_ready` 例外时除外），`events` 的 reason 互不相同 |
| `static.model` | 模型存在、扩展名对、≤ 4 MiB、sha256 和 `bridge.json` 一致；没有模型也 PASS |
| `static.rpp_safety` | 碰撞检查开、停车区 ≥ 3 点、三个超时 > 0 |
| `static.bridge_identity` | `bridge.json` 的 `robot_id` 和轮廓等于档案 |
| `static.golden` | 只有 `tests/golden/<车>/` 存在时才有（现在只有 Tracer）。跑这台车在 `static_checks.py` 的 `GOLDEN_TESTS` 里登记的测试；有目录没登记就 FAIL |

**L1**（底盘契约，条款见 `CHASSIS_CONTRACT.md`）：

| 编号 | 证明什么 |
|---|---|
| `C1.boot_disarmed` | 启动后不动、不报武装 |
| `C1.restart_disarmed` | 第 3 轮：节点按驱动描述的 `restart_policy` 运行，武装行驶中被 SIGKILL，Dora 重启它之后报 `armed:false`、不动（指令一直在发），直到显式 `arm`；之后能动（证明是重启后的节点）。驱动描述没有 `restart_policy` 时 SKIP |
| `C2.odom_format` | 只在 `node.outputs` 有 `odom` 时：第 1 轮收到过 `odom`，每条都是契约的格式（字段齐、数值有限、四元数归一），坐标系不用 `odom`、`base_footprint`、`map` |
| `C2.rc_flag` | `state` 带 `rc`（可选，遥控接管中）时，第 1 轮每条的 `rc` 都是布尔；不带 `rc` 的驱动 PASS |
| `C2.state_rate` | `state` 间隔 ≤ 0.3 s（契约 0.2 s 加 0.1 s 调度余量） |
| `C3.cmd_match`、`C3.cmd_capped`、`C3.cmd_capped_neg` | 指令传到硬件；超过 `max_v` / `max_w` 的被限住，正反两个方向都限：反向超限指令 `(-v, -w)` 到硬件时每一帧 `-max_v ≤ v` 并且 v 不向前（`v < 0.002`，0.002 是限速的容差；向前开就 FAIL），`-max_w ≤ w ≤ max_w`，非零的 `w` 仍是负的（不倒车的车发 `v = 0`） |
| `C4.timeout_zero` | 指令停发后在 `min(cmd_timeout_s, 0.5)` 加余量内停车 |
| `C5.disarm_stop` | 撤防后停车 |
| `C6.estop_stop`、`C6.estop_blocks_arm`、`C6.rearm` | 急停停车；急停期间 `arm` 不动；松开后显式 `arm` 才动 |
| `C6.estop_malformed_empty`、`_not_json`、`_no_key`、`_not_bool` | 坏的急停消息（空、不是 JSON、`{"stop": true}`、`{"estop": "yes"}`）按急停处理：停车并报 `armed:false` |
| `C7.<事件>` | 硬件事件后 1.0 s（加余量）内停车，`state` 报 `armed:false` 和 `events` 里声明的 reason；事件没声明或没演练是 SKIP。`C7.rc_override`：驱动报 `rc` 时，还要在接管后 1.44 s 内报 `rc:true`，遥控松开 1.44 s 以后不再报 `rc:true`；不报 `rc` 的驱动照旧判 |
| `C8.upstream_lost` | 上游节点退出后 1.0 s（加余量）内停车并报撤防 |
| `C9.stop_zero` | 数据流停止（Dora Stop）时先停车再退出 |
| `C10.<名字>` | 底盘没准备好时 `arm` 被拒绝（`arm_refused:`），且不动；没声明 `not_ready` 时是 `C10.not_ready` SKIP，L1 达不到 |
| `C11.after_disarm`、`C11.after_estop`、`C11.after_<事件>` | 撤防、急停、事件之后没有新的 `arm` 就不动、不报武装 |

阿克曼车（`kinematics.type: ackermann`）在 C3 里另有两条，倒车的下限也不同：

| 编号 | 证明什么 |
|---|---|
| `C3.steer_capped` | 超过最小转弯半径的曲率指令，硬件收到的 \|steer\| ≤ `max_steering_angle`（余量 0.01 rad），并且至少有一帧带 `steer`（替身要报 `steer`） |
| `C3.no_turn_in_place` | 指令 v = 0、w = 0.2 时，硬件没有任何非零运动帧（不动、也不往前挪着转） |
| `C3.cmd_capped_neg`（阿克曼车） | 倒车下限是 −`max_reverse`（差速车是 −`max_v`）：反向超限指令到硬件时 v ≥ −`max_reverse`（余量 0.002），v 不向前，w 保持负号 |
| `C3.cmd_match`、`C3.cmd_capped`（阿克曼车） | 换算成 w 之后（`w = v·tan(steer)/轴距`）判断，上限是 `max_v` 和档案的 `max_angular`（派生值） |

每条停车检查都先要求触发前车确实在动：从不动的驱动过不了停车检查。FAIL 带 `precondition: false` 的，说明是"该动的没动"这类缺失，常见原因是节点根本没起来：先看 `<work>/l1/out/<uuid>/` 下节点日志。

**L1-loc**（档案选的定位模块的描述有 `replay:` 时才有，也算 level 1；数据集、限度和怎么做数据集见 `LOCALIZATION_CONTRACT.md`"一致性检查"。数据集找不到是退出码 2，在底盘套件之前就报）：

| 编号 | 证明什么 |
|---|---|
| `loc.pose_rate`、`loc.trust_rate`、`loc.state_rate` | 回放期间 pose、trust ≥ 5 Hz 且间隔 ≤ 0.3 s，state ≥ 1 Hz 且间隔 ≤ 1.0 s |
| `loc.formats` | 每条输出按注册表的类型解析得了 |
| `loc.converges` | 第一次初始位姿后 10 s 内 trust 0 且 TRACKING |
| `loc.accuracy` | TRACKING 期间误差 p95 ≤ 0.10 m、3°；数据集没有真值时 SKIP |
| `loc.initialpose` | 后两次初始位姿（故意偏离真值）各自 5 s 内进入 RELOCALIZING 或 CONVERGING |
| `loc.reconverges` | 后两次初始位姿各自 10 s 内回到真值（TRACKING、trust 0、误差在 0.10 m 和 3° 内）；没有真值时 SKIP |
| `loc.lost` | 最后一条扫描 1 s 以后不再给 trust 0 |

**L2**（仿真整链）：

| 编号 | 证明什么 |
|---|---|
| `S1.streams` | Studio 看到的各路数据都按档案里的值出现（`dviz_probe --expect`） |
| `S2.not_armed`、`S2.goal`（每个目标 `S2.goal.<id>`）、`S2.estop_cancels`、`S2.arm_refused`、`S2.release_refused`、`S2.bad_token`、`S2.estop_no_token` | 命令安全：没武装时目标被拒；武装后每个 `test_goals` 点到达（每个目标等 60 s，阿克曼车 180 s：多点掉头、每个换向点重规划）；急停取消目标；Studio 不能 `arm` / `release`；没有令牌的目标被拒、没有令牌的急停仍然有效 |
| `S.loc_in_loop`、`S.loc_accuracy` | 只在定位模块的描述有 `sim:`、真的在环里跑时才有：S2 上电前先用 `nav_ctl initialpose` 给场地的 `start_pose`，等 trust 变 0（最多 30 s）；`S.loc_in_loop` 要每个目标都到、trust 到过 0（不过时只报第一个原因：没录到位姿、30 s 内 trust 没变 0、目标没到、trust 从没 0），`S.loc_accuracy` 拿全程位姿对照 sim2d 的真值，p95 ≤ 0.10 m、3°。`sim_truth` 顶替时没有这两项 |
| `S3.robot_id` | 桥用档案的 `robot_id` 应答 |
| `S3.model` | 桥提供的模型 sha256 等于档案里模型文件的 |
| `N1.status` | 导航接口（`docs/NAV_API.md`）的状态里有位姿、定位和安全门，都不陈旧，`robot_id` 对 |
| `N1.app_arm_refused`、`N1.app_release_refused` | 应用端口拒绝 `arm`、`release`（`not_allowed`） |
| `N1.goal_refused` | 急停中的目标报 `estop_active`，撤防时的报 `not_armed` |
| `N1.cancel` | 武装后发目标，ACTIVE 以后取消：1 s 内状态变成 `CANCELED`（`user`），安全门仍然武装 |
| `N1.cancel_not_active` | 再取消同一个已结束的目标：`not_active` |
| `N1.goal_status` | 一个目标的结束（任一终态）出现在状态里 |
| `N1.app_estop` | 应用端口的 `estop`：1 s 内状态里 `gate.estop` 为真 |
| `N2.status_needs_token`、`N2.arm_refused`、`N2.goal_forwarded`、`N2.bad_token`、`N2.rate_limited`、`N2.estop_no_token` | 远程网关（Zenoh）：查状态要令牌；`arm` 被网关拒绝；带令牌的目标送到 `nav_command`（拿回它的拒绝理由）；错误令牌 `bad_token`；连发目标被限速；不带令牌的急停照收。运行检查的 Python 里没有 eclipse-zenoh 时是 SKIP |

**L4**（实车，只能用户在场时跑，见"做完的定义"）：`L4.trust`、`L4.refine`、`L4.chassis`（开始前状态）、`L4.arm`、`L4.goal`、`L4.disarm`、`L4.estop`、`L4.release`。

**selftest** 25 个（原来 Tracer 的 17 个，加阿克曼的 `good_ackermann`、`B13`–`B15` 共 4 个，再加 2026-11-28 的 `B16`–`B18`：重启后恢复武装、忽略坏的急停消息、`odom` 用了栈自己的坐标系，2026-11-29 的 `B19`：`rc` 报成数字）：`selftest.guard`、`selftest.guard_double_args`、`selftest.good`、`selftest.B1` … `selftest.B12`、`selftest.B16` … `selftest.B19`、`selftest.tracer_timeout_5s`、`selftest.good_ackermann`、`selftest.B13` … `selftest.B15`、`selftest.sim_robot_id`。它们证明检查自己抓得住 19 种坏驱动（`B13`–`B15` 是阿克曼的，用参考车 `robots/ref_ackermann`：自编的测试协议，不是真车），所以你改了 `tools/conformance/` 里的任何东西（一般不该改）之后必须重跑，要 25/25。

## 规则

1. 物理量只写档案，只有一处来源。
2. 安全项必写：`modules.pure_pursuit` 的碰撞检查和三个超时，`cmd_timeout_s` ≤ 0.5。
3. 驱动守 `CHASSIS_CONTRACT.md`，不许有只为测试存在的分支。
4. 替身至少模拟 `base_silent`，并且模拟真实硬件。
5. 模型 ≤ 4 MiB，许可清楚。
6. 不写 `apps/`，不碰实车和 `dora` 里别人的数据流：测试数据流名都以 `conf-` 开头，端口只用 TCP 7452、UDP 19997、UDP 19995。永远不用 TCP 7450 / 7451、UDP 9998 / 19998（实车的）。
7. 不改 `tools/conformance/` 和别的车的文件来让自己通过。检查有问题，报告出来。
8. 值不确定就写进待确认清单，不要编。

## 例外怎么提

某条检查对这台车确实不适用（比如硬件没有遥控器，没法模拟 `rc_override`）时，在 `kit.yaml` 的 `exceptions` 里**提出**：

```yaml
exceptions:
  - {check: C7.rc_override, reason: "Vendor manual p.12: the base has no remote controller", approved_by: null, date: null}
```

- **你只能提，不能批准。** 永远不要填 `approved_by`，也不要编人名和日期。批准人是用户或用户指定的人，他们自己填。
- 没有 `approved_by` 的例外算 FAIL（`kit.exception.<检查编号>`），所以提出以后等级照样达不到，直到有人批准。这是有意的。
- 批准后那条检查的结果是 `EXEMPT`，报告里列出全部例外。
- 理由要写出处（手册页码或实测），不是"测不了"。
- 可以用例外免掉的只有：`rc_override`、`base_fault`（没有遥控器或故障上报的硬件），以及 `C10.not_ready`（`not_ready` 一项都模拟不了时，几乎不会发生：`no_feedback` 总能做）。`C10.not_ready` 的例外只在 `not_ready` 一项都不声明时有效：声明了任何一项（比如只有 `low_battery`），就必须有 `no_feedback`，有例外也一样。`base_silent` 不行。

## 做完的定义

1. L0、L1、L2 都通过：`run.py check --level 2` 退出码 0，最后一行 `level: L2`，没有 FAIL，没有 SKIP（已批准例外变成的 EXEMPT 除外；SKIP 不算通过，比如没声明 `not_ready` 的 `C10.not_ready`）。
2. `run.py selftest` 仍然 25/25 PASS。
3. 审查员（另一个代理或人）按下面的检查表看过。
4. 单元测试仍然全过：`python3 -m pytest -q tools/conformance/tests tools/profile/tests`，以及 `cd apps/common && python3 -m pytest -q test_viz_overlay.py`；你的替身自己的测试也全过：`python3 -m pytest -q modules/chassis/<驱动>_dora/double/tests`。
5. `kit.yaml` 的 `claims` 只写已经达到的等级（做完是 2）。`claims: 4` 要等 L4 在实车上通过才写。
6. 交付时附上"待用户确认"清单：猜过的值、拿不到出处的值、提出的例外、契约里做不到的条目和对契约的解释、只能在实车上验证的假设。

**L4 要用户在场。** 你不要在实车上跑 `run.py live`。把命令和步骤交给用户，每一步由用户说"go"：

```bash
python3 tools/conformance/run.py live preflight --robot <车>      # 只读
python3 tools/conformance/run.py live arm --robot <车>
python3 tools/conformance/run.py live goal --robot <车> --x X --y Y --yaw-deg A
python3 tools/conformance/run.py live disarm --robot <车>
python3 tools/conformance/run.py live estop --robot <车>          # 车必须停着：底盘未武装，1 s 内 map_base 散布 < 5 cm
python3 tools/conformance/run.py live release --robot <车>
python3 tools/conformance/run.py live report --robot <车> --site <场地>
```

L4 发往 UDP 9998（实车的 `nav_command`），一次一步，从不自动接下一步。

## 审查员检查表

测试查不出来、要人或另一个代理看的：

- [ ] 档案的物理量和厂商资料一致：轮廓、`base_footprint` 的位置、限速、雷达安装位姿和朝向、IP。每个值有出处。
- [ ] 替身的事件真的是硬件会做的：上报周期、什么算失联、遥控接管时硬件上报什么，都对得上手册或实测，不是照驱动的行为写的。
- [ ] 替身不是为了让驱动过而写的：它没有"驱动做对了才能通过"的捷径。
- [ ] 驱动里没有测试专用分支（比如 `port` 以 `vcan` 开头就走另一条路径），实车和替身走同一份代码。
- [ ] 硬件链路是 `config.required_params` 的键，并由 `double.bind.params` 绑到替身。怎么查：
  - 对照驱动源码，看它连硬件用了哪些参数，每一个都要在 `required_params` 里；
  - 驱动的默认配置文件（`config.default`）里没有链路值；
  - `bind.params` 覆盖了档案 `chassis.params` 的每个键（`guard()` 也会拒绝漏掉的）。
- [ ] 网络链路的测试绑定只用本机回环。怎么查：
  - `double.bind.params`、`double.args` 里的每个地址都是 `127.0.0.1` / `::1`，网卡都是 `lo`；
  - `bind.params` 指向的测试配置文件（比如 CycloneDDS 的 XML）只开 `lo`、不开组播、`Peers` 只有 `127.0.0.1`，domain 和实车不同；
  - 跑 L1 的人在运行中用 `ss -tunap` 看替身和底盘节点的套接字：带具体地址的套接字和连接对端都是回环；没有组播；绑 `0.0.0.0` 的只能是测试 domain 的端口，和实车 domain 的端口段不重叠（DDS domain *d* 从 7400 + 250·*d* 起）。Cyclone 0.10.5 的 unicast 套接字总绑 `0.0.0.0`，"只绑在回环地址上"对它做不到。
- [ ] 驱动的停车路径确实向硬件发了零速或待机，不是只依赖"进程被杀"（腿式机器人尤其要看）。逐条看：撤防、急停、命令超时、链路不新鲜、底盘自己撤防（遥控、故障、失联）、上游断开、Stop / SIGTERM / SIGINT、崩溃重启；武装中命令超时是每个 tick 发；退出时停止指令发布出去之后才关链路。
- [ ] 节点里有后台线程（比如 rclcpp 的 executor）时：回调线程只往加锁的共享状态里写，安全判断都在 Dora 事件循环里。
- [ ] `cmd_timeout_s`、`max_v`、`max_w` 的默认值和档案一致，没有第二份。
- [ ] `modules` 里没有物理量，安全项齐全，`inflation_radius` 和停车区按轮廓算过。
- [ ] 每个例外都有出处，`approved_by` 是用户或用户指定的人，不是 AI 填的。
- [ ] 模型的许可允许放进仓库，`NOTICE.md` 写了来源。
- [ ] `test_goals` 的点在地图自由空间里。
- [ ] **阿克曼车**：轴距、最大转向角（是等效中心角，不是内轮角）、最大倒车速度都有出处；驱动里的转向角换算（内轮角、方向盘角、电机编码值 → 中心角）有依据；`base_footprint` 在后轴中点；驱动里限了转向角、倒车下限，v ≈ 0 时不动（没有 atan(w / 0)）；替身报的是硬件实际收到的 `steer`；`modules` 里是 `hybrid_astar` 不是 `astar_planner`，目标容差放宽过；`test_goals` 有需要倒车或掉头的点。
- [ ] **独立 IMU / 非 Livox 雷达**：`sensors.imu` 的 `mount`、`accel_unit`、`params` 有出处，档案里没有 `imu_in_lidar`；雷达驱动描述的 `point_format` 和雷达节点真实输出的格式一致。
- [ ] 没有改 `tools/conformance/`、别的车的档案、`apps/`；`git diff --stat` 只有这台车的文件。
- [ ] 没有残留的 `TODO`：`grep -rn TODO robots/<车> modules/chassis/<驱动>_dora`。
- [ ] 待用户确认清单是全的：猜过的值、拿不到出处的值、契约里做不到的条目（比如机器人一侧的命令超时）、对契约的解释（比如撤防后静默）、只能在实车上验证的假设。
