# Hunter SE + Helios-16P + HWT9073：dora_nav 支持阿克曼底盘 设计

> **2026-11-28 改向（用户）：** 下文"代理生成套件"（计划 4 的严格规则、代理拿不到 Hunter 的东西、标准答案保密）取消。Hunter 驱动 `hunter_v2` 和档案 `robots/hunter_se` 正式进仓库；计划 4 改成整理接入指南。见路线图和进度文档。

日期：2026-11-26。仓库：DORA_NAV，分支 `feature/hunter-se`（从 `feature/go2-kit` 的 `831fe26` 开），worktree `~/nvme/dora-lab/tmp/DORA_NAV-hunter`。只在本地，不推送。

## 用户决定

- **硬件：** 这台 Orin（192.168.1.213）+ RoboSense RS-Helios-16P 雷达 + AgileX Hunter SE（阿克曼转向）+ WitMotion **HWT9073-485** 独立 IMU（RS485 / Modbus，USB 转 485 适配器已经有了）。
- **证明到什么程度：** 实车 L4，**并且**让一个代理只靠 `docs/ROBOT_KIT.md` 生成 Hunter 套件（第三档）。**用"严格"的规则**：代理拿不到替它做好的 Hunter 专属东西（设计 §9）。
- **Hunter 的 CAN SDK：** 用户给的是 [agilexrobotics/agx_sdk](https://github.com/agilexrobotics/agx_sdk)，作为代理的厂家资料之一（它的情况见"待确认"第 0 条）。
- **IMU：** Helios-16P 没有 IMU，用 HWT9073-485（方案 A：独立 IMU 加驱动，档案能描述"和雷达分开的 IMU"）。不选：借 Tracer 的 Mid-360 只当 IMU（绑死 Livox），不用 IMU 只靠轮速（定位要重做）。
- **场地：** 一块 **3.2 m × 4.6 m** 的区域。
- **阿克曼的做法：** 选 **B，会倒车的阿克曼**（Hybrid-A* 规划，控制器能倒车，契约允许倒车）。不选 A（只往前开：这块场地里转不过 30° 以上的弯）。
- **不依赖 ROS：** 这次的开发都并进 dora_nav。新的和改动的代码不引用 ROS 头文件，编译和运行都不用 `/opt/ros` 下的任何东西，包括 ROS 自带的 OMPL。
- **Hybrid-A* 的起点：** 用户提出参考 [bmegli/hybrid-a-star](https://github.com/bmegli/hybrid-a-star)。评估结论见"做法"一节：拷进来作为起点代码，去掉 OMPL、Ceres、OpenCV。
- **Tracer Mini：** 现在不在 Tracer 上做任何事。部署（`~/nvme/DORA_NAV` @ `831fe26`）和它的开机自启不动，除非下面"运维"一节里用户同意的那一步。

## 意图

这一版（机器人档案、套件、一致性测试）的目标，是把硬件类型和 dora_nav 解耦，让新车更容易接进 dora_nav、dora-moveit2、dorobot，并且能用 dorobot-studio 调试。Tracer Mini 是参照；Go2 是第二台车，到了 L2。

Hunter SE 是第一台**硬件类型真的不同**的车：
- 运动学不同：阿克曼，不能原地转，最小转弯半径约 1.9 m；
- 雷达不同：机械旋转式 16 线，不是 Livox；
- IMU 和雷达分开。

这次要证明两件事：
1. 框架能容下这些差异：框架改一次，以后同类的车只写档案和驱动；
2. 加一台这样的车容易：框架做好以后，一个只读 `ROBOT_KIT.md` 的代理能生成 Hunter 套件，过 L0–L2，再由用户在场做实车 L4。

## 现状（2026-11-26 调研）

| 方面 | 现在 | 出处 |
|---|---|---|
| 档案的运动学 | 只接受 `differential` | `tools/profile/profile_lib/schema.py` `differential_only` |
| 全局规划 | 栅格 A*（`astar_planner_dora`），不管转弯半径 | `modules/planner/global_planner/` |
| 局部控制 | RPP（`pure_pursuit_dora`），`use_rotate_to_heading` 原地转向。停车区是车体外扩 0.10 m 的**四周一圈**，任何方向的点都算（`countInPolygon`）。预测碰撞 `collisionAhead` 和输出的 v 都限在 v ≥ 0 | `rpp_controller.cpp:55,58,87`、档案 |
| 安全门 | `cmd_gate` 按 `max_vx` / `max_wz` 限速 | `gen/cmd_gate.json` |
| 底盘契约 | `cmd_vel` 的 v、w；"不倒车的车发 v = 0" | `docs/CHASSIS_CONTRACT.md` |
| 仿真 | sim2d 差速模型，配置由档案生成 | `modules/simulation/sim2d_dora` |
| 路径格式 | `{"header","goal_id","poses":[{"x","y"}],"error",("reason")}`；读者：RPP、Studio 桥（只用 x、y）、nav_logger | astar README |
| 以前的阿克曼 | 2026-02 的 DORA_NAV 有 `control/vehicle_control/lat_controller`（纯跟踪出转向角，轴距写死 0.5 m）、`lon_controller`（PID）、沿车道和路径点走的规划、mujoco 仿真，底盘是 Adora。**2026-07-17 `fac6f21` 整个删掉了**。是另一种架构（沿录好的路径走、不避障），只能当参考 | `git show fac6f21^:control/vehicle_control/lat_controller/` |
| RoboSense 驱动 | `modules/drivers/rslidar_sdk`，已经编出来；支持 `RSHELIOS_16P`；输出 `XYZI` 或 `XYZITRR`（FLIO v1：每点 x、y、z、强度、相对时间、线号），由 `POINT_CLOUD_FORMAT` 选。**配置路径写死**成 `../modules/drivers/rslidar_sdk/config/config.yaml`（现在配的是 `RSAIRY`），不接受参数 | 驱动 README、`rslidar_dora_node.cpp:86`、`config/config.yaml:10` |
| Helios-16P 的 IMU | **没有**：rs_driver 只给 Airy、E1、Fairy 解析 IMU 包，Helios-16P 的解码器没有；规格页也没列 | `decoder_RSHELIOS_16P.hpp` |
| super_lio | 核心（GPLv3，上游 `23garyd/Super-LIO` `885e9b4`，逐文件比对）的枚举里有 16 线旋转雷达（`LID_TYPE` 有 `VELO16`、`HESAI16`、`LS16`），**但核心里没有任何地方读 `g_lidar_type`**：按雷达类型的预处理在上游的 ROS 外壳里，当初没拷进来；dora 外壳只移植了 Livox 那一套，只读 MID360 格式（`param_loader.cpp:58` 只是加载）。**离不开 IMU**：没有 IMU 不出测量（`data_wrapper.cpp:40`），初始化要 50 个 IMU 样本对齐重力，ESKF 靠 IMU 预测 | `modules/odometry/super_lio_dora` |
| 依赖 super_lio 的节点 | `cloud_to_scan`（`cloud_body`）、`loc_refine`、`loc_trust`、`pose_fuser`（`odom`）、`nav_logger`；hdl 吃 IMU | `apps/tracer/tracer-nav.gen.yml` |
| hdl | 输入格式 `scan_matching.input_format`：`MID360` 或 `XYZI` | `hdl_localization_dora_node.cpp:96` |
| Hunter 协议 | `ugv_sdk`（仓库里在 `modules/chassis/ranger_dora_node/ugv_sdk`）：AgileX V2，0x111 运动命令里阿克曼车用**线速度 + 转向角**（int16，0.001 rad），0x221 反馈里有转向角；和 Tracer 是同一家族的帧 | `agilex_base.hpp`、`agilex_msg_parser_v2.c` |
| Hunter SE 规格 | 820 × 640 × 310 mm，42 kg，最高 4.8 m/s，最小转弯半径 1.9 m（只一个来源），24 V / 30 Ah，CAN；**没查到**：轴距、轮距、最大转向角、转向角是内轮角还是等效中心角、CAN 波特率、命令超时 | Weston Robot、Trossen、RoboSavvy 的页面 |
| Orin 的接口 | `eno1` 192.168.2.50（Tracer 的 Mid-360 在 .158）；WiFi 192.168.1.160（局域网 192.168.1.x）；`can_usb`（Tracer 用的 USB-CAN）；原生 `can0` / `can1`（没起）；现在没有 `/dev/ttyUSB*`；用户 `nvidia` 不在 `dialout` 组 | `ip -br addr` |
| 开机 | `dora-nav` 单元只启动 `apps/tracer` 的生成（收尾文档 §3a：开机脚本还只服务 Tracer） | `apps/tracer/autostart.sh` |

## 目标 / 非目标 / 反目标

**目标**

1. **档案装得下阿克曼和独立 IMU。**
   - `kinematics.type: ackermann`，物理量：轴距、最大转向角（等效单车模型的中心角）、最大倒车速度；最小转弯半径由前两者推出，不单独写。
   - `sensors.imu`：独立 IMU 的驱动、安装位置、单位和参数。Tracer 那种"雷达自带 IMU"（`sensors.lidar.imu_in_lidar`）照旧可用。
   - 由档案推出：雷达到 IMU 的外参、super_lio 和 hdl 的外参、各节点的转弯半径和倒车限速。
2. **会倒车的全局规划。** 新模块 Hybrid-A*：前进、倒车交替，按车体外廓在代价地图上做碰撞检查，用 Reeds-Shepp 曲线收尾，终点带朝向。数据流按 `kinematics.type` 选规划器：差速仍是 `astar_planner`，阿克曼用新的。
3. **路径格式向后兼容地扩展。** 每个点可以带 `yaw` 和 `dir`（+1 前进 / −1 倒车）。只读 x、y 的读者（Studio 桥、nav_logger）不用改。
4. **控制器的阿克曼模式。**
   - 不原地转；曲率限制在 1 / 最小转弯半径以内；
   - 按 `dir` 前进或倒车，换向点先停稳再反向；
   - **预测碰撞跟着 v 的符号**（倒车时往后预测）；四周一圈的停车区保持不变（主控的决定，见设计 §3）；
   - 终点朝向由规划保证，控制器不再原地对正。
5. **安全门和契约允许阿克曼车倒车。**
   - `cmd_gate` 的倒车下限由档案推出；差速车仍是 0，所以 Tracer 不变。
   - `CHASSIS_CONTRACT.md` 加"阿克曼"一节：`cmd_vel` 的 (v, w) 由驱动换算成转向角 δ = atan(L·w / v)，并限幅到最大转向角；v ≈ 0 时不动（转向角可以保持）；倒车限到 −最大倒车速度；停车、撤防、超时、急停的规定和差速车一样。
6. **仿真。** sim2d 加单车模型（轴距、最大转向角，可选转向速率），由档案生成；L2 在 Hunter 场地的地图上跑，包括一个必须三点掉头才能到的目标。
7. **一致性测试认识阿克曼。**
   - L1 的探针指令按档案的转弯半径选（不发做不到的曲率）；
   - 替身的 `motion` 事件加可选字段 `steer`（rad），协议里写明；
   - 新增检查：转向角限幅、倒车不超过下限、v ≈ 0 时不动；
   - `selftest` 加阿克曼的参考驱动和对应的坏驱动，证明新检查抓得住坏驱动、不误伤好驱动；原有的 17 个照样全过。
8. **Helios-16P 接进来。**
   - 驱动描述 `robots/_drivers/rslidar_helios16p.yaml`（用现有的 `rslidar_sdk` 节点）：输出 `XYZITRR`，用主机时钟，IP 和端口取自档案。节点改成从参数读配置路径（不给参数时还是原来的路径），配置由生成器写出。
   - super_lio 的外壳读 `XYZITRR`，**自己实现旋转雷达的预处理**：每个点的相对时间、盲区和距离过滤、`filter_rate` 降采样。做法对照上游 ROS 外壳里的旋转雷达处理。**核心一行不改**，逐文件比对的检查照过。
   - hdl 也读 `XYZITRR`。雷达驱动只出一路点云。
9. **HWT9073-485 的驱动。**
   - 新模块：用 Modbus RTU 经 USB 转 485 轮询，目标 200 Hz、最少 100 Hz；
   - 输出现有的 IMU JSON（加速度单位 g，角速度单位 rad/s），时间戳用主机时钟；
   - 驱动描述 `robots/_drivers/wit_hwt9073.yaml`；
   - 不需要新的系统包（只用 termios）。
10. **场地和地图。** 用 Helios + HWT9073 给这块 3.2 × 4.6 m 的区域建图：用户用遥控器开 Hunter 绕一圈，车不由程序控制。做成 `sites/<场地>/`：点云地图、栅格地图、冷启动位姿。
11. **指南。** `ROBOT_KIT.md`、`CHASSIS_CONTRACT.md`、`ROBOT_PROFILE.md`、`tools/conformance/README.md` 写清阿克曼、独立 IMU、非 Livox 雷达，代理照着就能做 Hunter 套件。
12. **代理生成 Hunter 套件，过 L0–L2。**
    - 代理在自己的 worktree 里工作，那里**拿掉 `docs/superpowers/`**（第二期收尾文档的决定），只给 `ROBOT_KIT.md`、仓库代码和 Hunter 的厂家资料。
    - 代理产出：`robots/hunter_se/robot.yaml`、`kit.yaml`；`robots/_drivers/<驱动>.yaml`；Hunter 底盘驱动模块（加替身和测试）；场地的 `test_goals`；待确认清单。
    - 然后审查员照检查表审。人工改动记数。
13. **实车 L4。** 用户在场，每一步用户说 go：`preflight`、`arm`、`goal`（至少一个要倒车或三点掉头）、`disarm`、`estop`、`release`、`report`。都过了，`kit.yaml` 才写 `claims: 4`。

**非目标**（以后单独做）
- 开机脚本通用化（收尾文档 §3a）。这次 Hunter 的栈手动启动：生成到 `apps/<apps_dir>`，再 `dora up` + `dora start`，步骤写进文档。
- Tracer 和 Go2 的任何改动；Hunter 高速（> 0.5 m/s）、室外、GNSS。
- dorobot-studio 的改动：倒车段在 Studio 里先画成普通路径。
- dora-moveit2 / dorobot 共用硬件描述（另做设计）；URDF / TF 树；多车同时运行。
- 规划器的通用插件机制：这次只按 `kinematics.type` 二选一。

**反目标（做出来也算失败）**
- Tracer 的行为、数据流、节点名、日志有任何变化。判据：
  - golden 测试照过。现有的判法是解析后比较：忽略 `_` 开头的键，允许 1e-6 的差，加上列出的允许差异（`tools/profile/tests/test_golden_dataflow.py`、`ROBOT_PROFILE.md`）；
  - Tracer 的 L2 和 `selftest` 照过。
  
  新参数要能通过 `modules.*` 调，就必须写进模块的默认文件（`ROBOT_PROFILE.md` 的规则），所以 Tracer 生成的配置里会多出这些键。这是允许的，前提是它们的默认值对差速车不起作用，并且在 golden 测试里作为允许的差异列出（主控的决定）。
- 规划器或控制器按车名分支（必须按档案的运动学和参数）。
- 物理量出现第二份来源（比如转弯半径既写在档案里，又写在某个节点的配置里）。
- 代理为了让 Hunter 通过而改了 `tools/`、别的车的文件或共享模块（`ROBOT_KIT.md` 规则 7）。
- 新的或改动的模块引用了 ROS 头文件，或者链接了 `/opt/ros` 下的库（包括 OMPL）。每个新模块都要照现有模块的做法，加一条 ctest 检查（比如 `astar_planner_dora/CMakeLists.txt:18` 那条 grep）；另外检查节点二进制的 `ldd` 里没有 `/opt/ros`。
- 任何测试用到真的 CAN、真的串口或真的雷达，除非是用户在场、说了 go 的实车步骤。
- 车在没有用户 go 的情况下动起来。

## 约束

- Orin，dora 1.1.0，编译和测试的做法同 `~/dora-lab/README.md`；`-j4`，注意温度。不用 dpkg 装包。sudo 要密码，只能由用户在另一个终端执行（建 `vcan0`、把用户加进 `dialout` 或加 udev 规则、改网卡）。
- 只在 `DORA_NAV-hunter` worktree 里改代码。部署的检出 `~/nvme/DORA_NAV` 不动；不推送。代理在自己的 worktree 和分支上。
- super_lio 核心不改（GPLv3，`super_lio_provenance` 检查）。
- 测试端口和名字照一致性工具的规定（`conf-*`，TCP 7452，UDP 19997 / 19995）；实车 `live` 用 UDP 9998。
- `cmd_timeout_s` ≤ 0.5。Hunter 的限速由档案给，建议前进 0.3 m/s、倒车 0.2 m/s（实施者可以更低）。
- HWT9073 的串口用稳定的设备路径（`/dev/serial/by-id/...`），写在档案里。

## 做法（考虑过的）

| 做法 | 是什么 | 取舍 | 结果 |
|---|---|---|---|
| A. 只往前开 | 栅格 A* 加转弯半径的可行性检查；RPP 关掉原地转、限制曲率；驱动把 (v, w) 换成转向角 | 改动最小。但在 3.2 × 4.6 m 里转不过约 30° 以上的弯，目标要挑，只证明了一半 | 不选 |
| **B. 会倒车** | Hybrid-A*（Reeds-Shepp）+ 控制器按方向段倒车 + 契约和安全门允许倒车 + sim2d 单车模型 + L1 的阿克曼检查 | 工作量明显更大；但在小场地里任意朝向都能到，规划器以后别的车也能用 | **用户选了** |
| 恢复 `fac6f21` 删掉的老栈 | 沿录好的路径走的纯跟踪加 PID | 不避障，和现在的导航栈是两套东西，违背解耦 | 排除 |
| 把 Hunter 当差速车 | 驱动硬把 w 换成转向角 | 规划器会规划原地转向，车做不到 | 排除 |

**B 里面 Hybrid-A* 从哪来**（2026-11-26 评估；不依赖 ROS 是用户定的）：

| 来源 | 情况 | 结果 |
|---|---|---|
| **[bmegli/hybrid-a-star](https://github.com/bmegli/hybrid-a-star)** | 从 2020 年的 Nav2 Smac 抽出来，主要是 Apache-2.0（逐文件写明）。有 SE2 的 A* 搜索和多边形外廓碰撞检查（子模块 `footprint-collision-checker`）。不依赖 ROS，但依赖 OMPL（Reeds-Shepp 和 Dubins 的状态空间）、Eigen、Ceres（只有平滑器用）、OpenCV（CMake 里写成必需）。**倒车没有验证过**：示例只用了 Dubins。最后一次提交是 2022-07；只有一个作者；没有测试；CMake 是初步的；找不到路径时抛异常。接口用栅格坐标和角度分箱，路径里没有方向标记 | **用作起点代码**（用户提出，见下） |
| Orin 上已装的 Nav2 Smac（Humble 1.1.20，Apache-2.0） | 维护中，支持 Reeds-Shepp。但头文件引用了 rclcpp、costmap_2d_ros、tf2，库也链接了 rclcpp、nav2_costmap_2d、OMPL | 依赖 ROS，不能用；只在排查 bug 时对照它的源码 |
| 完全自己写 | 不受别人的代码约束，但搜索、启发式、碰撞检查都要从头写和调 | 备选：试验证明 bmegli 的倒车用不了时再选 |

用法（实施者照做，细节自定）：
- 把 bmegli 的核心（`a_star`、`node_se2`、`collision_checker` 和 `footprint-collision-checker`）拷进新模块的 `core/`。写 `PROVENANCE.md`，记上游提交和每个文件的许可证；改动列清楚，像 super_lio 那样。
- **去掉 OMPL：** 拷一份 Reeds-Shepp 曲线的实现（比如 OMPL 的 `ReedsSheppStateSpace`，BSD，几百行，也记进 `PROVENANCE.md`），换掉对 `ompl::base` 的依赖。去掉 Dubins、平滑器、Ceres、OpenCV。
- **补上：**
  - 米制位姿和本仓库栅格之间的适配；
  - 按相邻两点推出 `yaw` 和 `dir`；
  - 把异常接住，变成"没有路径"并报理由；
  - 搜索的节点数和时间上限；
  - 不依赖 ROS 的 ctest 检查；
  - 单元测试：直行；转 90°；掉头；没有解；每段曲率不超过 1 / 最小转弯半径；有倒车段。
- 对照 Orin 上 Humble 版 Smac 的源码（`/opt/ros/humble/include/nav2_smac_planner/`），看 2020 年以后修过哪些 bug，特别是 analytic expansion 和 Reeds-Shepp。只看源码，不链接。

## 设计

### 1. 档案

```yaml
kinematics:
  type: ackermann
  wheelbase: <m>                 # 待确认（手册或实测）
  max_steering_angle: <rad>      # 等效中心角；最小转弯半径 = wheelbase / tan(max_steering_angle)
  max_linear: 0.3
  max_reverse: 0.2               # 新：倒车限速；差速车不写（= 0，不倒车）
  max_angular: <rad/s>           # 阿克曼车由 max_linear 和转弯半径推出时不写（实施者定）
sensors:
  lidar:
    driver: rslidar_helios16p
    mount: {xyz: [...], rpy: [...]}
    network: {nic: eno1, host_ip: 192.168.2.50, lidar_ip: <改好的 Helios IP>, msop_port: 6699, difop_port: 7788}
  imu:                           # 新：独立 IMU；没有这一项时用 sensors.lidar.imu_in_lidar（Tracer）
    driver: wit_hwt9073
    mount: {xyz: [...], rpy: [...]}   # 相对 base_footprint
    accel_unit: g
    params: {port: /dev/serial/by-id/<...>, baud: <...>, slave_id: <...>, rate_hz: 200}
```

- 字段名和细节由实施者定，但每个物理量只写一处。
- 规则：差速车写了 `wheelbase` 之类的阿克曼字段就报错，阿克曼车缺字段也报错。
- Tracer 的档案和 golden 不变。

### 2. 规划器

- 新模块（名字由实施者定，比如 `modules/planner/global_planner/hybrid_astar_dora`）。
- 输入输出和 `astar_planner` 一样：扫描、地图、位姿、目标、取消 → `path`。
- 路径格式扩展：每个点带 `yaw`、`dir`。
- 搜索：状态是 (x, y, yaw)，按栅格和角度分箱；运动基元是前进、倒退各配左满舵、直行、右满舵；代价里有倒车、换向、转向的惩罚。启发式取下面两者的较大值：
  - 有障碍的二维距离；
  - 没有障碍的 Reeds-Shepp 距离。
- 每隔若干次展开，试一次 Reeds-Shepp 直接连到终点。碰撞按档案的外廓加余量检查。
- 地图很小，1 Hz 重规划没有问题；搜索要有时间和节点数上限，超了就报错，不卡住。
- 单元测试：直行；需要三点掉头的目标；没有解的目标；路径上任何一段的曲率都不超过 1 / 最小转弯半径。
- 生成器按 `kinematics.type` 选规划器节点，下游接线跟着变。Tracer 的数据流 golden 照过，节点名和接线都不变。

### 3. 控制器（RPP 的阿克曼模式）

- 由档案推出：关掉原地转；曲率上限是 1 / 最小转弯半径；允许倒车，限速 `max_reverse`。
- 按路径的 `dir` 分段跟踪。到换向点先停稳（速度到零、停够一小段时间）再反向。
- **安全项（主控的决定，用户可以改）：**
  - **四周一圈的停车区保持现状**（车体外扩 0.10 m，任何方向的点都算）。不改成只看运动方向的一侧：那样车后有东西时还会往前开，车前有东西时还会倒车。
  - **预测碰撞 `collisionAhead` 跟着 v 的符号**：倒车时往车后预测。
  - 阿克曼车去掉输出上的 `max(0, v)`，改成限在 [−`max_reverse`, `max_linear`]。
  - 规划器的碰撞余量要考虑这一圈：靠墙走和多点掉头时，车体四周都要留出 0.10 m 再加余量，否则一停就走不了了。
  - 这些都要有单元测试：倒车时车后有障碍要停；倒车时车前有障碍（在停车区外）不影响；四周停车区里有点时，前进和倒车都停。
- 差速车的行为不变（Tracer golden）。
- 差速车的行为不变（Tracer golden）。

### 4. 安全门和契约

- `cmd_gate` 的 v 下限由档案推出：差速车是 0（现在的行为），阿克曼车是 −`max_reverse`。
- `CHASSIS_CONTRACT.md` 加"阿克曼"一节，内容见目标 5。另外写明：
  - 转向角是等效中心角还是内轮角，换算由驱动负责；
  - 转向执行有延迟，停车判据仍然只看速度。

### 5. 仿真

- sim2d 按 `kinematics.type` 用单车模型：位姿按 (v, δ) 积分，δ 限幅，可选转向速率。
- 输入仍然是 `cmd_vel`，由仿真自己按 δ = atan(L·w / v) 换算，和真驱动一样。
- `sim2d.json` 由档案生成。

### 6. 一致性测试

- L1：探针的运动指令按档案选，保证曲率可行；`C3.*` 对阿克曼车改用转向角的等价判据。
- 新增检查（编号由实施者定）：
  - 超限曲率的指令，硬件收到的转向角被限住；
  - 倒车不超过 −`max_reverse`；
  - v ≈ 0、w ≠ 0 时不动。
- 替身协议：`motion` 事件加可选字段 `steer`。
- `selftest`：加一个阿克曼参考驱动和替身，以及若干坏驱动（比如不限转向角、倒车超速）。判法和现有 17 个一样：被它对应的那组检查抓到才算，只因为前提不成立而失败的不算（`conflib/selftest.py` 的 `selftest_verdict`）。原有的 17 个照过。用例总数和文档跟着改。参考驱动用什么协议，见"代理生成套件"一节。
- L2：S2 的目标来自场地的 `test_goals`，其中至少一个必须三点掉头才能到。

### 7. 传感器和定位

- Helios：驱动描述 `rslidar_helios16p.yaml`。`lidar_type: RSHELIOS_16P`，`POINT_CLOUD_FORMAT=XYZITRR`，使用主机时钟，IP 和端口取自档案。`rslidar_dora_node` 改成从参数读配置路径（不给时用原来的路径，Tracer 不用这个节点，不受影响），生成器写出 `gen/lidar.json` 之类的配置。
- super_lio 外壳：新增读 `XYZITRR`，按格式头区分，MID360 的读法不变。外壳自己做旋转雷达的预处理：每个点的相对时间换成核心要的时间偏移，盲区和距离过滤，`filter_rate` 降采样。核心不读 `g_lidar_type`，设它没有用。外参 `lidar_imu` 和 `odom_robo` 由 `sensors.lidar.mount`、`sensors.imu.mount` 推出。
- hdl：`input_format` 加 `XYZITRR`。IMU 接 WIT 驱动的输出。
- WIT 驱动：
  - 用 Modbus RTU 读加速度和角速度寄存器（寄存器表按手册）；
  - 时间戳取收到应答的主机时间（实施者可以减去半个往返时间）；
  - 出错时计数并报警，不让节点崩掉；
  - 单元测试用伪终端（pty）扮演传感器；
  - 驱动描述里写开机要等的条件：串口设备存在。如果需要新的等待类型，由实施者加。
- 下游（`cloud_to_scan`、`loc_refine`、`loc_trust`、`pose_fuser`）不改。

### 8. 场地和建图

1. 用户用遥控器开 Hunter，在区域里慢速绕一两圈；车不由程序控制。
2. 数据流：Helios + HWT9073 + super_lio（存地图）。不用 Hunter 的 CAN。
3. 用现有工具做栅格地图（`tools/map_trans`、`tools/pgm_editor` 或 hdl_graph_slam，实施者选），做成 `sites/<场地>/`，记下冷启动位姿。
4. 车停着和遥控慢开时，各检查一次定位：hdl + super_lio 的可信度、TRACKING。

### 9. 代理生成套件（用户选了"严格"）

目的是证明"新车只靠指南就能接进来"，所以代理拿不到任何替它做好的 Hunter 专属东西。

- **代理的 worktree：** 从框架做完的提交开出，拿掉：
  - `docs/superpowers/`（第二期收尾文档的决定）；
  - 阶段 1–2 用的传感器档案（见下）。
- **代理拿到的：**
  - `ROBOT_KIT.md` 和仓库代码，包括框架和两个传感器驱动；
  - 场地（地图、冷启动位姿），这是场地的东西，不是车的；
  - Hunter 厂家的**原始**资料：
    - Hunter SE 用户手册（PDF）；
    - [agilexrobotics/agx_sdk](https://github.com/agilexrobotics/agx_sdk)（用户给的 AgileX CAN SDK）；
    - 仓库里已有的 `ugv_sdk`（`modules/chassis/ranger_dora_node/ugv_sdk`）；
  - 一张**用户量出来的硬件事实表**：车的尺寸，雷达和 IMU 的安装位置，Helios 的 IP 和端口，IMU 的串口路径和 Modbus 地址，Hunter 接的 CAN 口。只写量到的值，不写解读。
- **代理拿不到的：** 我们在阶段 0 得出的**解读**：转向角是内轮角还是中心角、协议版本、使能帧、命令超时、遥控接管怎么报、轴距和最大转向角的出处。这些写成单独的文件，放在代理的 worktree 之外，作为**审查员核对的标准答案**。
- **阶段 1–2 的传感器档案：** 起一个中性的名字（比如 `robots/sensor_rig_helios_wit/`），只在我们的分支上，用来调传感器和建图。代理的 worktree 里删掉它；代理自己写 `robots/hunter_se/`。
- **selftest 的阿克曼参考驱动和替身用自编的假协议，不用 AgileX 协议**。比如在 vcan0 上用一组和 AgileX 不同的帧 ID 和编码，写在测试工具自己的目录里，并注明"这是测试协议，不对应任何真实硬件"。这样仓库里没有现成的 Hunter 驱动。
- **代理负责：** Hunter 档案、`kit.yaml`、底盘驱动（新模块；可以参考 `tracer_dora_node` 和两个 SDK，但不改它们）、驱动描述、替身和测试、场地的 `test_goals`、待确认清单。
- **代理不负责：** 框架（上面 1–8）和两个传感器驱动。我们先做好，写进指南。
- 代理做到 L0–L2 和 `selftest` 全过。然后审查员照检查表审，并对照标准答案。人工改动记数，写进进度文档。

### 10. 实车

1. **准备，只读，用户操作：** 改 Helios 的 IP；插上 USB 转 485、加 `dialout` 或 udev 规则；接 Hunter 的 CAN（用哪个适配器，用户定）；Orin 装上 Hunter。
2. **轮子离地的台架**（如果能把车架起来）：用户说 go，发很小的速度和转向，看方向和符号对不对、停车对不对。
3. **L4：** 用户在场，遥控器在手，区域清空，每一步用户说 go。`live` 的步骤同 Tracer（`live estop` 要求车撤防并且静止）。目标里至少一个要倒车或三点掉头。
4. 结束：撤防；Hunter 的栈停掉；Orin 的开机设置恢复到用户要的状态。

### 11. 运维（Orin 在两台车之间）

- 这台 Orin 装到 Hunter 上的时候，Tracer 没有电脑。`dora-nav` 单元开机会去等 Mid-360（等 15 分钟后失败）。
- 建议：实验期间，经用户同意，`systemctl --user disable --now dora-nav`；实验结束再 `enable`。部署的检出不动。
- Hunter 的栈手动起停，命令写进文档。

## 分阶段（细节交给计划）

| 阶段 | 内容 | 做完的判据 |
|---|---|---|
| 0 准备 | 拿到 Hunter SE 手册；核实下面"待确认"；接好硬件（用户）。**先做可行性试验**：在 3.2 × 4.6 m 的空栅格里，用 Hunter 的外廓和转弯半径，规划转 90° 和掉头 | 待确认清单里阻塞后续阶段的项有答案；知道这块场地里能做哪些动作、要换向几次。做不到的话，先和用户调整场地或目标，再往下做 |
| 1 传感器 | WIT 驱动、Helios 驱动描述、`sensors.imu`、super_lio 和 hdl 读 `XYZITRR` | 单元测试过；车上实时数据：IMU ≥ 100 Hz，点云 10 Hz，super_lio 静止时不漂；Tracer golden 不变 |
| 2 建图 | 遥控建图，做成场地 | 场地能加载；静止和遥控时定位可信 |
| 3 阿克曼框架 | 档案、Hybrid-A*、RPP 阿克曼模式、`cmd_gate`、sim2d、契约、一致性检查、`selftest`、指南 | 全部单元测试和 ctest 过；Tracer golden、Tracer L2、`selftest` 照过；一份临时的阿克曼测试档案（放在 scratch，或者测完删掉；做法同 2026-11-26 复测报告第 9 节的变体车 `tracer_vara`），用阿克曼参考驱动，过 L0–L2，包括三点掉头 |
| 4 代理生成套件 | 简报、生成、审查 | Hunter L0–L2 过，没有 SKIP；`selftest` 过；审查过 |
| 5 实车 | 台架、L4 | `live report` 到 L4 |
| 6 收尾 | 报告、进度文档、Orin 恢复 | 用户确认 |

## 待确认（实施者查手册或实测，不要编；结果进"标准答案"，不给代理）

0. **Hunter SE 讲哪一版协议。**
   - `agx_sdk` 是 2020 年的 `wrp_sdk`，它的 Hunter 代码是老协议：速度和转向编码成最大值的百分比（int8）。
   - `ugv_sdk` 支持 V1 和 V2；V2 的转向角是 int16，单位 0.001 rad。
   - 做法：Hunter 上电，在它的 CAN 上**只听不发**（`candump`，500 kbit/s），看反馈帧的 ID 和编码。做之前问用户。
   - 两个 SDK 都没写明支持 SE。`agx_sdk/docs/` 里的 `HUNTER_UserManual_v1.2.6_S.pdf` 是不是 SE 的手册，要打开确认。
1. Hunter SE：轴距、轮距、最大转向角；0x111 的转向角是内轮角还是等效中心角；CAN 波特率（AgileX 一般 500 k）；进入 CAN 控制要不要发使能帧（Tracer 是 0x421）；固件的命令超时；遥控接管怎么报（0x211 的 control_mode）；有没有实体急停；最低有效速度（死区）；倒车有没有限制。
2. Helios-16P：确认没有 IMU；改 IP 的方法（网页或 RSView）；安装位置。
3. HWT9073-485：Modbus 地址、波特率、寄存器表、最高能轮询到多少 Hz、坐标轴方向。
4. 场地：3.2 × 4.6 m 的四周是墙还是开放的（决定地图和代价地图的边界）；有没有固定的障碍。
5. Hunter 的 CAN 接哪个适配器（借 Tracer 的 `can_usb`，或者另一个）。

## 主控替用户做的决定（用户读设计时请检查）

1. **停车区：** 保持四周一圈（车体外扩 0.10 m）；只有预测碰撞跟着 v 的符号；阿克曼车的 v 限在 [−`max_reverse`, `max_linear`]（设计 §3）。
2. **"Tracer 不变"的判据：** golden 照现有的判法（解析后比较）通过，Tracer 的 L2 和 `selftest` 通过。新参数写进模块的默认文件，对差速车不起作用，并在 golden 里列为允许的差异（反目标一节）。
3. **selftest 的判法：** 和现有 17 个一样（设计 §6）。
4. **Hybrid-A*：** 把 bmegli 的核心拷进来；拷一份 BSD 许可的 Reeds-Shepp 换掉 OMPL；去掉 Ceres、OpenCV 和平滑器。如果试验证明它的倒车用不了，改成自己写（做法一节）。
5. **两个传感器驱动（Helios、WIT）算框架**，由我们做，不由代理做：档案要先能描述非 Livox 雷达和独立 IMU，而指南现在还没写传感器驱动的套件流程。
6. **WIT 驱动用 C++**（轮询时序更稳），只用 termios。
7. **hdl 也读 `XYZITRR`**，雷达驱动只出一路点云。
8. **开机脚本通用化不做**（非目标）；Hunter 的栈手动起停。实验期间，经你同意后 disable Tracer 的 `dora-nav`，结束后 enable（设计 §11）。
9. **Hunter 限速：** 前进 0.3 m/s，倒车 0.2 m/s。
10. **Helios 的 IP** 改到 192.168.2.x，接 eno1，避开 192.168.1.x 的局域网。
11. **阶段 0 先做可行性试验**：Hunter 在 3.2 × 4.6 m 里能做哪些动作。
12. **CAN 只听不发的检查**确定协议版本，做之前问你。

## 留给实施者

模块和字段的名字；Hybrid-A* 的分辨率、角度分箱、代价权重、时间上限；换向时停多久；WIT 驱动用 C++ 还是 Python（建议 C++，轮询时序更稳）；建图用哪个工具；新检查的编号；L1 探针的具体指令值；简报的写法（参照第二期）。
