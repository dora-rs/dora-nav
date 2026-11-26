# 第二期设计：Go2 套件（opt5）

日期：2026-11-26。在 opt5 上和用户逐节确认。上一期：`2026-11-25-robot-kit-conformance-design.md`（§10 是第二期的目标）；交接：`../plans/2026-11-26-phase2-go2-handoff.md`。

## 1. 目标和验收

用第二台、完全不同的车证明解耦：生成代理只拿 `docs/ROBOT_KIT.md`、本仓库和 Go2 资料，生成 Go2 套件，在替身和仿真上过 L0–L2。

验收：

- Go2 套件 `run.py check --robot go2_mid360 --site garage_20261121_opt5 --level 2` 退出码 0，`level: L2`，没有 FAIL、没有 SKIP；连跑 3 次都通过。
- Tracer 的 L0–L2 和 `run.py selftest`（17/17）在 opt5 上仍然全绿。
- **共享代码不动**（用户 2026-11-26 定）：套件只新增 `robots/go2_mid360/`、`robots/_drivers/go2_twist.yaml`、`modules/chassis/go2_twist_dora/`、模型、`kit.yaml`，加顶层 `CMakeLists.txt` 里一行 `add_subdirectory`。`tools/`、`profile_lib`、别的模块、别的车、`apps/`、dora 都不改。生成代理需要改共享代码时停下报告，商量后再改，并计入人工改动。
- 另一个审查代理按 `ROBOT_KIT.md` 的审查员检查表审过。
- 人工改动逐处记录（位置、原因），作为下一版 `ROBOT_KIT.md` 的依据。

不在本期：开机脚本通用化、Go2 的 L4（之后另出计划，每一步让车动都要用户说 go）。

## 2. 已定的决定

| 决定 | 理由 |
|---|---|
| 驱动走 **C 方案**：C++ Dora 节点 `go2_twist_dora_node`，进程内嵌 rclcpp（ROS Humble、`rmw_cyclonedds_cpp`），直接发 `/api/sport/request` | 见 §3。Go2 运动板只认 DDS Security；dora 的 ros2-bridge（ros2-client / RustDDS）没有开 security，开了也要 fork RustDDS 并验证它和 Cyclone 的安全互通；rclpy 不能放进 Dora 节点（dora-rs 1.1.0 的 wheel 是 `cp311-abi3`，Humble 的 rclpy 是 Python 3.10） |
| 不用 DDDMR 的 `go2_twist_bridge` | 30 行，没有命令超时；零指令发 BalanceStand 而不是 StopMove；停车路径跨两个进程，L1 只能测一半 |
| opt5 继续用 dora 1.1.0；交接文档 §6 第 2 步（编 dora main、ROS2 冒烟测试）取消 | C 方案不用 dora 的 ros2-bridge；和 Orin 同版本，少一个变量 |
| 今天查明的事实写成《Go2 硬件链路简报》，作为 Go2 资料交给生成代理，不算人工改动 | 硬件事实属于"资料"；方案选择是用户的决定，不让代理重新摸索（它很可能走回 ros2-bridge，或想在真车上试探） |
| 生成之前和用户在 Go2 上做一次只读观察（§6） | 把简报里的"未知"尽量变成事实，替身才能照真实硬件写 |
| 故障判定用白名单：观察到的正常 `(mode, error_code)` 以外都算 `base_fault` | 宁可误停，不漏停 |

## 3. Go2 运动板的事实（2026-11-25/26 在 opt5 上只读查明）

- 话题（domain 0，网卡 `enP4p65s0`，Go2 `192.168.123.161`）：**没有 `/cmd_vel`**。有 `/api/sport/request`、`/api/sport/response`（`unitree_api/msg/Request`、`Response`）、`/api/sport_lease/*`、`/api/robot_state/*`、`/lf/sportmodestate` 和 `/sportmodestate`（`unitree_go/msg/SportModeState`）、`/lf/lowstate`、`/utlidar/robot_odom`（`nav_msgs/Odometry`）、`/wirelesscontroller`（`unitree_go/msg/WirelessController`：`lx ly rx ry keys`）。
- `/lf/sportmodestate` 20 Hz（间隔 0.040–0.060 s）。站立静止时 `mode 0`、`gait_type 0`、`body_height 0.319`、`error_code 100`（含义未知）。
- sport API 编号（`go2_twist_bridge/include/sport_model.hpp`）：1002 BalanceStand、1003 StopMove、1008 Move（参数 JSON `{"x","y","z"}`）等。
- `unitree_api/Request`：`header{identity{id, api_id}, lease{id}, policy{priority, noreply}}`、`string parameter`、`uint8[] binary`。
- **DDS Security**：Go2 的 18 个参与者里 17 个开安全（只有 `sbus_handle` 明文）：
  - 认证 `DDS:Auth:PKI-DH:1.0`，证书和私钥 RSA-2048（私钥 PKCS#1）；
  - 权限插件加载，但 governance / permissions / 权限 CA 都为空，握手里权限文档长度 0（等于通过认证就全部允许）；
  - 参与者安全属性 `0x80000006 / 0x80000006`（发现和心跳加密）；话题（如 `rt/lf/sportmodestate`）`0x8000007c / 0x80000003`（报文和负载加密，没有读写访问控制）。
- 不带安全的参与者只看得到 9 个话题，收不到 `/lf/sportmodestate`，也看不到运动服务。
- 证书每次 Go2 开机都可能变：先 `deployment/opt5/refresh-certs.py`（只读，SSH `cat` 三个文件到 `go2_ws/dds/`），再起任何 ROS 节点。opt5 的安全配置：`~/Public/go2_project/go2_ws/dds/cyclonedds_secure.xml`（网卡 `enP4p65s0`）。
- opt5 网络：`enP4p65s0` 192.168.123.101/24 连 Go2；`enP3p49s0` 192.168.2.50/24 加 192.168.123.102/32 连 Mid-360（192.168.123.20）。
- Go2 一侧没有命令超时可配：进程被杀后 Go2 继续执行最后一条 Move（交接文档的结论；还没在车上验证）。

## 4. 驱动 `go2_twist_dora_node`

位置 `modules/chassis/go2_twist_dora/`（C++，用 Dora C++ API，结构参照 `tracer_dora_node`）。

**结构**：主线程跑 Dora 事件循环（`cmd_vel`、`arm`、`estop`、`tick` 20 ms；输出 `state`、`odom`）。后台线程跑 rclcpp 单线程 executor，只收发。两边通过加锁的共享状态交换。安全判断都在主线程的 tick 里。

**配置**（`chassis.json` 由驱动描述的 `config:` 生成）：

- 链路参数（`required_params`，档案 `chassis.params` 给实车值）：`dds_domain`（实车 0）、`cyclonedds_config`（实车 = 带安全的 XML）。
- 节点在 `rclcpp::init` 之前按配置自己设 `CYCLONEDDS_URI`、`RMW_IMPLEMENTATION`（以及 §5 小试验证明需要的 `AMENT_PREFIX_PATH` 等），domain 用 InitOptions 传。节点块的 env 不写链路值（guard 按整词比较数字，实车 `dds_domain: 0` 时节点块里单独的 `0` 会被拒）。
- 默认值：`cmd_timeout_s` 0.4、`link_fresh_s` 0.3、`base_silent_s` 0.6、`stop_hold_s` 0.5；`max_v`、`max_w` 从档案的 `kinematics` 派生。

**发给 Go2**（`/api/sport/request`）：

- 武装、指令新鲜且非零：每个 tick 发 Move 1008，`{"x":v,"y":0,"z":w}`，v、w 按 ±max 限幅；后退指令绝不变成前进（C3）。
- 武装、指令为零：Move(0, 0, 0)。
- 武装中命令超时或链路不新鲜：只要还武装，每个 tick 发 StopMove 1003（契约第 2 条）。
- 要停车（撤防、急停、`base_silent`、`base_fault`、上游断开、退出）：`stop_hold_s` 内每个 tick 发 StopMove，之后不再发（不和遥控器、App 抢话题）。`rc_override`：只发 3 个 tick（操作员已经接管，不盖掉遥控指令）。急停 = 停止行走、原地站稳，不发 Damp 之类让车趴下的指令。
- 开机：第一次看到新鲜的上报、状态可行走、遥控器没人操作时，发 `stop_hold_s` 的 StopMove（只一次，仍报撤防），停下崩溃前那个进程留下的 Move。`base_silent` 后上报恢复时的补发和开机这一次，遥控器有人操作时都跳过。
- （上面三条是 2026-11-26 审查后用户定的：审查 H1、M1、M3，见进度文档第 10 节。原来是"所有停车路径都发 `stop_hold_s` 后静默、开机不发"。）
- 退出（Dora Stop、SIGTERM、SIGINT）：先连发几帧 StopMove，确认发布出去，再 shutdown。

**从 Go2 读**：

- `/lf/sportmodestate`：链路新鲜度、故障（白名单，§6）、`odom`（位置、速度、IMU 四元数；坐标系 `go2_odom` → `go2_base_footprint`，避开 Super-LIO 的名字）。
- `/wirelesscontroller`：摇杆超死区或有按键 = 遥控接管（发布规律按 §6 观察结果）。
- `/lf/lowstate` 的 BMS 电量：观察确认有值才用，作为 `low_battery`。

**拒绝武装**：反馈不新鲜、故障、遥控在操作、不在可行走的模式 → `arm_refused:<原因>`。

**自己撤防**（1.0 s 内）：`base_silent`、`rc_override`、`base_fault`、`upstream_lost`，reason 互不相同。

**`state`**：变化时立即发，平时每 0.1 s；附带 `mode`、`gait_type`、`error_code`、`feedback_age_s`。

**剩余风险**（写进简报和 L4 清单）：Go2 一侧没有命令超时，节点被 SIGKILL 时 Go2 会继续执行最后一条 Move；Move 停发后的行为和 StopMove 的实际效果只能在 L4 由用户说 go、短距离慢速验证；L4 期间用户手持遥控器兜底。

## 5. 替身和 L1

位置 `modules/chassis/go2_twist_dora/double/`：

- `fake_go2_twist.py`（2026-11-26 按 `ROBOT_KIT.md` 的命名改，原来写的是 `fake_go2.py` / `FakeGo2`）：`FakeHardware` 只有逻辑，不 import ROS，用系统 `python3 -m pytest` 测；`main()` 做 I/O（rclpy 加 stdin/stdout JSON 协议，`ROBOT_KIT.md` §3c）。
- `run_fake_go2.sh`：`double.program` 指向它（不是 `.py`，L1 把它当可执行文件直接运行）。清掉 venv 变量，source `/opt/ros/humble` 和 go2_ws 的 install，`exec /usr/bin/python3 fake_go2_twist.py "$@"`。原因：L1 用当前的 `python3`（dora 的 3.11 venv）跑 `.py` 替身，rclpy 只在系统 3.10 上。
- `cyclonedds_lo.xml`：只开 `lo`、不开组播、`Peers` 只有 `127.0.0.1`、不带安全。驱动和替身共用。
- 测试：`double/tests/test_fake_go2_twist.py`。

`double:` 块：`bind.params: {dds_domain: 77, cyclonedds_config: <仓库内 cyclonedds_lo.xml>}`；`requires: []`；`args` 里不出现单独的 `0`；`events`：`base_silent`、`rc_override`、`base_fault`；`not_ready`：`no_feedback`（BMS 有值再加 `low_battery`）。

替身模拟 Go2：

- 订阅 `/api/sport/request`：Move 上报 `motion{v:x, w:z}`，StopMove 上报 `motion{v:0, w:0}`，其他 api_id 记录、不算运动。
- 按收到的速度积分位姿，20 Hz 发 `/lf/sportmodestate`（有 BMS 时也发 `/lf/lowstate`）。
- `base_silent`：停发所有状态；`rc_override`：发 `/wirelesscontroller` 摇杆偏移；`base_fault`：置观察确认的故障字段；`no_feedback`：一开始就不发；`low_battery`：电量置低。
- 不检查驱动做得对不对，只记录收到的指令。

L1 预期：C1–C11 全部演练，没有 SKIP，不需要例外。审查员在运行中用 `ss -tunap` 确认套接字只在回环上。

**先做的小试验**（计划第一步，同第一期 §13 的做法）：dora 启动一个最小 C++ 节点，内嵌 rclcpp，init 前自己设好环境变量，在 `lo`、domain 77 发一条 Request，rclpy 收到。证明 rclcpp 在 dora-lab 去掉 ROS 变量的环境里能找到 rmw 和 typesupport。不通就在驱动描述的节点块 env 里显式写 ROS 路径（仍在套件内）。

## 6. 只读观察（生成之前，用户在场，约 15 分钟）

只订阅，不向 Go2 发任何东西；状态变化由用户用遥控器或 App 操作。

| 观察 | 用户做什么 | 决定什么 |
|---|---|---|
| 基线 30 s | 不动（站立） | 正常时 `mode`、`gait_type`、`error_code`；BMS 有没有值；`/wirelesscontroller` 平时发不发 |
| 遥控器 | **Go2 趴下时**按键、推摇杆（不让它走） | `/wirelesscontroller` 什么时候发、值的范围 → `rc_override` 判定 |
| 模式切换 | 遥控或 App 让它趴下、再站起 | 哪些 `mode` 可以武装、哪些不能动 |

结果写进简报；弄不清的在简报里标"未知"并进待确认清单。`max_angular`（暂沿用 0.6）、Move 停发后的行为、StopMove 的效果要车动才知道，放到 L4。

## 7. 档案、模型、L2

- `chassis.params`：`dds_domain: 0`；`cyclonedds_config: /home/demo/Public/go2_project/go2_ws/dds/cyclonedds_secure.xml`；删 `cmd_vel_topic`。
- 雷达网络按 opt5：`nic: enP3p49s0`、`host_ip: 192.168.123.102`。
- `modules.astar_planner.replan_period_s: 1.0`（否则 `path_timeout_s` 2.5 会结束每个目标，第一期记下的）。
- `min_linear: 0.2` 沿用 DDDMR 实测。
- 模型：go2_ws 里那份 `go2_description` 的许可是 "TODO"，不用。用 Unitree 官方 `unitree_ros` 的 `go2_description`（BSD-3）：躯干和四腿按站立姿态拼合、减面、转 GLB，≤ 4 MiB，写 `NOTICE.md`。转不成就先不放模型（可选项，`static.model` 无模型也 PASS），记为遗留。
- L2：场地 `garage_20261121_opt5`（opt5 的地图路径，现有 `test_goals`），sim2d 用 Go2 轮廓和限速；预期 S1–S3 全过，`robot_id` 是 `go2`。

## 8. 过程

1. 修好 opt5 上 Tracer `selftest` 的 `sim_robot_id`（现在稳定退出码 2：仿真数据流里所有节点都没能向 dora daemon 注册；同时段的 L2 通过）。原因在 `tools/conformance/` 时属于第一期的缺陷，修之前告诉用户，不计入 Go2 的人工改动。
2. 小试验（§5）。
3. 只读观察（§6），写简报。
4. 生成代理：单独的 worktree，输入 = `ROBOT_KIT.md` + 本仓库 + Go2 资料（含简报）。产出套件，自己跑 L0–L2 和替身测试。不连 Go2、不让 Go2 动、不用 sudo；要改共享代码就停下报告。
5. 审查代理：拿套件 diff、`ROBOT_KIT.md`、契约，按审查员检查表逐条核对，重点看替身有没有捷径、停车路径。
6. 复核：L0–L2 连跑 3 次，`selftest` 17/17，单元测试全过；人工改动记录写进进度文档。
7. 之后另出计划：开机脚本通用化，Go2 的 L4。

## 9. 风险

| 风险 | 应对 |
|---|---|
| rclcpp 在 dora 启动的节点里找不到 rmw / typesupport | §5 小试验先做；不行就在节点块 env 写路径 |
| 替身照驱动写，而不是照硬件 | 简报只写观察到的事实；审查代理专门查 |
| 故障或遥控的判定和真车不符 | 白名单保守判定；L4 前由用户复核观察记录 |
| Go2 一侧没有命令超时 | 驱动主动 StopMove；L4 短距慢速、用户手持遥控器 |
| L1 误连真车 | 链路键绑到 `lo` 和 domain 77；guard；`ss -tunap` 复核 |
| 每次开机证书变化 | 简报和 L4 清单写明：先刷证书再起节点 |
