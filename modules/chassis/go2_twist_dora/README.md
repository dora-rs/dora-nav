# go2_twist_dora

Unitree Go2 底盘节点（驱动 `go2_twist`，`robots/_drivers/go2_twist.yaml`），守 `docs/CHASSIS_CONTRACT.md`，按差速车用（只发 `linear.x`、`angular.z`）。C++ Dora 节点，进程里内嵌 rclcpp（ROS Humble、`rmw_cyclonedds_cpp`），直接发 Go2 运动服务的 `/api/sport/request`，直接订阅它的状态话题。**上电不武装**：启动后只听，不发任何请求，收到显式 `arm` 才发。

Go2 的事实（话题、QoS、`error_code` 的含义、遥控器怎么上报）全部来自《Go2 硬件链路简报》`~/Public/go2_project/docs/go2-hardware-link-brief.md`（2026-11-26 只读观察）。方案（C 方案：rclcpp 在节点里，不用 dora ros2-bridge、不用 rclpy、不用 DDDMR 的 `go2_twist_bridge`）是用户定的，见 `docs/superpowers/specs/2026-11-26-phase2-go2-kit-design.md`。

## 结构

| 文件 | 内容 |
|---|---|
| `src/go2_core.{h,cpp}` | `Go2Core`：契约逻辑（武装、限幅、超时、停车、自己撤防），只经 `SportLink` 收发，不认识 ROS |
| `src/sport_link.h` | 接口：`sendMove(vx, vy, wz)`、`sendStopMove()`、`feedback()`；API 编号 1008 Move、1003 StopMove |
| `src/ros_sport_link.{h,cpp}` | `RosSportLink`：rclcpp 实现。后台线程只收发：回调把最新上报存进加锁的 `Feedback`；发布在 Dora 主线程 |
| `src/go2_twist_dora_node.cpp` | Dora 事件循环（主线程）：`cmd_vel` / `arm` / `estop` / `tick`，输出 `state`、`odom` |
| `config/go2_twist_default.json` | 驱动的中性默认配置：没有链路（`dds_domain`、`cyclonedds_config`），没有限速（`max_v`、`max_w` 是 `null`，只从档案来） |
| `test/test_go2_core.cpp` | GTest（假 `SportLink`），23 条 |
| `double/` | 一致性测试的硬件替身：假 Go2 运动服务，见下面"替身" |

安全判断都在主线程的 tick 里（`Go2Core::tick`）；rclcpp 线程不做判断。

## 状态机（`Go2Core`）

- **disarmed：** 不发 Move。只有两串 StopMove 例外，见下面"开机"和"失联后"。
- **arm：** 先检查：`/lf/sportmodestate` 0.3 s 内收到过（`link_fresh_s`）、没人在操作遥控器、Go2 在可行走状态（`(mode, error_code)` 在白名单里：观察到的只有 `(0, 100)`）、0.6 s 内收到过 `/lf/lowstate` 且 `soc` ≥ 20 %、没有急停。不满足就拒绝，理由 `arm_refused:<原因>`（`no_feedback`、`rc_active`、`not_walkable`、`no_battery_state`、`low_battery`、`estop`、`stopping`）。武装时**不发任何请求**：节点从不切换 Go2 的模式，Go2 必须已经站着、处于 100。
- **armed：** 每 20 ms 一条。指令新鲜（≤ `cmd_timeout_s` 0.4 s）且上报新鲜（≤ 0.3 s）时发 Move `{"x": v, "y": 0, "z": w}`，v ∈ [−`max_v`, `max_v`]、|w| ≤ `max_w`（后退指令仍是后退，不会变成前进；从不发横向速度）。零指令发 Move(0, 0, 0)。指令超时或上报不新鲜时：**只要还武装，每个 tick 都发 StopMove**（契约第 2 条：命令超时时每个 tick 发零速），指令重新新鲜就接着发 Move（超时不撤防）。
- **stopping：** 进入条件（括号里是理由）：撤防（`disarm`）、急停（`estop`）、有人推摇杆或按键（`rc_override`）、Go2 不在可行走状态（`base_fault`）、上报超过 0.6 s 没来（`base_silent`）、上游节点断开（`upstream_lost`：InputClosed / NodeFailed）、退出（`shutdown`）。之后每个 tick 发 StopMove，持续 `stop_hold_s`（0.5 s）→ **disarmed**，然后不再发（不和遥控器、App 抢话题）。重新武装必须显式发 `arm`；stopping 期间的 `arm` 被拒绝。
  - **遥控接管（`rc_override`）只发 `rc_stop_ticks`（3）个 tick 的 StopMove**：运动服务只留最新一条请求，操作员接管时一长串 StopMove 会盖掉他的遥控指令。C7 只要求截止时间内有一帧停车。
  - 每 tick 重发是因为运动服务的 reader 是 best-effort、keep-last 1：单条请求会丢。
  - 急停 = "停止行走、原地站稳"：只发 StopMove，**从不发** Damp（1001）、StandDown（1005）这类让 Go2 趴下或断力的请求。
- **开机：** 节点启动后，从第一个同时满足"`/lf/sportmodestate` 新鲜、状态在可行走白名单里、遥控器没人操作"的 tick 起，每个 tick 发 StopMove，持续 `stop_hold_s`；每个进程只做一次，这之前已经武装就跳过（武装期间的发送接管）。发这些 StopMove 时 `state` 仍报撤防，`reason` 仍是 `boot`。目的：节点崩溃或被杀后由 dora 按 `on-failure` 重启时，把上一个进程留下、Go2 可能还在执行的最后一条 Move 停下来。只在可行走状态发，因为只有那时 Go2 才可能还在走。
- **失联后：** 因 `base_silent` 撤防时发的 StopMove 多半没送到。Go2 重新上报时，再发 `stop_hold_s` 的 StopMove（仍是撤防）。
- 这两串撤防时的 StopMove 都等到遥控器没人操作才开始，开始以后遇到有人操作的 tick 就跳过，不和操作员抢。
- **退出：** 收到 Stop、SIGTERM 或 SIGINT 时，武装状态下和撤防一样先发 0.5 s StopMove；然后等 50 ms 让最后的请求离开套接字，才关 rclcpp。rclcpp 用自己的 context、不装信号处理（否则 SIGTERM 会先把 rclcpp 关掉，StopMove 就发不出去了）。
  - **被 kill -9 时 Go2 会继续执行最后一条 Move**（交接文档的结论，没在车上验证）：Go2 一侧没有我们知道的命令超时。dora 按 `on-failure` 重启节点时开机 StopMove 会停下它；节点不再重启（数据流被停掉、整个 dora 被杀）时没有补救，这是剩余风险，L4 时用户手持遥控器兜底。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `cmd_vel` | 输入 | cmd_gate 的 `{"linear":{"x"},"angular":{"z"}}`（`linear.y` 忽略）。非有限值按零速 |
| `arm` | 输入 | `{"arm":bool}` |
| `estop` | 输入 | `{"estop":bool}`（电平信号；同时撤防，松开后要重新武装）。格式不对的消息按 `true` 处理（`src/estop_message.h`） |
| `tick` | 输入 | `dora/timer/millis/20` |
| `odom` | 输出 | `go2_odom` → `go2_base_footprint`：`position` 的 x、y，IMU 四元数，`velocity`，`yaw_speed`。上报新鲜时每 tick 一条。**没有验证过**能不能当里程计用；现在的数据流不用它 |
| `state` | 输出 | `{"timestamp","mode","armed","estop","reason","error_code","go2_error_code","go2_mode","gait_type","body_height","soc","feedback_age_s","rc_active","link"}`，每 0.1 s 和变化时 |

`state.error_code` 按"0 = 没有故障"的约定给出（`run.py live preflight` 的 `L4.chassis` 这样读）：Go2 处于白名单状态时是 0，否则是 Go2 的原始状态码，没有新鲜上报时是 −1。Go2 自己的状态码在 `go2_error_code`（100 = 能走）。`link`：`starting`（rclcpp 还没起来）、`up`、`error`。

## 参数

`argv[1]` = JSON，**每个键都必须有**（节点不带代码默认值，避免第二份）：

| 键 | 值 | 来源 |
|---|---|---|
| `dds_domain` | 实车 0 | 档案 `chassis.params`（`required_params`） |
| `cyclonedds_config` | 实车 `/home/demo/Public/go2_project/go2_ws/dds/cyclonedds_secure.xml` | 档案 `chassis.params`（`required_params`）。**实车档案必须写绝对路径。** 相对路径按节点**编译时**的仓库根目录解析，只给一致性测试的绑定用（`double.bind.params` 指向本目录的 `double/cyclonedds_lo.xml`）：换了检出或机器，相对路径指的就是编译那份仓库里的文件 |
| `max_v`、`max_w` | 0.2 m/s、0.4 rad/s | 档案 `kinematics.max_linear` / `max_angular` |
| `cmd_timeout_s` | 0.4 s（≤ 0.5） | 默认配置 |
| `stop_hold_s` | 0.5 s | 默认配置 |
| `link_fresh_s`、`base_silent_s` | 0.3 s、0.6 s | 默认配置。实车 `/lf/sportmodestate` 20 Hz，最大间隔 0.087 s |
| `min_battery_soc` | 20 % | 默认配置（待用户确认） |
| `rc_deadzone`、`rc_hold_s` | 0.05、0.5 s | 默认配置。遥控器只在有人操作时约 20 Hz 发，活动中间隔最大 0.25 s，松开后补 10 帧全零（约 0.45 s；原始记录里 12 次松开都是 10 帧） |
| `rc_stop_ticks` | 3 | 默认配置：遥控接管时发几个 tick 的 StopMove |
| `walk_modes`、`walk_error_codes` | `[0]`、`[100]` | 默认配置：可行走状态的白名单，没见过的值一律算不能走 |

- 车上用的配置由档案生成：`apps/<apps_dir>/gen/chassis.json` = `config/go2_twist_default.json` + 档案 `chassis.params` + `max_v` / `max_w`。配置缺键、多键（`_` 开头的注释除外）、超出范围时退出码 2。
- 节点在 `rclcpp` 起来之前自己设 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、`CYCLONEDDS_URI=file://<cyclonedds_config>`，清掉 `ROS_DOMAIN_ID`、`ROS_LOCALHOST_ONLY`；domain 经 `InitOptions` 传。节点块不写 `env`（一致性测试的 `guard()` 按整词比较数字，实车 domain 是 0）。

## 构建

顶层 `CMakeLists.txt` 在 `BUILD_CHASSIS` 下 `add_subdirectory`。构建 shell 里没有 ROS 环境（`~/dora-lab/env.sh` 会清掉），所以本模块的 CMake 自己给出位置：缓存变量 `GO2_ROS_PREFIX`（默认 `/opt/ros/humble`）、`GO2_WS_INSTALL`（默认 `~/Public/go2_project/go2_ws/install`，里面有 `unitree_api`、`unitree_go`）；ament 要的 `PYTHONPATH`、`AMENT_PREFIX_PATH` 只在本模块配置期间设，结束时恢复。找不到 rclcpp 或 Unitree 消息时只跳过节点（`go2_core_lib` 和 GTest 照编）。

运行时 dora 启动的节点没有 ROS 的 `LD_LIBRARY_PATH`：`rmw_cyclonedds_cpp` 按库名 dlopen 消息的 introspection 类型支持库，所以这两个库用 `-Wl,--no-as-needed` 直接链进可执行文件（RUNPATH 指向 `/opt/ros/humble/lib` 和 go2_ws）。

## 替身（`double/`）

| 文件 | 内容 |
|---|---|
| `fake_go2_twist.py` | 假 Go2 运动服务。`FakeHardware` 只有逻辑（不 import ROS），`main()` 做 I/O（rclpy + stdin/stdout JSON 协议，`docs/ROBOT_KIT.md` 3c） |
| `run_fake_go2.sh` | `double.program`：离开 dora 的 venv（Python 3.11 没有 rclpy），source ROS Humble 和 go2_ws，`exec /usr/bin/python3 fake_go2_twist.py` |
| `cyclonedds_lo.xml` | 测试链路：只开 `lo`、不开组播、`Peers` 只有 `127.0.0.1`、没有 DDS Security。驱动（`bind.params.cyclonedds_config`）和替身共用 |
| `tests/test_fake_go2_twist.py` | `FakeHardware` 的单元测试 |

替身照 Go2 写（简报 §3、§4），不检查驱动做得对不对，只报告收到了什么：

- 20 Hz 发 `/lf/sportmodestate`（`error_code` 100、`mode` 0、`body_height` 0.32），约 20 Hz 发 `/lf/lowstate`（`soc` 80 %）；遥控器话题平时一帧都没有。
- 收到 Move 报 `motion{v: x, w: z, api: 1008}`（带横向速度时多一个 `y`），收到 StopMove 报 `motion{v: 0, w: 0, api: 1003}`；`api` 让 L1 的日志（`<work>/l1/run<N>_double.jsonl`）分得出 StopMove 和 Move(0, 0, 0)，工具只读 `v`、`w`。别的 api 只记在 stderr，不算运动。Go2 会一直执行最后一条 Move（替身也这样）。
- `base_silent` 和 `no_feedback`：三个话题都停发，请求照收；`rc_override`：20 Hz 发 `/wirelesscontroller`（`ly` 0.6），结束时补 10 帧全零，然后不再发；`base_fault`：`error_code` 1002（锁定站立：站着、推摇杆不走），结束时回到 100；`low_battery`：`soc` 5 %。
- 只在测试链路上运行：`--domain` 不许是 0（Go2 的 domain），`CYCLONEDDS_URI` 必须是本目录的 `cyclonedds_lo.xml`，并且这份 XML 只开 `lo`、不开组播、只有回环 peer、没有 Security，否则退出码 2。
- `run_fake_go2.sh` 把自己的路径作为 `--launcher` 传给 Python 进程：一致性工具按 `double.program` 的文件名在进程参数里找残留的替身，`exec` 之后进程是 `python3 fake_go2_twist.py`，没有这个参数就找不到。

Cyclone 0.10.5 的 unicast 套接字总绑 `0.0.0.0`（domain 77 是 26660 起），没有选项能改；隔离靠只往 `127.0.0.1` 通告和发送、不开组播、domain 77 的端口和实车 domain 0 的端口（7400 起）不重叠。2026-11-26 L1 运行中 `ss -tunap` 看到的：节点和替身的 UDP 只有 `0.0.0.0:26660–26663`（DDS）和 `127.0.0.1` 上的套接字，TCP 都是 dora 在 `127.0.0.1` 上的连接。

## 测试

```bash
ctest --test-dir build -R "Go2Core|go2"                                        # 23 条 GTest + 头文件里没有 ROS
python3 -m pytest -q modules/chassis/go2_twist_dora/double/tests               # 替身逻辑
python3 tools/conformance/run.py check --robot go2_mid360 --site garage_20261121_opt5 --level 2   # L0–L2
```

## 没在实车上验证的（L4 之前要用户确认）

实车（L4）还没跑。驱动这一侧依赖下面这些没有验证的假设；档案里的值见 `robots/go2_mid360/robot.yaml` 标 `UNCONFIRMED` 的地方，其中轮廓一项列在最后。

- Move 停发以后 Go2 会不会自己停、多久停；StopMove 是不是"停住、站稳"（简报 §9）。驱动按"会继续执行最后一条 Move"设计。
- `(mode, error_code)` 白名单 `(0, 100)`：只来自遥控器操作时的观察；用 Move 行走时 `mode` 会不会变（变了驱动会按 `base_fault` 撤防，宁可误停）。
- Move 的 `x`、`z` 单位是 m/s、rad/s（DDDMR 这样用过）；请求头只填 `api_id`、`parameter`（同 DDDMR 的 bridge，`identity.id`、`policy.noreply` 留默认）。
- 发布 QoS 用 best-effort、keep-last 1（照简报里运动服务 reader 的 QoS；DDDMR 用的是默认的 reliable、depth 10，也能动）。
- `min_battery_soc` 20 %：没有出处的保守值。
- 遥控器关着、用户用 App 操作时有没有 `/wirelesscontroller`（没有的话 App 接管发现不了）。
- `odom` 能不能当里程计用；`velocity` 是机体系还是世界系。
- `/lf/lowstate` 的实际频率未知：观察脚本每 0.5 s 才记一条，约 20 Hz 只是推断。武装要求电量上报不超过 `base_silent_s`（0.6 s）；实际频率低于这个要求时，实车会一直拒绝武装（`arm_refused:no_battery_state`，安全方向）。
- 契约要求的"机器人一侧的命令超时"Go2 没有（至少我们不知道）：节点被 SIGKILL 以后 Go2 继续执行最后一条 Move 仍是剩余风险；开机 StopMove 只能覆盖 dora 把节点重启起来的情况（崩溃重启）。
- 撤防和急停是"发 0.5 s StopMove 后静默"，不是"持续发零速"：这是对契约第 2 条（"持续发零速，或先发零速再切到不接受运动的状态"）的解释，前提是 Go2 收到 StopMove 后自己站住、不再走。L4 要验证 Go2 能站住。
- 零指令发的是 Move(0, 0, 0)：实车可能原地踏步而不是站稳。L4 验证；如果踏步，改成零指令发 StopMove 要另行决定。
- Go2 怎么在遥控器和 API 请求之间仲裁（谁优先、遥控松开后是否接着执行最后一条 Move），L4 观察。
- 只有请求方向断了（我们发的到不了 Go2，Go2 的上报照常收到）时，驱动发现不了：上报新鲜，驱动以为一切正常，StopMove 送不到，停不下正在走的车。
- 轮廓 0.70 × 0.31 m（档案 `base.footprint`）要在 L4 之前实测（站立和行走时的外廓），然后按档案注释里的规则重算 `modules.astar_planner` 的 `inflation_radius`、`clearance_radius`。
