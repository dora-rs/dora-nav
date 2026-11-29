# tracer_dora_node

AgileX Tracer（Mini）底盘节点，走 CAN（USB-CAN `can_usb`，ugv_sdk AGX_V2 协议）。**上电不武装**（Plan 7 设计 §4.5）：启动后只听 CAN，不发任何帧；收到显式 `arm` 才切 CAN 指令模式、发速度。

## 状态机（`TracerCore`）

- **disarmed：** 不发任何帧（唯一例外见下面"底盘失联后"）。里程计照样由底盘上报的速度积分，但底盘反馈超过 0.15 s 没更新时不积分。
- **arm：** 先检查底盘：1 s 内收到过状态、`vehicle_state` 0、`error_code` 0、不在遥控模式（`control_mode` 3）、电池 ≥ 22 V、没有急停。不满足就拒绝，理由 `arm_refused:<原因>`；满足就发一次 `0x421#01` → **armed**。
- **armed：** 每 20 ms 发一条 `0x111`。指令新鲜（≤ 0.5 s）**且**底盘反馈新鲜（≤ 0.15 s，`0x221` 约 50 Hz）时用限速后的值（v ∈ [0, 0.2]、|w| ≤ 0.6，不倒车），否则发零速。
  - 反馈要新鲜的原因：CAN 线松了时没人应答，USB-CAN 适配器会把发不出去的帧排队，接回时一起发出。实车拔线实测（2026-11-22）：插回瞬间 5.5 ms 内补发了 21 条排队的 `0x111`，底盘仍在 CAN 模式。反馈一断 0.15 s 内就改发零速，队列最后是零速，接回时底盘收到的最后一条是停车。同一次实测里，底盘回来 4 ms 后补发了回待机，控制模式回到 0。
- **stopping：** 进入条件（括号里是理由）：
  - 撤防（`disarm`）、急停（`estop`）、遥控接管（`rc_override`）、底盘故障（`base_fault`）；
  - 底盘超过 1 s 没有反馈（`base_silent`）；
  - 上游节点故障（`upstream_lost`）：命令入口或安全门崩溃，dora 报 InputClosed / NodeFailed；
  - 武装 1 s 后底盘还不在 CAN 模式（`base_not_in_can_mode`）：`0x421#01` 丢了；
  - 退出（`shutdown`）。

  之后发 0.5 s 零速 → 发 `0x421#00` 回待机 → **disarmed**。重新武装必须显式发 `arm`；stopping 期间的 `arm` 被拒绝（`arm_refused:stopping`）。
- **底盘失联后：** 因 `base_silent` 撤防时发的回待机多半没送到。底盘重新上报、而且仍在 CAN 模式（1）时，补发一次 `0x421#00`。这是撤防状态下唯一会发的帧。
- **退出：** 收到 Stop、SIGTERM 或 SIGINT 时，武装状态下和撤防一样：先发 0.5 s 零速，再回待机，然后退出。
  - 被 kill -9 时，底盘固件约 0.65 s 收不到 `0x111` 就自己停。
  - 实车数据流里节点配了 `restart_policy: on-failure`（比如 USB-CAN 适配器拔掉、ugv_sdk 中止），重启后是撤防状态。

实车已验证（2026-11-21，Orin + Tracer Mini）：
- **未武装 30 s：** 我们发出的指令帧 0 条，控制模式一直是 0。
- **武装：** 一条 `0x421#01`，控制模式 0 → 1，零速帧 50.0 Hz。
- **撤防：** `0x421#00` 之后 0.13 s 控制模式回到 0。固件接受回待机，不用断电复位。
- **遥控接管：** 遥控器切到遥控模式后，节点 0.03 s 内撤防；切回来后保持撤防。

虚拟 CAN（`vcan0`）+ 模拟底盘上验证（2026-11-22，终审修复后）：

| 情况 | 结果 |
|---|---|
| 未武装 | 0 条指令帧 |
| 反馈中断 0.5 s | 0.158 s 后改发零速；恢复后继续发指令，不撤防 |
| 命令入口被 kill -9 | 0.035 s 起零速，0.535 s 回待机；命令入口重启后可以重新武装 |
| 反馈中断 2 s（拔线） | 零速 → `base_silent` 撤防；底盘回来仍在 CAN 模式时，5 ms 内补发一次回待机 |
| Stop / SIGTERM | 25 条零速（0.5 s）后回待机 |

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `cmd_vel` | 输入 | cmd_gate 的 `{"linear":{"x"},"angular":{"z"}}` |
| `arm` | 输入 | `{"arm":bool}` |
| `estop` | 输入 | `{"estop":bool}`（同时撤防，松开后要重新武装）。格式不对的消息按 `true` 处理（`src/estop_message.h`） |
| `tick` | 输入 | `dora/timer/millis/20` |
| `odom` | 输出 | Odometry JSON，`wheel_odom` → `wheel_base_footprint`（与 Super-LIO 的 odom 不冲突），每 tick |
| `state` | 输出 | `{"timestamp","mode","armed","estop","reason","control_mode","vehicle_state","error_code","battery_v","rc"}`，每 0.2 s 和变化时。`rc`（契约 v1 的可选字段）= `control_mode` 是 3（遥控接管中）；底盘还没报过控制模式（`control_mode` -1）时不带（`src/state_message.h`） |

## 参数

`argv[1]` = JSON：`port` `can_usb`、`cmd_timeout_s` 0.5、`stop_hold_s` 0.5、`max_v` 0.2、`max_w` 0.6、`min_battery_v` 22.0、`base_silent_s` 1.0、`link_fresh_s` 0.15、`can_mode_grace_s` 1.0（这些也是代码默认值）。

- 车上用的配置由机器人档案生成（`tools/profile`，驱动描述 `robots/_drivers/tracer_agilex.yaml`）：`apps/tracer/gen/chassis.json` = `config/tracer_agilex_default.json` + 档案的 `chassis.params`（`port`）+ `max_v` / `max_w`（取自 `kinematics`）。见 `docs/ROBOT_PROFILE.md`。
- 不带参数运行时读 `config/tracer_agilex_default.json`（不含 `port` 和限速，即用代码默认值）。
- 档案化以前的手写配置 `tracer_mini.json` 现在只在 `tests/golden/tracer_mini/`，供一致性测试用。

底盘"有反馈"指收到底盘的任何一帧（ugv_sdk 对 `0x211`、`0x221` 等都更新时间戳），所以 `0x211` 里的控制模式、电池等最多比这个时间旧约 0.2 s。

## 测试

`ctest --test-dir build -R TracerCore`（25 条，假 CAN 总线）。实车检查脚本见 Plan 7 M5 验证文档。
