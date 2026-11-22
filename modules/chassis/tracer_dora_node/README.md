# tracer_dora_node

AgileX Tracer（Mini）底盘节点，走 CAN（USB-CAN `can_usb`，ugv_sdk AGX_V2 协议）。**上电不武装**（Plan 7 设计 §4.5）：启动后只听 CAN，不发任何帧；收到显式 `arm` 才切 CAN 指令模式、发速度。

## 状态机（`TracerCore`）

- **disarmed：** 不发任何帧。里程计照样由底盘上报的速度积分。
- **arm：** 先检查底盘：1 s 内收到过状态、`vehicle_state` 0、`error_code` 0、不在遥控模式（`control_mode` 3）、电池 ≥ 22 V、没有急停。不满足就拒绝，理由 `arm_refused:<原因>`；满足就发一次 `0x421#01` → **armed**。
- **armed：** 每 20 ms 发一条 `0x111`。指令新鲜（≤ 0.5 s）时用限速后的值（v ∈ [0, 0.2]、|w| ≤ 0.6，不倒车），否则发零速。
- **stopping：** 撤防、急停、遥控接管、底盘故障、底盘超过 1 s 没有状态时进入：发 0.5 s 零速 → 发 `0x421#00` 回待机 → **disarmed**。重新武装必须显式发 `arm`。
- **退出：** 收到 Stop 时，武装状态下先发零速和回待机再退出。被 kill -9 时，底盘固件约 0.65 s 收不到 `0x111` 就自己停。

实车已验证（2026-11-21，Orin + Tracer Mini）：
- **未武装 30 s：** 我们发出的指令帧 0 条，控制模式一直是 0。
- **武装：** 一条 `0x421#01`，控制模式 0 → 1，零速帧 50.0 Hz。
- **撤防：** `0x421#00` 之后 0.13 s 控制模式回到 0。固件接受回待机，不用断电复位。
- **遥控接管：** 遥控器切到遥控模式后，节点 0.03 s 内撤防；切回来后保持撤防。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `cmd_vel` | 输入 | cmd_gate 的 `{"linear":{"x"},"angular":{"z"}}` |
| `arm` | 输入 | `{"arm":bool}` |
| `estop` | 输入 | `{"estop":bool}`（同时撤防，松开后要重新武装） |
| `tick` | 输入 | `dora/timer/millis/20` |
| `odom` | 输出 | Odometry JSON，`wheel_odom` → `wheel_base_footprint`（与 Super-LIO 的 odom 不冲突），每 tick |
| `state` | 输出 | `{"timestamp","mode","armed","estop","reason","control_mode","vehicle_state","error_code","battery_v"}`，每 0.2 s 和变化时 |

## 参数

`argv[1]` = JSON（默认 `config/tracer_mini.json`）：`port` `can_usb`、`cmd_timeout_s` 0.5、`stop_hold_s` 0.5、`max_v` 0.2、`max_w` 0.6、`min_battery_v` 22.0、`base_silent_s` 1.0。

## 测试

`ctest --test-dir build -R TracerCore`（14 条，假 CAN 总线）。实车检查脚本见 Plan 7 M5 验证文档。
