# wit_imu_dora：WitMotion HWT9073-485 IMU（Modbus RTU）

Hunter SE 计划 1（Task 1.4）。独立 IMU 的 dora 节点，给没有内置 IMU 的雷达（Helios-16P）用。不依赖 ROS（ctest `no_ros_wit_imu_dora`）。

| 项 | 内容 |
|---|---|
| 节点 | `wit_imu_dora_node <gen/imu.json>`；输入 `tick`（`dora/timer/millis/5`，`queue_size: 1`），每个 tick 读一次；输出 `imu` |
| `imu` | `{"header":{"timestamp","seq","frame_id"},"linear_acceleration":{x,y,z},"angular_velocity":{x,y,z}}`，加速度单位 g，角速度单位 rad/s，和 Livox 的 IMU JSON 相同（super_lio、hdl 照读）。时间戳是收到应答时主机的 `CLOCK_REALTIME`，雷达驱动也用主机时钟 |
| 配置 | `port`（必填，`/dev/serial/by-id/...`，来自档案的 `sensors.imu.params.port`）、`baud`（默认 115200）、`slave_id`（默认 80 = 0x50）、`timeout_ms`（默认 8）、`frame_id`（默认 `imu`）。驱动描述：`robots/_drivers/wit_hwt9073.yaml` |
| 出错 | 没应答、CRC 错、从站地址不对、半截帧、打不开都计数，不发样本；拔掉以后每 1 s 重开一次；端口开着但 0.3 s（低于 loc_trust `lio_health.stale_s` 0.5 s）内没有一个有效应答（USB 串口的读端点 STALL，内核 `ch341-uart ... urb stopped: -32`：设备还在、写得出去，但这个打开的文件再也收不到字节）就关掉、下一次轮询立刻重开（`stall_reopens` 计数，stderr 打一行；2026-12-10 Hunter SE 空闲约 15 min 后出现过，IMU 断流使 super_lio 停、loc_trust `lio:2`，当时只能重启 dataflow）；计数有变化时每 5 s 往 stderr 打一行 |
| 工具 | `tools/wit_config.py read|set`：读出或设置输出频率和波特率（解锁 0x69 = 0xB588，RRATE 0x03，BAUD 0x04，保存 0x00 = 0x0000）。`set` 会改传感器的设置，用户同意后才运行 |

## 寄存器表（**还要和 HWT9073 手册核对**）

现在用的是 WIT 的标准 Modbus 寄存器表（WitMotion 的其他 Modbus 型号都是这一张）：
- 功能码 0x03，从 0x34 读 6 个 int16（大端）：AX、AY、AZ、GX、GY、GZ；
- 加速度 = raw / 32768 × 16 g；角速度 = raw / 32768 × 2000 °/s；
- 出厂从站地址 0x50，出厂波特率 9600。

拿到 HWT9073-485 的手册以后：
1. 核对寄存器地址、量程和代码；
2. 不同就改 `src/wit_hwt9073.h` 的常量、`tools/wit_config.py` 的代码表，**同时**改测试里的期望值；
3. 在这里写上手册的版本和页码。

## 测试

`ctest --test-dir build -R "Modbus|Wit\.|Poller|no_ros_wit"`（伪终端上的假传感器：正常、超时、CRC 错、拔掉再插回、端口还在但旧的文件描述符不再有应答），`python3 -m pytest -q modules/drivers/wit_imu_dora/tools`。

### Optional offline execution provenance

`NAV_SOURCE_CONFIG` selects explicit source configuration. One successful Modbus
transaction produces ordinary `imu` with `basis` and the separate `imu_execution`
measured rad/s wire object. They share identity, sequence and monotonic sampling
interval. Timeout/CRC failure clears timing and sends no old sample. Without a
verified sample-to-response delay bound the execution sample is invalid. Config
sets source_id/config_revision/frame/simulated/sample_delay_bound_ns/
clock_step_bound_ns/mapping; uint64 values are strings. Boot/instance are read at
runtime, never accepted from a persistent file. See contracts/source_basis.md.
No hardware delay bound is supplied by this change.
