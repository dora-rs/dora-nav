# Livox Dora 驱动

## 点云输出格式

节点通过环境变量 `POINT_CLOUD_FORMAT` 选择 `pointcloud` output 的二进制格式。
环境变量未设置或为空时默认使用原有 `XYZI` 格式，变量值区分大小写；不支持的值会使节点在启动时退出并输出错误信息。

```bash
# 保持原有格式（默认）
export POINT_CLOUD_FORMAT=XYZI

# 与 RoboSense 驱动相同的 FLIO v1 Standard 格式
export POINT_CLOUD_FORMAT=XYZITRR

# 保留 MID360 原生点字段
export POINT_CLOUD_FORMAT=MID360
```

### `XYZI`

兼容驱动原有格式，小端序：8 字节 `float64` 帧时间戳（秒）、4 字节 `uint32`
点数，以及每点 16 字节的 `float32 x, y, z, intensity`。总长度为
`12 + point_count * 16` 字节。

### `XYZITRR`

使用与 `rslidar_sdk` 相同的 FLIO v1 Standard 格式：40 字节头部，加上每点 24 字节：

```text
float32 x, y, z, intensity, time
uint16 ring, reserved
```

Livox 的纳秒时间转换为相对帧起始时间的秒数写入 `time`，`line` 写入 `ring`，
`reserved` 固定为 0。

### `MID360`

使用小端序的 20 字节头部：

| 偏移 | 类型 | 含义 |
| ---: | --- | --- |
| 0 | `uint32` | 帧序号 |
| 4 | 4 字节保留字段 | 固定为 0 |
| 8 | `float64` | 帧时间戳，单位秒 |
| 16 | `uint8` | lidar ID（多 topic 模式下的设备索引） |
| 17 | 3 字节保留字段 | 固定为 0 |

随后每点为 24 字节，与 `Mid360PointMessage` 的字段布局一致：

```text
float32 x, y, z, intensity
uint32 offset_time
uint8 tag, line
uint16 reserved
```

`offset_time` 是相对帧时间戳的纳秒偏移，超过 `uint32` 范围时取最大值；
`tag` 和 `line` 保留 MID360 原始值，`reserved` 固定为 0。驱动实现不引用
`msg/nav_msgs/mid360_point_cloud_message.hpp`。

> 切换格式时，下游节点必须使用匹配的反序列化器。

## 使用 dataflow 启动

驱动目录中的 `dataflow.yml` 默认以 `MID360` 格式启动节点。在仓库根目录执行：

```bash
dora up
dora start modules/drivers/livox_driver/dataflow.yml
```

如需切换格式，修改 `dataflow.yml` 中的 `POINT_CLOUD_FORMAT`，可选值为
`"XYZI"`、`"XYZITRR"` 或 `"MID360"`。

## /2 源模式（`nav-source/1`）

设置了 `NAV_SOURCE_CONFIG` 时（/2 接线同时设置 `NAV_SOURCE_BINDING` 和 tick 输入），驱动是 /2 的叶子源：

- **一个节点、两个源。** 清单里本节点的第一个 source ID 是雷达（`pointcloud`、`pointcloud_execution`），第二个是雷达内置的 IMU（带 basis 的 `imu`、`imu_execution`）。档案把这个节点同时绑成 `bindings.lidar` 和 `bindings.imu`，`yaw_motion` 写 IMU 的 source ID（见 `robots/_drivers/livox_mid360.yaml` 和 `contracts/source_basis.md`）。没有 `NAV_SOURCE_BINDING` 就拒绝启动。
- **先绑定，后采集。** 绑定（challenge、install、activate）完成后才启动 Livox SDK。激活之前收到的数据、以及没法确定是在激活之后收到的点云帧，都丢掉，不占序号。
- **时间。** 在 SDK 回调里、排队之前，取主机 `CLOCK_MONOTONIC` 作为接收时刻。一帧点云的区间覆盖它所有数据包的接收时刻，再按 `sample_delay_bound_ns` 和映射的 `uncertainty_ns` 放宽。映射必须是已验证的 `input_domain: mono`、`offset_ns: "0"`。雷达自己的时间（PTP/GPS）和墙钟都不进 basis。延迟上界或映射未知、数值不是有限数时，观测无效，序号照样前进。
- **算法时钟跳变。** 估计器用来计算的旧时间戳（`imu` 的 `header.timestamp`、点的时间）没有 PTP 时是主机墙钟，有 PTP/GPS 时是雷达的时钟。驱动按流跟踪这个时钟相对接收时刻的偏移；允许的偏差是 `sample_delay_bound_ns`（D）加 `clock_step_bound_ns`（S），在一个观测之内、以及和本流上一个正常观测之间都检查（慢漂移会跟上）。超过的观测无效，原因是 `algorithm_clock_step`；偏离之后第一个回到基准的观测也无效（它可能是迟到量正好抵消跳变的样本）。单独一次（迟到的包、回调里两次读时钟之间被抢占）只作废它自己和下一个；接收线程卡顿后一起到的一串迟到样本，相邻样本的偏移差一个采样周期，不算跳变，流会恢复——前提是 D + S 小于采样周期（200 Hz IMU 是 5 ms），而且积压排空得够快。连续两次、偏移一致（相差不超过 D + S）才算跳变（NTP 跳变、进出 PTP），这条流之后的观测都无效，直到图重启，并在 stderr 报一次。D 是正常投递延迟的上界，比它更晚的样本无效；分不清是卡顿还是跳变时就锁死。在基准可靠、投递不超过 D 时，大于 2D + S 的跳变一定能发现，更小的可能漏过。每条流的第一个观测是基准，并且照常发布为有效；它本身偏了的话，这条流一开始就锁死。基准跟随慢变化，所以逐个观测增长不到 D + S 的投递延迟不会被当成迟到。
- **一份配置。** 两条流用节点的同一份源配置：`sample_delay_bound_ns` 要同时覆盖点云包和 IMU 采样；`frame` 必须是驱动自己的 `livox_frame`。握手之前就检查 source ID、frame，并解析整份配置，不符合就不启动，不会先报 activated 再退出。这种雷达驱动总是同时发两条流，所以必须同时绑成雷达和 IMU，不能和独立的 IMU 并用，也不能只当 IMU。渲染时底盘驱动的 `imu.frame`，以及 `super_lio` 和 `hdl` 的 `input_frames` 里 `imu`、`pointcloud_execution`，必须等于对应源节点的 frame。
- **单位。** `imu` 的 JSON 和旧输出一样：加速度是 g（档案的 `sensors.lidar.imu_accel_unit` 默认就是 g），角速度是 rad/s。`imu_execution` 的字段和 WIT 的相同。
- **发送。** 轮询线程只把输出放进队列（容量 64，满了丢最旧的），主线程在 Dora 事件（tick）上发送。Dora 的上下文不能被多个线程同时使用。源模式下轮询线程启动时不再等 3 秒（握手在 SDK 启动之前已经完成，等下去的数据只会过时）。旧模式（没有 `NAV_SOURCE_CONFIG`）不变。
- **只绑一台雷达**（index 0）。在源模式下，其他雷达的数据都丢掉，报一次错。
- **离线测试：** `tests/runtime_v2/test_livox_source.cpp`，在 `build-execution-v2` 里构建，CTest 名是 `livox_source`。它不需要 Livox SDK、雷达或网络。驱动自己的 `test_livox_receipt_plumbing`（找到 GTest 时构建，CTest 名 `livox_receipt_plumbing`）用合成数据包测试接收时刻在厂商管线里的传递、帧定时器、点云队列的跨线程交接，以及源模式下轮询线程只排队、不调用 Dora。
