# 传感器输出格式

**接口版本：`sensor_formats` 1.1**（`contracts/versions.yaml`；规则见 `contracts/README.md`）。

传感器驱动（雷达、IMU）交给核心的数据格式。雷达驱动在驱动描述里用 `point_format` 声明它的 `pointcloud` 输出是哪一种（`docs/ROBOT_PROFILE.md` "驱动描述"），生成器据此填 hdl 的 `scan_matching.input_format` 和 super_lio 的 `lio.dora.point_format`；两个节点只解声明的那一种，不按数据猜。格式名只有一份：`tools/profile/profile_lib/schema.py` 的 `POINT_FORMATS`，`tools/profile/tests/test_point_formats.py` 核对它和 C++ 源码里各节点接受的集合。

车型包在清单的 `requires.sensor_formats` 里列出它用到的格式（例如 `[XYZITRR]`），核心没有就拒绝。

所有数都是小端序；时间是主机时钟的秒（`CLOCK_REALTIME`）。

| 格式 | 版本 | 谁产生 | 谁读 |
|---|---|---|---|
| `MID360` | 1.0 | `livox_driver`（`POINT_CLOUD_FORMAT=MID360`） | hdl、super_lio |
| `XYZITRR` | 1.0 | `rslidar_sdk`（`POINT_CLOUD_FORMAT=XYZITRR`） | hdl、super_lio |
| `XYZI` | 1.0 | super_lio 的 `cloud_world` | hdl（雷达驱动声明 XYZI 时 super_lio 不能用，档案生成时拒绝） |
| `SOURCE_CLOUD` | 1.0 | opt-in execution producers | execution consumers |
| `IMU_JSON` | 1.0 | `livox_driver` 的 `imu`、`wit_imu_dora` | super_lio、hdl |

## `MID360` 1.0

20 字节头 + 每点 24 字节（`modules/odometry/super_lio_dora/src/wire_format.h`）：

```
头：  u32 seq | 4 字节填充 | f64 帧时间（s） | u8 lidar_id | 3 字节填充
每点：f32 x, y, z, intensity | u32 相对帧时间的偏移（ns） | u8 tag | u8 line | 2 字节填充
```

长度必须正好是 20 + 24·N。填充字节为 0。

## `XYZITRR` 1.0（线上头是 FLIO v1）

40 字节头 + 每点 24 字节（`modules/drivers/rslidar_sdk/src/point_cloud_format.hpp` 的 `serializeXyzitrr`）：

```
头：  0..3 "FLIO" | 4 版本 1 | 5 0 | 6 1 | 7 0x03 | 8 u16 头长 40 | 10 u16 每点字节 24 | 12 u32 seq
      16 f64 帧时间（s） | 24 u32 点数 N | 28 u32 点数据字节 24·N | 32 3 | 33..39 0
每点：f32 x, y, z, intensity | f32 相对帧时间（s） | u16 ring | u16 保留
```

读的一方要求 "FLIO"、版本 1、头长 40、每点 24 字节，并且总长 = 40 + 24·N。

## `XYZI` 1.0

```
f64 时间（s） | u32 N | N × (f32 x, y, z, intensity)
```

没有每点时间，super_lio 不能去畸变，所以雷达驱动声明 XYZI 的档案在生成时被拒绝。

## `IMU_JSON` 1.0

```json
{"header": {"timestamp": <s>, "seq": <n>, "frame_id": "<帧>"},
 "linear_acceleration": {"x": .., "y": .., "z": ..},
 "angular_velocity": {"x": .., "y": .., "z": ..}}
```

角速度 rad/s。加速度的单位由档案声明（雷达内置 IMU：`sensors.lidar.imu_accel_unit`，独立 IMU：`sensors.imu.accel_unit`；`g` 或 `mps2`，Mid-360 和 WIT 都是 `g`），节点按声明换算，不按数据猜。

## 改格式

按 `contracts/README.md` 的规则：加一种新格式 = `sensor_formats` 小版本 +1，并在 `versions.yaml` 的 `formats` 里加它；改某个格式的字节布局 = 那个格式大版本 +1（和 `sensor_formats` 大版本 +1），新旧格式用不同的名字或头里的版本号区分。

## `SOURCE_CLOUD` 1.0

Optional atomic envelope on a separate execution port; see [source_basis.md](source_basis.md).
The raw format is still MID360/XYZITRR/XYZI. SOURCE_CLOUD is not a raw POINT_FORMATS value.
Its SourceTime is boot-bound CLOCK_MONOTONIC nanoseconds, not the legacy raw stamp.
