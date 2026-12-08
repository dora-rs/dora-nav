# 传感器契约

本文是传感器契约的 **v1**，日期 2026-11-29。总览见 `docs/NAV_MODULES.md`，端口类型的编码、坐标系和时钟见 `types/types.yaml`。

传感器（角色 `sensor`）可以有多个，按实例名区分，没有输入。驱动按种类提供端口：`cloud.<格式>/v1`、`scan.sensor/v1`、`imu/v1`；以后加 `image.*`。消费者不写具体的传感器名字，写槽位，规则见 `NAV_MODULES.md` 的"传感器槽位和 IMU 规则"。

## 时间基准

新类型都要遵守。

- 新的传感器类型和里程计类型，时间戳一律是**本机 CLOCK_MONOTONIC 的秒数**：全系统同一个时钟，不是"进程启动以来"。Python 的 `time.monotonic()`、C++ 的 `std::chrono::steady_clock` 在 Linux 上都是它，**不要减去进程自己的起点**。
- 已有的类型照原样登记，注册表的"时钟"一栏写明：
  - 底盘 `odom` 的 `header.timestamp` 是进程内的时间（C++ 节点和 Python 包节点都这样），记为 `proc`，不能和别的时钟比；
  - `state` 用墙上时间，记为 `wall`；
  - 雷达链各类型照它们今天的语义登记。
- 要做融合的模块（比如用轮速里程计的 2D 激光定位模块）只接受 `mono` 时钟的类型。所以有 `odom.wheel/v2` = `odom.wheel/v1` 加 `header.stamp_mono`（CLOCK_MONOTONIC 秒）。这只是在 JSON 里加一个字段，旧的消费者不受影响。
- 判断"数据新不新"，消费者一律用自己的接收时间，不用消息里的时间戳。
- `localization.pose` 的 `header.timestamp` 是生产者自己的时钟；消费者不拿它和别的时钟比。

## 传感器类型

### `scan.sensor/v1`

2D 雷达在传感器坐标系下的一圈扫描。

- 二进制，小端：`f64 stamp, f64 scan_time, f32 angle_min, f32 angle_increment, f32 time_increment, f32 range_min, f32 range_max, u32 n, n×f32 ranges`。
  - `stamp`：这一圈**第一条射线**的时间（CLOCK_MONOTONIC）；
  - `scan_time`：这一圈的时长；
  - `time_increment`：相邻射线的时间差。
- **`angle_increment` 可以为负（决定 5）：** 意思是射线按顺时针排列，比如 RPLIDAR 的扫描方向。`time_increment ≥ 0`。第 i 条射线的角度是 `angle_min + i·angle_increment`，时间是 `stamp + i·time_increment`。
- 没有回波为 +inf。角度 0 是传感器的 +x 方向，逆时针为正。
- 安装位置不放在消息里，写在档案的 `sensors.<名字>.mount`，渲染时交给需要它的模块。
- 驱动怎么打时间戳：
  - 没有硬件时间的雷达（比如 RPLIDAR），用收到这一圈最后一个采样点时的本机时间，减去 `scan_time`，作为 `stamp`；
  - `scan_time` 用 SDK 报的转速算，没有就用相邻两圈的间隔；
  - 误差上限写进驱动的 README。
- 需要"一圈的结束时刻、每个点相对时间为负"这种表示的消费者（如 `TimedPointCloudData`），在自己的节点里转换，消息里不存。
- **sim2d 的 `scan_sensor`（导航模块 P2）：** 给在环的定位模块用。
  - 按档案里 2D 雷达的安装位置做射线投射：`angle_min = -π`，`angle_increment = 2π/n`，逆时针；
  - 默认 720 条、0.15–12 m、10 Hz；
  - 一圈的射线都按同一个位姿、在同一个时刻算，所以 `stamp` = 投射时的 CLOCK_MONOTONIC，`time_increment = 0`。按每条射线的时间去畸变的消费者（比如 carto2d）就什么都不用补，仿真的扫描不会被扭曲；
  - `scan_time` 是 0（导航模块 P3 起）：这一圈不占时间，按 `stamp + scan_time` 算一圈结束时刻的消费者得到的就是投射时刻。P2 填的是周期（0.1 s），等于把一圈的结束说晚了一个周期：carto2d 把每圈的时间记在 `stamp + 0.1`，下一圈只要早到一点（定时器抖动），它的点就都早于上一圈的结束，被 carto2d 整圈丢掉，10 Hz 的扫描只出 5 Hz 的位姿；
  - 可以加高斯量程噪声（`noise_sigma`）和丢点（`dropout`：有回波的射线以这个概率读成 +inf，导航模块 P3）。

### `scan.base/v1`

base_footprint 坐标系下的扫描。`obstacle.scan` 用的就是它。第 i 条射线在 `angle_min + i·angle_increment`，角度 0 是 +x，逆时针为正，没有回波为 +inf。

### `cloud.<格式>/v1`

点云。格式就是驱动描述里的 `point_format`，已注册的有 `cloud.MID360/v1`、`cloud.XYZITRR/v1`、`cloud.XYZI/v1`。每个输入在描述里用 `accepts:` 列出它接受的具体格式，输出的类型不在清单里，渲染时报错。

### `imu/v1`

super_lio 和 hdl 读的 IMU JSON。

### `odom.wheel/v1`、`odom.wheel/v2`

底盘的轮速里程计，来自底盘契约的 `odom`。`odom.wheel/v1` 的时钟是 `proc`；`odom.wheel/v2` 加了 `header.stamp_mono`，时钟是 `mono`。

- **sim2d 的 `odom`（导航模块 P2）：** `odom.wheel/v2`，每拍（20 Hz）一条。
  - 报告的 v = 真值 + 白噪声；报告的 w = `w_gain` × 真值 + 白噪声，`w_gain > 1` 模拟履带转弯打滑时多报的转角；
  - 位姿用报告值积分。

## 障碍物扫描

`obstacle.scan`（角色 `obstacle`）在 base_footprint 坐标系，类型 `scan.base/v1`，范围在档案的 `obstacles.range` 之内。

- 3D 雷达：核心模块 `cloud_to_scan`，从端口 `cloud.body` 的点云生成。
- 2D 雷达：通用的核心模块 `scan_to_base`，把 `scan.sensor/v1` 按安装位置转成 `scan.base/v1`，可选裁掉车体看到的角度。

## 回放

录制节点存下原来的 CLOCK_MONOTONIC 时间戳；回放时所有端口统一平移同一个偏移量（`现在 − 第一条的时间`），保住相对时序，且只平移注册表里时钟是 `mono` 的类型。仿真节点（sim2d）用本机 CLOCK_MONOTONIC 打时间戳。


## SDK local execution source-time extension

For SDK execution, localization trust adds `source_id`, boolean `valid`, and
`source_timestamp: {value_ns, clock_domain, uncertainty_ns}`. Nanosecond integers
are canonical uint64 strings. The local milestone accepts the current host boot
ID as clock domain; mapped external timestamps require a separately validated
adapter and uncertainty bound. `status: 0` without a valid original source time
cannot authorize motion. Receipt time is retained only as receipt time. This
optional extension leaves legacy consumers intact; missing producer support is
reported as unavailable rather than filled with the current time.
