# HDL 在线建图

`hdl_graph_slam_dora_node [config.yaml]` 使用扫描匹配和关键帧位姿图，在运行中发布雷达位姿、跟踪状态和全量地图快照。没有参数时从应用工作目录读取 `../modules/mapping/hdl_graph_slam_dora/config/hdl_slam_config.yaml`。[构建与独立 Dora 示例](../../../apps/hdl_online_mapping/README.md)

## 端口与坐标

| 方向 | 端口 | 载荷 |
| --- | --- | --- |
| 输入 | `pointcloud` | `cloud.XYZI/v1`，传感器坐标，XYZ 米，强度沿用驱动单位 |
| 输入 | `imu` | `imu/v1` UTF-8 JSON，加速度单位由配置声明，角速度 rad/s |
| 输出 | `pose` | `hdl.mapping_pose/v1` UTF-8 JSON，雷达在地图中的位姿 |
| 输出 | `status` | `hdl.mapping_status/v1` UTF-8 JSON，逐点云帧的状态 |
| 输出 | `map` | `cloud.XYZI/v1`，地图坐标，全量替换快照 |

Dora 1.2.0 C API 以 UInt8 载荷传输这些数据。版本、源时间和帧名在载荷或配套状态里声明。消费者应按字段名读取 JSON 并校验 `schema_version`。

雷达坐标使用右手系，约定 X 前、Y 左、Z 上。上游负责把设备轴向统一到此约定。地图和原始里程计都以首个有效雷达帧为原点，默认固定首个图节点。以 `T_A_B` 表示从 B 到 A 的变换，关键帧始终保留 `T_odom_lidar`，相邻原始位姿生成图中的里程计边。最新可信关键帧给出 `T_map_odom = T_map_lidar * inverse(T_odom_lidar)`，用于将当前帧位姿变换到地图系。输出 `child_frame_id` 为 `lidar`。使用车体位姿的消费者需另外应用已标定的外参。

### XYZI 布局

输入和地图快照都使用紧凑小端格式，总长 `12 + 16 × N` 字节。

| 字节偏移 | 类型 | 内容 |
| --- | --- | --- |
| 0 | f64 | 源时间，秒 |
| 8 | u32 | 点数 N |
| 12 + 16 × i | 4 × f32 | 第 i 个点的 x、y、z、intensity |

请用驱动的 XYZI 输出接入。MID360、FLIO XYZITRR、`timed_pointcloud` 和 execution 封包需要上游转换。输入检查包括长度、点数上限、正的有限时间、严格递增的源时间和点值。XYZ 和强度必须有限且绝对值不超过 10⁶。未通过检查的帧整帧丢弃。预处理后有效点不足也会丢弃。

### IMU 时间、单位与轴向

```json
{"header":{"timestamp":10.0},"linear_acceleration":{"x":0,"y":0,"z":9.80665},"angular_velocity":{"x":0,"y":0,"z":0.06},"orientation":{"x":0,"y":0,"z":0,"w":1}}
```

接受顶层 `timestamp` 或 `header.timestamp`，优先读顶层。加速度和角速度要求真实三轴有限值。姿态可省略，提供时四元数模长须在 [0.99, 1.01] 内。设 `constraints.imu.acceleration_unit: g` 时乘以 9.80665，使用 SI 输入时设 `m/s^2`。RoboSense AIRY 的当前驱动将消息中的 Z 分量按设备约定转换后发送，实装外参仍需校准。启用约束前，由上游用对应的旋转外参将向量和姿态转换到与点云相同的雷达坐标。姿态表示 `T_map_lidar` 的旋转，其参考系应对齐首个雷达帧。重力方向边使用静止时 +Z 比力方向，适用于初始雷达坐标已调平且运动加速度足够小的场景。角速度只做输入校验，当前没有角速积分或点云去畸变。

点云和 IMU 必须共用时钟和纪元。对正的 IMU 源时间只加一次 `time_offset`。拒绝重复、倒序、非法或超过 64 KiB 的 IMU 消息。缓存最多 2 秒且最多 2048 条。每帧在已经到达的样本中选绝对时间差最小且差值小于 0.2 秒的一条，等距时选较早样本。发送端宜先发对应 IMU，无等待和事后补边。缺少可用观测时继续用点云建图，已启用的 IMU 约束缺测会将跟踪降级。有效观测只在可动关键帧上加边。

## 输出与状态

位姿只在初始化或匹配采纳后发布。原点位姿的 `initializing` 为 true。状态和位姿的 `header.header_seq` 在单次节点运行内从 1 递增，`header.timestamp` 是点云源时间。非法或缺失的源时间在状态中为 null。示例位姿如下。

```json
{"schema_version":"hdl.mapping_pose/v1","header":{"source":"hdl_graph_slam","frame_id":"map","timestamp":10.0,"header_seq":1},"child_frame_id":"lidar","pose_valid":true,"initializing":true,"pose":{"position":{"x":0,"y":0,"z":0},"orientation":{"x":0,"y":0,"z":0,"w":1}}}
```

状态每处理一条点云输入发送一次，含拒绝帧。断流期间无心跳。主要字段如下。

| 字段 | 含义 |
| --- | --- |
| `tracking_state`、`reason` | 当前跟踪状态和原因码 |
| `pose_valid`、`pose_sent` | 当前帧位姿可用性和启用 `pose` 后的发送结果 |
| `match_attempted`、`converged`、`accepted`、`fitness` | 配准是否执行、是否收敛及是否采纳。Fitness 为 PCL 最近邻均方距离，单位 m²，不可计算时为 null |
| `fallback`、`reanchored`、`consecutive_failures` | 是否保持最后可信位姿、是否重设配准目标、连续配准失败数 |
| `keyframe`、`keyframes` | 是否加入关键帧及累计数 |
| `imu` | `received`、`rejected` 为累计数，`last_input` 为最近一次 IMU 输入结果。另有 `matched`、带符号的 `dt_s`、`reason`、`orientation_valid` 及约束启用标志。 `edges_added` 是本帧入图边数，`edges` 是累计边数，`optimized_edges` 是最近一次成功求解纳入的 IMU 边数 |
| `optimization`、`optimizations` | 最近结果 `skipped`、`success` 或 `failed`，以及累计成功次数。少于 10 条边时跳过。求解失败时保留此前图位姿 |
| `map_quality`、`map` | 地图质量及最近成功发送的地图信息 |
| `processing_ms` | 单帧处理耗时，含配准、优化、地图生成及位姿和地图发送 |

跟踪状态按以下顺序判定。连续配准失败达到 `max_consecutive_failures` 时进入 `lost`，以最后一个采纳的扫描重设配准目标，保持失败计数，直到有一帧匹配成功。重锚帧不入图。失锁阈值以下的拒绝帧是 `degraded`，有效首帧是 `initializing`，有 IMU 约束缺测或最近一次优化失败的采纳帧是 `degraded`，其余采纳帧是 `tracking`。输入校验拒绝不会增加或清除配准失败计数。当前位姿失效期间，消费者可以继续持有历史地图。

| 原因码 | 触发条件 |
| --- | --- |
| `origin`、`matched`、`keyframe` | 建立原点、匹配成功的普通帧、匹配成功且满足关键帧阈值 |
| `bad_length`、`wrong_format`、`bad_timestamp`、`cloud_out_of_order` | 长度错误、已识别的非 XYZI 封包、非法源时间、点云重复或倒序 |
| `empty_cloud`、`input_limit`、`invalid_point`、`too_few_points` | 空点云、超出点数上限、非法点值、有效点不足 |
| `not_converged`、`invalid_transform`、`invalid_fitness`、`fitness_exceeded` | 配准未收敛或结果未通过质量门限 |
| `imu_missing`、`imu_timeout`、`orientation_missing`、`zero_acceleration` | 无有效 IMU 样本、时间差超限、所需姿态缺失、所需方向向量接近零 |
| `optimization_failed` | 最新图优化失败 |
| `none`、`ok`、`imu_out_of_order`、`invalid_imu`、`invalid_orientation` | `imu.last_input` 的初始值、有效值和三类拒绝原因 |

地图质量从高优先级依次判断。无关键帧为 `empty`，启用地图且关键帧已存在但未成功发布时为 `invalid`，出现快照错误或过期、优化失败、应有 IMU 约束缺测或最近 4 帧有拒绝时为 `degraded`。其余情况下，未成功优化或已发布地图少于 2 个关键帧时为 `building`，其余为 `good`。旧状态可在健康的连续帧或下一次成功求解、发布后恢复。质量标签描述运行状态，累计误差仍需独立真值评估。

### 地图快照

首份快照随首个可信关键帧发送。图有新关键帧时，达到 `graph_slam.map_cloud_update_interval` 后，在下一次采纳的点云上发布。快照从当前关键帧及其优化位姿重建，含历次可信采集的点。在线回环和图优化均发生在新增关键帧时，覆盖到同一图修订。快照的 f64 源时间是触发此次发布的点云时间，使用它与 `status.map.timestamp` 关联。`map.last_keyframe_timestamp` 记录最新入图点云时间。`map.version` 从 1 开始，每次成功提交给 Dora 增 1。`map.points`、`map.keyframes` 和 `map.resolution_m` 对应该快照。跨端口可能乱序，消费者可缓冲配对，并按源时间和版本丢弃旧快照。节点重启时重新建立关联。

`map.stale` 表示图有未发布的更新，且从上一版快照到最近有效输入时间已达到发布周期。因点数、字节限制、空结果或发送失败跳过发布时，`map.error` 给出 `map_point_limit`、`map_byte_limit`、`empty_snapshot` 或 `map_send_failed`，保留上一版快照信息。发送失败会写 stderr，节点退出时返回失败。

## 配置与旧图

| 参数 | 缺省值 | 取值与作用 |
| --- | --- | --- |
| `online.pose`、`online.status`、`online.map` | false | 各布尔开关独立控制对应端口 |
| `online.max_input_points` | 1,000,000 | 整数 [3, 10,000,000]，每帧点数上限 |
| `online.min_points` | 32 | 整数 [3, 10,000,000]。GICP 使用时至少满足配准近邻数且不得超过输入上限 |
| `online.max_map_points` | 2,000,000 | 整数 [1, 10,000,000]，单份在线快照点数上限 |
| `online.max_map_bytes` | 33,554,432 | 整数 [28, 1,073,741,824]，单份在线快照序列化上限 |
| `graph_slam.map_cloud_update_interval` | 10 s | [0.001, 86400] s，按源时间限制在线建图及重试频率 |
| `graph_slam.graph_update_interval` | 3 s | [0, 86400] s，按源时间检查定时优化 |
| `graph_slam.g2o_solver_type` | `lm_pcg` | 已注册的 g2o 求解器 |
| `scan_matching_odometry.max_fitness_score` | 2.5 | [0, 10⁹] m²，采纳上限 |
| `scan_matching_odometry.max_consecutive_failures` | 5 | 整数 [1, 1,000,000] |
| `constraints.imu.time_offset` | 0 s | [-86400, 86400] s |
| `constraints.imu.acceleration_unit` | `g` | `g` 或 `m/s^2` |
| `constraints.imu.acceleration.enabled`、`constraints.imu.orientation.enabled` | false | 布尔值，分别启用方向边和姿态边 |
| `map_saving.map_cloud_resolution` | 0.05 m | 0 或 [0.001, 1000] m，0 禁用体素降采样 |
| `map_saving.auto_save_on_exit` | true | 布尔值 |
| `map_saving.export_keyframes` | false | 保存同一版优化图的传感器位置到 PCD 同名追加 `.keyframes.csv` 的文件。需启用退出保存并使用新路径。见[地图导出](../../../tools/map/README.md) |
| `map_saving.destination` | `../maps/hdl_slam_map.pcd` | 非空 PCD 路径，父目录应存在。随仓库提供的配置已有单独目的路径 |

输入结束或 Dora Stop 后执行最终优化，按配置落盘 PCD。最终优化或尚未到发布周期的新关键帧可能使 PCD 与末版在线地图不同。启用保存时，空地图或写入失败会返回非零。保存使用同一地图生成逻辑，在线的点数和字节上限只约束快照。

配准、图优化、快照生成和发送都在同一线程执行，每次最多构造一份快照。体素累计避免在内存中复制未经降采样的全图。关键帧和位姿图仍随采集规模增长。可按算力调整预处理体素、关键帧门限、快照体素及频率，并在上游配置队列。状态序号统计到达节点的帧，检查上游丢帧需比对源时间。

旧 `apps/mapping.yml` 的连接仍可使用。迁移时在 YAML 中启用所需 `online` 开关，同时在 Dora 节点声明同名 `outputs` 并把下游接到对应端口。建议地图消费者同时订阅 `status`。
