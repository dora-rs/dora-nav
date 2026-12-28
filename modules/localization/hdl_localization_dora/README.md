# HDL 定位与质量输出

C++17 节点以 PCD 地图为目标，按点云时刻预测 UKF，运行一次 NDT_OMP，再按收敛和分数决定是否采用观测。新增端口只描述本节点，不代替 `loc_trust/status` 的融合信任或 `loc_refine/state` 的重定位决策。[构建和离线示例](../../../apps/hdl_localization_status/README.md)包含依赖、图和验收命令。

## 接入

运行 `hdl_localization_dora_node config.json`。配置片段如下，地图与初始位姿按场地提供。

```json
{
  "ndt": {"lock_loss_streak": 3, "max_fitness_score": 0.01},
  "output": {"publish_status": true, "publish_aligned_points": false}
}
```

在 Dora 图上将 hdl 的 outputs 设为 `[pose, status]`，下游订阅 `status: hdl/status`。必须持续提供输入或 tick 以唤醒主线程。旧配置不发新端口，既有 profile 无需修改。

Dora 1.1.0 C API 的 `dora_send_output` 传递 UInt8。状态 v1 是 UTF-8 JSON，Header 在载荷内。提案中的 `std/control/v1/LocalizationStatus` 单行 Arrow Struct 与原生 metadata 在这里均未注册或验证。按字段名读，允许新增字段，未知 schema 应拒绝。端口清单如下。

| 方向 | 端口 | 约定 |
|---|---|---|
| 入 | pointcloud | 雷达系，XYZ 米、强度随驱动。XYZI 小端紧凑 `<dI` 秒与点数，后接 N 个 `<ffff`。MID360 为 20+24N 字节，XYZITRR 为 FLIO v1 40+24N，秒分别位于字节 8、16，见 src/binary_serialization.h |
| 入 | pointcloud_execution | 来源校验模式用此口替换普通点云。DNAVSRC1 封包和原 basis 校验见 contracts/cpp/include/dora_nav/source_packet.hpp |
| 入 | imu | JSON header.timestamp 秒，linear_acceleration 和 angular_velocity 均有 x/y/z，单位由配置决定和 rad/s。来源模式保留 basis |
| 入 | initialpose、manual_initialpose | map 下车体位姿 JSON，header.timestamp 正秒，pose.position 的 x/y/z 和 pose.orientation 的 w/x/y/z。来源模式还需 map 和 reset_ref |
| 入 | tick | 唤醒 drain。来源模式还检查单调时钟、tick 超时及依赖过期 |
| 出 | pose | map 下车体位姿 JSON，位置 m、四元数 w/x/y/z。示例 child frame 为 base_link。profile 可采用 base_footprint，须独立核实标定参考点 |
| 出 | aligned_points | 可选，JSON header、width、height、is_dense、points。仅在允许输出数值位姿时发送 |
| 出 | status | 可选，固定名。下表为 hdl.localization_status/v1 |

初始配置是 map 下雷达位姿。外参 `transform.lidar_to_base_link` 的 x/y/z 为 m，roll/pitch/yaw 为 rad，按 ZYX 组合。输出使用 `T_map_base = T_map_lidar × T_lidar_base`，重置用逆外参。不要把重置消息时钟当作扫描时钟。

## 状态与兼容性

| 字段 | 语义 |
|---|---|
| schema、event | 字符串版本和 cloud 或 reset |
| header | frame_id 为 none，source 为 hdl。stamp_ns 为原始采集 Int64 ns，秒乘 1e9 四舍五入，要求正且可表示。优先使用封包 source_timestamp 整数和其 clock_domain。普通扫描 clock_domain 为 scan，重置用消息自身时间并标 reset_message，均未推断为 UTC |
| header.header_seq、generation | 进程内单调关联号和重置代，非负整数。按这对值配对，跨端口顺序不限 |
| header.validity、reason | ok、low_confidence 或 invalid。顶层 reason 与 header.reason 同值，健康为 null。来源失效另有 source_reason |
| converged、fitness | 布尔原始 hasConverged，未尝试为 false。无量纲原始 Float64，越小越好。未测量、未收敛、非有限、负分或无匹配哨兵为 null，区别于提案中必填数值。不能换算为定位误差或概率 |
| state、correction | 下表给出综合状态与实际校正事实。不能只看 converged |
| processed、corrected、dropped | 进程级 UInt64，跨重置保留。按当前代完成结算的点云计 processed，含等待和异常。采用校正且最终位姿有限计 corrected。待处理覆盖与错误导致无数值输出各计一次 dropped。等待和有限预测不计丢弃 |
| consecutive_skips、processing_ms | 连续失败帧数，重置或可信校正清零。cloud 另带工作线程处理耗时 ms，不含排队和发送 |

| 情况 | state / reason | correction 与输出 |
|---|---|---|
| 等初值 | initializing / waiting_initialpose | none，无数值输出，不加连续数 |
| 重置受理 | relocalizing / reset_accepted | none，invalid，独立 reset，无点云计数，重复请求不重发 |
| 有效校正 | converged / null | corrected，ok |
| 分数严格大于上限 | degraded → lost / high_fitness | skip_fitness，收敛仍为 true |
| 未收敛 | degraded → lost / ndt_not_converged | not_converged |
| 空滤波、空匹配、坏分数 | degraded → lost / empty_filtered_cloud、empty_alignment、invalid_fitness | none，前两者无数值输出 |
| 变换、UKF 或输出位姿异常 | lost / non_finite_pose | 立即 invalid，保留实际校正事实，抑制数值 pose 和对齐点云。污染的 UKF 等待外部重置 |
| 来源无效 | 至少 degraded，保留原因 | invalid，保留匹配事实和来源协议，缺少数值位姿时仅发无坐标 INVALID 信封 |

连续失败从首次匹配开始计，原因可混合。前 N−1 帧有限预测最高 low_confidence，第 N 帧起 lost 且 invalid，只有有效校正或重置才能解锁。来源失效不能提升可信度。启用时数值 pose.header 增加关联号、代、原始时间、时钟域、来源、有效性与原因，frame_id 仍为 map。原 timestamp 仍为加一次 time_offset 的算法秒，seq 仍为数值位姿序号。保留大写 CORRECTED、SKIP_FITNESS、NOT_CONVERGED、NONE，有限时才有 fitness，std_xy 为 m、std_yaw_deg 为度。关闭时保持原格式。

工作线程只保留一个待处理扫描，按帧打包结果。来源 finish 每帧至多一次。启用时四槽结果队列满则等待 drain、换代或停止。主线程复查代、来源及有效期后结算，两个端口分别发送，发送不具备原子性。停止后不会补发。结束日志 HDL_SUMMARY 分列接纳、结算、输入拒绝、覆盖、换代淘汰、溢出、取消、发送失败。排查缺口时同时查看这些计数和订阅端实收记录。

## 配置参考

缺省指代码缺键。示例显式给出的数值只适用于生成的几何场景，部署需按实际数据校准。

| 键 | 缺省与使用范围 | 生效函数 |
|---|---|---|
| output.publish_status | false，严格 JSON 布尔。启用时 pose 和已启用的 aligned_points 不能取名 status | shouldPublishStatus、drainResults |
| output.pose_topic、aligned_points_topic、publish_aligned_points | pose、aligned_points、false。端口名须与图一致，开关为布尔 | processPointCloud、drainResults |
| ndt.lock_loss_streak | 5，1 至 INT_MAX 整数帧 | lockLossStreak、LocalizationStatus::record |
| ndt.max_fitness_score | 2.0，有限非负数。hdl_default.json 写 5.0 | getNdtMaxFitnessScore、PoseEstimator::correct |
| ndt.method、resolution、num_threads | NDT_OMP，1.0 m 正数，4 个线程，示例用 1 | setupRegistration |
| ndt.neighbor_search_method、max_iterations、transformation_epsilon | DIRECT7 或 DIRECT1，默认 DIRECT7、30 次、0.01，迭代数和容差取正值 | setupRegistration |
| map.pcd_file、downsample_resolution | ../maps/pcd/map.pcd 可读非空 XYZI，默认 0.1 m，0 不降采样 | loadGlobalMap |
| initial_pose.position、orientation | xyz 全零，wxyz 单位四元数，使用有限坐标和单位四元数 | initializePoseEstimator |
| transform.lidar_to_base_link | 平移与 RPY 各分量默认零，有限数 | lidarToBase |
| scan_matching.input_format、time_offset | 默认 XYZI，另支持 MID360、XYZITRR。偏移默认 0 s，有限且结果时间为正、可表示 | handlePointCloudInput |
| scan_matching.downsample_resolution、min_range、max_range | 0.1 m 正数，近远裁剪各默认 0 m 表示关闭，启用时近小于远 | initialize、processPointCloud |
| imu.enabled、acceleration_unit、cool_time_duration | true，g 或 mps2，默认 g，预热默认 2 s 非负 | handleImuInput、PoseEstimator::predict |
| wait_for_initialpose | false，布尔 | workerLoop |

纯状态、发送拦截和队列竞态在 test/test_localization_status.cpp。解析、配置与旧 pose 兼容测试同目录。来源契约另见 tests/source_provenance/test_hdl_source.cpp。
