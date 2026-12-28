# astar_planner_dora

全局规划：在 `nav_costmap` 代价地图上做 A*，代价按 Nav2 NavFn（代价 ≥ 253 不能走；每步 = 步长 ×（50 + 0.8 × 代价）；8 邻接不切角）。Plan 7 M4 重写了内部，节点名和输入不变。

- 车体轮廓膨胀（内切半径以内不能走，0.55 m 内按 `cost_scaling` 衰减）；`unknown_is_lethal` 时未知区不能走。
- 扫描障碍层（`scan` 输入）+ 按 `replan_period_s` 重规划；规划失败先清扫描障碍、再试一次（Nav2 的“清代价地图后重规划”），还不行才发错误路径（带原因：`start_off_map`、`start_in_lethal`、`start_blocked`、`goal_off_map`、`goal_blocked`、`no_path`）。
- 目标被挡时在 `goal_tolerance` 内找最近能走的格；起点被挡（在内切带 / 未知区里，但不在障碍格上）时也一样先挪到最近能走的格（旧节点的行为），压在障碍格上报 `start_in_lethal`；路径从精确起点到精确目标，按 `resample_m` 重采样，不做视线捷径（捷径不看代价，会贴墙）。
- 净空带（不是 Nav2 的）：离障碍小于 `clearance_radius` 的格，每步多 `clearance_penalty`。Tracer 0.35 m / 1000：碰撞停车区侧向够到 0.30 m 而且没有恢复动作，路径离障碍太近车就会停住；有余地时路径会让开 0.35 m。
- 目标先于位姿到达时，收到第一个位姿就规划（旧节点会一直不规划）；取消或目标结束（`goal_status`）后停止重规划。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `pose` | 输入 | pose_fuser `map_base` 或 hdl 位姿 JSON |
| `goal` | 输入 | `{"id"?,"x","y",...}` |
| `cancel` | 输入 | 安全门的取消 |
| `goal_status` | 输入 | 控制器的目标状态（可选） |
| `scan` | 输入 | LaserScan 二进制（可选，障碍层） |
| `tick` | 输入 | 定时器（可选；没有时每个输入事件后检查要不要规划） |
| `costmap` | 输出 | 全局代价地图（静态 + 激光障碍 + 膨胀），二进制小端：32 字节头（f64 stamp、u32 width、u32 height、f32 resolution、f32 origin_x、f32 origin_y、f32 origin_yaw = 0）+ width×height 个 u8 Nav2 代价，第 0 行是 y 最小的一行。有变化时最多 1 Hz，另每 5 s 补发（详见 `msg/README.md`） |
| `path` | 输出 | `{"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y"}],"error",("reason")}` |

## 参数

`argv[1]` = JSON。`config/astar_planner_config.json`（默认）= 旧节点的行为：地图 `../maps/pgm/map.yaml`、0.2 m 膨胀、未知可走、每个目标规划一次。车上用的是由机器人档案生成的 `apps/<apps_dir>/gen/astar_planner.json`（Tracer 以前手写的 `astar_planner_tracer.json` 在 `tests/golden/tracer_mini/`；superlio_bringup `nav2_tracer_map.yaml`：轮廓多边形、膨胀 0.55、`cost_scaling` 3.0、容差 0.3 m、未知不可走、障碍层 3.5 / 4.0 m、1 Hz 重规划）+ 净空带；环境变量 `PLANNER_MAP` 覆盖地图路径。

## 测试

`ctest --test-dir build -R "Astar\.|PlannerCore|PlannerConfig|PlannerGarage"`。

## 新版接口

上文介绍默认旧版。`interface_version` 省略或为 1 时继续使用平铺配置，`map_yaml` 相对于进程工作目录，`PLANNER_MAP` 优先。控制器仍可读失败路径、周期重算和清扫描重试。旧配置的重采样间隔可为 0，表示跳过重采样，周期为 0 到 86400 秒。v1 的 P5 地图受 32 MiB 文件大小、宽高和索引范围限制。

显式设为 2 使用[独立示例配置](../../../../apps/astar_global_planning/config.json)和[运行入口](../../../../apps/astar_global_planning/README.md)。节点参数仍是 `argv[1]`。使用同一 GlobalPlanner、nav_costmap 和 PlannerCore 的目标管理。需要 yaml-cpp。新版禁用 `PLANNER_MAP`、平铺别名及未知配置键。不可直接替换仅订阅 path 的旧控制器。新下游必须订阅 plan_status，按活动目标、execution、plan_id、revision 配对，仅在收齐有效成功结果后使用路径。拒绝迟到的旧序号。失败、取消、终态、新目标、定位失效或通信超时必须停用旧路径。此节点没有看门狗或制动功能。

### 地图和参数

可用[地图导出工具](../../../../tools/map/README.md)从点云和同一版本的关键帧生成地图集。

`map_set` 相对于配置目录，也可为绝对路径。四个文件都必须存在。`map_set.yml` 采用本模块的清单约定，包含非空 source、正整数 keyframes、正整数 stamp_ns、frame_id 为 map，另有 `map.yaml`、`map.pgm`、`map.pcd` 三个同名键且值为对应文件名。地图和清单各不超过 64 KiB。`map.pcd` 不超过 512 MiB，要求 PCD 0.7、前三字段为浮点 x y z、正宽高、POINTS 等于宽高乘积且至多五千万、DATA 有载荷。仅核对基本头与文件引用，未验证点云和栅格的空间配准。二维搜索只用 PGM。

`map.yaml` 必填 image 指向同目录 map.pgm，resolution 为每格 0.001 到 10 m，origin 为 [x,y,0]，平移绝对值不超过一百万米。negate 为 0 或 1，0 ≤ free_thresh < occupied_thresh ≤ 1。P5、maxval 255，像素长度精确匹配，行序翻转，左下为最小 y。宽高分别为 1 到 65536，总格数至多 4194304。膨胀半径至多 128 格，静态障碍格数乘膨胀核方格数至多五亿，搜索半径至多 1024 格。无效配置或地图启动退出码 2。

配置和单条输入 JSON 各限 1 MiB。距离用米，参数为有限数值，布尔使用 true 或 false。

| 参数 | 范围与作用 |
|---|---|
| robot_radius 或 footprint | 必选其一。半径 0.000001 到 100，或 3 到 128 个有序不重复的严格凸轮廓顶点 [x,y]，坐标绝对值 ≤100，包围原点。按内切圆膨胀，不能保证完整非圆车体净空 |
| planning.inflation_radius_m | 内切半径到 100 |
| planning.free_cell_search_radius_m | 0 到 100，0 关闭吸附。目标可替换为半径内最近的可通行格中心。起点仅允许下述可验证的接入。硬禁区内首尾及致命起点直接拒绝 |
| planning.replan | on_goal 按新目标规划，改变约束后调用者需撤销旧路径并重新发目标。on_goal_and_blocked 还会在有效栅格约束改变、扫描阻断当前路径或失败后扫描图改变时重算。两者都处理定位失效和恢复，均不清扫描重试。tick 只检查到期和地图发送 |
| unknown_is_lethal、cost_scaling | 是否阻止未知格，膨胀指数衰减系数 0 到 10000 每米 |
| smoothing.enabled、smoothing.resample_interval_m | 开启只去共线点并逐段等分，间隔上限 0.001 到 100，保留拐点。关闭输出原折线。逐段检查闭栅格及角邻格，简化折线安全复核失败时，改用原折线重新等分并复核。任何候选超过十万点或原折线复核失败时拒绝。同点输出一个点，同格不同点按直线连接 |
| require_loc_status | 是否强制匹配定位状态 |
| 可选 clearance_radius、clearance_penalty | 默认 0，范围分别为 0 到 100 和 0 到一百万，按上文的膨胀代价阈值计算 |
| 可选 obstacle.obstacle_max_range、obstacle.raytrace_max_range | 默认 3.5、4，各 0 到 100 |
| 可选 debug.write_path_files | 默认 false。开启需指定 debug.directory 为外部可写绝对目录，后台线程按运行子目录、目标和序号保存成功路径。慢盘时队列最多 8 条，超出丢弃调试副本 |
| 可选 publish_costmap、publish_pose_ready | 默认 false。第二项输出本次有效配对的位姿 header，便于离线分阶段发目标 |

### 起点接入

正常路径始于真实位姿。若它落在内切膨胀带，按距离、行、列依次尝试可通行格中心。接入距离不超过配置半径和「两倍内切半径加两格」中较小者。接入直线按闭栅格检查，包括角邻格。不得越界或接触致命格、硬禁区和配置为禁行的未知格。只允许离开最初连续的内切带，接触可通行格后不能重新进入内切带。到最近致命格中心的距离全程不得低于起始净空与内切半径的较小者。对沿线内切半径内的所有致命格中心，至少有一个共同的坐标轴，沿此轴运动会逐渐远离它们。

候选检查累计按包围方格估算至多 1600 万格。无法证明接入可行则保守报 start_blocked。该检查针对二维栅格内切圆模型，不保证真实车体一定能从贴障位置脱困。接入点作为关键点保留，重采样后和扫描阻断复核时使用相同检查。

### 位姿来源与失效

两版都检查显式 valid、header.validity、status、帧和几何。提供时分别须为 true、ok、CORRECTED。未启用 require_loc_status 仍执行位姿检查。旧格式用整数 generation 与 header_seq 排序，缺少代号时按 0 处理，非配对模式也支持旧 header.seq。拒绝倒序和冲突复用。完全无序号的旧流只能按到达顺序撤销和恢复，无法辨认失效后重放的旧几何，调用方须保证时序与新鲜度。

**静态绑定**。带 nav-source/1 的位姿可以在配置根键 pose_source 中预绑定。以下为离线示例，实际实例、依赖角色、时限和复位引用由部署方配置。

```json
{"pose_source":{"source_id":"fuser","simulated":true,"reset_ref":{"source_id":"cmd","source_instance":"R","seq":"1"},"policy":{"bindings":{"cmd":"R","fuser":"F","leaf":"L"},"roles":{"odom":{"max_age_ns":"120000000000","max_gap_ns":"1000000"}}}}}
```

遵循 [来源契约](../../../../contracts/source_basis.md)，basis 内 u64 用规范十进制字符串，独立于配对整数。核对绑定、来源序号、顶层镜像、依赖、当前 Linux boot_id 与 CLOCK_MONOTONIC 截止时间。未配置绑定的来源包、绑定后的无来源包和擅自切换实例均不能授权规划。更换来源或复位引用须重新配置并重启。失效通知可无几何。无效消息或到期撤销缓存和待配对扫描，保留来源与顺序边界。v1 暂停用旧位姿重算。v2 活动目标首次失效发 pose_invalid，未规划时 attempted 为 false，无路径。新的独立目标单独拒绝。新有效位姿满足配对条件后恢复尚未结束的目标。

**发送时效**。两版对有时限的位姿以本机 CLOCK_MONOTONIC 严格检查 now < deadline。等于截止时刻即到期。投影和搜索之前、v1 清障重试之前以及路径序列化后、发起发送前均检查所用位姿。v2 发送前的检查还覆盖可能阻塞的 pose_ready。普通无期限位姿保留原语义。

到期后丢弃未发送的路径。v1 未发布的尝试不消耗单次规划机会，也不推迟周期重算。v2 对本次请求只发原 plan_id 的 pose_invalid，已进入搜索则 attempted 为 true，否则为 false，路径指标归零。新鲜位姿满足配对和扫描条件后，仍活动的目标可以恢复。已开始的发送无法撤回，下游收到时的有效性需另行判定。

**运行时绑定**。差速 nav-exec/2 仿真图保持规划器 v1 和 path.error。生成器为普通 A* 派生独立消费者，复用跟踪器的位姿依赖角色和时限，在 astar_planner.json 中设置 require_source_binding 为 true。v2 也可使用同一绑定。两版在该开关开启或出现任一来源环境变量时都必须同时提供 NAV_SOURCE_CONFIG 和 NAV_SOURCE_BINDING 文件，不能再提供静态 pose_source。普通无来源图不设这些选项。

navcmd 通过 source_control 广播挑战、安装实例表并激活。A* 的 source_reply 接回 navcmd/source_reply_astar_planner。激活前丢弃业务输入，激活后分别按清单中的 pose_fuser 主来源、配置版本和 navcmd 主来源校验位姿与复位。必须先收到 navcmd/initialpose 上带有效地图几何和 reset_ref 的复位。更新复位清除旧位姿与待配对数据，保留来源序号边界和已有障碍。相同引用幂等，非法或倒序复位后须收到更新的合法复位。位姿实例异常、冲突重放须重启重新绑定。启动失败退出码 2，激活后控制失败、流意外结束或 tick 超时退出码 3。C API 的 Stop 或匿名输入关闭会结束会话并正常退出。超时由输入事件驱动。

### 端口与时间

[端口表](config/ports_v2.json)描述实际 Dora 1.2.0 C 字节接口。除 scan 和 costmap 外采用 UTF-8 JSON 载荷，Header 在载荷内。没有依赖原生 metadata、标准 Arrow Pose/Path 或 Hybrid A* 的 plan_info。

- pose 接收 map 下的 pose.position.x/y 和 pose.orientation.x/y/z/w，米和非退化四元数，内部航向为弧度。goal 必填 x/y，可选 id、yaw 和原始 execution。坐标绝对值 ≤2000000，显式帧须为 map。未给 id 时生成 g 加递增数字。执行目标按 GoalGuard 去重和校验，重放无输出。cancel 使用 goal_id，普通目标允许匹配 -r数字 后缀，空 ID 且无上下文为全局撤销。goal_status 按 id 和 execution 匹配 SUCCEEDED、ABORTED、CANCELED。非法目标报 invalid_input，不替换活动目标。
- 开启门控后，loc_status 使用 hdl.localization_status/v1，header.frame_id 为 none。仅 state 为 converged、header.validity 为 ok 可用。状态的 generation 与 header.header_seq 和位姿 header 内同名二元组匹配，均为非负整数。只接纳最新状态，最多暂存 32 个先到的位姿。重置或丢失清除当前配对，旧代旧序无效。无位姿时只报一次 no_pose，已有位姿缺状态报 loc_not_ready，另有 loc_initializing、loc_reset、loc_invalid、loc_lost。待处理目标在有效配对到达后恢复。未启用时由调用方保证位姿新鲜。
- scan 为 base_footprint 帧，沿用小端 f64 秒、四个 f32（最小角、角增量、最小量程、最大量程，弧度和米）、u32 数量及对应 f32 距离，最多 16384 束。有效头下的全 +inf 表示无回波，完成投影后保留既有障碍标记。costmap 仍为上文布局，只含静态、扫描和膨胀，**不含约束层**。
- scan 不含定位代号。正常用当前配对投影。健康状态或新位姿先到时，按唯一待配对的代和序号暂存自有扫描，最多 8 帧、262144 字节，按接收顺序补处理后统一复核。缓存寿命 1 秒，用本地单调接收时间，不跨时钟域比较源时间。失联或重置废弃旧配对扫描，保留已投影障碍、静态图与约束。丢弃未投影扫描、非法帧、关联歧义、跳帧、到期、超限或投影失败会使扫描不可用。定位错误优先报告，定位恢复后仍报 scan_unavailable。先检查旧缓存到期，再处理当前输入。只有失效后新收到且用有效位姿完成投影的扫描才能恢复，地图内容可以不变。排队、恢复定位、复位、换目标和约束更新均无法解除失效。恢复仅对活动目标重新检查可行性。未接过扫描的图可正常启动。到期由 tick 或后续输入检查，无输入时没有自主定时器。
- 健康状态与位姿可按任一顺序到达。若有扫描在等待唯一配对，两种重规划策略都暂缓规划及对应的临时 no_pose 回报。保留最新合法目标和约束，匹配后按接收顺序投影，地图未变也会完成推迟的首次请求。on_goal 只因新目标或恢复启动规划，on_goal_and_blocked 还处理等待期间的有效约束变化与路径受阻。短暂等待无需补发目标或扫描，失效后则必须等新扫描成功投影。取消、终态和被替换目标不会恢复。没有待配对扫描时，单独到达的下一帧位姿不会阻塞旧的有效配对。
- 禁用 publish_costmap 时不发送。启用后以成功发送为基准，变化至少间隔 1 秒，未变约 5 秒补发。发送失败时至少 1 秒后随输入或 tick 重试最新图，保留上次成功时间和哈希。连续失败仅首次及其后每 60 次记录一次。旧图可只声明 path。
- constraints 为完整快照，见下例。revision 正整数严格递增，两个数组均必填，各至多 64 个矩形，清空即撤销。拒绝错帧、旧版和坏快照，不改变已有层。边界单位米，xmin < xmax，ymin < ymax，坐标绝对值 ≤2000000。闭矩形硬禁行按内切半径向四边扩展，覆盖所有接触栅格。软区域按中心落入计算，penalty 为 0 到 2000000，重叠相加，硬禁行优先。进入下一格的代价为格距乘以 50 加权基数、0.8 倍地图代价、净空带罚值、区域罚值四者之和，未知可走时地图项为零。启发值为格距乘 50。weighted_cost 是搜索代价，不含格内首尾连接。

```json
{"schema":"astar.constraints/v1","header":{"frame_id":"map","stamp_ns":2000000000,"header_seq":2},"revision":2,"keepout":[{"xmin":5.5,"ymin":0,"xmax":6.5,"ymax":2.2}],"cost_zones":[]}
```

开启 require_loc_status 且有配对位姿时，plan_status.localization 携带实际使用的 generation 和 header_seq。与 Pure Pursuit 的 v2 模式配合可排除失联前的延迟结果。见[闭环接线与测试](../../../../tests/nav_pipeline/README.md)。

每次尝试发一条 `astar.plan_status/v1`。成功时另发一条 `path/v1`，error 为 false，poses 为非空 [{x,y},…]，key_waypoints 为含首尾的递增零基索引。两端口共享 interface_version 2、goal_id、进程内递增 plan_id、revision 和适用的 execution。端口间无顺序保证。路径发送失败报 path_send_failed，状态或同步发送失败退出码 3。

状态包含 success、reason（成功为空字符串，失败为上述代码或旧版规划原因、unsafe_or_oversize_path）、attempted（已进入规划器）、trigger（触发端口）、path_frame 为 map、最终折线欧氏总长 length_m、waypoints、key_count、weighted_cost，失败指标为零。可用时提供请求起终点 start/goal 及成功的 actual_start/actual_goal，均为 [x,y]，actual_start 始终为真实起点。search_start 是接入后的搜索起点，access_index 是它在 poses 中的零基索引，也收录在 key_waypoints 中。无需接入时索引为 0。start_offset_m 表示真实起点至搜索起点的直线距离，goal_offset_m 表示目标替换距离。length_m 包含接入段，weighted_cost 只计栅格搜索。plan_ms 以 steady_clock 计入触发输入解析、约束更新、扫描补处理、接入检查、搜索、重采样、复核与指标，不含等待、启动、传输和调试写盘。

header 的 frame_id 为 map（路径）或 none（状态），header_seq 和 seq 等于 plan_id，source 为 astar_planner。timestamp 只表示进程相对秒。stamp_ns 与 clock_domain 继承实际位姿，定位拒绝可继承定位状态。缺失时用 null 或 unknown，时间或可信度不全时 validity 为 unknown 且 reason 说明缺项，完整有效时为 ok 和空字符串，失败时为 invalid 和失败码。
