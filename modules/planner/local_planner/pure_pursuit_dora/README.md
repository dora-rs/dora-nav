# pure_pursuit_dora

路径跟踪控制，同时管目标的生命周期（相当于 Nav2 controller_server 的到点 / 进度检查）。Plan 7 M4 把内部换成 `RppController`（Nav2 Regulated Pure Pursuit 的行为），节点名和输入不变（旧的 `timer` / `Odometry` 输入仍可用）。

- 前视距离 = clamp(|v| × `lookahead_time`, min, max)；前视点偏离 > `rotate_to_heading_min_angle` 时原地转向；急弯（半径 < `regulated_linear_scaling_min_radius`）和接近终点（剩余 < `approach_velocity_scaling_dist`）时减速，不低于各自的最低速度；不倒车（阿克曼模式除外，见下）。
- 有状态的到点检查（同 Nav2，对的是路径的最后一个点：规划器把被挡的目标挪到附近空格时就是那个点）：离它 ≤ `xy_goal_tolerance` 后锁定位置，原地转到目标朝向（≤ `yaw_goal_tolerance`）→ `SUCCEEDED`。
- 停车（目标仍 `ACTIVE`）：碰撞停车区内扫描点**多于** `stop_zone_max_points`（同 Nav2 collision_monitor：点数 > max_points，Tracer 3 即 4 个点起停）；按当前指令预测 `max_allowed_time_to_collision` 内轮廓会碰到扫描点；没有路径 / 空路径；路径超过 `path_timeout_s` 没更新；扫描超过 `scan_timeout_s`；位姿超过 `pose_timeout_s` 没更新（位姿冻结时不按旧位姿开）。配置有 `self_filter`（多边形，`tools/profile` 只在档案写了 `obstacles.self_filter_margin` 时生成，和 `cloud_to_scan` 同一个）时，落在它里面的扫描点是车身自己，既不计入停车区点数也不参加碰撞预测（第二道防线：不经过 `cloud_to_scan` 自身点过滤的激光）；没有这个键时和以前完全相同。
- 路径比它的目标先到时先存着，目标到了再用（Dora 不保证两路消息的先后）。
- `ABORTED`：当前目标收到错误路径（带规划器的原因）、`progress_movement_time_allowance` 内没移动 `progress_required_movement_radius`。`CANCELED`：`cancel` 输入，或新目标顶替（`preempted`）。旧节点规划失败时还会沿旧路径开，现在会停。
- **阿克曼模式**（`allow_reversing`；tools/profile 只给 `kinematics.type: ackermann` 的车生成，连同 `max_reverse_vel`、`max_curvature` = 1 / 最小转弯半径、`use_rotate_to_heading: false`、`final_heading_in_place: false`；都不在模块默认文件里，差速车一切照旧）：路径按每个点的 `dir`（hybrid_astar；没有 `dir` = 前进）在换向点切段，最近点、前视点、接近减速都只看当前段（前视点不跨换向点，车减速开进换向点）；v 的符号 = 段的方向，限在 [−`max_reverse_vel`, `desired_linear_vel`]，|w / v| ≤ `max_curvature`，不原地转。离段末 ≤ `cusp_tolerance`（默认 0.03 m）或已越过段末时输出 (0, 0)，停够 `cusp_dwell_s`（默认 0.5 s）再开下一段，车已在其段末 `cusp_tolerance` 内的段直接跳过；方向改变前一定先停够 `cusp_dwell_s`（重规划的新路径反向开头时也是）；越过最后一段的末点时停住（`overshot`）。到点检查只在最后一段生效（掉头路径的终点就是起点）。`final_heading_in_place` 为假时，位置到了朝向不在容差内 → `ABORTED`（`final_heading`），不原地转。预测碰撞跟着 v 的符号往后扫；四周一圈的停车区不变。
- **阿克曼掉头的键**（`docs/superpowers/plans/2026-11-29-uturn.md` 第 2 步；代码默认都关，和以前一样；tools/profile 给阿克曼车生成下面括号里的值，可经 `modules.pure_pursuit` 调，差速车写了报错）：
  - `cusp_latch`（true）：到了换向点就锁住，停够之前不会因为位姿抖动又"离开"换向点回去跟踪（原来会在 `cusp_stop` 和 `follow` 之间来回跳，停顿重新计时）。
  - `cusp_standstill_vel`（0.03 m/s）：停顿从实测静止（`pose` 的 `twist.linear.x` 绝对值小于它）开始算，不是从发出 (0, 0) 开始；发 (0, 0) 满 `cusp_dwell_s + standstill_timeout_s`（2 s）还没读到静止（twist 太抖）也算停够。2026-11-29 实车静止时的 twist 平均 0.009、最大 0.027 m/s。
  - `progress_heading_rad`（0.17 rad）：进度检查也把"离目标朝向的差比锚点时小了这么多"算作进展（多点掉头在原地附近来回，xy 几乎不动）。过了一个换向点本身不算：在两个换向点之间来回开的车最后还是 `no_progress`。
  - `replan_at_cusp`（true）：在换向点停够以后发 `replan` 请求（`{"goal_id","seq","reason":"cusp"}`），停着（`replan_wait`）等规划器从当前位姿规划的、带 `"replan_seq": seq` 的路径，收到后从它的起点开；`replan_timeout_s`（3 s）内没收到，或收到的是错误路径，就沿原路径开下一段（重规划失败不会结束目标）；在这个目标以前请求过的位置（`replan_min_move_m` 0.05 m 以内、朝向差 0.1 rad 以内）不再请求，沿手上的路径开：新路径开头就是换向点时，以及 Hybrid-A* 从两个相近的位姿给出方向相反的第一步、每个换向点都重规划就会在两点之间来回开下去时（2026-11-29 Hunter L2 的 N1 在理想仿真里就这样开了 180 s）。停在换向点上、已经在到点容差内（xy 对路径终点、朝向对目标）时直接 `SUCCEEDED`（多点掉头会经过目标位姿）。不是定时重规划（调查里定时重规划会来回换路径）。
  - `final_heading_replans`（3）：`final_heading_in_place` 为假、位置到了朝向不在容差内时，先停稳（`final_heading_stop`，同上的停顿），再请求一次重规划（`reason: "final_heading"`），在新路径上重新做到点检查；最多这么多次，用完、错误路径或超时才 `ABORTED`（`final_heading`）。
  - `publish_phase`（true，只在节点里用）：控制阶段（`follow`、`cusp_stop`、`replan_wait`、`collision_stop`……，和日志里的 `[pure_pursuit] <阶段>` 一样）变化时发 `phase` 输出，nav_logger 记下来，实车跑完能分清是在哪里停的。
  - `carrot_extend`（true，2026-11-30 加，`docs/superpowers/plans/2026-11-29-uturn.md` 的"近目标短动作"）：当前段剩下的部分全在前视距离以内时，前视点不停在段末（换向点或终点），而是沿"进入段末的路径方向"延伸到前视圆上（Nav2 RPP 越过终点插值的做法）。曲率于是对准段末的朝向，离段末越近也不会变大；原来前视点就是段末，曲率 2 × 横向偏差 / d²，d 趋于 0 时几厘米的定位噪声就让转向在左右打满之间来回（离目标 0.2–0.5 m 时路径是一串 0.2–0.5 m 的短段，车来回开却几乎不转，15 s 后 `no_progress`）。换向点 / 到点的判断和接近减速仍按段末，不变。
  - `feedback_tracking`（true，2026-12-01 加，`docs/superpowers/plans/2026-11-29-uturn.md` 的"近目标短动作二"）：每个方向段不再追前视点，改用后轮反馈（rear-wheel feedback，Samson；Paden 等 2016 综述 V.B.1）：曲率 = 路径曲率（前馈，取车在段上的投影往前 `feedback_preview_s`（0.4 s）× 车速处，至少 0）− `feedback_k_heading`（3.0 1/m）× 方向 × 朝向差 − `feedback_k_lateral`（4.0 1/m²）× 横向偏差；朝向差和横向偏差都对投影处的路径切线（倒车段切线转 π），越过段末沿最后一段切线直走。路径朝向和曲率由相邻点的 xy 算（每段内每个点的转角 / 弧长，消息不变）。它既跟位置也跟朝向；纯追踪只跟位置，近目标那串 0.1–0.5 m 的短段上只转出计划朝向变化的一半左右，0.3 m 的前视距离又把 3–4 cm 的定位噪声放大成左右打满（2 × 偏差 / L²）。打开时不再用前视点（含 `carrot_extend`），按曲率限速也用这个曲率；换向点、到点和接近减速照旧。需要 `allow_reversing`。
  - `cusp_dwell_s`（0.5 s）、`cusp_tolerance`（0.03 m）：原来只是代码默认值，现在阿克曼车的生成结果里写出来，能经档案调。

## 输入 / 输出

下表为默认 `plan_input=legacy`。A* v2 可选 `astar_v2`（path 和 plan_status）或 `timed_v2`（trajectory、plan_status、smooth_status 和 timing_status）。两种模式都要求正的路径和位姿超时、关闭倒车。启用 `require_loc_status` 时须接入与规划器相同的定位状态。缺少有效计划时保持零速，等待新的匹配结果。详见[闭环接线与测试](../../../../tests/nav_pipeline/README.md)。

| id | 方向 | 内容 |
|---|---|---|
| `goal` | 输入 | `{"id"?,"x","y","yaw"?}`（没有 `yaw` = 不管末端朝向） |
| `path` | 输入 | astar_planner / hybrid_astar 的路径（点上可选 `dir`：+1 前进 / −1 倒车）|
| `pose` | 输入 | `map_base` / hdl 位姿 JSON（有 `twist.linear.x` 时当实测速度） |
| `cancel` | 输入 | 安全门的取消 |
| `scan` | 输入 | LaserScan 二进制（base 系） |
| `tick` / `timer` | 输入 | 50 ms 定时器 |
| `cmd_vel` | 输出 | 每个 tick 都发 |
| `goal_status` | 输出 | `{"timestamp","id","state","reason"}`，状态变化时 |
| `replan` | 输出 | 阿克曼（`replan_at_cusp` / `final_heading_replans`）：`{"timestamp","goal_id","seq","reason"}`，接 hybrid_astar 的 `replan` 输入；回答是带 `replan_seq` 的 `path` |
| `phase` | 输出 | 阿克曼（`publish_phase`）：`{"timestamp","goal_id","phase"}`，目标进行中阶段变化时 |

## 参数

`argv[1]` = JSON，键名同 `ControllerParams`（Nav2 参数名）。`config/pure_pursuit_default.json`（默认）= 旧节点的数值（0.18 m/s、到点 0.40 m / 5°、不做碰撞检查），另加位姿超时 1.0 s。车上用的是由机器人档案生成的 `apps/<apps_dir>/gen/pure_pursuit.json`（Tracer 以前手写的 `pure_pursuit_tracer.json` 在 `tests/golden/tracer_mini/`；superlio_bringup `nav2_tracer_map.yaml`：0.2 m/s、前视 0.3–0.9 m、到点 0.05 m / 0.1396 rad、进度 0.3 m / 15 s、停车区 = 轮廓外扩 0.10 m、`max_points` 3、扫描超时 1.0 s；路径超时 2.5 s = 规划器 2.5 个周期；位姿超时 0.5 s）。

## 测试

`ctest --test-dir build -R "Rpp|ControllerParams|Ackermann"`（掉头的键：`AckermannUturn.*`）。
