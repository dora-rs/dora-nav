# pure_pursuit_dora

路径跟踪控制，同时管目标的生命周期（相当于 Nav2 controller_server 的到点 / 进度检查）。Plan 7 M4 把内部换成 `RppController`（Nav2 Regulated Pure Pursuit 的行为），节点名和输入不变（旧的 `timer` / `Odometry` 输入仍可用）。

- 前视距离 = clamp(|v| × `lookahead_time`, min, max)；前视点偏离 > `rotate_to_heading_min_angle` 时原地转向；急弯（半径 < `regulated_linear_scaling_min_radius`）和接近终点（剩余 < `approach_velocity_scaling_dist`）时减速，不低于各自的最低速度；不倒车（阿克曼模式除外，见下）。
- 有状态的到点检查（同 Nav2，对的是路径的最后一个点：规划器把被挡的目标挪到附近空格时就是那个点）：离它 ≤ `xy_goal_tolerance` 后锁定位置，原地转到目标朝向（≤ `yaw_goal_tolerance`）→ `SUCCEEDED`。
- 停车（目标仍 `ACTIVE`）：碰撞停车区内扫描点**多于** `stop_zone_max_points`（同 Nav2 collision_monitor：点数 > max_points，Tracer 3 即 4 个点起停）；按当前指令预测 `max_allowed_time_to_collision` 内轮廓会碰到扫描点；没有路径 / 空路径；路径超过 `path_timeout_s` 没更新；扫描超过 `scan_timeout_s`；位姿超过 `pose_timeout_s` 没更新（位姿冻结时不按旧位姿开）。
- 路径比它的目标先到时先存着，目标到了再用（Dora 不保证两路消息的先后）。
- `ABORTED`：当前目标收到错误路径（带规划器的原因）、`progress_movement_time_allowance` 内没移动 `progress_required_movement_radius`。`CANCELED`：`cancel` 输入，或新目标顶替（`preempted`）。旧节点规划失败时还会沿旧路径开，现在会停。
- **阿克曼模式**（`allow_reversing`；tools/profile 只给 `kinematics.type: ackermann` 的车生成，连同 `max_reverse_vel`、`max_curvature` = 1 / 最小转弯半径、`use_rotate_to_heading: false`、`final_heading_in_place: false`；都不在模块默认文件里，差速车一切照旧）：路径按每个点的 `dir`（hybrid_astar；没有 `dir` = 前进）在换向点切段，最近点、前视点、接近减速都只看当前段（前视点不跨换向点，车减速开进换向点）；v 的符号 = 段的方向，限在 [−`max_reverse_vel`, `desired_linear_vel`]，|w / v| ≤ `max_curvature`，不原地转。离段末 ≤ `cusp_tolerance`（默认 0.03 m）或已越过段末时输出 (0, 0)，停够 `cusp_dwell_s`（默认 0.5 s）再开下一段，车已在其段末 `cusp_tolerance` 内的段直接跳过；方向改变前一定先停够 `cusp_dwell_s`（重规划的新路径反向开头时也是）；越过最后一段的末点时停住（`overshot`）。到点检查只在最后一段生效（掉头路径的终点就是起点）。`final_heading_in_place` 为假时，位置到了朝向不在容差内 → `ABORTED`（`final_heading`），不原地转。预测碰撞跟着 v 的符号往后扫；四周一圈的停车区不变。

## 输入 / 输出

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

## 参数

`argv[1]` = JSON，键名同 `ControllerParams`（Nav2 参数名）。`config/pure_pursuit_default.json`（默认）= 旧节点的数值（0.18 m/s、到点 0.40 m / 5°、不做碰撞检查），另加位姿超时 1.0 s。车上用的是由机器人档案生成的 `apps/<apps_dir>/gen/pure_pursuit.json`（Tracer 以前手写的 `pure_pursuit_tracer.json` 在 `tests/golden/tracer_mini/`；superlio_bringup `nav2_tracer_map.yaml`：0.2 m/s、前视 0.3–0.9 m、到点 0.05 m / 0.1396 rad、进度 0.3 m / 15 s、停车区 = 轮廓外扩 0.10 m、`max_points` 3、扫描超时 1.0 s；路径超时 2.5 s = 规划器 2.5 个周期；位姿超时 0.5 s）。

## 测试

`ctest --test-dir build -R "Rpp|ControllerParams|Ackermann"`。
