# hybrid_astar_dora

阿克曼车（会倒车）的全局规划：Hybrid-A*，状态是 (x, y, 朝向)，运动基元是前进、倒退各配左满舵、直行、右满舵，用 Reeds-Shepp 曲线收尾，终点带朝向。输入输出和 `astar_planner_dora` 一样，数据流按档案的 `kinematics.type` 把它放进全局规划器的位置（节点 id 仍是 `astar_planner`）。不依赖 ROS，也不依赖 OMPL。

## 代码从哪来

- `core/`：搜索核心拷自 [bmegli/hybrid-a-star](https://github.com/bmegli/hybrid-a-star)（Apache-2.0，2020 年 Nav2 Smac 的无 ROS 版本），Reeds-Shepp 拷自 OMPL 1.7.0（BSD）。逐文件的来源、提交、许可证和改动见 `core/PROVENANCE.md`；对照 Nav2 Humble 的改动有：规划时间上限、analytic expansion 不再改动已访问节点的位姿、倒车惩罚算在倒车的那一步上。
- `src/`：适配层（本仓库写的）。

## 行为

- **代价地图**和 astar 一样（`nav_costmap::Costmap2D`：静态图 + `scan` 障碍层 + 膨胀，内切半径取车体外廓的）。
- **碰撞**：按车体外廓（多边形，原点是后轴中心）在代价地图上查，外廓下面有一格是障碍格（或 `unknown_is_lethal` 时的未知格）就算碰撞：外廓的边压到的格，和格心落在多边形里面的格。膨胀只影响代价（离障碍越近越贵；代价只看边压到的格），不挡路；和墙要留多少余量，由档案推导时把外廓放大来定。
  - 和上游（bmegli、2020 年 Nav2 Smac）以及 Nav2 都不同：它们只查多边形的边（Nav2 Humble 另外看一眼中心格的代价，只能发现内切圆里的障碍），运动基元一步约 0.18 m（R 2.1 m、0.05 m 格时），比这还细的障碍（柱子、椅子腿、扫描层里的一个点）会整个落在外廓里面而查不出来。这里每次规划先把碰撞格做成累加表（地图大小，O(格数)；适配层和核心的检查器各一张），多边形的外接框里没有碰撞格就不再细查，否则逐行数格心在多边形里的那一段，每行 O(1)。规划用时和只查边时一样（`core/PROVENANCE.md`）。
- **每次规划新建一个搜索**：核心的运动表是静态的（整个进程共用），这样不同配置的规划器在一个进程里互不干扰。
- **起点、终点检查**（按这个顺序）：`start_off_map`、`start_in_lethal`（起点外廓碰撞，除非可以"起点脱困"，见下）、`goal_off_map`、`goal_blocked`（目标处外廓碰撞）；起点离目标已在 `goal_tolerance_xy` / `goal_tolerance_yaw` 以内时，直接给只有一个点（目标）的路径，`dir` +1；否则路径终点（目标节点）处外廓碰撞也是 `goal_blocked`。
- **最后进场**（`final_approach_m`，模块默认 0.8 m，代码默认 0 = 关；只有阿克曼车用 Hybrid-A*；2026-12-01，`docs/superpowers/plans/2026-11-29-uturn.md` 的"近目标短动作二"）：起点离目标不超过 `final_approach_m`（后轴中心直线距离；更远是一段动作的中间，照常规划）、而找到的路径最后一个方向段短于 `final_approach_m` / 2 时，改成先到"进场位姿"（目标沿其朝向往后退 `final_approach_m`：前进进场；往前 `final_approach_m`：倒车进场），再从那条路径的终点直线开到目标。两种都试，进场直线（目标朝向的外廓每半格查一次）和到进场位姿的路径都通的里面取"长度 + 每个换向点 0.3 m"小的；都不行就用原路径。用上时路径 / `plan_info` 带 `"final_approach": true`，日志行有 `final approach`。迟滞：进场位姿离目标 `final_approach_m`，直接路径最后一段只要 ≥ 一半就保留，所以在进场位姿的换向点上重规划仍是那条直线。最后一段原本就够长的路径逐位不变（单元测试 `FinalApproach.LongFinalSegmentUnchanged`）。
- **起点脱困**（`start_escape_footprint`、`start_escape_m`，阿克曼档案才生成；2026-11-30 实车 B 的教训，`docs/superpowers/plans/2026-11-29-uturn.md` 的"起点脱困"）：规划用的外廓是车体外扩 `stop_zone_margin + plan_clearance`（默认 0.15 m）；车停在离墙 0.10–0.15 m 的地方（换向点上重规划时常见）时，这个外廓已经压到墙的格，但车体加停车区（外扩 `stop_zone_margin`，控制器按它停车）还空着。这时不报 `start_in_lethal`，而是：
  - 只在 `start_escape_footprint`（档案生成的是车体外扩 `stop_zone_margin`）在起点也碰撞时才报 `start_in_lethal`（实时扫描障碍同样算）；
  - 否则照常搜索，但离起点（后轴中心的直线距离）`start_escape_m`（默认 1.0 m）以内的位姿，规划外廓碰撞也算可走，只要 `start_escape_footprint` 不碰、且规划外廓下的碰撞格不比起点多（不往余量里更深处开）；超出这个距离照常要求规划外廓不碰。目标、目标节点的检查不放宽。
  - 这一段的格代价取规划外廓的（碰撞格是 254），所以搜索尽快离开余量区。和 Nav2 Smac 起点在膨胀区里照样规划是一个意思：Nav2 的膨胀只是代价，这里的余量是外廓放大，所以在开头一段换成小一圈的外廓。
  - 用上了的那次规划：路径 JSON 和 `plan_info` 带 `"start_escape": true`，日志行在换向点数后面多一个 `start escape`。起点不在余量里时路径和以前逐位相同（单元测试 `StartEscape.StartClearOfTheMarginIsUnchanged`）。
  - `start_escape_footprint` 为空或 `start_escape_m` 为 0 时关掉（模块默认文件是空的）；`start_escape_m` 可经档案 `modules.hybrid_astar` 调，外廓是派生值。
- **目标就在一步之内**（到目标节点的 Reeds-Shepp 长度 < 2√2 格，核心会把它报成“没找到”）：直接用到目标节点的 Reeds-Shepp 曲线，每隔一格查一次外廓，碰撞就是 `no_path`。（到精确目标的曲线可能是一段长得多的掉头动作，所以不走它。）
- **搜索**：从精确的起点搜到目标所在的格和朝向分箱，目标节点取离目标最近的格点（格角）和朝向分箱（四舍五入，钳在地图和分箱范围内），所以一般情况下（解析尾巴落在格点上）路径终点离目标不超过半个格对角线、半个分箱（0.05 m 格、72 个分箱时 ≤ 0.035 m、≤ 0.044 rad）。**最坏情况**：运动基元落在目标节点的格里时，核心会把节点的位姿改成落点位姿（`getNeighbors`），路径就终止在那个落点，离目标可达约 1.5 格、1.5 个分箱（≈ 0.106 m、≈ 7.5°）；参考档案的 xy 容差是 0.10 m，调容差时要算上这个。
- **失败**：发 `error: true` 和理由，不抛异常。搜到 `max_iterations` 或 `max_planning_time_s` 还没找到是 `search_limit`，搜完了没有路是 `no_path`；核心抛出的异常也当 `no_path`。`allow_reverse` 为假时，要倒车的路径也是 `no_path`（核心总是前进、倒车一起搜）。
- **失败恢复**（同 astar）：`no_path`、`goal_blocked`、`start_in_lethal` 时先清掉扫描障碍，再试一次，还不行才发错误路径。
- **每次规划一行日志**：节点每规划一次（重发不算）打一行，计时是 `steady_clock` 包住 `plan()`（含失败恢复的第二次）：`[hybrid_astar] plan for <goal_id>: ok, <N> poses, <C> cusps, <T> ms, <I> iterations`；出错是 `[hybrid_astar] plan for <goal_id>: <reason>, <T> ms, <I> iterations`。换向次数 C 是相邻两点 `dir` 不同的次数。迭代数 I 只算最后送出的那次搜索（失败恢复的第二次尝试，如果有；第一次的不算）。
- **重规划请求**（控制器的 `replan` 输入，阿克曼车的数据流才接）：`{"goal_id","seq"}` 是当前目标的、且这个目标已经规划过一次时，下一次检查马上从当前位姿规划（不管 `replan_period_s`），路径带 `"replan_seq": seq`；失败（含失败恢复的第二次）发带 `replan_seq` 的错误路径，控制器沿原路径继续（不结束目标），之后的重发仍是上一条成功的路径。成功后重发的是新路径（不带 `replan_seq`）。日志行是 `plan for <goal_id> (replan <seq>): ...`。
- **`plan_info` 输出**：每次规划（不含重发）发一条小消息 `{"timestamp","goal_id","ok","poses","cusps","length_m",("reason"),("replan_seq")}`，nav_logger 记下来；`run.py live goal` 按目标第一条规划的长度和换向点数定等待时间。
- **目标朝向**：`goal` 带 `yaw` 就用它；不带时取第一次规划时从车到目标的方向（车离目标已在 `goal_tolerance_xy` 以内时取车的朝向：几厘米的方向是噪声），之后重规划不变。

## 路径

- 每个点是 `{"x","y","yaw","dir"}`。只读 x、y 的读者不用改。
- `dir`：车走到这个点时的方向，+1 前进，−1 倒车（这一步的位移在车头方向上的投影为负就是 −1；第一个点取第二个点的）。所以**换向点是它那一段的最后一个点**，下一个点的 `dir` 已经反过来了。
- 换向点是真正的掉头处：核心的 Reeds-Shepp 收尾是等距取样的，掉头处一般落在两个样点之间；适配层在相邻两点之间的 Reeds-Shepp 曲线上找到它，单独作为一个点。
- 按 `resample_m` 重采样（每段从换向点重新起算），换向点和终点原样保留；`resample_m` ≤ 0 时不重采样。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `pose` | 输入 | pose_fuser `map_base` 或 hdl 位姿 JSON |
| `goal` | 输入 | `{"id"?,"x","y","yaw"?}` |
| `cancel` | 输入 | 安全门的取消 |
| `goal_status` | 输入 | 控制器的目标状态（可选；终态停止重规划） |
| `scan` | 输入 | LaserScan 二进制（可选，障碍层） |
| `tick` | 输入 | 定时器（可选；没有时每个输入事件后检查要不要规划） |
| `replan` | 输入 | 控制器的重规划请求 `{"goal_id","seq","reason"}`（可选，阿克曼车的数据流接上） |
| `costmap` | 输出 | 全局代价地图，格式同 astar（`msg/README.md`）：有变化时最多 1 Hz，另每 5 s 补发 |
| `path` | 输出 | `{"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y","yaw","dir"}],"error",("reason"),("replan_seq"),("start_escape"),("final_approach")}` |
| `plan_info` | 输出 | 每次规划一条：`{"timestamp","goal_id","ok","poses","cusps","length_m",("reason"),("replan_seq"),("start_escape"),("final_approach")}` |

## 参数

`argv[1]` = JSON，默认 `config/hybrid_astar_default.json`；环境变量 `PLANNER_MAP` 覆盖地图路径。默认文件不针对哪台车：`map_yaml`、`footprint`、`minimum_turning_radius`、`allow_reverse` 由 tools/profile 从档案推导（转弯半径 = 轴距 / tan(最大转向角)，只在加载档案时算一次），所以单独用默认文件启动会报错（`minimum_turning_radius` 必须 > 0）。

| 键 | 默认 | 说明 |
|---|---|---|
| `map_yaml` | — | 地图（必填） |
| `footprint` | — | 车体外廓 `[[x,y],...]`，至少 3 个点，后轴中心为原点 |
| `minimum_turning_radius` | — | 最小转弯半径（m，> 0） |
| `turning_radius_margin` | 0.2 | 规划用 `minimum_turning_radius` + 这个余量（m，≥ 0）：规划半径正好等于最小半径时控制器的曲率限幅没有余量，漂移纠不回来。不从档案推导，可经 `modules.hybrid_astar` 调 |
| `allow_reverse` | true | 假：要倒车的路径算 `no_path` |
| `inflation_radius` / `cost_scaling` | 0.35 / 3.0 | 膨胀 |
| `unknown_is_lethal` | true | 未知格算障碍 |
| `obstacle` | 3.5 / 4.0 | 障碍层的 `obstacle_max_range` / `raytrace_max_range`（m） |
| `replan_period_s` | 0 | 0 = 每个目标只规划一次 |
| `resend_period_s` | 1.0 | `replan_period_s` 为 0 时，目标有效且上次规划成功，每隔这么久把同一条路径（同 `goal_id`、同位姿、新时间戳、下一个 `seq`）再发一次，让控制器的 `path_timeout_s` 检查通过；错误路径、取消、目标结束后不再发；0 = 不重发 |
| `goal_tolerance_xy` / `goal_tolerance_yaw` | 0.10 / 0.10 | 起点已在这个范围内就不搜索 |
| `reverse_penalty`、`change_penalty`、`non_straight_penalty`、`cost_penalty` | 2.0、1.0、1.2、2.0 | 搜索代价（含义同 Nav2 Smac） |
| `analytic_expansion_ratio` | 3.5 | 离目标越近越常试 Reeds-Shepp 收尾 |
| `angle_bins` | 72 | 朝向分箱（5°） |
| `max_iterations` / `max_planning_time_s` | 200000 / 2.0 | 搜索上限，到了报 `search_limit` |
| `max_on_approach_iterations` | 1000 | 传给核心；核心只在有终点容差时用它，适配层要求到达目标的格和分箱（容差 0），所以现在不起作用 |
| `resample_m` | 0.10 | 重采样间距（m） |
| `start_escape_footprint` | `[]` | 起点脱困时起点和开头一段要空着的外廓（`[]` = 关，否则 ≥ 3 个点）；tools/profile 对阿克曼车生成 `base.footprint` 外扩 `base.stop_zone_margin` |
| `final_approach_m` | 0.8 | 最后进场（m，≥ 0；0 = 关，代码默认 0），可经 `modules.hybrid_astar` 调；见上面"最后进场" |
| `start_escape_m` | 1.0 | 起点脱困放宽的范围（m，离起点的直线距离，≥ 0；0 = 关），可经 `modules.hybrid_astar` 调 |

## 测试

`ctest --test-dir build -R "HybridPlanner|HybridCore|HybridConfig|StartEscape|FinalApproach|ReedsShepp|no_ros_in_hybrid"`。`FinalApproach.*`（`test/test_final_approach.cpp`）用同一张实车场地栅格，从 `hunter_near_goal.yaml` 的四个起点规划到 C。`StartEscape.*`（`test/test_start_escape.cpp`）用实车场地的栅格（`test/data/area_3p2x4p6_20261127/`，Xavier 上 `maps/area_3p2x4p6_20261127/site` 的 `map.pgm` / `map.yaml` 的拷贝）和 Hunter 的生成配置，复现 2026-11-30 两次 `start_in_lethal` 的位姿并验证修好以后能规划到 B。`HybridPlanner.*` 用内存里的 3.2 × 4.6 m 盒子（四周 0.10 m 墙，外面 0.25 m 未知，0.05 m 格）、一个 0.82 × 0.64 m 的测试外廓（原点在后轴中心）和 R = 1.9 m，打印每条路径的点数、换向次数、搜索次数和用时。
