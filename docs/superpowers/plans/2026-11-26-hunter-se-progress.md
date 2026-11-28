# Hunter SE + Helios-16P + HWT9073：进度

设计：`docs/superpowers/specs/2026-11-26-hunter-se-ackermann-design.md`（`49e1f05`）。路线图：`2026-11-26-hunter-se-roadmap.md`。

分支 `feature/hunter-se`，worktree `~/nvme/dora-lab/tmp/DORA_NAV-hunter`，只在本地。仓库外的实验目录是 `~/nvme/dora-lab/hunter/`。（2026-11-28 起不再有"标准答案"保密：计划 4 改向，见"用户的决定"。）

## 计划 1：准备和传感器（`2026-11-26-hunter-se-p1-prep-sensors.md`）

| 任务 | 状态 | 提交 / 结果 |
|---|---|---|
| 0.1 实验目录和厂家资料 | 进行中 | `~/nvme/dora-lab/hunter/` 建好；`agx_sdk` 克隆（`0170c3b`，2020-12）；它的 `HUNTER_UserManual_v1.2.6_S.pdf` 是初代 Hunter 的，不是 SE。缺三份手册（已向用户要） |
| 0.2 可行性试验 | 完成（2026-11-27 用户定了目标） | A 直走、B 侧移 0.5 m、C 转 90°、D 掉头在 3.2 × 4.6 m（四周有墙、外扩 0.15 m）里都有解；R = 1.9 m 时 C 换向 4 次，D 换向 4–6 次、8–10 m。`spike/REPORT.md` |
| 0.3 接线 | 等用户 |  |
| 0.4 CAN 只听 | 完成（2026-11-27，Xavier `can0`，用户 go） | 协议是 AgileX **V2**（0x211/0x221/0x251–253/0x311 50 Hz，0x261–263 10 Hz，0x361/362 2 Hz），以仓库的 `ugv_sdk`（`HunterBaseV2`）为准，agx_sdk 的 V1 不适用。listen-only 下没人回 ACK，Hunter 无限重发 0x251，所以用正常模式只收（TX 0）。当时 0x211：急停、待机、27.5 V、无故障 |
| 0.5 Tracer 自启（条件） | 等用户 |  |
| 1.1 rslidar 配置路径 | 完成 | `ec6706b`；GTest 4 + `no_ros_rslidar_sdk` |
| 1.2 独立 IMU、`point_format`、`@IMU@` | 完成 | `633606e`；pytest 9 个新用例；golden 不变 |
| 1.3 Helios 驱动描述 | 完成 | `47bcece`；pytest 3 个新用例 |
| 1.4 WIT 驱动 | 代码完成，第 6 步等用户 go | `3854ed5`；GTest 11（含伪终端上的超时、CRC 错、拔插）+ `no_ros_wit_imu_dora`；pytest 6 + 4 |
| 1.5 super_lio 读 XYZITRR | 完成 | `63e62eb`；GTest 6；`super_lio_provenance` 过（核心没动） |
| 1.6 hdl 读 XYZITRR | 完成 | `2fe957d`；GTest 3；不认识的 `input_format` 启动时报错 |
| 1.7 传感器档案和台架 | 完成（2026-11-27，在 Xavier 上） | `da40a17`；第 4–5 步：Xavier 容器里 120 s，传感器装在 Hunter 上、车在地上不动、没有底盘节点。IMU 199.5 Hz，点云 10.00 Hz，super_lio 最后 60 s 位置散布 0.010 m（600 个位姿）、偏航散布 0.21°，坏 JSON 0，节点日志里没有坏帧。档案改成 eth0 / 10.0.0.100 / 雷达 10.0.0.200 / 6699 / 7788、IMU 230400。停止时 rslidar 崩溃（`stop()` 第二次 `join` 抛 EINVAL；IMU 解析线程从不 `join`），已修 `source_driver.hpp`，复跑后数据流 Finished。台架文件在 `/home/demo/dora_nav_x/work/hunter_bench/` |
| 1.8 回归和进度 | 完成（第 3 步由计划 2 Task 12 补上） | 完整编译 8 分 23 秒；ctest 380/380；pytest 985；viz_overlay 76；四个新的或改过的节点 `ldd` 里没有 `/opt/ros`。第 3 步（Tracer L2）：计划 2 Task 12 在 `7411c0e`（包含计划 1 的全部提交）跑过，退出码 0，`level: L2`，43 PASS |

## 计划 2：阿克曼框架（`2026-11-27-hunter-se-p2-ackermann.md`）

计划提交 `991be80`；子代理驱动执行（用户 2026-11-27 定）；只用仿真和 vcan0。测试数字取自执行账本（`.superpowers/sdd/2026-11-27-hunter-se-p2-ackermann/progress.md`，不进 git）。

| 任务 | 状态 | 提交 / 结果 |
|---|---|---|
| 1 Reeds-Shepp（拷自 OMPL 1.7.0） | 完成 | `fd1b465`，修复 `b6d0eff`（`no_ros` ctest 原来是空过的）；评审 1 轮修复后通过 |
| 2 Hybrid-A* 核心（拷自 bmegli） | 完成 | `a193295`，修复 `87f4d94`；GTest 12/12 → 13/13（新增 `HybridCore.WavefrontFollowsMapWidth`，RED 56.57 对 127.28）；上游 analytic expansion 的 `reserve` 错修了，记进 PROVENANCE |
| 3 规划器适配层和节点 | 完成 | `4a27035`，修复 `5324409`（短 Reeds-Shepp 路径做碰撞检查；倒车惩罚按 Humble 算在倒车那一步）；GTest 35/35 → 39/39（打乱顺序跑 3 遍）；`ldd` 0 个 `/opt/ros`。盒子里从起点、R = 1.9 m：直走换向 0 次，侧移 2，转 90° 2，掉头 8 |
| 4 档案的阿克曼运动学、规划器的位置 | 完成 | `ac7a786`；`test_ackermann_profile.py` 17 个用例；profile + conformance 996 过；golden 不变（golden + 阿克曼 123 过） |
| 5 控制器的阿克曼模式 | 完成 | `de6a5fc`、`a8ca68c`，修复 `f50e9fd`（回环路径的到达锁存；最近点只在弧长窗口里找）；ctest 45/45 + `no_ros`，pytest 52；差速模式在 720,600 个随机闭环输出上和改前逐字节相同；2,000 个随机阿克曼场景（106 万步）0 次违例 |
| 5b 规划半径余量、重发路径（主控插入） | 完成 | `32ba001`；hybrid ctest 43/43，profile 测试 185，`ldd` 0；余量 0.2（R 2.1）时从起点转 90° 换向 6 次、掉头 8 次 |
| 6 安全门的倒车下限 | 完成 | `11d94ab`；ctest Gate 47/47，pytest 52 |
| 7 sim2d 的单车模型 | 完成 | `26f501b`；ctest Sim2D / SimConfig / SimGarage 16/16，`test_sim2d_render.py` 4 |
| 8 合成场地 3.2 × 4.6 m | 完成 | `b4b41f1`；profile 测试 189；地图不进仓库，在 `~/nvme/dora-lab/hunter/maps/sim_box_3p2x4p6`（106 × 78 格，点云 3120 点） |
| 9 一致性检查认识阿克曼 | 完成 | `23e85cb`，修复 `e50ca94`（转向探测之后再走一段，C4 才有运动中的底盘）；conformance + profile 1011 → 1012 过 |
| 10 阿克曼参考车 `ref_ackermann` 和 selftest | 完成 | `3b6c511`；conformance + profile 1102 过；进程内 L1：`good_ackermann` 24/24，B13–B15 各自只有 C3 FAIL。第 4 步（要 vcan0）在 Task 12 里做：L1 退出码 0，`level: L1`，33 PASS，没有 FAIL / SKIP，45 秒 |
| 11 指南和契约 | 完成 | `7411c0e`；conformance + profile 1102 过 |
| 12 整体验证 | 完成 | 见下；`kit.yaml` 的 `claims` 改成 2 |

Task 12（HEAD `7411c0e`，代码没改，没调参：档案就是 Task 10 的值）：

- 第 1 步：完整编译；ctest 449/449；pytest（conformance、profile、wit_imu 工具）1108 过；`test_viz_overlay.py` 76 过。
- 第 4 步：`hybrid_astar_dora_node`、`pure_pursuit_dora_node`、`cmd_gate_dora_node`、`sim2d_dora_node` 的 `ldd` 里 0 个 `/opt/ros`。
- 第 2 步：`run.py check --robot ref_ackermann --site sim_box_3p2x4p6 --level 2` 退出码 0，`level: L2`，46 PASS，没有 FAIL / SKIP，137 秒。
- 第 3 步：Tracer `run.py check --robot tracer_mini --site garage_20261121 --level 2` 退出码 0，`level: L2`，43 PASS，149 秒；`run.py selftest` 21/21 PASS，884 秒；`run.py`、`tools/conformance/README.md`、`docs/ROBOT_KIT.md` 里写的"约 18 分钟"按这次改成"约 15 分钟"。

L2 的四个目标（一个接一个，从上一个目标的终点出发；限时每个 60 秒）：

| 目标 | 用时 | 换向（停车）次数 |
|---|---|---|
| A 直走 (2.0, 1.6, 0°) | 4.4 s | 0 |
| B 侧移 (3.5, 2.1, 0°) | 13.1 s | 3 |
| C 转 90° (2.3, 1.6, 90°) | 20.7 s | 3 |
| D 掉头 (1.0, 1.6, 180°) | 23.9 s | 5 |

用时是 `sim_cmds.log` 里每个 `S2.goal.*` 的 `elapsed_s`（发目标到收到 SUCCEEDED）。规划器不记路径、仿真不记轨迹，所以换向次数数的是控制器日志 `out/<uuid>/log_pure_pursuit.jsonl` 里每个目标 ACTIVE 到 SUCCEEDED 之间进入 `cusp_stop` 的次数（节点只在原因变化时打一行），即车在换向点停下的次数。它可能比路径里 `dir` 的变化少：短于 `cusp_tolerance`（0.03 m）的段不再停一次；最后一段在目标容差里就不开。到达时的 xy / 偏航误差没有记录，只知道在 0.10 m / 0.20 rad 以内。

### 计划 2 执行中的裁定（详见执行账本）

- Task 1：`no_ros` 检查保留计划给的词（`rclcpp|ros/|ompl|nav2_|tf2`），但按 `#include *[<"](...)` 匹配，和现有模块一样（`astar_planner_dora/CMakeLists.txt:18`）：规格要的是不用 ROS 头文件、不用 OMPL。
- Task 2：上游 `a_star.tpp` 的 `reserve(num_intervals - 1)` 错（目标离起点不到 √2 格时回绕，`bad_alloc`）在范围内修，记进 PROVENANCE，带 RED 回归测试：规格让对照 Humble Smac 修 analytic expansion 的错。
- Task 2：`NodeSE2::computeWavefrontHeuristic` 里函数内 `static` 的邻格偏移去掉（同一进程里换一张宽度不同的地图，启发值就错），带回归测试。
- Task 3：`max_planning_time_s`：核心加上从 Nav2 Humble 移植的规划时限（每 N 次迭代看一次时间），记进 PROVENANCE；适配层把失败分成 `search_limit`（用满了次数或时间）和 `no_path`。
- Task 3：每次 `plan()` 新建一个 `AStarAlgorithm`：核心的运动表是静态的，重用的实例可能用别的规划器的运动表。
- Task 3：起点已在目标容差里：成功，路径只有一个位姿（目标，dir +1）；目标在一个格点步以内（Reeds-Shepp 长度 < 2√2 格）但在容差外：适配层自己用 `ReedsShepp::interpolate` 出路径（核心对只有一个位姿的路径报找不到）。
- Task 3：接受移植 Humble 的 `getAnalyticPath` 位姿处理（`a_star.tpp` 约 25 行，PROVENANCE，两个 RED→GREEN 核心测试）：去掉掉头里 7 cm 的来回和 `backtracePath` 可能的死循环。
- Task 3：`allow_reverse false` 只把要倒车的路径判成 `no_path`，是已知限制、不是缺陷（用户选的是能倒车的方案 B，Dubins 在 Task 2 去掉了）；Task 11 的文档写明 `max_reverse` 为 0 的阿克曼档案，规划器拒绝任何要倒车的路径。
- Task 3：适配层插在核心采样之间的换向点不做碰撞检查，保持原样：所有 Hybrid-A* 的采样之间都不查；最坏 1.6 mm，不到 5 cm 格子的 1/30，Task 4 又把规划用的外廓外扩 0.15 m。
- Task 4：Hybrid 规划器的外廓按外扩后的生成：`render_configs.py` 里在 `STOP_ZONE_MARGIN` 旁边加 `PLAN_CLEARANCE = 0.05`，`_derive_hybrid` 的外廓 = `_grow(base.footprint, STOP_ZONE_MARGIN + PLAN_CLEARANCE)`：设计 §3 要规划器让 RPP 的停车圈空着。
- Task 5：阿克曼模式下 xy 的到达锁存只在最后一个方向段上生效（掉头路径的终点就是起点）；加一个掉头形状路径的测试。
- Task 5：短于 `cusp_tolerance` 的段：车到换向点、停够了、下一段的终点已在 `cusp_tolerance` 以内，就不开这段、也不再停，直接往后走；是最后一段就交给到达检查。加一个中间短段的测试。
- Task 5（疑虑 1）：倒车障碍的测试点放在外廓和停车区之外、倒车扫过的区域之内（外廓后 0.17 m）；计划写的 0.3 m 在 0.2 m/s × 1.0 s 下扫不到。
- Task 5（疑虑 3，控制器）：`cusp_tolerance` 默认 0.03（计划写 0.10）：0.10 会在每个换向点前 0.10 m 就停，下一段从路径外起步。
- Task 5（疑虑 3，规划器）→ 主控插入 Task 5b：`turning_radius_margin`（默认 0.2，在默认文件里，可用 `modules.hybrid_astar` 调），规划用 R_min + 余量，控制器仍按 1/R_min 限曲率；R_min 仍只在档案里。
- Task 5（疑虑 4）→ Task 5b：`replan_period_s` 为 0 时，节点每 `resend_period_s`（默认 1.0，新键）重发当前目标上一次成功的路径（新时间戳和 seq），控制器收到相同路径保留段的进度；`path_timeout_s` 仍是规划器的活性检查，Tracer 不变。
- Task 6：计划的行号过时，按实际位置实现：vx 限幅在 `gate_logic.cpp:30` 的 `if (p_.max_vx)` 里，公式照计划；模块 README 的配置键一行也更新。
- Task 6：接受实现者的更正：读取在 `src/cmd_gate_node.cpp` 的 `loadParams`（上一条对读取位置的判断错了）；读取函数没加 gtest（在匿名命名空间里，要重构），用节点读临时 JSON 的手动运行作证据。
- Task 6：评审的小问题"Tracer 的启动日志多打印 `min_vx off`"和规格"Tracer 的日志不变"冲突 → 最终评审的修复波次里必须改：只在设了 `min_vx` 时打印。
- Task 9：转向探测（0.0, 0.2，1.0 s）只在阿克曼的用例里跑（只给 `C3.no_turn_in_place` 用），Tracer 的 L1 命令序列和时间不变。
- Task 9：接受 `C3.no_turn_in_place` 的判定窗从 `t_tip + RESPONSE_S` 开始：别的窗口也这样，免得把前一步倒车的减速算进来。
- Task 9（计划带来的问题）：转向探测仍在 C3 之后，但阿克曼车在它后面、`stream_off()` 之前再走一段 `(cmd_v, cmd_w)`（`CMD_WINDOW_S`），C4 的触发才来自运动中的底盘；加测试。
- Task 10：`test_bads` 里"B13：cmd (0.3, 1.0) 得 steer 0.9"是笔误：B13 不限转向角，steer = atan(0.6 × 1.0 / 0.3) = atan 2 ≈ 1.107，测试断言这个值。
- Task 10：到第 4 步时没有 vcan0，就先提交其余部分，第 4 步记为待做（在 Task 12 里做了，见上）。
- Task 11：最终评审的修复波次里必须改（只是文档和注释）：(a) `ROBOT_KIT.md` 第 5 步"场地要放得下最小转弯圆加车身"对参考场地不成立（宽 3.2 m，圆 3.8 m），改成留出倒一把再前进的空间；(b) `robots/ref_ackermann/robot.yaml:51` 和 `kit.yaml:8` 注释里的"Hunter SE"（`kit.yaml` 那一处在 Task 12 改 `claims` 时已经去掉）；(c) 文档要说 `sim_box_3p2x4p6` 的地图在仓库外、怎么重新生成（`make_box_site.py`）。

### 计划 2 的最终评审和修复（2026-11-27）

- 最终评审（opus，`991be80..edbe89a`）：修完再合并。1 个严重、7 个重要、10 个小问题。Tracer 和 Go2 生成的配置和数据流与 `991be80` 逐字节相同；账本里的裁定都判为合理。
- 一次修完（`373b7fe` 规划器、`118c8ff` 安全门、`b20a1ce` 一致性检查和参考车、`ddcafe5` 文档）：
  - C1：目标就在车所在的格子、朝向反了，而这一格是未知格或离小障碍物太近时，核心在空队列上取元素，段错误。改成 `while (!q.empty())`，记进 PROVENANCE，加 RED 测试。
  - I1：碰撞检查只看外廓的边，比一步（约 0.18 m）细的障碍物会落进车体里。现在外廓里面的格子也算碰撞（每次规划建一张累加表做快速判断）；外廓里没东西时路径和原来逐位相同，耗时变化在 ±2% 以内。记进 PROVENANCE 和模块 README。
  - I2 安全门只在设了 `min_vx` 时打印它，Tracer 的启动行和 `991be80` 相同；I3 `ROBOT_KIT.md` 的场地大小改成"留出多点掉头的空间"；I4、I6 参考车和规划器模块里去掉 Hunter 的字样（测试车改叫 `testCar()`）；I5 写明合成场地的地图怎么重新生成；I7 参考驱动收到读不出的急停也执行停车流程；M1 不带朝向、就在车所在位置的目标用车的朝向；M4–M7、M10 是注释和文档。
- 验证：ctest 459/459，pytest 1119，`ldd` 0 个 `/opt/ros`；`ref_ackermann` L2 46 PASS，A 4.41 s / 0、B 13.15 / 3、C 20.70 / 3、D 23.89 / 5，和 Task 12 一样；Tracer L2 43 PASS；selftest 21/21（14 分 44 秒）。
- 复审（opus）：14 条都修好了，没有新的严重或重要问题。
- 裁定：
  - 修复范围按评审员的建议；I1 现在就修，不只写成已知限制（设计要求按外廓加余量检查碰撞，计划 3、5 会有真障碍物）。
  - I6 指的是 Hunter 的事实（尺寸、外廓、协议），不是"Hunter"这个词；剩下的来源标注（"Hunter SE plan N"）、本机路径、原有的 `ugv_sdk` 里的 Hunter 代码，留到计划 4 准备严格 worktree 时处理。
  - 残留的小问题不再修：`test_hybrid_planner.cpp:349-362` 的注释（I1 让那两个测试在波前之前就被拒绝）、`ROBOT_KIT.md:125` 一句"倒车时 w 自然是负的"只对探测命令成立 → 计划 4 的文档整理。
  - `ref_ackermann` 的车体（0.82 × 0.64 m）、转弯半径（1.9 m）、后轴位置（0.15 m）和 Hunter SE 相同（轴距不同：参考车 0.6 m，Hunter 0.55 m，用户 2026-11-27 更正，记进事实表）。计划 4 之前由用户定：改参考车的数，或者让计划 4 的评审员核对代理的数从哪来。
- 留给后面的计划：
  - 计划 3（真地图）：91k 次扩展的 8 m 路线约 1.8 s，上限 2.0 s；每次规划建表约 10 ns / 格（400 万格约 40 ms）；目标节点取格子的下界不是最近点（M3，参考车要 0.10 / 0.20 的容差就是因为它）；Reeds-Shepp 尾段的目标是格点坐标（账本 65）。
  - 计划 4（严格规则的代理）：上面那条参考车数字的决定；来源标注、本机路径、`ugv_sdk`；`ROBOT_KIT.md:5`、`ROBOT_PROFILE.md:5` 指向 `docs/superpowers/`；`new_kit.py` 没有阿克曼脚手架；`minimal_tracer_driver.py` 收到坏急停不停车；规划器和控制器的到达容差分开设（M2）。
  - 计划 5（实车）：换向停顿按实测静止算（M8）；进度检查看不到多点掉头的进展（M9）；换向点上横向偏差、底盘滞后的控制器测试；`cusp_dwell_s` / `cusp_tolerance` 不能从档案调；车所在位置外扩外廓里有扫描点或地图斑点时报 `start_in_lethal`，恢复动作清掉全部扫描点再规划会忽略活障碍物；被挡住时重规划。

## 计划 3：建图（`2026-11-27-hunter-se-p3-mapping.md`）

计划提交 `27e5dbe`；子代理驱动执行（用户 2026-11-27 定）。阶段 A（Task 1–5）是代码和文档，不碰硬件；阶段 B（Task 6–9）是硬件，主会话做。测试数字取自执行账本（`.superpowers/sdd/2026-11-27-hunter-se-p3-mapping/progress.md`，不进 git）。

| 任务 | 状态 | 提交 / 结果 |
|---|---|---|
| 1 Hybrid-A* 的目标取最近的格点、每次规划一行日志 | 完成 | `70ddc0b`，修复 `3ef592f`（`GoalInLastCellRoundsOnMap` 原来够不到夹取，改成局部全空闲栅格，去掉夹取后会失败）；hybrid ctest 56/56，`ldd` 0；`sim_box` L2 46 PASS，A 4.47 s / B 13.2 / C 20.75 / D 26.5（计划 2 Task 12 的 D 是 23.9） |
| 2 `render.py --flow mapping\|localization` | 完成 | `3233c2b`；`test_flows.py` 14/14，profile + conformance 1127 过；`tracer_mini` 和 `go2_mid360` 的 nav 生成 30 个文件和基线 sha256 逐字节相同 |
| 3 `tools/map/pcd_to_grid.py` | 完成 | `3c139ab`；`tools/map/tests` 9 过；garage 对照：占用 5022 / 空闲 12963 / 未知 20911（共 38896 格），原点 (-3.95, -6.25)，`map.pgm` 和 `map.yaml` 与 ROS 做的原件逐字节相同 |
| 4 `tools/map/loc_check.py` | 完成 | `e7d854c`，修复 `9de9e4c`（每个流的存活判据、`end_pose` 取窗口内、LIO 的 `jump` 也算）；`tools/map/tests` 28 → 35 过（红 7） |
| 5 文档和回归 | 完成（阶段 A 到此结束） | 本提交（回归数字见下）；`tools/map/README.md`、`docs/ROBOT_PROFILE.md` 的"做一个新场地（不用 ROS）" |
| 6 准备 | 完成（2026-11-27，Xavier） | 安装位置 `cb7999c`、`c1bfc08`（Helios yaw π）；标记上静止 120 s：IMU 199.9 Hz、点云 10.00 Hz、odom 散布 0.012 m / 0.33°。Orin 停 `dora-nav` 不适用（用 Xavier） |
| 7 遥控建图 | 完成（2026-11-27，用户遥控） | `maps/area_3p2x4p6_20261127/raw`（Xavier）：`map.pcd` 103,850 点；275 s、34.2 m；回到标记时离原点 0.111 m（≤ 0.15）、偏航 3.7° |
| 8 栅格、场地、仿真 | 完成（2026-11-27） | 地面有 1–2° 坡（用户量）：`pcd_to_grid` 加 `--floor-plane`（`2b828ed`），拟合 1.37°；建图时站在标记旁的人用 `--clear-box` 清掉（`a84aa97`，用户确认）。D 改为 (0.4, 0, 180°)（用户定：原点处车头离近墙 6–15 cm）。仿真 L2：46 PASS；规划 3.9–4.7 ms，换向 0/3/3/4。雷达高度按点云定为 0.557 m |
| 9 定位检查 | 完成，带一个已知问题（2026-11-28，用户定） | 静止：通过（标记上 xy 0.034 m、yaw 0.85°；朝向门槛用户改为 1.5°）；慢开：回标记 0.032 m、1.1°，可信 97.7%，34.9 m；一次急打方向后约 5 s 定位丢失并自动恢复（tracking 2 行、jump 29 行，FAIL），用户接受，见下面"计划 3 阶段 B 结果" |

### 计划 3 执行中的裁定（详见执行账本）

- 定位数据流的 `nav_logger` 沿用 nav 模板的输入 id（`refine_state`、`refine_initialpose`、`trust`、`map_base`、`hdl_pose`、`lio_odom`），文件名就是 `trust.jsonl`、`refine_state.jsonl`、`map_base.jsonl`，和 `loc_check` 读的一致。
- `test_nav_flow_is_the_default` 照计划保留（`--flow` 默认 `nav` 后它近乎恒真）；Tracer 逐字节不变靠 golden 加 Task 2 第 4 步的 sha256 对比。
- `--configs-only` 和 `--flow mapping|localization` 一起用是用法错误（退出码 2，信息点出两个参数）：两种流是为了生成数据流，`--configs-only` 只给 nav。
- `loc_check` 的窗口按每行的 `recv`（主机收到的时间，三个文件共用）算，不用 `msg.timestamp`；坏行跳过并计数；文件在但没有可用行判 FAIL，文件缺失退出码 2；偏航差包到 [-180, 180)。
- Task 1：`GoalInLastCellRoundsOnMap` 加强而不是照计划原样保留：它要真的够到夹取，否则钉不住"取整不会出图"。
- Task 4 修复：三个流各自要有存活判据（最后一条离窗口末尾 ≤ 2.0 s，窗口内没有 > 2.0 s 的空档）；`end_pose` 取窗口内的 `map_base`；`no_jump` 也数 `lio.reason == "jump"`。依据：`loc_trust.cpp:94` 把 LIO 的问题写成顶层 `lio:<int>`，LIO 的跳变是 `msg.lio.reason == "jump"`（`lio_health.cpp:25`），原来的 `no_jump` 看不见。
- 建图数据流强制 `lio.map.*` 五个键（`save_map`、`save_map_dir`、`map_name`、`if_filter`、`ds_size`），盖过 `modules.super_lio` 里的同名覆盖；不报错，写进 `ROBOT_PROFILE.md`（比改成报错便宜、而且可见）。
- 阶段 B 由主会话做、每步要用户 go，要等计划 1 的硬件步骤做完；整支分支的最终评审在 Task 5 之后对阶段 A（`27e5dbe..HEAD`）做，阶段 B 的提交（台架安装量、场地、文档）在 Task 9 之后做一次范围评审。
- 留下的小问题不修：`NAV_LOGGER_PATH` 写死 `apps/tracer`；`render_dataflow(flow="localization", site=None)` 直接调用会得到 `TypeError`（命令行挡住了）；`pcd_to_grid` 的 `--drop-isolated` 会把 `--free-bounds` 外的孤立格变成空闲、csv 轨迹接受 nan/inf、`--res <= 0` 之类没有检查；`loc_check` 遇到坏 UTF-8 整个文件退出 2、没有阈值边界上的测试；Task 1 的 `ShortPathNearWallIsCollisionFree` 改了目标之后不再证明精确目标的曲线会撞墙，`lastIterations()` 只报恢复那次的迭代数。
- 存活判据的 2.0 s 假定流是约 1 Hz 或更快（`loc_refine` 每 0.5 s 发一次状态，`trust` 和 `map_base` 跟着里程计）；三个流同时死，只有 `window_long` 挡着。

### 计划 3 阶段 A 的回归（Task 5，2026-11-27）

- 编译：`build/` 已是最新，`cmake --build build -j4` 11 秒、无错；ctest 463/463（计划 2 结束时是 459）。
- pytest（`tools/conformance/tests tools/profile/tests tools/map/tests modules/drivers/wit_imu_dora/tools`）1168 过，2 分 20 秒；`apps/tracer` 的 `test_viz_overlay.py` 76 过。
- Tracer L2（`run.py check --robot tracer_mini --site garage_20261121 --level 2`）：43 PASS，0 FAIL，level L2，2 分 29 秒。第一次启动时测试用的可视化桥 30 秒内没起来（环境错误，退出码 2，没有判定；当时车上部署的 `tracer-nav` 在跑；原因没查），原样重跑一次通过；selftest 里同一座桥正常。
- `run.py selftest`：21/21 PASS，14 分 44 秒。
- 文档里的命令都跑过（用 `sensor_rig_helios_wit` 的建图 / 定位生成、合成盒子点云加合成 `lio_odom.jsonl` 走 `pcd_to_grid.py`、合成记录走 `loc_check.py`）；`dora start` / `dora stop` 只写没跑（不碰硬件）。

### 计划 3 阶段 A 的最终评审和修复（2026-11-27）

- 最终评审（opus，`27e5dbe..3792428`）：修完再进阶段 B。0 个严重、3 个重要、7 个小问题；四个工具在阶段 B 的每个交接处（文件名、格式、坐标系）都对得上，Tracer 的 nav 生成不变，裁定都判为合理。
- 一次修完（`d6714de` 建图数据流、`d7bd4c7` `tools/map`、`f6ec43f` 文档和计划）：
  - I1：建图数据流原来会在 super_lio 崩溃或 IMU 时钟回跳后自动重启它，重启会删掉分段点云、换一个原点，停下时存出的 `map.pcd` 只有重启后那段而且不报错。现在不重启；`pcd_to_grid` 打印轨迹摘要（首尾位姿、终点离原点、最大一步），相邻两点跳 > 0.5 m 就退出码 2。
  - I2：`loc_check --phase drive` 原来把前面静止那段也算进"可信"（开车时 75% 可信也能判过，车没动也全过）。现在"可信"从车开始动算起（打印 `INFO drive_from`），并新增 `moved`：窗口内路程 ≥ 2.0 m。
  - I3：地面高度直方图原来每格 0.1 m，判不了 ±0.05 m。加了 0.02 m 一格的细直方图和一行 `floor estimate:`；`--z-min` 离它不到 0.05 m 时打 `WARNING`。计划 Task 8 的地面关口读这一行。
  - 小问题：Hybrid-A* README 写明最坏的终点误差（约 1.5 格、1.5 个角度格）；`if_filter` 建的是降采样后的扫描；没给 `--trajectory` 时打警告；每次建图用新的 `--map-dir`；只剩分段时缺最后一段；计划 Task 8 写明规划日志在 `<work>/out/<uuid>/log_astar_planner.jsonl`；`--drop-isolated` 不再把 `--free-bounds` 外的格变空闲。
- 验证：pytest（`tools/map`、`tools/profile`、`tools/conformance`）1173 过，含 golden；没有 C++ 改动。复审（sonnet）：全部修好，没有新的严重或重要问题。
- 留下的：定位生成会改写 `apps/<apps_dir>/gen/` 里 nav 共用的配置（计划 3 只用台架档案，碰不到；以后给流单独的配置目录）；`pcd_to_grid` 的 csv nan/inf、`--res` 检查留给计划 4；`drive_from` 在第一条 `map_base` 就是离群点时会退回窗口开头、静止很久时抖动的路程也可能凑到 2 m（车没动仍会因"可信：没开车"判 FAIL）、离起点 0.5 m 内的重启查不出——等阶段 B 的真实运行看是否要紧。

## 计划 3 阶段 B 结果（Xavier，2026-11-27 至 28）

- 事实表用到的值（`handoff/hunter_lab/facts/hardware_facts.md`）：Helios (0.51, 0, 0.557, yaw π)（高度取雷达自己测的地面，出线口朝车头），IMU (0.51, 0, 0.41)，后轴离车尾 0.15 m，轴距 0.55 m；Helios 10.0.0.200 → 10.0.0.100:6699/7788；IMU 230400、0x50；CAN 是 AgileX V2，500 kbit/s。
- 地图：`/home/demo/dora_nav_x/maps/area_3p2x4p6_20261127`（第一次遥控建图：103,850 点，275 s，34.2 m，回环 0.111 m）。地面有 1.37° 坡（用户量 1–2°）。栅格 0.05 m：6844 占用、5435 空闲、23802 未知，共 36081 格；`--floor-plane` 后地面估计 0.01 m；`--clear-box` 清掉建图时站在标记旁的人（57 格）和 1 个孤立格。
- 地图原点是建图开始时车的位置，离标记约 0.22 m：标记在地图里是 (−0.086, 0.208, 2.87°)（两次定位相差 < 2 cm），场地的 `start_pose` 和 A–D 按它换算（用户定）。D 相对标记是 (0.4, 0, 180°)，因为 (0, 0, 180°) 车头离近墙只有 6–15 cm。
- 仿真 L2（ref_ackermann，真地图）：L2，46 PASS；规划 A 3.7、B 4.9、C 4.5、D 5.8 ms，换向 0/2/2/7；仿真行驶 4.4/10.7/17.9/28.4 s。
- hdl 调参（档案 `modules.hdl.ukf.measurement_noise.position: 0.05`，附证据）：默认值静止时位姿爬 0.13 m（xy 散布 0.079）；关 IMU 后 yaw 抖 1.2–1.4°；现值 xy 0.025、yaw 1.27°。
- 静止检查（`loc_check --phase still --still-yaw-deg 1.5`；默认仍是 1.0°，只有 Hunter 用 1.5）：tracking 0/165 行不在 TRACKING，可信 100%，xy 0.034 m，yaw 0.85°（门槛 1.5°），全 PASS。
- 慢开检查（`--phase drive --expect -0.086 0.208 2.87`）：stream 全 PASS，可信 97.7%，回标记 0.032 m、1.1°，移动 34.9 m；**tracking FAIL（2 行 RELOCALIZING）、no_jump FAIL（29 行）**：车在标记前 0.5 m 处 2 s 内前进 0.3 m、转 14°，hdl 比 super_lio 多算 0.13 m 横移，loc_trust 判 jump，loc_refine 判 lost，约 5 s 后自动恢复。同配置上一次开 49.7 m 没有 jump。用户 2026-11-28 定：接受，作为已知问题交给计划 4、5（可能的方向：位置测量噪声在 0.05 和 0.5 之间折中，或急打方向时限速）。
- 阶段 B 整体审查（2026-11-28，独立审查子代理，范围 `a6122b6..HEAD`）：没有 Critical / Important；9 条 Minor 全部处理（`loc_check` 的朝向门槛从全局常量改为 `--still-yaw-deg`，默认 1.0 保持 Tracer 的判据不变；`pcd_to_grid` 共线地面报错、清除框为空时警告、帮助文字、补两个测试；场地文件开头的注释；rslidar 注释）。回归：ctest 463/463，pytest 1184 过 + 1 个偶发（`test_double_client_early_exit`，满负载下替身 10 s 没就绪，单跑通过，没改过 conformance），Tracer L2 43 PASS，selftest 21/21。
- 路上的其他发现：rslidar 停止时崩溃（已修，`63a03f1`）；雷达一度只发 DIFOP 不发 MSOP（重新上电后恢复）；雷达重启期间 eth0 掉线，NetworkManager 撤掉 10.0.0.100，rslidar 绑定失败（启动前要确认 eth0 有地址）；loc_refine 有一次全局重定位 150 s 才成功（其余几秒内）；IMU 静止时输出保持不变（板载欧拉角不可信，我们不用）。

## 实车测试（Xavier，2026-11-28；用户要求在计划 4 之前先上实车）

驱动 `hunter_v2`（`modules/chassis/hunter_dora`，Python；照 `minimal_ackermann_driver.py` 和 Tracer 驱动写），档案 `robots/hunter_se`，场地 `area_3p2x4p6_20261127`。每一步都有用户的 go。

- 离地台架（`modules/chassis/hunter_dora/tools/hunter_bench.py`，车架空、遥控器在手）：0x421#01 后 20 ms 内 control_mode 1；前进 0.05 → 反馈 +0.049，倒车 −0.046；左 / 右 0.15 rad → ±0.149，0.35–0.45 s 到位；零速后 0.25–0.4 s 停；命令停发 0.5 s 后驱动发零、再 ~0.3 s 轮停；撤防后回待机。转向正值向左（打满时报 +0.312，前轮偏左，用户确认）。0.05 m/s 时后轮电机时转时停（反馈 10–100 mm/s 跳），均值对。
- 一致性（vcan0 替身 + 仿真，真地图）：L0–L2 全过（L2，46 PASS，A–D 都到）。
- 离地全栈（雷达、IMU、定位、Hybrid-A*、RPP、安全门、驱动）：车架高 12 cm 后全局重定位 240 s 都失败，手给初始位姿后跟踪正常；车右侧离障碍 0.11 m 时 `start_in_lethal`（正确），挪开 37 cm 后 15 s 内 v 0.30、转向命令正常，`no_progress` 后撤防。
- 落地（每次 preflight → arm → goal → disarm；起点先核对定位在标记上）：
  | 目标 | 结果 |
  |---|---|
  | A′（标记前 0.9 m；A 离车 1.02 m 超过当时 1.0 m 的上限） | SUCCEEDED，4.8 s，差 9.4 cm、4.8° |
  | C（转 90°），转向按中心角发 | ABORTED `final_heading`，49.6 s，差 11 cm、13.5° |
  | C，改按内侧轮角发 | SUCCEEDED，38.2 s，差 8.9 cm、4.3°，换向 6 次 |
  | B（侧移，2.56 m） | SUCCEEDED，11.0 s，差 7.0 cm、4.7° |
  | D（掉头，0.4 m 前、180°） | 两次都没完成：60 s 超时停在 −99°；时限临时放到 120 s，99 s 时 `final_heading` 停在 −127°。每次换向只多转 5–10°，29% 的时间命令为零 |
- 遥控：遥控器在遥控模式时 arm 被拒（`arm_refused:rc_mode`）；行驶中接管 → 同一个 20 ms 周期内撤防（`rc_override`），车走了约 0.17 m。
- 测出的硬件事实（写进驱动 README 和事实表）：
  1. 0x111 / 0x221 的转向角是**内侧前轮**的角度：内侧 0.282 rad 时实测 R ≈ 2.17 m（16 段平均曲率 0.46；按中心角算该是 1.9 m），= 0.55 / tan(0.282) + 0.52 / 2；打满 0.312 → 1.96 m，对上 1.9 m 的规格。驱动把中心角换成内侧角，上限 0.30；档案的中心角上限 0.2636（R 2.04 m）。
  2. 遥控接管时 control_mode 是 **2**（ugv_sdk 的 3 不出现）；驱动把 2 和 3 都当遥控。
  3. 前轮轮距 0.52 m（用户量）。
- 核心里发现并修的解耦问题：nav 数据流的 `nav_logger` 路径写死成 `nav_logger.py`，只有 `apps_dir: tracer` 能找到；现在按 `apps_dir` 生成（Tracer 的生成结果不变，golden 不变）。
- 已知问题（留给计划 5）：D 在这块场地做不到（转弯半径 2.04 m、0.1 m/s 起步慢、终点修朝向时停顿和换向多；方向：揉库时提高最低速度、查停顿、让规划器规划完整的掉头）；到位误差 7–9 cm，贴着 0.10 m 的容差；架车 / 放车会让 super_lio 跑飞（`lio:2`），要重启数据流；车架高后全局重定位失败，要手给初始位姿。

## 用户的决定

- 2026-11-26：设计批准（`49e1f05`）；路线图和计划 1 批准，由主控在会话里执行（`acea55b`）。
- 2026-11-27：测试目标：L2 的 `test_goals` 用 A 直走、B 侧移、C 转 90°、D 掉头四种；L4 先做 A–C，D 放最后、可选。
- 2026-11-28（Xavier 会话）：先上实车再做计划 4；live 的 `max_goal_dist_m` 放到 2.6 m（场地的 B、C）。**计划 4 改向（选项 A）**：用两台车做的是"硬件解耦"——dora_nav 和 Studio 像 Nav2 一样给不同的车用；不再让代理不看答案自己写 Hunter 套件，也不再保密"标准答案"。Hunter 驱动和档案正式进仓库（和 `tracer_agilex` 平级），计划 4 改成用 Tracer 和 Hunter 两个真实例子整理接入指南。
- 2026-11-28（Xavier 会话）：静止朝向门槛 1.5°；标记位姿按定位实测写进场地；慢开中的一次 5 s 定位丢失作为已知问题接受。
- 2026-11-27（Xavier 会话）：Hunter 用 AGX Xavier（容器 `dora-nav-dev:22.04`），不用 Orin。IMU 不改设置，保持出厂的 230400，写进档案。ref_ackermann 保持轴距 0.6（不改成 Hunter 的 0.55）。同意 eth0 改为 10.0.0.100/24（雷达 10.0.0.200 的网段，去掉 eth0 的网关和 DNS），同意台架实跑。车在地上。
- 2026-11-27：硬件先不接，Orin 留在 Tracer 上。顺序：先写并做计划 2（阿克曼框架，只用仿真和 vcan0）；传感器台架在桌上搭，Orin 不动；Hunter 的 CAN 和 Orin 换车等到计划 3（建图）。

## 执行中的裁定（详见执行账本）

- `imu_in_lidar` 不写时仍默认单位变换（现有行为，`test_schema.py:37`）。只有雷达驱动没有 `imu` 输出、档案又没写 `sensors.imu` 时才报错；两个都写也报错。
- `imu` 类驱动生成 `imu.json` 和数据流里的 IMU 节点块放在 Task 1.4 做（要先有 WIT 的驱动描述）。
- WIT 驱动的 `timeout_ms` 默认 8（计划写的是 4）：115200 下 25 字节约 2.2 ms，再加传感器的应答延迟。
- 先做不需要硬件的任务，再把所有硬件步骤一次交给用户。

## 其他

- Orin 在 2026-11-26 20:57 重启过；部署（`831fe26`）的 `dora-nav` 开机自己起来了。重启后 vcan0 没了，Tracer 的 L2 要用户重建 vcan0。

## 待确认的项（已回答的）

（2026-11-28 以前只写"已回答、记入 answer_key"。之后实测的答案直接写在"实车测试"一节和 `modules/chassis/hunter_dora/README.md`。）
