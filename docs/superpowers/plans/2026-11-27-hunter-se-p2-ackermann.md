# Hunter SE 计划 2：阿克曼框架 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 做完设计的阶段 3。让 dora_nav 支持会倒车的阿克曼车：档案、Hybrid-A* 规划、控制器倒车、安全门、单车仿真、底盘契约和一致性检查、一台自编协议的阿克曼参考车、指南。最后在合成的 3.2 × 4.6 m 场地里，用参考车在仿真中过 L0–L2，包括掉头。

**Architecture:**
- **Hybrid-A* 新模块** `hybrid_astar_dora`：核心拷自 bmegli/hybrid-a-star，OMPL 换成拷进来的 Reeds-Shepp。它占数据流里原来的全局规划器位置，节点 id 仍是 `astar_planner`（`sim_suite.py`、`viz_overlay.py`、golden 都引用这个 id），只是按 `kinematics.type` 换可执行文件和配置。
- **阿克曼专有的配置键只在阿克曼车上生成**，所以 Tracer 生成的每个配置都和现在一样。
- **一致性工具**按档案的运动学选探针指令，把替身报的转向角换算成等价角速度再判，并加两项 C3 检查。

**Tech Stack:** C++17、CMake、GTest、nlohmann-json（模块）；Python 3.11、PyYAML、pytest（`tools/`）；dora 1.1.0。

**Spec:** `docs/superpowers/specs/2026-11-26-hunter-se-ackermann-design.md`（`49e1f05`）。路线图：`docs/superpowers/plans/2026-11-26-hunter-se-roadmap.md`。可行性结论：`~/nvme/dora-lab/hunter/spike/REPORT.md`。

## Global Constraints

- **不依赖 ROS（用户定）。** 新代码不引用 ROS 头文件，不链接 `/opt/ros` 下的任何东西，包括 OMPL。每个新的 C++ 模块有一条 `no_ros_<模块>` ctest；新节点二进制的 `ldd` 里没有 `/opt/ros`。
- **Tracer 不变。** Tracer 生成的数据流和每个配置都和现在一样：阿克曼专有的键只给阿克曼车推导，不写进模块的默认文件。golden 照过，Tracer 的 L2 照过，原有的 17 个 selftest 照过。
- 规划器和控制器只按档案的 `kinematics` 分支，**不按车名**。
- 每个物理量只写一处：轴距、最大转向角、最大倒车速度只在档案里。最小转弯半径 = `wheelbase / tan(max_steering_angle)`，只在加载档案时算一次。
- `cmd_timeout_s` ≤ 0.5。阿克曼参考车的限速：前进 0.3 m/s，倒车 0.2 m/s。
- 只在 worktree `~/nvme/dora-lab/tmp/DORA_NAV-hunter`（`feature/hunter-se`）里改，不推送。提交作者和计划 1 一样（`git -c user.name=… -c user.email=…`，取自 `831fe26`），提交信息末尾带 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。
- 测试只用仿真和 vcan0，不碰真的 CAN、串口和雷达。L1 和 L2 照 `tools/conformance/README.md` 的端口和名字规定。
- 拷进来的代码：
  - bmegli/hybrid-a-star `5e3a10e499fa8b223a0e43fe9d43a9ef755570ec`（2022-07-09），Apache-2.0；它的子模块 footprint-collision-checker `71ff80515f796cb9dbd8b432bd29c9d69ca750de`，Apache-2.0，其中 `line_iterator.hpp` 是 BSD；
  - OMPL 1.7.0 的 `ReedsSheppStateSpace.{h,cpp}`，BSD-3。
  
  原件在 `~/nvme/dora-lab/hunter/vendor/`。逐文件写进 `modules/planner/global_planner/hybrid_astar_dora/core/PROVENANCE.md`：来源、提交、许可证、改动。

## Review Focus

1. **目标到不了，或者搜索超出节点数、时间上限**：规划器发 `error: true` 和理由（`no_path` / `search_limit`），不抛异常，不卡住；控制器以 ABORTED 结束目标。测试在 Task 3（`HybridPlanner.SearchLimitIsAnError`）和 Task 5（`Ackermann.ErrorPathAborts`）。
2. **目标和起点几乎重合、只差朝向**（原地掉头）：规划器给出多点掉头的路径，不给空路径或退化路径。测试在 Task 3（`HybridPlanner.UTurnInBox`）。
3. **车没开到换向点就停滞，或者冲过了换向点**：控制器不会沿错误的方向冲过换向点继续开；停滞时由进度检查以 `no_progress` 结束。测试在 Task 5（`Ackermann.OvershotCuspDoesNotDriveOn`）。
4. **倒车时车后有障碍、车前有障碍**：车后的进入预测碰撞就停（`collision_ahead`）；车前、停车区以外的障碍不影响倒车。测试在 Task 5。
5. **阿克曼车收到 v ≈ 0、w ≠ 0 的指令**：仿真、参考驱动都不动，也不会因为 atan(L·w/v) 出现 NaN。测试在 Task 7（`Sim2D.AckermannNoTurnInPlace`）和 Task 10（`test_ackermann_zero_speed_no_motion`）。

---

### Task 1：Reeds-Shepp（拷自 OMPL 1.7.0，去掉 OMPL 基类）

**Files:**
- Create: `modules/planner/global_planner/hybrid_astar_dora/core/reeds_shepp.h`、`reeds_shepp.cpp`
- Create: `modules/planner/global_planner/hybrid_astar_dora/core/PROVENANCE.md`（这个任务只写 Reeds-Shepp 一节）
- Create: `modules/planner/global_planner/hybrid_astar_dora/CMakeLists.txt`：静态库 `hybrid_astar_core`，GTest `test_hybrid_astar_dora`，ctest `no_ros_in_hybrid_astar_dora`（grep `rclcpp|ros/|ompl|nav2_|tf2` 覆盖 `core/` 和 `src/`）。顶层 `CMakeLists.txt` 在 astar 那几行旁边 `add_subdirectory`。
- Test: `modules/planner/global_planner/hybrid_astar_dora/test/test_reeds_shepp.cpp`

**Interfaces:**
- Produces（namespace `hybrid_astar`）：
  - `struct SE2 { double x = 0, y = 0, yaw = 0; };`
  - `class ReedsShepp`：
    - `explicit ReedsShepp(double turning_radius);`
    - `double distance(const SE2& a, const SE2& b) const;`：最短 Reeds-Shepp 路径的长度，单位 m；
    - `SE2 interpolate(const SE2& a, const SE2& b, double t, int* dir = nullptr) const;`：最短路径上弧长比例 t ∈ [0, 1] 处的位姿；`dir` 给出那里的运动方向，+1 前进，−1 倒车。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(ReedsShepp, StraightAheadIsEuclidean)    // R 1.9: (0,0,0)->(2,0,0): distance 2.0 (1e-9); interpolate t 0.5 = (1,0,0), dir +1
TEST(ReedsShepp, StraightBackIsReverse)       // (0,0,0)->(-1.5,0,0): distance 1.5; t 0.5 -> x -0.75, dir -1
TEST(ReedsShepp, EndpointsMatch)              // 50 seeded random pairs in [-3,3]^2 x [-pi,pi): t 0 = a, t 1 = b (1e-6, yaw wrapped)
TEST(ReedsShepp, NeverShorterThanEuclidean)   // same pairs: distance >= hypot - 1e-9
TEST(ReedsShepp, Symmetric)                   // distance(a,b) == distance(b,a) (1e-9)
TEST(ReedsShepp, CurvatureBounded)            // 400 samples along each path: |dyaw| / ds <= 1/R + 1e-3
```

- [ ] **Step 2:** 编译，`ctest --test-dir build -R ReedsShepp`。预期：编译失败，或者空壳下 FAIL。
- [ ] **Step 3:** 把 `~/nvme/dora-lab/hunter/vendor/ompl_rs/ReedsSheppStateSpace.cpp` 里路径计算的数学（各类路径族、`reedsShepp(...)`、`interpolate(...)` 里按段推进的部分）拷进 `reeds_shepp.cpp`，换成 `SE2`，去掉 `ompl::base` 的依赖。版权和许可证的文件头原样保留。`interpolate` 按当前所在段长度的正负给出 `dir`。
- [ ] **Step 4:** `ctest --test-dir build -R "ReedsShepp|no_ros_in_hybrid"`。预期：PASS。
- [ ] **Step 5:** 提交 `feat(hybrid_astar): Reeds-Shepp from OMPL 1.7.0 (BSD), no OMPL base classes`。

### Task 2：Hybrid-A* 核心（拷自 bmegli，OMPL 换成 Task 1）

**Files:**
- Create: `modules/planner/global_planner/hybrid_astar_dora/core/`：`a_star.hpp`、`a_star.tpp`、`node_se2.hpp`、`node_se2.cpp`、`node_basic.hpp`、`collision_checker.hpp`、`constants.hpp`、`types.hpp`、`options.hpp`、`footprint_collision_checker.hpp`、`footprint_collision_checker.tpp`、`line_iterator.hpp`。拷自 `~/nvme/dora-lab/hunter/vendor/hybrid-a-star`。
- Modify: `core/PROVENANCE.md`：逐文件写来源、提交、许可证、改动。
- Test: `modules/planner/global_planner/hybrid_astar_dora/test/test_core.cpp`

**改动（只做这些，其余照抄）：**
- `MotionTable::state_space`（`node_se2.hpp:127`）换成 `std::shared_ptr<ReedsShepp>`；`node_se2.cpp:258-266`（启发式）和 `a_star.tpp:276-304`（解析扩展）改调 `distance` / `interpolate`。
- 删掉 Dubins（`initDubin`、`MotionModel::DUBIN`）、`smoother.hpp`、`smoother_cost_function.hpp`、Ceres 和 OpenCV。
- 核心里原有的 `throw` 保留，由 Task 3 的适配层接住。
- 所有核心代码放在 namespace `hybrid_astar` 下（原来是 `nav2_smac_planner` 或作者自己的命名空间）。

**Interfaces:**
- Consumes: Task 1 的 `ReedsShepp`、`SE2`。
- Produces: `AStarAlgorithm<CostmapT, CollisionCheckerT>` 和 `NodeSE2::CoordinateVector`，接口照 bmegli（`examples/simple_example.cpp` 的用法）。代价地图是鸭子类型：`getSizeInCellsX/Y`、`getCost`、`worldToMap`、`mapToWorld`、`UNKNOWN/OCCUPIED/INSCRIBED/FREE`。Task 3 会写一个包住 `nav_costmap::Costmap2D` 的适配类 `GridCostmap`。

- [ ] **Step 1: 写失败的测试**（用测试里自己的简易代价地图，全空，0.05 m，100 × 100）

```cpp
TEST(HybridCore, StraightLineFound)           // start (10,50,bin 0) -> goal (80,50,bin 0), turning radius 38 cells: found,
                                              // every node's theta bin 0 +- 1
TEST(HybridCore, GoalBehindIsReachedInReverse) // start (60,50,0) -> goal (20,50,0): found; the analytic expansion
                                               // (Reeds-Shepp) gives a path whose x decreases monotonically
```

- [ ] **Step 2:** 编译并跑 `ctest -R HybridCore`。预期：FAIL（核心还没拷）。
- [ ] **Step 3:** 照上面的改动拷进来。
- [ ] **Step 4:** `ctest -R "HybridCore|ReedsShepp|no_ros_in_hybrid"`。预期：PASS。
- [ ] **Step 5:** 提交 `feat(hybrid_astar): vendor bmegli/hybrid-a-star core (Apache-2.0), OMPL replaced, no smoother`。

### Task 3：规划器适配层和节点 `hybrid_astar_dora_node`

**Files:**
- Create: `src/hybrid_config.h`、`.cpp`，`src/grid_costmap.h`，`src/hybrid_planner.h`、`.cpp`，`src/hybrid_core.h`、`.cpp`，`src/hybrid_astar_dora_node.cpp`
- Create: `config/hybrid_astar_default.json`，以及模块 `README.md`
- Modify: 模块的 `CMakeLists.txt`：库 `hybrid_astar_lib`（链接 `hybrid_astar_core`、`nav_costmap`、`astar_planner_lib`，用后者的 `CostmapThrottle`），可执行文件 `hybrid_astar_dora_node`
- Test: `test/test_hybrid_planner.cpp`

**Interfaces:**
- Produces（namespace `hybrid_astar`）：
  - `struct HybridConfig`，即 JSON 的键：
    - `std::string map_yaml`（必填）；
    - `std::vector<std::array<double,2>> footprint`（至少 3 个点）；
    - `double minimum_turning_radius`（> 0，否则加载失败）；
    - `bool allow_reverse = true`；
    - `double inflation_radius = 0.35, cost_scaling = 3.0`；`bool unknown_is_lethal = true`；`nav_costmap::ObstacleParams obstacle`；
    - `double replan_period_s = 0.0`（0 = 每个目标只规划一次，失败时清掉障碍再试一次，照 astar 的 `PlannerCore`）；
    - `double goal_tolerance_xy = 0.10, goal_tolerance_yaw = 0.10`；
    - `double reverse_penalty = 2.0, change_penalty = 1.0, non_straight_penalty = 1.2, cost_penalty = 2.0, analytic_expansion_ratio = 3.5`；
    - `int angle_bins = 72, max_iterations = 200000, max_on_approach_iterations = 1000`；`double max_planning_time_s = 2.0`；
    - `double resample_m = 0.10`。
  - `bool loadHybridConfig(const std::string& path, HybridConfig& out, std::string& err);`
  - `struct PathPose { double x, y, yaw; int dir; };`
  - `struct HybridResult { bool ok = false; std::string reason; std::vector<PathPose> poses; };`
  - `class HybridPlanner`：
    - `HybridPlanner(HybridConfig cfg, const nav_costmap::OccupancyGrid& map);`
    - `void onScan(const nav_costmap::Pose2D& robot, const nav_costmap::LaserScan& scan);`
    - `void clearObstacles();`
    - `HybridResult plan(const nav_costmap::Pose2D& start, const nav_costmap::Pose2D& goal) const;`
    - `const nav_costmap::Costmap2D& costmap() const;`
  - `class HybridCore`，接口同 astar 的 `PlannerCore`，只是 `onGoal` 多一个 `std::optional<double> yaw`。没有 yaw 时取从起点到目标的方向。`tick` 返回路径 JSON：`{"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y","yaw","dir"}],"error",("reason")}`。
  - 失败的 `reason`：`start_off_map`、`goal_off_map`、`start_in_lethal`、`goal_blocked`、`no_path`、`search_limit`。
  - 重采样：每隔 `resample_m` 取一个点，换向点必须保留在输出里。
  - 节点的输入输出和 `astar_planner_dora_node` 一样（`pose`、`goal`、`cancel`、`goal_status`、`scan`、`tick` → `path`、`costmap`），读 `goal.yaw`。

- [ ] **Step 1: 写失败的测试**
  - 测试地图在内存里造：3.2 × 4.6 m 的盒子，四周墙厚 0.10 m，外面再留 0.25 m，0.05 m 一格。
  - 车体外廓 `{{0.67,0.32},{0.67,-0.32},{-0.15,-0.32},{-0.15,0.32}}`，R = 1.9，`inflation_radius` 0.35。
  - 起点 (1.0, 1.6, 0)。

```cpp
TEST(HybridPlanner, StraightInBox)        // goal (2.0,1.6,0): ok, no dir change, last pose within 0.10 m / 0.10 rad
TEST(HybridPlanner, LateralInBox)         // goal (2.5,2.1,0): ok
TEST(HybridPlanner, Turn90InBox)          // goal (2.3,1.6,pi/2): ok, at least one pose with dir -1
TEST(HybridPlanner, UTurnInBox)           // Review Focus 2: goal (1.0,1.6,pi): ok, >= 2 dir changes, >= 10 poses
TEST(HybridPlanner, CurvatureBounded)     // every path above: consecutive poses of one direction |dyaw|/ds <= 1/1.9 + 0.05
TEST(HybridPlanner, CuspPosesKept)        // Turn90: each index where dir changes has its pose in the output
TEST(HybridPlanner, GoalInWallIsBlocked)  // goal (0.0,1.6,0): !ok, reason "goal_blocked" or "goal_off_map"
TEST(HybridPlanner, StartInLethal)        // start (0.02,1.6,0): reason "start_in_lethal"
TEST(HybridPlanner, SearchLimitIsAnError) // Review Focus 1: max_iterations 10, UTurn: !ok, reason "search_limit", no throw
TEST(HybridCore, PathJsonHasYawAndDir)    // tick after onPose + onGoal: JSON poses carry yaw and dir in {-1, 1}
TEST(HybridCore, GoalWithoutYawFacesAway) // onGoal without yaw: last pose yaw == atan2(goal - start) (0.1 rad)
TEST(HybridConfig, NeedsTurningRadius)    // minimum_turning_radius 0 -> load fails with an error naming it
```

- [ ] **Step 2:** 跑 `ctest -R "HybridPlanner|HybridCore\.|HybridConfig"`。预期：FAIL。
- [ ] **Step 3:** 实现。
  - `GridCostmap` 包住 `nav_costmap::Costmap2D`：`getCost(idx)` 用 `idx % width`、`idx / width`（不要照抄 bmegli 示例里除以 Y 的错误）。
  - `plan()` 把米制位姿换成格子和角度分箱，调核心，接住异常，变成 `reason`。
  - 先检查起点和终点的占用；搜索超出 `max_iterations` 或 `max_planning_time_s` 时报 `search_limit`。
  - 把核心路径换回米制，按相邻两点和车头方向推出 `dir`（位移在车头方向上的投影为负，就是 −1），再重采样，保留换向点。
- [ ] **Step 4:** 跑上面的测试和 `no_ros_in_hybrid_astar_dora`。预期：PASS；`ldd build/.../hybrid_astar_dora_node | grep -c /opt/ros` 为 0。
- [ ] **Step 5:** 提交 `feat(hybrid_astar): planner adapter, path with yaw and dir, node (same I/O as astar_planner)`。

### Task 4：档案的阿克曼运动学、规划器的位置、只给阿克曼的推导

**Files:**
- Modify: `tools/profile/profile_lib/schema.py`
  - `kinematics.type` 取 `differential` 或 `ackermann`；
  - 阿克曼必填 `wheelbase`、`max_steering_angle`（0 到 π/2 之间，不含两端）；`max_reverse` 默认 0，范围 0 ≤ `max_reverse` ≤ `max_linear`；
  - 阿克曼可以不写 `max_angular`，加载时推成 `max_linear / R_min`；
  - `load_robot` 推出 `kinematics.min_turning_radius`；
  - 差速车写了 `wheelbase`、`max_steering_angle`、`max_reverse` 就报错。
- Modify: `tools/profile/profile_lib/render_configs.py`
  - `planner_for(robot) -> (gen_file, binary_rel)`：差速是 `("astar_planner.json", "modules/planner/global_planner/astar_planner_dora/astar_planner_dora_node")`，阿克曼是 `("hybrid_astar.json", "modules/planner/global_planner/hybrid_astar_dora/hybrid_astar_dora_node")`；
  - `_MODULES` 加 `"hybrid_astar"`（默认文件是 Task 3 的 `config/hybrid_astar_default.json`）；
  - 只生成这台车用的那个规划器配置；`modules.<另一个规划器>` 报错，写明"这台车的规划器是 X"；
  - `_derive_hybrid`：`map_yaml`、`footprint`、`minimum_turning_radius`、`allow_reverse = max_reverse > 0`；
  - 只给阿克曼的推导：
    - `_derive_pure_pursuit` 加 `allow_reversing: true`、`max_reverse_vel: max_reverse`、`max_curvature: 1/R_min`、`use_rotate_to_heading: false`、`final_heading_in_place: false`；
    - `_derive_cmd_gate` 加 `min_vx: -max_reverse`；
    - `_render_sim2d` 加 `kinematics: {type: ackermann, wheelbase, max_steering_angle}`。
- Modify: `tools/profile/profile_lib/render_dataflow.py`，`tools/profile/templates/dataflow_common.yml`：规划器节点块的 `path` 和 `args` 改成 `@PLANNER_PATH@`、`@GEN@/@PLANNER_CONFIG@`，节点 id 仍是 `astar_planner`。在模板开头的说明里写明：这是全局规划器的位置，id 为了兼容保留。
- Test: `tools/profile/tests/test_ackermann_profile.py`（新）

**Interfaces:**
- Produces:
  - `robot["kinematics"]` 有 `type`、`min_turning_radius`（差速是 `None`）、`max_reverse`、`wheelbase`、`max_steering_angle`；
  - `render_configs.planner_for(robot)`；
  - 阿克曼车的 `gen/hybrid_astar.json`、`pure_pursuit.json`、`cmd_gate.json`、`sim2d.json` 里多出上面那些键。

- [ ] **Step 1: 写失败的测试**（测试档案照 `test_separate_imu.py` 的做法，从 Tracer 的档案改出来写进 `tmp_path`）

```python
def test_ackermann_loads_and_derives():   # wheelbase 0.6, max_steering_angle atan(0.6/1.9), max_linear 0.3,
                                          # max_reverse 0.2, no max_angular: min_turning_radius == approx(1.9);
                                          # max_angular == approx(0.3/1.9)
def test_ackermann_needs_wheelbase_and_angle()      # each missing -> ProfileError naming the field
def test_differential_rejects_ackermann_fields()    # tracer + wheelbase -> ProfileError naming kinematics.wheelbase
def test_max_reverse_bounds()                       # -0.1 or > max_linear -> ProfileError
def test_planner_slot():                            # tracer: planner_for -> astar; ackermann: hybrid; ackermann
                                                    # dataflow node id astar_planner, path ends hybrid_astar_dora_node,
                                                    # args gen/hybrid_astar.json; render_configs has hybrid_astar.json
                                                    # and no astar_planner.json
def test_ackermann_derived_keys():                  # pure_pursuit: allow_reversing True, max_reverse_vel 0.2,
                                                    # max_curvature approx(1/1.9), use_rotate_to_heading False,
                                                    # final_heading_in_place False; cmd_gate min_vx -0.2;
                                                    # sim2d kinematics {"type":"ackermann","wheelbase":0.6,...};
                                                    # hybrid_astar minimum_turning_radius approx(1.9), allow_reverse True
def test_wrong_planner_module_rejected()            # ackermann with modules.astar_planner -> ProfileError naming hybrid_astar
def test_tracer_configs_have_no_ackermann_keys():   # tracer pure_pursuit has none of allow_reversing / max_reverse_vel /
                                                    # max_curvature / final_heading_in_place; cmd_gate no min_vx; sim2d no kinematics
```

- [ ] **Step 2:** `python3 -m pytest -q tools/profile/tests/test_ackermann_profile.py`。预期：FAIL。
- [ ] **Step 3:** 照上面的 Files 实现。
- [ ] **Step 4:** `python3 -m pytest -q tools/profile/tests tools/conformance/tests`。预期：全部 PASS（golden 不变）。
- [ ] **Step 5:** 提交 `feat(profile): kinematics ackermann (wheelbase, max_steering_angle, max_reverse), planner slot by kinematics, Ackermann-only derivations`。

### Task 5：控制器的阿克曼模式（倒车、换向、曲率、不原地转）

**Files:**
- Modify: `modules/planner/local_planner/pure_pursuit_dora/src/controller_params.h`、`.cpp`：新参数加进 `GET` 列表——`bool allow_reversing = false`、`double max_reverse_vel = 0.0`、`double max_curvature = 0.0`（0 = 不限）、`double cusp_dwell_s = 0.5`、`double cusp_tolerance = 0.10`、`bool final_heading_in_place = true`。
- Modify: `src/rpp_controller.h`、`.cpp`：`setPath` 加一个参数 `const std::vector<int>& dirs = {}`，为空表示全部前进。
- Modify: `src/pure_pursuit_dora_node.cpp:89-93`：读每个点可选的 `dir`。
- Test: `test/test_rpp.cpp`（新增 `Ackermann.*`）

**行为（只在 `allow_reversing` 为真时生效；否则一切照旧，原有测试照过）：**
- 路径在 `dir` 变化处切成段，控制器只在当前段里找最近点和前视点，前视点不跨换向点。
- v 的符号等于当前段的 `dir`；曲率仍是 κ = 2·cy / d²，w = v·κ（倒车时这个式子照样成立）；`max_curvature > 0` 时 |κ| 限到 `max_curvature`。
- 车到当前段末点 `cusp_tolerance` 以内时，输出 (0, 0)，停够 `cusp_dwell_s` 才进下一段。如果车已经越过段末（段末在车后方、并且距离在增大），同样当作到达，**不能沿原方向继续开**。
- 输出限幅：v ∈ [−`max_reverse_vel`, 期望速度]。
- `final_heading_in_place` 为假时：xy 到达后，朝向在容差内就 SUCCEEDED，否则 ABORTED，理由 `final_heading`，不原地转。
- 预测碰撞照现在的 `collisionAhead(v, w)`，带符号的 v 已经会往后预测；四周一圈的停车区不变。

**Interfaces:**
- Consumes: Task 3 的路径 JSON（`dir`），Task 4 推导的参数。
- Produces: `RppController::setPath(double t, const std::string& goal_id, const std::vector<std::array<double,2>>& poses, bool error, const std::string& reason, const std::vector<int>& dirs = {})`。

- [ ] **Step 1: 写失败的测试**
  - 测试参数：`ackermann()` = golden 的 Tracer 参数改成 `allow_reversing` true、`max_reverse_vel` 0.2、`max_curvature` 1/1.9、`use_rotate_to_heading` false、`final_heading_in_place` false、`desired_linear_vel` 0.3。
  - 测试里的模拟循环：每步先按 `max_curvature` 限住 w/v，再用单车方式积分。

```cpp
TEST(Ackermann, FollowsReverseSegment)        // path (0,0)->(-1,0) all dir -1, robot at origin facing +x: v < 0 all the
                                              // way, ends within 0.1 m of (-1,0), SUCCEEDED
TEST(Ackermann, StopsAtCuspThenReverses)      // path forward to (1,0) then back to (0.5,0): v reaches 0 and stays 0
                                              // for >= 0.5 s before the first v < 0
TEST(Ackermann, OvershotCuspDoesNotDriveOn)   // Review Focus 3: robot already 0.2 m past the forward segment's end
                                              // (cusp behind it): next outputs never v > 0
TEST(Ackermann, CurvatureClamped)             // tight path (radius 0.8): every output |w| <= |v| / 1.9 + 1e-6
TEST(Ackermann, NeverTurnsInPlace)            // goal 90 deg off the heading: no output with v == 0 and w != 0
TEST(Ackermann, ReverseObstacleBehindStops)   // Review Focus 4: reversing, scan point 0.3 m behind the footprint ->
                                              // why "collision_ahead", v 0
TEST(Ackermann, ObstacleAheadWhileReversing)  // Review Focus 4: reversing, point 0.5 m ahead (outside the stop zone) ->
                                              // keeps v < 0
TEST(Ackermann, FinalHeadingNotRotated)       // xy reached with yaw error 0.3 > tolerance -> ABORTED "final_heading",
                                              // no w != 0 at v == 0
TEST(Ackermann, ErrorPathAborts)              // Review Focus 1: setPath(error=true, reason "search_limit") -> ABORTED
TEST(Ackermann, ReverseCappedAtMaxReverse)    // reverse segment with desired 0.3: every v >= -0.2
```

- [ ] **Step 2:** `ctest -R "Ackermann\.|Rpp\.|RppProfile|ControllerParams"`。预期：新测试 FAIL，原有的 PASS。
- [ ] **Step 3:** 实现。
- [ ] **Step 4:** 同上。预期：全部 PASS，包括原有的 `Rpp.NeverReverses`。
- [ ] **Step 5:** 提交 `feat(pure_pursuit): Ackermann mode -- direction segments, cusp stop, curvature limit, no in-place turns`。

### Task 6：安全门的倒车下限

**Files:**
- Modify: `modules/safety/cmd_gate_dora/src/gate_logic.h:18-21`：`GateParams` 加 `std::optional<double> min_vx;`。
- Modify: `src/gate_logic.cpp:74`：`v.vx = std::min(std::max(v.vx, p_.min_vx.value_or(0.0)), *p_.max_vx);`。
- Modify: `src/cmd_gate_node.cpp:43-46`：`min_vx` 是 ≤ 0 的数时才读入。
- Test: `test/test_gate_logic.cpp`

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(GateLogic, MinVxAllowsReverseToFloor)   // max_vx 0.3, min_vx -0.2: cmd -0.5 -> -0.2; cmd -0.1 -> -0.1
TEST(GateLogic, NoMinVxStillForwardOnly)     // max_vx 0.3, no min_vx: cmd -0.1 -> 0.0 (as CapsClampWhenSet)
```

- [ ] **Step 2:** `ctest -R GateLogic`。预期：第一个 FAIL。
- [ ] **Step 3:** 实现。
- [ ] **Step 4:** `ctest -R "GateLogic|GateNodeCore|Gate"`。预期：PASS。
- [ ] **Step 5:** 提交 `feat(cmd_gate): optional reverse floor min_vx (Ackermann; differential unchanged)`。

### Task 7：sim2d 的单车模型

**Files:**
- Modify: `modules/simulation/sim2d_dora/src/sim2d.h`：`SimConfig` 加 `struct Kinematics { std::string type = "differential"; double wheelbase = 0, max_steering_angle = 0; } kinematics;`。
- Modify: `src/sim2d.cpp:20-60`（读 `kinematics`；阿克曼时轴距 ≤ 0 或转角不在 (0, π/2) 就报错）和 `:139-151`（积分）。
- Test: `test/test_sim2d.cpp`

**单车模型：** 阿克曼时：
- |v| < 1e-6 → 不动，`w_ = 0`；
- 否则 δ = clamp(atan(L·w/v), ±δmax)，`w_ = v·tan(δ)/L`，然后照现在的圆弧积分。

差速时代码路径不变。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(Sim2D, AckermannSteerClamped)       // L 0.6, dmax atan(0.6/1.9): setCmd(0.3, 1.0), 1 s -> w() == approx(0.3/1.9)
TEST(Sim2D, AckermannNoTurnInPlace)      // Review Focus 5: setCmd(0.0, 0.6), 1 s -> pose unchanged, w() == 0, no NaN
TEST(Sim2D, AckermannReverseArc)         // setCmd(-0.2, -0.05): x decreases, yaw changes with the sign of w
TEST(SimConfig, LoadsKinematics)         // {"kinematics":{"type":"ackermann","wheelbase":0.6,"max_steering_angle":0.3}}
TEST(SimConfig, BadKinematicsIsAnError)  // wheelbase 0 -> load fails, error names wheelbase
```

- [ ] **Step 2:** `ctest -R "Sim2D|SimConfig"`。预期：新测试 FAIL。
- [ ] **Step 3:** 实现。
- [ ] **Step 4:** `ctest -R "Sim2D|SimConfig|SimGarage"`；再跑 `python3 -m pytest -q tools/profile/tests/test_sim2d_render.py`。预期：PASS。
- [ ] **Step 5:** 提交 `feat(sim2d): bicycle model for kinematics ackermann (steer clamp, no turn in place)`。

### Task 8：合成场地 3.2 × 4.6 m

**Files:**
- Create: `tools/profile/make_box_site.py`（标准库加 numpy）：
  - `make_box_site(out_dir, inner_x=4.6, inner_y=3.2, wall=0.10, border=0.25, res=0.05)`；
  - 写 `map.pgm`（P5，maxval 255，空闲 254、墙 0、外面 205）、`map.yaml`（`image`、`resolution`、`origin`、`negate 0`、`occupied_thresh 0.65`、`free_thresh 0.196`、`mode trinary`）、`map.pcd`（v0.7，`FIELDS x y z intensity`，float32，`DATA binary`；墙面上每 0.05 m 一个点，z 从 0.1 到 1.0 每 0.1 一层）；
  - 内框的坐标是 x ∈ [0, 4.6]，y ∈ [0, 3.2]；
  - 命令行：`python3 tools/profile/make_box_site.py <out_dir>`。
- Create: `sites/sim_box_3p2x4p6/site.yaml`：
  - 地图是 `~/nvme/dora-lab/hunter/maps/sim_box_3p2x4p6/` 的绝对路径；
  - `start_pose {x: 1.0, y: 1.6, yaw_deg: 0}`；
  - `test_goals` 按顺序：`A {x: 2.0, y: 1.6, yaw_deg: 0}`、`B {x: 3.5, y: 2.1, yaw_deg: 0}`、`C {x: 2.3, y: 1.6, yaw_deg: 90}`、`D {x: 1.0, y: 1.6, yaw_deg: 180}`（用户 2026-11-27 定的四种动作）。
  - 开头的注释写明：这是合成的仿真场地，不对应真实地方。
- Test: `tools/profile/tests/test_make_box_site.py`

- [ ] **Step 1: 写失败的测试**

```python
def test_pgm_header_and_cells(tmp_path):   # P5 width/height == round((4.6+2*(0.10+0.25))/0.05) etc.; centre cell 254;
                                           # a wall cell 0; a corner outside the walls 205
def test_yaml_origin(tmp_path):            # origin == [-(0.10+0.25), -(0.10+0.25), 0.0]; resolution 0.05
def test_pcd_points_on_walls(tmp_path):    # header FIELDS x y z intensity, POINTS == the data length / 16; every point
                                           # within 0.06 m of a wall line; z in [0.1, 1.0]
def test_site_loads():                     # load_site(sites/sim_box_3p2x4p6/site.yaml): 4 test_goals A-D in order
```

- [ ] **Step 2:** 跑测试。预期：FAIL。
- [ ] **Step 3:** 写生成器和 `site.yaml`，然后生成地图：`python3 tools/profile/make_box_site.py ~/nvme/dora-lab/hunter/maps/sim_box_3p2x4p6`。
- [ ] **Step 4:** `python3 -m pytest -q tools/profile/tests`。预期：PASS。
- [ ] **Step 5:** 提交 `feat(sites): sim_box_3p2x4p6 (synthetic 3.2 x 4.6 m room) and its generator`。

### Task 9：一致性检查认识阿克曼（L1 和 L2）

**Files:**
- Modify: `tools/conformance/conflib/chassis_suite.py`：
  - `case_from_profile`（:272-274）把 `kinematics` 放进 case：`type`、`wheelbase`、`max_steering_angle`、`max_reverse`、`min_turning_radius`；
  - 阿克曼时，替身的 `motion` 事件有 `steer`、没有 `w` 的，在判定之前补上 `w = v·tan(steer)/wheelbase`；
  - 阿克曼时的探针指令：`CMD_W = CMD_V / (2·R_min)`；`w_over = 2·v_over / R_min`；
  - 在 C3 之后、C4 之前加一段：`stream(0.0, 0.2)` 1.0 s，记 `t_tip`、`t_tip_end`。
- Modify: `tools/conformance/conflib/chassis_checks.py`：
  - 新函数 `steer_capped(events, t0, t1, max_steer, eps=0.01) -> bool`（窗口里每个带 `steer` 的帧都有 |steer| ≤ max_steer + eps，并且至少有一帧带 `steer`）；
  - 新函数 `no_motion(events, t0, t1) -> bool`（窗口里没有非零帧）；
  - `judge_cmd` 的阿克曼分支：`C3.cmd_capped_neg` 的反向上限用 `max_reverse`；新增 `C3.steer_capped`（判在超限指令那一段）和 `C3.no_turn_in_place`（判在 `t_tip` 那一段）。差速车不产出这两项。
- Modify: `tools/conformance/conflib/sim_suite.py:73,152`：规划器的二进制和配置改用 `render_configs.planner_for(robot)`。
- Modify: `docs/ROBOT_KIT.md:170`（`3c` 协议）：`motion` 事件可选的 `steer`（rad）。阿克曼车的替身报 `v` 和 `steer`，工具自己换算 `w`。
- Test: `tools/conformance/tests/test_chassis_checks.py`、`test_chassis_suite.py`、`test_sim_suite.py`（或现有的 L2 测试文件）

- [ ] **Step 1: 写失败的测试**

```python
def test_steer_capped():                       # steers [0.2, 0.31] with max 0.30628: True at eps 0.01; [0.4] False;
                                               # no frame with steer -> False
def test_no_motion():                          # frames v 0 w 0 -> True; one frame v 0.05 -> False
def test_judge_cmd_ackermann_ids():            # ackermann case: ids include C3.steer_capped, C3.no_turn_in_place;
                                               # differential: neither
def test_cmd_capped_neg_uses_max_reverse():    # ackermann, max_reverse 0.2: reverse frames v -0.2 pass, v -0.3 fail
def test_steer_events_get_w():                 # event {"kind":"motion","v":0.3,"steer":0.30628}, wheelbase 0.6 ->
                                               # w == approx(0.3/1.9)
def test_ackermann_probe_values():             # faked run_case on an ackermann case: streams start (0.1, 0.1/3.8),
                                               # (1.0, 2/1.9), (-1.0, -2/1.9), then (0.0, 0.2)
def test_tracer_probe_values_unchanged():      # the existing streams[:3] == [(0.1,0.2),(1.0,2.0),(-1.0,-2.0)]
def test_sim_dataflow_planner_by_kinematics(): # ackermann: astar_planner node path ends hybrid_astar_dora_node,
                                               # args .../hybrid_astar.json; tracer unchanged
```

- [ ] **Step 2:** `python3 -m pytest -q tools/conformance/tests`。预期：新测试 FAIL。
- [ ] **Step 3:** 实现。
- [ ] **Step 4:** 同上。预期：全部 PASS。
- [ ] **Step 5:** 提交 `feat(conformance): Ackermann L1 (probe by turning radius, steer -> w, C3.steer_capped, C3.no_turn_in_place, reverse cap max_reverse), L2 planner by kinematics`。

### Task 10：阿克曼参考车（自编协议）和 selftest

**Files（都在测试工具自己的目录里；协议是自编的，文件头写明"测试协议，不对应任何真实硬件"）：**
- Create: `tools/conformance/selftest/ackermann_can.py`：
  - 命令 `0x6A1`：`>hhB`，v 单位 mm/s，steer 单位 mrad，enable；
  - 模式 `0x6A2`：`B`，0 待机，1 命令；
  - 运动状态 `0x6B1`：`>hh`，v、steer；
  - 系统状态 `0x6B2`：`>BBhB`，control_mode、fault、battery×10、count；
  - `pack_frame` / `unpack_frame` 照 `tracer_can.py`。
- Create: `tools/conformance/selftest/fake_ackermann_base.py`：
  - 结构照 `fake_tracer_base.py`（纯逻辑类 `FakeAckermannBase` 加 `main`）；只接受 `vcan*`；
  - `motion` 事件 `{"kind":"motion","v","steer"}`，原样报收到的值，不替驱动限幅；
  - 事件 `base_silent`、`rc_override`、`base_fault`，`not_ready` 是 `no_feedback`、`low_battery`。
- Create: `tools/conformance/selftest/minimal_ackermann_driver.py`：
  - 结构照 `minimal_tracer_driver.py`，守契约的每一条；
  - 换算 δ = clamp(atan(L·w/v), ±δmax)，|v| < 1e-6 时 v = 0、δ = 0；
  - v 限到 [−max_reverse, max_v]；
  - `BADS = ("B13", "B14", "B15")`：B13 不限转向角，B14 倒车不限到 `max_reverse`，B15 收到 v = 0、w ≠ 0 时以 0.05 m/s 往前挪着转。
- Create: `tools/conformance/selftest/ref_ackermann_default.json`：`port` null，`cmd_timeout_s` 0.5，`stop_hold_s` 0.5，`base_silent_s` 1.0。
- Create: `robots/_drivers/ref_ackermann.yaml`：
  - `kind: chassis`，`implemented: true`；
  - `config.from_profile`：`max_v ← kinematics.max_linear`、`max_reverse ← kinematics.max_reverse`、`wheelbase ← kinematics.wheelbase`、`max_steering_angle ← kinematics.max_steering_angle`；`required_params: [port]`；
  - `node.path: ../../tools/conformance/selftest/minimal_ackermann_driver.py`；
  - `double`：`program` 是 `fake_ackermann_base.py`，`args [--iface, vcan0]`，`bind {params: {port: vcan0}}`，`requires [vcan0]`，三个事件，两个 `not_ready`。
  - 开头的注释写明：一致性工具的阿克曼参考，自编协议，永远不是一台真车。
- Create: `robots/ref_ackermann/robot.yaml`、`kit.yaml`：
  - 外廓 `[[0.67,0.32],[0.67,-0.32],[-0.15,-0.32],[-0.15,0.32]]`；
  - `kinematics {type: ackermann, wheelbase: 0.6, max_steering_angle: 0.30628, max_linear: 0.3, max_reverse: 0.2}`（R = 1.9）；
  - 雷达 `livox_mid360`（L2 由仿真代替雷达）；
  - `chassis {driver: ref_ackermann, node_id: base, params: {port: can_ref}}`；
  - `kit.yaml` 的 `claims: 0`（Task 12 过了以后改成 2）。
- Modify: `tools/conformance/conflib/selftest.py`：
  - `SELFTEST` 加 `"good_ackermann": set()`、`"B13": {"C3"}`、`"B14": {"C3"}`、`"B15": {"C3"}`；
  - case 到（车、驱动路径）的对照：B13–B15 和 `good_ackermann` 用 `ref_ackermann` 和 `minimal_ackermann_driver.py`；
  - `ORDER` 加上这 4 个；总数 21；`run.py:133`、`README.md`、`ROBOT_KIT.md` 里写的 17 都改成 21。
- Test: `tools/conformance/tests/test_ackermann_can.py`、`test_fake_ackermann_base.py`、`test_minimal_ackermann_driver.py`（照 `test_minimal_driver.py`，带进程内的 L1 Bench），修改 `test_selftest_table.py:37-66`

- [ ] **Step 1: 写失败的测试**

```python
def test_codec_round_trip():                  # encode/decode cmd (0.25, -0.2), motion state, system state
def test_fake_base_reports_steer():           # 0x6A1 with v 0.2 steer 0.4 -> {"kind":"motion","v":0.2,"steer":0.4}
def test_fake_base_vcan_only():               # --iface can0 -> exit 2
def test_ackermann_conversion():              # driver core, L 0.6, dmax 0.30628: cmd (0.3, 1.0) -> steer 0.30628, v 0.3
def test_ackermann_zero_speed_no_motion():    # Review Focus 5: cmd (0.0, 0.6) -> frame v 0, steer 0, no NaN
def test_reverse_capped():                    # cmd (-1.0, -2.0) -> v -0.2, steer > 0 (curvature w/v positive)
def test_bads():                              # B13: steer 0.9 for cmd (0.3, 1.0); B14: v -1.0; B15: (0, 0.6) -> v 0.05
def test_simulated_l1_good_ackermann():       # in-process Bench: every C1..C11 group PASS, C3.steer_capped PASS,
                                              # C3.no_turn_in_place PASS
def test_selftest_table_21():                 # ORDER has 21 cases; B13-B15 target C3; good_ackermann -> ref_ackermann
```

- [ ] **Step 2:** `python3 -m pytest -q tools/conformance/tests`。预期：新测试 FAIL。
- [ ] **Step 3:** 实现。
- [ ] **Step 4:** 同上，PASS。然后（要 vcan0）：
  - `python3 tools/conformance/run.py check --robot ref_ackermann --site sim_box_3p2x4p6 --level 1 --work ~/nvme/dora-lab/tmp/conformance/ref_ack_l1`，预期退出码 0，`level: L1`，没有 FAIL / SKIP；
  - `python3 tools/conformance/run.py selftest --work ~/nvme/dora-lab/tmp/conformance/p2_selftest`，预期 `selftest: 21/21 PASS`。
- [ ] **Step 5:** 提交 `feat(conformance): Ackermann reference kit ref_ackermann (made-up test protocol), selftest good_ackermann + B13-B15 (21 cases)`。

### Task 11：指南和契约

**Files:**
- Modify: `docs/CHASSIS_CONTRACT.md`：加"阿克曼"一节，内容照设计 §4：
  - (v, w) 换算成 δ = atan(L·w/v)，限到最大转向角；
  - v ≈ 0 时不动；
  - 倒车限到 −`max_reverse`；
  - 转向角是内轮角还是等效中心角，由驱动换算；
  - 停车判据只看速度；
  - 替身报 `steer`。
- Modify: `docs/ROBOT_PROFILE.md`：
  - `kinematics` 的 `ackermann` 字段和推导值；
  - `sensors.imu`（计划 1 加的，还没写进文档）；
  - 驱动字段 `point_format`；
  - 规划器的位置（`astar_planner` id 保留，按运动学换可执行文件）；
  - 阿克曼车的 `base_footprint` 在后轴中点。
- Modify: `docs/ROBOT_KIT.md`：
  - 第 2 步：阿克曼档案；独立 IMU；非 Livox 雷达用 `point_format`；
  - 3a：阿克曼驱动的要求（换算、限幅、v ≈ 0 不动、倒车上限）；
  - 3c：`steer`；
  - "期望的结果"：`C3.steer_capped`、`C3.no_turn_in_place`；selftest 21 个；
  - 第 5 步：阿克曼车的 `test_goals` 要能用会倒车的规划到达（参考 `sites/sim_box_3p2x4p6`）；
  - 参考实现列表加 `ref_ackermann`（自编协议，只用于测试）。
- Modify: `tools/conformance/README.md`：selftest 21 个，阿克曼检查，`ref_ackermann`。

- [ ] **Step 1:** 写文档。每个新名字都要在代码里存在：`grep` 文档里提到的检查 id、参数名、文件路径，逐个在代码里确认。
- [ ] **Step 2:** `python3 -m pytest -q tools/conformance/tests tools/profile/tests`。有测试读这些文档（比如检查 id 列表、17/21）的，预期 PASS。
- [ ] **Step 3:** 提交 `docs: Ackermann in CHASSIS_CONTRACT, ROBOT_PROFILE (also sensors.imu, point_format), ROBOT_KIT, conformance README`。

### Task 12：整体验证（仿真里 L0–L2，含掉头）

- [ ] **Step 1:** 在 worktree 里完整编译；`ctest --test-dir build -j4` 全部 PASS；`python3 -m pytest -q tools/conformance/tests tools/profile/tests modules/drivers/wit_imu_dora/tools`，以及 `cd apps/tracer && python3 -m pytest -q test_viz_overlay.py`，全部 PASS。
- [ ] **Step 2（要 vcan0）：** `DORA_NAV=<worktree> python3 tools/conformance/run.py check --robot ref_ackermann --site sim_box_3p2x4p6 --level 2 --work ~/nvme/dora-lab/tmp/conformance/ref_ack_l2`。
  - 预期：退出码 0，`level: L2`，没有 FAIL / SKIP，`S2.goal.A`–`S2.goal.D` 都 PASS。
  - 某个目标在 60 s 里到不了时，先看仿真轨迹和规划器日志：是参数问题就调 `robots/ref_ackermann` 的 `modules.hybrid_astar` / `modules.pure_pursuit`；是场地目标本身做不到，就停下报告，不改 `test_goals` 硬凑。
- [ ] **Step 3:** Tracer 回归：`run.py check --robot tracer_mini --site garage_20261121 --level 2`（43 PASS），`run.py selftest`（21/21）。
- [ ] **Step 4:** `ldd` 检查 `hybrid_astar_dora_node`、`pure_pursuit_dora_node`、`cmd_gate_dora_node`、`sim2d_dora_node`，每行都是 0 个 `/opt/ros`。
- [ ] **Step 5:** `robots/ref_ackermann/kit.yaml` 的 `claims` 改成 2；更新 `docs/superpowers/plans/2026-11-26-hunter-se-progress.md`：每个任务的提交、测试数字、L2 每个目标的用时和换向次数、裁定。提交 `docs: Hunter SE plan 2 done -- ref_ackermann L2 in sim_box (A-D), Tracer regression green`。
