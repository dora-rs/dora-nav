# Hunter SE 计划 3：建图和场地 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 做完设计的阶段 2。Orin 和两个传感器装上 Hunter，用户用遥控器开车，dora_nav **不靠 ROS** 建出 3.2 × 4.6 m 区域的地图，做成 `sites/<场地>/`，并在车静止和慢开时确认定位可信。顺带做计划 2 留给计划 3 的规划器事项。

**Architecture:**
- **阶段 A（代码，只用仿真、合成数据和 vcan0，子代理可做）：**
  - 档案生成两种新的数据流，`--flow mapping` 和 `--flow localization`。两者都不含底盘、规划器和控制器，程序不可能让车动。
  - `tools/map/` 加两个工具：`pcd_to_grid.py` 把点云地图变成栅格（沿轨迹做射线，标出空闲格）；`loc_check.py` 从 nav_logger 的记录判定位是否可信。
  - Hybrid-A* 的终点取最近的格点，每次规划打一行日志。
- **阶段 B（硬件，主会话做，每一步要用户 go）：** 换车、量安装位置、车上静止检查、遥控建图、做栅格和场地、定位检查。

**Tech Stack:** Python 3.11、numpy、PyYAML、pytest（`tools/`）；C++17、GTest（规划器）；dora 1.1.0。

**Spec:** `docs/superpowers/specs/2026-11-26-hunter-se-ackermann-design.md`（§8 场地和建图、分阶段表的阶段 2、§11 运维）。路线图：`docs/superpowers/plans/2026-11-26-hunter-se-roadmap.md`。前两个计划的结果、裁定和留下的事项：`docs/superpowers/plans/2026-11-26-hunter-se-progress.md`。

## 依赖和现状（2026-11-27 调研）

- **阶段 B 依赖计划 1 的硬件步骤，现在都还没做**：
  - 0.3 接线（Helios 改 IP、udev 规则）；
  - 1.4 第 6 步（IMU 设成 115200、200 Hz）；
  - 1.7 第 4–5 步（桌上台架 120 s 通过）。
  
  阶段 A 不依赖硬件，可以先做。
- **建图：** super_lio 的 `lio.map.save_map: true` 会在 dora `Stop` 时保存 `<save_map_dir>/map.pcd`（`super_lio_dora_node.cpp:138`）。运行中每 `save_interval` 帧写一段 `PCD/scans_N.pcd`。`dora kill`、崩溃或断电时不会合并出 `map.pcd`，只剩这些分段。
- **栅格：**
  - `tools/map_trans`（`pcd2pgm`）只标占用和未知，不标空闲；
  - 规划器的 `unknown_is_lethal` 是 true，所以用它出的图没法规划；
  - garage 的图是用 ROS 那边的 `pcd_to_pgm.py` 做的（只用 numpy，沿轨迹做射线标出空闲），在 `~/nvme/superlio/superlio_stack/superlio_map_tools/superlio_map_tools/pcd_to_pgm.py`，184 行。
- **定位：**
  - `loc_trust/status` 的 `status` 为 0 表示可信；
  - `loc_refine/state` 到 TRACKING 表示在跟踪；
  - hdl 要等 `initialpose`（由 loc_refine 自动重定位给出，或者手动经 UDP 9998 发）；
  - nav_logger 把这些写进 `$NAV_LOG_DIR/<时间>/<输入名>.jsonl`。
  
  现有的 `run.py live preflight` 要底盘，用不上。
- **传感器档案** `robots/sensor_rig_helios_wit/robot.yaml`：
  - 安装位置标着 `BENCH VALUE`，IMU 串口是 `REPLACE_WITH_THE_ADAPTER`；
  - 底盘是 vcan0 上的 Tracer 占位，运动学是差速占位；
  - `apps_dir: rig`，`dataflow_name: rig-nav`。

## Global Constraints

- **程序不让车动。** 这个计划里车只由用户的遥控器开。mapping 和 localization 两种数据流里没有底盘节点，也没有任何节点输出 `cmd_vel`。不接、也不听 Hunter 的 CAN（CAN 只听是计划 1 Task 0.4 的事）。
- **每个硬件步骤都要用户 go：** 换车、disable Tracer 的 `dora-nav`、上电、启动数据流、遥控开车。sudo 用 `sudo -S -p '' <命令> < ~/sudo.txt`，只由主会话用，不给子代理。
- **不依赖 ROS。** 新的 Python 工具只用标准库、numpy 和 PyYAML。移植 `pcd_to_pgm.py` 时不带任何 ROS 的东西。C++ 改动照计划 2：`no_ros_*` ctest 照过，`ldd` 里 0 个 `/opt/ros`。
- **Tracer 不变。**
  - `render.py` 不带 `--flow` 时（即 `nav`），每个机器人生成的数据流和配置和现在逐字节相同；
  - golden 照过；
  - Tracer 的 L2 照过（43 PASS）；`selftest` 21/21。
- **每个物理量只写一处。** 雷达和 IMU 的安装位置只写在传感器档案里，从事实表抄一次。站点的地图路径只写在 `site.yaml` 里。
- **地图不进仓库**，放在 `~/nvme/dora-lab/hunter/maps/<场地>/`。`site.yaml` 用本机绝对路径，照 garage 的做法；它的注释写怎么重新生成。
- 部署的检出 `~/nvme/DORA_NAV` 不动。只在 worktree `~/nvme/dora-lab/tmp/DORA_NAV-hunter`（`feature/hunter-se`）里改，不推送。提交身份照计划 2（取自 `831fe26`），提交信息末尾带 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。
- 子代理不碰真的雷达、串口和 CAN，不执行 `dora up`。阶段 B 里需要协调器时，由主会话执行 `dora up`（`dora list` 报连不上时）。
- 场地的名字是 `area_3p2x4p6_<建图日期 YYYYMMDD>`，不带车名。

## 主控替用户做的决定（请检查）

1. **建图和定位检查用档案生成的数据流**（`render.py --flow mapping|localization`），不用手写的台架文件。这样以后新车建图也不用 ROS。代价：`tools/profile` 多两个模板。
2. **栅格用移植的 `pcd_to_grid.py`**（沿轨迹做射线），不用 `map_trans`：后者不标空闲格，出的图规划器用不了。
3. **起点标记和地图坐标：** 车的后轴中点放在区域里离短墙 1.0 m、宽度正中的位置，车头朝远处的短墙。建图从这里开始，所以地图原点就是这个点，`start_pose` 是 (0, 0, 0)。计划 2 的 A–D 换到地图坐标是：
   - A (1.0, 0, 0°)
   - B (2.5, 0.5, 0°)
   - C (1.3, 0, 90°)
   - D (0, 0, 180°)
4. **`site.yaml` 里写上 A–D 这四个 `test_goals`**，用来在真地图上跑仿真 L2。计划 4 给代理建 worktree 时把它们删掉（按设计 §9，`test_goals` 由代理自己写），标准答案里留一份。
5. **定位可信的判据**（`loc_check.py`，见 Task 4）：
   - 静止：开始 TRACKING 后，60 s 里 `trust` 可信的行 ≥ 95%，`map_base` 的散布 < 0.05 m、< 1°；
   - 慢开：不出 FAILED 或 RELOCALIZING，可信的行 ≥ 90%，没有 `jump`，回到标记时离 (0, 0, 0) 在 0.10 m、3° 以内。

## Review Focus

1. **建图没有正常停下**（断电、`dora kill`、super_lio 崩溃），只剩 `PCD/scans_*.pcd` 的分段、没有 `map.pcd`：`pcd_to_grid.py --pcd` 能接多个文件并合起来。测试在 Task 3（`test_multiple_pcd_fragments_are_merged`）。
2. **点云不合要求**：ASCII 和二进制 PCD 都要能读；NaN 点要丢掉；高度带里一个点都没有（安装高度写错时地面不在 z≈0），要报错退出码 2，说明高度带并打印高度直方图，不能出一张空图。测试在 Task 3。
3. **轨迹文件不合要求**：nav_logger 的 `lio_odom.jsonl` 里没有位姿行、有坏行、只有一行，要报错或跳过坏行，不能静默地不标空闲格。测试在 Task 3（`test_trajectory_without_poses_is_an_error`）。
4. **定位记录不全**：文件缺、记录太短、一直不到 TRACKING，`loc_check.py` 要判 FAIL 并说出理由（缺文件时退出码 2），不能崩，也不能判 PASS。测试在 Task 4。
5. **目标在地图边上**：终点取最近格点时不能取到图外。测试在 Task 1（`HybridPlanner.GoalInLastCellRoundsOnMap`）。

---

## 阶段 A：代码（不要硬件）

### Task 1：规划器的终点取最近格点；每次规划打一行日志

计划 2 最终评审的 M3 和账本第 65 条，以及计划 2 Task 12 的疑虑：运行时不记录路径，换向次数只能从控制器的停车日志里数。

**Files:**
- Modify: `modules/planner/global_planner/hybrid_astar_dora/src/hybrid_planner.cpp`（目标格点，约 169–171 行）
- Modify: `modules/planner/global_planner/hybrid_astar_dora/core/a_star.tpp`（Reeds-Shepp 收尾的目标，约 296 行）
- Modify: `core/PROVENANCE.md`、`README.md`
- Modify: `src/hybrid_core.{h,cpp}` 或 `src/hybrid_astar_dora_node.cpp`（日志）
- Test: `test/test_hybrid_planner.cpp`

**Interfaces:**
- Produces:
  - `std::string describePlan(const nlohmann::json& path_msg, double plan_ms, int iterations)`，namespace `hybrid_astar`，放在 `src/hybrid_core.h`；
  - 日志行：`[hybrid_astar] plan for <goal_id>: ok, <N> poses, <C> cusps, <T> ms, <I> iterations`；出错时是 `[hybrid_astar] plan for <goal_id>: <reason>, <T> ms, <I> iterations`；
  - 换向次数 C = 相邻两点 `dir` 不同的次数。

- [ ] **Step 1：写失败的测试**

```cpp
TEST(HybridPlanner, GoalNodeIsNearestLatticePoint)
  // box map, testCar(); goal (2.0 + 0.8*res, 1.6 + 0.8*res, 0.8 * bin): path's last pose within
  // 0.5*res*sqrt(2) + 1e-6 in xy and pi/angle_bins + 1e-6 in yaw of the goal (floor gives ~0.057 m today)
TEST(HybridPlanner, GoalInLastCellRoundsOnMap)
  // goal in the last column/row (rounding up would leave the map): result is not goal_off_map
TEST(HybridCore, DescribePlanCountsCusps)
  // path poses with dir +1,+1,-1,-1,+1 -> "plan for g1: ok, 5 poses, 2 cusps, 12.5 ms, 340 iterations"
TEST(HybridCore, DescribePlanError)
  // {"error":true,"reason":"no_path"} -> "plan for g1: no_path, 3.0 ms, 10 iterations"
```

- [ ] **Step 2：** `cmake --build build --target test_hybrid_astar_dora -j4 && ctest --test-dir build -R HybridPlanner|HybridCore`。预期：新测试 FAIL。
- [ ] **Step 3：实现**
  - 目标节点取最近的格点和角度分箱（四舍五入），并钳在地图和分箱范围内。
  - `a_star.tpp` 的 Reeds-Shepp 收尾改成指向 `_goal->pose`，和 Humble 的 `analytic_expansion.cpp:130-132` 一样。这一处没有能先失败的测试（账本：0/144 次触发），在 PROVENANCE 里写明，靠现有测试兜底。
  - 节点每次规划后用 `describePlan` 打一行；计时用 `std::chrono::steady_clock` 包住 `plan()`。
- [ ] **Step 4：验证**
  - `ctest --test-dir build -R "HybridPlanner|HybridCore|HybridConfig|ReedsShepp|no_ros_in_hybrid"` 全过；
  - `ldd build/modules/planner/global_planner/hybrid_astar_dora/hybrid_astar_dora_node | grep -c /opt/ros` 输出 0；
  - `run.py check --robot ref_ackermann --site sim_box_3p2x4p6 --level 2 --work ~/nvme/dora-lab/tmp/conformance/p3_t1_l2` 退出码 0、46 PASS、A–D PASS。在报告里写每个目标的用时，以及规划器日志里每次规划的毫秒数和换向次数。
- [ ] **Step 5：提交** `fix(hybrid_astar): goal at the nearest lattice point, analytic tail to the goal pose; one log line per plan`

### Task 2：档案生成 mapping 和 localization 数据流

**Files:**
- Create: `tools/profile/templates/dataflow_mapping.yml`、`tools/profile/templates/dataflow_localization.yml`
- Modify: `tools/profile/profile_lib/render_dataflow.py`（`render_dataflow(..., flow="nav", map_dir=None)`）
- Modify: `tools/profile/profile_lib/render_configs.py`（mapping 用的 super_lio 配置）
- Modify: `tools/profile/render.py`（`--flow`、`--map-dir`）
- Test: `tools/profile/tests/test_flows.py`

**Interfaces:**
- Produces:
  - `render.py --robot R --flow mapping --map-dir DIR`：不要 `--site`。写出：
    - `apps/<apps_dir>/<dataflow_name>-mapping.gen.yml`；
    - `gen/lidar.json`，有独立 IMU 时还有 `gen/imu.json`；
    - `gen/super_lio_mapping.yaml`：在 nav 的 `super_lio.yaml` 上改 `lio.map.save_map: true`、`save_map_dir: DIR`、`map_name: map.pcd`、`if_filter: true`、`ds_size: 0.05`。
  - `render.py --robot R --site S --flow localization [--log-dir DIR]`：写出 `apps/<apps_dir>/<dataflow_name>-localization.gen.yml`，加上 nav 渲染给这个场地写的 `gen/` 配置。给了 `--log-dir`（绝对路径）时，nav_logger 的 `NAV_LOG_DIR` 用它；不给时和 nav 模板一样。
  - 两种都不写 `bringup.env`。不带 `--flow` 的行为不变。
  - mapping 的节点：雷达；独立 IMU（有的话）；`super_lio`，读 `gen/super_lio_mapping.yaml`；`nav_logger`，只接 `lio_odom: super_lio/odom`，环境变量 `NAV_LOG_DIR: <DIR>/log`。
  - localization 的节点：雷达、IMU，再加 nav 模板里 hdl、loc_refine、loc_trust、pose_fuser 和 nav_logger 的定位输入要用到的所有节点（顺着输入往上找）。手动发 `initialpose` 用的 `navcmd` 也留着。nav_logger 只接定位相关的输入。

- [ ] **Step 1：写失败的测试**

```python
def test_nav_flow_is_the_default():      # render_dataflow(tracer, garage) == render_dataflow(..., flow="nav"), byte for byte
def test_mapping_flow_rig():             # nodes == {lidar id, imu id, super_lio, nav_logger}; super_lio args gen/super_lio_mapping.yaml;
                                         # nav_logger env NAV_LOG_DIR == DIR + "/log"; rendered yaml: save_map True, save_map_dir DIR,
                                         # map_name "map.pcd", if_filter True, ds_size 0.05; every other super_lio key == the nav render's
def test_mapping_flow_imu_in_lidar():    # tracer_mini: super_lio's imu input comes from the lidar node
def test_mapping_needs_absolute_map_dir():   # relative DIR -> ProfileError naming --map-dir
def test_localization_flow_rig():        # ids include hdl, loc_refine, loc_trust, pose_fuser, nav_logger, navcmd;
                                         # --log-dir D -> nav_logger env NAV_LOG_DIR == D
def test_no_motion_in_new_flows():       # both flows, rig and tracer_mini: no chassis node, no node id astar_planner / pure_pursuit /
                                         # cmd_gate / sim, no output named cmd_vel; the graph check (_check_graph) passes
def test_cli_flow_arguments():           # --flow mapping without --map-dir -> exit 2; --flow localization without --site -> exit 2;
                                         # neither flow writes gen/bringup.env
```

- [ ] **Step 2：** `python3 -m pytest -q tools/profile/tests/test_flows.py`。预期：FAIL（还没有 `flow` 参数）。
- [ ] **Step 3：实现。** 两个模板照 `dataflow_common.yml` 的写法：雷达和 IMU 节点仍由驱动描述插入；nav_logger 的路径照 nav 模板里的写法解析。
- [ ] **Step 4：验证**
  - `python3 -m pytest -q tools/profile/tests tools/conformance/tests` 全过，golden 也在里面；
  - Tracer 和 Go2 在 `--flow nav` 下生成的每个文件，和 HEAD 上生成的逐字节相同：在 `~/nvme/dora-lab/tmp/` 里用两个输出目录比 sha256，把命令和结果写进报告。
- [ ] **Step 5：提交** `feat(profile): render mapping and localization dataflows (no chassis, no planner)`

### Task 3：`tools/map/pcd_to_grid.py`

**Files:**
- Create: `tools/map/pcd_to_grid.py`
  - 从 `~/nvme/superlio/superlio_stack/superlio_map_tools/superlio_map_tools/pcd_to_pgm.py`（只用 numpy）移植；
  - 文件头写明来源和这次的改动。
- Create: `tools/map/tests/test_pcd_to_grid.py`

**Interfaces:**
- Produces: `python3 tools/map/pcd_to_grid.py --pcd F [F ...] --out DIR --z-min Z --z-max Z [--res 0.05] [--trajectory T] [--max-range 8.0] [--free-bounds XMIN YMIN XMAX YMAX] [--drop-isolated]`
  - 输出 `DIR/map.pgm` 和 `DIR/map.yaml`，三值：占用 0、空闲 254、未知 205；yaml 里 `mode: trinary`，`negate: 0`，`occupied_thresh: 0.65`，`free_thresh: 0.196`；
  - 打印：地面高度直方图、占用 / 空闲 / 未知的格数、孤立占用格（8 邻域里没有别的占用格）的个数和坐标。`--drop-isolated` 把孤立占用格改成空闲；
  - `--trajectory` 接两种：`x,y` 每行一个的 csv；nav_logger 的 `lio_odom.jsonl`，每行是 `{"recv","msg"}`，取 `msg.pose.position.x/y`；
  - 退出码：0 成功，2 输入错误（消息里写原因）。

- [ ] **Step 1：写失败的测试**（盒子形状的点云用 `tools/profile/make_box_site.py` 里的写点云函数来做，导入方式照 `test_make_box_site.py`）

```python
def test_box_walls_free_inside_unknown_outside():  # box PCD + a straight trajectory inside: a wall cell 0, an interior cell 254,
                                                   # a cell 1 m outside the walls 205; yaml origin/resolution match the grid
def test_reads_ascii_and_binary_pcd():             # the same points written both ways -> identical map.pgm
def test_nan_points_are_dropped():
def test_empty_band_is_an_error():                 # --z-min 5 --z-max 6 -> exit 2, message names the band, histogram printed
def test_jsonl_trajectory():                       # nav_logger rows -> same free cells as the equivalent csv
def test_trajectory_without_poses_is_an_error():   # jsonl with no msg.pose rows -> exit 2 naming the file
def test_multiple_pcd_fragments_are_merged():      # box split into two files == the single file's grid
def test_isolated_cells_reported_and_dropped():    # one lone point inside: reported with its x,y; with --drop-isolated it is 254
def test_free_bounds_clip():                       # free cells outside --free-bounds become 205
```

- [ ] **Step 2：** `python3 -m pytest -q tools/map/tests`。预期：FAIL（还没有这个工具）。
- [ ] **Step 3：实现。** 移植原工具的读点云、投影、射线和裁剪，加上本任务的输入输出。
- [ ] **Step 4：** `python3 -m pytest -q tools/map/tests` 全过。再把 garage 的点云跑一遍：`--pcd /home/nvidia/nvme/tracer_slam/maps/garage_20261121/map.pcd`，其余参数照 `build_map.log` 里记下的那次（轨迹用同一目录里的 `traj.csv`），输出到 `~/nvme/dora-lab/tmp/p3_garage_grid`。占用、空闲、未知的格数应该和 `build_map.log` 的 5022 / 12963 / 20911 一致（不一致就在报告里解释差在哪）。
- [ ] **Step 5：提交** `feat(tools): pcd_to_grid -- ROS-free occupancy grid from a point-cloud map and the mapping trajectory`

### Task 4：`tools/map/loc_check.py`

**Files:**
- Create: `tools/map/loc_check.py`、`tools/map/tests/test_loc_check.py`

**Interfaces:**
- Produces: `python3 tools/map/loc_check.py RUN_DIR --phase still|drive [--expect X Y YAW_DEG] [--settle-s 5]`
  - 读 `RUN_DIR` 里的 `trust.jsonl`（`msg.status`、`msg.reason`）、`refine_state.jsonl`（`msg.state`）、`map_base.jsonl`（位姿格式照 `pose_fuser` 的 README）；
  - 每条判据打一行 `PASS|FAIL <名字>: <数值>`；
  - 退出码：0 全过，1 有 FAIL，2 缺文件或文件读不了。
  - 判窗从第一次 TRACKING 之后 `--settle-s` 秒开始，到记录结束。
  - **still：**
    - `window_long`：窗口 ≥ 60 s；
    - `tracking`：窗口里 refine 的每一行都是 TRACKING；
    - `trusted`：`status == 0` 的行 ≥ 95%；
    - `spread_xy`：map_base 离均值的最大距离 < 0.05 m；
    - `spread_yaw`：偏航的最大偏差 < 1.0°。
  - **drive：**
    - `tracking`：窗口里没有 FAILED 或 RELOCALIZING；
    - `trusted`：≥ 90%；
    - `no_jump`：没有一行 reason 是 `jump`；
    - `end_pose`：最后一个 map_base 离 `--expect`（默认 0 0 0）在 0.10 m、3° 以内。

- [ ] **Step 1：写失败的测试**（在临时目录里合成运行记录）

```python
def test_still_pass():                 # 90 s, TRACKING from 3 s, status 0, spread 0.01 m / 0.2 deg -> exit 0, every line PASS
def test_still_spread_fails():         # spread 0.08 m -> exit 1, "FAIL spread_xy: 0.080"
def test_still_never_tracking():       # only RELOCALIZING -> exit 1, "FAIL tracking"
def test_still_too_short():            # 30 s after TRACKING -> exit 1, "FAIL window_long"
def test_drive_pass():                 # 95 % trusted, ends at (0.04, -0.03, 1.5 deg) -> exit 0
def test_drive_jump_fails():           # one reason "jump" -> exit 1, "FAIL no_jump"
def test_drive_failed_state_fails():   # a FAILED row after TRACKING -> exit 1
def test_missing_file_is_exit_2():     # no trust.jsonl -> exit 2 naming it
```

- [ ] **Step 2：** `python3 -m pytest -q tools/map/tests/test_loc_check.py`。预期：FAIL。
- [ ] **Step 3：实现。**
- [ ] **Step 4：** `python3 -m pytest -q tools/map/tests` 全过。
- [ ] **Step 5：提交** `feat(tools): loc_check -- judge a localization run from nav_logger's records (still / drive)`

### Task 5：文档和回归

**Files:**
- Create: `tools/map/README.md`（两个工具的用法和判据）
- Modify: `docs/ROBOT_PROFILE.md`：在场地一节后面加"做一个新场地（不用 ROS）"，步骤如下：
  1. `render.py --flow mapping`；
  2. 车停在起点标记上，`dora start`；
  3. 遥控慢开一两圈，回到标记；
  4. 用 `dora stop` 停，不要用 `kill`：停下时才保存地图；
  5. `pcd_to_grid.py`；
  6. 写 `site.yaml`；
  7. `render.py --flow localization` 和 `loc_check.py`。
  
  写明：地图原点就是建图起点；高度带相对地面；没有 `map.pcd` 时可以用分段文件。
- Modify: `docs/superpowers/plans/2026-11-26-hunter-se-progress.md`：加计划 3 一节，写阶段 A 的提交和测试数字。

- [ ] **Step 1：** 写文档。文档里每个命令都要真的跑过：用合成盒子点云走一遍第 5 步，用 Task 4 的合成记录走一遍第 7 步。
- [ ] **Step 2：回归**
  - 完整编译，`ctest --test-dir build -j4` 全过；
  - `python3 -m pytest -q tools/conformance/tests tools/profile/tests tools/map/tests modules/drivers/wit_imu_dora/tools` 全过；
  - `cd apps/tracer && python3 -m pytest -q test_viz_overlay.py` 全过；
  - Tracer L2：`run.py check --robot tracer_mini --site garage_20261121 --level 2` 43 PASS；
  - `run.py selftest` 21/21。
- [ ] **Step 3：提交** `docs: making a site without ROS (mapping / localization flows, pcd_to_grid, loc_check); plan 3 phase A`

---

## 阶段 B：硬件（主会话做，每一步要用户 go）

### Task 6：准备

- [ ] **Step 1：** 确认计划 1 的硬件步骤都做完了：0.3 接线、1.4 第 6 步、1.7 第 4–5 步（桌上台架 120 s 通过）。没做完的，先按计划 1 做（每步要 go）。
- [ ] **Step 2（go）：** 计划 1 Task 0.5：`systemctl --user disable --now dora-nav`。进度文档里写明，计划 5 结束时要 `enable --now`。
- [ ] **Step 3（用户做）：**
  - 把 Orin、Helios、HWT9073 装上 Hunter 并上电。怎么供电由用户定；Hunter 的 CAN 不接。
  - 在区域里贴出起点标记（见"主控替用户做的决定"第 3 条）和区域的四个角。
- [ ] **Step 4（用户量）：** 把这些填进 `~/nvme/dora-lab/hunter/facts/hardware_facts.md`：
  - 雷达和 IMU 相对 `base_footprint`（后轴中点在地面上的投影）的 xyz 和 rpy；
  - IMU 的 `/dev/serial/by-id/` 路径；
  - Helios 的 IP。
  
  主会话把它们抄进 `robots/sensor_rig_helios_wit/robot.yaml`，替换 `BENCH VALUE` 和 `REPLACE_WITH_THE_ADAPTER`，再检查：`render.py --robot sensor_rig_helios_wit --site sim_box_3p2x4p6 --configs-only --out ~/nvme/dora-lab/hunter/bench/gen` 退出码 0。提交 `chore(rig): sensor mounts measured on the Hunter`。
- [ ] **Step 5（go）：车上静止检查。** 车停在标记上，按计划 1 Task 1.7 第 4–5 步跑台架 120 s，再执行 `python3 bench_check.py bench_log.jsonl`，退出码 0。没过就停下，报告给用户，不调参硬凑。

### Task 7：遥控建图

- [ ] **Step 1：** `python3 tools/profile/render.py --robot sensor_rig_helios_wit --flow mapping --map-dir ~/nvme/dora-lab/hunter/maps/area_3p2x4p6_<YYYYMMDD>/raw`，退出码 0。
- [ ] **Step 2（go）：开始建图**
  1. 车停在起点标记上；
  2. 执行 `dora list`，连不上就先 `dora up`；
  3. `cd apps/rig && dora start rig-nav-mapping.gen.yml --name rig-mapping --detach`；
  4. 车静止 15 s，等 super_lio 对齐重力。
- [ ] **Step 3（用户开车）：**
  - 遥控，速度 ≤ 0.3 m/s；
  - 沿四周离墙约 0.5 m 绕一到两圈，中间转几个弯；
  - 最后回到起点标记，静止 10 s。
- [ ] **Step 4：** 执行 `dora stop --name rig-mapping`。检查：
  - `raw/map.pcd` 存在，点数 > 10,000；
  - `raw/log/<时间>/lio_odom.jsonl` 存在；
  - 最后一个 odom 离原点 ≤ 0.15 m（车放回标记的误差约 5 cm，再加漂移）。
  
  超了就报告给用户，问要不要重建。没有 `map.pcd` 只剩分段的，用分段文件做下一个任务，并记下来。

### Task 8：栅格、场地、仿真检查

- [ ] **Step 1：出栅格**

```
python3 tools/map/pcd_to_grid.py --pcd <raw>/map.pcd --out <场地目录> --z-min 0.10 --z-max 0.60 --res 0.05 \
  --trajectory <raw>/log/<时间>/lio_odom.jsonl --free-bounds -1.0 -1.6 3.6 1.6
```

  - 读输出里 `floor estimate: z = … m` 那一行（0.02 m 一档）：它要在 [−0.05, 0.05] 里，否则停下：安装高度写错了。`--z-min` 离它不到 0.05 m 时工具会打印 `WARNING`，也要处理（把 `--z-min` 抬高）。
  - 孤立占用格要给用户看，问要不要 `--drop-isolated`。
  - 把 `map.pcd` 拷到 `<场地目录>/map.pcd`。
- [ ] **Step 2：** 写 `sites/area_3p2x4p6_<YYYYMMDD>/site.yaml`：
  - `map.pcd`、`map.grid_yaml` 用绝对路径；
  - `start_pose: {x: 0, y: 0, yaw_deg: 0}`；
  - `test_goals` 是 A–D（见"主控替用户做的决定"第 3 条），ID 写 A、B、C、D；
  - 注释写怎么重新生成（Task 7、8 的命令）。
- [ ] **Step 3：仿真检查**
  - `run.py check --robot ref_ackermann --site area_3p2x4p6_<YYYYMMDD> --level 2 --work ~/nvme/dora-lab/tmp/conformance/p3_area_l2`：退出码 0，A–D PASS；
  - 规划器日志里每次规划的用时 < 1.0 s（`max_planning_time_s` 的一半）；日志在 `<work>/out/<uuid>/log_astar_planner.jsonl`（节点 id 是 `astar_planner`，每行一个 JSON，文字在 `msg` 里），用 `grep -h '"plan for' <work>/out/*/log_astar_planner.jsonl` 取；
  - 报告每个目标的用时和换向次数。
  
  某个目标在真地图上到不了，就停下，把地图和规划器的理由给用户看，由用户定目标。不悄悄改目标。
- [ ] **Step 4：** 提交 `feat(sites): area_3p2x4p6_<YYYYMMDD> -- mapped on the Hunter with Helios-16P + HWT9073, no ROS`

### Task 9：定位检查

- [ ] **Step 1：** `render.py --robot sensor_rig_helios_wit --site area_3p2x4p6_<YYYYMMDD> --flow localization --log-dir ~/nvme/dora-lab/hunter/loc_logs`，退出码 0。
- [ ] **Step 2（go）：静止**
  1. 车停在标记上；
  2. `cd apps/rig && dora start rig-nav-localization.gen.yml --name rig-loc --detach`；
  3. 等到 TRACKING（最多 60 s），再静止 90 s；
  4. `python3 tools/map/loc_check.py <这次的记录目录> --phase still`，退出码 0。
  
  一直到不了 TRACKING 时，看 `refine_state` 的理由。可以在传感器档案的 `modules.loc_refine.*` 里调参（比如 `min_points`，现在的默认值是给 Mid-360 定的），要附证据并记下来。
- [ ] **Step 3（go，用户开车）：** 同一个数据流继续跑。用户遥控慢开一圈（≤ 0.3 m/s，60–90 s），回到标记。然后执行 `dora stop --name rig-loc`，再执行 `loc_check.py <记录目录> --phase drive --expect 0 0 0`，退出码 0。
- [ ] **Step 4：** 进度文档加阶段 B 的结果：事实表里用到的值、地图的格数、L2 的用时、两次定位检查的每一行判据。交接文件更新到当前状态。提交 `docs: Hunter SE plan 3 done -- area mapped without ROS, localization trusted still and driving`。

### 收尾

- 计划 3 的整体审查范围：从计划 3 开工时的提交到 HEAD。
- Orin 留在 Hunter 上，给计划 4、5 用。Tracer 的 `dora-nav` 保持 disable，计划 5 结束时 enable。
