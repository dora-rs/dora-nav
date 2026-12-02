# 导航模块化 P2：仿真里的定位 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** L2 不再绕开定位。
- 仿真按模块描述装配数据流：
  - 描述里有 `sim:` 的定位模块真的在环里跑，吃 sim2d 合成的 2D 扫描和轮速里程计；
  - 没有 `sim:` 的定位模块由核心的 `sim_truth` 顶替，行为和今天一样。
- 新增 L1-loc：把录下来的数据回放给定位模块，按定位契约逐项检查。

**Architecture:**
- **sim2d（C++）多两个可选输出：** `scan_sensor`（`scan.sensor/v1`）和 `odom`（`odom.wheel/v2`）。只有 `sim2d.json` 里配了才发；配不配由渲染器按定位模块的 `sim:` 决定。
- **新文件 `profile_lib/assemble_sim.py`：**
  - 用 `plan()` 选模块，再用一张"仿真端口表"代替传感器、底盘、障碍物：传感器端口、`chassis.odom`、`obstacle.scan`、`sim.truth` 都指向 sim2d。
  - L2（`sim_suite`）和 L1-loc（新的 `loc_suite`）都用它。
- **一个带噪真值的测试定位模块**（测试夹具里的一个包）证明这两条路都通。Cartographer 在环和 2D Tracer 的 L2 是之后的 P3 收尾，不在这次。

**Tech Stack:** C++17（sim2d，gtest），Python 3.10，PyYAML，pytest；dora-rs 1.1.0。

**Spec:** `docs/superpowers/specs/2026-11-29-nav-modules-design.md`（批准）：第 14 节 P2 那一行，以及 6.2、6.3、7、8.3（`sim`、`replay`）、11.2、11.3、12.3。P1a、P1b 计划的决定继续有效。

## Global Constraints

- **工作区：** `~/nvme/dora-lab/tmp/DORA_NAV-r4docs`，分支 `feature/nav-modules-p2`，从 `private/feature/hunter-se` 的 `ca3c953` 开。
  - 开工前和每个任务提交前 `git fetch origin`。`feature/hunter-se` 有新提交（Xavier 的 R5）就停下来报告，不要自己合。
  - 推送、开 PR 都要用户点头；不推 `feature/hunter-se`。
- **编译：** 这个克隆自己的 `build/`，选项同 Orin 的只读核心：

  ```
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDORA_ROOT=$HOME/dora-lab/deps/install/dora \
    -DCMAKE_PREFIX_PATH=$HOME/dora-lab/deps/install -DCHASSIS_EXCLUDE=dora_mickrobot
  ```

  只读核心 `clean/DORA_NAV_f704be0`（部署在用）一个字都不碰。
- **`scan.sensor/v1`（6.3 节，原样）：**
  - 布局：二进制、小端：`f64 stamp, f64 scan_time, f32 angle_min, f32 angle_increment, f32 time_increment, f32 range_min, f32 range_max, u32 n, n×f32 ranges`。
  - 没有回波为 +inf。角度 0 是传感器的 +x 方向，逆时针为正。
  - `stamp` 是第一条射线的时间，用 **CLOCK_MONOTONIC 的绝对秒数**：`std::chrono::steady_clock::now().time_since_epoch()`，不减进程起点。
- **`odom.wheel/v2`：** v1 加 `header.stamp_mono`（CLOCK_MONOTONIC 秒）；`header.timestamp` 照旧是节点自己的时钟。字段照 Tracer 包 `chassis_node.py` 的 `odom()`：`frame_id: wheel_odom`、`child_frame_id: wheel_base_footprint`。
- **定位契约（6.2 节，原样）：**
  - pose：≥ 5 Hz，相邻间隔 ≤ 0.3 s；
  - trust：≥ 5 Hz，间隔 ≤ 0.3 s；
  - state：≥ 1 Hz，间隔 ≤ 1.0 s，变化时立即发；状态取 WAIT_DATA、RELOCALIZING、CONVERGING、TRACKING、FAILED；
  - 收到 initialpose 后 ≤ 5 s 进入 RELOCALIZING 或 CONVERGING；
  - 传感器停了：1 s 内 trust 变成 2，或者已经 0.5 s 不再发；
  - 频率只在输入数据在流的时候才要求。
- **Tracer 不变：**
  - 渲染矩阵 `render_matrix.py compare` 对 `90c80de` 基准 same；
  - Tracer L2 的检查 id 和结果，和 `ca3c953` 上跑的一模一样（任务 7 第 1 步存基准）；
  - golden、selftest 25/25、ref_ackermann L2、Tracer 包 L2 照过。Hunter 包 L2 照 C6 豁免（Orin 上没有 Hunter 驱动）。
- **命名和边界：**
  - 没有 ROS；
  - 核心源码里没有车型名（`tools/conformance/core_boundary.py names` 0 FAIL）；
  - 核心代码和核心文档里不出现 `cartographer`（检查命令同 P1b）。
- **测试：**
  - 只用仿真和 vcan0；起数据流用名字 `conf-*` 或 `p2-*`；
  - 不停 `tracer2d-nav`（车上的部署在跑），不执行 `dora destroy`、`down`、`up`；
  - 不打开串口和 CAN 设备。
- **Git 和错误信息：**
  - 只 `git add` 明确的路径；
  - 身份照 P1b（作者取自 `831fe26`，邮箱 `4655609+bobdingAI@users.noreply.github.com`），说明最后一行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`；
  - 错误信息格式：`<文件>: <字段>: <原因>`，抛 `ProfileError` 或 `EnvError`。

## 我替用户做的决定（交计划时列给用户）

1. **`fake_rplidar` 不做。** 它的用途（按场景栅格合成扫描）由 sim2d 的 `scan_sensor` 承担；L1 没有传感器替身这一项，L1-loc 用录制数据。
   - 错了的代价：以后单独加一个替身节点。
2. **`scan_to_base` 留在 `dora-nav-lidar2d` 包里**（P3 时用户批准的位置）。仿真里 `obstacle.scan` 照今天用 sim2d 的 `scan`（`scan.base/v1`）。
3. **`sim_truth` 照搬今天空闲 `sim_mission` 的定位替身：**
   - pose 原样转发 sim2d 的 `map_base`（含 `pose_error`）；
   - trust 恒为 0，每 0.1 s 一条；
   - state 恒为 TRACKING，起来就发一条，以后每 0.5 s 一条。
   - `sim_mission` 加 `stand_in_loc`（默认 true，场景套件照旧）。L2 的空闲场景设成 false。
   - 场景套件（`scenario_suite`）这次不改。
4. **真值端口：** 新命名空间 `sim.*`，只有仿真和回放能提供，任何模块都不能 `provides`。`sim.truth`（`pose.map_base/v1`）在 L2 里是 `sim2d/map_base`，在 L1-loc 里是回放的 `truth`。
   - 一个模块对 `sim.*` 的输入不是 `optional` 时，它就只能在仿真里跑，档案的 `pipeline` 不能选它（`sim_truth` 就是这样）。
5. **仿真里没有的端口：** `chassis.state` 在仿真端口表里没有。`cmd_gate`、`navcmd` 的这个输入在 L2 里不接，和今天手写的 L2 一样。只有清单 `SIM_ABSENT_PORTS = ("chassis.state",)` 里的端口可以这样不接，别的缺来源一律报错。
6. **sim2d 合成扫描的默认值（A2M8 的典型值）：**
   - 720 条射线，覆盖 360°，量程 0.15–12.0 m，10 Hz（50 ms 节拍的每 2 拍），没有噪声；
   - 安装位置取绑定给这个定位模块的 `lidar2d` 实例的 `mount`（xyz 的 x、y，rpy 的 yaw）；
   - 可以在档案 `modules.sim2d.scan_sensor` 里调。没有车身遮挡（仿真世界里没有车自己），不做 `mask_deg`。
7. **sim2d 轮速里程计：**
   - 用真值的 v、w 积分；报告的 w = `w_gain` × 真 w（模拟履带打滑时多报转角，默认 1.0）；
   - v、w 可以加白噪声（σ，默认 0），有种子；
   - 每拍（20 Hz）一条。
8. **限度写在套件里**（11.2 节："限度写在套件里，按模块和数据来定"）。这次只有默认值：
   - L1-loc 和 L2 的精度：TRACKING 期间位置误差 p95 ≤ 0.10 m，朝向 p95 ≤ 3°；
   - 收敛 ≤ 10 s。

   不给描述加新字段，所以 `module_description` 版本不动。`replay:` 只用 `{dataset: <文件>}`：路径相对于模块所在的包，或者 `$NAV_DATASETS`。
9. **数据集不进核心仓库。** `tools/conformance/make_dataset.py` 现生成（仿真 + `sim_tour` 开一圈 + 录制节点）。测试和验收都先生成。
10. **L1-loc 挂在 `check --level 1`：** 选中的定位模块有 `replay:` 才跑，结果算 level 1，检查 id `loc.*`。没有 `replay:` 的（lio3d）不出 `loc.*` 结果，和今天一样。

## Review Focus

1. **`sim.slots` 写了档案里没有的传感器种类**（比如 `lidar2d`，档案只有 3D 雷达）：渲染时报错，写明模块文件、`sim.slots`、缺的种类。不能悄悄出一个没有 `scan_sensor` 的 sim2d。测试在任务 4。
2. **两个 `lidar2d` 实例**，用 `pipeline.bindings` 绑给定位模块：sim2d 的扫描用被绑的那个实例的安装位置。测试在任务 4。
3. **回放数据集不对**（文件不在、不是 navrec、缺模块要的端口、类型不对）：EnvError（退出码 2），写明数据集和缺的端口，不能算成 FAIL。测试在任务 9。
4. **在环的定位模块起不来或者不发消息：** L2 不能卡住；`S.loc_in_loop` 是 FAIL，原因写"没有收到 localization.pose"，其余等待都有上限。测试在任务 7（判定函数，用空记录）。
5. **扫描时间戳的时钟：** `scan_sensor` 的 `stamp` 必须是绝对 CLOCK_MONOTONIC，不是进程起点开始的时间；carto2d 拿它和里程计的 `stamp_mono` 对齐。测试在任务 2（gtest：stamp 和 `steady_clock` 现在的值相差 < 1 s），任务 9 的集成测试再对照接收时间核一次。

---

## 文件结构

| 文件 | 职责 |
|---|---|
| `modules/simulation/sim2d_dora/src/sim2d.{h,cpp}` | `ScanSensorConfig`、`OdomConfig`、`SensorScan`、`Sim2D::scanSensor`、`WheelOdom`、`serializeScanSensor`、配置读取 |
| `modules/simulation/sim2d_dora/src/sim2d_node.cpp` | 配了才发 `scan_sensor`、`odom` |
| `modules/simulation/sim2d_dora/test/test_sim2d.cpp` | 新的 gtest |
| `modules/simulation/sim_truth/sim_truth.py`（新） | 真值当定位：转发 pose，按周期发 trust 和 state |
| `modules/_catalog/sim_truth.yaml`（新） | 它的描述（`role: localization`，必需输入在 `sim.truth` 上） |
| `modules/simulation/sim2d_dora/scripts/sim_mission.py` | `stand_in_loc` |
| `tools/profile/profile_lib/wiring.py` | `sim` 命名空间：模块不能提供 |
| `tools/profile/profile_lib/assemble.py` | `_pick` 拒绝只能在仿真里跑的模块；`assemble_configs` 把定位模块的 `sim` 交给 `_render_sim2d` |
| `tools/profile/profile_lib/render_configs.py`、`schema.py` | `scan_sensor`、`odom` 两组（默认值、安装位置、可调键） |
| `modules/simulation/sim2d_dora/config/sim2d_default.json` | 两组的默认值（`scan_sensor_default`、`odom_default`，渲染器读，不进 gen） |
| `tools/profile/profile_lib/assemble_sim.py`（新） | `SimAssembly`、`sim_ports`、`expand_module`、`assemble_sim` |
| `tools/conformance/conflib/sim_suite.py` | 改用 `assemble_sim`；`S.loc_in_loop`、`S.loc_accuracy` |
| `tools/conformance/conflib/loc_checks.py`（新） | L1-loc 和 `S.loc_accuracy` 共用的纯判定函数 |
| `tools/conformance/conflib/loc_suite.py`（新） | L1-loc 的运行（回放 → 模块 → 录制）和结果 |
| `tools/conformance/nodes/sim_tour.py`、`tools/conformance/nodes/loc_driver.py`（新） | 开一圈；按时间发 initialpose |
| `tools/conformance/make_dataset.py`（新） | 生成回放数据集 |
| `tools/conformance/run.py` | level 1 = 底盘 + L1-loc |
| `tools/conformance/tests/fixtures/loc_noisy_pkg/`（新） | 测试包：`test_loc_noisy` 模块、`test_lidar2d` 驱动、机器人 `twod_noisy` |
| 文档 | `docs/LOCALIZATION_CONTRACT.md`、`docs/NAV_MODULES.md`、`docs/SENSOR_CONTRACT.md`、`tools/conformance/README.md`、本计划的执行记录 |

---

### Task 1: sim2d 合成 2D 扫描（`scan.sensor/v1`）

**Files:** `sim2d.h`、`sim2d.cpp`、`test/test_sim2d.cpp`

**Interfaces:**
- **Produces（`sim2d.h`）：**
  - `struct ScanSensorConfig { bool enabled = false; std::array<double, 3> mount{0, 0, 0}; int n = 720; double range_min = 0.15, range_max = 12.0, noise_sigma = 0.0; int period_ticks = 2; };`
    - `mount` 是 x、y（m）和 yaw（rad）；
    - `SimConfig` 里加成员 `scan_sensor`。
  - `struct SensorScan { double stamp = 0, scan_time = 0; float angle_min = 0, angle_increment = 0, time_increment = 0, range_min = 0, range_max = 0; std::vector<float> ranges; };`
  - `SensorScan Sim2D::scanSensor(double stamp_mono, double scan_time) const;`
    - 射线 i 的角度：`angle_min = -π`，`angle_increment = 2π/n`；
    - 从传感器位置沿 世界朝向 = `pose.yaw + mount.yaw + angle_min + i·inc` 步进（步长取格子的一半，和 `scan()` 一样）；
    - 第一个世界格子的距离写进 `ranges[i]`；不在 `[range_min, range_max]` 里就写 +inf；
    - `noise_sigma > 0` 时加高斯噪声，用单独的生成器，种子 `pose_error.seed + 7`；
    - `time_increment = scan_time / n`。
  - `std::string serializeScanSensor(const SensorScan&);`：Global Constraints 里的布局。
  - JSON 组 `"scan_sensor": {"mount": [x, y, yaw_deg], "n", "range_min", "range_max", "noise_sigma", "period_ticks"}`。
    - 这一组在 = `enabled`；
    - 未知键、`n < 1`、`range_min >= range_max`、`period_ticks < 1` 都是加载错误，写明字段。

- [ ] **Step 1：** 写失败的 gtest（`test_sim2d.cpp`，用文件里已有的合成栅格辅助函数）：

```cpp
TEST(Sim2DScanSensor, SeesTheWallAtTheMountedRangeAndBearing)   // 车在 (1,1,0)，墙在 x=3；mount (0.2,0,π)：
  // 朝后的传感器在角度 π（i = n/2）处看到墙，距离 = 3 - 1.2，误差 < 一个格子；角度 0 处看到 x=0 附近的墙
TEST(Sim2DScanSensor, OutOfRangeIsInfinity)                     // range_max = 0.5：所有射线 +inf
TEST(Sim2DScanSensor, SerializesTheContractLayout)              // 字节数 40 + 4n；按布局读回 stamp、scan_time、
  // angle_min = -π、angle_increment = 2π/n、time_increment = scan_time/n、n、range_min、range_max 都对
TEST(SimConfig, LoadsScanSensor)                                // mount 的 yaw 从度换成弧度；没有这一组 = enabled false
TEST(SimConfig, BadScanSensorIsAnError)                         // 未知键、n=0、range_min>=range_max、period_ticks=0
```

- [ ] **Step 2：** `cmake --build build -j8 --target test_sim2d && build/modules/simulation/sim2d_dora/test_sim2d --gtest_filter='*ScanSensor*'`
  - **Expected:** 编译失败（`ScanSensorConfig` 没定义）。
- [ ] **Step 3：** 实现上面的接口。
- [ ] **Step 4：** 同一条命令。
  - **Expected:** 新测试 PASS，原有的 `Sim2D*`、`SimConfig*` 全 PASS。
- [ ] **Step 5：** 提交 `feat(sim2d): a 2D lidar scan in the sensor frame (scan.sensor/v1), optional`。

### Task 2: sim2d 轮速里程计（`odom.wheel/v2`），节点发两个新输出

**Files:** `sim2d.h`、`sim2d.cpp`、`sim2d_node.cpp`、`test/test_sim2d.cpp`

**Interfaces:**
- **Consumes：** 任务 1 的 `scanSensor`、`serializeScanSensor`。
- **Produces：**
  - `struct OdomConfig { bool enabled = false; double w_gain = 1.0, sigma_v = 0, sigma_w = 0; unsigned seed = 1; };`（`SimConfig::odom`）；
  - `class WheelOdom { public: explicit WheelOdom(OdomConfig); void step(double dt, double v_true, double w_true); nav_costmap::Pose2D pose() const; double v() const; double w() const; };`
    - 报告值：`v = v_true + N(0, σv)`，`w = w_gain·w_true + N(0, σw)`；
    - 位姿用报告值积分（和 `Sim2D::step` 一样的精确圆弧）；
  - JSON 组 `"odom": {"w_gain", "sigma_v", "sigma_w", "seed"}`：这一组在 = `enabled`；未知键、`w_gain <= 0`、负的 σ 是加载错误。
  - `inline double monoNow()`（`sim2d.h`）：`std::chrono::steady_clock::now().time_since_epoch()` 的秒数，节点打 `stamp`、`stamp_mono` 都用它。
- **节点：**
  - `scan_sensor.enabled` 时，每 `period_ticks` 拍发一条 `scan_sensor`：
    - `scan_time = period_ticks·dt`；
    - `stamp` = 现在的 CLOCK_MONOTONIC − `scan_time`。
  - `odom.enabled` 时，每拍发一条 `odom`：JSON 字段照 Global Constraints，`header.timestamp` 用节点的 `t`，加上 `stamp_mono`。
  - 两组都没配时，节点的输出和今天逐字一样。
  - 文件头的输出说明补上这两个。

- [ ] **Step 1：** 写失败的 gtest：

```cpp
TEST(WheelOdom, IdealFollowsTheTruth)        // w_gain 1、σ 0：直线加转弯，和 Sim2D::pose() 的差 < 1e-9
TEST(WheelOdom, WGainScalesTheTurning)       // w_gain 1.136，原地转 90°：里程计的 yaw 是 102.2°（±0.1°）
TEST(WheelOdom, NoiseIsSeeded)               // 同样的种子和命令 = 同样的位姿序列；不同种子不同
TEST(SimConfig, LoadsOdomAndRejectsBadOdom)
TEST(Sim2DScanSensor, StampIsTheMonotonicClock)   // Review Focus 5：节点用的取时函数 monoNow()（抽成 sim2d.h 里的
  // inline）和 steady_clock::now().time_since_epoch() 相差 < 1 s，而且 > 1000 s（Orin 开机几分钟后都成立；
  // 它不是进程起点算起）
```

- [ ] **Step 2：** 跑 `test_sim2d --gtest_filter='*WheelOdom*:*Odom*:*Stamp*'`。
  - **Expected:** 编译失败。
- [ ] **Step 3：** 实现，然后改节点。
- [ ] **Step 4：** 跑全部 `test_sim2d`。
  - **Expected:** 全 PASS。
- [ ] **Step 5：** 节点冒烟：用 `p2-sim2d-smoke` 数据流起 sim2d，配上两组，接录制节点录 5 s。
  - `scan_sensor` 是 10 Hz，`stamp` 和接收时间相差 < 0.2 s，按 `scan.sensor/v1` 解析得了；
  - `odom` 是 20 Hz，有 `stamp_mono`。

  把命令和结果写进执行记录。
- [ ] **Step 6：** 提交 `feat(sim2d): wheel odometry (odom.wheel/v2, w_gain and seeded noise); the node sends scan_sensor and odom when configured`。

### Task 3: `sim.*` 端口和只能在仿真里跑的模块

**Files:** `wiring.py`、`assemble.py`（`_pick`）、`modules.py`（输入检查）、`tools/profile/tests/test_wiring.py`、`test_sensors_pipeline.py`

**Interfaces:**
- **Produces：**
  - `wiring.SIM_NAMESPACE = "sim"`。`_check_namespace` 对 `sim.*` 报错：`provides.sim.truth: sim.* ports come only from the simulator or a replay (L2, L1-loc); a module cannot provide them`。
  - `modules.sim_only(m) -> bool`：有一个输入在 `sim.*` 上而且不是 `optional`。
  - `_pick` 遇到只能在仿真里跑的模块就报错：`<robot.yaml>: pipeline.<role>: <name> runs only in the simulator (input <node>.<input> on sim.truth is required) -- the conformance kit puts it in (sim_truth)`。
  - 渲染时 `sim.*` 输入没有生产者：可选的照规则不写，必需的不会出现（选不上）。

- [ ] **Step 1：** 写失败的测试：

```python
def test_a_module_cannot_provide_sim_ports(tmp_path)        # provides: {sim.truth: ...} -> ProfileError，消息含 "sim.* ports"
def test_a_required_sim_input_makes_the_module_sim_only(tmp_path)   # pipeline 选它 -> ProfileError，含 "runs only in the simulator"
def test_an_optional_sim_input_is_left_out_of_the_render(tmp_path)  # make_pkg 的 test_loc 加 truth: {port: sim.truth,
    # accepts: [pose.map_base/v1], optional: true}：渲染出的节点没有 truth 输入，其余一字不变
```

- [ ] **Step 2：** `cd tools/profile && python3 -m pytest -q tests/test_wiring.py tests/test_sensors_pipeline.py -k sim`
  - **Expected:** 3 FAIL。
- [ ] **Step 3：** 实现。
- [ ] **Step 4：** 跑 `python3 -m pytest -q tests` 和 `python3 render_matrix.py compare`。
  - **Expected:** 全过，matrix same。
- [ ] **Step 5：** 提交 `feat(profile): sim.* ports (simulator / replay only) and sim-only modules`。

### Task 4: 渲染器给 sim2d 配扫描和里程计

**Files:** `render_configs.py`（`_render_sim2d`）、`assemble.py`（调用处）、`schema.py`（`SIM2D_SPEC`）、`sim2d_default.json`、`tools/profile/tests/test_assemble_configs.py`

**Interfaces:**
- **Consumes：** 任务 1、2 的 JSON 组。
- **Produces：**
  - `_render_sim2d(robot, site, chassis_doc, repo, bindings=None, grid_yaml=None, loc=None)`：`loc` 是选中的定位模块（描述 dict）。
    - `loc` 有 `sim.slots` 含 `lidar2d` 时写 `scan_sensor` 组：默认值取 `sim2d_default.json` 的 `scan_sensor_default`；`mount` 取 `loc["_bindings"]`，没有就取全局绑定里 `lidar2d` 实例的 `mount`（`[xyz[0], xyz[1], degrees(rpy[2])]`）；最后并入 `modules.sim2d.scan_sensor` 的键。
    - `loc` 的 `sim.odom` 为真时写 `odom` 组：默认值 `odom_default` ⊕ `modules.sim2d.odom`。
    - 默认值的两个键在渲染时删掉，不进 gen。
  - 报错：
    - `sim.slots` 里有 `lidar2d` 以外的种类：`<模块文件>: sim.slots: sim2d simulates lidar2d only, got lidar3d`；
    - 有 `lidar2d` 但档案没有这个种类的实例：`<模块文件>: sim.slots: lidar2d: the profile has no lidar2d sensor`。
  - `SIM2D_SPEC` 加 `scan_sensor`（`n`、`range_min`、`range_max`、`noise_sigma`、`period_ticks`；**没有** `mount`：它由档案的安装位置决定，调它就照 8.3 节的规则报"derived from the profile"）和 `odom`（`w_gain`、`sigma_v`、`sigma_w`、`seed`）。

- [ ] **Step 1：** 写失败的测试，用 `test_sensors_pipeline` 的 `make_pkg` 造带 `lidar2d` 的机器人：

```python
def test_sim2d_gets_a_scan_sensor_for_a_sim_capable_localization(tmp_path)   # test_loc 加 sim: {slots: [lidar2d], odom: true}
    # -> sim2d.json 有 scan_sensor（mount = FRONT 的 [x, y, yaw_deg]，n 720）和 odom（w_gain 1.0）
def test_sim2d_scan_sensor_uses_the_bound_instance(tmp_path)    # 两个 lidar2d（FRONT、REAR），bindings 把 REAR 绑给 test_loc
    # -> mount = REAR 的值（Review Focus 2）
def test_sim_slot_without_a_sensor_is_an_error(tmp_path)        # 只有 3D 雷达 + sim: {slots: [lidar2d]} -> ProfileError
    # （Review Focus 1）
def test_sim2d_tuning_of_scan_sensor_and_odom(tmp_path)         # modules.sim2d: {scan_sensor: {n: 360}, odom: {w_gain: 1.136}}
def test_sim2d_scan_sensor_mount_cannot_be_tuned(tmp_path)      # modules.sim2d.scan_sensor.mount -> "derived from the profile"
def test_sim2d_unchanged_without_sim(tmp_path)                  # tracer_mini：sim2d.json 没有这两组（另由 matrix compare 保证逐字）
```

- [ ] **Step 2：** `python3 -m pytest -q tests/test_assemble_configs.py -k sim2d`
  - **Expected:** 新测试 FAIL。
- [ ] **Step 3：** 实现。
- [ ] **Step 4：** 跑 `python3 -m pytest -q tests` 和 `python3 render_matrix.py compare`。
  - **Expected:** 全过，same（矩阵里没有带 `sim:` 定位模块的机器人）。
- [ ] **Step 5：** 提交 `feat(profile): sim2d gets a scan sensor and wheel odometry for a localization module that runs in the sim`。

### Task 5: `sim_truth` 模块，`sim_mission` 的 `stand_in_loc`

**Files:** `modules/simulation/sim_truth/sim_truth.py`（新）、`modules/_catalog/sim_truth.yaml`（新）、`sim_mission.py`、`tools/conformance/templates/mission_idle.json`、`modules/simulation/sim_truth/test_sim_truth.py`（新）

**Interfaces:**
- **Produces：**
  - `sim_truth.yaml`：
    - 字段：`module: sim_truth`、`role: localization`、`contract: {localization: 1}`、`flows: [nav]`；
    - `provides`：`localization.pose/trust/state` ← `sim_truth/pose`、`sim_truth/trust`、`sim_truth/state`，类型照契约；
    - 节点 `sim_truth`，`path: ../../modules/simulation/sim_truth/sim_truth.py`；
    - 输入：`pose: {port: sim.truth, accepts: [pose.map_base/v1]}`（必需，所以只能在仿真里跑，见任务 3）、`tick: dora/timer/millis/50`；
    - 输出：`[pose, trust, state]`。
  - `sim_truth.py`：`class TruthLoc: def on_tick(self, t: float) -> list[tuple[str, dict]]`。
    - 头一拍发 trust 和 state；
    - 以后 trust 每 0.1 s、state 每 0.5 s 一条（容差 1e-6，同 `sim_mission`）；
    - 消息：`{"timestamp": t, "status": 0, "reason": "sim_truth"}` 和 `{"timestamp": t, "state": "TRACKING", "reason": "sim_truth"}`；
    - 收到的 `pose` 原样转发字节。
  - `sim_mission.py`：场景的 `"stand_in_loc"`（默认 true）为 false 时，从不发 `trust` 和 `refine_state`。`mission_idle.json` 加 `"stand_in_loc": false`。

- [ ] **Step 1：** 写失败的测试：

```python
def test_first_tick_sends_trust_and_state()
def test_trust_every_100ms_state_every_500ms()     # 0..1 s 每 0.05 s 一拍：trust 11 条（含头一条），state 3 条
def test_messages_are_the_contract_types()          # 按 types.yaml 的 loc.trust/v1、loc.state/v1 校验
def test_sim_truth_is_sim_only()                    # load_module 后 modules.sim_only(m) 为真
```

- [ ] **Step 2：** `python3 -m pytest -q modules/simulation/sim_truth`
  - **Expected:** FAIL（没有模块）。
- [ ] **Step 3：** 实现，再改 `sim_mission`。
- [ ] **Step 4：** 跑同一条命令，加上 `tools/profile` 全部测试。
  - **Expected:** 全过（新描述能加载，L0 的 `static.modules` 照过）。
- [ ] **Step 5：** 提交 `feat(sim): sim_truth stands in for localization in L2 (as the idle sim_mission did); sim_mission stand_in_loc`。

### Task 6: 按描述装配仿真数据流（`assemble_sim.py`）

**Files:** `tools/profile/profile_lib/assemble_sim.py`（新）、`tools/profile/tests/test_assemble_sim.py`（新）

**Interfaces:**
- **Consumes：**
  - `assemble.plan`、`_expand`、`module_subst`、`planner_for`；
  - `wiring.collect_ports`、`Port`；
  - `modules.load_module`、`sim_only`；
  - 任务 5 的 `sim_truth`。
- **Produces：**
  - `SimAssembly = namedtuple("SimAssembly", "nodes ports localization in_loop")`：
    - `nodes`：节点 dict 的列表，顺序 sim2d → 定位 → 骨干 navcmd、goal_resume → 路径来源 → 跟踪器 → cmd_gate；
    - `localization`：模块名；
    - `in_loop`：真定位在环为 True。
  - `SIM_ABSENT_PORTS = ("chassis.state",)`。
  - `sim_ports(scan=True, odom=True) -> dict[str, Port]`：sim2d 提供的端口：
    - `sensor.lidar2d.scan` → `sim2d/scan_sensor`（`scan.sensor/v1`）；
    - `chassis.odom` → `sim2d/odom`（`odom.wheel/v2`）；
    - `obstacle.scan` → `sim2d/scan`（`scan.base/v1`）；
    - `sim.truth` → `sim2d/map_base`（`pose.map_base/v1`）。
  - `expand_module(layout, robot, m, ports, gen, flow="nav", core=None) -> list[dict]`：`@GEN@` 换成 `gen`（绝对路径）；
    - 把一个模块的节点块按端口表展开；
    - 端口在 `SIM_ABSENT_PORTS` 里的输入不写，别的缺来源报错；
    - `core` 给出时，核心节点的 `../../build/...` 和 `../../modules/...` 路径改成 `<core>/build/...` 和 `<core>/modules/...` 的绝对路径。L1-loc 也用这个函数。
  - `assemble_sim(robot, site, repo, core, gen, pipeline=None) -> SimAssembly`：
    - 用 nav 流程的 `plan()`；
    - 定位模块有 `sim:` 就用它，没有就用 `sim_truth`；
    - 端口表 = 非传感器、非底盘、非障碍物模块的 `collect_ports` ∪ `sim_ports`；
    - sim2d 节点块：`path <core>/build/modules/simulation/sim2d_dora/sim2d_dora_node`，`args <gen>/sim2d.json`，输入 `cmd_vel: cmd_gate/cmd_vel`、`tick: dora/timer/millis/50`，输出 `map_base`、`scan`、`sim_state`，`sim2d.json` 有对应组时再加 `scan_sensor`、`odom`；
    - 定位模块要的传感器槽位不是 `lidar2d`（比如 lio3d 有 `sim:` 写了 `lidar3d`）：报错，写明模块和槽位。

- [ ] **Step 1：** 写失败的测试：

```python
def test_tracer_sim_uses_sim_truth_and_today_s_wiring()
    # tracer_mini：localization == "sim_truth"，in_loop False；astar、pure_pursuit 的 pose 来自 sim_truth/pose，
    # scan 来自 sim2d/scan；cmd_gate 的 status 来自 sim_truth/trust；goal_resume 的 trust、refine_state 来自
    # sim_truth；cmd_gate 和 navcmd 都没有 chassis 输入；节点 id 集合 = {sim2d, sim_truth, navcmd,
    # goal_resume, astar_planner, pure_pursuit, cmd_gate}
def test_a_sim_capable_localization_runs_in_the_loop(tmp_path)
    # make_pkg 的 test_loc 加 sim: {slots: [lidar2d], odom: true}，输入 scan 在 sensor.lidar2d.scan、odom 在
    # chassis.odom：它的 scan 来自 sim2d/scan_sensor、odom 来自 sim2d/odom；in_loop True；sim2d 的 outputs 含两者
def test_ackermann_sim_wires_replan_like_today()         # ref_ackermann：hybrid_astar 的 replan、pure_pursuit 的
    # replan/phase 输出和今天手写的 L2 一样
def test_a_missing_source_other_than_chassis_state_is_an_error(tmp_path)
def test_core_paths_are_absolute_under_core(tmp_path)
```

- [ ] **Step 2：** `python3 -m pytest -q tests/test_assemble_sim.py`
  - **Expected:** FAIL（没有模块）。
- [ ] **Step 3：** 实现。
- [ ] **Step 4：** 同一条命令，加上全部 `tools/profile` 测试。
  - **Expected:** 全过。
- [ ] **Step 5：** 提交 `feat(profile): assemble the simulation dataflow from the descriptions (sim2d stands in for sensors, chassis, obstacles; sim_truth or the module in the loop)`。

### Task 7: L2 用装配出的数据流，加 `S.loc_in_loop`、`S.loc_accuracy`

**Files:** `sim_suite.py`、`tools/conformance/conflib/loc_checks.py`（新：`pose_errors`、`judge_loc_accuracy`）、`tools/conformance/tests/test_sim_suite.py`、`tools/conformance/tests/test_loc_checks.py`（新）

**Interfaces:**
- **Consumes：** 任务 6 的 `assemble_sim`、`SimAssembly`，`navrec`。
- **Produces：**
  - `sim_dataflow(dora_nav, src, gen, work, bridge_bin, nav_port, scenario=MISSION_IDLE, robot=None, site=None, layout=None, api_port=NAV_API_PORT, zenoh=None) -> dict`：
    - `assemble_sim` 的节点；
    - navcmd 的 env 改成 `NAV_COMMAND_PORT`、`NAV_API_PORT`、`NAV_ROBOT_ID`（同今天）；
    - 加 `sim_mission`（输出只剩 `goal`、`arm`、`estop`）、桥、可选的网关；
    - `in_loop` 时再加录制节点 `locrec`：`localization.pose` 和 `sim2d/sim_state` → `<work>/loc_rec.navrec`。
  - 桥的来源改成从端口表取：
    - pose、trust、refine_state ← 三个定位端口；
    - scan ← `obstacle.scan`；
    - 其余（path、goal、goal_status、gate_state、costmap）照今天的 节点/输出。
  - `loc_checks.pose_errors(poses, truth) -> list[tuple[float, float, float]]`：(t, 位置误差 m, 朝向误差 rad)，真值按时间线性插值，超出真值时间范围的不算。
  - `loc_checks.judge_loc_accuracy(errors, xy_m=0.10, yaw_deg=3.0, check_id) -> CheckResult`：p95 判定；没有数据就是 FAIL，原因 `no localization.pose`。
  - 两项检查，只在 `in_loop` 时出（Tracer 的结果集合不变）：
    - `S.loc_in_loop`：S2 的每个目标 SUCCEEDED，而且在环模块的 trust 到过 0；
    - `S.loc_accuracy`：上面的判定。

- [ ] **Step 1：** 动 `sim_suite` 之前，用 `ca3c953` 的代码存两样基准。
  - 今天手写的 `sim_dataflow(...)` 对 tracer_mini 和 ref_ackermann 的输出，存成 `tools/conformance/tests/data/sim_dataflow_ca3c953_<robot>.json`（路径部分换成占位符），第 2 步的测试拿它比。
  - Tracer L2 和 ref_ackermann L2 的结果：

  ```
  python3 tools/conformance/run.py check --robot tracer_mini --site garage_20261121 --level 2 \
    --work $TMPDIR/p2_base_tracer
  ```

  把 `report.json` 的 (id, result) 列表存进执行记录；ref_ackermann 照样存一份。
- [ ] **Step 2：** 写失败的测试：

```python
def test_pose_errors_interpolate_the_truth()          # 真值 (0,0,0)→(1,0,0) 用 1 s；pose 在 0.5 s 时是 (0.55,0,0) -> 0.05 m
def test_accuracy_p95_and_empty_is_fail()             # Review Focus 4：空列表 -> FAIL "no localization.pose"
def test_sim_dataflow_tracer_matches_today_except_sim_truth()
    # 新 sim_dataflow 和 ca3c953 手写的（测试里留一份 JSON 快照）相比：多了 sim_truth；trust/refine_state 的来源从
    # sim_mission 换成 sim_truth；nav_command 叫 navcmd；sim_mission 没有 trust/refine_state 输出；别的一样
def test_bridge_sources_from_the_ports()
```

- [ ] **Step 3：** `python3 -m pytest -q tools/conformance/tests/test_loc_checks.py tools/conformance/tests/test_sim_suite.py`
  - **Expected:** FAIL。
- [ ] **Step 4：** 实现。
- [ ] **Step 5：** 跑同一条命令。
  - **Expected:** PASS。
- [ ] **Step 6：** 重跑第 1 步的两条 L2，和基准比 (id, result)。
  - **Expected:** 一模一样，都没有 `S.loc_*`。
- [ ] **Step 7：** 提交 `feat(conformance): L2 runs the dataflow assembled from the descriptions; S.loc_in_loop and S.loc_accuracy when a module is in the loop`。

### Task 8: 带噪真值的测试定位模块和测试包

**Files:** `tools/conformance/tests/fixtures/loc_noisy_pkg/` 下的：
- `dora_nav_package.yaml`
- `modules/_catalog/test_loc_noisy.yaml`
- `nodes/test_loc_noisy.py`
- `robots/_drivers/test_lidar2d.yaml`
- `nodes/test_lidar2d.py`
- `robots/twod_noisy/{robot.yaml,kit.yaml}`

测试：`tools/conformance/tests/test_loc_noisy.py`

**Interfaces:**
- **Produces：**
  - **包：** `loc-noisy-test`，清单 1.1。
  - **`test_loc_noisy` 的描述：**
    - `role: localization`，`contract {localization: 1}`，`flows [nav, localization]`；
    - `requires.slots [lidar2d]`；
    - 节点 `loc` 的输入：`scan {port: sensor.lidar2d.scan, accepts [scan.sensor/v1]}`、`truth {port: sim.truth, accepts [pose.map_base/v1], optional: true}`、`initialpose {port: task.initialpose, accepts [initialpose/v1], flows [nav, localization]}`；
    - 输出 `[pose, trust, state]`；
    - `sim: {slots: [lidar2d]}`、`replay: {dataset: datasets/garage_tour.navrec}`。
  - **`class NoisyTruthLoc(sigma_xy=0.02, sigma_yaw_deg=0.5, converge_s=1.0, scan_timeout_s=0.5, seed=1)`：**
    - 方法：`on_scan(t)`、`on_truth(t, pose_json)`、`on_initialpose(t)`、`on_tick(t) -> list[tuple[str, dict]]`；
    - 状态：WAIT_DATA →（第一条扫描）RELOCALIZING →（0.5 s 后）CONVERGING →（`converge_s` 后）TRACKING；
    - initialpose 让它回到 RELOCALIZING；
    - 每条扫描后，有真值就发 pose（真值 + 高斯噪声），同时发 trust 和 state；trust 只在 TRACKING、而且扫描新鲜（≤ `scan_timeout_s`）时为 0；state 变化时立即发；
    - 扫描停了就什么都不发。
  - **`test_lidar2d`：** 新格式驱动，`kind: lidar2d`，提供 `scan`（`scan.sensor/v1`）。节点 `test_lidar2d.py` 只打印 "stand-in: no hardware" 就退出 0（L2 里 sim2d 顶替它，从不运行）。
  - **`twod_noisy`：**
    - 以树内 `tracer_mini` 为底（底盘、3D 雷达、内置 IMU 照旧，L1 用 Tracer 的替身）；
    - `sensors` 加 `front2d: {driver: test_lidar2d, mount: {xyz: [0.08, 0, 0.20], rpy: [0, 0, 3.141592653589793]}}`；
    - `pipeline.localization: test_loc_noisy`；
    - 场地用树内 `garage_20261121`。

- [ ] **Step 1：** 写失败的测试：

```python
def test_states_in_order_and_trust_only_when_tracking()
def test_initialpose_goes_back_to_relocalizing_within_one_scan()
def test_silent_when_scans_stop()                      # 扫描停 1 s：on_tick 什么都不返回
def test_pose_noise_is_seeded_and_bounded()            # 1000 条，σ 0.02：p99 < 0.08 m
def test_fixture_package_renders(tmp_path)             # render.py --robot twod_noisy --site garage_20261121
    # --package <fixture> --workspace <tmp>：退出 0；L0 static 全 PASS（run.py check --level 0）
```

- [ ] **Step 2：** `python3 -m pytest -q tools/conformance/tests/test_loc_noisy.py`
  - **Expected:** FAIL。
- [ ] **Step 3：** 实现。
- [ ] **Step 4：** 跑同一条命令。
  - **Expected:** PASS。
- [ ] **Step 5：** 提交 `test(conformance): a noisy-truth localization module and a fixture package for L1-loc and L2 in the loop`。

### Task 9: L1-loc（回放）和数据集生成

**Files:**
- `tools/conformance/nodes/sim_tour.py`（新）
- `tools/conformance/nodes/loc_driver.py`（新）
- `tools/conformance/make_dataset.py`（新）
- `tools/conformance/conflib/loc_checks.py`（加 `judge_loc`）
- `tools/conformance/conflib/loc_suite.py`（新）
- `tools/conformance/run.py`
- 测试：`tools/conformance/tests/test_sim_tour.py`、`test_loc_checks.py`、`test_loc_suite_dora.py`

**Interfaces:**
- **Consumes：** 任务 6 的 `expand_module`；任务 8 的测试包；`navrec`、`recorder.py`、`replay.py`。
- **Produces：**
  - `sim_tour.tour_cmd(pose: tuple, waypoints: list, i: int, v=0.2, w_max=0.6, reach_m=0.15) -> tuple[float, float, int]`：
    - 转向下一个路点（朝向误差 > 0.5 rad 时原地转）；
    - 到了就 i+1，走完返回 (0, 0, len)。
    - 节点：输入 `tick`、`sim_state`；输出 `cmd_vel`；env `SIM_TOUR_WAYPOINTS`（JSON）。
  - `make_dataset.py --robot R --site S [--package P ...] --workspace W --out FILE [--waypoints "x,y;x,y"] [--seconds N]`：
    - 渲染 sim2d.json（按定位模块的 `sim:`），起 `p2-dataset`：sim2d + sim_tour + 录制节点；
    - 录制的端口：`scan` ← `sim2d/scan_sensor`，`odom` ← `sim2d/odom`（配了才有），`truth` ← `sim2d/map_base`，`NAVREC_TYPES` 写上类型；
    - 路点默认：场地的 `test_goals`，再回 `start_pose`；
    - 走完或到 `--seconds` 就停。
  - `loc_driver`：
    - env `LOC_DRIVER_PLAN`：JSON `[{"t": s, "pose": [x, y, yaw]} ...]`；
    - 输入 `tick`；输出 `initialpose`（`initialpose/v1`，`source: "l1loc"`）。
  - `loc_checks.judge_loc(recs, truth, plan, last_scan_t, limits) -> list[CheckResult]`：检查 id 是 `loc.pose_rate`、`loc.trust_rate`、`loc.state_rate`、`loc.formats`、`loc.converges`、`loc.accuracy`、`loc.initialpose`、`loc.lost`。
    - 频率只在 [第一条扫描, 最后一条扫描] 里算；
    - `loc.converges` 从第一次 initialpose 起 ≤ 10 s 内 trust 0 且 TRACKING；
    - `loc.initialpose` 是第二次 initialpose 之后 ≤ 5 s 内 RELOCALIZING 或 CONVERGING；
    - `loc.lost`：最后一条扫描 + 1 s 之后不再有 trust 0，或者 ≥ 0.5 s 什么都没发；
    - `loc.accuracy` 只算 TRACKING 期间。
  - `loc_suite.run_loc(repo, robot, site, work, layout) -> list[CheckResult]`：
    - 定位模块没有 `replay:` 就返回 `[]`；
    - 找数据集：先找包根下的相对路径，再找 `$NAV_DATASETS`；
    - 校验数据集：文件在、是 navrec v1、有 `scan`、类型对，否则 EnvError（Review Focus 3）。有 `truth` 才判 `loc.accuracy`，没有就 SKIP，写明原因。
    - 起 `conf-<robot_id>-l1loc`：`replay` + 被测模块（`expand_module`，端口表：`sensor.lidar2d.scan` ← `replay/scan`、`chassis.odom` ← `replay/odom`、`sim.truth` ← `replay/truth`、`task.initialpose` ← `loc_driver/initialpose`）+ `loc_driver`（第一条真值时刻 + 0.5 s 发一次，数据集中点再发一次真值附近的位姿）+ 录制节点（模块的三个输出）；
    - 等 replay 的 `done` 再加 3 s，停，判定。
  - `run.py`：`GROUPS[1] = run_level1`，`run_level1` 的结果 = `run_chassis(...)` + `run_loc(...)`。

- [ ] **Step 1：** 写失败的测试：

```python
# test_sim_tour.py
def test_turns_in_place_then_drives_and_advances()
def test_stops_after_the_last_waypoint()
# test_loc_checks.py（合成的记录，每项一个 PASS、一个 FAIL）
def test_rates_pass_at_10hz_and_fail_with_a_0_4s_gap()
def test_formats_fail_on_a_bad_message()
def test_converges_within_10s_and_fails_after()
def test_initialpose_needs_relocalizing_or_converging_within_5s()
def test_lost_trust_0_after_the_scans_stop_is_fail_silence_is_pass()
def test_accuracy_only_while_tracking()
# test_loc_suite_dora.py（要 dora 协调器，没有就 skip，照 test_recorder_replay）
def test_l1loc_on_the_noisy_module_passes(tmp_path)    # make_dataset（20 s）+ run_loc：8 项全 PASS；扫描 stamp 和
    # 录制的接收时间相差 < 0.5 s（Review Focus 5）
def test_l1loc_bad_dataset_is_an_env_error(tmp_path)    # 缺 scan 端口的录制 -> EnvError，写明端口
```

- [ ] **Step 2：** `python3 -m pytest -q tools/conformance/tests/test_sim_tour.py tools/conformance/tests/test_loc_checks.py tools/conformance/tests/test_loc_suite_dora.py`
  - **Expected:** FAIL。
- [ ] **Step 3：** 实现。
- [ ] **Step 4：** 跑同一条命令。
  - **Expected:** PASS（dora 测试真的跑了，不是 skip）。
- [ ] **Step 5：** 提交 `feat(conformance): L1-loc replay suite (loc.*), make_dataset with sim_tour, level 1 = chassis + L1-loc`。

### Task 10: 验收和文档

**Files:**
- `docs/LOCALIZATION_CONTRACT.md`：L1-loc 怎么跑，`replay:`、数据集、限度；
- `docs/NAV_MODULES.md`：`sim:`、`sim.*` 端口、`sim_truth`、仿真装配；
- `docs/SENSOR_CONTRACT.md`：sim2d 的 `scan_sensor` 和 `odom`；
- `tools/conformance/README.md`：level 1 的 L1-loc、L2 的两项新检查、`make_dataset.py`；
- 本计划的执行记录。

- [ ] **Step 1：** 整体复验，每条的输出放进 `$TMPDIR/validate_p2/`：
  1. 编译 rc 0，ctest 全过；
  2. `tools/profile`、`tools/conformance`（含 dora 测试）、`apps/common` 的 pytest 全过；
  3. `render_matrix.py compare`：same；
  4. `core_boundary.py names`：0 FAIL；
  5. `cartographer` 搜索为空。
- [ ] **Step 2：** 实际跑：
  1. 测试包：

     ```
     python3 tools/conformance/make_dataset.py --robot twod_noisy --site garage_20261121 \
       --package tools/conformance/tests/fixtures/loc_noisy_pkg --workspace $TMPDIR/ws_noisy \
       --out $TMPDIR/datasets/garage_tour.navrec
     NAV_DATASETS=$TMPDIR/datasets python3 tools/conformance/run.py check --robot twod_noisy \
       --site garage_20261121 --level 2 --package tools/conformance/tests/fixtures/loc_noisy_pkg \
       --workspace $TMPDIR/ws_noisy
     ```

     **Expected:** L0 全 PASS；L1 的底盘检查和 8 项 `loc.*` PASS；L2 原有检查加 `S.loc_in_loop`、`S.loc_accuracy` PASS；level L2。
  2. Tracer L2、ref_ackermann L2：(id, result) 和任务 7 第 1 步的基准一样。
  3. selftest：25/25。
  4. Tracer 包（`tracer-mini-dora-node` master）`agilex_tracer_mini` L2：PASS。
- [ ] **Step 3：** 写文档。`tools/profile/tests/test_contract_docs.py` 照过（如果文档里新提到检查 id，就加进它的清单）。
- [ ] **Step 4：** 提交 `docs(P2): L1-loc, the sim assembly, sim_truth; execution record`。
- [ ] **Step 5：** 整个分支交给一个新的审阅者（executing-plans 的最后一步），按审阅结果做一轮修复。推送和 PR 等用户点头。

## P2 之后

**P3 收尾：Cartographer 在环和 2D Tracer 的 L2**（这些都在 Tracer 包、Cartographer 包里，核心不改）：
- 用 `make_dataset.py` 的 `sim_tour` 在仿真车库里跑建图流程，产出场地 `sim_garage_carto` 的地图包（12.3 节）；
- carto2d 加 `replay:`；
- `agilex_tracer_mini_2d` 跑 L0–L2，定位真的在环。

## 执行记录

2026-12-02，Orin，原生执行（executing-plans），分支 `feature/nav-modules-p2`，从 `ca3c953` 开。账本在 `.superpowers/sdd/2026-12-02-nav-modules-p2/progress.md`（不进仓库），每一条决定都在那里。

| 任务 | 提交 | 测试 |
|---|---|---|
| 1 sim2d 的 `scan_sensor` | `156715d` | sim2d gtest 35 |
| 2 sim2d 的 `odom`，节点发两个新输出 | `66a68cd` | sim2d gtest 40；节点冒烟：`scan_sensor` 10.00 Hz，`stamp` 比接收早 0.10–0.11 s；`odom` 20.03 Hz，带 `stamp_mono` |
| 3 `sim.*` 端口，只能在仿真里跑的模块 | `60c48b3` | tools/profile 954 |
| 4 渲染器给 sim2d 配扫描和里程计 | `41b1b2a` | tools/profile 962，渲染矩阵 same |
| 5 `sim_truth`，`sim_mission` 的 `stand_in_loc` | `6559ef3` | tools/conformance 1118 |
| 6 `assemble_sim` | `82fd601` | tools/profile 968 |
| 7 L2 用装配出的数据流，`S.loc_*` | `8084ada` | sim_suite、loc_checks、scenario 142；Tracer L2、ref_ackermann L2 和基准逐项相同 |
| 8 带噪真值的测试模块和测试包 | `1aa55fe` | 5（含测试包的 L0 全过） |
| 9 L1-loc 和 `make_dataset` | `21fbed2` | tools/conformance 1145（含真跑 dora 的 L1-loc） |
| 10 验收和文档 | 本提交 | 见下 |

**和计划不一样的地方：**
- **接口版本：** `modules.sim2d` 的两组调参（`scan_sensor`、`odom`）是档案的新可选字段。指纹测试抓到了这一点，所以 `robot_profile` 1.1 → 1.2（小版本），改了 `contracts/versions.yaml`、`CHANGELOG.md`、`README.md`、`ROBOT_PROFILE.md`。计划只想到了 `module_description` 不变。
- **场景套件不动：** 场景套件照旧用手写的 `sim_dataflow` 和 `mission_idle.json`，它的事件还在伪造 trust。L2 改用新的 `l2_dataflow` 和 `templates/mission_l2.json`（`stand_in_loc: false`）。
- **L2 的 `navcmd`：** 带上它描述里的重启策略（`on-failure`，0.5 s，最多 5 s）。这是和今天手写的 L2 相比唯一的差别，名字的改动不算。
- **测试包：** 多了障碍物和建图器两个替身模块，`twod_noisy` 没有 3D 雷达。原因是 `cloud_to_scan` 要 lio3d 的 `cloud.body`，默认的建图器要 3D 雷达，不这样就渲染不出来。
- **小改动：**
  - gtest 目标叫 `test_sim2d_dora`；
  - 带噪真值节点的文件叫 `nodes/noisy_truth_loc.py`；
  - 数据集的数据流叫 `conf-<robot_id>-dataset`（`dora_util` 只启动 `conf-` 开头的数据流）；
  - `judge_loc` 收 `scans=(first, last)`；
  - `$NAV_DATASETS` 下按文件名找数据集。

**整体复验（任务 10，Orin，`vcan0` 是重启后重建的）：**
- 编译 rc 0，ctest 541/541（531 加 sim2d 的 10 个）；
- pytest：tools/profile 968 passed、3 skipped；tools/conformance 1145 passed、2 skipped；apps/common 加 sim_truth 121 passed；
- `render_matrix compare`：树内、两个包都对 `90c80de` same；
- `core_boundary.py names` 0 FAIL；`cartographer` 搜索为空。

**实际跑：**

| 运行 | 结果 |
|---|---|
| `make_dataset` | 测试包的 `twod_noisy`，3 个路点，15 s 走完 |
| `twod_noisy` L0–L2 | 79 PASS，level L2 |
| L1-loc（8 项全 PASS） | pose、trust、state 都是 10.02 Hz，最大间隔 0.104 s；精度 p95 0.053 m、2.20°；收敛 1.13 s；新初始位姿后 0.10 s 进入 RELOCALIZING；扫描停后没有 trust 0 |
| L2 在环 | `S.loc_in_loop` PASS：2 个目标 SUCCEEDED；`S.loc_accuracy` PASS：p95 0.049 m、2.07°，905 个位姿 |
| Tracer L2 | 70 PASS，检查编号、顺序、结果都和 `ca3c953` 的基准相同。基准里的 `static.golden` FAIL 只因为它在只读克隆里跑：golden 测试拷贝的文件带着只读权限，写不了 |
| ref_ackermann L2 | 72 PASS，和基准相同 |
| Tracer 包（`tracer-mini-dora-node` master）`agilex_tracer_mini` L2 | 69 PASS |
| selftest | 25/25 |
