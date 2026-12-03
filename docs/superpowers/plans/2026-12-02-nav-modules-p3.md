# 导航模块化 P3 收尾：Cartographer 在仿真里建图、回放、在环 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `agilex_tracer_mini_2d` 在仿真里 L0–L2 通过，定位（carto2d）真的在环；L1-loc 用仿真录的数据回放 carto2d，含连续三次初始位姿（一次近、一次远）后重新收敛。

**Architecture:**
- **仿真建图（核心，通用）：** 新工具 `tools/conformance/make_sim_map.py` 跑档案的建图模块（描述要有 `sim:`）：sim2d 当传感器，`sim_tour` 开一圈，停数据流时建图模块保存地图包，工具再按 `bundles.resolve_bundle` 检查新版本。核心里不出现 `cartographer`。
- **L2 在环：** 2D Tracer 的 L2 改在新场地 `sim_garage_carto`（Tracer 包）：世界和规划器用 `garage_20261121` 栅格，`carto2d_map` 是仿真里建的图。模块在环时 L2 先像人一样 `nav_ctl initialpose` 发起点位姿。
- **L1-loc 加重定位：** 三次初始位姿（真值、真值加近偏移、真值加远偏移），新检查 `loc.reconverges`。
- **sim2d 扫描加丢点**（规格第 15 节的风险），档案给 2D Tracer 配 A2M8 量级的噪声。

**Tech Stack:** C++17（sim2d，gtest），Python 3.10，PyYAML，pytest；dora-rs 1.1.0；Cartographer 877157a（包里）。

**Spec:** `docs/superpowers/specs/2026-11-29-nav-modules-design.md`（批准）：第 14 节 P3 那一行（"仿真建图，然后 L1-loc 和 L2 在环"；验收"`agilex_tracer_mini_2d` 在仿真里 L0–L2 通过，定位真的在环；核心里搜不到 cartographer"），以及 11.2、11.3、12.1（重定位验收、地图包、坐标系对齐）、12.3（仿真）、15（仿真扫描太理想）。P1a、P1b、P2 计划的决定继续有效。P3 的其余各项（编译、两个模式、pbstream 导栅格、rplidar 驱动、2D 变体）已经在包里做完并上过车。

## Global Constraints

- **三个仓库，三个工作区：**
  - 核心：`~/nvme/dora-lab/tmp/DORA_NAV-r4docs`，分支 `feature/nav-modules-p3`，从 `origin/feature/hunter-se` 的 `4646197`（P2 合并）开。自己的 `build/`（全量）和 `build_t/`（快速），编译选项同 P2。
  - Cartographer 包：新 worktree `~/nvme/dora-lab/tracer_node/dora-nav-cartographer-p3`，分支 `feature/sim-loop`，从 `main` 的 `dbbb521` 开。`build` 是指向部署检出 `../dora-nav-cartographer/build` 的符号链接（只读着用）；要改 C++ 时才删掉链接、`tools/build.sh` 自己编（先记 Ruling）。
  - Tracer 包：新 worktree `~/nvme/dora-lab/tracer_node/tracer-mini-dora-node-p3`，分支 `feature/sim-garage-carto`，从 `master` 的 `683f549` 开。
  - `dora-nav-lidar2d` 不改，用部署检出（只读）。
  - **部署在用的东西一个字都不碰：** `clean/DORA_NAV_*`、`tracer_node/{tracer-mini-dora-node,dora-nav-lidar2d,dora-nav-cartographer}` 的检出（不 pull、不改、不在里面写文件）、`~/.config/dora-nav`、dora-nav 单元。
- **合并顺序：** 核心 PR 先合。两个包的 PR 要求新接口（Tracer 包 `robot_profile >=1.3`，carto 包 `module_description >=1.1`），Orin 的开机单元还指着 `ca3c953`（1.1/1.0），所以包的 PR 等用户同意把单元切到含 P3 的核心以后再合。推送、开 PR、合并都要用户点头。
- **生成物不进仓库：** 仿真地图写到 `/home/nvidia/nvme/tracer_slam/maps/sim_garage_carto`（和别的车库地图放一起），数据集写到 `NAV_DATASETS=/home/nvidia/nvme/tracer_slam/datasets`。
- **接口版本：** `robot_profile` 1.2 → 1.3（小：`modules.sim2d.scan_sensor.dropout`）。`module_description` 不动（1.1）。照 contracts/README 的规则改 versions.yaml、CHANGELOG、README、ROBOT_PROFILE.md、`test_versions` 的 PLAN；测试里"比核心新"的替身随之后移。
- **定位契约（6.2 节，原样）：** pose、trust ≥ 5 Hz，间隔 ≤ 0.3 s；state ≥ 1 Hz，间隔 ≤ 1.0 s；收到 initialpose 后 ≤ 5 s 进入 RELOCALIZING 或 CONVERGING；传感器停了 1 s 内 trust 2 或 0.5 s 不发。精度默认 p95 ≤ 0.10 m、3°，收敛 ≤ 10 s（`loc_checks.LIMITS`）。
- **不变的东西：** 渲染矩阵 tree/packages same；`tracer_mini` L2 70、`ref_ackermann` L2 72、Tracer 包（3D）L2 69、selftest 25/25 照过；`twod_noisy` L0–L2 全 PASS（L1-loc 多一项）。
- **命名和边界：** 没有 ROS；`core_boundary.py names` 0 FAIL；核心代码和文档里没有 `cartographer`（`grep -rli cartographer` 只许出现在 `docs/superpowers/`、`tests/data/` 等 P1b 已列的例外里，命令同 P2 验收）。
- **测试：** 只用仿真和 vcan0；数据流名字 `conf-*`；不停 `tracer2d-nav`，不执行 `dora destroy`、`down`、`up`；不打开串口和 CAN 设备。
- **Git：** 只 `git add` 明确的路径；身份照 P2（作者 `bobd988`，邮箱 `4655609+bobdingAI@users.noreply.github.com`，`-c user.name -c user.email`），说明最后一行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。开工前和每个任务提交前 `git fetch origin`：`feature/hunter-se` 动了就停下来报告。
- **环境：** `source ~/dora-lab/env.sh; export PATH=/home/nvidia/dora-lab/.venv/bin:$PATH PYTHONDONTWRITEBYTECODE=1 TMPDIR=/home/nvidia/nvme/dora-lab/tmp`；N2 要 `PYTHONPATH=/home/nvidia/nvme/dora-lab/pydeps/zenoh`。

## 我替用户做的决定（交计划时列给用户）

1. **2D Tracer 的 L2 不在 `tracer_garage_carto` 上跑，换新场地 `sim_garage_carto`。** 2026-12-02 的探测（核心 4646197，三个部署检出）：carto2d 已经在环（P2 以后它的 `sim:` 就生效），但 trust 整场是 2（`no_constraint_to_map`），车没动，S2.goal.P、S.loc_in_loop、S.loc_accuracy、S1.streams 四项 FAIL。原因：sim2d 按 3D 图切出的世界栅格合成扫描，carto2d 匹配的是实车 A2M8 建的图，两者对不上。
   - `sim_garage_carto`：`grid_yaml` 同 `tracer_garage_carto`（世界栅格，规划器和 sim2d 都用），`carto2d_map` 是仿真里建的图。规格 12.3 写"规划器用 carto 导出的栅格"，这里改成和实车场地一样"场地栅格优先"，仿真和实车配置一致。
   - 错了的代价：L2 不检查"规划器用 carto 栅格"这种配置（实车也没用）。
2. **仿真地图和数据集现生成，不进仓库**（地图包约 2 MB，世界栅格本来就在本机目录）。Tracer 包里一个脚本 `tools/sim_garage_carto.sh` 生成两者。别的机器要先跑这个脚本。
3. **模块在环时，L2 先发起点位姿：** `nav_ctl initialpose <start_pose>`，再等 `nav_ctl status` 里 localization 的 trust 变 0（最多 30 s），然后才 arm 和发目标。理由：carto2d 不收初始位姿时从地图最后一个节点起步（包 README"定位启动"），这只在建图恰好收尾在起点时才对；人开机以后也是这么给位姿的。`sim_truth` 的 L2（Tracer、ref）没有这一步，结果不变。
4. **L1-loc 的重定位（12.1 节验收"连续至少三次初始位姿，一次近、一次远（绑架），每次重新收敛到真值的误差限度以内"）：** 回放里车不能被搬走，所以"远"表示给的初始位姿离真值远，模块要自己找回真值。
   - 三次：数据开始 0.5 s 发真值；1/3 处发真值加近偏移 `(+0.15 m, −0.15 m, +5°)`；2/3 处发真值加远偏移 `(+0.7 m, +0.7 m, −15°)`（场地坐标系里直接加）。近偏移约等于 carto 引擎测试里的 0.2 m / 5°；远偏移在 Cartographer 约束搜索窗（7 m、30°）以内。
   - 新检查 `loc.reconverges`：后两次各自在 10 s 内重新 trust 0、TRACKING，而且位姿误差在精度限度内；从模块对这次初始位姿的第一个 RELOCALIZING/CONVERGING 算起（模块还没反应时的 TRACKING 不算）。`loc.initialpose` 改成对后两次都检查。`loc.*` 由 8 项变 9 项。
   - 错了的代价：远偏移对某个将来的模块太难。限度在 `LIMITS` 里，改一处。
5. **sim2d 扫描加丢点 `dropout`**（每条射线以这个概率变成无回波，种子同噪声）。默认 0，仿真照旧理想。2D Tracer 的档案配 `scan_sensor: {noise_sigma: 0.01, dropout: 0.02}`、`odom: {sigma_v: 0.01, sigma_w: 0.01}`。`robot_profile` 因此到 1.3。
6. **仿真建图工具是通用的：** 选档案 mapping 流程的建图模块，它的描述必须有 `sim:`。场地参数 `--site` 只当世界用（栅格、起点位姿），不解析它的地图资源。起点就是建图原点：`--map-origin` 取场地的 `start_pose`，所以地图包的 T 把 carto 坐标系放到场地坐标系里。`sim_tour` 的最后一段转回起点朝向，地图最后一个节点就在起点。停数据流的宽限 180 s（规格 12.1 第 5 步：最终优化要时间）。
7. **车库一圈的路点**（2026-12-02 从栅格算的余量都 ≥ 0.6 m）：`(1.0, −0.3) → (3.0, −0.3) → (3.1, 1.45) → (0.5, 1.45) → (0.0, 0.5) → (−0.06, 0.015)`，最后朝向 4.4°。写在 Tracer 包的脚本里，核心不认路点文件。
8. **数据集名字带机器人和场地：** carto2d 的 `replay: {dataset: datasets/tracer_mini_2d_sim_garage.navrec}`，经 `$NAV_DATASETS` 找到。一个模块只能写一个数据集（11.2 节的格式），所以名字说清楚它属于哪台车、哪个场地。
9. **吸收 P2 留下的小问题 7、8、9、13、17：**
   - 7：`S.loc_in_loop` 先看有没有收到位姿；
   - 8：`docs/ROBOT_KIT.md` 列出 `loc.*`、`S.loc_*`；
   - 9：`sim_tour` 撞墙时工具报 EnvError；
   - 13：level 1 先查数据集在不在，再跑底盘套件；
   - 17：丢点。

   其余（10、11、12、14、15、16、18、19、20）继续留着。
10. **2D Tracer 的 `kit.yaml` 改成 `claims: 2`**（L0–L2 在 `sim_garage_carto` 上过了以后）。实车 L4 正式认领（`claims: 4`）是 P4，要用户在车边点头，不在这次。

## Review Focus

1. **建图模块没存图**（停止宽限到了被杀，或者存失败）：`make_sim_map` 不能拿旧的 `current` 当成功。比较停前停后 `current` 的指向，没有新版本就 EnvError，写明地图目录。测试在任务 3（测试包的建图替身设成不存）。
2. **一圈撞了墙：** 地图和数据集都不能报成功。工具报 EnvError，写明碰撞次数和最小余量。测试在任务 2。
3. **在环模块一直不可信：** 发起点位姿以后的等待有上限（30 s），L2 照样跑完。`S.loc_in_loop` FAIL 的原因写"起点位姿之后 30 s 内 trust 没有变 0"，不是"目标没到"。测试在任务 5（假的 `nav_ctl`，假时钟）。
4. **远偏移以后模块找不回来：** `loc.reconverges` FAIL，写明哪一次（近或远）、在第几秒。其余 `loc.*` 照样算出来。测试在任务 4。
5. **`dropout` 越界**（负数、≥ 1、不是数）：渲染时 ProfileError（写明 `modules.sim2d.scan_sensor.dropout`），sim2d 加载时也报错。不能出一个全是无回波的扫描。测试在任务 1。

---

## 文件结构

| 文件 | 职责 |
|---|---|
| `modules/simulation/sim2d_dora/src/sim2d.{h,cpp}`、`test/test_sim2d.cpp` | `ScanSensorConfig::dropout`，读取和检查，`scanSensor` 丢点 |
| `modules/simulation/sim2d_dora/config/sim2d_default.json` | `scan_sensor_default.dropout = 0.0` |
| `tools/profile/profile_lib/schema.py` | `modules.sim2d.scan_sensor.dropout`（`_probability`） |
| `contracts/*`、`docs/ROBOT_PROFILE.md`、`docs/SENSOR_CONTRACT.md` | `robot_profile` 1.3 |
| `tools/conformance/nodes/sim_tour.py` | 收尾朝向；报告碰撞和最小余量 |
| `tools/conformance/conflib/tour.py`（新） | `tour_node`、`read_tour_log`、`check_tour`：make_dataset 和 make_sim_map 共用 |
| `tools/conformance/make_dataset.py` | 用 `tour.py`；撞墙 EnvError |
| `tools/profile/profile_lib/assemble.py` | `sim2d_config`：只按一个模块和一个世界场地出 sim2d.json，不解析地图资源 |
| `tools/profile/profile_lib/assemble_sim.py` | `assemble_sim_mapping` |
| `tools/conformance/make_sim_map.py`（新） | 仿真建图 |
| `tools/conformance/tests/fixtures/loc_noisy_pkg/` | `test_mapper2d` 变成真节点：停止时写测试地图包 `test_map2d`（可以设成不写） |
| `tools/conformance/conflib/loc_checks.py`、`loc_suite.py` | 三次初始位姿；`loc.reconverges`；`loc.initialpose` 查每一次 |
| `tools/conformance/run.py` | level 1 先查数据集 |
| `tools/conformance/conflib/sim_suite.py` | 在环时先发起点位姿、等 trust；`S.loc_in_loop` 的原因顺序 |
| 文档 | `docs/LOCALIZATION_CONTRACT.md`、`docs/NAV_MODULES.md`、`docs/ROBOT_KIT.md`、`tools/conformance/README.md`、本计划的执行记录 |
| Cartographer 包 | `dora_nav_package.yaml`（`module_description >=1.1`，verified），`modules/_catalog/carto2d.yaml`（`replay:`），`README.md`，`.gitignore` |
| Tracer 包 | `sites/sim_garage_carto/site.yaml`（新），`tools/sim_garage_carto.sh`（新），`robots/agilex_tracer_mini_2d/robot.yaml`（`modules.sim2d`），`kit.yaml`（claims 2），`dora_nav_package.yaml`（`robot_profile >=1.3`，verified），`README.md` |

---

### Task 1: sim2d 扫描丢点，`robot_profile` 1.3

**Files:** `sim2d.h`、`sim2d.cpp`、`test/test_sim2d.cpp`、`config/sim2d_default.json`、`tools/profile/profile_lib/schema.py`、`tools/profile/tests/test_sensors_pipeline.py`、版本文件

**Interfaces:**
- Produces：`ScanSensorConfig` 加 `double dropout = 0.0;`。JSON `scan_sensor` 组多一个键 `dropout`，要求 `0 <= dropout < 1`，否则加载错误 `"<path>: scan_sensor: needs ... 0 <= dropout < 1"`。
- `scanSensor`：某条射线本来有回波时，以概率 `dropout` 写 +inf。用 `sensor_rng_`，先抽噪声再抽丢点，所以 `dropout = 0` 时扫描和今天逐位一样。
- 档案：`modules.sim2d.scan_sensor.dropout`，`Field(_probability, default=_MISSING)`（`schema._probability` 已有，就是 `0 <= p < 1`）。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(Sim2DScanSensor, DropoutBlanksAboutThatFractionOfTheHits) {
  auto cfg = sensorCfg(); cfg.scan_sensor.dropout = 0.25;
  Sim2D s(cfg, twoWalls()); s.step(0.0);
  Sim2D ideal(sensorCfg(), twoWalls()); ideal.step(0.0);
  const auto a = s.scanSensor(1.0, 0.1), b = ideal.scanSensor(1.0, 0.1);
  int hits = 0, blanked = 0;
  for (size_t i = 0; i < b.ranges.size(); ++i) if (std::isfinite(b.ranges[i])) { ++hits; blanked += std::isinf(a.ranges[i]); }
  ASSERT_GT(hits, 100);
  EXPECT_NEAR(double(blanked) / hits, 0.25, 0.07);
}
TEST(Sim2DScanSensor, NoDropoutIsTheIdealScanBitForBit) { /* dropout 0 vs a config without the key: ranges identical */ }
TEST(Sim2DConfig, DropoutOfOneIsALoadError) { /* "dropout": 1.0 -> load fails, error names scan_sensor and dropout */ }
```

pytest（`test_sensors_pipeline.py`，用 P2 的 `make_pkg` 和 `TEST_LOC`）：

```python
def test_scan_sensor_dropout_reaches_sim2d_json(tmp_path): ...   # modules.sim2d.scan_sensor.dropout: 0.05 -> gen sim2d.json scan_sensor.dropout == 0.05
@pytest.mark.parametrize("bad", [-0.1, 1.0, "x", True])
def test_scan_sensor_dropout_out_of_range_is_refused(tmp_path, bad): ...   # ProfileError, "modules.sim2d.scan_sensor.dropout" in message
```

- [ ] **Step 2: 跑，确认失败**

Run: `cmake --build build_t -j4 --target test_sim2d_dora && build_t/modules/simulation/sim2d_dora/test_sim2d_dora --gtest_filter='*Dropout*'`；`cd tools/profile && python3 -m pytest -q -p no:cacheprovider tests/test_sensors_pipeline.py -k dropout`
Expected: 编译失败（没有 `dropout` 成员）；pytest FAIL（未知键被拒，或者没写进 gen）。

- [ ] **Step 3: 实现**；`sim2d_default.json` 的 `scan_sensor_default` 加 `"dropout": 0.0`；`sim2d.h` 的注释和 `docs/SENSOR_CONTRACT.md` 的 sim2d 那段写上丢点。

- [ ] **Step 4: 跑，确认通过；再跑指纹测试**

Run: 同 Step 2；`python3 -m pytest -q -p no:cacheprovider tests/test_versions.py -k fingerprints_match`
Expected: 新测试 PASS；指纹测试 FAIL，要求升 `robot_profile`。

- [ ] **Step 5: 升 `robot_profile` 1.3**：versions.yaml（版本、指纹、注释"1.3: modules.sim2d.scan_sensor.dropout"）、CHANGELOG（新的一节：小改动；对包的影响：用 `dropout` 的档案要写 `robot_profile: ">=1.3,<2"`）、contracts/README 表格、`docs/ROBOT_PROFILE.md` 的版本行和 sim2d 一节、`test_versions.py` 的 PLAN；`test_package_manifest.py`、`test_scenario_suite.py` 里"比核心新"的 1.3 替身改成 1.4。

- [ ] **Step 6: 跑 `tools/profile` 全部和 sim2d 的 gtest**
Expected: 全过。

- [ ] **Step 7: 提交** `feat(sim2d): scan dropout (modules.sim2d.scan_sensor.dropout; robot_profile 1.3)`

### Task 2: `sim_tour` 收尾朝向和碰撞；共用的 `conflib/tour.py`

**Files:** `tools/conformance/nodes/sim_tour.py`、`tools/conformance/conflib/tour.py`（新）、`tools/conformance/make_dataset.py`、`tools/conformance/tests/test_sim_tour.py`（P2 的，`tour_cmd` 和 make_dataset 的测试都在这里）

**Interfaces:**
- `sim_tour.tour_cmd(pose, waypoints, i, v=0.2, w_max=0.6, reach_m=0.15, final_yaw=None) -> (v, w, i)`：
  - 路点都到了以后，`final_yaw` 不是 None 时原地转（`v = 0`，`w = clamp(GAIN·err, ±w_max)`），直到 `|err| ≤ FINAL_YAW_TOL = math.radians(2)`；
  - 然后 `(0, 0, len(waypoints) + 1)`，表示完成；没有 `final_yaw` 时照旧 `len(waypoints)` 就是完成。
- `sim_tour` 节点：env `SIM_TOUR_FINAL_YAW_DEG`（可选）；记下 `sim_state` 里 `collisions` 的最大值和 `min_clearance` 的最小值；完成时打印一行 `sim_tour: done, collisions <n>, min_clearance <m> m`。
- `conflib/tour.py`：
  - `tour_node(waypoints, final_yaw_deg=None) -> dict`：`sim_tour` 的节点定义（id `sim_tour`，输入 `tick`、`sim_state: sim2d/sim_state`，输出 `cmd_vel`）。
  - `read_tour_log(text) -> (done: bool, collisions: int | None, min_clearance: float | None)`。
  - `check_tour(done, collisions, min_clearance, what) -> None`：`collisions` 大于 0 时 EnvError `"<what>: the tour hit the world <n> time(s) (min clearance <m> m); choose waypoints with more clearance"`。
  - `wait_tour(log_path, seconds, poll_s=1.0, clock, sleep) -> (done, collisions, min_clearance)`。
- `make_dataset.py` 改用它们：撞墙 EnvError（退出码 2）。原来打印的 "toured / stopped" 照留。

- [ ] **Step 1: 写失败的测试**

```python
def test_after_the_waypoints_it_turns_to_the_final_yaw():
    v, w, i = tour_cmd((1.0, 0.0, 0.0), [(1.0, 0.0)], 1, final_yaw=math.radians(90))
    assert v == 0 and w > 0 and i == 1
def test_it_is_done_once_the_final_yaw_is_reached():
    assert tour_cmd((1.0, 0.0, math.radians(89)), [(1.0, 0.0)], 1, final_yaw=math.radians(90)) == (0, 0, 2)
def test_without_a_final_yaw_the_old_behaviour_stays():
    assert tour_cmd((1.0, 0.0, 0.0), [(1.0, 0.0)], 1) == (0, 0, 1)
def test_read_tour_log_reads_the_done_line():
    assert read_tour_log("x\nsim_tour: done, collisions 3, min_clearance 0.12 m\n") == (True, 3, 0.12)
def test_a_tour_that_hit_the_world_is_an_env_error():
    with pytest.raises(EnvError, match="hit the world 3 time"):
        check_tour(True, 3, 0.12, "make_dataset")
def test_wait_tour_gives_up_at_the_deadline(): ...   # fake clock/sleep, no file -> (False, None, None) after `seconds`
```

- [ ] **Step 2: 跑，确认失败**
Run: `python3 -m pytest -q -p no:cacheprovider tools/conformance/tests/test_sim_tour.py`
Expected: FAIL（没有 `final_yaw` 参数、没有 `conflib.tour`）。

- [ ] **Step 3: 实现**（`make_dataset` 的数据流用 `tour_node`，等待用 `wait_tour`，最后 `check_tour`）。

- [ ] **Step 4: 跑，确认通过；再跑 P2 的 make_dataset 真跑测试**
Run: 同 Step 2，加上 `-k make_dataset` 的 dora 测试（P2 的 `test_loc_suite_dora.py`）
Expected: PASS。

- [ ] **Step 5: 提交** `feat(conformance): sim_tour ends on a heading and reports collisions; a tour that hits the world is an EnvError`

### Task 3: 仿真建图 `make_sim_map.py`

**Files:** `tools/profile/profile_lib/assemble.py`、`tools/profile/profile_lib/assemble_sim.py`、`tools/conformance/make_sim_map.py`（新）、测试包 `tools/conformance/tests/fixtures/loc_noisy_pkg/{modules/_catalog/test_mapper2d.yaml,nodes/test_mapper2d.py}`、`tools/profile/tests/test_assemble_sim.py`、`tools/conformance/tests/test_make_sim_map.py`（新，含 dora 真跑）

**Interfaces:**
- `assemble.sim2d_config(robot, site, layout, module, pipeline=None) -> dict`：
  - 给 `module`（nav 里的定位模块，或 mapping 里的建图模块）在 `site` 这个世界上的 sim2d.json；
  - 和 `assemble_configs` 里那次 `_render_sim2d` 调用一样（底盘配置取自同一次驱动渲染，绑定用 `_sim_bindings`）；
  - 但栅格只取 `site["map"]["grid_yaml"]`，**不调** `resolve_site`。
- `assemble_sim.assemble_sim_mapping(robot, site, layout, core, gen, map_dir) -> SimAssembly`：
  - 建图模块取 `plan(robot, layout, "mapping").chosen` 里的 `mapper`。没有建图模块，或者它没有 `sim:`，就 ProfileError `"<模块文件>: sim: the mapper <name> has no sim: -- it cannot map in the simulator"`。
  - 端口：`sim_ports(*sim_needs(mapper))`。
  - 节点：sim2d（`cmd_vel` 来自 `sim_tour/cmd_vel`）加建图模块的节点（`expand_module(..., flow="mapping", core, subst)`）。
  - `subst`：`@FLOW_MODE@` 是 `mapping`；`@MAP_OUT@` 是 `map_dir`；`@MAP_ORIGIN@` 是 `origin_text((sp.x, sp.y, sp.yaw_deg), "mapping")`，sp 为场地 `start_pose`；`@ROBOT_ID@`。
  - `localization` 字段放建图模块名，`in_loop=True`。
- `make_sim_map.py --robot R --site S [--package P ...] [--workspace W] --out DIR [--waypoints "x,y;..."] [--final-yaw-deg D] [--seconds 300] [--save-timeout 180]`：
  1. 渲染 mapping 流程的节点配置（`render_mapping_configs(robot, layout, DIR)`）和 `sim2d_config(robot, site, layout, mapper)`，写进 `<work>/simmap_<robot_id>/gen/`；
  2. 记下 `DIR/current` 原来的指向（没有就是 None）；
  3. 起 `conf-<robot_id>-simmap`：`assemble_sim_mapping` 的节点，加 `tour_node(wps, final_yaw)`；`wps` 默认取场地 `test_goals` 加起点（同 `make_dataset.waypoints`）；`final_yaw` 默认取起点朝向；
  4. `wait_tour(...)`，再 `dora_util.stop(name, grace_s=save_timeout)`，最后 `check_tour(...)`。先停后判：撞了墙也要先停掉数据流；
  5. `DIR/current` 的指向没变，就 EnvError `"make_sim_map: <DIR>: the mapper wrote no new version (see <log dir>)"`；
  6. `bundles.resolve_bundle(DIR/current, <建图模块 writes_maps 的第一个类型的 spec>, ...)` 要过（清单、sha256），否则 EnvError；
  7. 打印 `make_sim_map: <DIR>/current -> versions/<v> (<n> waypoints, collisions 0, min clearance <m> m)`。

  退出码：0 成功，2 是 EnvError 或 ProfileError。
- 测试包 `test_mapper2d`：
  - 描述加 `sim: {slots: [lidar2d], odom: false}`、`writes_maps: [test_map2d]`、`bundles: {test_map2d: {files: [map.txt]}}`，`env: {NAV_MAP_OUT: "@MAP_OUT@", MAPPER_ORIGIN: "@MAP_ORIGIN@", TEST_MAPPER_SAVE: "1"}`。
  - 节点收到 STOP 时：`TEST_MAPPER_SAVE` 是 `"1"` 就写 `NAV_MAP_OUT/versions/<UTC>/map.txt`（内容是起点和收到的扫描数），再写 `manifest.yaml`（格式照 `bundles._manifest`：`bundle: test_map2d`、`bundle_version`、`files: [{name, sha256, bytes}]`），最后原子切 `current`；是 `"0"` 就什么都不写。

- [ ] **Step 1: 写失败的测试**

```python
def test_sim2d_config_needs_no_map_resource_of_the_world_site(): ...
    # twod_noisy's mapper on core site garage_20261121 (no test_map2d there): scan_sensor present, mount = the lidar2d mount, no "odom"
def test_assemble_sim_mapping_wires_the_mapper_to_sim2d(): ...
    # mapper2d.scan input == "sim2d/scan_sensor"; env NAV_MAP_OUT == map_dir; MAPPER_ORIGIN == "-0.06,0.015,4.4"; sim2d cmd_vel == "sim_tour/cmd_vel"
def test_a_mapper_without_sim_cannot_map_in_the_simulator(): ...   # ProfileError, "has no sim:"
# dora (marks: needs a coordinator, like test_loc_suite_dora.py):
def test_make_sim_map_writes_a_new_bundle_version(tmp_path): ...    # exit 0; current -> versions/<v>; resolve_bundle passes
def test_a_mapper_that_saves_nothing_is_an_env_error(tmp_path): ... # package copy with TEST_MAPPER_SAVE "0": exit 2, "wrote no new version"
def test_an_old_current_is_not_taken_for_a_new_map(tmp_path): ...   # DIR/current already valid, mapper saves nothing: still exit 2
```

- [ ] **Step 2: 跑，确认失败**
Run: `cd tools/profile && python3 -m pytest -q -p no:cacheprovider tests/test_assemble_sim.py -k "sim2d_config or mapping or cannot_map"`；`python3 -m pytest -q -p no:cacheprovider tools/conformance/tests/test_make_sim_map.py`
Expected: FAIL（函数不存在、工具不存在）。

- [ ] **Step 3: 实现**（`assemble_configs` 里那次 `_render_sim2d` 调用改成调 `sim2d_config` 共用的内部函数，渲染矩阵不能变）。

- [ ] **Step 4: 跑，确认通过；再跑渲染矩阵**
Run: 同 Step 2；`bash .superpowers/sdd/<本计划>/p3_matrix.sh`（照 P2 的 `p2_matrix.sh` 写：tree 和 packages 两段对基准比较）
Expected: PASS；tree same、packages same。

- [ ] **Step 5: 提交** `feat(conformance): make_sim_map -- the profile's mapper builds a map bundle in the simulator`

### Task 4: L1-loc 重定位：三次初始位姿，`loc.reconverges`

**Files:** `tools/conformance/conflib/loc_checks.py`、`tools/conformance/conflib/loc_suite.py`、`tools/conformance/run.py`、`tools/conformance/tests/test_loc_checks.py`、`tools/conformance/tests/test_loc_suite_dora.py`、`tools/conformance/tests/test_cli.py`（level 1 的测试在这里）

**Interfaces:**
- `LIMITS` 加两项：
  - `"reloc_near": (0.15, -0.15, 5.0)`
  - `"reloc_far": (0.7, 0.7, -15.0)`

  单位是 dx m、dy m、dyaw 度，在场地坐标系里直接加到真值上。
- `loc_suite.driver_plan(recs, site, limits=None) -> [{"t", "pose", "kind"}]`：三项，`kind` 依次是 `"start"`、`"near"`、`"far"`。时刻是数据开始后 0.5 s、1/3、2/3（都加 `DELAY_S`）。没有真值时用场地起点位姿加偏移。
- `judge_loc(recs, truth, plan, scans, limits=None, level=1)`：`plan` 仍是初始位姿的发送时刻列表（录制里的 `initialpose`）。
  - `loc.initialpose`：对 `plan[1:]` 的每一个都要在 5 s 内出现 RELOCALIZING 或 CONVERGING。少于两个就 FAIL，原因写"没有发第二个初始位姿"。
  - 新的 `loc.reconverges`：对 `plan[1:]` 的每个时刻 p：
    1. 起点 s = p 之后 5 s 内第一个 RELOCALIZING/CONVERGING 的时刻；没有就用 p；
    2. 在 `[s, p + converge_s]` 里找第一个满足三条的 pose：state 是 TRACKING；它之前最近的一条 trust 是 0；`pose_errors` 给出的误差 ≤ `xy_m` 和 `yaw_deg`。
    3. 每一次都找到才 PASS。evidence 例：`"initial pose 2 at 31.2 s: back in 1.40 s; 3 at 62.5 s: back in 3.10 s"`；FAIL 时写明哪一次、"not back within 10 s"。
  - 没有真值时 `loc.reconverges` 是 SKIP（同 `loc.accuracy`）。
  - 结果顺序：在 `loc.initialpose` 后面插入 `loc.reconverges`，共 9 项。
- `run.py run_level1`：选中的定位模块有 `replay:` 时，先 `loc_suite.dataset_path(loc)`，不在就 EnvError，再跑底盘套件（P2 小问题 13）。

- [ ] **Step 1: 写失败的测试**（合成的记录，复用 `test_loc_checks.py` 里 P2 的造记录函数）

```python
def test_driver_plan_has_the_start_a_near_and_a_far_pose(): ...
    # kinds == ["start", "near", "far"]; near pose == truth + (0.15, -0.15, 5 deg); far == truth + (0.7, 0.7, -15 deg)
def test_reconverges_after_each_later_initial_pose(): ...      # PASS, evidence names both
def test_a_module_lost_after_the_far_pose_fails_reconverges(): ...   # FAIL, "3 at", "not back within 10 s"
def test_tracking_before_the_module_reacts_does_not_count(): ...
    # stale TRACKING right after p, RELOCALIZING at p+0.3, correct TRACKING at p+2.0 -> back in ~2.0 s (not 0)
def test_initialpose_checks_every_later_pose(): ...   # no RELOCALIZING after the third -> loc.initialpose FAIL
def test_no_truth_skips_reconverges(): ...
def test_judge_loc_gives_nine_results(): ...
def test_level1_checks_the_dataset_before_the_chassis_suite(): ...   # monkeypatched chassis runner never called; EnvError names the dataset
```

- [ ] **Step 2: 跑，确认失败**
Run: `python3 -m pytest -q -p no:cacheprovider tools/conformance/tests/test_loc_checks.py tools/conformance/tests/test_cli.py`
Expected: FAIL。

- [ ] **Step 3: 实现。**

- [ ] **Step 4: 跑，确认通过；再跑 L1-loc 的 dora 真跑**（`test_loc_suite_dora.py`，带噪真值模块：9 项都 PASS）
Expected: PASS。

- [ ] **Step 5: 提交** `feat(conformance): L1-loc relocalization -- a near and a far initial pose, loc.reconverges`

### Task 5: L2 在环时先发起点位姿

**Files:** `tools/conformance/conflib/sim_suite.py`、`tools/conformance/conflib/loc_checks.py`、`tools/conformance/tests/test_sim_suite.py`

**Interfaces:**
- 常量 `LOC_READY_S = 30.0`。
- 只在 `assembly.in_loop` 时，S2 在 `nav_ctl arm` 之前：
  1. `nav_ctl initialpose <x> <y> <yaw_deg>`，取场地的 `start_pose`；
  2. 每 0.5 s 一次 `nav_ctl status`，直到它的 localization 部分 trust 是 0，最多 `LOC_READY_S`。status 的字段名看 `nav_command.py` 的 `PARTS` 和 `nav_ctl.py`；
  3. 标记 `marks["loc_ready_s"]`：从发出到 trust 0 的秒数，没等到就是 None。

  这一步只发送、记录，判定在 `judge`。
- `loc_checks.judge_loc_in_loop(goal_results, trust_statuses, level=2, pose_count=None, ready_s=...)`，原因按这个顺序（P2 小问题 7）：
  1. `pose_count == 0`：`"no localization.pose recorded (the module did not run or did not publish)"`；
  2. `ready_s is None`：`"the module's trust did not reach 0 within 30 s of the start pose (nav_ctl initialpose)"`；
  3. 目标没到；
  4. trust 从没 0。

  `ready_s` 不传时（哨兵值）跳过第 2 条。
- `sim_truth` 的 L2：没有这一步，marks 里没有 `loc_ready_s`，检查 id 和结果不变。

- [ ] **Step 1: 写失败的测试**

```python
def test_in_loop_l2_sends_the_start_pose_before_arm(): ...
    # fake ctl records calls: first is ["initialpose", "-0.06", "0.015", "4.4"], "arm" comes after; status trust 0 at once -> loc_ready_s ~ 0
def test_loc_ready_wait_is_bounded(): ...     # status always trust 2, fake clock: returns after 30 s, loc_ready_s None
def test_sim_truth_l2_sends_no_initial_pose(): ...   # in_loop False: no "initialpose" call, no loc_ready_s mark
def test_loc_in_loop_reports_a_missing_pose_first(): ...      # pose_count 0 + goals failed -> reason "no localization.pose recorded"
def test_loc_in_loop_reports_no_trust_after_the_start_pose(): ...   # ready_s None -> that reason, not "goals not reached"
```

- [ ] **Step 2: 跑，确认失败**
Run: `python3 -m pytest -q -p no:cacheprovider tools/conformance/tests/test_sim_suite.py -k "start_pose or loc_ready or initial_pose or loc_in_loop"`
Expected: FAIL。

- [ ] **Step 3: 实现。** 测试用的 S2 步骤若在一个大函数里，先把"在环时的位姿准备"抽成 `ready_localization(ctl, site, clock, sleep) -> float | None`，测试直接调它。

- [ ] **Step 4: 跑，确认通过；再跑 `twod_noisy` 的 L2**（带噪真值在环：S.loc_in_loop 仍 PASS，evidence 里有 ready 时间）和 `tracer_mini` 的 L2（70，检查和结果不变）
Expected: PASS。

- [ ] **Step 5: 提交** `feat(conformance): L2 gives a module in the loop the start pose (nav_ctl initialpose) and waits for its trust`

### Task 6: 两个包：carto2d 的回放和要求，Tracer 的仿真场地

**Files（Cartographer 包 worktree）：** `dora_nav_package.yaml`、`modules/_catalog/carto2d.yaml`、`.gitignore`、`README.md`、`tests/test_package_files.py`
**Files（Tracer 包 worktree）：** `sites/sim_garage_carto/site.yaml`（新）、`tools/sim_garage_carto.sh`（新）、`robots/agilex_tracer_mini_2d/robot.yaml`、`dora_nav_package.yaml`、`README.md`、包的测试（照包里已有的 profile 测试）

**Interfaces:**
- carto 包：
  - `requires.module_description: ">=1.1,<2"`，注释写"sim:、replay:（1.1）"；
  - `carto2d.yaml` 加 `replay: {dataset: datasets/tracer_mini_2d_sim_garage.navrec}`；
  - `.gitignore` 加 `datasets/`；
  - README 的"测试"一节写 L1-loc、L2 在环和生成脚本在哪；
  - `verified` 加一条：核心 P3 的提交、本包的提交、日期、级别。
- Tracer 包：
  - `sites/sim_garage_carto/site.yaml`：`map.grid_yaml` 同 `tracer_garage_carto`，`map.carto2d_map: /home/nvidia/nvme/tracer_slam/maps/sim_garage_carto/current`，`start_pose`、`test_goals` 同 `tracer_garage_carto`；头注释写清这是仿真建的图、怎么生成。
  - `tools/sim_garage_carto.sh [--core DIR]`：依次跑核心的 `make_sim_map.py --out /home/nvidia/nvme/tracer_slam/maps/sim_garage_carto` 和 `make_dataset.py --out $NAV_DATASETS/tracer_mini_2d_sim_garage.navrec --seconds 180`。两次都用决定 7 的路点和收尾朝向 4.4°；`--package` 三个：本包、`dora-nav-lidar2d`（`$NAV_LIDAR2D`，默认部署检出）、`dora-nav-cartographer`（`$NAV_CARTO`）。任一步失败就停，退出码照传。
  - `robot.yaml`：`modules.sim2d: {scan_sensor: {noise_sigma: 0.01, dropout: 0.02}, odom: {sigma_v: 0.01, sigma_w: 0.01}}`；
  - 清单 `robot_profile: ">=1.3,<2"`，`verified` 加一条。

- [ ] **Step 1: 开两个 worktree**（Global Constraints 里的路径和分支），carto 的 `build` 链接到部署检出的 `build`。

- [ ] **Step 2: 写失败的测试**（包自己的测试，用核心 P3 工作区当 `DORA_NAV_CORE`）
  - carto：`test_the_manifest_requires_module_description_1_1`、`test_carto2d_has_a_replay_dataset`（核心 `check_module` 通过，`replay.dataset` 是这个名字）。
  - Tracer：`test_sim_garage_carto_renders_with_the_three_packages`（渲染 nav 流程 configs-only 通过；sim2d.json 的 `scan_sensor` 有 `dropout: 0.02`；`carto2d.json` 的地图路径是 sim_garage_carto 的版本目录；这一项先用 Task 7 生成的地图，地图不在就 skip 并写明原因）。

- [ ] **Step 3: 跑，确认失败。** Expected: FAIL（没有 replay、要求还是 1.0；场地不存在）。

- [ ] **Step 4: 实现。** 在两个 worktree 各自提交：
  - `feat: carto2d replays the simulated garage tour (L1-loc); requires module_description 1.1`
  - `feat: sim_garage_carto -- the simulated garage with a map built in the simulator; A2M8-like sim noise`

- [ ] **Step 5: 跑包的测试。** Expected: PASS（地图那一项要等 Task 7 生成以后再跑一次）。

### Task 7: 真跑验收、S1.streams、文档

**Files:** 核心文档（`docs/LOCALIZATION_CONTRACT.md` 的 L1-loc 一节、`docs/NAV_MODULES.md`、`docs/ROBOT_KIT.md`、`tools/conformance/README.md`）、本计划的执行记录；Tracer 包 `kit.yaml`；可能的 `sim_checks.py`

- [ ] **Step 1: 生成地图和数据集**
Run: `NAV_DATASETS=/home/nvidia/nvme/tracer_slam/datasets NAV_CARTO=<carto worktree> bash <Tracer worktree>/tools/sim_garage_carto.sh --core ~/nvme/dora-lab/tmp/DORA_NAV-r4docs`
Expected:
- `make_sim_map: .../sim_garage_carto/current -> versions/<v> (6 waypoints, collisions 0, ...)`；
- `make_dataset: ... toured`；
- 地图包里有 `map.pbstream`、`map.pgm`、`map.yaml`、`map.carto.yaml`、`manifest.yaml`；`map.carto.yaml` 的 T 是 `(-0.06, 0.015, 4.4)`。

撞墙就改路点（记 Ruling，同时改决定 7 和脚本）。

- [ ] **Step 2: 2D Tracer 的 L0–L2**
Run: `NAV_DATASETS=... python3 tools/conformance/run.py check --robot agilex_tracer_mini_2d --site sim_garage_carto --level 2 --package <Tracer worktree> --package ~/nvme/dora-lab/tracer_node/dora-nav-lidar2d --package <carto worktree> --workspace $TMPDIR/p3_val/ws2d`
Expected: 全 PASS。`loc.*` 9 项 PASS（`loc.reconverges` 两次都回来）；`S.loc_in_loop`、`S.loc_accuracy` PASS；level L2。

不过时用 superpowers:systematic-debugging 找根因。可能的方向（先取证据，再改）：
- `S1.streams` 的 `nav/status` 超 10 Hz：探测时 carto 在环是 11.99 Hz。先查桥的 `nav/status` 由哪些输入触发（`bridge_sources`：trust、refine_state…）、carto 的 trust 和 state 各多少 Hz。契约只规定 trust 的下限，原因若是 `sim_checks.ENTITY_RULES` 里固定的 10 Hz 上限，就改成从这些输入的频率推出，记 Ruling。
- 精度不过：先看误差随时间的曲线和噪声配置，再动 carto 的 Lua 或档案噪声；改 Lua 在 carto worktree 里，先记 Ruling。
- 远偏移找不回来：看 carto 的日志里约束得分；按决定 4 的"错了的代价"处理（改 `LIMITS`，记 Ruling 并告诉用户）。

- [ ] **Step 3: 不变的东西**（同 Global Constraints）：ctest；`tools/profile`、`tools/conformance` + `modules/simulation/sim_truth` + `apps/common` 的 pytest；渲染矩阵；`tracer_mini` L2 70；`ref_ackermann` L2 72；Tracer 包（3D）L2 69；`twod_noisy` L0–L2 全 PASS（`loc.*` 9 项）；selftest 25/25；`core_boundary.py names` 0 FAIL；核心里搜 `cartographer` 0 处（例外照 P1b）。
Expected: 全过。

- [ ] **Step 4: 文档**
- `LOCALIZATION_CONTRACT.md` 的 L1-loc：三次初始位姿、`loc.reconverges`、偏移值。
- `NAV_MODULES.md`：`make_sim_map`、建图模块的 `sim:`。
- `ROBOT_KIT.md`：`loc.*`、`S.loc_*` 的 id，以及 L2 在环时先发起点位姿（P2 小问题 8）。
- conformance `README.md`。
- Tracer 包 `kit.yaml` 改 `claims: 2`，注释写核心提交和场地 `sim_garage_carto`；README 写生成脚本和 L2 命令。

在执行记录里写每一项的结果和数字。

- [ ] **Step 5: 提交**（核心、Tracer 包各一次）
  - 核心：`docs(P3): simulated mapping, L1-loc relocalization, L2 with Cartographer in the loop; execution record`
  - Tracer 包：`chore: kit claims 2 (L0-L2 in the simulation, carto2d in the loop)`

## P3 之后

- 用户点头后：核心 PR 合并 → Orin 的开机单元切到含 P3 的只读核心克隆（要停 `tracer2d-nav` 一下，在车不用时）→ 两个包的 PR 合并 → 部署检出 pull。
- P4：2D 变体实车 L4 正式跑一遍，认领 `claims: 4`（车边要人点头）；lio3d 的 L1-loc（实车录 Mid-360 加 IMU）。
- P2 留下的其余小问题（10、11、12、14、15、16、18、19、20）。

## 执行记录

2026-12-02，Orin，原生执行（executing-plans），分支 `feature/nav-modules-p3`，从 `4646197` 开。账本在 `.superpowers/sdd/2026-12-02-nav-modules-p3/progress.md`（不进仓库），每一条决定都在那里。两个包在部署检出的独立克隆里改（`git clone --no-hardlinks`，不动部署检出）：`dora-nav-cartographer` 分支 `feature/sim-loop`，`tracer-mini-dora-node` 分支 `feature/sim-garage-carto`。

| 任务 | 提交 | 测试 |
|---|---|---|
| 1 sim2d 的丢点（`robot_profile` 1.3） | `ad7e23f` | sim2d gtest、tools/profile 982 |
| 2 `sim_tour` 停在终点朝向、报碰撞 | `bed3f59` | 20 |
| 3 `make_sim_map` | `1b80d1b` | 9（含真跑 dora 的建图） |
| 4 L1-loc 重定位、`loc.reconverges` | `343f0e3` | 81（含真跑 dora 的 L1-loc，9 项） |
| 5 L2 在环先发起点位姿、等 trust | `cfeb467` | 131；`twod_noisy` L0–L2 80 PASS |
| 6 两个包：carto 的 `replay:`、Tracer 的 `sim_garage_carto` | carto `2be2c46`、Tracer `f5e3458` | 包测试 111 passed、5 skipped |
| 7 真跑验收、文档 | `85ccd27`、`10b9c20`、`b325f38`、`a603b20`、`b2fda64`；Tracer `d2ac43b`（`claims: 2`），carto `3cf60ff`（`verified`） | 见下 |
| 终审修正 | `e64ad7d`、`836afd9`、`d1f643f`、`9ad6eaf`、本提交；Tracer `2c92130`、carto `3045779`（`verified` 指到 `9ad6eaf`） | 见"终审" |

**任务 7 真跑时找到并修掉的三个问题（都先有失败的测试）：**
- **L1-loc 没填模块的占位符：** 第一次跑 carto2d 的 L1-loc 就停了（`CARTO_MODE: unknown placeholder @FLOW_MODE@`）。L1-loc 展开模块时只给了 `@GEN@`。现在 L2 和 L1-loc 共用 `assemble_sim.nav_subst`（`85ccd27`）。
- **仿真建出的地图转了约 11 度：** `sim_tour` 从第一个节拍就开始走，carto2d 比 sim2d 晚 0.6 s 才开始建图，那时车已经在转向，地图的第一个节点不在起点，而地图的 T 是起点。L1-loc 的误差正好是真值绕起点转了 +11 度。现在 `sim_tour` 先停着，建图模块说 `TRACKING` 后再停 1 s 才走（没有状态输出的建图模块停 5 s，`10b9c20`）。修后精度从 p95 0.628 m、11.31° 到 0.019 m、0.47°。
- **10 Hz 的扫描只出 5 Hz 的位姿，`nav/status` 13.2 Hz：** sim2d 的 `scan_sensor` 把所有射线放在 `stamp` 这一刻（`time_increment = 0`），`scan_time` 却填了周期 0.1 s。契约里 `scan_time` 是一圈的时长，carto2d 按 `stamp + scan_time` 算一圈的结束，所以每圈晚了一个周期，下一圈只要早到一点（定时器抖动），它的点就都早于上一圈的结束，被 Cartographer 的 range data collator 整圈丢掉（515 圈里 252 次 "Dropped N earlier points"）。同一个原因让 carto2d 的 trust 在 0 和 2（`waiting_odom`）之间来回跳，桥的 `nav/status` 每次变化都发，就超了 10 Hz。改的是 sim2d：`scan_time` 是 0（`b325f38`）。先试过改 carto2d（一圈结束取最后一条射线的时间，同 cartographer_ros），能修好丢圈，但 carto 的 `Engine.LocalizesAgainstSubmapsUnfinishedAtSave` 翻了：这个测试 10 s 内有没有约束取决于扫描的亚毫秒相位（扫了 8 个独立相位，2 个没有约束），只是旧代码碰巧落在过的那个相位上。所以 carto 包不改，这件事记给 carto 包。`S1.streams` 不用改上限，`sim_checks` 没动。

**和计划不一样的地方：**
- 夹具里的建图模块不加 `localization.state`：`localization.*` 端口属于定位角色（安全规则 1），它的 dora 测试走"没有就绪信号就停 5 s"的路径；等就绪的路径由单元测试和 carto2d 真建图覆盖。
- `contracts/CHANGELOG.md` 里 `robot_profile` 1.3 的标题原来点了 Cartographer 的名字，改成中性的（核心里不出现这个名字）。
- 两个包的 `verified` 记录放在任务 7，用真跑的结果写。
- carto 克隆的 `build/` 原来是指向部署检出的符号链接，现在是自己的目录（`build/node` 在这里编，`build/prefix` 只读地链到部署检出的 Cartographer 库）。carto 的 C++ 在 P3 没改，和部署的 `dbbb521` 相同。

**实际跑（任务 7）：**

| 运行 | 结果 |
|---|---|
| `make_sim_map`（`tools/sim_garage_carto.sh`） | `current -> versions/20261203T024817Z`，6 个路点，碰撞 0，最小间隙 0.27 m；`sim_tour: start after 1.09 s (mapper ready, hold 1 s)`；地图包 5 个文件，`map.carto.yaml` 的 T 是 (-0.06, 0.015, 4.4) |
| `make_dataset` | `tracer_mini_2d_sim_garage.navrec`，52 s 走完 |
| `agilex_tracer_mini_2d` L0–L2（`sim_garage_carto`，三个包） | **80 PASS、0 FAIL、0 SKIP，level L2** |
| 其中 L1-loc（9 项全 PASS） | 位姿 10.00 Hz、trust 10.14 Hz、state 2.10 Hz；0.39 s 收敛；精度 p95 0.007 m、0.26°（482 个位姿）；近、远两次初始位姿后 0.47 s、2.31 s 回来；扫描停后没有 trust 0 |
| 其中 L2 在环 | `S.loc_in_loop`：P、P5 两个目标 SUCCEEDED，912 条 trust 里 866 条是 0，起点位姿后 2.74 s trust 到 0；`S.loc_accuracy`：p95 0.011 m、0.22°（908 个位姿）；`S1.streams` 全满足 |

**整体复验（任务 7 第 3 步，单独跑，不并行）：**
- 编译 rc 0，ctest 546/546；
- pytest：tools/profile 985 passed、3 skipped（第一遍 1 个失败：`b325f38` 在 `SENSOR_CONTRACT.md` 里写了外部库的名字，`test_contract_docs` 抓到了，`a603b20` 改掉）；tools/conformance 加 sim_truth、apps/common 1303 passed、2 skipped；sim2d gtest 45；
- `render_matrix compare`：树内、两个包都对 `90c80de` same；`core_boundary.py names` 0 FAIL；核心里搜这个名字，只剩规则自己的测试 `tools/profile/tests/test_contract_docs.py`；
- `tracer_mini` L2 70 PASS，`ref_ackermann` L2 72 PASS（`sim_box_3p2x4p6`），Tracer 包（3D）L2 69 PASS，`twod_noisy` 重录数据集后 L0–L2 80 PASS，selftest 25/25；
- 两个包（`DORA_NAV_CORE` 指向这个核心）：Tracer 112 passed、4 skipped（只剩要 vcan0 的 4 个；`sim_garage_carto` 的渲染测试有了地图，跑了）；carto 27 passed，C++ ctest 12/12。carto 的测试默认找的核心太旧（module_description 1.0），包现在要 1.1，会按版本拒绝，所以要设 `DORA_NAV_CORE`。

**终审（新开的审查，Opus，只读）：** "With fixes"，0 Critical、3 Important、12 Minor。按效果重新定级：3 个 Important 不变；Minor 里有两个会让检查放过有毛病的模块，升成 Important。五个都修了，每个先有失败的测试：
- **L2 的就绪等待收了发起点位姿之前的 trust 0**（`e64ad7d`）：头几次 `nav_ctl status` 还是旧的 trust 0，`twod_noisy` 报"0.27 s"，其实模块那时还在 trust 2。现在先要见到模块有反应（发之后有过不是 0 的 trust），之后的 0 才算；5 s 里一直是 0 的也算就绪。重跑 `twod_noisy`：1.51 s。
- **重定位的时间窗重叠、两次初始位姿就够**（`836afd9`）：数据短时，近偏移的 10 s 窗口伸过了远偏移，远偏移后的恢复被记到近偏移头上；规格 12.1 要三次，代码两次就放行。现在每个窗口截到下一次初始位姿（或最后一条扫描），少于三次两项都 FAIL。
- **失败的运行把地图、数据集留在别人读的地方**（`d1f643f`）：建图模块收到 Stop 照样存图，`current` 就指到了失败的那一版；`make_dataset` 先删旧数据集再录。现在 `make_sim_map` 失败时把 `current` 改回去（失败的版本留在 `versions/` 里看），`make_dataset` 先录到 `.partial`，成功才改名。
- **数据集不认场地**（`d1f643f`）：`make_dataset` 把 `--robot`、`--site` 写进 meta，L1-loc 只给录它的车和场地回放，别处 9 项 `loc.*` 是 SKIP 并写明原因。没有这两项的数据集照旧回放。
- 其余 Minor 记在账本里，没改；文档见 `9ad6eaf`。

**终审修正后的复验：**
- pytest：tools/conformance 加 sim_truth、apps/common 1311 passed、2 skipped（多了 8 个测试）；tools/profile 985 passed、3 skipped；
- 重新生成仿真车库（`versions/20261203T044835Z`，数据集 meta 是 `agilex_tracer_mini_2d` / `sim_garage_carto`），`agilex_tracer_mini_2d` L0–L2 **80 PASS、0 FAIL、0 SKIP，level L2**：位姿 10.00 Hz，L1-loc 精度 p95 0.010 m、0.40°，近、远两次 0.47 s、2.32 s 回来；L2 在环 trust 在起点位姿后 2.76 s 到 0，精度 p95 0.009 m、0.36°；
- `twod_noisy` 重录后 L0–L2 80 PASS；
- 同一辆车在实车场地 `tracer_garage_carto` 跑 L1：44 PASS、9 项 `loc.*` SKIP（数据集是 `sim_garage_carto` 的），level L0。按设计如此；P4 要在这个场地认领更高等级，得先定 L2（仿真场地）和 L4（实车场地）怎么对上；
- 两个包：Tracer 112 passed、4 skipped，carto 包文件测试 8 passed。
