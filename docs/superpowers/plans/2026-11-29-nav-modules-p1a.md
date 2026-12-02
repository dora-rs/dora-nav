# 导航模块化 P1a：类型、契约、模块描述、按描述装配（只在测试里比）Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把今天写死在模板里的核心节点全部写成模块描述，有类型注册表和三份契约文档；在新文件里实现"按描述装配数据流和配置"，在测试里证明它和今天的模板渲染完全一致。`render.py` 这一步还不切换（那是 P1b）。

**Architecture:** 新代码都放在 `tools/profile/profile_lib/` 的新文件里：`types.py`（注册表）、`modules.py`（描述加载和旧驱动兼容）、`derive.py`（有名字的派生）、`wiring.py`（接线和安全检查）、`assemble.py`（选模块、绑槽位、装配）。核心节点的描述放在 `modules/_catalog/`。`render_dataflow.py`、`render_configs.py`、`schema.py` 一行都不改（Xavier 的计划 4 正在改它们），只从它们 import。

**Tech Stack:** Python 3.10，PyYAML，pytest；dora-rs 1.1.0 的 Python 节点 API（录制和回放节点）。

**Spec:** `docs/superpowers/specs/2026-11-29-nav-modules-design.md`（`f9bc2ea`，用户 2026-11-29 批准）。执行者两份都要读。

## Global Constraints

- 工作区：`~/nvme/dora-lab/tmp/DORA_NAV-modules`，分支 `feature/nav-modules`（基于 `fd24411`）。**不推送**；推送要用户点头，而且只推 Orin 自己的分支。
- **不改** `tools/profile/profile_lib/render_dataflow.py`、`render_configs.py`、`schema.py`（第 3 节约束；计划 4 在改）。只 import 它们的函数。
- **没有 ROS**：任何东西都不 include、链接、source `/opt/ros`。shell 一律先 `source ~/dora-lab/env.sh >/dev/null 2>&1; export TMPDIR=$HOME/nvme/dora-lab/tmp`（`env.sh` 会去掉 ROS 的变量和 PATH）。
- **Tracer 行为不变**：golden、Tracer L2、selftest 照过。P1a 里所有现有渲染的输出逐字不变（任务 1 的基准测试守着）。
- 测试只用仿真和 vcan0。vcan0 每次开机后要重建。vcan 测试不和 L1 同时跑。
- 提交身份：`A=$(git log -1 --format=%an 831fe26); E=$(git log -1 --format=%ae 831fe26); git -c user.name="$A" -c user.email="$E" commit ...`。提交说明最后一行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。不要配全局身份。
- 核心代码和核心文档（`docs/superpowers/` 以外）不出现任何树外模块的名字（比如 cartographer）。
- 错误信息格式照今天：`<文件>: <字段路径>: <原因>`，抛 `ProfileError`。

## 我替用户做的决定（实现时照这些做；交计划时已经列给用户）

1. **骨干也写成描述，但标成核心固定。** `modules/_catalog/spine/` 下四个：`navcmd`、`goal_resume`、`cmd_gate`、`nav_logger`，角色分别是 `spine.navcmd`、`spine.resume`、`spine.gate`、`spine.logger`。档案不能选、不能换。网关 `nav_api_zenoh` 不写描述，照今天由 `render_dataflow.nav_api_node()` 生成整块（它的字段全来自档案）。黑匣子的路径和 env 也由装配器算（照 `nav_logger_path`、`nav_log_dir`、`nav_logger_env`）。这些是骨干内部的特例，不涉及任何模块的名字。
2. **"逐字一样"的判定：** 先去掉注释和空行，再比较全文。整行注释、行尾的 ` # ...`、模板和横幅的说明都去掉。装配器输出字符串时，平写能读回原值就平写，否则用双引号（`json.dumps`）。今天所有渲染里只有 `CLOUD_BODY: "1"` 带引号，所以这样能逐字对上。网关那一块直接复用 `nav_api_node()` 的文本。
3. **黑匣子输入的顺序：**
   - 先是定位或建图模块的 `observe`。它是一个**有序**映射，可以用固定名字列出角色端口，比如 `refine_state: localization.state`。没列到的角色端口，排在它的 `observe` 后面。
   - 然后是骨干黑匣子自己的输入。

   这样 lio3d 可以把今天的顺序原样写出来，以后的模块不写也行。
4. **配置项按调参名字作键，** 写明 `node:` 和 `gen:`。比如 `hybrid_astar: {node: astar_planner, gen: hybrid_astar.json, ...}`：节点 id 照今天叫 `astar_planner`，档案里调参写 `modules.hybrid_astar`。
5. **`scan.sensor/v1` 允许 `angle_increment` 为负**，意思是射线按顺时针排列，比如 RPLIDAR 的扫描方向；`time_increment ≥ 0`。第 i 条射线的角度是 `angle_min + i·angle_increment`，时间是 `stamp + i·time_increment`。写进注册表和传感器契约。
6. **P1a 不加 `pipeline:` 和 `sensors:` 表**（它们改 `schema.py`，属于 P1b）。
   - 装配器多一个参数 `pipeline=None`，测试可以直接传选择；
   - 传感器实例照今天只有 `lidar`（kind `lidar3d`）和可选的 `imu`。
7. **回放文件格式 `navrec` v1：**
   - 魔数 `NAVREC1\n`；
   - 之后每条记录：`struct.pack("<dII", t_mono, len(name), len(data)) + name + data`；
   - 第一条的 name 是 `_meta`，data 是 JSON：`{"ports": {输入名: 类型或 null}, "created_mono": t, "host": 主机名}`。
8. **`static.no_ros` 会让 L0 多一项 PASS**，Tracer L2 的 PASS 数加 1，别的不变。
   - Go2 的底盘驱动 `go2_twist_dora` 天生链接 rclcpp，编出来以后这一项对 `go2_mid360` 会 FAIL。这是如实报告。
   - Orin 上没编它，这次不触发。要不要给它开例外，由用户以后定。
9. **测试矩阵**（任务 1 定义，后面的任务都用）：
   - 树内：`tracer_mini × garage_20261121`、`hunter_se × area_3p2x4p6_20261127`、`ref_ackermann × sim_box_3p2x4p6`、`go2_mid360 × garage_20261121_opt5`、`sensor_rig_helios_wit × garage_20261121`，每个都跑三个流程；
   - 树外：`agilex_tracer_mini × tracer_garage_20261121`（`~/nvme/dora-lab/tracer_node/tracer-mini-dora-node`）、`agilex_hunter_se × agilex_hunter_lab_20261127`（`~/nvme/dora-lab/tracer_node/agilex-hunter-dora-node`），只在设了环境变量 `NAV_TEST_PACKAGES_DIR=~/nvme/dora-lab/tracer_node` 时跑。没设时，测试报 skip，并写明原因。
   - mapping 的 `map_dir` 固定为 `/nav-baseline/map`，只是一个字符串，不创建。
   - 某个组合渲染报错，也算这个组合的结果：存成 `ERROR: <消息>`。

## Review Focus

1. **包的驱动描述里节点路径是相对包根的。** 装配器必须走 `render_dataflow.node_path()` 的同一套规则：树内相对 `apps/<apps_dir>/`，工作区里写绝对路径。测试：任务 8 的矩阵里两个包的 nav 流程装配结果逐字一致，路径用绝对路径。
2. **旧档案的 IMU 规则：** 没有单独的 IMU，而雷达也没有 `imu` 输出时，今天报 `check_imu_source` 那条错。装配器要报同一个错，不能静默接一个不存在的端口。测试：任务 8 的 `test_lidar_without_imu_needs_separate_imu`。
3. **改了不该改的派生键：** 每个核心描述派生的每个键，在 `modules.*` 里调它都必须报 `is derived from the profile; set <字段> instead`。测试：任务 9 的 `test_every_derived_key_is_protected`。
4. **流程之间的差别：**
   - localization 流程里 navcmd 只有 `tick`、`pose`、`trust`；
   - mapping 流程没有 navcmd，而且 super_lio 没有 `restart_policy`。

   测试：任务 8 的矩阵逐字比较覆盖三个流程。另加 `test_mapping_super_lio_has_no_restart_policy`。
5. **回放时消息里的时间戳要一起平移**，只平移注册表里时钟是 `mono` 的类型。不平移的话，carto2d 会把回放的扫描当成过去的数据。测试：任务 10 的 `test_replay_shifts_mono_stamps_only`。

---

## File Structure

| 文件 | 职责 |
|---|---|
| `types/types.yaml` | 端口类型注册表（第 7 节） |
| `tools/profile/profile_lib/types.py` | 读注册表、检查格式；`type_accepts()` |
| `tools/profile/profile_lib/modules.py` | 模块描述的格式检查和加载；旧驱动描述转成模块；按 Layout 查找 |
| `tools/profile/profile_lib/derive.py` | 有名字的派生，取代 `_DERIVE` 的按模块函数（P1a 先并存） |
| `tools/profile/profile_lib/wiring.py` | 端口解析、类型检查、单一生产者、必需输入、安全规则 |
| `tools/profile/profile_lib/assemble.py` | 选模块、绑槽位、按描述装配数据流和配置 |
| `tools/profile/profile_lib/matrix.py` + `tools/profile/render_matrix.py` | 测试矩阵、规范化、快照和比较；命令行 |
| `tools/profile/profile_lib/layout.py` | 加 `Layout.module(name)`（这个文件计划 4 不改） |
| `modules/_catalog/*.yaml`、`modules/_catalog/spine/*.yaml` | 核心模块和骨干的描述 |
| `docs/NAV_MODULES.md`、`docs/LOCALIZATION_CONTRACT.md`、`docs/SENSOR_CONTRACT.md` | 角色总览和描述格式；两份契约 |
| `tools/conformance/navrec.py` | navrec 读写、平移时间戳（纯函数，不依赖 dora） |
| `tools/conformance/nodes/recorder.py`、`tools/conformance/nodes/replay.py` | 录制和回放的 dora 节点 |
| `tools/conformance/conflib/no_ros.py` | `static.no_ros` 的判定 |
| `tools/conformance/conflib/static_checks.py` | `run_static` 里加 `static.no_ros` 一项（只追加） |
| `tests/render_baseline/fd24411/` | 树内矩阵在 `fd24411` 上的渲染快照，规范化以后提交 |
| `tools/profile/tests/test_{types,modules,derive,wiring,assemble_dataflow,assemble_configs,render_matrix,contract_docs}.py`、`tools/conformance/tests/test_{navrec,recorder_replay,no_ros}.py` | 测试 |

---

### Task 1: 测试矩阵和今天的基准渲染

**Files:**
- Create: `tools/profile/profile_lib/matrix.py`, `tools/profile/render_matrix.py`, `tests/render_baseline/fd24411/`（生成）
- Test: `tools/profile/tests/test_render_matrix.py`

**Interfaces:**
- Produces:
  - `CASES: list[Case]`，其中 `Case = namedtuple("Case", "robot site flow package")`，`package` 为 `None` 或包目录名；
  - `tree_cases() -> list[Case]`；
  - `package_cases(packages_dir: str | None) -> list[Case]`；
  - `render_case(core: str, case: Case, packages_dir: str | None, workspace: str) -> dict[str, str]`：`{相对 apps/<apps_dir>/ 的文件名: 规范化文本}`，出错时是 `{"ERROR": 消息}`；
  - `normalize_text(text: str, roots: dict[str, str]) -> str`：去掉 render id 行（`# render id: ...`、`RENDER_ID=...`），把各个根目录的绝对路径换成 `@CORE@`、`@PKG@`、`@WS@`；
  - `strip_comments(text: str) -> str`：去掉整行注释、行尾的 `\s+#.*` 和空行，给决定 2 用；
  - `snapshot(core, cases, out_dir, packages_dir, workspace) -> None`；
  - `compare_dirs(a: str, b: str) -> list[str]`：每个不同的文件一行。
- CLI：
  - `render_matrix.py snapshot --out DIR [--packages-dir DIR]`；
  - `render_matrix.py compare A B`：有差别时退出码 1。

- [ ] **Step 1: 写失败的测试**

```python
def test_tree_cases_cover_every_robot_and_flow():
    got = {(c.robot, c.flow) for c in tree_cases()}
    assert {"tracer_mini", "hunter_se", "ref_ackermann", "go2_mid360", "sensor_rig_helios_wit"} == {r for r, _ in got}
    assert all({(r, f) for f in ("nav", "localization", "mapping")} <= got for r, _ in got)

def test_normalize_drops_render_id_and_roots():
    t = "# render id: 0123456789abcdef\npath: /core/build/x\nRENDER_ID=0123456789abcdef\n"
    assert normalize_text(t, {"@CORE@": "/core"}) == "path: @CORE@/build/x\n"

def test_strip_comments():
    assert strip_comments("# a\n  x: 1   # note\n\n  y: \"1\"\n") == "  x: 1\n  y: \"1\"\n"

def test_tree_renders_match_baseline(tmp_path):            # P1a changes no render
    snapshot(REPO, tree_cases(), str(tmp_path / "snap"), None, str(tmp_path / "ws"))
    assert compare_dirs(os.path.join(REPO, "tests", "render_baseline", "fd24411"), str(tmp_path / "snap")) == []

def test_package_renders_are_snapshotted(tmp_path):
    d = os.environ.get("NAV_TEST_PACKAGES_DIR")
    if not d:
        pytest.skip("NAV_TEST_PACKAGES_DIR not set: the two robot packages are not on this machine's path")
    snapshot(REPO, package_cases(d), str(tmp_path / "snap"), d, str(tmp_path / "ws"))
    assert len(os.listdir(tmp_path / "snap")) == 6
```

- [ ] **Step 2: 跑测试，确认失败**
  - 命令：`cd tools/profile && python3 -m pytest -q tests/test_render_matrix.py`
  - 期望：`ModuleNotFoundError: profile_lib.matrix`。

- [ ] **Step 3: 实现 `matrix.py` 和 `render_matrix.py`**
  - 渲染直接调 `render.render_outputs(...)`。工作区一律用 `Layout(core, package, workspace)`：每个组合都写进同一个临时工作区，节点路径就都是绝对路径，统一换成 `@CORE@`。
  - 快照目录结构：`<out>/<robot>__<site或-ms>__<flow>/<文件>`。
  - 出错的组合写一个文件 `ERROR`，内容是消息，消息里的根目录同样换成记号。

- [ ] **Step 4: 生成基准并提交**

```bash
cd ~/nvme/dora-lab/tmp/DORA_NAV-modules
git diff --quiet fd24411 -- tools/profile robots sites modules || echo "STOP: the baseline must come from fd24411's renderer"
python3 tools/profile/render_matrix.py snapshot --out tests/render_baseline/fd24411
python3 -m pytest -q tools/profile/tests/test_render_matrix.py
```

期望：
- 15 个目录（5 个机器人 × 3 个流程）；
- 4 个测试 PASS，1 个 skip（没设 `NAV_TEST_PACKAGES_DIR`）；
- 再设 `NAV_TEST_PACKAGES_DIR=~/nvme/dora-lab/tracer_node` 跑一次：5 个都 PASS。

- [ ] **Step 5: 提交**

```bash
git add tools/profile/profile_lib/matrix.py tools/profile/render_matrix.py tools/profile/tests/test_render_matrix.py tests/render_baseline
git commit -m "test(modules): render matrix and the fd24411 baseline renders"
```

---

### Task 2: 端口类型注册表

**Files:**
- Create: `types/types.yaml`, `tools/profile/profile_lib/types.py`
- Test: `tools/profile/tests/test_types.py`

**Interfaces:**
- Produces:
  - `load_types(roots: list[str]) -> dict[str, dict]`：键是类型名，比如 `"scan.sensor/v1"`；
  - `type_accepts(produced: str, accepts: list[str]) -> bool`；
  - `TYPE_NAME_RE`；
  - `CLOCKS = ("mono", "proc", "wall", "none")`。

**每一项的字段：**
- 必填：`name`、`encoding`（`json` 或 `binary`）、`clock`、`frame`（字符串或 `null`）、`doc`（指向文档或源码的路径）、`summary`。
- `binary` 类型另外必填 `layout`：`[{name, type}]`，`type` 取 `f64/f32/u32/i32/u8`，可以带 `count: <前面某个字段名>`。
- `clock: mono` 的类型必填 `stamp`：
  - 二进制写 `{binary_f64_at: <字节偏移>}`；
  - JSON 写 `{json: <点分路径>}`。

**初始内容**（照规格第 7 节的表格，一项不少）：

| 类型 | 写法 |
|---|---|
| `pose.map_base/v1`、`pose.map_odom/v1` | `doc: modules/localization/pose_fuser/src/pose_json.h` |
| `loc.trust/v1` | `doc: modules/localization/loc_trust_dora/src/loc_trust_node.cpp` |
| `loc.state/v1` | `doc: modules/localization/loc_refine_dora/src/loc_refine_node.cpp` |
| `initialpose/v1` | `doc: modules/interface/nav_command/nav_command.py` |
| `odom.lio/v1` | 照表 |
| `odom.wheel/v1` | `clock: proc` |
| `odom.wheel/v2` | `clock: mono`，`stamp: {json: header.stamp_mono}` |
| `cloud.MID360/v1`、`cloud.XYZITRR/v1`、`cloud.XYZI/v1` | 照表 |
| `imu/v1` | 照表 |
| `scan.base/v1` | `layout` 照 `modules/planner/nav_costmap/src/laser_scan.h` 的序列化 |
| `scan.sensor/v1` | 照规格 6.3 节的布局，`clock: mono`，`stamp: {binary_f64_at: 0}`，`summary` 写上决定 5 |
| `goal/v1`、`goal_status/v1`、`path/v1` | 照表 |
| `grid.costmap/v1` | `layout` 照 `modules/planner/nav_costmap/src/costmap_wire.h` |
| `cmd_vel/v1`、`chassis.state/v1` | 照表 |
| `gate.state/v1`、`gate.cancel/v1`、`arm/v1`、`estop/v1`、`cancel_request/v1` | 照表 |

`chassis.state/v1` 和 `gate.*` 的 `clock` 照规格写：`state` 是 `wall`，其余没有时间戳的写 `none`。

- [ ] **Step 1: 写失败的测试**

```python
def test_registry_loads_and_has_the_spec_types():
    t = load_types([REPO])
    for name in ("pose.map_base/v1", "loc.trust/v1", "loc.state/v1", "odom.wheel/v1", "odom.wheel/v2",
                 "scan.sensor/v1", "scan.base/v1", "cloud.MID360/v1", "cloud.XYZITRR/v1", "cloud.XYZI/v1",
                 "imu/v1", "goal/v1", "path/v1", "grid.costmap/v1", "cmd_vel/v1", "initialpose/v1"):
        assert name in t, name
    assert t["odom.wheel/v1"]["clock"] == "proc" and t["odom.wheel/v2"]["stamp"] == {"json": "header.stamp_mono"}
    assert [f["name"] for f in t["scan.sensor/v1"]["layout"]] == [
        "stamp", "scan_time", "angle_min", "angle_increment", "time_increment", "range_min", "range_max", "n", "ranges"]
    assert t["scan.sensor/v1"]["stamp"] == {"binary_f64_at": 0}

def test_accepts_is_exact_no_wildcards():
    assert type_accepts("cloud.XYZI/v1", ["cloud.MID360/v1", "cloud.XYZITRR/v1"]) is False
    assert type_accepts("cloud.MID360/v1", ["cloud.MID360/v1"]) is True
    with pytest.raises(ProfileError, match="wildcard"):
        type_accepts("cloud.MID360/v1", ["cloud.*"])

@pytest.mark.parametrize("bad,field", [
    ({"name": "Pose/v1"}, "name"), ({"encoding": "arrow"}, "encoding"), ({"clock": "gps"}, "clock"),
    ({"clock": "mono", "stamp": None}, "stamp"), ({"layout": None, "encoding": "binary"}, "layout")])
def test_bad_entries_name_the_field(tmp_path, bad, field): ...   # 拿一项合格的条目改一个字段，写进 tmp 根，报 "types/types.yaml: <name>.<field>:"

def test_duplicate_type_across_roots_is_an_error(tmp_path): ...  # 包根和核心都定义同一个类型 -> ProfileError
```

- [ ] **Step 2: 跑，确认失败**
  - 命令：`python3 -m pytest -q tools/profile/tests/test_types.py`
  - 期望：import 错误。
- [ ] **Step 3: 写 `types/types.yaml` 和 `types.py`**
  - 名字的正则：`^[a-z][a-z0-9_]*(\.[A-Za-z0-9_]+)*/v[1-9][0-9]*$`。
  - 包里的类型要带包前缀，这条留到 P1b，这里只给一个 TODO 注释和一个测试占位 `xfail`。
- [ ] **Step 4: 跑，确认通过**
  - 命令同上；期望全部 PASS（1 个 xfail）。
- [ ] **Step 5: 提交** `feat(modules): port type registry (types/types.yaml)`

---

### Task 3: 契约文档

**Files:**
- Create: `docs/NAV_MODULES.md`, `docs/LOCALIZATION_CONTRACT.md`, `docs/SENSOR_CONTRACT.md`
- Test: `tools/profile/tests/test_contract_docs.py`

**内容**（中文，风格照 `docs/CHASSIS_CONTRACT.md`；每份开头写版本 `v1` 和日期）：
- **`NAV_MODULES.md`：**
  - 角色表：规格第 6 节的表，加上骨干四个角色；
  - 安全规则：6.1 节四条；
  - 模块描述的字段：8.3 节，包括按槽位取值、`self.*`、配置保护和合并顺序；
  - 旧驱动描述的兼容：8.4 节；
  - 传感器槽位和 IMU 规则：8.5 节；
  - 本计划的决定 1、3、4；
  - 端口命名：角色端口用 `<角色>.<名字>`；本计划用到的全部端口列成一张表，和任务 7 的描述一致。
- **`LOCALIZATION_CONTRACT.md`：** 6.2 节全部，频率、"不发等于不可信"、地图坐标系、建图一节；一致性检查列 11.1、11.2 节的检查编号。
- **`SENSOR_CONTRACT.md`：** 6.3 节全部，加上决定 5。

- [ ] **Step 1: 写失败的测试**

```python
TYPE_IN_TEXT = re.compile(r"`([a-z][a-z0-9_.A-Z]*/v[0-9]+)`")

@pytest.mark.parametrize("doc", ["NAV_MODULES.md", "LOCALIZATION_CONTRACT.md", "SENSOR_CONTRACT.md"])
def test_every_type_a_contract_names_is_registered(doc):
    text = open(os.path.join(REPO, "docs", doc)).read()
    names = set(TYPE_IN_TEXT.findall(text))
    assert names, doc
    assert names <= set(load_types([REPO])), names - set(load_types([REPO]))

def test_localization_contract_numbers():
    t = open(os.path.join(REPO, "docs", "LOCALIZATION_CONTRACT.md")).read()
    for s in ("≥ 5 Hz", "≤ 0.3 s", "≤ 0.2 s", "≥ 1 Hz", "≤ 1.0 s", "≤ 5 s", "WAIT_DATA", "RELOCALIZING",
              "CONVERGING", "TRACKING", "FAILED"):
        assert s in t, s

def test_core_docs_name_no_outside_module():
    for doc in ("NAV_MODULES.md", "LOCALIZATION_CONTRACT.md", "SENSOR_CONTRACT.md"):
        assert "cartographer" not in open(os.path.join(REPO, "docs", doc)).read().lower()
```

- [ ] **Step 2: 跑，确认失败**（文件不存在）。
- [ ] **Step 3: 写三份文档。** 文档里举例用 `lio3d_hdl` 和"一个 2D 激光定位模块"，不写外部模块的名字。
- [ ] **Step 4: 跑，确认通过。**
- [ ] **Step 5: 提交** `docs(modules): roles overview, localization contract v1, sensor contract v1`

---

### Task 4: 模块描述的加载和检查（含旧驱动描述）

**Files:**
- Create: `tools/profile/profile_lib/modules.py`
- Modify: `tools/profile/profile_lib/layout.py`：加 `def module(self, name)`，照 `driver()` 的写法查 `modules/_catalog/<name>.yaml`，再查 `modules/_catalog/spine/<name>.yaml`，重名报错
- Test: `tools/profile/tests/test_modules.py`

**Interfaces:**
- Consumes: `load_types`、`type_accepts`（任务 2）；`Layout`。
- Produces:

```python
ROLES = ("chassis", "sensor", "localization", "mapper", "obstacle", "world_model", "path_source", "tracker")
SPINE_ROLES = ("spine.navcmd", "spine.resume", "spine.gate", "spine.logger")
SENSOR_KINDS = ("lidar3d", "lidar2d", "imu", "camera")
CONTRACTS = {"localization": (1,), "chassis": (1,), "sensor": (1,)}      # 核心支持的契约版本
Module = dict   # 检查过的描述，加上 "_file"（报错用的显示路径）和 "_root"（提供它的根）
def load_module(layout, name: str, types: dict) -> Module
def module_from_driver(d: dict, dfile: str, root: str, instance: str, node_id: str) -> Module   # 8.4 节
def check_module(m: dict, mfile: str, types: dict) -> Module
```

**格式检查规则**（规格 8.3 节加本计划的决定）：
- **顶层字段：** `module, role, also, contract, flows, kind, requires, provides, observe, nodes, config, writes_maps, double, replay, sim, fixed`。
  - `kind` 只给 `role: sensor` 用；
  - `fixed: true` 只给骨干用；
  - 别的字段报 unknown field。
- **`nodes[*]`：**
  - 键照 `render_dataflow.NODE_KEYS`；
  - 输入是三种之一：字符串 `<node>/<output>` 或 `dora/timer/...`；`{source, queue_size}`；`{port, accepts, queue_size?, optional?, flows?}`。
  - `{port:}` 输入必须有 `accepts`，非空，每一项是注册表里的具体类型。
- **`provides`：** `{端口: {from: <node>/<output>, type: 具体类型}}`。`from` 的节点和输出必须在本描述里。
- **`config`：** `{调参名: {node, gen, default | build, derive?, from_profile?, required_params?}}`。
  - `default` 和 `build` 二选一；
  - `derive` 的每一项是名字，或者 `{名字: {参数}}`；名字和参数要在 `derive.DERIVES` 里（任务 5），**这一条到任务 5 完成后再打开**，先只检查格式。
- **禁止直接引用传感器实例：** `config` 的 `from_profile` 值，以及任何 `derive` 参数里，出现以 `sensors.` 开头的字符串就报错，提示改用按槽位的派生；只有旧驱动描述例外。
- **新格式的传感器描述**（`role: sensor`，规格 8.3 节）可以：
  - 在 `from_profile` 里写 `self.<字段>`，比如 `self.params.port`；
  - 在节点 id、`gen` 文件名、env 里用占位符 `@SELF@`，即档案里的实例名。

  `self.` 和 `@SELF@` 只给 `role: sensor` 用，别的角色写了就报错。展开它们要用 `sensors:` 表，属于 P1b；P1a 只检查格式。
- **骨干和安全规则：**
  - 角色是骨干的描述，必须是 `fixed: true`，而且只能在核心里（`_root` 是核心）；
  - 不是骨干的描述，`provides` 里不能有以 `.arm`、`.estop`、`.release` 结尾的端口（安全规则 2）。
- **`contract`：** 版本要在 `CONTRACTS` 里。

**旧驱动描述**（`module_from_driver`）：
- **chassis：**
  - 提供 `chassis.state`（`chassis.state/v1`）；
  - 输出里有 `odom` 时，再提供 `chassis.odom`（`odom.wheel/v1`）；
  - 节点块就是驱动的 `node`，经 `render_dataflow._node_block` 检查（直接 import 来用）。
- **lidar：**
  - `role: sensor`，`kind: lidar3d`；
  - 提供 `cloud`（来自 `<id>/pointcloud`，类型 `cloud.<point_format>/v1`）；
  - 输出里有 `imu` 时，再提供 `imu`（`imu/v1`）；
  - 没有 `point_format` 就报错：`<dfile>: point_format: missing (the type of the pointcloud output)`。
- **imu：** `kind: imu`，提供 `imu`。

- [ ] **Step 1: 写失败的测试**（合格的样本描述放在测试里，写进 `tmp_path/modules/_catalog/`）

```python
def test_good_description_loads(tmp_path): ...            # 返回的 Module 里有 _file、_root，provides 的 type 原样保留
@pytest.mark.parametrize("patch,msg", [
    ({"role": "planner"}, "role"),
    ({"contract": {"localization": 9}}, "contract"),
    ({"provides": {"localization.pose": {"from": "x/y", "type": "pose.map_base/v1"}}}, "provides.localization.pose.from"),
    ({"nodes": [{"id": "a", "path": "p", "inputs": {"s": {"port": "sensor.lidar3d.cloud"}}}]}, "accepts"),
    ({"nodes": [{"id": "a", "path": "p", "inputs": {"s": {"port": "x", "accepts": ["cloud.*"]}}}]}, "wildcard"),
    ({"config": {"a": {"node": "a", "gen": "a.json", "default": "d.json", "from_profile": {"k": "sensors.lidar.mount"}}}}, "slot"),
    ({"provides": {"tracker.arm": {"from": "a/arm", "type": "arm/v1"}}}, "arm"),
    ({"role": "spine.gate"}, "fixed"),
])
def test_bad_description_names_file_and_field(tmp_path, patch, msg): ...
def test_new_sensor_description_may_use_self(tmp_path): ... # role sensor, kind lidar2d, id "@SELF@", from_profile {port: self.params.port} -> loads
def test_self_outside_a_sensor_is_an_error(tmp_path): ...  # role localization 写 self.params.port -> ProfileError
def test_legacy_lidar_becomes_sensor_module(): ...         # livox_mid360: kind lidar3d, provides cloud cloud.MID360/v1 + imu imu/v1
def test_legacy_lidar_without_point_format_is_an_error(tmp_path): ...
def test_legacy_chassis_without_odom_provides_state_only(): ...   # hunter_v2
def test_package_module_shadowing_core_is_an_error(tmp_path): ...  # Layout(core, package) 两边都有同名描述
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现 `modules.py`，以及 `layout.py` 的 `module()`。** 检查的写法照 `render_dataflow._node_block`：逐个字段检查，报错时写明文件和字段。
- [ ] **Step 4: 跑这个测试，再跑 `python3 -m pytest -q tools/profile/tests`，确认全过**（`layout.py` 动过，要回归）。
- [ ] **Step 5: 提交** `feat(modules): module descriptions -- format, loader, legacy driver compat`

---

### Task 5: 有名字的派生

**Files:**
- Create: `tools/profile/profile_lib/derive.py`
- Modify: `tools/profile/profile_lib/modules.py`（打开任务 4 留下的那一条检查：`derive` 的名字和参数要在 `DERIVES` 里）
- Test: `tools/profile/tests/test_derive.py`

**Interfaces:**
- Consumes：`render_configs` 里的辅助函数 `_pose`、`_site_pose`、`_imu_in_lidar`、`_grow`、`_r`、`_DELETE`、`_ELSEWHERE`、`STOP_ZONE_MARGIN`、`PLAN_CLEARANCE`、`IMU_ACCEL_UNITS`、`_robot_file`（只 import，不改）。
- Produces：

```python
Ctx = dict   # {"robot", "site", "flow", "bindings": {slot: instance}, "drivers": {instance: driver dict}, "map_dir"}
DERIVES: dict[str, tuple[Callable[..., list[tuple]], frozenset[str]]]   # 名字 -> (函数, 允许的参数名)
def run_derive(entry, ctx: Ctx, where: str) -> list[tuple[tuple, object, str, bool]]   # (路径, 值, 来源字段, owned)
```

**派生的种类：**
- 路径都写成列表，比如 `[map, pcd_file]`、`[lio.extrinsic.lidar_imu]`。
- 值和来源字段（报错时用）都要和今天的 `_derive_*` **完全一样**。
- `owned` 除了 `mapping_save` 都是 `True`。

| 名字 | 参数 | 今天的来源 |
|---|---|---|
| `map_pcd` | `key` | `_derive_hdl` 第 1 项 |
| `lidar_initial_pose` | `key, slot` | `_derive_hdl` 第 2 项 |
| `lidar_to_base` | `key, slot` | `_derive_hdl` 第 3 项 |
| `imu_accel_unit` | `key, slot` | `_derive_hdl` 第 4 项，包括单位不合法时的报错 |
| `point_format` | `key, slot` | `_input_format` |
| `lio_imu_extrinsics` | `lidar_imu_key, odom_robo_key, lidar_slot, imu_slot` | `_derive_super_lio` |
| `owned` | `key, field` | `_derive_loc_refine`（值 `_ELSEWHERE`） |
| `grid_yaml` | `key` | astar / hybrid 的 `map_yaml` |
| `footprint` | `key` | astar / pure_pursuit 的 `footprint` |
| `remove` | `key, field` | astar 的 `robot_radius`（`_DELETE`） |
| `footprint_stop_zone` | `key` | pure_pursuit 的 `stop_zone` |
| `footprint_plan_zone` | `key` | hybrid 的 `footprint` |
| `min_turning_radius` | `key` | hybrid |
| `allow_reverse` | `key` | hybrid |
| `ackermann_rpp` | — | pure_pursuit 阿克曼 5 项；差速车给空列表 |
| `kinematics` | `key, from` | 值取 `kinematics.<from>`；来源字段是 `kinematics.` 加 `from` 的第一段，比如 `rotate_to_heading.min_angle` → `kinematics.rotate_to_heading` |
| `reverse_cap` | `key` | cmd_gate 的 `min_vx`（只有阿克曼车） |
| `mapping_save` | `dir_key` | `MAPPING_LIO_MAP` 加 `save_map_dir`；`owned=False`：今天这几个键是渲染时直接覆盖，不受保护 |
| `sensor_mount` | `slot, key` | **新**：绑定实例的 `mount`，写成 `{xyz, rpy}`；P1a 只写函数和单元测试，没有核心描述用它 |
| `sensor_params` | `slot, key` | **新**：绑定实例的 `params` |

**整份生成**（`config.build`）：
- `BUILDS = {"cloud_to_scan": render_configs._render_cloud_to_scan}`，签名 `(robot, site)`。
- `sim2d.json` 不属于任何模块：装配配置时照今天，由 `render_configs._render_sim2d` 生成。

- [ ] **Step 1: 写失败的测试**

```python
PROFILES = [("tracer_mini", "garage_20261121"), ("hunter_se", "area_3p2x4p6_20261127"), ("ref_ackermann", "sim_box_3p2x4p6")]

@pytest.mark.parametrize("robot,site", PROFILES)
def test_named_derivations_reproduce_todays_lists(robot, site):
    r, s = load_profiles(REPO, robot, site)
    ctx = legacy_ctx(r, s, REPO)          # assemble.legacy_ctx 在任务 8 才有；这里在测试里拼一个 Ctx
    want = {name: fn(r, s, {"lidar_driver": ctx["drivers"]["lidar"]}) for name, fn in rc._DERIVE.items()}
    got = {name: [(p, v, f) for p, v, f, _ in sum((run_derive(e, ctx, name) for e in ENTRIES[name]), [])]
           for name in want}
    assert got == want        # ENTRIES：每个旧模块对应的派生列表，就是任务 7 描述里要写的那几项

def test_kinematics_field_names_the_top_level_field(): ...     # from: rotate_to_heading.min_angle -> "kinematics.rotate_to_heading"
def test_mapping_save_is_not_owned(): ...
def test_sensor_mount_follows_the_binding(): ...               # bindings {"lidar3d": "lidar"} -> robot sensors.lidar.mount
def test_unknown_derive_or_param_is_an_error(): ...            # ProfileError 写明名字和允许的参数
```

  `ENTRIES` 写在测试文件里，就是每个模块的派生列表，任务 7 的描述照抄。
- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现 `derive.py`，打开 `modules.py` 里那一条检查。**
- [ ] **Step 4: 跑 `test_derive.py` 和 `test_modules.py`，确认全过。**
- [ ] **Step 5: 提交** `feat(modules): named derivations (the per-module _DERIVE split into referable entries)`

---

### Task 6: 接线和安全检查

**Files:**
- Create: `tools/profile/profile_lib/wiring.py`
- Test: `tools/profile/tests/test_wiring.py`

**Interfaces:**
- Consumes: `Module`（任务 4），`type_accepts`（任务 2）。
- Produces：

```python
Port = namedtuple("Port", "source type module")         # source = "<node>/<output>"
def collect_ports(modules: list[Module], instances: dict[str, Module], bindings: dict[str, str]) -> dict[str, Port]
    # 角色端口 + 传感器槽位端口 "sensor.<slot>.<输出>"；同一端口两个生产者 -> ProfileError（规则 4）
def resolve_inputs(m: Module, node: dict, ports: dict[str, Port], flow: str) -> dict[str, str | dict]
    # {port:} -> "节点/输出" 或 {source, queue_size}；不在 flows 里的输入去掉；
    # optional 且没有生产者 -> 去掉；不是 optional 也没有生产者 -> ProfileError；类型不在 accepts -> ProfileError
def check_safety(nodes: list[dict], roles: dict[str, str], chassis_id: str, ports: dict[str, Port]) -> None
    # roles: 节点 id -> 角色；规则 1、2 的结构检查，见下
```

**`check_safety` 的规则：**
1. 底盘节点的 `cmd_vel`、`arm`、`estop` 只能分别来自 `cmd_gate/cmd_vel`、`navcmd/arm`、`navcmd/estop`。
2. 别的节点都不能消费 `cmd_gate/cmd_vel`、`navcmd/arm`、`navcmd/estop`。
3. cmd_gate 的 `cmd_vel` 输入必须来自 `tracker.cmd_vel` 端口的生产者。
4. 违反时报错：`<文件>: nodes.<id>.inputs.<名>: <来源> -- safety rule <n> (docs/NAV_MODULES.md): ...`。

- [ ] **Step 1: 写失败的测试**（每个用例用几行字典拼出合成描述）

```python
def test_port_resolves_to_node_output(): ...
def test_type_mismatch_names_module_port_and_types(): ...      # 消息里有模块文件、输入名、产生的类型、accepts
def test_optional_input_without_producer_is_dropped(): ...
def test_optional_does_not_excuse_a_type_mismatch(): ...       # 规格 12.1：有生产者但类型不对仍然报错
def test_required_input_without_producer_is_an_error(): ...
def test_input_outside_its_flows_is_not_wired(): ...
def test_two_producers_of_one_port_is_an_error(): ...
@pytest.mark.parametrize("case", ["module_feeds_chassis_cmd_vel", "module_reads_navcmd_arm",
                                  "gate_cmd_vel_not_from_tracker", "chassis_arm_not_from_navcmd"])
def test_safety_rules(case): ...                                # 每种都 ProfileError，消息里有 "safety rule"
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现 `wiring.py`。**
- [ ] **Step 4: 跑，确认通过。**
- [ ] **Step 5: 提交** `feat(modules): port wiring, type checks and safety rules`

---

### Task 7: 核心模块和骨干的描述

**Files:**
- Create:
  - 模块：`modules/_catalog/lio3d_hdl.yaml`、`super_lio_map.yaml`、`cloud_to_scan.yaml`、`astar_planner.yaml`、`hybrid_astar.yaml`、`pure_pursuit.yaml`；
  - 骨干：`modules/_catalog/spine/navcmd.yaml`、`goal_resume.yaml`、`cmd_gate.yaml`、`nav_logger.yaml`。
- Test: `tools/profile/tests/test_catalog.py`

**Interfaces:**
- Consumes: `load_module`（任务 4），`DERIVES`（任务 5）。
- Produces: 下面的角色、端口和调参名，任务 8、9 照着用。

| 描述 | 角色 / 流程 | 节点 | 提供的端口 |
|---|---|---|---|
| `lio3d_hdl` | localization，nav + localization | super_lio, hdl, pose_fuser, loc_refine, loc_trust | `localization.pose`（pose_fuser/map_base）、`.trust`（loc_trust/status）、`.state`（loc_refine/state）、`.map_odom`（pose_fuser/map_odom）、`odom.lio`（super_lio/odom）、`cloud.body`（super_lio/cloud_body，`cloud.XYZI/v1`）、`viz.cloud`（同上） |
| `super_lio_map` | mapper，mapping | super_lio（没有 restart_policy；args `@GEN@/super_lio_mapping.yaml`） | `odom.lio` |
| `cloud_to_scan` | obstacle，nav | cloud_to_scan | `obstacle.scan`（`scan.base/v1`）；输入 `cloud: {port: cloud.body, accepts: [cloud.XYZI/v1], queue_size: 4}` |
| `astar_planner` / `hybrid_astar` | path_source，nav | 节点 id 都是 `astar_planner` | `path_source.path`（`path/v1`）、`viz.costmap`（`grid.costmap/v1`） |
| `pure_pursuit` | tracker，nav | pure_pursuit | `tracker.cmd_vel`、`tracker.goal_status` |
| `spine/navcmd` | spine.navcmd，nav + localization | navcmd | `task.initialpose`、`navcmd.goal`、`navcmd.arm`、`navcmd.estop`、`navcmd.cancel_request` |
| `spine/goal_resume` | spine.resume，nav | goal_resume | `task.goal` |
| `spine/cmd_gate` | spine.gate，nav | cmd_gate | `gate.cmd_vel`、`gate.state`、`gate.cancel` |
| `spine/nav_logger` | spine.logger，三个流程 | nav_logger（path 写 `@NAV_LOGGER@`） | 无 |

**写法规则：**
- **节点块从今天的模板一行一行搬过来，** 键的顺序、输入的顺序都不变：
  - 外部来源改写成 `{port: ..., accepts: [...]}`；
  - 模块内部的来源照写 `节点/输出`；
  - `@LIDAR@/pointcloud` → `{port: sensor.lidar3d.cloud, accepts: [cloud.MID360/v1, cloud.XYZITRR/v1]}`；
  - `@IMU@/imu` → `{port: sensor.imu.imu, accepts: [imu/v1]}`；
  - `@CHASSIS@/state` → `{port: chassis.state, accepts: [chassis.state/v1]}`。
- **每个 `accepts` 都要在源码里核一下**，在描述里用注释写出处，比如 super_lio 引 `super_lio_dora_node.cpp:104-114`。hdl 要看它的 `scan_matching.input_format` 实际支持哪几种。核不到就只写今天实际接的那一种。
- **骨干节点之间照写 `节点/输出`。**
- **navcmd 的输入：** `goal_status`、`gate`、`chassis` 写 `flows: [nav]`。
- **nav_logger 的输入：** 只写骨干自己的那些（决定 3），在 nav 和 localization 流程里的范围照今天两个模板：
  - `gate_state, gate_cmd, cancel, chassis_state, goal, goal_status, cmd_goal, cmd_arm, cmd_estop`：`flows: [nav]`；
  - `cmd_initialpose`：`flows: [nav, localization]`。
- **`lio3d_hdl` 的 `observe`：** 按决定 3、照今天的顺序写 `refine_state: localization.state, refine_initialpose: loc_refine/initialpose, trust: localization.trust, map_base: localization.pose, hdl_pose: hdl/pose, lio_odom: super_lio/odom`。
- **`super_lio_map` 的 `observe`：** `lio_odom: super_lio/odom`。
- **`config`：** 用任务 5 测试里的 `ENTRIES`，键照决定 4，`gen` 照 `render_configs._MODULES`。
  - `lio3d_hdl` 有 `hdl`、`super_lio`、`loc_refine`、`loc_trust`；
  - `spine/goal_resume` 有 `goal_resume`；`spine/cmd_gate` 有 `cmd_gate`；
  - `cloud_to_scan` 写 `{node: cloud_to_scan, gen: cloud_to_scan.json, build: cloud_to_scan}`；
  - `super_lio_map` 写 `super_lio: {node: super_lio, gen: super_lio_mapping.yaml, default: <super_lio 默认文件>, derive: [<lio_imu_extrinsics 那一项>, {mapping_save: {dir_key: [lio.map.save_map_dir]}}]}`。
- **`requires`：**
  - `lio3d_hdl` 写 `slots: [lidar3d, imu]`，`site: [pcd, grid_yaml]`；
  - `super_lio_map` 写 `slots: [lidar3d, imu]`，`site: []`。

- [ ] **Step 1: 写失败的测试**

```python
CATALOG = ["lio3d_hdl", "super_lio_map", "cloud_to_scan", "astar_planner", "hybrid_astar", "pure_pursuit",
           "navcmd", "goal_resume", "cmd_gate", "nav_logger"]

@pytest.mark.parametrize("name", CATALOG)
def test_catalog_description_loads(name):
    m = load_module(Layout(REPO), name, load_types([REPO]))
    assert m["module"] == name

def test_spine_is_fixed_and_core_only():
    for name in ("navcmd", "goal_resume", "cmd_gate", "nav_logger"):
        m = load_module(Layout(REPO), name, load_types([REPO]))
        assert m["role"].startswith("spine.") and m["fixed"] is True

def test_template_node_ids_are_all_described():
    ids = {n["id"] for name in CATALOG for n in load_module(Layout(REPO), name, load_types([REPO]))["nodes"]}
    tmpl = yaml.safe_load(render_dataflow(*load_profiles(REPO, "tracer_mini", "garage_20261121"), REPO))
    assert {n["id"] for n in tmpl["nodes"]} - {"livox", "tracer"} <= ids
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 写十份描述。** 节点块从 `dataflow_common.yml`、`dataflow_localization.yml`、`dataflow_mapping.yml` 搬，每个外部来源都改成端口写法。
- [ ] **Step 4: 跑，确认通过。**
- [ ] **Step 5: 提交** `feat(modules): the core's nodes as module descriptions (modules/_catalog)`

---

### Task 8: 按描述装配数据流

**Files:**
- Create: `tools/profile/profile_lib/assemble.py`
- Test: `tools/profile/tests/test_assemble_dataflow.py`

**Interfaces:**
- Consumes：任务 2、4–7；`render_dataflow` 里的 `check_names`、`load_drivers`、`_node_block`、`node_path`、`_check_graph`、`nav_api_node`、`nav_logger_path`、`nav_log_dir`、`nav_logger_env`、`NAV_LOGGER_PATH`、`GEN_DIR`、`FLOWS`；`render_configs` 里的 `planner_for`、`check_imu_source`、`check_abs_dir`。
- Produces：

```python
ORDER = ("sensor", "localization", "mapper", "obstacle", "spine.navcmd", "spine.resume", "path_source", "tracker",
         "spine.gate", "chassis", "spine.logger", "spine.gateway")
FLOW_ROLES = {"nav": {"sensor", "localization", "obstacle", "spine.navcmd", "spine.resume", "path_source", "tracker",
                      "spine.gate", "chassis", "spine.logger", "spine.gateway"},
              "localization": {"sensor", "localization", "spine.navcmd", "spine.logger"},
              "mapping": {"sensor", "mapper", "spine.logger"}}
LOGGER_ROLE_PORTS = {"localization.state": "refine_state", "localization.trust": "trust", "localization.pose": "map_base"}
def default_pipeline(robot) -> dict[str, str]
    # localization: lio3d_hdl；mapper: super_lio_map；obstacle: cloud_to_scan；tracker: pure_pursuit；
    # path_source: 按 planner_for 的规则，差速车 astar_planner，阿克曼车 hybrid_astar
def legacy_instances(robot, layout) -> tuple[dict[str, Module], dict[str, str]]   # (实例名 -> 模块, 槽位 -> 实例名)
def legacy_ctx(robot, site, layout, flow="nav", map_dir=None) -> derive.Ctx
def assemble_dataflow(robot, site, repo, flow="nav", map_dir=None, log_dir=None, pipeline=None) -> str
```

**`assemble_dataflow` 的步骤**（规格第 10 节，限 P1a 的范围）：
1. **前置检查照今天 `render_dataflow` 的顺序：** 流程合法、`check_names`、驱动已实现、mapping 没有 site、`check_abs_dir`。错误信息要一样，好让 P1b 直接换过去。
2. **定实例和绑定：** `legacy_instances`。
   - 实例：`lidar` 来自 `sensors.lidar.driver`；有 `sensors.imu` 时加一个 `imu`。
   - 槽位：`lidar3d` → `lidar`。`imu` → 有单独的 IMU 用 `imu`，没有就用 `lidar`；没有单独 IMU、雷达也没有 imu 输出时，调 `check_imu_source` 报今天那条错。
   - 底盘：nav 流程才有，来自 `chassis.driver`，节点 id 是 `chassis.node_id`。
3. **选模块：** 按 `FLOW_ROLES[flow]` 和 `pipeline or default_pipeline(robot)`，再加上流程里有的骨干。模块的 `flows` 不含这个流程时报错。检查 `requires.slots` 都已绑定。
4. **展开节点块：** `collect_ports`，对每个节点 `resolve_inputs`，填占位符：`@GEN@`、`@ROBOT_ID@`、`@MAP_PCD@`、`@NAV_LOGGER@`，用法照今天。
   - 路径：核心描述里 `../../` 开头的，工作区渲染时改成绝对路径，照 `_absolute_template_line`；
   - 包里的描述照 `node_path`；
   - 旧驱动的节点块照今天 `_node_block` 加 `_placed`。
5. **骨干的特例：**
   - nav_logger 的输入：先按 `ORDER` 收集各模块的 `observe`。`observe` 的值是端口名时，解析成来源；值是 `节点/输出` 时照写。定位或建图模块没在 `observe` 里列出的 `LOGGER_ROLE_PORTS`，补在后面。然后接骨干自己的输入。
   - nav_logger 的 env：mapping 流程写 `NAV_LOG_DIR: <map_dir>/log`；另外两个流程用 `nav_logger_env(log_dir or nav_log_dir(robot))`，空就不写。
   - path：nav 流程用 `nav_logger_path(robot)`，另外两个用 `NAV_LOGGER_PATH`；工作区渲染时用绝对路径。
   - 网关：`nav_api_node(robot, layout)`，空就不写。
6. **排顺序，输出文本：** 按 `ORDER` 排节点，同一角色里照描述的顺序。节点文本用 `emit_node`，写法同 `render_dataflow._emit_node`，只是引号按决定 2。最后 `_check_graph`，再 `check_safety`。
7. **横幅：** 照 `render_dataflow` 的横幅，把"模板"那一行换成列出用到的描述文件。

- [ ] **Step 1: 写失败的测试**

```python
def _cases():
    d = os.environ.get("NAV_TEST_PACKAGES_DIR")
    return tree_cases() + (package_cases(d) if d else [])

@pytest.mark.parametrize("case", _cases(), ids=str)
def test_assembled_equals_template_render(case, tmp_path):
    want, got = render_both(REPO, case, tmp_path)    # 测试里的小函数：同一组输入分别调 render_dataflow 和 assemble_dataflow
    if isinstance(want, ProfileError):
        assert isinstance(got, ProfileError), got     # 今天报错的，装配器也报错
    else:
        assert strip_comments(got) == strip_comments(want)

def test_lidar_without_imu_needs_separate_imu(): ...     # 把 sensor_rig_helios_wit 的 sensors.imu 去掉 -> 和 render_dataflow 同一条错
def test_mapping_super_lio_has_no_restart_policy(): ...
def test_localization_navcmd_has_only_status_inputs(): ...   # 输入恰好是 tick、pose、trust
def test_unknown_pipeline_module_is_an_error(): ...          # pipeline={"localization": "nope"} -> ProfileError 写明 pipeline.localization
def test_wrong_role_in_pipeline_is_an_error(): ...           # pipeline={"localization": "pure_pursuit"}
def test_assembler_writes_nothing(tmp_path, monkeypatch): ...   # 只返回文本，不写文件、不读 os.environ
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现 `assemble.py` 的数据流部分。** 先让 `tracer_mini × nav` 逐字一致，再扩到整个矩阵。不一致时用 `difflib.unified_diff` 打出来，看是哪一行。
- [ ] **Step 4: 跑这个测试，带上包再跑一次**

```bash
python3 -m pytest -q tools/profile/tests/test_assemble_dataflow.py
NAV_TEST_PACKAGES_DIR=~/nvme/dora-lab/tracer_node python3 -m pytest -q tools/profile/tests/test_assemble_dataflow.py
```

期望：第一次 15 个矩阵用例加 6 个单项全部 PASS；第二次再加 6 个包的用例，全部 PASS。

- [ ] **Step 5: 提交** `feat(modules): assemble the dataflow from descriptions (equal to the template render, all flows)`

---

### Task 9: 按描述装配配置，派生键的保护

**Files:**
- Modify: `tools/profile/profile_lib/assemble.py`（加配置部分）
- Test: `tools/profile/tests/test_assemble_configs.py`

**Interfaces:**
- Consumes：任务 5、7、8；`render_configs` 的 `_read`、`_ros_params`、`_merge`、`_apply`、`_comment`、`_render_driver`、`_render_sim2d`、`_PLANNERS`、`_MODULES`。
- Produces：

```python
def assemble_configs(robot, site, env, repo, flow="nav", map_dir=None, pipeline=None) -> dict[str, dict]
```

**规则：**
- **nav 和 localization 两个流程，配置一样：** 都用 nav 流程选中的模块，因为今天 localization 写的就是 nav 那一套。
  - 每个配置项：读默认文件 → `_merge` 档案的 `modules.<调参名>`，受保护的键就是派生里 `owned` 的那些 → 按顺序应用派生 → `_comment`。
  - `build:` 的项调 `derive.BUILDS`。
  - 然后是各驱动的 `_render_driver`，最后 `sim2d.json`。
- **mapping：** 用 mapper 模块的配置，加上传感器驱动的配置。
- **`modules.<名>` 不是任何选中模块的调参名时报错：**
  - 名字属于另一个规划器时，用今天那条专门的消息（"this robot's planner is ..."）；
  - 别的照今天：`unknown module (known: ...)`，`known` 列出选中模块的全部调参名。

- [ ] **Step 1: 写失败的测试**

```python
@pytest.mark.parametrize("case", _cases(), ids=str)
def test_assembled_configs_equal_render_configs(case, tmp_path): ...   # 文件集合相同，每个 dict 相同；今天报错的也报错

def test_every_derived_key_is_protected():
    # 规格 8.3 节：每个核心描述里每个 owned 的派生键，在 modules.<调参名> 里调它，都必须报错
    robot, site = load_profiles(REPO, "tracer_mini", "garage_20261121")
    for key, path, field in owned_keys(Layout(REPO), robot, site):        # 测试里的辅助函数：遍历选中模块的派生
        r = copy.deepcopy(robot)
        r["modules"][key] = nested(path, 0.123)
        with pytest.raises(ProfileError, match="is derived from the profile; set"):
            assemble_configs(r, site, {}, REPO)

@pytest.mark.parametrize("patch,field,instead", PINNED)   # 照抄 test_golden_configs.py 的 test_override_of_a_derived_key_is_an_error 参数
def test_pinned_override_messages(patch, field, instead): ...
def test_tuning_the_other_planner_is_the_planner_message(): ...
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现 `assemble_configs`。**
- [ ] **Step 4: 跑，带包和不带包各一次，确认全过。**
- [ ] **Step 5: 提交** `feat(modules): assemble node configs from descriptions; every derived key protected`

---

### Task 10: 录制节点和回放工具

**Files:**
- Create: `tools/conformance/navrec.py`, `tools/conformance/nodes/recorder.py`, `tools/conformance/nodes/replay.py`
- Test: `tools/conformance/tests/test_navrec.py`, `tools/conformance/tests/test_recorder_replay.py`

**Interfaces:**
- Consumes: `load_types`（任务 2），读 `stamp` 规则。
- Produces：

```python
MAGIC = b"NAVREC1\n"
Record = namedtuple("Record", "t name data")
def write_records(path: str, meta: dict, records: Iterable[Record]) -> None
class Writer:   # 录制节点用：逐条追加，每 1 s flush 一次
    def __init__(self, path: str, meta: dict); def add(self, t: float, name: str, data: bytes); def close(self)
def read_records(path: str) -> tuple[dict, list[Record]]    # 文件截断时，丢掉最后半条，并在 meta 里记 "truncated": true
def shift_stamp(data: bytes, type_entry: dict | None, offset: float) -> bytes
    # 只处理 clock == "mono" 的类型：二进制改 binary_f64_at 那 8 个字节；JSON 改点分路径上的数（字段缺了就原样返回）
def replay_schedule(records, t_now: float) -> list[tuple[float, Record]]   # (发送时刻, 记录)；偏移 = t_now - 第一条的 t
```

**节点：**
- **`recorder.py`：**
  - env `NAVREC_OUT`（文件路径），可选 `NAVREC_TYPES`：JSON，`{输入名: 类型}`，写进 meta。
  - 每个输入事件记 `time.monotonic()` 和原始字节；收到 Stop 时关文件。
- **`replay.py`：**
  - env `NAVREC_IN`、`NAVREC_TYPES`；输出名就是记录的 name。
  - 输入 `tick: dora/timer/millis/5`：每个 tick 把到时的记录发出去，发之前按类型平移时间戳。
  - 全部发完以后，发一条输出 `done`。

- [ ] **Step 1: 写失败的测试**

```python
def test_roundtrip(tmp_path):
    write_records(p, {"ports": {"scan": "scan.sensor/v1"}}, [Record(10.0, "scan", b"\x00" * 44), Record(10.1, "odom", b"{}")])
    meta, recs = read_records(p)
    assert meta["ports"] == {"scan": "scan.sensor/v1"} and [r.name for r in recs] == ["scan", "odom"]

def test_truncated_tail_is_dropped(tmp_path): ...
def test_replay_shifts_mono_stamps_only():
    types = load_types([REPO])
    scan = struct.pack("<dd", 100.0, 0.1) + b"\x00" * 28
    assert struct.unpack_from("<d", shift_stamp(scan, types["scan.sensor/v1"], 5.0))[0] == 105.0
    odom = json.dumps({"header": {"timestamp": 1.0, "stamp_mono": 100.0}}).encode()
    out = json.loads(shift_stamp(odom, types["odom.wheel/v2"], 5.0))
    assert out["header"] == {"timestamp": 1.0, "stamp_mono": 105.0}      # proc 时钟的 timestamp 不动
    assert shift_stamp(odom, types["odom.wheel/v1"], 5.0) == odom
def test_schedule_keeps_relative_timing(): ...

# test_recorder_replay.py：真跑 dora（dora_util.start / stop）
def test_record_then_replay_reproduces_bytes_and_spacing(tmp_path):
    # 数据流 1：一个 Python 源节点每 50 ms 发 20 条带编号的字节 -> recorder
    # 数据流 2：replay -> recorder（第二个文件）
    # 断言：两份文件的 name、data 一样；相邻间隔差 < 20 ms
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现三个文件。** 节点写法照 `tools/conformance/nodes/state_monitor.py`；数据流测试里的源节点放在 `tools/conformance/tests/fixtures/` 下。
- [ ] **Step 4: 跑**
  - 命令：`python3 -m pytest -q tools/conformance/tests/test_navrec.py tools/conformance/tests/test_recorder_replay.py`
  - 期望：全部 PASS。数据流测试大约 10 s。
- [ ] **Step 5: 提交** `feat(conformance): navrec recorder and replay (raw bytes, mono stamps shifted on replay)`

---

### Task 11: L0 `static.no_ros`

**Files:**
- Create: `tools/conformance/conflib/no_ros.py`
- Modify: `tools/conformance/conflib/static_checks.py`：在 `run_static` 的 `static.render` 之后**追加**一项；`docs/ROBOT_KIT.md`：在 L0 检查表加一行
- Test: `tools/conformance/tests/test_no_ros.py`

**Interfaces:**
- Produces：

```python
ROS_PREFIX = "/opt/ros"
def check_no_ros(dataflow: dict, apps_dir: str, cmake_caches: list[str], run=subprocess.run) -> tuple[list[str], list[str]]
    # (问题, 没编出来的节点)。逐个节点：
    #   path 是 .py：读文件，匹配 ^\s*(import|from)\s+(rclpy|rospy)\b
    #   否则当可执行文件：ldd 输出里有 /opt/ros，或者 readelf -d 的 RPATH / RUNPATH 里有 /opt/ros -> 问题
    #   文件不存在 -> 记进"没编出来"，不算问题
    #   env 的键匹配 ^(ROS_|AMENT_) -> 问题
    # 每个 cmake_caches 文件里出现 /opt/ros -> 问题
```

**`run_static` 里的结果：**
- `static.no_ros`：有问题时 FAIL，证据列出每个问题；没有问题时 PASS，证据写"N 个节点，M 个没编出来"。
- `cmake_caches`：渲染用了包时，取包根下每个 `build*/CMakeCache.txt`；核心自己的缓存不查，规格 11.1 只要求包的。

- [ ] **Step 1: 写失败的测试**（`run` 注入假的 ldd 和 readelf 输出）

```python
def test_binary_linking_opt_ros_is_a_problem(tmp_path): ...   # 假 ldd 输出 "librclcpp.so => /opt/ros/humble/lib/librclcpp.so"
def test_runpath_into_opt_ros_is_a_problem(tmp_path): ...
def test_python_node_importing_rclpy_is_a_problem(tmp_path): ...
def test_ros_env_var_is_a_problem(): ...
def test_missing_binary_is_listed_not_failed(tmp_path): ...
def test_package_cmake_cache_with_opt_ros_is_a_problem(tmp_path): ...
def test_tracer_render_passes_on_this_tree():   # 真的 ldd：编译以后才有意义；没有 build/ 时 skip，并写明原因
    ...
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现 `no_ros.py`，在 `run_static` 里追加，在 `ROBOT_KIT.md` 写一行说明。**
- [ ] **Step 4: 跑 `test_no_ros.py`、`test_static.py`，确认通过。**
  - 如果 `test_static.py` 里有检查 L0 项数的断言，把数加一，并在提交说明里写明。
- [ ] **Step 5: 提交** `feat(conformance): L0 static.no_ros (no /opt/ros in nodes, env or package build caches)`

---

### Task 12: 整体验证

**Files:**
- Create: `~/nvme/dora-lab/tmp/validate_modules.sh`（从 `validate_review.sh` 复制；`R` 改成本工作区，加 `render_matrix` 两步）

- [ ] **Step 0: 记下 `fd24411` 上两个包的 L2 结果，作为对照。**
  - 实验工作区 `~/nvme/dora-lab/tmp/DORA_NAV-hunter` 在 `fd24411` 上，开始前先用 `git -C ... rev-parse --short HEAD` 核对。
  - 用 `pkg_l2_only.sh` 的写法，对两个包各跑一次 L2，记下 PASS、FAIL、SKIP 的数目。
  - Tracer 包上次是 63 PASS / 0 FAIL / 0 SKIP；Hunter 包在 Orin 上没跑过，以这次的结果为准。

- [ ] **Step 1: 编译本工作区**（第一次，大约 20 分钟）

```bash
cd ~/nvme/dora-lab/tmp/DORA_NAV-modules
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=$HOME/dora-lab/deps/install \
      -DDORA_ROOT=$HOME/dora-lab/deps/install/dora -DCHASSIS_EXCLUDE=dora_mickrobot
cmake --build build -j8
```

  期望：编译通过。CMake 参数照 `DORA_NAV-hunter/build/CMakeCache.txt`，不同的地方要说明。

- [ ] **Step 2: 跑全套**（vcan0 先建好；不和别的 vcan 测试同时跑）

```bash
TAG=p1a NAV_TEST_PACKAGES_DIR=~/nvme/dora-lab/tracer_node bash ~/nvme/dora-lab/tmp/validate_modules.sh
cat ~/nvme/dora-lab/tmp/validate_p1a/summary.txt
```

期望：

| 项 | 期望 |
|---|---|
| ctest | 全过，数目和 `fd24411` 一样（466），因为 P1a 没加 C++ |
| pytest | 全过；新测试都计入；包相关的用例在带了 `NAV_TEST_PACKAGES_DIR` 时 PASS |
| apps/common | 全过 |
| Tracer L2、ref L2 | 0 FAIL；PASS 各比 `fd24411` 多 1 项，就是 `static.no_ros` |
| 两个包的 L2 | 和 Step 0 一样，只多 `static.no_ros` 一项 PASS |
| selftest | 24/24 |
| `render_matrix compare` | 基准和现在的渲染一个文件都不差，树内和两个包都是 |

- [ ] **Step 3: 核对核心里没有外部模块的名字**
  - 命令：`git grep -il cartographer -- ':!docs/superpowers'`
  - 期望：没有输出。
- [ ] **Step 4: 写结果**
  - 写 `~/nvme/dora-lab/tmp/validate_p1a/SUMMARY.md`（中文，每项的数目和日志位置）；
  - 在本计划末尾加"执行记录"一节，写明每个任务的提交号。
- [ ] **Step 5: 提交** `docs(plan): P1a done -- validation record`。**不推送**，把结果报给用户，问要不要推 `feature/nav-modules`。

---

## P1a 之后（不在本计划里，记在这里免得漏）

- **P1b**（Xavier 推计划 4 阶段 1 之后，先变基）：
  - `render.py` 换成装配器；档案的 `pipeline` 和 `sensors` 表、场地资源表；
  - 几个包一起用；黑匣子、Studio 桥、L4 改成按角色绑定；
  - L0 的 `static.modules`、`static.types`、`static.safety_wiring`；
  - 包里的类型要带前缀（任务 2 的 xfail）；
  - 旧的底盘驱动描述要能声明 `odom` 是 v2：Tracer 2D 变体要用。
- **P2：** sim2d 的 `scan_sensor` 和 v2 `odom`、`sim_truth`、L2 按描述装配、L1-loc 套件、`scan_to_base`、`fake_rplidar`；树内 C++ Tracer 节点加 `stamp_mono`。

---

## 执行记录

2026-11-29 在 Orin 上执行，分支 `feature/nav-modules`，`fd24411..07ee977`（计划提交 `90a0c5f` 之后）。

| 任务 | 提交 |
|---|---|
| 1 测试矩阵和基准渲染 | `644b99d`、`6bf8637` |
| 2 端口类型注册表 | `c66726f`、`34dadef` |
| 3 契约文档 | `33dc8d3` |
| 4 模块描述的加载和检查 | `8fbb745`、`5b225e1` |
| 5 有名字的派生 | `e890512`、`2ce4e03` |
| 6 接线和安全检查 | `660c4b9`、`cb17e2d` |
| 7 核心模块和骨干的描述 | `fd58c12` |
| 8 按描述装配数据流 | `5981bab` |
| 9 按描述装配配置、派生键保护 | `91dd187` |
| 10 录制节点和回放工具 | `9d7e8a4` |
| 11 L0 `static.no_ros` | `193cb93`、`07ee977` |
| 12 整体验证 | 本提交 |

验证（任务 12，详见 `~/nvme/dora-lab/tmp/validate_p1a/SUMMARY.md`）：

- ctest 466/466；pytest 1617 passed、1 xfailed；apps/common 85 passed。
- `render_matrix compare`：树内对 `tests/render_baseline/fd24411` 和两个包对 fd24411 实跑快照，都是 same。
- Tracer L2 65 PASS、ref L2 67 PASS、Tracer 包 L2 64 PASS，都是 0 FAIL / 0 SKIP，比 fd24411（64、66、63）各多 `static.no_ros` 一项。
- selftest 24/24。
- Hunter 包 L2 在 Orin 上跑不了（站点的 map.pcd 路径不在这台机器上），fd24411 上同样，不是回归。
- `git grep -il cartographer -- ':!docs/superpowers'` 只命中断言文档里没有该名字的那个测试。
