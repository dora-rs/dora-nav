# 导航模块化 P1b：渲染器换成按描述装配，档案的新字段，几个包一起用 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `render.py` 改用 P1a 的装配器。档案多出 `sensors:` 表、`pipeline:`、场地资源表和版本化地图包，可以同时用几个包，Studio 桥按角色端口取来源，补齐 L0 的模块、类型、安全接线、地图包四项检查。所有现有机器人和包的渲染，除了注释和 render id，一个字都不变。

**Architecture:**
- 装配器（`profile_lib/assemble.py`）成为唯一的渲染路径。`render_dataflow.render_dataflow`、`render_configs.render_configs` 和 `render_mapping_configs` 保留成薄的转发层，因为别的代码 import 它们。
- 三个数据流模板删掉。
- 先在 P1a 的基础上跟上计划 4（任务 1），再推广到新档案（任务 2–5），再切换（任务 6）。
- 每一步都用渲染矩阵对着计划 4 之后的基准做逐字比较。

**Tech Stack:** Python 3.10，PyYAML，pytest；dora-rs 1.1.0。

**Spec:** `docs/superpowers/specs/2026-11-29-nav-modules-design.md`（批准）：第 14 节 P1b 那一行，以及 8.1a、8.3–8.5、9、10、11.1、12.1（地图包）。P1a 计划 `docs/superpowers/plans/2026-11-29-nav-modules-p1a.md` 的决定 1–9 继续有效。

## Global Constraints

- **工作区：** `~/nvme/dora-lab/tmp/DORA_NAV-modules`，分支 `feature/nav-modules`。2026-11-30 已经在本地变基到 `private/feature/hunter-se` 的 `fac091d`（计划 4 收尾）。变基前的头是标签 `p1a-pre-rebase`（`b1a83d9`）。
  - **推送：** 远端 `feature/nav-modules` 和 PR #1 要强推，必须用户点头。不推 `feature/hunter-se`。
- **计划 4 已经合进来**，所以 P1b 可以改 `render_dataflow.py`、`render_configs.py`、`schema.py`。
  - 开工前和每个任务提交前，都 `git fetch private` 看 `feature/hunter-se` 有没有新提交。有的话停下来报告，不要自己合。
- **Tracer 行为不变：** golden、Tracer L2、selftest 照过。L4 读的黑匣子输入名（`trust`、`refine_state`、`map_base`）不变。
- **渲染一致：** 5 个树内机器人 × 3 个流程，加两个包，渲染除了注释和 render id 一字不差。基准是 `fac091d` 上用旧渲染器生成的快照（任务 1）。
- **兼容：** 现有的 `robot.yaml`、`site.yaml`、`kit.yaml`、`robots/_drivers/*.yaml` 和两个树外包，都不改就照样能用。
- **没有 ROS；** 核心代码和核心文档里不出现树外模块的名字（`git grep -il cartographer -- ':!docs/superpowers' ':!tools/profile/tests/test_contract_docs.py'` 为空）。
- **测试只用仿真和 vcan0。**
  - 起 dora 数据流、或者用 vcan0 的测试，不和 P3 那边的同类测试同时跑。
  - 不停 `tracer-nav`，不执行 `dora destroy`、`down`、`up`。
  - 不打开串口和 CAN 设备。
- **Git：**
  - 只 `git add` 明确的路径，不用 `-f`、`-A`、`.`。
  - 身份：`A=$(git log -1 --format=%an 831fe26); E=$(git log -1 --format=%ae 831fe26); git -c user.name="$A" -c user.email="$E" commit ...`，说明最后一行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。
- **错误信息格式照旧：** `<文件>: <字段>: <原因>`，抛 `ProfileError`，不能漏出 `KeyError` 或 `TypeError`。

## 我替用户做的决定（交计划时列给用户）

1. **基准换成 `tests/render_baseline/fac091d/`：** 用变基后、切换前的旧渲染器生成，删掉 `fd24411` 那一份。之后每个任务都对它比较。
2. **`sensors:` 变成按名字的表。**
   - 名字 `lidar` 和 `imu` 保留今天的专用字段：`imu_in_lidar`、`imu_accel_unit`、`network`、`accel_unit`。
   - 别的名字用通用格式 `{driver, mount, params}`。
   - `sensors.lidar` 不再必填；选中的模块需要哪些槽位，就必须绑上哪些。
3. **新格式的驱动描述**（顶层有 `module:` 键，比如 `rplidar_a2m8.yaml`）照样放在 `robots/_drivers/`，用 `check_module` 检查。旧格式照走 `module_from_driver`。
   - `@SELF@` 展开成实例名；`self.<字段>` 取 `sensors.<实例>.<字段>`。
4. **版本化地图包是通用机制。** 模块描述多一个字段 `bundles: {<资源类型>: {files: [...], provides: {grid_yaml: <文件名>}}}`。
   - 场地里写 `map: {<资源类型>: <目录>/current}`。
   - 渲染器只解析一次 `current`，按 `manifest.yaml` 核对 sha256，把版本目录的绝对路径写进所有配置，占位符是 `@MAP_<资源类型大写>@`。
   - 场地没写 `grid_yaml` 时，从包里 `provides.grid_yaml` 指的那个文件取。
   - 核心代码里不出现任何具体的资源类型名。
5. **几个包：**
   - `Layout(core, package=None, workspace=None)`：`package` 可以是一个路径，也可以是一个列表。
   - 新属性 `packages`（tuple）；`package` 保留，等于第一个包，没有包时是 `None`。
   - `render.py` 和 `run.py` 的 `--package` 可以写多次，按给出的顺序查找，最后查核心。
   - 报告的 `package_provenance` 改成每个包一项的列表；只有一个包时也是列表。
6. **切换以后：**
   - `render_dataflow.render_dataflow(...)` 和 `render_configs.render_configs(...)`、`render_mapping_configs(...)` 保留签名，内部直接调装配器（规格第 15 节"旧函数保留一层薄的转发"）。
   - 删掉 `tools/profile/templates/dataflow_{common,localization,mapping}.yml`。
   - 横幅里"模板"那一行改成列出用到的描述文件。
   - P1a 那些"装配结果等于模板渲染"的测试，改成"装配结果等于 `fac091d` 基准"，比较前去掉注释。
7. **Studio 桥按角色绑定：**
   - `render.py` 在 nav 渲染时多写一个 `gen/ports.json`：`{角色端口: "节点/输出"}`，由装配器给出。
   - `viz_bridge.yml.in` 的来源改成 `@PORT:<角色端口>@`；可选的写 `@PORT?:<角色端口>@`，没有生产者时整行去掉。
   - `viz_overlay.py` 从 `gen/ports.json` 取值。没有 `gen/ports.json`（旧的渲染）时报错，提示重新渲染。
8. **只听的底盘**（规格第 10 节）：localization 和 mapping 流程里，有选中的模块消费 `chassis.odom` 时，底盘节点也加进来，但只保留 `dora/` 定时器输入。L0 检查这两个流程里底盘没有武装来源。
9. **配置按流程选：**
   - nav 和 localization：这两个流程里选中的模块的并集。
   - mapping：mapping 流程里选中的模块。
   - 驱动的配置照今天。
10. **旧格式底盘驱动描述多一个可选字段 `odom_type`**，取 `odom.wheel/v1`（默认）或 `odom.wheel/v2`。2D 变体的底盘要声明 v2。
11. **`kit.yaml` 的 `stack`：** 接受 `lio3d`（旧值）或任何核心 / 包里的 `localization` 模块名，只用来显示，不影响渲染。
12. **`bridge.json` 的 `map_pcd`：** 场地没有 pcd 时写 `null`。Studio 端会不会把 `null` 当成"没有点云地图"，要在 Studio 那边核实；记进 P1b 收尾的待办，这次不改 Studio。

## Review Focus

1. **只写了 `lidar2d` 的新档案**（没有 `sensors.lidar`），以前读 `sensors.lidar` 的地方都不能崩，比如 bringup.env 的 `WAIT_PING`、`sim2d.json` 的 `sensor_xy`、`bridge.json`：没有就不写，或者给明确的默认。测试：任务 2 的 `test_profile_without_lidar_renders_every_file`。
2. **地图包的 `current` 是坏的**（悬空、清单不对、sha256 不符）：渲染时报错，写明是哪个文件，不能渲染出指向坏版本的配置。测试：任务 3 的 `test_bad_bundle_names_the_file`。
3. **两个包里出现同名的描述、驱动或类型：** 报错并点出两边，不能静默挑一个。测试：任务 5 的 `test_same_module_in_two_packages_is_an_error`。
4. **切换以后的报错要和以前完全一样：** 现有 golden 测试里写死的消息，以及 CLI 退出码 2。测试：任务 6 跑全部现有测试，外加 `test_cli_errors_unchanged`。
5. **重新渲染一份旧的 `apps/tracer` 时**，Studio 桥的叠加照旧能起。测试：任务 7 的 `test_tracer_overlay_unchanged`，用的是 Tracer 叠加渲染结果的逐字快照。

---

## File Structure

| 文件 | 改动 |
|---|---|
| `tools/profile/profile_lib/assemble.py` | 跟上计划 4；通用实例和绑定；地图包；流程；配置按流程；抽出共用的"计划"步骤，去掉和 render_* 重复的代码 |
| `tools/profile/profile_lib/derive.py` | 跟上计划 4 的 `_derive_*`；去掉位置切片（`_ackermann_rpp`），改成独立的派生 |
| `tools/profile/profile_lib/modules.py` | 新格式的驱动描述；`bundles` 字段；包里类型要带前缀 |
| `tools/profile/profile_lib/schema.py` | `sensors` 表；`pipeline`；场地 `map` 资源表；驱动的 `odom_type` |
| `tools/profile/profile_lib/layout.py` | 几个包 |
| `tools/profile/profile_lib/render_dataflow.py`、`render_configs.py` | 切换后变成转发层（bridge.json 和 bringup.env 的渲染留在原处，只做第 2 项决定要的小改） |
| `tools/profile/profile_lib/bundles.py`（新） | 解析 `current`、核对清单（纯函数） |
| `tools/profile/render.py`、`tools/conformance/run.py` | `--package` 写多次；`--map-origin`；`gen/ports.json` |
| `tools/profile/templates/dataflow_*.yml` | 删除 |
| `apps/common/viz_bridge.yml.in`、`apps/common/viz_overlay.py` | 按角色端口 |
| `tools/conformance/conflib/static_checks.py`、`kit.py`、`report.py` | L0 新增四项；`stack`；`package_provenance` |
| `docs/ROBOT_PROFILE.md`、`docs/INTEGRATION.md`、`docs/NAV_MODULES.md`、`CHANGELOG.md` | 文档 |
| `tests/render_baseline/fac091d/` | 新基准 |

---

### Task 1: 跟上计划 4，换基准

**Files:** `derive.py`、`assemble.py`、`modules/_catalog/*.yaml`（派生列表）、`tests/render_baseline/fac091d/`（新，生成）、`tests/render_baseline/fd24411/`（删除）、`tools/profile/tests/test_{derive,assemble_configs,assemble_dataflow,render_matrix}.py`

**Interfaces:**
- **Produces：**
  - `BASELINE = "fac091d"`（`matrix.py`，测试都引用它）；
  - 新的派生 `super_lio_point_format: {key}`：值 `_DELETE`（MID360）或 point_format，来源字段照 `_super_lio_format`；
  - `footprint_stop_zone` 和 `footprint_plan_zone` 的余量改读 `base.stop_zone_margin` 和 `base.plan_clearance`，来源字段照 `render_configs` 今天的字符串；
  - `reverse_cap` 的条件改成"阿克曼，或者 `max_reverse > 0`"；
  - `ackermann_rpp` 改成在 derive.py 里自己列出 5 项，不再切片调用 `rc._derive_pure_pursuit`。
- **装配器：**
  - navcmd 的 env 加 `render_dataflow.nav_port_env(robot)` 的两行（骨干特例，空就不写）；
  - 调 `check_point_format`，顺序和 `render_dataflow` 一样；
  - 网关照旧复用 `nav_api_node()`。

- [ ] **Step 1：** `git fetch private`，确认 `feature/hunter-se` 还在 `fac091d`。再确认 `fac091d..HEAD` 只有 P1a 的 23 个提交。
- [ ] **Step 2：** 用变基后的旧渲染器生成新基准：

```bash
python3 tools/profile/render_matrix.py snapshot --out tests/render_baseline/fac091d
git rm -r -q tests/render_baseline/fd24411
```

  然后把 `matrix.BASELINE` 改成 `"fac091d"`，测试改用它。
- [ ] **Step 3：** 写失败的测试，加在现有文件里：

```python
# test_assemble_dataflow.py：在 _variant 里做出这些档案，装配结果去掉注释后必须等于 render_dataflow
@pytest.mark.parametrize("patch", [
    {"nav_api": {"operator_port": 19998, "app_port": 19999}},            # @NAV_PORT_ENV@ 两行
    {"nav_api": {"app_port": 19999, "zenoh": {"listen": ["tcp/0.0.0.0:7460"]}}},   # 网关的 NAV_API_PORT
])
def test_plan4_dataflow_fields(patch): ...
def test_xyzi_lidar_is_refused_like_today(): ...      # check_point_format 那条消息，逐字一样
# test_assemble_configs.py
@pytest.mark.parametrize("patch", [
    {"base": {"stop_zone_margin": 0.2, "plan_clearance": 0.1}},
    {"kinematics": {"max_reverse": 0.2}},                                  # 差速车 min_vx（W6）
    {"obstacles": {"angle_min": -2.0, "angle_max": 2.0}},
])
def test_plan4_config_fields(patch): ...              # 等于 render_configs
```

- [ ] **Step 4：** 跑 `cd tools/profile && python3 -m pytest -q tests`，期望和变基后看到的一样：39 个失败加上这几个新测试失败。
- [ ] **Step 5：** 改 `derive.py`、描述的派生列表、`test_derive.py` 的 `ENTRIES`，以及 `assemble.py`。
- [ ] **Step 6：** 全部跑一遍，带包和不带包各一次。期望 0 失败（1 个 xfail），`render_matrix compare` 对 `fac091d` 基准报 "same"。
- [ ] **Step 7：** 提交 `feat(modules): catch up with plan 4 (P4 profile fields, nav ports, point formats); baseline at fac091d`

---

### Task 2: `sensors` 表、`pipeline`、新格式的驱动描述、旧底盘驱动的 `odom_type`

**Files:** `schema.py`（`ROBOT_SPEC.sensors`、`pipeline`、`DRIVER_SPEC.odom_type`）、`modules.py`、`assemble.py`（`_instances`、`_bindings`、`legacy_ctx` 改成通用的 `instances_and_bindings`）、`derive.py`（缺实例时报 ProfileError）、`render_dataflow.py`（`check_names`、`bringup_waits` 不再假定有 `sensors.lidar`）、`render_configs.py`（`_render_sim2d` 的 `sensor_xy`）、测试

**Interfaces:**
- **Produces：**

```python
def instances_and_bindings(robot, layout, types, pipeline) -> tuple[dict[str, Module], dict[str, str]]
    # 实例名 -> 传感器模块；槽位 -> 实例名
    # 槽位规则（规格 8.5 节）：某个种类只有一个实例就绑它；有几个时，pipeline.bindings 里必须写
    # imu 槽位：有 kind imu 的实例就用它，没有就用已绑定的 lidar3d 实例，但它的输出里要有 imu
def expand_self(m: Module, instance: str, robot: dict) -> Module   # @SELF@ -> 实例名；from_profile 里的 self.x -> sensors.<实例>.x
```

- **档案字段：**
  - `pipeline: {localization?, mapper?, obstacle?, path_source?, tracker?, bindings?: {"<模块>.<槽位>": <实例>}}`，每个流程都检查全部条目：模块存在，角色对得上，绑定的实例存在；
  - 驱动描述的 `odom_type`：可选，取 `odom.wheel/v1` 或 `odom.wheel/v2`，决定 `chassis.odom` 的类型。

- [ ] **Step 1：** 写失败的测试：

```python
def test_legacy_profiles_unchanged(): ...                 # 矩阵仍然等于基准（复用任务 1 的测试）
def test_profile_without_lidar_renders_every_file(tmp_path):
    # tmp 包：新格式 rplidar_a2m8 描述的副本 + 一个测试用 localization 模块，消费 sensor.lidar2d.scan
    # + 档案 sensors: {lidar2d: {driver: rplidar_a2m8, mount: ..., params: {port: /dev/null, mask_deg: []}}}
    #   pipeline: {localization: test_loc}
    # -> render_outputs 的数据流、gen 配置、bridge.json、bringup.env 都能生成，没有 KeyError
    # bringup.env 的 WAIT_PING 为空；sim2d.json 的 sensor_xy 取 lidar2d 的 mount
def test_self_expands_to_the_instance(): ...              # 节点 id = lidar2d，gen 文件 lidar2d.json，port 来自 params
def test_two_lidar3d_need_bindings(): ...                 # 两个 lidar3d 实例又没写 bindings -> ProfileError 写明 pipeline.bindings
def test_bindings_move_extrinsics_with_the_scan(): ...    # 规格 8.3 节：绑定换到 rear_scan，外参跟着换
def test_pipeline_typo_fails_in_every_flow(): ...         # pipeline.mapper 写错，nav 渲染也报错
def test_missing_bound_instance_is_a_profile_error(): ... # 不能漏出 KeyError / TypeError
def test_chassis_odom_type_v2(): ...                      # 底盘驱动写 odom_type v2 -> chassis.odom 类型是 odom.wheel/v2
def test_module_from_profile_entry(tmp_path): ...         # P1a 终审：模块配置项的 from_profile 能用、受保护；缺字段的报错不再写成 "driver X needs it"
```

- [ ] **Step 2：** 跑，确认失败。
- [ ] **Step 3：** 实现。`sensors` 的格式检查：
  - `lidar` 和 `imu` 两个键用今天的子格式；
  - 别的键用 `{driver: 必填, mount: 必填, params: 映射, 默认 {}}`；
  - `load_robot` 里"单独的 IMU 和 `imu_in_lidar` 不能同时写"那条检查照留。
- [ ] **Step 4：** 跑全部 profile 测试，带包和不带包各一次，矩阵对基准 "same"。
- [ ] **Step 5：** 提交 `feat(modules): named sensors table, pipeline, new-format driver descriptions, chassis odom_type`

---

### Task 3: 场地资源表和版本化地图包

**Files:**
- Create: `tools/profile/profile_lib/bundles.py`
- Modify: `schema.py`（`SITE_SPEC.map` 改成开放的表，`pcd` 和 `grid_yaml` 都不再必填）、`modules.py`（`bundles` 字段）、`assemble.py`（`requires.site` 按流程检查；`@MAP_<X>@`；从地图包取 `grid_yaml`；`site.map.pcd` 只在有模块需要时才读）、`render_dataflow.py`（`render_bridge` 的 `map_pcd` 可以是 `null`）
- Test: `tools/profile/tests/test_bundles.py`、`test_assemble_*`

**Interfaces:**

```python
def resolve_bundle(site_dir_value: str, spec: dict, where: str) -> str
    # 返回版本目录的绝对路径
    # 先 readlink <dir>/current（必须是 versions/<名> 的相对链接），再核对 manifest.yaml：
    #   spec["files"] 里的每个文件都在，sha256 和清单一致；
    # 任何一步不对都抛 ProfileError，写明 <where> 和具体文件
def bundle_file(version_dir: str, name: str) -> str
```

- **清单格式：** 和 P3 包的 `map_store.cpp` 写的一样：`bundle`、`bundle_version: 1`、`files: [{name, sha256, bytes}]`、`extra`。
- **模块描述：** `bundles: {carto2d_map: {files: [map.pbstream, map.pgm, map.yaml, map.carto.yaml], provides: {grid_yaml: map.yaml}}}`。这只是描述里的一个例子，核心代码里不能出现这个名字。

- [ ] **Step 1：** 写失败的测试（地图包用 `tmp_path` 现场造：版本目录、文件、清单、`current` 链接）：

```python
def test_resolve_pins_the_version(tmp_path): ...          # 返回 versions/<名> 的绝对路径；current 之后再换，结果不变（只解析一次）
@pytest.mark.parametrize("damage", ["dangling", "absolute_link", "no_manifest", "missing_file", "bad_sha"])
def test_bad_bundle_names_the_file(tmp_path, damage): ... # ProfileError，里面有出问题的文件名
def test_site_without_pcd_when_no_module_needs_it(tmp_path): ...   # 只有地图包的场地 + 一个声明了 requires.site 和 bundles 的测试模块 -> 能渲染
def test_grid_yaml_comes_from_the_bundle(tmp_path): ...    # 规划器的 map_yaml = <版本目录>/map.yaml
def test_requires_site_is_checked_per_flow(tmp_path): ...  # mapping 不要场地；nav 缺资源 -> 报错，写明资源名和模块文件
def test_legacy_site_unchanged(): ...                      # 矩阵对基准仍然 "same"
```

- [ ] **Step 2：** 跑，确认失败。
- [ ] **Step 3：** 实现。占位符写法：`@MAP_<资源类型大写，. 和 - 换成 _>@`。
- [ ] **Step 4：** 跑全部 profile 测试，矩阵 "same"。
- [ ] **Step 5：** 提交 `feat(modules): site resource table and versioned map bundles (resolved once, pinned)`

---

### Task 4: 流程：只听的底盘、`--map-origin`、流程占位符、配置按流程

**Files:** `assemble.py`、`render.py`（`--map-origin`，只给 mapping 用）、`render_configs.py`（`render_mapping_configs` 的签名不变）、测试

**Interfaces:**
- `assemble_dataflow(..., map_origin: tuple[float, float, float] | None = None)` 和 `assemble_configs(..., map_origin=None)`：`render.py` 的 `--map-origin x,y,yaw_deg` 解析后传进来。
- 新的占位符：
  - `@FLOW_MODE@`：流程名；
  - `@MAP_OUT@`：`map_dir`，只在 mapping 里；
  - `@MAP_ORIGIN@`：`"x,y,yaw_deg"`，没给就是 `"0,0,0"`。
- 只听的底盘：节点块只保留 `dora/` 来源的输入，`outputs` 不变。

- [ ] **Step 1：** 写失败的测试（用 tmp 包里的测试模块：一个 mapper 和一个 localization 模块，都消费 `chassis.odom`）：

```python
def test_listen_only_chassis_in_localization_and_mapping(tmp_path): ...
    # 底盘节点在，输入只有 tick；没有 cmd_vel、arm、estop；check_safety 通过
def test_lio3d_flows_have_no_chassis(): ...               # Tracer：localization 和 mapping 的节点集合不变（矩阵也守着）
def test_map_origin_reaches_the_mapper(tmp_path): ...     # env 里 @MAP_ORIGIN@ -> "1.5,0.5,4.4"；mapping 以外的流程给了 --map-origin -> CLI 报错，退出码 2
def test_configs_follow_the_flows(tmp_path): ...          # localization 的配置 = nav 和 localization 两个流程选中模块的并集；mapping 只有 mapper 和驱动
```

- [ ] **Step 2：** 跑，确认失败。
- [ ] **Step 3：** 实现。
- [ ] **Step 4：** 跑全部 profile 测试，矩阵 "same"。
- [ ] **Step 5：** 提交 `feat(modules): listen-only chassis, --map-origin and flow placeholders, configs per flow`

---

### Task 5: 几个包一起用

**Files:** `layout.py`、`render.py`、`tools/conformance/run.py`、`tools/conformance/conflib/report.py`（`package_provenance`）、`static_checks.py`（包的编译缓存：每个包都查）、`modules.py`（`provides.modules`；包里的类型要带前缀，把 P1a 那个 strict xfail 翻成正式测试）、测试

**Interfaces:**
- `Layout(core, package=None, workspace=None)`：
  - `package` 可以是 `str`、`list` 或 `None`；`.packages` 是 tuple；`.package` 是第一个包或 `None`；
  - `.roots()` 返回各个包加核心；
  - `_find` 跨所有根查找，命中两处或以上就报错，消息里列出全部命中的根。
- **`dora_nav_package.yaml`：**
  - `provides.modules: [<名>]`；
  - 可选 `depends: [{package: <名>, commit: <sha>}]`：缺了一个依赖的包就报错；提交号不同只是警告，写进报告。
- **类型前缀：** 包的 `types/types.yaml` 里每个类型名都要以 `<包名>.` 开头，包名里的 `-` 换成 `_`。
- **CLI：** `render.py` 和 `run.py` 的 `--package` 改成 `action="append"`。

- [ ] **Step 1：** 写失败的测试：

```python
def test_two_packages_render(tmp_path): ...                # 包 A 提供机器人和驱动，包 B 提供一个模块；节点路径相对各自的包
def test_same_module_in_two_packages_is_an_error(tmp_path): ...
def test_missing_dependency_is_an_error(tmp_path): ...
def test_dependency_commit_mismatch_is_a_warning(tmp_path): ...
def test_package_type_without_prefix_is_an_error(tmp_path): ...   # 原来那个 xfail 去掉标记
def test_provenance_lists_every_package(tmp_path): ...
def test_single_package_cli_unchanged(): ...               # 现有的包 L0/L2 用法照旧（tracer 包的矩阵用例）
```

- [ ] **Step 2：** 跑，确认失败。
- [ ] **Step 3：** 实现。
- [ ] **Step 4：** 跑 profile 测试和 conformance 测试（不跑 `test_recorder_replay.py`），矩阵 "same"。
- [ ] **Step 5：** 提交 `feat(modules): several packages per render (search order, depends, per-package provenance, prefixed package types)`

---

### Task 6: 切换渲染器

**Files:**
- Modify: `render_dataflow.py`、`render_configs.py`（变成转发层），`render.py`（`render_outputs` 走装配器），`assemble.py`（抽出共用的 `plan(robot, site, layout, flow, ...)`，去掉复制来的检查，横幅改成列描述文件），`matrix.py`（`compare_dirs` 对 `*.gen.yml` 先去掉注释再比；两边目录都必须存在而且非空）
- Delete: 三个 `dataflow_*.yml` 模板
- Test: P1a 的等价测试改成对基准比较；`test_golden_*` 里引用模板的地方

**Interfaces:**
- `render_dataflow.render_dataflow(robot, site, repo, render_id=None, flow="nav", map_dir=None, log_dir=None)` 签名不变，返回 `assemble_dataflow(...)` 的结果，并插入 render id。
- `render_configs.render_configs(robot, site, env, repo)`、`render_mapping_configs(robot, repo, map_dir)` 同理。
- `assemble.plan(...) -> Plan`：把选模块、实例、绑定、端口这些都算好，数据流和配置两边共用。

- [ ] **Step 1：** 先把 P1a 的 `test_assembled_equals_template_render` 和 `test_assembled_configs_equal_render_configs` 改成对 `fac091d` 基准比较（去掉注释），确认它们现在就通过。
- [ ] **Step 2：** 写失败的测试：

```python
def test_render_outputs_equal_baseline(): ...              # 整个矩阵用新的 render_outputs 渲染，对基准 "same"（数据流比较时去掉注释）
def test_templates_are_gone(): ...                         # 三个模板文件不存在；横幅不再提模板
def test_cli_errors_unchanged(repo): ...                   # 退出码 2 加上 test_golden_dataflow 和 test_flows 里写死的消息
def test_compare_refuses_missing_dirs(tmp_path): ...       # compare_dirs 遇到不存在或空的目录 -> 报错
```

- [ ] **Step 3：** 实现切换，删掉模板，合并重复代码。
- [ ] **Step 4：** 跑全部 profile、conformance（不跑 recorder_replay）、apps/common 测试。
- [ ] **Step 5：** 编译（如果 `build/` 是变基前的，先重新编，因为计划 4 改了 C++），跑 ctest。然后依次跑 Tracer L2 和 ref L2，期望各是 65 / 67 PASS，0 FAIL；这期间不能有 P3 的 dora 测试。
- [ ] **Step 6：** 提交 `feat(modules): render.py assembles from descriptions; dataflow templates removed`

---

### Task 7: Studio 桥按角色端口取来源

**Files:** `render.py`（nav 渲染时写 `gen/ports.json`）、`assemble.py`（导出端口表）、`apps/common/viz_bridge.yml.in`、`apps/common/viz_overlay.py`、`apps/common/test_viz_overlay.py`

**Interfaces:**
- **`gen/ports.json`：** `{"ports": {"localization.pose": "pose_fuser/map_base", ...}, "chassis": "<id>"}`，文件名在 `GEN_DIR` 下面，参与 render id 的计算。
- **模板：** `viz_bridge.yml.in` 里的来源写成 `@PORT:<角色端口>@`；可选的写 `@PORT?:<角色端口>@`（比如 `viz.cloud`、`viz.costmap`、`viz.grid`），没有生产者时整行去掉。

- [ ] **Step 1：** 先留下快照：用改动前的代码渲染一份 Tracer 的叠加结果，存成 `apps/common/test_data/tracer_overlay_fac091d.yml`。然后写失败的测试：

```python
def test_tracer_overlay_unchanged(): ...                   # 新代码渲染出的叠加结果和快照逐字相同
def test_optional_viz_port_without_producer_is_dropped(tmp_path): ...
def test_missing_ports_json_asks_for_a_render(tmp_path): ...
def test_logger_names_l4_reads(): ...                     # 装配出的 nav 和 localization 数据流里，黑匣子有 trust、refine_state、map_base（L4 读的名字）
```

- [ ] **Step 2：** 跑，确认失败。
- [ ] **Step 3：** 实现。
- [ ] **Step 4：** 跑 `cd apps/common && python3 -m pytest -q` 和 profile 测试。
- [ ] **Step 5：** 提交 `feat(viz): the Studio bridge overlay binds role ports (gen/ports.json)`

---

### Task 8: L0 新增四项检查，`kit.yaml` 的 `stack`

**Files:** `static_checks.py`、`kit.py`、`docs/ROBOT_KIT.md`（L0 表）、`tools/conformance/tests/test_static.py`、`test_kit.py`

**Interfaces（`run_static` 在 `static.no_ros` 后面追加，每一项都用 `_guard` 包起来）：**
- **`static.modules`：** 选中的描述都合格；契约版本核心支持；`requires` 的槽位和场地资源都满足。
- **`static.types`：** 用 `wiring` 再检查一遍接线的类型，证据写"检查了 N 个端口输入"。
- **`static.safety_wiring`：** 用 `check_safety` 检查；另外 localization 和 mapping 流程里，底盘不能有 `cmd_vel`、`arm`、`estop` 的来源。三个流程都渲染出来检查。
- **`static.map_bundle`：** 场地里每个地图包都用 `resolve_bundle` 检查；没有地图包时 PASS，证据写"没有地图包"。
- **`kit.load_kit`：** `stack` 接受 `lio3d` 或任何 `localization` 角色的模块名，不对就报错并列出可选的值。

- [ ] **Step 1：** 写失败的测试：
  - 每项 PASS 一个、FAIL 一个，FAIL 用 tmp 档案造（类型对不上、mapping 流程里底盘有武装来源、地图包 sha256 不对）；
  - `stack: carto2d` 在包提供这个模块时通过；
  - `test_static.py` 里检查编号的列表加上这四项。
- [ ] **Step 2：** 跑，确认失败。
- [ ] **Step 3：** 实现，在 `ROBOT_KIT.md` 的 L0 表里加四行。
- [ ] **Step 4：** 跑 conformance 测试（不跑 recorder_replay）。
- [ ] **Step 5：** 提交 `feat(conformance): L0 static.modules / types / safety_wiring / map_bundle; kit stack from the localization module`

---

### Task 9: 文档

**Files:** `docs/ROBOT_PROFILE.md`、`docs/INTEGRATION.md`、`docs/NAV_MODULES.md`、`CHANGELOG.md`；测试 `tools/profile/tests/test_contract_docs.py`

**要写的内容：**
- **`ROBOT_PROFILE.md`：** `sensors` 表（旧键和通用实例），`pipeline` 和 `bindings`，场地 `map` 资源表和地图包，`--map-origin`。
- **`INTEGRATION.md`：** 包可以提供 `modules` 和带前缀的 `types`，`--package` 可以写多次，`depends`。
- **`NAV_MODULES.md`：** `bundles` 字段，`@SELF@` 和 `self.*`，`@FLOW_MODE@`、`@MAP_OUT@`、`@MAP_ORIGIN@`、`@MAP_<X>@`，只听的底盘，`gen/ports.json`。
- **`CHANGELOG.md`：** 一条。

- [ ] **Step 1：** 在 `test_contract_docs.py` 里加测试：文档里提到的每个派生名都在 `DERIVES` 里，提到的每个描述字段都是 `modules.py` 认识的字段（防止 P1a 那种名字对不上再出现）。跑，确认失败。
- [ ] **Step 2：** 写文档。
- [ ] **Step 3：** 跑，确认通过。
- [ ] **Step 4：** 提交 `docs(modules): profile sensors / pipeline / site resources, packages providing modules`

---

### Task 10: 整体验证

- [ ] **Step 1：** 再 `git fetch private`，确认 `feature/hunter-se` 没有新提交。有的话停下来报告。
- [ ] **Step 2：** 编译、跑 ctest。全套跑法照 P1a 的 `validate_modules.sh`（`TAG=p1b`）：

| 项 | 期望 |
|---|---|
| ctest | 全过；数目以变基后的为准，Step 2 第一次跑时记下来 |
| pytest | 全过 |
| apps/common | 全过 |
| Tracer L2 | 65 PASS，0 FAIL |
| ref L2 | 67 PASS，0 FAIL |
| Tracer 包 L2 | 64 PASS，0 FAIL |
| selftest | 24/24 |
| `render_matrix compare` | 对 `fac091d` 基准 "same"，树内和两个包都是 |

  任务 8 加的 L0 新项会让每个 L2 的 PASS 数再多 4。期望值按实际加的项数调整，并写进记录。
- [ ] **Step 3：** 核对核心里没有树外模块的名字（Global Constraints 里那条 grep）。
- [ ] **Step 4：** 写 `~/nvme/dora-lab/tmp/validate_p1b/SUMMARY.md`，在本计划末尾加执行记录。提交 `docs(plan): P1b done -- validation record`。
- [ ] **Step 5：** 报给用户，问要不要强推 `feature/nav-modules`、更新 PR #1。

---

## P1b 之后

- **P2：** sim2d 的 `scan_sensor` 和 v2 `odom`、`sim_truth`、L1-loc 套件、`scan_to_base`（用驱动 `mask_deg` 之后的扫描）、`fake_rplidar`。
- **P3 后段：** `agilex_tracer_mini_2d`。
  - 底盘驱动声明 `odom_type: odom.wheel/v2`；
  - `sensors.lidar2d`：rplidar_a2m8，`mount` 的 yaw 是 π，`params.mask_deg` 是 `[[-65, 65]]`；
  - `pipeline: {localization: carto2d, mapper: carto2d, obstacle: scan_to_base}`。
- **Studio：** 核实 `bridge.json` 的 `map_pcd: null` 是否被当成"没有点云地图"（决定 12）。

---

## 执行记录

2026-11-30 在 Orin 上执行，分支 `feature/nav-modules`，`ce2baab..9903666`（计划提交 `1e3eb1b` 之后），基底 `private/feature/hunter-se` **db066e4**。

**基底有变。** 计划写的是 fac091d（计划 4 收尾）。Task 6 开工时发现 `feature/hunter-se` 多了 8 个 U-turn 提交（Ackermann 的重规划 / 阶段 / plan_info 端口、logger 条目、`ACKERMANN_DEFAULTS`），Task 6 按 R3 停下，用户说"现在就变基到 db066e4"，于是插了 **Task 5U**（`cd19607`、`c8a3328`：新基准 `tests/render_baseline/db066e4/`，替换 fac091d；`when:` 条件、U-turn 端口和类型），之后的 Task 6–10 都以 db066e4 为基准。变基前的头标签 `p1b-pre-rebase-db066e4`（76120c0）。

| 任务 | 提交 |
|---|---|
| 1 跟上计划 4，换基准（fac091d） | `56f1bf5` |
| 2 sensors 表、pipeline、新格式驱动描述、odom_type | `21d4017`、`ba5f638` |
| 3 场地资源表和版本化地图包 | `aea54c0`、`35ed9a5` |
| 4 只听的底盘、`--map-origin`、流程占位符、配置按流程 | `6c569b7`、`1726f36` |
| 5 几个包一起用 | `f00b002`、`aa05e37` |
| 5U 跟上 U-turn 提交（计划外插入） | `cd19607`、`c8a3328` |
| 6 切换渲染器，删三个数据流模板 | `e0d134c`、`8fbfc15` |
| 7 Studio 桥按角色端口（`gen/ports.json`） | `b77d4f6`、`b5ccb50`、`709f713` |
| 8 L0 四项新检查、kit 的 `stack` | `41ba76a` |
| 9 文档 | `9903666` |
| 10 整体验证 | 本提交 |

（提交哈希是变基到 db066e4 之后的，上表按 `git log ce2baab..HEAD` 的主题归类。）

验证（任务 10，详见 `~/nvme/dora-lab/tmp/validate_p1b/SUMMARY.md`，日志同目录）：

- ctest 504/504；pytest 1951 passed（0 xfail、0 skip）；apps/common 94 passed。
- `render_matrix compare`：树内对 `tests/render_baseline/db066e4` same；两个包对 `tests/render_baseline/db066e4-packages` same。
- Tracer L2 70 PASS、ref L2 72 PASS、Tracer 包 L2 69 PASS，都是 0 FAIL / 0 SKIP。期望值按计划的 65/67/64 加 5：`C2.rc_flag`（计划 4，db066e4 里已有）加任务 8 的四项 L0（`static.modules`、`static.types`、`static.safety_wiring`、`static.map_bundle`）。用检查 id 的 diff 核对过，没有其他增减。
- selftest 25/25（比 P1a 的 24 多 `selftest.B19`，来自计划 4 的 `C2.rc_flag`）。第一次整体跑在 B11 的第 3 次小运行卡住（"the probe node did not come up within 30 s"），同样的代码原样重跑 25/25 通过；没有改代码。另有一次作废的尝试 2a：我的 PATH 设置有误，旧版 dora CLI 排在前面，1 秒内就死了，不是产品失败，日志留着。
- ref L2 紧跟在 Tracer L2 之后，第一次就过，Task 6 里那次首跑失败这次没有复现（两次是不是同一类问题，只是假设，没有证明）。
- Hunter 包 L2 在 Orin 上跑不了（站点 `agilex_hunter_lab_20261127` 的 map.pcd 在 Xavier 上），P1a 同样，不是回归，记为未跑。2026-11-30 用户决定这次不跑（规格第 14 节要求两个包都跑 L2，这一项由用户豁免）；Hunter 包的渲染和 db066e4 的输出逐字相同，四项新 L0 在 Hunter 包上也通过。
- `git grep -il cartographer -- ':!docs/superpowers' ':!tools/profile/tests/test_contract_docs.py'` 为空。
- `tracer-nav` 全程 Running，没碰。

与计划的差别：基底 fac091d→db066e4（插入 Task 5U）；L2 期望值各 +5（计划写的是 +4，漏了 `C2.rc_flag`，它在 db066e4 里才有）；selftest 25 而不是 24；脚本里 `matrix_cmp` 那一步退出码是 1（"only in"），因为它拿完整快照（21 个树内用例加 6 个包用例）去比只含包的基准；包的 "same" 来自只比较 `agilex_*` 用例（见 SUMMARY 说明 1）。

## 追平 1bdb95d（任务 C1、C2）

基底移动：`private/feature/hunter-se` 从 db066e4 前进到 1bdb95d（9 个提交：`obstacles.self_filter_margin`、hybrid_astar 起点脱困、sim2d `self_points`、Hunter 雷达安装 z、场景开关）。用户决定"先推，后追平"，所以 `feature/nav-modules` 变基到 1bdb95d（变基前的标签 `p1b-pre-rebase-1bdb95d` = 2bdea8b），变基后头 0e4a393。

控制器在变基中解决的冲突：

- T2 `21d4017`，`render_configs`：保留 Xavier 的 `_self_filter`，加上 T2 的 `_sensor_xy` 和 bindings。
- T6 `e0d134c`，`render_configs`：取"切换"一侧，`_derive_*` 被删，所以 Xavier 的 `start_escape_footprint` 和 pure_pursuit `self_filter` 推导暂时丢失，等 C1 补回；保留 `_self_filter` 和带 `SIM2D_TUNING` 的 sim2d `scan.self_filter`。
- T6，`schema.py`：Xavier 的 `self_filter_margin` 检查加 T6 的 `NOT_MODULE_TUNINGS` 循环；`ROBOT_PROFILE.md`：T6 的 `extra_defaults` 段加 Xavier 的 `self_points` 段。`run.py` 自动合并。

任务 C1（`bf19a5d`、`bfdc841`）：`bf19a5d` 用 1bdb95d 自己的渲染器重做渲染基准 `tests/render_baseline/1bdb95d`（替换 db066e4）；`bfdc841` 补回 `footprint_self_filter` 推导（`start_escape_footprint` 复用 `footprint_stop_zone`）、sim2d `self_points`、文档。

验证（任务 C2，头 bfdc841，详见 `~/nvme/dora-lab/tmp/validate_c2/SUMMARY.md`）：

- 编译重新编了 nav_costmap（`cloud_to_scan.cpp`）、sim2d_dora、hybrid_astar_dora 及其测试，不是空操作。ctest 516/516（比 504 多 12 个，全是 Xavier 的新 `TEST`：StartEscape 8、Ackermann.SelfFilterIgnoresBodyPoints、Scan.SelfFilterDropsBodyPoints、Sim2DSelfPoints、SimConfig.LoadsSelfPointsAndSelfFilter）；pytest 2021 passed；apps/common 95 passed。
- `render_matrix compare`：树内对 `tests/render_baseline/1bdb95d` same；包（只比 agilex_* 用例，修了脚本里拿完整快照比包基准的问题）对 `1bdb95d-packages` same。
- Tracer L2 70 PASS、ref L2 72 PASS、Tracer 包 L2 69 PASS，都是 0 FAIL / 0 SKIP，第一次就过；PASS 检查项 id 与任务 10 完全一致。selftest 25/25，id 与任务 10 重跑那次一致，第一次就过（任务 10 的 B11 卡顿没有复现）。
- Hunter 包 L2：未跑（用户本轮豁免）。
- `git grep -il cartographer -- ':!docs/superpowers' ':!tools/profile/tests/test_contract_docs.py'` 为空。`tracer-nav` 全程 Running，没碰。


## 追平 131b7fe（任务 C3）

基座从 1bdb95d 移到 feature/hunter-se 1df5cae（新增 3 个提交：pure_pursuit 的 `carrot_extend`、近目标场景、`ROBOT_PROFILE.md` 修订），其后控制者裁定 R16：再追到 131b7fe。1df5cae..131b7fe 只有文档提交（`docs/superpowers/plans/2026-11-29-uturn.md` 的实车记录），无冲突；`private/feature/hunter-se` 在提交前又前进到 9e8d59d（也只有一个文档文件，`2026-11-30-hunter-se-l4-report.md`），按规则只报告，未并入。

- 重建基线冲突（REBASE2）：只在 T6 提交（b84a035）冲突。`render_configs.py` 的 `ACKERMANN_DEFAULTS` 取 T6（已删除），所以 `carrot_extend` 丢了，由本任务补回；`ROBOT_PROFILE.md` 保留 Xavier 的 `carrot_extend` 一行，并把 "render_configs.ACKERMANN_DEFAULTS" 换成 T6 的 "`modules/_catalog/pure_pursuit.yaml` 的 `extra_defaults`"。`run.py`、`test_scenario_suite.py` 自动合并。
- `4003d5d` 渲染基准换成 131b7fe 自己的渲染器生成的 `tests/render_baseline/131b7fe`（和 `-packages`、`-packages.json`），`matrix.BASELINE = "131b7fe"`；冻结的 oracle 对到 131b7fe（`legacy_derive` 的函数 131b7fe 没改，逐字检查通过；`pre_switch` 重新捕获，只有 Ackermann 的 pure_pursuit 增量的行号多 1，`ACKERMANN_DEFAULTS` 多 `carrot_extend`；新测试对 131b7fe 的 `ACKERMANN_DEFAULTS` 逐键核对）。与 1bdb95d 基线相比，只有 6 个 Ackermann 的 `pure_pursuit.json`（hunter_se、ref_ackermann、agilex_hunter_se 包，nav 和 localization）多了 `"carrot_extend": true`，Tracer 和差速车不变。
- `9dc4a8f` 在 `pure_pursuit.yaml` 的 Ackermann `extra_defaults` 里加 `carrot_extend: true`；`docs/CHANGELOG.md` 一行。修改前新基线下 25 个失败，修改后全绿。
- 数字（头 9dc4a8f）：tools/profile 843（带包）/ 823 + 3 跳过（不带包）；conformance 1077；apps/common 95；`render_matrix compare` 树和包都是 same；cartographer 检查为空。
- 编译：`pure_pursuit_lib`（controller_params.cpp、rpp_controller.cpp）、节点和测试重新编译。ctest 521/521，比 516 多 5 个，全是 Xavier 的 `AckermannNearGoal.*`（CarrotExtendDefaultOffAndLoads、CarrotAtCuspTurnsCmNoiseIntoFullLock、ExtendedCarrotKeepsCurvatureBounded、ExtendedCarrotReverseSegment、CuspAndGoalUnchangedWithExtend）。
- L2（第一次就过）：Tracer 70 PASS / 0 FAIL / 0 SKIP，ref_ackermann 72 PASS / 0 FAIL / 0 SKIP。selftest 和包 L2 未跑（R15）。日志在 `~/nvme/dora-lab/tmp/validate_c3/`。

## 追平 90c80de（任务 C4）

基座从 9e8d59d 移到 feature/hunter-se 90c80de（22 个提交）：R1 接口版本（`contracts/versions.yaml`、`versions.py` 的字段指纹、车型包清单 1.0 先于包里任何文件读取、`bridge.json` 的 `"format"`），R2 车型包工具（C++ 模板、`new_kit --package`、从工作区开机），R3 `scenario --package`，近目标短动作二（pure_pursuit 的 `feedback_tracking` 和三个增益进 `ACKERMANN_DEFAULTS`，hybrid_astar 默认文件的 `final_approach_m`），R4 文档。变基前的头标签 `p1b-pre-rebase-90c80de` = 7f17c30。

- 重建基线冲突（REBASE3，控制者解决）：`Layout` 对每个包都用 R1 的 `read_manifest`（`.manifests`，`.manifest` 是第一个），我们的 `manifest(root)` 改名 `raw_manifest`；`run.py` 的 meta 保留 R1 的 `package_provenance`（第一个包），我们的每包一项的列表改名 `packages_provenance`，加 `package_warnings`；T6 提交里 `ACKERMANN_DEFAULTS` 取切换一侧（已删除），所以 `feedback_*` 丢了，由本任务补回。
- `9c505a1` 渲染基准换成 90c80de 自己的渲染器（90c80de 的一次性克隆，用本分支的 `render_matrix.py` 驱动）生成的 `tests/render_baseline/90c80de`（和 `-packages`、`-packages.json`），`matrix.BASELINE = "90c80de"`，删掉 131b7fe 的。和 131b7fe 基准相比（包在旧的提交上）：14 个 `bridge.json` 多了 `"format": "1.0"`，6 个阿克曼 `pure_pursuit.json` 多了四个 `feedback_*`，6 个阿克曼 `hybrid_astar.json` 多了 `final_approach_m`，别的文件（全部数据流、mapping、`bringup.env`）逐字相同。Tracer 包的基准对到 901c79c（包已推送的 master；R4 在 90c80de 上实车验收时包就在这个提交；比 76a4b82 多了 `agilex_tracer_mini` 的三个 super_lio 值），Hunter 包仍是 17cce29。（`9c505a1` 原来对到 f403bb3：那是 R4 之后只加验收记录和 README、只在本机分支上的提交，不是 R4 用的；用 90c80de 的渲染器在两个提交上渲染，结果逐字相同，C4 修正改成 901c79c。）冻结的 oracle 对到 90c80de：`pre_switch` 重新捕获（报错全同，增量只有行号），`ACKERMANN_DEFAULTS` 多四个键；`legacy_derive` 的函数 90c80de 没改。
- `75b3670` `pure_pursuit.yaml` 的阿克曼 `extra_defaults` 加 `feedback_tracking: true`、`feedback_k_heading: 3.0`、`feedback_k_lateral: 4.0`、`feedback_preview_s: 0.4`（顺序同 90c80de）；`final_approach_m` 从默认文件自己来。场景开关 `--no-feedback-tracking`、`--no-final-approach` 在装配出的 Hunter 渲染上的测试。
- `8f16eac` 接口版本（用户要的决定：2D 雷达 / Cartographer 要有版本化的接口）。按 `contracts/README.md` 的规则：导航模块加的都是可选项，现有档案、驱动描述、包不改照样能用（渲染和 90c80de 逐字相同），所以 `robot_profile` 1.0→1.1、`driver_description` 1.0→1.1、`package_manifest` 1.0→1.1 都是小版本；新登记 `module_description` 1.0、`port_types` 1.0（可在 `requires` 里写，有字段指纹）。`bridge_json` 键没变，仍是 1.0。清单 1.1 加 `depends`、`provides.modules`，写 1.0 的清单用它们被拒绝；老格式照 R1。多包、模块的测试夹具改用 1.1 清单。`contracts/CHANGELOG.md` 的"1.1"一节。
- 数字（头 8f16eac）：tools/profile 951 passed（带包）/ 930 passed + 3 跳过（不带包）；conformance 1103 passed + 2 跳过（不含 test_recorder_replay）；apps/common 110 passed；`render_matrix compare` 树和包都对 90c80de same；cartographer 检查为空。编译、ctest、L2、selftest 没跑（C5 做整体复验）。

- 整体复验（任务 C6，头 8729bd1，基座 90c80de；脚本 `validate_modules_c6.sh`，包目录 `$TMPDIR/c4fix_pkgs`：tracer-mini-dora-node 901c79c、agilex-hunter-dora-node 17cce29；每一步第一次就通过，没有重跑）：编译 rc 0（重建 `contracts/cpp` chassis_contract 头及其测试、pure_pursuit_lib/节点/测试、hybrid_astar_lib/节点/测试含 test_final_approach）；ctest 531/531（和 90c80de 自己干净编译的 531 相同；比 C2 的 516 多 15：14 个新 TEST（FinalApproach 4、AckermannNearGoal 10）加 1 个 ctest `chassis_contract_hpp`）；pytest 2178 passed + 2 跳过（跳过的是 test_new_kit_package 里需要 cmake 和 dora C node API 的两个用例，和本任务无关）；apps/common 110 passed；`render_matrix compare` 树对 90c80de same、包（agilex_* 用例）对 90c80de-packages same；Tracer L2 70 PASS、参考车 L2 72 PASS、Tracer 包 L2 69 PASS，都是 0 FAIL 0 SKIP，三份 PASS 检查 id 和 C2 的逐个相同（R1-R4 在本分支上没有新增 L2 检查 id），Tracer 包的 69 对 R4 实车包 L2（`ws/tracer_r4`）的 64 多的 5 项是本分支的静态检查 static.map_bundle / static.modules / static.no_ros / static.safety_wiring / static.types；selftest 25/25（id 和 C2 相同）；Hunter 包 L2 未跑（豁免）；cartographer 检查为空；tracer-nav 全程 Running；未推送。

## 实车：agilex_tracer_mini_2d（P3 后段，2026-12-01 / 12-02）

Orin 上的 Tracer，跑只读核心 3f09e30，三个包一起用：
- tracer-mini-dora-node b98dfc3（档案 `agilex_tracer_mini_2d`，场地 `tracer_garage_carto`）；
- dora-nav-lidar2d f895064（A2M8 驱动 + `scan_to_base`，带 SDK 两处缺陷的修复：TOF 标志未初始化、扫描线程被 join 两次）；
- dora-nav-cartographer dbbb521（carto2d）。

3D 部署的数据流先停掉，测完用 `systemctl --user restart dora-nav` 恢复。

- **验收（12-01）：** L0-L1 44 PASS，加 L4 8 项 PASS，合计 52 PASS / 0 FAIL / 0 SKIP。L4 的目标 0.41 m，3.6 s SUCCEEDED，偏 0.9 cm / 1.6°。报告等级是 L1：仿真里还没有 2D 扫描（P2），所以没有 L2。报告：`reports/2026-12-01-tracer2d-report_l4.json`，执行记录 `reports/2026-12-01-tracer2d-live.json`。
- **长跑（12-01）：** 车库 20 圈 × 7 个目标，140/140 SUCCEEDED，约 26 分钟。误差中位 2.2 cm，最大 4.5 cm；每 0.2 s 查一次定位，次次都是 ok。
- **里程计转角系数（12-02）：** 底盘报的 w 比 Cartographer 看到的转动大 12-15%（履带转弯打滑）。`odom_yaw_scale` 取 0.88，跑 3 圈加回起点标记：22/22 SUCCEEDED，误差中位 2.0 cm，最大 4.9 cm。
- **经核心建图（12-02）：** `render --flow mapping`，从起点标记开始（`--map-origin` = 场地的 `start_pose`），用户遥控开 3-5 分钟。carto2d 在 Stop 后存成地图包 `garage_20261201_carto_core/versions/20261202T172325Z`（10 个子图）。用 `--flow localization` 在新旧两个地图包上各定位 30 s，车不动：

  | 地图包 | 位姿 | 匹配率 |
  |---|---|---|
  | 新 | (-0.040, 0.034, -2.1°) | 0.99 |
  | 11-30 的 | (-0.031, 0.010, -0.6°) | 0.91 |

  两者相差 2.6 cm / 1.5°。
- **包的更新：** tracer-mini-dora-node PR #5（合并为 1edb904）：
  - 驱动默认配置加 `odom_yaw_scale: 1.0`（渲染只认默认配置里有的 `chassis.params` 键）；
  - `agilex_tracer_mini_2d` 设 0.88；
  - `tracer_garage_carto` 改用新地图包。

  核心 3f09e30 的 L0：2D、3D 各 15 PASS。L1 没跑：dora-nav 单元停着，Mid-360 关着。
- **还没做：** 开机自启一个用多个包的档案（`NAV_PACKAGE` 只收一个包，2D 栈还不能从单元起）；P2 的 2D 仿真（有了它才能到 L2）。
