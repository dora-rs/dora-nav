# 机器人套件和一致性测试 实施计划（第一期：Tracer 参照套件）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal：** 在 DORA_NAV 里加一套黑盒一致性测试 `tools/conformance/`（L0 静态、L1 底盘契约、L2 仿真整链、L4 实车清单），并把 Tracer Mini 做成第一份通过测试的参照套件。测试本身用一组故意改坏的底盘证明可信。

**Architecture：**
- 套件就是 `robots/<车>/`（档案、模型、`kit.yaml`），加上驱动描述里新增的 `double:` 段。
- 测试工具用纯 Python 写；Dora 数据流在代码里拼成 dict 再写成 YAML。
- 硬件替身是一个独立进程，用 stdin / stdout 的 JSON 行和测试工具通信。Tracer 的替身在 `vcan0` 上扮演底盘。
- 判定逻辑都是纯函数，对着事件列表判断，可以单独做单元测试。真正跑 Dora、虚拟 CAN、实车的步骤由主控执行。

**Tech Stack：**
- Python 3.10，PyYAML 5.4.1，pytest 6.2.5；
- Dora 1.1：Python 节点用 `~/dora-lab/.venv`（Python 3.11、`dora`、`pyarrow`、`numpy`）；
- SocketCAN：用标准库 `socket.AF_CAN`；
- Studio 已编译好的 `dorobot-nav-bridge`、`dviz_probe`、`dviz_cmd`。

**Spec：** `docs/superpowers/specs/2026-11-25-robot-kit-conformance-design.md`（`ce14177`，下称"设计"）。

## Global Constraints

- **分支和工作目录**：DORA_NAV `feature/robot-kit`，worktree `/home/nvidia/nvme/dora-lab/tmp/DORA_NAV-kit`。车上的检出 `~/nvme/DORA_NAV`（`feature/viz-costmap`，`ef8ebe9`）**只读**：只用它 `build/` 里的二进制，不改、不切分支、不编译。
- **提交身份**：`git -c user.name=bobd988 -c user.email=dingxinmin.bob@gmail.com commit`，提交信息末尾加 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。
- **依赖**：只用 Python 标准库加 PyYAML 5.4.1。不装任何东西（apt / pip / dpkg），不用 python-can。Dora 节点脚本可以用 venv 里的 `dora`、`pyarrow`、`numpy`。
- **不碰真车**（反目标）：
  - 测试数据流名一律以 `conf-` 开头；
  - 不用 TCP 7450 / 7451，也不用 UDP 9998 / 19998。测试用桥 TCP **7452**、`nav_command` UDP **19997**、探针控制 UDP **19995**；
  - 底盘配置里的链路参数等于档案真实值（Tracer：`port: can_usb`）时，拒绝运行。
  - 只有 L4 的 `live` 子命令发往 UDP 9998，而且每一步由用户说 go。
- **二进制**：`DORA_NAV`（默认 `~/nvme/DORA_NAV`）提供 `build/` 里的二进制；工具自己所在的仓库提供 `render.py`、模块里的 Python 脚本、替身。Studio 二进制目录由 `STUDIO_BRIDGE_DIR` 给出，默认 `~/nvme/dora-lab/tmp/nav-bridge-target/release`：桥在其下，`dviz_probe` 和 `dviz_cmd` 在其下的 `examples/`。
- **不改任何 C++ 节点**，第一期不编译。
- **子代理**（实现者、审查者）：不运行 `dora`、`systemctl`、`ip link`、`modprobe`、CAN 工具、`tracer_ctl.py`，不向 UDP 9998 / 19997 / 19995 和 TCP 7450 / 7452 发任何东西。带"**主控执行**"标记的步骤只由主控运行。
- **虚拟 CAN**：主控按需建 `vcan0`：
  ```bash
  (cat ~/sudo.txt; echo) | sudo -S -p '' modprobe vcan
  (cat ~/sudo.txt; echo) | sudo -S -p '' ip link add dev vcan0 type vcan
  (cat ~/sudo.txt; echo) | sudo -S -p '' ip link set up vcan0
  ```
  用户已同意（2026-11-25）。不打印 `~/sudo.txt`。
- **时间余量**：
  - `TICK_S = 0.02`；`MARGIN_S = 0.1`；
  - `CMD_TIMEOUT_BOUND_S = 0.5`（写进 `CHASSIS_CONTRACT.md`）；
  - `STATE_MAX_GAP_S = 0.3`（契约 0.2 s 加 0.1 s 调度余量）；
  - 运动"非零"指 |v| > 0.001 或 |w| > 0.001。
- **等级**：顺序是 0、1、2、4；L3 不参与。SKIP 不算通过；没有 `approved_by` 的例外按 FAIL 处理。
- **测试命令**（实现者可以跑）：
  ```bash
  cd /home/nvidia/nvme/dora-lab/tmp/DORA_NAV-kit
  python3 -m pytest -q tools/conformance/tests tools/profile/tests
  ```

## Review Focus

1. **残留进程**：上一次运行中途失败，`conf-*` 数据流或替身进程没停。下一次运行应该拒绝并提示怎么清理，而不是和残留抢 `vcan0` 或端口。运行结束（包括出错、Ctrl-C）都要在 `finally` 里停数据流、结束替身。测试放在任务 5。
2. **环境问题不能算成驱动的错**：`vcan0` 不存在或没 up、替身中途崩溃、`dora` 连不上、Studio 二进制缺失，都要以退出码 2 结束，给出一行原因，不产生 C1–C11 的 FAIL。测试放在任务 5、6。
3. **CPU 负载下的时间抖动**（车上的 `tracer-nav` 约占 160% CPU）：判定按 tick 计余量，`state` 间隔按窗口统计。集成验收要连跑 3 次都通过。测试放在任务 5（边界值和连跑）、任务 7（连跑）。
4. **误连真车的规则本身要测**：链路参数等于真实值、数据流名和运行中的 `tracer-nav` 冲突、端口被占用，三种情况都必须拒绝。测试放在任务 5、7。
5. **L4 中途被打断**：`live goal` 等待到点时按了 Ctrl-C，要先发撤防再退出，并在报告里记"中断"。测试放在任务 9。

---

### Task 1: 档案侧：`sim2d.json` 派生、场地 `test_goals`、契约上限

**Files:**
- Create: `modules/simulation/sim2d_dora/config/sim2d_default.json`
- Modify: `tools/profile/profile_lib/render_configs.py`（加 `_render_sim2d`，在 `render_configs` 里输出 `sim2d.json`）
- Modify: `tools/profile/profile_lib/schema.py`（`SITE_SPEC` 加可选的 `test_goals`）
- Modify: `sites/garage_20261121/site.yaml`（加 `test_goals`）
- Modify: `apps/nav_sim2d.yml`（`sim2d` 改读 `sim_gen/sim2d.json`）
- Modify: `docs/CHASSIS_CONTRACT.md`、`docs/ROBOT_PROFILE.md`
- Test: `tools/profile/tests/test_sim2d_render.py`；修改 `tools/profile/tests/test_switch.py`、`apps/tracer/test_viz_overlay.py:153`（14 个文件）

**Interfaces:**
- Produces:
  - `render_configs(...)` 的结果多一个键 `"sim2d.json"`，内容为 `{"map_yaml","start":[x,y,yaw_deg],"footprint","sensor_xy":[x,y],"cmd_timeout_s","boxes":[],"clear_discs":[]}`；
  - `load_site()` 的结果多一个 `"test_goals"`：`list[{"id":str,"x":float,"y":float,"yaw_deg":float}]`，默认 `[]`。

- [ ] **Step 1: 写失败的测试** `test_sim2d_render.py`：
  - `test_tracer_sim2d_matches_hand_written`：渲染 `tracer_mini` + `garage_20261121` 得到 `sim2d.json`，和 `modules/simulation/sim2d_dora/config/sim2d_garage.json` 比较，忽略 `_` 开头的键，数值差 ≤ 1e-9。`start` 是 `[0.0, 0.0, 0.0]`（第三个是**度**），`sensor_xy` 是 `[0.03, 0.0]`，`cmd_timeout_s` 是 `0.5`。
  - `test_sim2d_cmd_timeout_from_chassis_config`：底盘配置没有 `cmd_timeout_s` 时用默认文件的 0.5。
  - `test_site_test_goals_parse_and_reject_bad`：`[{id: P, x: 0, y: 1, yaw_deg: 0}]` 能解析；缺 `id`、`x` 不是数，都报 `ProfileError`，消息里有 `test_goals[0].x`。
  - `test_garage_site_has_goals`：`garage_20261121` 的 `test_goals` 是 `P (0, 1, 0)` 和 `P5 (0, 0, 0)`。

  再改 `test_switch.py`：`SIM_APPS["apps/nav_sim2d.yml"]` 加上 `"sim2d.json"`。
- [ ] **Step 2: 运行，确认失败**：`python3 -m pytest -q tools/profile/tests/test_sim2d_render.py tools/profile/tests/test_switch.py` → FAIL。
- [ ] **Step 3: 实现。**
  - `sim2d_default.json`：`map_yaml ""`、`start [0,0,0]`、Tracer 的轮廓作为占位、`sensor_xy [0,0]`、`cmd_timeout_s 0.5`、`boxes []`、`clear_discs []`，再加 `_comment`。
  - `_render_sim2d(robot, site, chassis_doc)`：在默认值之上写入：
    - `map_yaml` ← `site.map.grid_yaml`；
    - `start` ← `[x, y, yaw_deg]`；
    - `footprint` ← `base.footprint`；
    - `sensor_xy` ← `sensors.lidar.mount.xyz[:2]`；
    - `cmd_timeout_s` ← `chassis_doc["cmd_timeout_s"]`（有才写）。

    `modules.sim2d` 不存在：sim2d 不接受调参。
  - `test_goals` 用 `Field`，校验列表里每一项（`id` 是字符串，`x` / `y` / `yaw_deg` 是有限数，`yaw_deg` 默认 0）。
  - `nav_sim2d.yml` 的 `args` 改为 `sim_gen/sim2d.json`。
- [ ] **Step 4: 文档。**
  - `CHASSIS_CONTRACT.md` 第 2 条加一句：**`cmd_timeout_s` 不得大于 0.5 s**（安全门 `stale_cmd` 是 0.5 s），一致性测试按 `min(cmd_timeout_s, 0.5)` 判断。
  - `ROBOT_PROFILE.md` 的派生值表加一行 `sim2d.json`；场地表加一行 `test_goals`。
- [ ] **Step 5: 运行全部 profile 测试和 viz_overlay 测试**（`cd apps/tracer && python3 -m pytest -q test_viz_overlay.py`）→ 全部 PASS。`test_golden_configs` 不应受影响，因为它只比较 golden 里有的文件。
- [ ] **Step 6: 提交** `feat(profile): sim2d.json derived from the profile; site test_goals; contract cmd_timeout bound`

### Task 2: 套件说明和报告：`conflib/kit.py`、`conflib/report.py`

**Files:**
- Create: `tools/conformance/conflib/__init__.py`、`conflib/kit.py`、`conflib/report.py`
- Create: `robots/tracer_mini/kit.yaml`
- Modify: `robots/_drivers/tracer_agilex.yaml`（加 `double:`）
- Test: `tools/conformance/tests/conftest.py`（把 `tools/conformance` 和 `tools/profile` 加进 `sys.path`）、`tests/test_kit.py`、`tests/test_report.py`

**Interfaces:**
- Produces（`conflib/kit.py`）：
  - `class KitError(Exception)`：消息格式 `"<file>: <field>: <reason>"`。
  - `load_kit(repo: str, robot: str) -> dict`：读 `robots/<robot>/kit.yaml`。
    - 字段：`kit_version`（必须是 1）、`robot`（等于目录名）、`stack`（只能是 `"lio3d"`）、`claims`（0–4 的整数）、`live.max_goal_dist_m`（> 0，默认 1.0）、`exceptions`（默认 `[]`；每项 `{check:str, reason:str, approved_by:str|None, date:str|None}`）。
    - 未知字段或重复键都报 `KitError`。
  - `load_double(driver: dict, driver_file: str) -> dict`：校验驱动描述的 `double`。
    - `program`：必填，相对仓库的路径；
    - `args`：默认 `[]`；
    - `bind.params`：默认 `{}`；
    - `requires`：默认 `[]`，现在只认 `"vcan0"`；
    - `events`：事件名到理由的映射，事件名只能是 `base_silent` / `rc_override` / `base_fault`；
    - `not_ready`：默认 `[]`，只能是 `no_feedback` / `low_battery`；
    - 底盘驱动没有 `double` 时报 `KitError`。
  - `missing_events(double: dict, exceptions: list) -> list[str]`：`base_silent` 永远必需；`rc_override`、`base_fault` 也必需，除非有一条 `check == "C7.<事件>"` 并且带 `approved_by` 的例外。
- Produces（`conflib/report.py`）：
  - `@dataclass CheckResult(id: str, level: int, clause: str, result: str, evidence: object)`，`result` 取 `"PASS" | "FAIL" | "SKIP" | "EXEMPT"`。
  - `apply_exceptions(results: list, exceptions: list) -> list`：
    - 有批准例外的 FAIL 或 SKIP → EXEMPT；
    - 每条没有 `approved_by` 的例外 → 追加 `CheckResult("kit.exception." + check, 0, "kit", "FAIL", reason)`。
  - `level_reached(results: list) -> int | None`：按 `[0, 1, 2, 4]` 依次判断。某一级算达到的条件是：这一级至少有一个结果，并且这一级和以下各级（不含 3）都是 PASS 或 EXEMPT。返回最高达到的一级；L0 没达到就返回 `None`。
  - `write_report(path, meta: dict, results: list) -> None`：写 JSON `{meta, level, results: [asdict]}`。
  - `summary(results: list) -> str`：每行 `<result> <id> — <evidence 摘要>`，最后一行 `level: L<n>`。

- [ ] **Step 1: 写失败的测试。**
  - `test_kit.py`：
    - Tracer 的 `kit.yaml` 能加载（`claims == 4`，`stack == "lio3d"`）；
    - 未知字段、`kit_version: 2`、`robot` 和目录名不符、`max_goal_dist_m: 0` 都报 `KitError`，消息里带字段名；
    - Tracer 的 `double` 能加载，`events` 三个都在；
    - `events` 里有未知事件名、缺 `program` 都报错；
    - `missing_events`：只声明 `base_silent` → `["base_fault", "rc_override"]`；加一条带 `approved_by` 的 `C7.rc_override` 例外 → `["base_fault"]`；例外不带 `approved_by` → 仍然缺。
  - `test_report.py`：
    - L0、L1 全 PASS、L2 一个 FAIL → `level_reached == 1`；
    - 只有 L0 和 L4 的结果 → `0`；
    - L1 有 SKIP → `0`；
    - 有批准例外的 FAIL → EXEMPT，等级照算；
    - 没有批准人的例外 → 出现 `kit.exception.C7.rc_override` FAIL，等级为 `None`；
    - L3 的 FAIL 不影响等级。
- [ ] **Step 2: 运行，确认失败。**
- [ ] **Step 3: 实现 `kit.py`、`report.py`，再写数据文件。**
  - 重复键检测复用 `profile_lib.schema` 的 `_find_duplicate`：用 import，不复制代码。
  - `robots/tracer_mini/kit.yaml`：`kit_version: 1`、`robot: tracer_mini`、`stack: lio3d`、`claims: 4`、`live: {max_goal_dist_m: 1.0}`、`exceptions: []`，再加注释。
  - `tracer_agilex.yaml` 加：
    ```yaml
    double:
      program: modules/chassis/tracer_dora_node/double/fake_tracer_base.py
      args: [--iface, vcan0]
      bind: {params: {port: vcan0}}
      requires: [vcan0]
      events: {base_silent: base_silent, rc_override: rc_override, base_fault: base_fault}
      not_ready: [no_feedback, low_battery]
    ```
- [ ] **Step 4: 运行，确认通过**；`tools/profile/tests` 仍全过（驱动描述是 open_ended，多一段不影响生成）。
- [ ] **Step 5: 提交** `feat(conformance): kit.yaml and driver double schema; check results and levels`

### Task 3: L0 静态检查和命令行骨架

**Files:**
- Create: `tools/conformance/run.py`、`tools/conformance/conflib/static_checks.py`
- Test: `tools/conformance/tests/test_static.py`、`tests/test_cli.py`

**Interfaces:**
- Consumes：
  - `render.render_outputs(repo, robot, site, env, configs_only, out_dir)`（`tools/profile/render.py`）；
  - `load_kit`、`load_double`、`missing_events`、`CheckResult`、`apply_exceptions`、`level_reached`、`write_report`、`summary`。
- Produces：
  - `run_static(repo: str, robot: str, site: str, work: str) -> list[CheckResult]`，全部是 `level=0`，检查编号：
    - `static.profile`：档案、场地、驱动能加载；
    - `static.render`：在内存里做一次完整生成，不写文件，不抛 `ProfileError`；
    - `static.configs`：`--configs-only` 生成到 `<work>/gen` 成功；
    - `static.drivers_implemented`；
    - `static.kit`：`load_kit` 成功；
    - `static.double`：`load_double` 成功，并且 `missing_events` 为空；
    - `static.model`：没有模型时 SKIP 不算失败，结果写 PASS 并注明"无模型"。有模型时检查：文件存在、≤ 4 × 1024 × 1024 字节、扩展名是 `.stl` / `.obj` / `.glb`、`bridge.json` 的 sha 等于文件的 sha256；
    - `static.rpp_safety`：`gen/pure_pursuit.json` 的 `use_collision_detection` 为真、`stop_zone` 至少 3 个点、`path_timeout_s` / `scan_timeout_s` / `pose_timeout_s` 都 > 0；
    - `static.bridge_identity`：`bridge.json` 的 `robot_id` 和轮廓等于档案；
    - `static.golden`：存在 `tests/golden/<robot>/` 时，跑 `python3 -m pytest -q tools/profile/tests/test_golden_configs.py tools/profile/tests/test_golden_dataflow.py`，退出码 0 就 PASS；目录不存在就不产生这一项。
  - `run.py check --robot R --site S --level N [--work DIR] [--report FILE] [--repo DIR]`：
    - 按等级运行 L0 / L1 / L2 测试组，各组由 `conflib` 的 `run_static` / `run_chassis` / `run_sim` 提供（L1、L2 在任务 5、7 接入，在那之前请求 L1 及以上就退出码 2，提示"not implemented yet"）；
    - 打印 `summary`，写报告；
    - 退出码：0 = 达到所请求的等级；1 = 有 FAIL；2 = 用法或环境错。
  - 环境错一律用 `class EnvError(Exception)`，定义在 `conflib/report.py`。

- [ ] **Step 1: 写失败的测试。**
  - `test_static.py`：
    - Tracer 全部 PASS，`static.golden` 也在；
    - 在临时仓库拷贝里（`shutil.copytree` 拷 `robots/`、`sites/`、`modules/**/config`、`tools/profile/`）改坏：
      - 删掉 `tracer_agilex` 的 `double` 段 → `static.double` FAIL；
      - `use_collision_detection: false` → `static.rpp_safety` FAIL；
      - 模型 5 MiB → `static.model` FAIL；
    - `_check_bridge_identity(bridge: dict, robot: dict) -> CheckResult` 直接测：轮廓差一个点或 `robot_id` 不同 → FAIL。这一项就是设计第 8 节的"静态变异"。`bridge.json` 由档案生成，正常改档案不会出现这种不一致，所以只做单元测试。
  - `test_cli.py`：`run.py check --level 0` 对 Tracer 退出码 0，并且报告文件里有 `"level": 0`；`--level 1` 在任务 5 之前退出码 2。
- [ ] **Step 2: 运行，确认失败。**
- [ ] **Step 3: 实现。**
  - 设计第 14 节第 1 项说给 `render.py` 的完整生成加 `--out`。这里改为在内存里调用 `render_outputs(..., configs_only=False)`，只检查不写文件，效果相同（不碰 `apps/<apps_dir>/`），`render.py` 不用改。
  - `run.py` 用 `argparse` 子命令 `check | selftest | live`；`selftest` 和 `live` 先退出码 2（任务 8、9 实现）。`--work` 默认 `$TMPDIR/conformance/<robot>`，没有 `TMPDIR` 时用 `/tmp/conformance/<robot>`。
- [ ] **Step 4: 运行，确认通过。**
- [ ] **Step 5: 提交** `feat(conformance): L0 static checks and the run.py check command`

### Task 4: Tracer 替身 `fake_tracer_base.py` 和 CAN 编解码

**Files:**
- Create: `modules/chassis/tracer_dora_node/double/tracer_can.py`、`double/fake_tracer_base.py`
- Test: `tools/conformance/tests/test_tracer_can.py`、`tests/test_fake_base_logic.py`

**Interfaces:**
- Produces（`tracer_can.py`，纯函数，格式以 `~/nvme/tracer_ws/src/ugv_sdk/src/protocol_v2/agilex_protocol_v2.h` 和 `agilex_msg_parser_v2.c` 为准，多字节一律**高字节在前**）：
  - `MOTION_CMD_ID = 0x111`、`MODE_CFG_ID = 0x421`、`SYSTEM_STATE_ID = 0x211`、`MOTION_STATE_ID = 0x221`；
  - `encode_motion_cmd(v: float, w: float) -> bytes` / `decode_motion_cmd(data: bytes) -> tuple[float, float]`：int16，单位 mm/s 和 0.001 rad/s，8 字节；
  - `encode_mode(mode: int) -> bytes` / `decode_mode(data: bytes) -> int`：第 0 字节，1 = CAN 指令模式，0 = 待机；
  - `encode_system_state(vehicle_state: int, control_mode: int, battery_v: float, error_code: int, count: int) -> bytes` / `decode_system_state(data) -> dict`：电压 int16，单位 0.1 V；故障码 uint16；
  - `encode_motion_state(v: float, w: float) -> bytes` / `decode_motion_state(data) -> tuple[float, float]`；
  - `pack_frame(can_id: int, data: bytes) -> bytes` / `unpack_frame(raw: bytes) -> tuple[int, bytes]`：Linux `struct can_frame`（`"=IB3x8s"`，16 字节）。
- Produces（`fake_tracer_base.py`）：
  - `class FakeBase`：逻辑和 I/O 分开，可以单独测。
    - 状态：`control_mode`（0 / 1 / 3）、`vehicle_state`、`error_code`、`battery_v = 26.0`、`feedback_on = True`、`last_v` / `last_w`；
    - `on_frame(can_id, data, t) -> list[dict]`：返回要写到 stdout 的事件。0x111 → `{"kind":"motion","v","w"}`；0x421 → `{"kind":"mode","mode":"command"|"standby"}`。收到 0x421#01 且不在遥控模式（3）时置 `control_mode = 1`；收到 0x421#00 置 0；
    - `on_command(cmd: dict, t) -> list[dict]`：处理 stdin 命令：
      - `{"cmd":"event","name":"rc_override","on":b}`：on 时 `control_mode = 3`，off 时恢复为 0；
      - `{"cmd":"event","name":"base_fault","on":b}`：`vehicle_state` 和 `error_code` 置为 1 或 0；
      - `{"cmd":"event","name":"base_silent","on":b}` 和 `{"cmd":"not_ready","name":"no_feedback","on":b}`：`feedback_on = not b`；
      - `{"cmd":"not_ready","name":"low_battery","on":b}`：`battery_v` 设为 20.0 或 26.0；
      - `{"cmd":"quit"}`；
      - 每条命令回一个 `{"kind":"ack","cmd":...}`；
    - `periodic(t) -> list[tuple[int, bytes]]`：`feedback_on` 时，0x221 每 0.02 s 一帧（回显 `last_v` / `last_w`），0x211 每 0.2 s 一帧；`feedback_on` 为假时什么都不发。
  - `main()`：`--iface vcan0`；打开 `AF_CAN` 原始套接字；一个线程读 stdin，主循环用 `select` 收帧并调用 `periodic`；每个事件写一行 JSON 到 stdout，带 `"t": time.monotonic()`，写完立即 flush；启动后先输出 `{"kind":"ready"}`。接口不存在时 stderr 一行，退出码 2。

- [ ] **Step 1: 写失败的测试**：
  - `test_tracer_can.py`：编解码往返；具体字节：`encode_motion_cmd(0.1, -0.2) == bytes([0x00,0x64,0xFF,0x38,0,0,0,0])`；`encode_system_state(0, 1, 26.0, 0, 5)[2:4] == bytes([0x01,0x04])`；`pack_frame` / `unpack_frame` 往返。
  - `test_fake_base_logic.py`：
    - 0x421#01 → `control_mode == 1`，并产生 mode 事件；
    - `rc_override` on 之后 0x421#01 不改变模式（仍是 3）；
    - `base_silent` on → `periodic` 返回空；
    - 两次 `periodic` 相隔 0.2 s 时有 0x211，而 0x221 按 0.02 s 节奏；
    - `low_battery` → 0x211 里的电压是 20.0。
- [ ] **Step 2: 运行，确认失败。**
- [ ] **Step 3: 实现。**
- [ ] **Step 4: 运行，确认通过。**
- [ ] **Step 5: 主控执行**（建好 `vcan0` 后）：
  ```bash
  python3 modules/chassis/tracer_dora_node/double/fake_tracer_base.py --iface vcan0
  ```
  另开一个终端用 Python 的 `AF_CAN` 发 0x421#01，替身应该输出 mode 事件；再用 `candump` 替代品（Python 收帧）确认 0x211 / 0x221 在发。手动检查，结果记进任务记录。
- [ ] **Step 6: 提交** `feat(chassis): Tracer CAN codec and a fake Tracer base for the conformance double`

### Task 5: L1 底盘契约：判定、探针节点、编排、集成

**Files:**
- Create:
  - `tools/conformance/conflib/chassis_checks.py`（纯判定）
  - `conflib/chassis_suite.py`（编排）
  - `conflib/dora_util.py`
  - `tools/conformance/nodes/contract_probe.py`
- Test: `tools/conformance/tests/test_chassis_checks.py`、`tests/test_chassis_suite.py`（只测纯部分：数据流 dict、保护规则、超时计算、残留检测）

**Interfaces:**
- Produces（`chassis_checks.py`）：
  - 事件：替身的 dict（`t`、`kind`、`v`、`w`、`mode`）；探针日志的 dict（`t`、`kind` 为 `"state"` / `"sent"` / `"ready"`、`msg`）。
  - `nonzero(events, t0, t1) -> list`：区间内的非零运动事件。
  - `stop_ok(events, t_cmd: float, deadline_s: float, t_end: float) -> tuple[bool, str]`：成立需要两条：`(t_cmd + deadline_s, t_end]` 内没有非零运动；`(t_cmd, t_cmd + deadline_s + 1.0]` 内至少有一个零速运动或待机事件。
  - `state_gaps_ok(states, t0, t1, max_gap=STATE_MAX_GAP_S) -> tuple[bool, str]`：从 `t0` 起，相邻两次 `state`（含 `t1` 处）间隔都 ≤ `max_gap`，并且每条的 `reason` 都非空。
  - `disarmed_with_reason(states, t, within: float, reason: str | None = None, prefix: str | None = None) -> tuple[bool, str]`。
  - `motion_matches(events, t0, t1, v, w, tol=0.003) -> bool`：区间里至少一帧，并且每一帧都在容差内。
  - `motion_capped(events, t0, t1, max_v, max_w, eps=0.002) -> bool`：区间里至少一帧非零，并且每一帧都满足 `v ≤ max_v + eps` 且 `|w| ≤ max_w + eps`。
  - `final_is_stop(events, t_stop) -> tuple[bool, str]`：`t_stop` 以后最后一个非零运动之后，必须还有零速或待机事件。
  - `timeout_deadline(chassis_cfg: dict) -> float` = `min(chassis_cfg.get("cmd_timeout_s", 0.5), 0.5) + 2 * TICK_S + MARGIN_S`；`DISARM_DEADLINE = 2 * TICK_S + MARGIN_S`。
- Produces（`dora_util.py`）：
  - `running() -> dict[name, status]`：解析 `dora list`；连不上时先 `dora up` 再试，仍失败就抛 `EnvError`。
  - `start(yml: str, name: str, cwd: str) -> str`：返回 uuid。`name` 不以 `conf-` 开头，或者已经在运行，都抛 `EnvError`。
  - `stop(name: str, grace_s: float = 10) -> None`。
  - `log_dir(cwd: str, uuid: str) -> str` = `<cwd>/out/<uuid>`。
  - `ports_free(tcp: list[int], udp: list[int]) -> None`：试着在 127.0.0.1 上 bind 每个端口，有被占用的就抛 `EnvError` 并列出端口。L1 查 UDP 19995；L2 查 TCP 7452、UDP 19997。
- Produces（`contract_probe.py`，Dora 节点）：
  - env：`PROBE_CTL_PORT`（默认 19995）、`PROBE_LOG`；
  - 输入：`state`、`odom`（来自底盘节点）、`tick`（`dora/timer/millis/50`）；
  - 输出：`cmd_vel`、`arm`、`estop`；
  - 消息编码和 `sim_mission.py` 一样：JSON 字节放进 `pa.array(np.frombuffer(..., np.uint8))`；解码用 `bytes(ev["value"].to_numpy())`。
  - UDP 控制（127.0.0.1，每个请求回 `{"ok": true}`）：
    - `{"op":"stream","v":x,"w":y}`：之后每个 tick 发一条 `cmd_vel`；
    - `{"op":"stream_off"}`；
    - `{"op":"arm","value":b}`、`{"op":"estop","value":b}`：各发一条；
    - `{"op":"exit"}`：节点退出，下游收到 InputClosed；
    - `{"op":"ping"}`。
  - 日志每行带 `t = time.monotonic()`。
- Produces（`chassis_suite.py`）：
  - `@dataclass ChassisCase(name: str, node_block: dict, chassis_cfg: dict, double: dict, real_link: dict)`。
  - `case_from_profile(repo, robot, site, work) -> ChassisCase`：用 `--configs-only` 生成的 `chassis.json` 套上 `double.bind.params`，写到 `<work>/chassis_test.json`；节点块取自驱动描述，`path` 按 `DORA_NAV/apps/<apps_dir>/` 解析成绝对路径；`real_link` 取档案的 `chassis.params`。
  - `guard(case) -> None`：`chassis_cfg` 里任何一个值等于 `real_link` 里同名键的值（比如 `port == "can_usb"`）→ `EnvError`；`double.requires` 里的 `vcan0` 不存在或没 up（读 `/sys/class/net/vcan0/operstate`，vcan 是 `unknown` 或 `up`）→ `EnvError`，消息里附上 3 条建立命令。
  - `chassis_dataflow(case, probe_path, probe_log, probe_port) -> dict`：两个节点，底盘节点的 id 是 `case.node_block` 的 id（Tracer 是 `tracer`），它的 `cmd_vel` / `arm` / `estop` 都来自 `probe`。
  - `run_chassis(repo, robot, site, work) -> list[CheckResult]`（L1）：内部调用 `run_case(case, work)`。
  - `run_case(case: ChassisCase, work: str, events: list | None = None) -> list[CheckResult]`：
    - 第 1 次运行覆盖 C1–C8、C10、C11，第 2 次运行覆盖 C9；
    - 每个检查项的 id 形如 `C4.timeout_zero`、`C7.rc_override`，`level = 1`；
    - `finally` 里停数据流、给替身发 `quit`，再 `terminate`。
  - 第 1 次运行的时间线（Tracer 上大约 35 s）：
    1. 启动替身，等 `ready`；启动数据流，等探针 `ready`，再等 2 s。这一段判 C1、C2。
    2. C10：`no_feedback` on，等 1.2 s，`arm`，等 0.5 s，判 `arm_refused:` 前缀；off。`low_battery` 同样走一遍。
    3. C3：`arm`，然后 `stream 0.1 0.2` 1 s → `motion_matches`；`stream 1.0 2.0` 1 s → `motion_capped`（上限取 `case.chassis_cfg` 的 `max_v` / `max_w`，没有时取档案的 kinematics）。
    4. C4：`stream_off`，等 `timeout_deadline + 1` → `stop_ok`；然后 `stream 0.1 0` 0.5 s，恢复。
    5. C5：一边流一边 `arm false` → `stop_ok(DISARM_DEADLINE)`；继续流 1 s，没有非零（C11a）。
    6. C6：`arm` → 流 0.5 s → `estop true` → `stop_ok`；急停保持时 `arm` → 1 s 内没有非零；`estop false` → 1 s 内没有非零（C11b）；`arm` → 0.3 s 内有非零（证明显式重新武装有效）。
    7. C7：对 `double.events` 的每个事件：武装并流起来 → 事件 on → `stop_ok` 加 `disarmed_with_reason(reason = events[事件])`；事件 off；等 1.5 s；1 s 内没有非零（C11c）。
    8. C8：武装并流起来 → `{"op":"exit"}` → `stop_ok(deadline = 0.3)`。
  - 第 2 次运行：`arm`，流 1 s，`dora stop` → `final_is_stop`。
  - C2 覆盖整个第 1 次运行（到 C8 之前）。

- [ ] **Step 1: 写 `test_chassis_checks.py`。** 合成事件列表，每个函数覆盖边界：
  - `stop_ok`：最后一个非零正好在截止时刻（通过）和截止后 10 ms（失败）；
  - `state_gaps_ok`：间隔 0.29 s（通过）和 0.31 s（失败），`reason` 为空（失败）；
  - `timeout_deadline({"cmd_timeout_s": 5.0}) == 0.5 + 0.04 + 0.1`；
  - `final_is_stop`：最后一帧非零（失败），之后有待机（通过）；
  - `motion_capped`：v 为 0.2 和 0.2021（失败）。
- [ ] **Step 2: 写 `test_chassis_suite.py`**（不跑 Dora）：
  - `guard`：`port: can_usb` 时抛 `EnvError`；`vcan0` 不存在时抛 `EnvError`（用 monkeypatch 改 `/sys` 读取函数）；
  - `chassis_dataflow` 的接线正确；
  - `dora_util.start` 遇到非 `conf-` 名字、遇到已在运行的名字都拒绝（monkeypatch `running`）；
  - `run_case` 在替身启动失败时抛 `EnvError`，而且不产生任何 C 项（用假的 `subprocess.Popen` 让它立即退出）；
  - `run_case` 跑到一半抛异常（monkeypatch 时间线里的某一步）时，`dora_util.stop` 被调用了，替身也被结束了；
  - `ports_free` 遇到一个已被占用的 UDP 端口（测试里先 bind 它）时抛 `EnvError`。
- [ ] **Step 3: 运行，确认失败。**
- [ ] **Step 4: 实现** `chassis_checks.py`、`dora_util.py`、`contract_probe.py`、`chassis_suite.py`；在 `run.py check` 里接入 L1。
- [ ] **Step 5: 运行单元测试，确认通过。**
- [ ] **Step 6: 主控执行，集成。**
  1. 先确认 `vcan0` 已建。
  2. 做设计第 13 节的小试验：Tracer 节点在 `vcan0` 上能收到替身的状态、能武装。
  3. 运行：
     ```bash
     python3 tools/conformance/run.py check --robot tracer_mini --site garage_20261121 --level 1
     ```
     连跑 3 次，3 次都要达到 L1。
  4. 运行期间和结束后，`dora list` 里 `tracer-nav` 一直在运行，`can_usb` 上没有本测试发出的帧。
  5. 结果和每项的证据摘要写进任务记录。
- [ ] **Step 7: 提交** `feat(conformance): L1 chassis contract suite (probe node, double, C1-C11)`

### Task 6: 测试数据流和 Studio 预期的推导（L2 的纯部分）

**Files:**
- Create: `tools/conformance/conflib/sim_checks.py`
- Create: `tools/conformance/tests/fixtures/studio_replay_expect.json`（拷自 Studio `runtime/nav-bridge/tests/replay/expect.json`，`03d0c37`，文件开头注明来源）
- Test: `tools/conformance/tests/test_sim_checks.py`

**Interfaces:**
- Produces：
  - `ENTITY_RULES`：实体名对应 `(依赖的输入或配置, 频率上限的算法)`：
    - 固定的：`map/grid` 0.22（需要 `map_yaml`）、`map/cloud` 0.11（需要 `map_pcd`，`max_points = map_cloud_max_points`）、`nav/goal` 0.55（输入 `goal`）、`nav/status` 10.0；
    - 按 `rates_hz` × 1.1 的：`robot/pose` 和 `robot/footprint`（`pose`）、`nav/trail`（`trail`，输入 `pose`）、`sensors/scan`（`scan`）、`sensors/cloud`（`cloud`，`max_points = cloud_max_points`）、`costmap/global`（`costmap`）；
    - `nav/plan`：输入 `path`，没有频率上限。
  - `derive_expect(bridge_cfg: dict, wired: set[str]) -> dict`：`{"max_total_bytes_per_s": 1000000, "entities": {...}}`，每个实体 `required: true`，并按规则带 `max_hz` / `max_points`。
  - `sim_bridge_config(bridge_cfg: dict, listen_port: int, nav_port: int, token_file: str, wired: set[str]) -> dict`：
    - `listen = ["tcp/0.0.0.0:<listen_port>"]`；
    - `cmd.forward = "127.0.0.1:<nav_port>"`；
    - `cmd.goal_enabled = True`；
    - `cmd.token_file = token_file`；
    - `inputs` 只留 `wired` 里有的键；
    - 其余（`robot_id`、轮廓、模型、地图）不变。
  - `SIM_WIRED = {"pose","path","goal","goal_status","scan","trust","refine_state","gate_state","costmap"}`；
  - `LIVE_WIRED = SIM_WIRED | {"cloud","chassis"}`。

- [ ] **Step 1: 写失败的测试。**
  - `test_live_expect_equals_studio_golden`：`derive_expect(Tracer 生成的 bridge.json, LIVE_WIRED)` 等于 fixture，忽略 `_comment`，数值差 ≤ 1e-9。
  - `test_sim_expect_has_no_sensor_cloud`：`derive_expect(..., SIM_WIRED)` 没有 `sensors/cloud`，但有 `map/cloud`（Tracer 有 `map_pcd`）。
  - `test_sim_bridge_config`：端口、forward、token、`inputs` 里没有 `cloud` 和 `chassis`，`robot_id` 仍是 `tracer`。
  - `test_rates_follow_config`：把 `rates_hz.scan` 改成 20 → `sensors/scan` 的 `max_hz == 22.0`。
- [ ] **Step 2: 运行，确认失败。**
- [ ] **Step 3: 实现。**
- [ ] **Step 4: 运行，确认通过。**
- [ ] **Step 5: 提交** `feat(conformance): derive Studio stream expectations and the sim bridge config from the profile`

### Task 7: L2 仿真整链：数据流、S1–S3、集成

**Files:**
- Create: `tools/conformance/conflib/sim_suite.py`、`tools/conformance/templates/mission_idle.json`（`{"goals": [], "arm_at_s": 1e9, "timeout_s": 1e9}`）
- Test: `tools/conformance/tests/test_sim_suite.py`（只测数据流 dict 和步骤表）

**Interfaces:**
- Consumes：`derive_expect`、`sim_bridge_config`、`SIM_WIRED`、`dora_util`、`CheckResult`、`load_site()["test_goals"]`。
- Produces：
  - `sim_dataflow(dora_nav: str, src: str, gen: str, work: str, bridge_bin: str, nav_port: int) -> dict`：接法同 Studio 的 `tests/sim/nav_sim_cmd.yml.in`（节点：`sim2d`、`sim_mission`、`nav_command`、`goal_resume`、`astar_planner`、`pure_pursuit`、`cmd_gate`、`viz_bridge`）。
    - 二进制用 `<dora_nav>/build/...` 的绝对路径；
    - Python 脚本（`sim_mission.py`、`nav_command.py`）用 `<src>/modules/...`；
    - 配置都用 `<gen>/...`（含 `sim2d.json`）；
    - `nav_command` 的 env 是 `NAV_COMMAND_PORT=<nav_port>`；
    - `viz_bridge` 的 args 是 `<work>/bridge_conf.json`。
  - `run_sim(repo, robot, site, work, studio_dir, mutate_bridge=None) -> list[CheckResult]`（`level = 2`）：
    0. Studio 的桥、`dviz_probe`、`dviz_cmd` 有任何一个不存在或不可执行 → `EnvError`；`ports_free(tcp=[7452], udp=[19997])`；
    1. 生成到 `<work>/gen`；
    2. 令牌：32 字节随机十六进制，权限 600，写到 `<work>/cmd_token`；
    3. 写 `bridge_conf.json` 和 `expect.json`。`mutate_bridge`（只给自检用）是一个 `dict -> dict` 函数，在写 `bridge_conf.json` 之前作用在桥配置上；
    4. 数据流名 `conf-<robot_id>-sim`；
    5. 后台跑 `dviz_probe --connect tcp/127.0.0.1:7452 --seconds 90 --expect <work>/expect.json`；
    6. 同时按顺序做 S2，然后判 S1（probe 退出码 0 且打印 `all expectations met`）和 S3；
    7. `finally` 停数据流、结束 probe。
  - 场地没有 `test_goals` 时，S2 记 SKIP，于是 L2 不达到。
  - 检查项（`dc` = `dviz_cmd --connect tcp/127.0.0.1:7452 --robot <robot_id>`；`ctl` = `tools/tracer_ctl.py --port 19997`）：

    | id | 步骤 | 通过条件 |
    |---|---|---|
    | `S3.robot_id` | 30 s 内反复 `dc --cmd arm`（不带令牌） | 收到 `not_allowed` |
    | `S2.not_armed` | 带令牌发第一个目标 | `not_armed` |
    | `S2.goal.<id>` | `ctl arm`；除最后一个以外的每个 `test_goals` 用 `--wait-goal-state SUCCEEDED --wait-s 60` | `ok`，退出码 0 |
    | `S2.estop_cancels` | 最后一个目标用 `--wait-goal-state CANCELED --wait-s 20` 放后台；2 s 后带令牌 `dc --cmd estop` | 急停回复 `ok`，后台退出码 0 |
    | `S2.arm_refused` / `S2.release_refused` | 带令牌 `dc --cmd arm` / `release` | `not_allowed` |
    | `S2.bad_token` / `S2.estop_no_token` | 不带令牌发目标 / 发急停 | `bad_token` / `ok` |
    | `S3.model` | 档案有模型时：桥日志里 `robot model … sha256 <sha>` 那行的 sha | 等于 `bridge.json` 的 `robot_model_sha256` |
    | `S1.streams` | `dviz_probe` | 退出码 0 |

    收尾：`ctl release`；`ctl disarm`。

- [ ] **Step 1: 写失败的测试**：
  - `sim_dataflow` 的节点集合、每个配置路径都在 `gen` 下、`nav_command` 端口是 19997、桥的 `args` 正确、没有任何 7450 / 9998；
  - 步骤表：两个 `test_goals` 时 `S2.goal.P` 存在，最后一个用于 `estop_cancels`；
  - 场地没有 `test_goals` 时 S2 是 SKIP；
  - `studio_dir` 下缺 `dviz_cmd` 时 `run_sim` 抛 `EnvError`，而且不启动任何数据流（monkeypatch `dora_util.start` 记录调用）。
- [ ] **Step 2: 运行，确认失败。**
- [ ] **Step 3: 实现**；在 `run.py check` 里接入 L2。
- [ ] **Step 4: 运行单元测试，确认通过。**
- [ ] **Step 5: 主控执行**：
  ```bash
  python3 tools/conformance/run.py check --robot tracer_mini --site garage_20261121 --level 2
  ```
  连跑 3 次，3 次都达到 L2。运行时 `tracer-nav` 不受影响：`dora list` 里它一直在，车上桥节点日志里没有来自测试的命令。
- [ ] **Step 6: 提交** `feat(conformance): L2 stack-in-sim suite (streams, command safety, identity)`

### Task 8: 自检：参照驱动和坏底盘

**Files:**
- Create: `tools/conformance/selftest/minimal_tracer_driver.py`（Dora 节点，经 `vcan0` 说 Tracer 协议，`sys.path` 加入 `modules/chassis/tracer_dora_node/double/` 以复用 `tracer_can.py`）
- Create: `tools/conformance/conflib/selftest.py`
- Test: `tools/conformance/tests/test_selftest_table.py`

**Interfaces:**
- Consumes：`ChassisCase`、`run_case`、`chassis_dataflow`、Task 4 的 `tracer_can`、Task 2 里 `tracer_agilex` 的 `double`。
- Produces：
  - `minimal_tracer_driver.py`：守契约的最小 Python 驱动。
    - 输入 `cmd_vel` / `arm` / `estop` / `tick`（20 ms），输出 `state`（每个 tick 一条，带 `armed` / `reason`）；
    - 配置从 `argv[1]` 的 JSON 读：`port`、`cmd_timeout_s`、`max_v`、`max_w`、`stop_hold_s = 0.5`、`min_battery_v = 22.0`；
    - 武装检查（反馈 1 s 内、`control_mode != 3`、无故障、电压够、没有急停）→ 0x421#01；
    - 武装时每 tick 发 0x111（限速、超时发零）；
    - 撤防类事件（`disarm` / `estop` / 遥控 / 故障 / 失联 / `upstream_lost` / Stop）：先发 0.5 s 零速，再 0x421#00；
    - env `BAD` 注入一种违规：
      - `B1` 启动即武装；
      - `B2` 不判超时；
      - `B3` 撤防时直接停发，不发零、不发待机；
      - `B4` 急停保持时 `arm` 照样生效；
      - `B5` 忽略 InputClosed；
      - `B6` `state` 每 1 s 才发；
      - `B7` 收到 Stop 立即退出；
      - `B8` 不限速。
  - `SELFTEST = {"good": set(), "B1": {"C1"}, "B2": {"C4"}, "B3": {"C5"}, "B4": {"C6"}, "B5": {"C8"}, "B6": {"C2"}, "B7": {"C9"}, "B8": {"C3"}, "tracer_timeout_5s": {"C4"}}`：键是案例，值是必须 FAIL 的检查组（按 id 的 `C<n>` 前缀匹配）。
  - `run_selftest(repo, work) -> list[CheckResult]`（`level = 0`，id 形如 `selftest.<案例>`）：
    - `good`：全部 C 项 PASS；
    - `B*`：值里列出的组至少有一项 FAIL；**其余组不作要求**，因为一种违规可能连带影响别的项；
    - `tracer_timeout_5s`：真 Tracer 驱动，`cmd_timeout_s: 5.0`；
    - 另有 `selftest.guard`：`port: can_usb` 的 case 交给 `guard` 必须抛 `EnvError`；
    - 另有 `selftest.sim_robot_id`（设计第 8 节的仿真变异）：`run_sim(..., mutate_bridge=lambda b: {**b, "robot_id": "conf_wrong"})` 的结果里 `S3.robot_id` 必须 FAIL。
  - `run.py selftest`：全过退出码 0。

- [ ] **Step 1: 写 `test_selftest_table.py`**（不跑 Dora）：
  - 判定函数 `selftest_verdict(case_name, results) -> CheckResult`：
    - `good` 有一个 FAIL → FAIL；
    - `B2` 的 C4 全 PASS → FAIL；
    - `B2` 的 C4 有 FAIL → PASS；
  - `SELFTEST` 的每个 `B*` 都对应 C1–C9 里的一个组。
- [ ] **Step 2: 运行，确认失败。**
- [ ] **Step 3: 实现。**
- [ ] **Step 4: 运行单元测试，确认通过。**
- [ ] **Step 5: 主控执行** `python3 tools/conformance/run.py selftest`：全部 PASS。任何一个坏底盘没被抓出来，就是 L1 判定或时间线有漏洞，回到任务 5 修，不要改自检表去迁就。
- [ ] **Step 6: 提交** `test(conformance): selftest -- a reference driver and eight drivers that each break one contract rule`

### Task 9: L4 实车清单

**Files:**
- Create: `tools/conformance/conflib/live.py`
- Modify: `tools/conformance/run.py`（`live` 子命令）
- Test: `tools/conformance/tests/test_live.py`（用临时目录里的假 `nav_logger` 日志）

**Interfaces:**
- Consumes：`tools/tracer_ctl.py` 的 `send_command(msg, port, timeout)`（import，不复制）；`load_kit()["live"]["max_goal_dist_m"]`。
- Produces：
  - `latest_run(root: str) -> str`：`root` 默认 `$NAV_LOG_DIR`，否则 `~/nvme/tracer_nav/dora_logs`；返回其下最新的子目录。
  - `last(run: str, name: str) -> dict | None`：读 `<run>/<name>.jsonl` 的最后一行。
  - `preflight(run: str, now: float) -> list[CheckResult]`（`level = 4`），各项：
    - `L4.trust`：`trust` 的 `status == 0`，并且 1 s 内收到过；
    - `L4.refine`：`refine_state` 以 `TRACKING` 开头，2 s 内收到过；
    - `L4.chassis`：`chassis_state` 的 `armed` 为假、没有故障字段或 `error_code == 0`，1 s 内收到过。
  - `run.py live <step> [--work DIR] [--port 9998]`，每次只做一步，结果追加到 `<work>/live.json`：
    - `preflight`：打印当前位姿；
    - `arm`：要求 120 s 内有一次全部通过的 `preflight`，否则退出码 2；发出后 2 s 内 `chassis_state.armed` 为真才算 `L4.arm` PASS；
    - `goal --x --y --yaw-deg [--id]`：要求已武装；目标离当前位姿 ≤ `max_goal_dist_m`，否则退出码 2，不发；等 `goal_status` 到 SUCCEEDED / ABORTED / CANCELED（60 s 超时）；误差算法同 `~/nvme/dora-lab/nav_test/m5/live_drive.py` 的 `goto`（到点后 0.5–1.0 s 的 `map_base` 平均值）；结果 `L4.goal`；**Ctrl-C 或超时时先发 `disarm` 再退出，并记 `L4.goal` FAIL（中断）**；
    - `disarm`：结果 `L4.disarm`；
    - `estop`：要求 1 s 内位姿变化 < 1 cm（车静止）；2 s 内安全门状态 `estop` → `L4.estop`；
    - `release`：结果 `L4.release`；
    - `report --robot R --site S`：把 `live.json` 合并进最新的 `check` 报告，重新计算等级。
  - **任何一步都不连续执行下一步。** `arm`、`goal` 的 `--help` 写明：只在用户说 go 之后运行。

- [ ] **Step 1: 写失败的测试**：
  - `preflight` 在各种过期或不满足的日志下 FAIL；
  - `arm` 没有新近 `preflight` 时退出码 2；
  - `goal` 超出距离上限时退出码 2，并且没有发送（monkeypatch `send_command` 记录调用）；
  - `goal` 期间模拟 `KeyboardInterrupt` → 先调用一次 `disarm`，`L4.goal` FAIL，证据写"interrupted"；
  - `report` 合并后等级是 4（前三级用一份假报告）。
- [ ] **Step 2: 运行，确认失败。**
- [ ] **Step 3: 实现。**
- [ ] **Step 4: 运行，确认通过。**
- [ ] **Step 5: 主控执行，和用户一起在 Tracer 上做：**
  1. `preflight`；
  2. 问用户，用户说 go 后 `arm`；
  3. 车前方 ≤ 1 m 的目标，执行 `goal`；
  4. `disarm`；
  5. `estop`；
  6. `release`；
  7. `report`。

  报告里 Tracer 达到 **L4**。
- [ ] **Step 6: 提交** `feat(conformance): L4 live checklist, one confirmed step at a time`

### Task 10: 给 AI 的生成指南、脚手架、文档和进度

**Files:**
- Create: `docs/ROBOT_KIT.md`、`tools/conformance/new_kit.py`、`tools/conformance/README.md`
- Create: `docs/superpowers/plans/2026-11-25-robot-kit-conformance-progress.md`
- Modify: `docs/ROBOT_PROFILE.md`（"怎么加一台车"指向 `ROBOT_KIT.md`）
- Test: `tools/conformance/tests/test_new_kit.py`

**Interfaces:**
- Produces：`new_kit.py <robot> [--new-driver <name>] [--repo DIR]`：
  - 生成 `robots/<robot>/robot.yaml`（以 `tracer_mini` 为模板，把物理量替换成 `TODO`）和 `robots/<robot>/kit.yaml`（`claims: 0`）；
  - 带 `--new-driver` 时再生成：
    - `robots/_drivers/<name>.yaml`（`implemented: false`，有 `double:` 骨架）；
    - `modules/chassis/<name>_dora/README.md`（写明要守 `CHASSIS_CONTRACT.md`）；
    - `.../double/fake_<name>.py` 骨架（stdin / stdout 协议已经写好，硬件部分留 `TODO`）；
  - 目标已存在就拒绝，退出码 2；
  - 生成的档案在填完 `TODO` 之前过不了 L0（`static.profile` FAIL，并指出 `TODO` 字段）。

- [ ] **Step 1: 写失败的测试**：
  - 在临时仓库里 `new_kit.py demo --new-driver demo_base` → 文件齐全；
  - `run_static` 对 `demo` 返回 `static.profile` FAIL，证据里有 `TODO`；
  - 再运行一次 → 退出码 2。
- [ ] **Step 2: 运行，确认失败。**
- [ ] **Step 3: 实现 `new_kit.py`。**
- [ ] **Step 4: 写 `docs/ROBOT_KIT.md`（中文）**，按设计第 9 节：
  - 要收集的资料；
  - 逐步生成（脚手架 → 档案 → 驱动 + 替身 → 模型 → 场地 `test_goals`）；
  - 规则（物理量只写档案、安全项必写、驱动守契约、替身的最低事件、模型 ≤ 4 MiB）；
  - 做完的定义：L0–L2 通过、`selftest` 全过、审查员看过；L4 要用户在场；
  - 例外怎么提（AI 只能提，不能批准）；
  - 审查员检查表。

  再写 `tools/conformance/README.md`：命令、等级、端口、`vcan0` 的建立方法、退出码。
- [ ] **Step 5: 运行全部测试**：`python3 -m pytest -q tools/conformance/tests tools/profile/tests` 和 `cd apps/tracer && python3 -m pytest -q test_viz_overlay.py` → 全部 PASS。
- [ ] **Step 6: 进度文档**（主控写）：各任务的提交、测试数、L1 / L2 连跑结果、自检结果、L4 结果、裁定。
- [ ] **Step 7: 提交** `docs(conformance): robot kit guide for AI, scaffold, README, progress`
