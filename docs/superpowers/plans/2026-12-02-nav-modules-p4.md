# 导航模块化 P4：2D Tracer 在实车场地上拿到 level 4 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `agilex_tracer_mini_2d` 在实车场地 `tracer_garage_carto` 上自己过 L0–L2，再加一次正式的实车 L4，合成 level 4；Tracer 包写 `claims: 4`。

**Architecture:**
- **核心：** `site.yaml` 加可选的 `replay: {<模块>: <文件>}`（`robot_profile` 1.4）。L1-loc 先用场地给的数据集，没有才用模块自己的。L0 加一项 `static.site_replay`。
- **Tracer 包：** `tracer_garage_carto` 去掉 `map.grid_yaml`，规划器、Studio 桥、sim2d 都用 carto2d 地图包自带的栅格（和定位同一个钉住的版本）；场地写上自己的数据集；一个脚本在这个场地上录数据。
- **部署和实车：** Orin 上照 P3 的做法做候选、切换；检查报告和实车 L4 在同一个工作区里合成 `report_l4.json`。

**Tech Stack:** Python 3.10，PyYAML，pytest；dora-rs 1.1.0；bash（部署脚本）。核心这次不改 C++。

**Spec:** `docs/superpowers/specs/2026-12-02-nav-modules-p4-design.md`（用户 2026-12-02 批准，提交 `935399a`）。上级规格 `docs/superpowers/specs/2026-11-29-nav-modules-design.md` 第 14 节 P4 那一行。

## Global Constraints

- **仓库和工作区：**
  - 核心：`~/nvme/dora-lab/tmp/DORA_NAV-r4docs`，分支 `feature/nav-modules-p4`，从 `origin/feature/hunter-se` 的 `88ae13d` 开（设计提交 `935399a` 已经在上面）。`build/` 是 P3 的全量编译，C++ 没变，直接用。
  - Tracer 包：工作克隆 `~/nvme/dora-lab/tracer_node/tracer-mini-dora-node-p4`，`git clone --no-hardlinks` 部署在用的克隆 `~/nvme/dora-lab/clean/pkgs_88ae13d/tracer-mini-dora-node`，`origin` 改成 `https://github.com/bobdingAI/tracer-mini-dora-node.git`，分支 `feature/garage-carto-l4`，从 `master` 的 `9aed412` 开。
  - `dora-nav-lidar2d`、`dora-nav-cartographer` 不改：只读着用 `~/nvme/dora-lab/clean/pkgs_88ae13d/` 下的两个（`f895064`、`a09c6d7`，已编译）。
- **部署在用的东西一个字都不碰：** `clean/DORA_NAV_*`、`clean/pkgs_*`、`tracer_node/{tracer-mini-dora-node,dora-nav-lidar2d,dora-nav-cartographer}`（不 pull、不改、不在里面写文件）、`~/.config/dora-nav`、`dora-nav` unit。只有任务 6 在用户 go 以后换 unit。
- **用户的 go：** 合并 PR（任务 5、8）、切换 Orin 的 unit（任务 6）、车上的每一步（任务 7）各自要用户明说 go。任务 1–4 不需要。
- **接口版本：** `robot_profile` 1.3 → 1.4（次版本：site 的 `replay:`）。`module_description` 不动（1.1）。照 `contracts/README.md` 的规则改 `versions.yaml`、`CHANGELOG.md`、`ROBOT_PROFILE.md`、测试里钉死的版本号。
- **生成物不进仓库：** 新数据集 `/home/nvidia/nvme/tracer_slam/datasets/tracer_mini_2d_garage_carto.navrec`。真图 `garage_20261201_carto_core`（当前版本 `20261202T172325Z`）只读着用，不重建。
- **不变的东西：** 渲染矩阵 tree/packages same；`tracer_mini` L2 70、`ref_ackermann` L2 72、Tracer 包（3D）L2 69、`twod_noisy` L0–L2 80、selftest 25/25、ctest 546/546 照过（这些场地都没有 `replay:`，L0 不多一项）。
- **新的期望：** `sim_garage_carto`、`tracer_garage_carto` 的 L0–L2 各 81 PASS（80 加 `static.site_replay`），level L2。
- **命名和边界：** 没有 ROS；`core_boundary.py names` 0 FAIL；核心代码和文档里不出现 `cartographer`、`carto2d`（核心的例子和测试用夹具模块 `test_loc_noisy`）。
- **测试：** 只用仿真和 vcan0（vcan0 每次开机要重建：`sudo -S -p "" sh -c 'modprobe vcan && ip link add dev vcan0 type vcan && ip link set up vcan0' < ~/sudo.txt`，不打印那个文件）；数据流名字 `conf-*`；不停 `tracer2d-nav`，不执行 `dora destroy`、`down`、`up`；不打开串口和 CAN 设备（任务 7 的实车步骤除外）。
- **Git：** 只 `git add` 明确的路径；`git -c user.name=bobd988 -c user.email=4655609+bobdingAI@users.noreply.github.com commit`，说明最后一行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`；PR 正文最后一行 `🤖 Generated with [Claude Code](https://claude.com/claude-code)`；推送只在任务 5、8，并且要用户同意过这一步。
- **环境：** `source ~/dora-lab/env.sh; export PATH=/home/nvidia/dora-lab/.venv/bin:$PATH PYTHONDONTWRITEBYTECODE=1 TMPDIR=/home/nvidia/nvme/dora-lab/tmp PYTHONPATH=/home/nvidia/nvme/dora-lab/pydeps/zenoh`；包的测试要 `DORA_NAV_CORE=<核心>`。

## 我替用户做的决定（交计划时列给用户）

1. **`static.site_replay` 只在场地有 `replay:` 时出现。** 别的场地 L0 一项不多，现有的 L2 数字不变。错了的代价：没有 `replay:` 的场地看不到这一项（本来也没什么可查）。
2. **场地的 `replay:` 键是模块描述的 `module` 名，值是绝对路径或相对场地目录；不再到 `$NAV_DATASETS` 里找。** 场地写死哪个文件就是哪个文件。错了的代价：换机器要改场地文件里的路径（和 `map:` 一样）。
3. **实车场地那一圈的路点：** `1.0,0.0;3.0,0.0;3.1,1.45;0.5,1.45;0.0,0.5;-0.06,0.015`，最后朝向 4.4°。2026-12-02 在真图栅格上算的：离占据格或未知格至少 0.67 m（车体最远的角离原点 0.37 m）。`sim_garage_carto` 那一圈的第二段在 y = −0.3，真图上只有 0.37 m，所以挪到 y = 0。
4. **录数据用一个新脚本 `tools/garage_carto_dataset.sh`**（只录数据，不建图）；`tools/sim_garage_carto.sh` 不改行为。
5. **检查报告和实车 L4 用部署的 unit 的工作区**（3D Tracer 在 R4 也是这样）：`ws/tracer2d_<核心短提交号>`。
6. **任务 3 的探测是一道闸：** `tracer_garage_carto` 的 L2 里 `S.loc_in_loop`、`S.loc_accuracy` 不过，就停下来问用户（设计第 6 节第一个风险），不自己改仿真世界。
7. **`claims: 4` 那次提交不再切 Orin：** 只改 kit 和记录，车上跑的东西不变。

## Review Focus

1. 场地写的数据集文件不在：环境错误，消息写明场地文件和 `replay.<模块>` 这一行，在底盘套件之前报；**不**退回去用模块自己的数据集（任务 2 的测试）。
2. 场地写的数据集是给别的场地录的：9 项 `loc.*` SKIP，evidence 写明场地给的那个文件（任务 2 的测试）。
3. `replay:` 的坏写法：不是表、值是空串、键不合模块名的规则、路径以 `~` 开头、相对路径：前四个在加载时报错并写明字段，相对路径按场地目录变绝对（任务 1 的测试）。
4. 场地给选中的定位模块写了 `replay`，但这个模块的描述没有 `replay:`：`static.site_replay` FAIL；只写了别的模块：PASS（任务 2 的测试）。
5. 没有 `replay:` 的场地：L1-loc 和以前一模一样，L0 里没有 `static.site_replay`（任务 2 的测试）。

---

### Task 1: 场地的 `replay:`（`robot_profile` 1.4）

**Files:**
- Modify: `tools/profile/profile_lib/schema.py`（`SITE_SPEC`、新校验函数 `replay_table`、`load_site`）
- Modify: `contracts/versions.yaml`、`contracts/CHANGELOG.md`、`contracts/README.md`（若列了版本号）、`docs/ROBOT_PROFILE.md`（文件头版本，site 一节）
- Modify: 测试里钉死 `robot_profile` "1.3" 的地方（`tools/profile/tests/test_versions.py` 的 `PLAN`，以及 `grep -rn '"1\.3"' tools/*/tests` 找到的）
- Test: `tools/profile/tests/test_schema.py`

**Interfaces:**
- Produces: `schema.load_site(path)["replay"]`：`dict[str, str]`，模块名 → 绝对路径；没写时是 `{}`。

- [ ] **Step 1: 写失败的测试**（`test_schema.py`；辅助函数 `_write_site(tmp_path, body)` 写 `sites/s/site.yaml`，内容 `"site: s\nstart_pose: {x: 0, y: 0}\n" + body`，返回路径）

```python
def test_site_replay_paths_become_absolute(tmp_path):
    s = schema.load_site(_write_site(tmp_path, "replay:\n  test_loc_noisy: rec/tour.navrec\n  other: /abs/x.navrec\n"))
    assert s["replay"] == {"test_loc_noisy": str(tmp_path / "sites" / "s" / "rec" / "tour.navrec"),
                           "other": "/abs/x.navrec"}

def test_site_without_replay_has_an_empty_table(tmp_path):
    assert schema.load_site(_write_site(tmp_path, ""))["replay"] == {}

@pytest.mark.parametrize("body,field", [("replay: [a]\n", "replay"),
                                        ("replay: {test_loc_noisy: ''}\n", "replay.test_loc_noisy"),
                                        ("replay: {'bad/name': x.navrec}\n", "replay"),
                                        ("replay: {m: ~/x.navrec}\n", "replay.m")])
def test_site_replay_refuses_bad_entries(tmp_path, body, field):
    with pytest.raises(schema.ProfileError) as e:
        schema.load_site(_write_site(tmp_path, body))
    assert field in str(e.value)
```

- [ ] **Step 2: 跑，确认失败**

Run: `cd tools/profile && python3 -m pytest -q -p no:cacheprovider tests/test_schema.py -k replay`
Expected: FAIL（`replay` 是未知字段，或者结果里没有 `replay`）

- [ ] **Step 3: 实现**
  - `replay_table(v) -> dict`：必须是表；键符合 `[A-Za-z0-9_][A-Za-z0-9_.-]*`（模块名）；值是非空字符串。
  - `SITE_SPEC["replay"] = Field(replay_table, default={})`，注释写"L1-loc 的数据集，按模块名（导航模块 P4）"。
  - `load_site`：`replay` 的值和 `map` 用同一条规则（以 `~` 开头或含换行就报错，相对路径按场地目录变绝对）。

- [ ] **Step 4: 跑，确认通过**

Run: 同 Step 2
Expected: PASS

- [ ] **Step 5: 升版本 1.4**
  - `versions.yaml`：`robot_profile` 的 `version: "1.4"`，注释加 "1.4: P4"；新指纹用 `cd tools/profile && python3 -c "from profile_lib import versions; print(versions.fingerprints()['robot_profile'])"` 得到。
  - `ROBOT_PROFILE.md`：文件头版本 1.4；site 一节加 `replay:`（键是模块名，值是数据集文件；L1-loc 优先用它；没写照旧）。
  - `CHANGELOG.md`：`robot_profile` 1.4 一节（次版本，新可选键，旧场地不受影响）。
  - 测试里的 "1.3" 改成 "1.4"。

- [ ] **Step 6: 跑 tools/profile 全部测试**

Run: `cd tools/profile && python3 -m pytest -q -p no:cacheprovider`
Expected: 全过（985 加新测试，3 skipped）

- [ ] **Step 7: Commit**

```bash
git add tools/profile/profile_lib/schema.py tools/profile/tests/ contracts/ docs/ROBOT_PROFILE.md
git commit -m "feat(profile): site replay: {<module>: <dataset>} (robot_profile 1.4)"
```

### Task 2: L1-loc 用场地给的数据集；L0 `static.site_replay`

**Files:**
- Modify: `tools/conformance/conflib/loc_suite.py`（`dataset_path`、`check_dataset`、`run_loc`）
- Modify: `tools/conformance/conflib/static_checks.py`（新 `_check_site_replay`，`run_static` 里只在 `site_d["replay"]` 非空时加）
- Modify: `docs/LOCALIZATION_CONTRACT.md`（"找数据集"那一条）、`docs/NAV_MODULES.md`（场地的回放数据）、`docs/ROBOT_KIT.md`（若列了 L0 的编号）
- Test: `tools/conformance/tests/test_loc_suite_dora.py`、`tools/conformance/tests/test_static.py`

**Interfaces:**
- Consumes: 任务 1 的 `site_d["replay"]`。
- Produces: `loc_suite.dataset_path(loc, site_d=None) -> (path | None, places: list[str])`。`site_d` 的 `replay` 里有 `loc["module"]`：`places` 只有那一个路径，文件在就返回它，不在返回 `None`；否则和以前一样。`check_dataset` 找不到场地给的文件时 `EnvError`，消息含 `sites/<site>/site.yaml`、`replay.<模块>` 和 `make_dataset.py`。
- Produces: L0 结果 `static.site_replay`：PASS `"<模块> -> <文件>"`（选中的定位模块在表里，且它有 `replay:`）；PASS `"no entry for <模块>; entries: <键>"`（表里只有别的模块）；FAIL（选中的定位模块在表里但描述没有 `replay:`），evidence 写模块名和 "no replay:"。

- [ ] **Step 1: 写失败的测试**
  - `test_loc_suite_dora.py` 的辅助函数 `_replay_site(tmp_path, entry)`：把 `FIX` 复制到 `tmp_path/"pkg"`，加 `sites/garage_replay/site.yaml`（树里 `sites/garage_20261121/site.yaml` 的内容，`site:` 改成 `garage_replay`，再加 `replay: {test_loc_noisy: <entry>}`）；返回 `Layout(REPO, [pkg], ws)`。

```python
def test_l1loc_uses_the_site_s_dataset_over_the_module_s(tmp_path, monkeypatch):
    # the module's own dataset would be accepted (recorded for this robot and site); the site's is another site's
    ds = tmp_path / "datasets"; ds.mkdir()
    write_records(str(ds / "garage_tour.navrec"), {"ports": {"scan": "scan.sensor/v1"}, "robot": "twod_noisy",
                                                   "site": "garage_replay"}, [Record(1.0, "scan", b"\0" * 44)])
    site_file = tmp_path / "site_rec.navrec"
    write_records(str(site_file), {"ports": {"scan": "scan.sensor/v1"}, "robot": "twod_noisy", "site": "sim_other"},
                  [Record(1.0, "scan", b"\0" * 44)])
    monkeypatch.setenv("NAV_DATASETS", str(ds))
    res = loc_suite.run_loc(_replay_site(tmp_path, str(site_file)), "twod_noisy", "garage_replay", str(tmp_path / "w"))
    assert {r.result for r in res} == {"SKIP"} and str(site_file) in res[0].evidence

def test_l1loc_missing_site_dataset_is_an_env_error_without_fallback(tmp_path, monkeypatch):
    ds = tmp_path / "datasets"; ds.mkdir()
    (ds / "garage_tour.navrec").write_bytes(b"")          # present, but must not be looked at
    monkeypatch.setenv("NAV_DATASETS", str(ds))
    with pytest.raises(EnvError) as e:
        loc_suite.check_dataset(_replay_site(tmp_path, "/nonexistent/x.navrec"), "twod_noisy", "garage_replay")
    for s in ("sites/garage_replay/site.yaml", "replay.test_loc_noisy", "make_dataset.py"):
        assert s in str(e.value)
```

  - `test_static.py`：
    - `test_site_replay_for_the_chosen_module_passes`：`twod_noisy` + 上面那种场地（`replay` 指向任意文件）→ `static.site_replay` PASS，evidence 含 `test_loc_noisy ->`。
    - `test_site_replay_for_a_module_without_replay_fails`：`tracer_mini`（它的定位模块没有 `replay:`）+ 一个带 `replay: {<tracer_mini 的定位模块名>: x.navrec}` 的场地 → FAIL，evidence 含模块名和 `no replay:`。
    - `test_site_replay_for_another_module_passes`：`replay: {some_other_module: x.navrec}` → PASS，evidence 含 `no entry for`。
    - `test_tracer_all_pass` 里加一句：`"static.site_replay" not in d`。

- [ ] **Step 2: 跑，确认失败**

Run: `cd tools/conformance && python3 -m pytest -q -p no:cacheprovider tests/test_loc_suite_dora.py tests/test_static.py -k "site or tracer_all_pass"`
Expected: FAIL（场地的数据集没用上；没有 `static.site_replay`）

- [ ] **Step 3: 实现**（选中的定位模块用 `loc_suite._module` 同样的办法拿：`plan(robot_d, layout, "nav").chosen` 的 `localization`）

- [ ] **Step 4: 跑，确认通过**

Run: 同 Step 2
Expected: PASS

- [ ] **Step 5: 文档**
  - `LOCALIZATION_CONTRACT.md` "找数据集"：先看场地的 `replay.<模块>`（写了就只用它，文件不在是环境错误），再看模块的 `replay.dataset`（包里、`$NAV_DATASETS`）；
  - `NAV_MODULES.md`：数据集和地图一样属于一个场地，场地用 `replay:` 指定；
  - `ROBOT_KIT.md`：若有 L0 编号表，加 `static.site_replay`。

- [ ] **Step 6: 跑 tools/conformance 全部测试**

Run: `python3 -m pytest -q -p no:cacheprovider tools/conformance/tests modules/simulation/sim_truth apps/common`
Expected: 全过（1311 加新测试，2 skipped）

- [ ] **Step 7: Commit**

```bash
git add tools/conformance/conflib/loc_suite.py tools/conformance/conflib/static_checks.py tools/conformance/tests/ docs/LOCALIZATION_CONTRACT.md docs/NAV_MODULES.md docs/ROBOT_KIT.md
git commit -m "feat(conformance): L1-loc takes the site's dataset (replay:); L0 static.site_replay"
```

### Task 3: Tracer 包：实车场地用真图的栅格和自己的数据集

**Files（Tracer 工作克隆）:**
- Modify: `sites/tracer_garage_carto/site.yaml`（去掉 `map.grid_yaml`，加 `replay`）、`sites/sim_garage_carto/site.yaml`（加 `replay`）
- Modify: `dora_nav_package.yaml`（`robot_profile: ">=1.4,<2"`）、`README.md`（"在 Dora Nav 里测试"：两个场地的命令）
- Create: `tools/garage_carto_dataset.sh`
- Test: `tests/test_package_files.py`

**Interfaces:**
- Consumes: 任务 1、2（核心在任务 2 的提交）。
- Produces: 数据集 `/home/nvidia/nvme/tracer_slam/datasets/tracer_mini_2d_garage_carto.navrec`（meta `robot: agilex_tracer_mini_2d`，`site: tracer_garage_carto`）；场地文件里的 `replay: {carto2d: <这个路径>}`。

- [ ] **Step 1: 建工作克隆**（见 Global Constraints），确认 `git log -1` 是 `9aed412`。

- [ ] **Step 2: 写失败的测试**（`test_package_files.py`）
  - `tracer_garage_carto`：`map` 里没有 `grid_yaml`，有 `carto2d_map`、`pcd`；`replay == {"carto2d": "/home/nvidia/nvme/tracer_slam/datasets/tracer_mini_2d_garage_carto.navrec"}`。
  - `sim_garage_carto`：`replay == {"carto2d": "/home/nvidia/nvme/tracer_slam/datasets/tracer_mini_2d_sim_garage.navrec"}`，`grid_yaml` 还在。
  - 清单 `requires.robot_profile == ">=1.4,<2"`。
  - `tools/garage_carto_dataset.sh` 里的路点串是 `1.0,0.0;3.0,0.0;3.1,1.45;0.5,1.45;0.0,0.5;-0.06,0.015`，有 `--final-yaw-deg 4.4` 和 `--site tracer_garage_carto`。

- [ ] **Step 3: 跑，确认失败**

Run: `DORA_NAV_CORE=/home/nvidia/nvme/dora-lab/tmp/DORA_NAV-r4docs python3 -m pytest -q -p no:cacheprovider tests/test_package_files.py`
Expected: FAIL（新的四条）

- [ ] **Step 4: 实现**
  - 两个场地文件、清单；
  - 脚本照 `tools/sim_garage_carto.sh` 的写法（`--core`/`DORA_NAV_CORE`、`NAV_DATASETS` 必须设、`NAV_LIDAR2D`/`NAV_CARTO` 默认旁边的检出、工作目录 `$GARAGE_CARTO_WORK`，默认 `$TMPDIR/garage_carto_dataset`），只跑一步 `make_dataset.py`：`--out $NAV_DATASETS/tracer_mini_2d_garage_carto.navrec --seconds 180`；
  - README。

- [ ] **Step 5: 跑包的全部测试**

Run: `DORA_NAV_CORE=/home/nvidia/nvme/dora-lab/tmp/DORA_NAV-r4docs python3 -m pytest -q -p no:cacheprovider`
Expected: 全过（112 加新测试，4 skipped）

- [ ] **Step 6: 录数据**

Run: `NAV_DATASETS=/home/nvidia/nvme/tracer_slam/datasets NAV_LIDAR2D=/home/nvidia/nvme/dora-lab/clean/pkgs_88ae13d/dora-nav-lidar2d NAV_CARTO=/home/nvidia/nvme/dora-lab/clean/pkgs_88ae13d/dora-nav-cartographer bash tools/garage_carto_dataset.sh --core /home/nvidia/nvme/dora-lab/tmp/DORA_NAV-r4docs`
Expected: `make_dataset: …tracer_mini_2d_garage_carto.navrec, 6 waypoints, toured`，碰撞 0；meta 是 `agilex_tracer_mini_2d` / `tracer_garage_carto`。

- [ ] **Step 7: 探测（闸）：实车场地的 L0–L2**

Run: `python3 tools/conformance/run.py check --robot agilex_tracer_mini_2d --site tracer_garage_carto --level 2 --package <Tracer 工作克隆> --package <pkgs_88ae13d/dora-nav-lidar2d> --package <pkgs_88ae13d/dora-nav-cartographer> --workspace $TMPDIR/p4/ws_real`（在核心目录里）
Expected: 81 PASS、0 FAIL、0 SKIP，level L2；`loc.*` 9 项 PASS，`S.loc_in_loop`、`S.loc_accuracy` PASS。
**不是这样：停下来，账本里记下 trust、精度、日志的路径，问用户**（决定 6）。

- [ ] **Step 8: 回归：仿真场地**

Run: 同上，`--site sim_garage_carto`，工作区 `$TMPDIR/p4/ws_sim`
Expected: 81 PASS、0 FAIL、0 SKIP，level L2

- [ ] **Step 9: Commit（Tracer 工作克隆）**

```bash
git add sites/tracer_garage_carto/site.yaml sites/sim_garage_carto/site.yaml dora_nav_package.yaml README.md tools/garage_carto_dataset.sh tests/test_package_files.py
git commit -m "feat: tracer_garage_carto plans on the carto map's own grid and names its L1-loc dataset (robot_profile 1.4)"
```

### Task 4: 整体复验和执行记录

**Files:**
- Modify: `docs/superpowers/plans/2026-12-02-nav-modules-p4.md`（文末"执行记录"）

- [ ] **Step 1: 单独跑全部复验**（不并行，输出写到 `$TMPDIR/p4_val/`）
  - `cmake --build build -j8` 后 `ctest`：546/546；
  - tools/profile pytest；tools/conformance + sim_truth + apps/common pytest；
  - 渲染矩阵 tree/packages same；`core_boundary.py names` 0 FAIL；`grep -rli "cartographer\|carto2d"` 在核心代码和文档里只出现在 P1b 列的例外里；
  - L2：`tracer_mini` 70、`ref_ackermann` 72、Tracer 包（工作克隆）3D 69；`twod_noisy` L0–L2 80；selftest 25/25；
  - 两个 2D 场地各 81（同任务 3 的 Step 7、8）。

Expected: 都符合 Global Constraints 里的数字。

- [ ] **Step 2: 写执行记录**（提交表、和计划不一样的地方、实际跑的结果）并 Commit

```bash
git add docs/superpowers/plans/2026-12-02-nav-modules-p4.md
git commit -m "docs(P4): execution record -- site replay, the real site on the carto grid"
```

（executing-plans 的整体审阅和一次修正在这里做，然后才是任务 5。）

### Task 5: PR 和合并（合并要用户 go）

- [ ] **Step 1:** 推核心分支，开 PR → `feature/hunter-se`；推 Tracer 分支，开 PR → `master`。正文写改了什么、测试、合并顺序（核心先：Tracer 包要 `robot_profile` 1.4）。
- [ ] **Step 2:** 用户 go 以后合并，核心先；合并方式和以前一样（merge commit），`--match-head-commit` 用完整提交号。
- [ ] **Step 3:** 确认两个基线的树和测过的头一样（`git rev-parse <base>^{tree}` 对比）。

### Task 6: Orin 的候选和切换（切换要用户 go）

**Files（不进仓库）:** `~/nvme/dora-lab/r4/prep_p4.sh`、`~/nvme/dora-lab/r4/switch_p4.sh`

- [ ] **Step 1: 候选**（`prep_p4.sh`，照 `prep_p3.sh`）
  - 核心：`prep_core.sh <核心的合并提交>` → `clean/DORA_NAV_<短号>`（编译、ctest、只读）；
  - 包：`clean/pkgs_<短号>/`：Tracer `master` 的合并头；`dora-nav-lidar2d` 检出 `f895064`、`dora-nav-cartographer` 检出 `a09c6d7`（钉死，不取 `main` 的最新）；各自 `tools/build.sh`，ctest、pytest；
  - 渲染（`--env-file ~/.config/dora-nav/env`）到 `ws/tracer2d_<短号>`，和正在跑的 `ws/tracer2d_88ae13d` 比（路径归一）。

Expected: 只有这些不同：渲染号（`bringup.env`、数据流文件头）；`gen/bridge.json`、`gen/astar_planner.json`、`gen/sim2d.json` 里的栅格路径，从 `garage_20261121/map.yaml` 变成地图包钉住的版本里的 `map.yaml`（`garage_20261201_carto_core/versions/20261202T172325Z/map.yaml`）。节点一样多（10 个）。L0 全 PASS（含 `static.site_replay`）。unit 试装只差 `NAV_WORKSPACE`、`NAV_PACKAGE`、`ExecStart`/`ExecStop`。

- [ ] **Step 2: 切换（用户 go）**：`switch_p4.sh save|install|restart|status|rollback`（照 `switch_p3.sh`）。

Expected: unit active、enabled；`tracer2d-nav` 11 个节点；carto2d TRACKING；`nav_ctl status` 定位 0；规划器的配置指向地图包的栅格。

### Task 7: 检查报告和实车 L4（每一步用户 go）

**Files（不进仓库）:** `~/nvme/dora-lab/r4/live2d_p4.sh`（照 `r4/live.sh`：机器人 `agilex_tracer_mini_2d`，部署的核心和三个包，工作区 `ws/tracer2d_<短号>`，场地 `tracer_garage_carto`）

- [ ] **Step 1: 检查报告**：部署的核心里 `run.py check --level 2 --site tracer_garage_carto`，三个部署的包，`--workspace ws/tracer2d_<短号>`。
Expected: 81 PASS，level L2，`report.json` 在 `ws/tracer2d_<短号>/conformance/agilex_tracer_mini_2d/`。
- [ ] **Step 2: 车的准备（用户）**：拔掉充电线；车开回起点附近；遥控交还。`live2d_p4.sh status`：`control_mode` 0、没有故障、定位 0。
- [ ] **Step 3（go）：** `preflight` → `L4.trust`、`L4.refine`、`L4.chassis` PASS。
- [ ] **Step 4（go）：** `arm` → `L4.arm` PASS。
- [ ] **Step 5（go）：** `goal --x X --y Y --yaw-deg D --id p4-tracer2d-1`：一个短目标，离车当时的位姿不超过 1.0 m，在真图的空闲格上，现场定 → `L4.goal` PASS（SUCCEEDED）。
- [ ] **Step 6（go）：** `disarm` → `L4.disarm`；`estop`（车静止）→ `L4.estop`；`release` → `L4.release`。
- [ ] **Step 7:** `report` → `report_l4.json`：level 4，89 PASS（81 + 8），没有 WARNING。

任何一步不是 PASS：停下来，记下，问用户。

### Task 8: Tracer 包 `claims: 4`（合并要用户 go）

**Files（Tracer 工作克隆，新分支 `feature/claims-4` 从合并后的 `master`）:**
- Modify: `robots/agilex_tracer_mini_2d/kit.yaml`（`claims: 4`，注释写报告路径、核心和包的提交号、日期、89 PASS）
- Modify: `dora_nav_package.yaml`（`verified` 记录：核心的合并提交、部署的 Tracer 提交、levels "L0-L4 at tracer_garage_carto"）
- Modify: `README.md`（Status）
- Test: `tests/test_package_files.py`（若钉了 `claims` 的值）

- [ ] **Step 1:** 先改测试里的 `claims` 期望（如果有），跑，确认失败。
- [ ] **Step 2:** 改 kit、记录、README；跑包的测试（`DORA_NAV_CORE=` 部署的核心）全过；部署的核心里 L0 的 `static.kit` PASS "claims 4"。
- [ ] **Step 3:** Commit、推送、开 PR → `master`；用户 go 以后合并。Orin 不再切（决定 7）。

---

## 执行记录（任务 1–4，2026-12-02 至 12-03，本会话直接执行）

| 任务 | 提交 | 内容 |
|---|---|---|
| 1 | 核心 `1d32653` | `site.yaml` 的 `replay:`（`replay_table`、`load_site` 变绝对路径）；`robot_profile` 1.4（指纹 `7f79149d406152ef`） |
| 2 | 核心 `a7e6043` | L1-loc 先用场地给的数据集（不在就是环境错误，不退回模块的）；L0 `static.site_replay`（只在场地有 `replay:` 时）；三篇文档 |
| 3 | Tracer `e972551`（`feature/garage-carto-l4`，从 `9aed412`） | `tracer_garage_carto` 去掉 `grid_yaml`、写 `replay`；`sim_garage_carto` 写 `replay`；清单 `>=1.4`；`tools/garage_carto_dataset.sh`；README |

**和计划不一样的地方：**
- 任务 1 的提交多了 `tools/conformance/tests/test_scenario_suite.py`（它的"未来的包"要 `>=1.4`，升到 1.4 以后改成 `>=1.5`）。
- 任务 3 多改了一处钉着 `>=1.3` 的老测试，多加了一条测试 `test_tracer_garage_carto_plans_on_the_bundle_s_grid`（渲染实车场地：规划器、sim2d、Studio 桥的 `map_yaml` 都是地图包钉住的版本里的 `map.yaml`）。
- 任务 4 没有重跑两个 2D 场地：树和任务 3 第 7、8 步测的一样。
- 错误消息给的命令带上了 `--out <场地写的文件>` 和这次运行的每个 `--package`（终审 6：场地在包里时少了 `--package` 就找不到场地），照着就能录到场地要的位置。

**实际结果：**
- 数据集 `tracer_mini_2d_garage_carto.navrec`（2026-12-02 23:43）：meta `agilex_tracer_mini_2d` / `tracer_garage_carto`，50 s，碰撞 0，最近 0.471 m。
- **`tracer_garage_carto` L0–L2：81 PASS、0 FAIL、0 SKIP，level L2**（设计第 6 节第一个风险没有发生）：`loc.*` 9 项 PASS（精度 p95 0.012 m / 0.24°）；`S.loc_in_loop` 908 条里 863 条 trust 0，起点后 2.71 s 到 0；`S.loc_accuracy` p95 0.011 m / 0.22°。
- `sim_garage_carto` L0–L2：81 PASS，level L2（`loc.accuracy` p95 0.010 m，`S.loc_accuracy` p95 0.009 m）。
- 复验（核心 `a7e6043`、Tracer `e972551`）：ctest 546/546；`tools/profile` 991 passed、3 skipped；`tools/conformance` + sim_truth + apps/common 1317 passed、2 skipped；渲染矩阵 tree / packages same；`core_boundary names` rc 0；核心里 `cartographer`、`carto2d` 出现的文件和 `88ae13d` 一样，P4 一处没加；`tracer_mini` L2 70、`ref_ackermann` L2 72、Tracer 包（3D）L2 69、`twod_noisy` L0–L2 80、selftest 25/25。

**终审（Opus，整个分支）：** 没有 Critical、Important；九条 Minor，按对用户的影响重评后修六条（一次修正：核心 `14cfe34`、Tracer `85a2edf`；之后 `tools/profile` 995 passed、3 skipped，`tools/conformance` + sim_truth + apps/common 1318 passed、2 skipped，包 114 passed、4 skipped，渲染矩阵 tree / packages same），三条记下不修：
- 修：1 `replay` 的键按模块名的规则（`ID_RE`），并进 `robot_profile` 指纹（新指纹 `96f122813ad0308a`，1.4 还没发布）；2 `static.site_replay` 的证据里标出这个树和包里没有的模块名（拼错的键不再悄悄 PASS）；6 环境错误给的命令带上这次运行的 `--package`；8 `replay:` 下面全注释掉等于 `{}`（和 `map:` 一样，不挡车上的渲染）；3 Tracer README 关于两个场地的旧说法；4 Tracer README 写明换图以后要重录数据集。
- 不修（Minor）：5 脚本的输出路径和场地写的路径是两处；7 `loc_suite.py` 模块说明、`sim_garage_carto.sh` 一行注释没跟上；9 `load_site` 里多余的一次 `dict()`。
