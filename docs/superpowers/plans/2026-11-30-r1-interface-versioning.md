# R1 接口版本化（计划，用户 2026-11-30 同意：版本方案、`contracts/` 目录、Hunter 包改用新仓库名、本机克隆 Tracer 包）

日期：2026-11-30。总纲：`docs/superpowers/specs/2026-11-30-hardware-decoupling-goal.md`（第 2 节接口表，第 5 节 R1，验收标准 G4）。

## 目标

核心和车型包、上层应用、Studio 之间的每个接口都有版本号和负责方；车型包声明它**兼容的版本范围**，另记**实际验收过的提交**；核心在解析任何字段之前先比版本，不合就给出明确的报错。

起因：Hunter 包加了 `obstacles.self_filter_margin`（核心 `49e1760`）以后，旧核心 `aefa432` 只会报 `unknown field`，包只能锁死一个核心提交（`dora_nav_package.yaml` 的 `commit:`）。

**不在范围：** 改接口的编码（Protobuf / gRPC 是目标布局 `contracts/` 的后续事，另定）；给已经发布的旧核心（`aefa432`、`fd24411`）补版本检查（改不了，见"已知限制"）。

## 版本方案（要用户定）

1. **格式：** 每个接口一个 `MAJOR.MINOR`。
   - **小版本 +1：** 加可选字段、加枚举值、加可选的命令或输出；老的使用者不受影响。
   - **大版本 +1：** 删字段、改名、可选变必填、改含义或单位。
2. **核心只在一处声明自己的版本：** 新建 `contracts/versions.yaml`（目标布局里的 `contracts/` 目录，先放版本和接口清单）。生成器、一致性工具、报告都从这里读；各接口文档的开头写同一个版本号，有测试核对两边一致。
3. **起点：** 1.0 = R1 完成时的核心（不倒推历史）。R1 之前的核心视为"无版本"。
4. **核心只支持当前大版本：** 车型包要的大版本和核心不同就拒绝，并说明该换哪个核心。以后真出现第二个大版本时，再定要不要同时支持两个。
5. **防漏改：** `versions.yaml` 记每个接口的"字段指纹"（档案和驱动描述的字段表、枚举值做哈希）。有测试：字段变了而版本号没变就失败，提示改版本和变更记录。

## 接口和负责方

| 接口 | 文档 | R1 定的版本 | 负责方 | 说明 |
|---|---|---|---|---|
| 机器人档案格式 | `docs/ROBOT_PROFILE.md` | 1.0 | DORA_NAV | 含 `obstacles.self_filter_margin`、阶段 1 的可选字段、`modules.sim2d` |
| 驱动描述格式 | `docs/ROBOT_PROFILE.md` "驱动描述" | 1.0 | DORA_NAV | 雷达的 `point_format` 必填 |
| 底盘接口约定 | `docs/CHASSIS_CONTRACT.md` | **1.1** | DORA_NAV | 1.0 = 原 v1；1.1 = 可选的 `rc`（`deb42d4`）。驱动描述里原有的 `chassis_contract_version: 1` 照读，表示大版本 1 |
| 传感器输出格式 | 新：`contracts/sensor_formats.md`（从 super_lio、hdl、IMU 驱动的注释里整理） | MID360 1.0、XYZITRR 1.0（线上头已是 FLIO v1）、XYZI 1.0、IMU JSON 1.0 | DORA_NAV | 驱动描述的 `point_format` 指向这里 |
| 导航接口 | `docs/NAV_API.md` | 1.0 | DORA_NAV | 应答里已有 `"v": 1`（大版本），保持不变 |
| 车型包清单 | 新：`docs/INTEGRATION.md` 第 9 节 | 1.0 | DORA_NAV | 新格式见下 |
| Studio `bridge.json` | `docs/ROBOT_PROFILE.md` 生成文件 | 1.0 | DORA_NAV（生成） | 文件里加 `"format": "1.0"`，Studio 桥读到不认识的大版本就拒绝 |
| dviz 协议 | Studio `crates/dviz-protocol` | 1.0 | dorobot-studio | 在 Studio 克隆的分支上加版本常量和状态里的版本字段；推送等用户说 |

## 车型包清单 1.0

```yaml
manifest_version: 1
package: hunter-se-dora-node
requires:                       # 兼容范围：核心在加载档案之前检查
  robot_profile: ">=1.0,<2"
  driver_description: ">=1.0,<2"
  chassis_contract: ">=1.1,<2"  # 用了可选的 rc
  sensor_formats: [XYZITRR]     # 用到的传感器格式（核心必须支持）
verified:                       # 验收记录：可复现，不参与兼容判断
  - core: {repo: https://github.com/bobdingAI/DORA_NAV-private, commit: 1df5cae…}
    package_commit: 404b86a…
    date: 2026-11-30
    levels: "L0-L2 (sim), L4 real car partial"
    report: <路径或说明>
provides:
  robots: [agilex_hunter_se]
  drivers: [agilex_hunter_v2]
  sites: [agilex_hunter_lab_20261127]
```

- 老格式（顶层 `dora_nav:` + `commit:`、`chassis_contract_version:`）照读：当作一条 `verified` 记录，没有 `requires` 时给警告"这个包没声明兼容范围"。
- `render.py`、`run.py` 带 `--package` 时，**第一步**读清单、比版本，然后才加载档案。报错示例：`hunter-se-dora-node requires robot_profile >=1.1,<2; this Dora Nav provides robot_profile 1.0 (contracts/versions.yaml). Use a newer Dora Nav or an older package.`
- 一致性报告（`report.json`、`report_l4.json`）的 `provenance` 里加核心的接口版本和包的 `requires`。

## 任务

1. **清点（只读）：** 对照 `aefa432` 和当前 HEAD，列出档案、驱动描述、底盘约定、传感器格式、导航接口、`bridge.json` 的全部字段和变化，写成 `contracts/CHANGELOG.md` 的"1.0 之前"一节。
2. **`contracts/versions.yaml` 和读取库：** `tools/profile/profile_lib/versions.py`：读版本、解析范围（`>=a.b,<c`）、比较；字段指纹；单元测试。
3. **清单 1.0：** `layout.py` 读新、老两种清单；`--package` 时先比版本；报错文字；单元测试（含"要 1.1、核心 1.0"的回归用例，模拟以后的新字段）。
4. **接口文档：** 每份接口文档开头写版本，加"版本和兼容规则"总说明（`contracts/README.md`），`docs/INTEGRATION.md` 第 9 节写清单 1.0；测试核对文档里的版本号和 `versions.yaml` 一致。
5. **`bridge.json` 的 `format`：** 生成器写入；Studio 克隆上让桥检查大版本（Studio 分支，本地提交）。Tracer 的 golden：`bridge.json` 多一个键是预期的变化，golden 跟着更新并在提交里写明。
6. **报告：** `provenance` 加接口版本和包的 `requires`。
7. **两个车型包改成清单 1.0：**
   - Hunter：本地克隆的 `origin` 换成改名后的 `https://github.com/bobdingAI/hunter-se-dora-node.git`；`package:` 改为 `hunter-se-dora-node`；`requires` 按它实际用到的字段定；`verified` 记 `1df5cae` 和两轮实车。
   - Tracer：克隆 `https://github.com/bobdingAI/tracer-mini-dora-node` 到 `pkgs/tracer-mini-dora-node`；清单改成 1.0，`verified` 保留 Orin 上 `fd24411` 的 L4 记录。
   - 两个包都在本机跑 L0（Tracer 的场地地图在 Orin 上：L0 不需要地图文件的项照跑，需要的记 SKIP 并写明）。
   - 包的提交只在本地，推送等用户说。
8. **回归：** pytest（README 那一组 + `nav_command`）、ctest、selftest、Tracer / Hunter / ref_ackermann L2；Tracer、go2、ref_ackermann 的生成结果除 `bridge.json` 的 `format` 外逐字节不变。

## 验收

- `contracts/versions.yaml` 覆盖接口表里每一项，文档版本号一致（测试）。
- 字段指纹测试：改档案字段不改版本 → 测试失败。
- 包要求的版本高于核心 → 在加载档案之前报明确的版本错误（测试）；老格式清单 → 照用并给警告（测试）。
- 两个包的清单是 1.0，L0 通过（Tracer 缺地图的项写明 SKIP）。
- 回归全过，Tracer 行为不变。

## 已知限制

- `aefa432`、`fd24411` 这些 R1 之前的核心没有版本检查，碰到新包仍然只会报 `unknown field`。R1 之后的核心都会先比版本。包的 README 写明"需要 R1 之后的 Dora Nav"。
- 档案里 `modules.<模块>` 下的键由各模块的默认配置决定，指纹只覆盖档案顶层和 `modules` 的模块名；模块内部键的变化记在模块 README，并按同样的规则升档案的小版本（人工）。

## 要用户定的

1. 版本方案：每个接口 `MAJOR.MINOR`、1.0 = R1 完成时、只支持当前大版本。
2. 用 `contracts/` 目录（对上目标布局），还是先放在 `docs/`。
3. Hunter 包的本地 `origin` 改成新仓库名（远程已改名，旧地址目前会自动跳转）。
4. Tracer 包在本机克隆一份，用来改清单和跑 L0（Orin 那边的 Claude 也在用这个仓库，改动只在本地，推送前要协调）。

## 进度

**2026-11-30：完成**（Xavier）。任务 1–8 都做了；和计划不同的地方见下面"偏差"。

**提交：**
- DORA_NAV `5364ffe`：`contracts/`（`versions.yaml`、`README.md`、`CHANGELOG.md`、`sensor_formats.md`），`tools/profile/profile_lib/versions.py`，车型包清单 1.0（`layout.read_manifest`），`bridge.json` 的 `format`，报告的 `provenance`，接口文档开头的版本，测试 `test_versions.py`（40）、`test_package_manifest.py`（34）。本提交：进度和总纲第 6 节。
- Hunter 包（`pkgs/agilex-hunter-dora-node`，本地目录名没改）：`origin` 换成 `https://github.com/bobdingAI/hunter-se-dora-node.git`；`7834976` 清单 1.0、包名 `hunter-se-dora-node`（清单、`pyproject.toml`、README、注释；Python 包名 `agilex_hunter_node` 不变）。
- Tracer 包（新克隆到 `pkgs/tracer-mini-dora-node`）：`0879516` 清单 1.0、README 一节"Dora Nav versions"、`tests/test_package_files.py` 改读新键（不改它会失败）。
- Studio（`src/dorobot-studio-git`，新分支 `feat/r1-versions`，从 `feat/p4-either-robot` 的 `4865844`）：`8256371` dviz 协议 `PROTOCOL_VERSION` "1.0"、`NavStatus.protocol`，nav 桥读 `bridge.json` 时先查 `format` 的大版本（只认 1，没有 `format` 按 1.0 读），README。桥重新构建到 `build/nav-bridge-git-target/release`。
- 都只在本地，没推送。

**`contracts/versions.yaml`：** `robot_profile` 1.0、`driver_description` 1.0、`chassis_contract` 1.1、`sensor_formats` 1.0（MID360、XYZITRR、XYZI、IMU_JSON 各 1.0）、`nav_api` 1.0、`package_manifest` 1.0、`bridge_json` 1.0、`dviz_protocol` 1.0（dorobot-studio 负责）。有字段表的五个接口记指纹，底盘约定、导航接口、dviz 协议写 `null`（以文档为准）。

**版本不合时的报错（`render.py`，退出码 2；`run.py check` / `live` 同样的文字，退出码 2）：**

```
render.py: <包>/dora_nav_package.yaml: hunter-se-dora-node requires robot_profile >=1.1,<2; this Dora Nav provides robot_profile 1.0 (contracts/versions.yaml). Use a newer Dora Nav or an older package.
```

用 Hunter 包的拷贝（`requires.robot_profile` 改成 `>=1.1,<2`）在本核心上实际跑出来的就是这一行；测试里另有一个带未来字段（`obstacles.future_field`）的包，证明版本错误先出来、`robot.yaml` 根本没被打开。

**测试（全部用重新构建的 Studio 桥，`STUDIO_BRIDGE_DIR=build/nav-bridge-git-target/release`）：**
- pytest（README 那一组 + `modules/interface/nav_command`）：1502 过；
- ctest -j6：521/521（`loc_refine_provenance` 照旧跳过）；
- selftest：25/25；
- Tracer L2（`tracer_mini` + `garage_20261121`）：rc 0，65 PASS，一次过（`static.golden` 107 过）；
- Hunter L2（`hunter_se` + `area_3p2x4p6_20261127`）：rc 0，67 PASS；
- ref_ackermann L2（`sim_box_3p2x4p6`）：rc 0，67 PASS；
- L2 里桥的 `nav/status` 带 `"protocol": "1.0"`，`bridge.json` 带 `"format": "1.0"`；
- 生成结果：`tracer_mini`（两个车库）、`go2_mid360`、`ref_ackermann`、`hunter_se` 的完整生成（数据流、`gen/`、`bringup.env`）和 `78dc6f8` 相比，除了 `bridge.json` 多一个 `"format": "1.0"` 以外逐字节相同（render id 跟着变）；
- 包的 L0（本核心 `5364ffe`，包已提交）：Hunter（`--robot agilex_hunter_se --site agilex_hunter_lab_20261127 --workspace ws/hunter`）10 PASS；Tracer（`--robot agilex_tracer_mini --site tracer_garage_20261121 --workspace ws/tracer`）10 PASS，没有 SKIP：Tracer 场地的地图路径是 Orin 的，但 `dnx` 容器把本机 `maps/garage_20261121` 挂在那个路径上。两份报告的 `package_provenance` 都是干净的包提交，`requires` 照清单记下，没有警告；
- 包自己的测试：Hunter 11 过；Tracer 83 过、4 跳过（`test_main_vcan.py` 要 `TRACER_VCAN_TESTS=1`，按约定不默认跑）；
- Studio：nav-bridge lib 111、dora_node 6、install_sh 7、zenoh_loop 15、dviz_cmd 5、dviz_probe 6；dviz-protocol 25；dorobot-plugin-dviz 134 + 20 + 18（用 `work/p4s2/pcshim`，只用于测试）。
- `apps/hunter` 重新生成（render id `edc3f75a06eb67ee`）。

**偏差：**
1. **Tracer golden：** `tests/golden/tracer_mini/bridge_installed.json` 是车上装的文件的原样拷贝，没改它；`test_golden_dataflow.py` 把 `format` 列为明确允许的差别（`FORMAT_ADDED`，并检查值等于 `versions.yaml`），和以前 `NAV_API_ADDED` 的做法一样。
2. **场地档案**算在 `robot_profile` 里（同一份文档，同一个指纹），没有单独的接口。
3. **Hunter 包的 `requires.sensor_formats`** 写 `[XYZITRR, IMU_JSON]`（它也用 WIT IMU），Tracer 包写 `[MID360, IMU_JSON]`。计划例子只写了 XYZITRR。
4. **清单 1.0 的 `requires` 必填**（老格式才只警告）；不写上限的范围给警告。`requires` 里不能写 `dviz_protocol`（Studio 的）和 `package_manifest`（用 `manifest_version`）。
5. **dviz 协议的版本字段** 叫 `protocol`（`NavStatus`）。桥只查 `bridge.json` 的大版本；面板还不比较 `protocol`（以后真有 2.0 时再加）。
6. 测试的临时核心树（`test_golden_dataflow`、`test_static`、`test_chassis_contract`、`test_go2_draft` 的 fixture）多拷一个 `contracts/`：生成 `bridge.json` 要读 `versions.yaml`。
7. Hunter 包的 `verified` 记了两条：`aefa432` + `3b5bf78`（L0–L2 52 PASS、实车 A′）和 `1df5cae` + `404b86a`（L0；实车 D、C、B 两轮是树内 `hunter_se` 跑的，数值相同）。Tracer 包两条，都是 `fd24411`：`de983c3` L0–L2 63 PASS，`718f3fb` 实车 L4 71 PASS。本核心上的 L0 没有写进 `verified`（还不是验收）。

**还剩：** 推送（DORA_NAV、两个包、Studio 分支）等用户说；Tracer 包和 Orin 那边的会话协调（本地提交 `0879516`）；R1 以前的核心没有版本检查（已知限制，包的 README 写明了）。
