# R3 导出车型包（不删树内）（计划）

日期：2026-11-30。总纲：`docs/superpowers/specs/2026-11-30-hardware-decoupling-goal.md`（第 3 节 G1、G2，第 5 节 R3 和原则"先证明外部包能接管部署，再移走树内实现"，第 9 节车型包仓库）。接在 R1（`plans/2026-11-30-r1-interface-versioning.md`，清单 1.0）和 R2（`plans/2026-11-30-r2-package-tooling.md`，从工作区自启、回滚）之后。

## 目标

两个车型包（Hunter：`hunter-se-dora-node`；Tracer：`tracer-mini-dora-node`）和当前核心对齐，并且在**同一个新核心提交**上、都从工作区证明：包能接管树内车型做的每一件事——生成、L0–L2、启动、停止，以及回滚到树内入口再回来。树内的车型文件一个都不删、不挪（那是 R5，在 R4 实车验收之后）。

**不在范围：** 删除或移动树内的 `robots/hunter_se`、`robots/tracer_mini`、`modules/chassis/*`、`sites/*`（R5）；实车（R4）；can0（不起、不发）；宿主机 systemd 单元；推送；改 Orin 上的任何东西（Orin 的 Tracer 部署还是树内的，那边的会话也在用 Tracer 包的仓库：这里只在本地提交）。

## 范围和做法

### a. 对齐清点（每台车）

- **生成结果：** 用当前核心把树内车（`hunter_se` + `area_3p2x4p6_20261127`，`tracer_mini` + `garage_20261121`）和包里的车（`agilex_hunter_se` + `agilex_hunter_lab_20261127`，`agilex_tracer_mini` + `tracer_garage_20261121`，场地内容相同）分别生成到工作区，逐个文件、逐个数据流比较。比较时去掉 `_comment`、YAML 注释、render id（`work/r3/normdiff.py`）。预期的差别只有：节点路径（包里的适配器）、注释、render id、包不能重名的名字（车名、驱动名、场地名）、模型文件的路径。
- **档案和驱动描述：** 逐键比较（注释除外）。
- **底盘适配器的行为：** Hunter 包的 `chassis_node.py` 和树内 `hunter_driver.py`；Tracer 包的 Python 节点和树内 C++ `tracer_dora_node` 的最新行为（例如约定 1.1 的可选 `rc`）。
- **文档：** 包的 README、清单注释、`requires`。
- 结果写进下面的"对齐清点"表，并按表把包补齐（只在包里改，提交在包的本地仓库）。

### b. `run.py scenario` 支持车型包

场景文件（`tools/conformance/scenarios/hunter_*.yaml`）写的是树内的 `hunter_se` 和 `area_3p2x4p6_20261127`。加 `--package P --workspace W`（同 `check`：包先查、不准重名、工作目录默认 `W/conformance/scenario_<名字>`），以及 `--robot`、`--site` 覆盖场景文件里的车和场地（包里同一台车、同一个场地换了名字）。场景的目标按 id 在场地里找，所以场地内容相同就是同一个场景。单元测试。

### c. 同一个核心提交上，每个包从工作区

- 生成（`render.py --package --workspace`）；
- L0、L1（替身在 vcan0）、L2（仿真；Tracer 用包的 `tracer_garage_20261121`，地图在容器里挂在 Orin 的路径）；
- Hunter 包：场景（掉头 D、近目标、贴墙 B、B↔C、会话 D→C→B），`run.py scenario --package`；
- 启动、停止：`apps/common/autostart.sh` / `autostop.sh`，`NAV_WORKSPACE` / `NAV_PACKAGE`，用包的 **vcan 拷贝**（底盘口 `vcan0`，雷达网络在 `lo`，IMU 口不存在；Tracer 的 Mid-360 也在 `lo`），dora 是真的，`dora list` 看到 Running，适配器"disarmed (listening only)"，can0 的计数前后不变；
- 回滚：工作区 → 树内入口（树内档案用 can0 / `can_usb`，真起需要真底盘：用桩 dora）→ 再回工作区（真起）；
- 每个包的清单记一条 `verified`（这个核心提交、包提交、日期、跑了哪些级别），照 R1 的清单规则（记录，不参与兼容检查）。

### d. 回归

README 那一组 pytest（+ `modules/interface/nav_command`、`apps/common/test_viz_overlay.py`）、ctest -j6、selftest 25/25、Tracer L2（`C2.state_rate` 偶发就重跑一次）、Hunter L2、ref_ackermann L2，都用重新构建的 Studio 桥（`STUDIO_BRIDGE_DIR=/home/demo/dora_nav_x/build/nav-bridge-git-target/release`）；`tracer_mini`、`go2_mid360`、`ref_ackermann`、`hunter_se` 的树内生成结果不变。

## 任务

1. 计划（本文件），先提交。
2. 对齐清点，补齐两个包（包的本地提交）。
3. `run.py scenario --package --workspace --robot --site`，测试（核心提交）。
4. 记下核心提交；两个包：生成、L0–L2、Hunter 场景、启动 / 停止、回滚。
5. 两个包的 `verified`（包的本地提交）。
6. 回归。
7. 进度、总纲第 6 节 R3 一行（最后一个核心提交）。

## 验收

- 对齐清点表：生成结果除预期差别外相同，或每个差别都有说明。
- 两个包在同一个核心提交上：L0–L2 通过；Hunter 包的场景和树内 `hunter_se` 的结果相当。
- 两个包从工作区真起真停（vcan 拷贝），回滚到树内入口再回来。
- 清单的 `verified` 记了这个核心提交。
- 树内车型文件没删、没挪；Tracer 行为不变（golden、Tracer L2、selftest）；回归全过。

## 已知限制（预先）

- 树内 Hunter 档案用 can0，树内 Tracer 档案用 `can_usb`（Orin 的 USB-CAN），本机都不能真起：回滚到树内入口只用桩 dora。
- Tracer 包的实车只在 Orin 上（R4，Orin 会话做，用户定时间）；这里只到 L2 和容器里的真起真停。
- vcan 拷贝里没有雷达和 IMU：真起只证明数据流能从工作区起、停，定位链没有数据。

## 对齐清点

（做完后填）

## 进度

（做完后填）
