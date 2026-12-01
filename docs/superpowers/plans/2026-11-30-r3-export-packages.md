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

**做法：** 核心 `f032f23`（档案、驱动、生成器和 `c09831c` 相同），树内车和包里的车各生成到 `work/r3/parity/` 下的工作区，`work/r3/normdiff.py` 逐文件比较（JSON、YAML 按结构比，去掉 `_comment`、注释、render id），档案和驱动描述逐键比较（`yaml` 展平），适配器逐行读。

| 项目 | Hunter（`hunter_se` ↔ `agilex_hunter_se`） | Tracer（`tracer_mini` ↔ `agilex_tracer_mini`） |
|---|---|---|
| 档案 `robot.yaml`（注释除外） | 只有 `robot`、`chassis.driver` 两个名字不同。`self_filter_margin` 0.05、`change_penalty` 3、雷达高 0.799、阶段 1 的阿克曼控制器键都已在包里（`5df8588`、`6e648ff`） | 名字两个；**包里少 `modules.super_lio` 三个键**（`lio.map.save_map_dir`、`lio.ros.lidar_topic`、`lio.ros.imu_topic`）：树内 `f1ac3ed` 把模块默认改成和车无关时把 Tracer 的旧值搬进了档案，包写于 `fd24411` 之前没跟上 → **已补**（包 `965e40d`），值没被用到（不存图，Dora 节点不读话题），补上后生成结果和树内一致 |
| `kit.yaml` | 只有 `robot` | 只有 `robot`、注释（`claims: 4` 两边相同） |
| 驱动描述 | `name`、`node.path`、`config.default`、`double.program`（包里的路径，相对包根）；其余键（`chassis_contract_version`、`bringup_link_param`、`restart_policy`、`double.*`）相同 | 同左 |
| 驱动默认配置 | 逐字节相同（注释除外） | 包里多 `"port": null`（档案的 `chassis.params.port` 盖掉，生成结果相同） |
| 场地 | 只有 `site` 名字和注释 | 同左 |
| 生成结果（15 / 16 个文件） | 只差**底盘节点路径**（`modules/chassis/hunter_dora/src/hunter_driver.py` ↔ 包的 `nodes/chassis.py`） | 补齐前 5 处（节点路径、模型路径、上面 3 个 `super_lio` 值），补齐后只差**底盘节点路径**（C++ `tracer_dora_node` ↔ 包的 `nodes/chassis.py`）和 **`bridge.json` 的模型文件路径**（两边的 STL 逐字节相同） |
| 适配器行为 | `HunterCore`（状态机、停止序列、`state`）和树内 `hunter_driver.py` 逐行相同，只有 I/O 拆到 `client/`、打印的前缀不同；可选 `rc`（约定 1.1）已有（`control_mode` 2 或 3） | 树内 C++ 节点 `deb42d4` 起在 `state` 里带可选 `rc`（`control_mode` 3），**包没有** → **已补**（包 `965e40d`）：`rc = control_mode in RC_MODES`（2 或 3，和包自己的武装拒绝、`rc_override` 同一个判断；树内只认 3，两边只在串口控制 2 时不同，Tracer Mini 遥控报 3），第一帧 0x211 以前不带；测试 `test_state_rc_flag`；`requires.chassis_contract` 改成 `>=1.1,<2`。其余（`base_state_silent`、0x211 单独判断）是包比树内多的，`fd24411` 上实车 L4 验过 |
| 替身 | 相同（导入路径不同） | 包的替身遥控期间收到 0x421 仍保持 `control_mode` 3（按实车 candump），树内的回到待机；包自己的选择，L1 照过 |
| 文档 | README 已写 R1 清单、R2 工作区启动；本次加 `verified` 和"状态" | README 的 `requires` 和 `state` 一节改了；本次加 `verified` |

**结论：** 两个包和当前核心对齐后，生成结果和树内车只差预期的东西（底盘节点路径、模型路径、注释、render id、包里的名字）。

## 进度

**2026-11-30：完成**（Xavier，`dnx` 容器）。任务 1–7 都做了；树内车型文件一个都没删、没挪。

**验收用的核心提交：`f032f23`**（`feature/hunter-se`；和 `c09831c` 比只多了 `run.py scenario` 的包支持，档案、驱动、生成器、节点都没变）。

**提交（都只在本地，没推送）：**
- DORA_NAV：`2076f7b` 本计划；`f032f23` `run.py scenario --robot / --site / --package / --workspace`（测试 +3，conformance README，`INTEGRATION.md` 第 9 节）；本提交：进度和总纲第 6 节。
- Tracer 包（`pkgs/tracer-mini-dora-node`）：`965e40d` 对齐（`state` 带可选 `rc`、`requires.chassis_contract >=1.1`、档案补 `modules.super_lio` 三个值、README、测试）；`7c6fd2d` `verified`（核心 `f032f23`）和 README 状态。
- Hunter 包（`pkgs/agilex-hunter-dora-node`）：对齐时什么都不用改（见上表）；`25565de` `verified`（核心 `f032f23`，包 `bc0ea06`）和 README 状态。

**b. `run.py scenario` 支持车型包：** `--robot`、`--site` 换掉场景文件里的车和场地（报告里另记 `file_robot` / `file_site`），`--package`、`--workspace` 和 `check` 一样（先比清单版本；工作目录默认 `<工作区>/conformance/scenario_<名字>…`；报告记 `package`、`workspace`）。

**c. 两个包从工作区（核心 `f032f23`）：**

| | Hunter 包（`bc0ea06`，工作区 `ws/r3_hunter`） | Tracer 包（`965e40d`，工作区 `ws/r3_tracer`） |
|---|---|---|
| 生成 | `render.py --package --workspace`：15 个文件 + 数据流 | 14 个 + 数据流 |
| L0–L2 | **67 PASS**，0 FAIL / SKIP（树内 `hunter_se` 同一核心：67） | **64 PASS**，0 FAIL / SKIP（含新的 `C2.rc_flag`：205 条 `state` 带 `rc`，接管时 11 条为真；`C7.rc_override` 过）。树内 `tracer_mini` 65 = 64 + `static.golden`（只有树内有）。`package_provenance` 干净 |
| 场景 | 见下表 | —（场景只有阿克曼车的） |
| 启动 / 停止（真 dora） | vcan 拷贝 `work/r3/hunter_vcan_pkg`（底盘 `vcan0`、雷达 `lo`、没有 IMU），`autostart.sh` 从 `ws/r3_hunter_vcan`：`hunter-nav` Running，15 个节点，适配器"on vcan0; disarmed (listening only)"；`autostop.sh`：停掉并 `dora destroy`，"0 stop frames" | vcan 拷贝 `work/r3/tracer_vcan_pkg`（底盘 `vcan0`、Mid-360 在 `lo`），从 `ws/r3_tracer_vcan`：`tracer-nav` Running，14 个节点，适配器"DISARMED (listening only)"；停掉，"0 stop frames" |
| 回滚 | 树内入口 `apps/common/autostart.sh`（`hunter_se`）用桩 dora、真 `render.py`：生成 `apps/hunter/`（节点路径树内的 `hunter_driver.py`），`dora start hunter-nav.gen.yml --name hunter-nav`；`autostop.sh` 停同一个名字；再回工作区真起真停一次 | 树内入口 **`apps/tracer/autostart.sh`**（Orin 的单元跑的就是它）用桩 dora：生成 `apps/tracer/`（C++ `tracer_dora_node`），起、停 `tracer-nav`；再回工作区真起真停 |
| 单元 | `install_autostart.sh`（`NAV_UNIT_DRYRUN=1`，草稿目录 `work/r3/units_hunter/`）：工作区 → 树内 → 工作区，两个单元只差 `Environment=NAV_WORKSPACE` / `NAV_PACKAGE` 两行，前后两次工作区单元逐字节相同 | 同左（`work/r3/units_tracer/`） |
| can0 | TX 计数前后都是 34693，链路一直 down | 同左 |

日志：`logs/r3_pkg_{hunter,tracer}.log`、`logs/r3_scen_*.log`、`logs/r3_cmp_*.log`、`logs/r3_startstop_{hunter,tracer}.log`；脚本 `work/r3/`（`parity.sh`、`normdiff.py`、`runall.sh`、`cmp.sh`、`startstop.sh`、`stub_dora.sh`、`renders.sh`）。

**Hunter 场景（逼真仿真，`run.py scenario`），同一个核心 `f032f23`：**

| 场景 | 包（`--package`） | 树内 `hunter_se`（同一核心） | 以前树内的记录（`plans/2026-11-29-uturn.md`） |
|---|---|---|---|
| 掉头 D（`hunter_uturn`） | 7/8（1 次 `no_progress`，离 D 0.78 m） | 8/8（60.5–86.8 s） | 8/8 |
| 近目标（`hunter_near_goal`） | 6/8；再跑 16 个种子 13/16 | 13/16（种子 1–8：8/8，9–16：5/8） | 8/8 |
| B 贴墙（`hunter_b_near_wall`） | 8/8 | — | 8/8 |
| B 从 C（`hunter_b_from_c`） | 8/8 | — | 7/8，重跑 8/8 |
| C 从 B（`hunter_c_from_b`） | 7/8（1 次到时，离 C 0.14 m） | 7/8 | 8/8 |
| 会话 D→C→B（`hunter_session_dcb`） | 8/8 | — | 7/8 |

**怎么看：** 场景里底盘节点换成仿真，两边的生成结果除节点路径外完全相同（对齐清点），所以场景栈是同一个。同一个种子两次跑的结果也不一样：包第一次在种子 4、5 失败，第二次在 7、8、9；树内在 9、12、16。差别是运行之间的波动，不是包的问题。**但近目标在这个核心上两边都只有约 80%（各 13/16），低于项目的 ≥ 7/8**，也低于 `2026-11-29-uturn.md` 里 8/8 的记录。失败都是离目标 0.03–0.29 m 的 `no_progress` / 到时，是"近目标短动作"剩下的问题。核心是同一套代码，所以这是核心（控制器）的未完成项，不归 R3。

**d. 回归（核心 `f032f23`，Studio 桥 `build/nav-bridge-git-target/release`，`logs/r3_*.log`）：**
- pytest（README 那一组 + `modules/interface/nav_command`）：1528 过（R2 时 1525，新增 3）；
- `apps/common/test_viz_overlay.py`：100 过；
- ctest -j6：522/522；
- selftest：25/25；
- Tracer L2：一次过，65 PASS（`C2.state_rate` 偶发这次没出现）；
- Hunter L2：67 PASS；
- ref_ackermann L2：67 PASS；
- 包自己的测试：Hunter 11 过；Tracer 84 过、4 跳过，`TRACER_VCAN_TESTS=1` 的 4 个也过；
- `verified` 提交以后两个包的 L0 各 10/10；
- 树内生成结果：`tracer_mini`（`garage_20261121`、`garage_20261121_opt5`）、`go2_mid360`、`ref_ackermann`、`hunter_se` 用 `c09831c` 和 `f032f23` 各生成一遍（`work/r3/renders.sh`，同一路径比较）：除 render id 外逐字节相同（render id 跟检出路径有关）；
- 温度最高 50 °C。

**偏差：**
1. **Hunter 包不用改：** 档案、驱动描述、默认配置、适配器逻辑在 R1 / R2 之前已经和树内对齐（`5df8588`、`404b86a`、`6e648ff`）；这次只加 `verified` 和 README 状态。
2. **Tracer 包的 `rc` 比树内宽：** 认 `control_mode` 2 和 3（树内 C++ 只认 3）。这是包原来就有的武装拒绝 / `rc_override` 判断，`rc` 跟着它走；Tracer Mini 遥控报 3，两边只在串口控制（2）时不同。
3. **回滚用真 `render.py` 写进了树里的 `apps/hunter/`、`apps/tracer/`**（git 忽略的生成文件，和树内入口平时做的一样，内容等于树内档案的生成结果）。树内的源文件没被写。
4. **场景的 `--require` 没达到：** 掉头 7/8、近目标 6/8、C 从 B 7/8，`run.py` 退出 1；同一核心上树内结果相当（见上）。
5. **Tracer 包只在 Xavier 的容器里验**（地图挂在 Orin 的路径）；Orin 上什么都没动。

**R4 要做的（每一步实车都要用户 go）：**
- **Hunter 包，Xavier：** 只读核心检出（`clean/DORA_NAV` 更新到 `f032f23` 或之后）+ 包 `25565de`：L0–L2，再上车：preflight、arm、目标（A′ / B / C / D）、disarm，**补上 estop / release**，`live report` 判 L4、`kit.yaml` `claims: 4`。真车用包本身（`can0`，雷达 eth0 10.0.0.100，IMU 230400），先确认 `ip -br addr show eth0` 和 can0 由用户拉起。
- **Tracer 包，Orin：** Orin 的 Claude 会话做，用户定时间。要的东西：
  1. 拿到核心 `f032f23`（或之后）和 Tracer 包 `7c6fd2d`（两个都还没推送：用户说推了以后，Orin 从私有库拉，或者用 bundle）；
  2. Orin 上的包检出要能和那边会话本地的改动合并（那边也在用这个仓库）；
  3. 先在 Orin 上从工作区跑 L0–L2；
  4. 切换：`systemctl --user stop dora-nav` → `install_autostart.sh tracer --workspace <W> --package <P>` → 确认 `~/.config/dora-nav/env` 里没有冲突的 `NAV_WORKSPACE` / `NAV_PACKAGE` → 启动；回滚按 `apps/common/README.md`（不带 `--workspace` 重装）。切换前先演练一次回滚；
  5. 实车 L4（preflight、arm、目标、disarm、estop、release）用包的节点在新核心上再跑一遍（`fd24411` 上的 L4 是旧核心）。
- **核心的未完成项：** 阿克曼近目标短动作在逼真仿真里约 80%（树内和包一样），要么 R4 之前改控制器，要么把 7/8 的要求改成按多种子统计。
- 推送（DORA_NAV、两个包）等用户说。
