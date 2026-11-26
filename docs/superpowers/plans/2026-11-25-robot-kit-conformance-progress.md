# 机器人套件和一致性测试 进度（第一期：Tracer 参照套件）

日期：2026-11-25（真车 L4 在当天 19:03–19:12 PST）。
设计：`docs/superpowers/specs/2026-11-25-robot-kit-conformance-design.md`（`ce14177`）。
计划：`docs/superpowers/plans/2026-11-25-robot-kit-conformance.md`（`867dc72`）。

分支：DORA_NAV `feature/robot-kit`，从 `feature/viz-costmap` 的 `ef8ebe9` 开，只在本地，没有推送。worktree 在 `/home/nvidia/nvme/dora-lab/tmp/DORA_NAV-kit`。车上的检出 `~/nvme/DORA_NAV` 没有动过：仍是 `feature/viz-costmap`，测试只用了它 `build/` 里的二进制。

## 结果

| 等级 | 内容 | 结果 |
|---|---|---|
| L0 | 静态检查（10 项） | 全过 |
| L1 | 底盘契约 C1–C11（23 项），`vcan0` 上用替身 | 修完后连跑 3 次都到 L1，修完最后一轮后又连跑 3 次 |
| L2 | `sim2d` 仿真整链 + Studio 桥：S1 数据流、S2 命令安全、S3 身份 | 连跑 3 次都到 L2，最后一轮修完后又连跑 3 次 |
| 自检 | 好驱动 + 坏底盘 B1–B12 + 两个防误连真车的用例 + 5 s 超时 + 错 `robot_id` | 17/17（B12 是第二期前补的）；每个坏底盘只被它对应的检查项抓出，没有一个是靠"前提不成立"算抓到的 |
| L4 | 真车：preflight、arm、前方 0.47 m 的目标、disarm、急停、解除 | **到 L4**。目标 4.5 s 到达，误差 2.5 cm / 3.9° |

最终报告：`~/nvme/dora-lab/tmp/conformance/fw2_l2run3/report_l4.json`（L0–L2 在 `e704692` 跑，L4 用 nav_logger 记录 `20261125_190318`）。

整个过程中车上的 `tracer-nav` 一直在运行。测试期间，车上桥节点和 `nav_command` 的日志里没有任何来自测试的命令。单元测试：`tools/conformance/tests` 加 `tools/profile/tests` 共 877 个，`apps/tracer/test_viz_overlay.py` 76 个，全部通过。

## 各任务

| 任务 | 内容 | 提交 | 审查 |
|---|---|---|---|
| 1 | 档案派生 `sim2d.json`；场地 `test_goals`；契约写入 `cmd_timeout_s ≤ 0.5` | `a02c9b7`、`8d847bf` | 修 1 轮 |
| 2 | `kit.yaml`、驱动描述的 `double:`；检查结果和等级计算 | `e015356` | 一次通过 |
| 3 | L0 静态检查、`run.py check` | `c1f6afe`、`a16ae57` | 修 1 轮 |
| 4 | Tracer CAN 编解码、假底盘 | `434e9cd`、`e3b80e5` | 修 1 轮 |
| 5 | L1 底盘契约 | `d26350f`、`2340afb`、`d1a670f` | 修 2 轮；集成时发现 C8 的问题 |
| 6 | 由档案推出 Studio 的数据流预期 | `285aecb` | 一次通过 |
| 7 | L2 仿真整链 | `167b040`、`d00c5fe` | 修 1 轮；集成时发现 nav/goal 频率预期的问题 |
| 8 | 自检 | `b7f4dc8`、`06c531c` | 修 1 轮 |
| 9 | L4 实车清单 | `8092620`、`986d2b5`、`d9f3957`、`e8cfac3` | 修 2 轮，真车上又修 1 次 |
| 10 | 给 AI 的生成指南 `docs/ROBOT_KIT.md`、脚手架 `new_kit.py`、README | `d67af69`、`f99b0ea` | 修 1 轮 |
| 整体审查 | 两次整分支审查合成一轮修复（见下面"两个会话"） | `b13baa2` … `e704692`，共 18 个提交 | 一次范围审查通过 |

## 集成时发现、已经修好的问题

- **C8 上游断开。** 原来的 0.3 s 时限把 Dora 自己传递 InputClosed 的延迟（0.18–0.32 s）也算在驱动头上，正确的驱动大约每 3 次就 FAIL 1 次。现在加了一个只记录 `state` 的监视节点，改判"1.14 s 内停住，并且报 `armed:false`"（R21）。忽略上游断开的坏底盘 B5 照样被抓。
- **S1 的 `nav/goal` 频率。** 桥节点除了每 2 s 发一次，每个目标开始和结束时还各发一次。测试自己发 3 个目标，正好多出 6 条（51 条 > 上限）。现在预期里扣掉测试自己引起的这些消息（R25）。
- **自检可能因为错的原因通过。** 真 Tracer 节点没起来时，C4 会因为"车没在动"这个前提失败，以前也算成"抓到了"。现在前提失败一律不算，真 Tracer 用例还必须先证明节点确实在跑。
- **C3 只测了正向指令。** 只在一个方向限速的驱动能通过 L1。现在加了反向一步，新增检查项 `C3.cmd_capped_neg`（R40）。
- **真车上 `estop` 的静止判定。** 车停着时定位位姿每秒也会抖 2–3 cm，1 cm 的门槛总是拒绝。现在改为"底盘未武装、状态新鲜，并且 1 s 内位置变化 < 5 cm"（R45）。

## 两个会话

最后阶段，另一个会话（原本用于 Go2 测试）也在同一个 worktree 里执行这个计划：它做了自己的整体审查，派出的修复代理提交了 `b13baa2` … `8eeb2a2` 共 6 个提交。发现后两边协调好：用户决定由本会话继续；对方停下修复代理，不再碰这个分支和 vcan0 上的测试。对方的 6 个提交保留下来作为基础，它没做完的项目和本会话的修复清单合成一轮修完，最后由一次范围审查连同对方的提交一起审过。

两边裁定冲突的地方，采用更严的一方：
- 例外改为白名单，只允许 `C7.rc_override`、`C7.base_fault`、`C10.not_ready`；
- Tracer 的 `claims` 先设为 2，到 L4 后改为 4（本提交）。

## 另外发现的车上问题（不属于本项目）

车上的 hdl 定位节点在 2026-11-25 09:21:38 PST 崩溃。崩溃前位置估计已经发散（pos 约 1e6 m，fitness 1e12，每帧都 SKIP_FITNESS），最后 PCL `KdTreeFLANN::nearestKSearch` 断言失败退出，之后没有被重启。`loc_refine` 每 21 s 重定位一次，一直 "did not converge"，可信度一直是 stale。

经用户同意，执行了 `systemctl --user restart dora-nav`。重启后 8 s 定位就可信、进入 TRACKING。

崩溃日志保留在 `~/nvme/DORA_NAV/apps/tracer/out/01a2137e-72d9-7266-ba87-347ab4935272/log_hdl.jsonl`。原因还没查，需要另外处理：hdl 发散的原因，以及断言崩溃后数据流不重启 hdl 的问题。

## 替用户做的裁定

R1–R45 和每一轮修复的裁定都记在执行记录里。执行记录不进 git，已打包在 `~/nvme/superlio/backups/robot-kit-superpowers.tgz`，包里的 `progress.md` 是记录本身，另有各任务的说明、报告和审查用的 diff。影响行为的主要几条：

| 裁定 | 内容 |
|---|---|
| R8 | 每个 `test_goals` 都要 SUCCEEDED（设计优先于计划）；急停测试重发离最后一个目标至少 0.5 m 的那个目标 |
| R11 | 仿真起点取场地的 `start_pose`，不再用手写的 (0,0,0) |
| R16 | 探针节点 20 ms 一个 tick（计划写的是 50 ms） |
| R20 | 零速或待机必须在时限内到达硬件（设计优先于计划，去掉计划里的 +1 s 宽限） |
| R21 | C8 由监视节点判：停住并且报 `armed:false`，1.14 s 内 |
| R25 | `nav/goal` 的频率预期扣掉测试自己引起的消息 |
| R36 | 目标以 ABORTED 或 CANCELED 结束时先撤防一次，防止 goal_resume 之后重发目标让车自己动起来 |
| R37/R38 | L4 放到最后由用户在场做；本文件在 L4 之后写 |
| R39 | 替身的 `not_ready` 至少要有 `no_feedback` |
| R40 | C3 加反向一步 |
| R41 | 测试工具从不自己执行 `dora up` |
| R42 | 防误连真车：检查替身命令行、整个节点块，`bind.params` 必须覆盖所有真实链路参数，Tracer 替身只认 `vcan*` |
| R45 | `estop` 的静止判定改为 5 cm，并要求底盘未武装 |

## 第二期（Go2）之前要做的

2026-11-26 在 Orin 上做完（`ccccfef` … `12dee9f`，审查通过；之后 L2 连跑 3 次都到 L2，自检 17/17）：
- `C3.cmd_capped_neg` 也检查 v 的符号，收到后退指令却向前开就 FAIL；新增坏底盘 B12 专门测这一条。
- 防误连真车的检查也比较数字型的环境变量和参数（DDS domain 号这类值）；`gen` 引用不带结尾斜杠也能认出。
- `C10.not_ready` 例外只在 `not_ready` 为空时才算数。
- 信号处理：清理过程中屏蔽停止信号；不覆盖继承来的 SIG_IGN（`nohup`）。
- 数据流启动后出现的每个退出码 2 都给出底盘节点日志的位置。
- 文档写清 `live` 在目标已发出之后也可能以退出码 2 结束的情况。

审查留下的几个小项，已写进 opt5 的交接文档 `docs/superpowers/plans/2026-11-26-phase2-go2-handoff.md` 第 5a 节，由 opt5 先做。

推迟的几项：
- L4 的日志目录和端口改为取自档案；
- 合并重复的辅助函数；
- L0 之前先做环境检查；
- golden 测试的范围和超时；
- 一些文档措辞。

第二期从 2026-11-26 起改到 opt5 上做（Go2 只接 opt5）。Orin 留给 Tracer Mini，作为参照，仍用 dora 1.1.0。代码已同步到 opt5，见交接文档。

## 合并到车上检出时注意

这个分支合进车上的检出（`~/nvme/DORA_NAV`，`feature/viz-costmap`）以后，开机生成会多出一个 `gen/sim2d.json`，生成编号 `RENDER_ID` 也会变。Tracer 的其余生成配置和 golden 一致。

部署要按机器人档案那次的步骤来：先停、备份、可回滚，每一步问用户。
