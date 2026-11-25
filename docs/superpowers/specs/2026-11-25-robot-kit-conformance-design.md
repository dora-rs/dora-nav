# 机器人套件和一致性测试（设计）

日期：2026-11-25。分支：DORA_NAV `feature/robot-kit`（从 `feature/viz-costmap` 的 `ef8ebe9` 开）。

前置：机器人档案（`docs/ROBOT_PROFILE.md`、`docs/CHASSIS_CONTRACT.md`，2026-11-25 已部署到 Tracer）。

## 1. 目的

DORA_NAV 和 Studio 要做成和硬件无关的通用工具：
- 新机器人由 AI 很快生成"这台车特有的部分"，第三方也能自己接入；
- 可靠性不靠生成代码的 AI 自己说"写好了"，而是靠**契约 + 自动一致性测试**。

这个项目做两件事：
1. 定义**机器人套件**：一台车接入 DORA_NAV 和 Studio 要交哪些东西。
2. 做**一致性测试**：从外部黑盒地验证套件，不依赖真车。

先用 Tracer Mini 做参照套件，证明测试本身可信；再让 AI 按模板生成 Go2 套件，用同一套测试判断（第二阶段）。

**成功的标准：**
1. Tracer 参照套件在替身和仿真上通过 L0–L2，在真车上通过 L4（等级见第 6 节）。
2. **自检**：一组故意违反契约的坏底盘，每个都被对应的检查项抓出来。坏底盘指启动就武装、超时不停车、急停无效等。
3. **第二阶段**：Go2 套件由一个只拿到 `docs/ROBOT_KIT.md` 和 Go2 资料的 AI 代理生成，在替身和仿真上通过 L0–L2。记录人工改了多少处。

## 2. 目标、非目标、反目标

**目标**
- 套件的定义：哪些文件、放在哪里、写什么。
- 测试工具 `tools/conformance/`：分组、分级、报告。
- Tracer 的硬件替身：虚拟 CAN 上的假底盘。
- 仿真配置由档案派生：`sim2d` 的轮廓、起点、地图、雷达位置不再手写。
- Studio 侧的预期（`dviz_probe` 的 expect）由档案和桥配置推出，不再手写。
- 自检：坏底盘集合。
- 给 AI 用的生成指南 `docs/ROBOT_KIT.md` 和脚手架命令。
- 第二阶段：Go2 套件。

**非目标**（这次不做）
- Studio 的通用层：URDF、帧树、`studio-agent`、能力宣告。以后做，那时给测试工具加新的测试组。
- 雷达驱动的一致性：这次只做静态检查。
- 开机脚本通用化：现在只认 `apps/tracer/`。Go2 上真机之前要做，但它是单独的项目。
- 全向运动学、2D 管线（`stack: scan2d`）。
- 改 Studio 代码：只使用 Studio 已有的桥节点、`dviz_probe`、`dviz_cmd` 二进制。
- CI：先在 Orin 上由主控手动运行。

**反目标**（技术上能跑也算失败）
- 测试碰到真车：`can_usb`、UDP 9998、TCP 7450、任何运动。唯一的例外是 L4 实车清单，而且每一步都要用户说 go。
- AI 生成的套件由同一个 AI 生成的测试来判断。
- 一个违反 `CHASSIS_CONTRACT.md` 的底盘能通过测试。
- 改变 Tracer 的行为：生成的配置仍要和 golden 一致。

## 3. 约束

- **语言和依赖**：Python 3 标准库加 PyYAML 5.4.1，和 `tools/profile/` 一样。Orin 上不装任何东西：不用 apt、pip、dpkg，也不用 python-can；CAN 用标准库 `socket.AF_CAN`。
- **和车上的 dora-nav 共存**：车上 `tracer-nav` 一直在跑，测试要和它同时运行。
  - 数据流名统一为 `conf-<robot>-<组>`；
  - 端口：桥 TCP **7452**，`nav_command` UDP **19997**。不用 7450、9998，也不用 Studio 仿真的 7451、19998；
  - 底盘只能接替身：测试工具发现底盘配置里的链路参数等于档案的真实值（Tracer 是 `can_usb`）时，拒绝运行（L4 除外）。
- **虚拟 CAN 要 sudo**：`modprobe vcan`，再建 `vcan0` 并 up。每次开机做一次，测试工具只检查、不自己执行，缺了就打印要运行的命令。
- **代理的权限**：实现代理（子代理）不运行 dora、systemctl、CAN 工具。所有真正跑数据流的测试由主控运行，L4 要用户在场。
- **Dora 1.1**，在 DORA_NAV 仓库里运行；Studio 的二进制从 `STUDIO_BRIDGE_DIR` 取，默认是 `~/nvme/dora-lab/tmp/nav-bridge-target/release`。
- **用哪份代码、哪份二进制**：做法和 Studio 的 `run_sim.sh` 一样，分两个变量。
  - `DORA_NAV`：节点二进制所在的检出，默认 `~/nvme/DORA_NAV`（车上那份的 `build/`）；
  - 测试工具自己所在的仓库：提供 `render.py`、模板和替身。

  第一期**不改任何 C++ 节点**（底盘节点、`sim2d` 都不动，新东西全是 Python），所以开发 worktree 不需要编译，直接用车上那份 `build/` 里的二进制。测试数据流用绝对路径指向二进制。
- **不在车上部署这个分支。** 开发和测试都在 worktree 里做；L4 也从 worktree 运行，对着车上正在跑的 `tracer-nav`。以后合并进车上那份检出时，`render.py` 的改动会让开机生成的结果变（多一个 `sim2d.json`，生成编号也会变），所以要按机器人档案那次的部署步骤来：先停、备份、可回滚，每一步问用户。
- **车动之前**必须有用户明确说 go；动作短、慢；做完撤防。

## 4. 做法（用户选了 1）

| 做法 | 内容 | 取舍 |
|---|---|---|
| **1. 以 DORA_NAV 为中心，黑盒测试（选定）** | 套件就是 `robots/<车>/` 目录加驱动；`tools/conformance/` 用真 Dora 数据流加硬件替身，从外部测底盘节点；仿真整链加 Studio 工具查数据和命令 | 能测出最要紧的底盘安全问题；不改节点代码。代价：要虚拟 CAN（sudo）。只覆盖用 dora_nav 的车 |
| 2. 以 Studio 为中心 | 只通过 Zenoh 连一台在跑的车，检查 Studio 看到的东西 | 不用 dora_nav 的第三方也能用；但看不到底盘节点，"超时不停车"测不出来。以后做通用层时再加 |
| 3. 每个驱动自带单元测试 | 白盒，像 Tracer 现有的 20 个 gtest | 每种语言、每个驱动各写一套；AI 生成的驱动由 AI 生成的测试来判断，等于自己给自己打分 |

做法 1 里查数据流和命令的检查只通过 Zenoh 进行，以后可以直接搬去做做法 2 的通用版本。

## 5. 套件：一台车要交的东西

| 文件 | 新旧 | 内容 |
|---|---|---|
| `robots/<车>/robot.yaml` | 已有 | 机器人档案 |
| `robots/<车>/model/` | 已有（可选） | Studio 显示的模型，STL / OBJ / GLB，≤ 4 MiB |
| `robots/<车>/kit.yaml` | **新** | 套件说明：版本、管线（v1 只有 `lio3d`）、声称达到的等级、L4 实车清单的参数（只有测试目标的距离上限 `max_goal_dist_m`，默认 1.0；速度就用档案的限速，L4 不另设速度、不重新生成车上的配置）、例外（见第 6 节） |
| `robots/_drivers/<驱动>.yaml` | 已有，**加 `double:`** | 硬件替身：程序路径、测试时怎么把驱动指向替身（比如 `bind: {params: {port: vcan0}}`，只在测试生成的配置里生效）、要先准备好什么（`requires: [vcan0]`）、替身能模拟哪些硬件事件以及驱动对每个事件应报的理由（`events: {base_silent: base_silent, rc_override: rc_override, base_fault: base_fault}`）、能否模拟"没准备好"（`not_ready: [no_feedback, low_battery]`，用于 C10） |
| 驱动模块目录下的 `double/` | **新** | 替身程序。和驱动放在一起，由驱动作者维护 |
| `sites/<场地>/site.yaml` | 已有，**加可选的 `test_goals`** | 仿真用的几个目标点 `[{id, x, y, yaw_deg}]`。点的位置取决于地图，所以属于场地 |

### 替身和测试工具之间的约定（与驱动无关）

替身是一个独立进程，由测试工具启动：
- **标准输入**收 JSON 行命令：`{"cmd":"feedback","on":false}`、`{"cmd":"event","name":"rc_override"}`、`{"cmd":"battery","v":20.0}`……
- **标准输出**写 JSON 行事件，带单调时钟时间：
  - `{"t":…,"kind":"motion","v":…,"w":…}`：一条运动指令到达"硬件"；
  - `{"t":…,"kind":"mode","mode":"command"|"standby"}`；
  - `{"t":…,"kind":"ready"}`。

测试工具只看这些事件，不认识 CAN。所以换成 Go2 时只换替身，测试组本身不变。

**Tracer 的替身**（`modules/chassis/tracer_dora_node/double/fake_tracer_base.py`）：
- 用 `socket.AF_CAN` 在 `vcan0` 上扮演 Tracer 底盘：
  - 5 Hz 发 0x211（系统状态：车辆状态、控制模式、电压、故障码）；
  - 约 50 Hz 发 0x221（运动状态，回显收到的速度）；
  - 收 0x421（模式切换：0x421#01 之后 0x211 的控制模式报"CAN 指令模式"）和 0x111（运动指令），转成事件。
- 帧格式以 ugv_sdk 的 `protocol_v2`（`~/nvme/tracer_ws/src/ugv_sdk`，只读）为准。

## 6. 测试分级

| 等级 | 测试组 | 需要 |
|---|---|---|
| L0 | 静态 | 只要仓库 |
| L1 | 底盘契约 | 替身（Tracer：`vcan0`）、Dora |
| L2 | 仿真整链 | `sim2d`、Studio 桥和工具 |
| L3 | 录包回放（可选） | 录包；车上的数据流要停（会占用雷达和 CPU），要用户同意 |
| L4 | 实车清单 | 真车、用户在场、每一步用户说 go |

等级顺序是 L0 → L1 → L2 → L4。**L3 是可选的附加项**，不是 L4 的前提，也不在第一期的计划里：Tracer 的回放已经由 Studio 的 `run_replay.sh` 覆盖。

报告是 JSON 文件加一份文字摘要。每个检查项写：
- 编号，如 `chassis.timeout_zero`；
- 对应的契约条款；
- 结果：PASS / FAIL / SKIP / EXEMPT；
- 证据：时间、收到的事件。

**什么算"达到 Lx"**（防止"替身什么都不声明就过关"）：
- 这一级和以下各级的每个检查项都是 PASS，或者是**经人批准的例外**（EXEMPT）。
- 因为环境没准备好而 SKIP（比如没有 `vcan0`），这一级就**没达到**。SKIP 不等于通过。
- **替身的最低要求**：每个替身必须能模拟 `base_silent`（链路断开，任何底盘都有链路）。`rc_override` 和 `base_fault` 也必须能模拟，除非这台车的硬件根本没有遥控器或故障上报，而且 `kit.yaml` 里有经批准的例外。
- **例外**写在 `kit.yaml`：`exceptions: [{check: C7.rc_override, reason: "…", approved_by: <人名>, date: …}]`。
  - 没有 `approved_by` 的例外按 FAIL 处理。
  - 生成套件的 AI 可以提出例外，但不能批准。批准人是用户或用户指定的人。
  - 报告里列出全部例外。

## 7. 测试工具 `tools/conformance/`

```bash
python3 tools/conformance/run.py --robot <车> --site <场地> --level 2 [--groups static,chassis,sim] [--work DIR] [--report FILE]
python3 tools/conformance/run.py selftest         # 坏底盘必须被抓出
python3 tools/conformance/new_kit.py <车> [--new-driver <驱动>]   # 脚手架
```

- 生成配置一律写到 `--work` 目录（默认在 `$TMPDIR` 下），**不碰 `apps/<apps_dir>/`**。所以 `render.py` 要支持完整生成也带 `--out`（见第 14 节第 1 项）。
- 退出码：0 全过；1 有 FAIL；2 用法错或环境没准备好（比如缺 `vcan0`，并打印要运行的命令）。

### L0 静态

- 档案、场地、驱动描述能通过校验；`--configs-only` 和完整生成（写到工作目录）都成功。
- 底盘和雷达驱动都是 `implemented: true`；底盘驱动有 `double:`。
- 模型：文件存在、≤ 4 MiB、格式在 STL / OBJ / GLB 里；`bridge.json` 的 sha 等于文件的 sha256。
- `pure_pursuit` 的安全项都打开了：碰撞检查、停车区、`path_timeout_s` / `scan_timeout_s` / `pose_timeout_s` > 0（`ROBOT_PROFILE.md` "怎么加一台车"要求的那几项）。
- `tracer_mini` 另跑已有的 golden 测试。

### L1 底盘契约（逐条对应 `CHASSIS_CONTRACT.md`）

数据流 `conf-<robot>-chassis` 只有两个节点：
- 底盘节点：用测试生成的 `chassis.json`，已按 `double.bind` 指向替身；
- 测试驱动节点（Python）：按场景发 `cmd_vel` / `arm` / `estop`，记录 `state` / `odom`。

替身在数据流外面单独运行，代表硬件。

| 编号 | 检查 | 条款 |
|---|---|---|
| C1 | 启动后 2 s 内没有任何非零运动到达硬件；`state` 报 `armed:false` | 1 |
| C2 | `state` 全程至少每 0.2 s 一次，`reason` 不为空 | 输出 |
| C3 | 武装后指令到达硬件，值和 `cmd_vel` 相符；超出上限的被限到 `max_linear` / `max_angular` | 输入 |
| C4 | 停发 `cmd_vel`：在 `cmd_timeout + 2 个 tick + 余量` 内硬件收到零速或待机，之后不再有非零 | 2 |
| C5 | 撤防：同上，停住且不再有非零 | 2 |
| C6 | 急停：撤防并停住；急停保持期间 `arm` 无效；松开后仍撤防，要重新 `arm` 才动 | 2、6 |
| C7 | 武装中发生硬件侧事件（契约第 3 条列的：遥控接管、底盘故障、底盘失联）→ `state` 报 `armed:false`，理由等于驱动描述 `double.events` 里为这个事件声明的值，并且停住 | 3 |
| C8 | 上游断开：测试驱动节点退出（Dora InputClosed）→ 撤防并停住 | 4 |
| C9 | Dora Stop：武装时停数据流 → 退出前硬件收到零速或待机 | 5 |
| C10 | 硬件没准备好时 `arm` 被拒，`state` 报 `arm_refused:…`。逐项测替身 `not_ready` 声明的情况，Tracer 是"没有反馈"和"低电"。**低电只在这里测**：Tracer 在武装中电量变低时不撤防，契约第 3 条也没要求，所以 C7 不含低电 | 输入 |
| C11 | 任何撤防之后，不发 `arm` 就不会动 | 6 |

**时间余量**取自生成的底盘配置（有 `cmd_timeout_s` 就用它）。另外加一条上限：`cmd_timeout_s ≤ 0.5 s`，和安全门的 `stale_cmd` 一致。这条上限要写进 `CHASSIS_CONTRACT.md`，否则把超时设成 5 s 的驱动也算合格。

### L2 仿真整链

- 由档案派生 `sim2d.json`：地图 = 场地 `grid_yaml`，起点 = `start_pose`，轮廓，雷达位置 = `sensors.lidar.mount` 的 xy，`cmd_timeout_s`。由 `render.py --configs-only` 一起生成（第 14 节第 1 项），和别的派生值一样不许手写。
- 数据流 `conf-<robot>-sim`：沿用 Studio `tests/sim/nav_sim_cmd.yml.in` 的接法，模板放在 `tools/conformance/templates/` 里：
  - `sim2d` 代替底盘和定位；
  - 空闲的 `sim_mission` 只发可信状态；
  - `nav_command` 在 19997；
  - `goal_resume`、astar、RPP、`cmd_gate`；
  - 桥节点：用这台车生成的 `bridge.json`，端口改成 7452，打开目标命令，令牌放在工作目录里。
- 检查：
  - **S1 数据**：`dviz_probe --expect`。预期由管线和桥配置推出：要哪些实体（仿真里没有点云），频率上限 = `bridge.json` 的 `rates_hz` × 1.1。
  - **S2 命令安全**（沿用 `check_cmds.sh` 的步骤）：
    - 未武装发目标 → `not_armed`；
    - 武装后场地的每个 `test_goals` → `ok` 并且 SUCCEEDED；
    - 行驶中急停 → 目标被取消；
    - `arm` / `release` → `not_allowed`；
    - 不带令牌发目标 → `bad_token`；
    - 不带令牌发急停 → `ok`。
  - **S3 身份**：只用现有的 Studio 工具，不改 Studio。
    - `robot_id`：`dviz_cmd --robot <档案的 robot_id>` 能收到回复。桥节点只在 `dviz/<robot_id>/cmd` 上应答，编号不对就没有回复。
    - 模型：桥节点日志里 `robot model … sha256 <sha>` 那一行的 sha 等于档案模型文件的 sha256。
    - 轮廓：`bridge.json` 的轮廓和档案一致，这一项放在 L0 做静态比较（`bridge.json` 本来就由档案生成）。

    运行时逐点核对轮廓要给 `dviz_probe` 加功能，那属于以后的通用层，这次不做。

### L3 录包回放（可选）

把 Studio 的 `run_replay.sh` 推广成按档案运行。录包路径写在 `kit.yaml` 里。只有用户同意停掉车上的数据流时才跑。

### L4 实车清单

`run.py live` 一步一步打印、等确认，**从不自动连续执行**：
1. 车前检查（定位可信、TRACKING、底盘未武装、没有故障）；
2. 用户说 go → 武装；
3. 车前方一个 ≤ 1 m 的短目标 → SUCCEEDED，报误差；
4. 撤防；
5. 车静止时急停 → 安全门锁定；
6. 解除急停。

结果写进报告。Tracer 现有的 `live_drive.py` 和 `tracer_ctl.py` 的逻辑搬进来并通用化：日志目录、端口、编号都从档案和生成结果取。

## 8. 自检：测试本身可信吗

- **坏底盘集合**（`tools/conformance/selftest/`）：几个 Python 写的小底盘节点，同样通过 `vcan0` 说 Tracer 的 CAN 协议，所以用同一个替身。每个只违反一条：
  - B1 启动即武装；
  - B2 超时不停；
  - B3 撤防不发零；
  - B4 急停保持时 `arm` 照样生效；
  - B5 上游断开不撤防；
  - B6 `state` 每 1 s 才发一次；
  - B7 Stop 时不停车；
  - B8 不限速。

  `selftest` 断言每个坏底盘都让对应的检查项（C1…C11）FAIL。
- **配置变异**：真 Tracer 驱动配 `cmd_timeout_s: 5.0` → C4 必须 FAIL。
- **仿真变异**：桥配置的 `robot_id` 被改错 → S3 FAIL（`dviz_cmd` 收不到回复）。
- **静态变异**：`bridge.json` 的轮廓和档案不符 → L0 FAIL。
- **例外变异**：`kit.yaml` 里有一条没写 `approved_by` 的例外 → 这一级判为没达到。
- 好的 Tracer：替身和仿真上全部 PASS；真车上 L4 通过。

## 9. 给 AI 的生成指南和脚手架

`docs/ROBOT_KIT.md`（中文，和 DORA_NAV 其他文档一致）：
- 要收集的资料：厂商文档、URDF 或尺寸、传感器安装、底盘通信方式、限速；
- 逐步生成套件；
- 规则：物理量只写档案、安全项必写、驱动必须守契约并带替身、模型 ≤ 4 MiB；
- "做完"的定义：L0–L2 通过、`selftest` 仍然全绿、审查员检查过；
- 审查员要看什么。

`new_kit.py <车> [--new-driver <驱动>]` 生成：
- `robot.yaml` 模板（必填项标 `TODO`）和 `kit.yaml`；
- 需要新驱动时，再生成驱动描述（`implemented: false`）、节点骨架和替身骨架。

## 10. 第二阶段：Go2 套件（AI 生成）

- 由一个新的代理生成，它只拿到：`docs/ROBOT_KIT.md`、本仓库、Go2 资料（epyc `~/Public/go2_project/` 的只读拷贝）。
- 要交的：
  - 定稿 `robots/go2_mid360/`，包括第一期留下的 `astar_planner.replan_period_s: 1.0`；
  - 实现 `go2_twist` 驱动和它的替身；
  - 模型：官方 DAE（BSD-3）转成 GLB 或 STL；
  - `kit.yaml`。
- L2 仿真用现有场地 `garage_20261121`：`sim2d` 只要栅格地图。
- 验收：
  - L0–L2 通过；
  - `selftest` 仍全绿；
  - 另一个审查代理审过；
  - 记录人工改动的处数和原因，作为改进 `ROBOT_KIT.md` 的依据。
- Go2 的 L4 要等 Go2 到手，并且开机脚本通用化以后再做。

## 11. 设计里替用户做的决定（审稿后补充）

| 决定 | 理由 |
|---|---|
| 低电只在 C10（拒绝武装）测，C7 只测契约第 3 条列的三种事件 | Tracer 武装中不因低电撤防，契约也没要求；不改 Tracer 行为 |
| 驱动描述为每个硬件事件声明应报的理由，C7 核对理由 | 安全门按 `chassis:<reason>` 取消目标，理由要可靠 |
| SKIP 不算通过；替身至少能模拟 `base_silent`，遥控接管和故障也要能模拟，除非有经人批准的例外；AI 不能批准例外 | 防止"什么都不声明就过关"，也就是 AI 给自己打分 |
| S3 只用现有 Studio 工具做间接检查，轮廓改为 L0 静态比较 | 不改 Studio；运行时核对属于以后的通用层 |
| L3 可选，不是 L4 的前提，第一期不做 | Tracer 的回放已有；Go2 没有录包 |
| L4 只设目标距离上限，用档案限速 | 不为测试重新生成、重启车上的数据流 |
| 第一期不编译，用车上那份 `build/`；不在车上部署这个分支 | 第一期没有 C++ 改动；车上的部署按以前的步骤另外征求同意 |

## 12. 留给实现者决定的

- 具体的时间余量（建议每条用"契约值 + 2 个 tick + 100 ms"）。
- 替身的帧格式细节（照 ugv_sdk）。
- `tools/conformance/` 里的文件划分；报告的字段名。
- 测试驱动节点每个场景的具体时序。

## 13. 风险

| 风险 | 应对 |
|---|---|
| ugv_sdk 的 `Connect` 在 `vcan0` 上不工作，或要等协议版本回应 | 第一步先做一个小试验：用 `vcan0` 加最简单的假底盘启动 `tracer_dora_node`，看它能不能收到状态、能不能武装 |
| 测试和车上的 dora-nav 抢 CPU，时间检查变得不稳 | 余量按 tick 计；`state` 频率按窗口统计；连跑 3 次都通过才算 |
| 测试误连真车 | 第 3 节的拒绝规则，`selftest` 里也有一项专门测这条规则 |

## 14. 交付顺序（供计划参考）

1. `render.py`：完整生成支持 `--out`；生成 `sim2d.json`；`CHASSIS_CONTRACT.md` 写明 `cmd_timeout_s ≤ 0.5 s`；驱动描述的 `double:` 和场地的 `test_goals` 进校验。
2. 小试验：`vcan0` 加 `tracer_dora_node`。
3. 测试工具骨架、报告、L0。
4. Tracer 替身和 L1。
5. L2（模板搬进 DORA_NAV）。
6. 自检。
7. L4 实车清单，在 Tracer 上和用户一起跑。
8. `ROBOT_KIT.md` 和 `new_kit.py`。
9. 第二阶段 Go2：第一阶段完成后单独出计划。
