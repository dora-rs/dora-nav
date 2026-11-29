# M3 设计比较：上层应用怎么用 Dora Nav（导航接口）

2026-11-29。接在 M2（`2026-11-29-robot-package-plan.md`）之后。用户要求先比较几种设计，`nav-base-dora-node` 只是其中一种。

## 目标

1. **导航接口**：上层应用（Octos、Studio、巡检之类）通过一个统一的接口使用 Dora Nav：目标、取消、导航状态、位姿。
2. **一个导航 Skill 复用到所有车**：每个厂商底盘包只实现底盘适配器，不各写一套导航 Skill。
3. **运动控制权明确**：厂商直控入口（像 D1 的 Vendor Spec 节点）和 Dora Nav 不能同时给底盘发命令。
4. **能部署**：现在 Octos 桥用 dora 1.0.1，`nav-base-dora-node` 用 0.2.6，Dora Nav 用 1.1.0。一个数据流里的节点必须用同一个版本。

## 现状（调研结果）

| 部分 | 现在怎样 |
|---|---|
| **Dora Nav 内层命令**（`nav_command`） | 回环 UDP `127.0.0.1:9998`，没有认证，命令全集：`arm/disarm`、`estop/release`、`goal(x, y, yaw, id)`、`initialpose`，给车旁的人和工具用。**没有取消命令**，取消只能靠撤防、急停或下一个目标顶掉。**没有状态流**：`live` 工具读 `nav_logger` 的文件 |
| **Dora Nav 内部的目标状态** | 控制器的 `goal_status`：每个目标 id 有 `ACTIVE / SUCCEEDED / ABORTED / CANCELED` 加 reason，和 Nav2 一样。位姿是 `pose_fuser/map_base`，定位可信度是 `loc_trust`，安全门和底盘各有自己的 state |
| **Studio nav-bridge**（Studio 仓库） | Zenoh `dviz/<robot_id>/cmd`：`estop / disarm` 永远收；`goal / initialpose` 要令牌、开关、限速、安全门状态；`arm / release` 拒绝。`nav/status` 带 `goal_id / goal_state / goal_reason`、速度、定位、安全门、底盘、陈旧标记。L2 的 S2 检查覆盖了这条命令通道。它随可视化叠加层启动，可以远程访问 |
| **`nav-base-dora-node`** | SPEC-VENDOR-NODE-V1 vendor node，设计成和 dora-nav 在同一个数据流里按话题接线。现在只接了假的定位和规划，用 dora 0.2.6。问题见下面方案 A |
| **Octos 侧**（`octos-robot-skills`） | 桥是 dora 1.0.1 的节点，带 HTTP `:8769` 和 MCP。每台车是"一个 vendor node + 桥"的小数据流，Skill 只描述怎么启动、检查、调用 |
| **TB3 + Nav2 的现成做法**（`tb3-nav-bridge.yaml`） | vendor node（`ros2_tb3_nav_node`）是 Nav2 action 接口的**客户端**，和桥在自己的小数据流里；Nav2 单独运行 |

## 候选方案

- **A：`nav-base` 和 Dora Nav 同一个数据流**（现在 nav-base 的设计）。生成器把 nav-base 和 Octos 桥拼进车的导航数据流，按话题接线。
- **B：`nav-base` 做客户端，走 Studio 桥的 Zenoh 接口**（`dviz/<robot_id>/cmd` 加 `nav/status`）。Dora Nav 不加新服务。
- **C：Dora Nav 核心提供"导航接口 v1"**：一份契约文档（像底盘契约）、一个服务端、一组一致性检查，传输和 dora 无关。`nav-base`、Studio、命令行工具都是它的客户端。这是 Nav2 action server 的做法，也是 TB3 的接法。
- **D：Dora Nav 直接实现 Octos 的 SPEC / MCP 端点**，不要 nav-base。

## 比较

| 要求 | A 同一数据流 | B 走 Studio 桥 | C 导航接口 v1 | D 直接对 Octos |
|---|---|---|---|---|
| 一个 Skill 复用所有车 | 是，但每台车的数据流都要拼进 nav-base 和桥 | 是 | 是 | 是 |
| dora 版本解耦 | **否**：三方必须同一版本 | 是 | 是 | 走 HTTP / MCP 就是；走 dora 话题就不是 |
| 生命周期解耦（Octos 重启不影响导航，反之亦然） | 否 | 是 | 是 | 视实现 |
| 急停和武装的语义 | **差**：nav-base 的急停只是自己锁存再发零速，不触发 Dora Nav 的急停；`set_velocity` 直接发速度，要么绕过安全门，要么核心加速度合流 | 好：规则在服务端，已实现、已测 | 好：契约规定，服务端实现，L2 检查 | 好，但规则写在只服务 Octos 的端点里 |
| 取消 | 核心要加目标合流和取消 | Dora Nav 核心加取消，**Studio 桥也要加**（和"不改 Studio 仓库"冲突） | Dora Nav 核心加取消，契约规定 | 同 C |
| 核心改动 | **大**：生成器加扩展节点、目标合流、速度合流 | 小（只加取消） | 中：服务端 + 取消 + 契约 + 检查 | 中，而且核心依赖 Octos 的 SPEC |
| 依赖 Studio 仓库 | 否 | **是**，Studio 桥成了导航的必需部件 | 否（Studio 桥以后可以改成它的客户端） | 否 |
| 其他应用（Studio、巡检、命令行）共用 | 否 | 是 | 是 | 否，只有 Octos |
| 一致性检查 | 弱 | 已有 S2 | 强：像底盘 L1 那样逐条检查 | 中 |
| 工作量 | 大 | 小（但卡在 Studio 仓库） | 中 | 中 |

**结论：nav-base 现在的接法（A）不是最好的。** 问题集中在三处：
- 版本必须锁在一起；
- 急停是"假急停"；
- 直接发速度会碰到安全门。

nav-base 这个角色本身有用：它把 Octos 的 SPEC 动词翻译成导航动作，所有车共用一个 Skill。但它应该像 TB3 那样，做 Dora Nav 导航接口的**客户端**。

## 推荐：C，导航接口 v1，分三步

1. **契约**（`docs/NAV_API.md`，v1）。
   - **命令**：
     - `goal(id, x, y, yaw?)`：返回接受或拒绝的理由；
     - `cancel(id?)`：新增；
     - `estop`、`disarm`：永远可用；
     - `arm`、`release`：默认只给车旁的操作员，应用端口拒绝。
   - **状态**：
     - 每个目标 id 的生命周期（`ACTIVE / SUCCEEDED / ABORTED / CANCELED` + reason）；
     - 位姿、定位可信度、安全门和底盘的武装状态；
     - 当前运动控制权在谁手里；
     - 陈旧标记。
   - **时限和错误码**写清楚。
2. **Dora Nav 核心**：
   - 加取消：命令进安全门，再用现有的取消扇出到规划器、控制器、`goal_resume`；
   - 加服务端：在现有 `nav_command` 上加一个"应用"端口，规则在服务端执行；`9998` 仍是车旁操作员用的特权口；
   - 加状态：用请求/应答的方式查询，从数据流里的各个 state 汇总；
   - 加 L2 检查（`N1`…）：急停任何时候都收；应用端口不能 arm；取消在时限内生效；状态和真实状态一致。
3. **客户端**：
   - `nav-base-dora-node` 改成导航接口的客户端（这部分在 dorarobotics 仓库，另做）：
     - `go_to_pose` 返回目标 id，状态跟着目标走；
     - `stop` 对应取消，`robot.estop` 对应真正的急停；
     - `set_velocity` 默认不支持，以后要的话做成"手动模式"，并且要先拿到控制权。
   - Studio 桥以后也可以转发到这里，规则就只有一份。

**传输：先用回环 UDP 的请求/应答**（扩展 `nav_command`）。
- 好处：没有新依赖，和 dora 版本无关；Octos 桥本来就在车上（`127.0.0.1:8769`）。
- 要远程访问时，有两条路：
  - 走 Studio 桥（已经有令牌和规则）；
  - 再加一个 Zenoh 或 HTTP 的外层，它用的是同一份契约。现在的环境里没有 Zenoh 的 Python 包，也没有 HTTP 框架。

**运动控制权**：底盘契约加一条可选规则。厂商直控入口拿着底盘时，适配器拒绝 `arm`（`arm_refused:vendor_control`）；适配器武装时，厂商入口拒绝运动类命令。两者在厂商包里共用一个控制权锁（D1 的 `controller_guard.py` 就是这个角色）。导航接口的状态里报当前持有者。

## 需要用户决定

1. 选哪个方案（推荐 C）。
2. 传输：先回环 UDP（推荐），还是一开始就上 Zenoh 或 HTTP。
3. `nav-base-dora-node` 在 dorarobotics 仓库：由我们改成客户端，还是只交契约，由维护它的人改。

## 决定（用户，2026-11-29）

- **方案 C：导航接口 v1。**
- **传输**：先用回环 UDP，扩展 `nav_command`。
- **`nav-base-dora-node`**：Dora Nav 只提供契约和参考客户端，由维护它的人按契约改成客户端。

## 进度（实现）

| 项 | 状态 |
|---|---|
| 契约 | **完成**：`docs/NAV_API.md`（v1：命令、应答、状态、时限、运动控制权、版本） |
| 取消 | **完成**：`cmd_gate` 新增 `cancel_request` 输入。武装时用户取消只发一次，原因是 `user`，不撤防；同一个周期里撤防或急停优先。加了 3 项 gtest |
| 服务端 | **完成**：`nav_command` 新增状态缓存（目标、位姿、定位、安全门、底盘）、`cancel` / `status` 命令、应用端口 9999（服务端执行规则）。v1 应答保留旧的 `ok` / `outputs`，Studio 桥和 `tracer_ctl` 照用。单元测试 19 项 |
| 接线 | **完成**：模板里 `navcmd` 加上状态输入、`cancel_request` 输出和 `NAV_ROBOT_ID`，`cmd_gate` 接 `cancel_request`，定位流程只有位姿和定位。Tracer golden 用明确列出的 `NAV_API_ADDED` 差异核对，部署在 Orin 上的 `tracer_nav.yml` 不动 |
| L2 检查 | **完成**：N1 共 8 项（状态、应用端口拒绝 `arm` 和 `release`、拒绝目标的理由、取消、重复取消报 `not_active`、目标结束出现在状态里、应用端口急停），假栈单元测试和真节点都跑过 |
| 客户端 | **完成**：`tools/nav_api/nav_client.py`（只用标准库，带命令行）；`tools/tracer_ctl.py` 加了 `cancel` 和 `status` |
| 文档 | **完成**：`docs/INTEGRATION.md` 第 10 节；`docs/CHASSIS_CONTRACT.md`"运动控制权"一节（还没有自动检查）；`docs/ROBOT_KIT.md` 的 L2 期望结果加上 N1；一致性工具 README |

**回归**：

| 项 | 结果 |
|---|---|
| pytest | 1302 通过 |
| Hunter 包测试 | 10 通过 |
| 开机脚本测试 | 85 通过 |
| ctest | 466 通过（多了 `cmd_gate` 的 3 项） |
| Tracer L2 | 58 PASS，golden 通过 |
| Hunter L2（树内） | 60 PASS |
| ref_ackermann L2 | 60 PASS |
| Hunter 包 L2（工作区） | 60 PASS |

真节点上（ref_ackermann）：取消 0.30 s 后状态变成 `CANCELED (user)`，安全门仍武装；应用端口急停 0.20 s 后状态里 `gate.estop` 为真。

**还没做：**
- `nav-base-dora-node` 改成客户端（交给维护它的人）；
- 实车演示：在 Hunter 上用应用端口发目标再取消，要用户 go；
- 远程传输（Zenoh 或 HTTP 外层）；
- C10 的 `vendor_control`。

## 实车演示（2026-11-29，Hunter，用户 go）

**组合**：主检出 `e149890` 加 `agilex-hunter-dora-node` 包，工作区 `ws/hunter`。车在标记点上，遥控器在指令模式。

1. **应用端口发初始位姿**：定位可信，位姿 (-0.086, 0.205)。
2. **只读预检、操作员端口 arm**：都 PASS，0.09 s 内确认武装。
3. **应用端口发目标 B** (2.39, 0.83, 2.9°)：状态 `ACTIVE`，车起步，位姿从 (-0.07, 0.16) 到 (0.27, 0.14)。
4. **约 2 s 后应用端口取消**：**0.30 s 后状态变成 `CANCELED (user)`，安全门仍武装**。
   - 安全门最后一个非零指令（0.30 m/s）正好在取消时刻，下一个周期（50 ms）起全是零速；
   - 车又滑了约 13 cm 才停，这是台架上测过的 Hunter 刹停时间（零速后 0.25–0.4 s）；
   - 底盘一直 `armed`，到撤防才停止。
5. **应用端口撤防**：安全门和底盘都撤防（`disarm`），然后停掉数据流。

整个过程只有 arm 走的是操作员端口，其余都走应用端口；应用端口不能 arm。

## 远程传输（2026-11-29）

**用户的决定**：用 Zenoh（不是推荐的 HTTP）；发目标、取消、初始位姿、查状态都要令牌，急停和撤防不要令牌，`arm` / `release` 不开放。

**做法**：
- **网关节点** `modules/interface/nav_api_zenoh/`：
  - 档案写了 `nav_api.zenoh` 才加进导航数据流；
  - 提供 queryable `navapi/<robot_id>/v1/cmd`，负责令牌（常数时间比较，令牌文件要 600 权限）、goal 和 initialpose 的限速，并在网关就拒绝 `arm` / `release`；
  - 其余请求转发到 `nav_command` 的应用端口，规则仍然只在 `nav_command` 执行一处。
- **状态不主动发布**：Zenoh 的订阅没法逐个检查令牌，所以状态只能通过带令牌的查询取。
- **Zenoh 版本**：eclipse-zenoh 1.10.2，和 Studio 桥相同。这台 Xavier 的容器里 venv 归 root，所以装在 `deps/python`，由 `scripts/env.sh` 加进 `PYTHONPATH`。
- **远程参考客户端**：`tools/nav_api/nav_zenoh_client.py`。
- **L2 的 N2**（6 项）：仿真数据流带上网关（`tcp/127.0.0.1:17460`，令牌在工作目录，跑完删掉）。

**测试**：
- 网关单元测试 12 项，渲染测试 8 项，假栈测试 5 项；
- 真节点（ref_ackermann L2）：N2 6 项全过，网关日志里没有令牌。

**还没做**：
- 实车上从另一台机器访问。要在车的局域网地址上开一个监听端口，算网络暴露，要用户同意；客户端那台机器也要装 eclipse-zenoh。
- 推送状态（Zenoh ACL 加 TLS）。
