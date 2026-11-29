# 第三方底盘接入 v1 实施计划（草案）

**目标**　让第一次使用 Dora Nav 的集成者，用自己的差速或阿克曼底盘完成档案配置、驱动验证、仿真导航和受监督的实车验收。验收分支中，第三台车的接入提交只包含该车的档案、适配器、测试替身和场地资料。

**范围**　沿用现有 lio3d 定位栈及其支持的 3D 雷达和 IMU。机器人已有兼容驱动时直接复用，已有厂商 SDK 时，集成者可以借助 AI 编写 Dora 底盘适配器。只有总线协议时，按同一底盘契约编写适配器。全向、2D 定位、额外定位后端和 Studio 界面改动另列需求。

**依据**　[边界清点](2026-11-28-hunter-se-p4-boundary.md)、[底盘契约](../../CHASSIS_CONTRACT.md)、[机器人档案](../../ROBOT_PROFILE.md)、[Robot Kit](../../ROBOT_KIT.md)。

## 接口和责任

`规划与控制 → cmd_gate → 底盘适配器 → 供应商 SDK / 硬件`

- 保持已有 `cmd_vel`、`arm`、`estop` 输入和 `state`、可选 `odom` 输出。速度使用机体系 m/s 和 rad/s。阿克曼适配器负责把速度和角速度换算成硬件转向量，并执行转角和倒车限制。
- 在现有驱动描述中声明契约版本，建议字段 `chassis_contract_version: 1`，仅用于底盘驱动。迁移期将缺省值解释为 v1，未知版本在 L0 报错。运动学和限值继续从机器人档案读取，里程计能力从已声明的输出读取。
- 驱动在启动和重启后撤防。撤防、急停、掉线及遥控接管的检查遵循现有契约。急停解除后需要显式重新武装。命令超时按 `min(cmd_timeout_s, 0.5 s)` 在硬件输出侧检查。故障、遥控接管和底盘反馈丢失的发现及撤防上限沿用现有 1.0 s。
- Octos 的能力声明、生命周期和只读就绪检查可作为上层设计参考。上层导航请求的应答、底盘命令和实车停止各有独立证据。适配器可以继续使用 C++、Python、SocketCAN 或 DDS。

## 实施顺序

### 1. 固化接口和兼容范围

- [x] 对照 `docs/CHASSIS_CONTRACT.md`、`docs/ROBOT_PROFILE.md` 和 `tools/conformance/conflib/static_checks.py`，列出输入、输出、单位、必填状态、时限、能力来源及对应检查。给驱动作者一份可逐条对照的表。（2026-11-28：`CHASSIS_CONTRACT.md` 末尾"对照表（v1）"，21 项；没有自动检查的 4 项：崩溃重启后撤防、坏的急停消息、链路补发、`odom` 格式，交给第 2 步）
- [x] 在档案加载与 L0 中验证契约版本。覆盖旧档案兼容、显式 v1、未知版本、缺少 `state` 输出，以及带或不带可选 `odom`。确认现有 Tracer golden 结果保持一致。（2026-11-28：`chassis_contract_version`，`render_dataflow.chassis_contract_version`；L0 新检查 `static.chassis_contract`；四个底盘驱动和 `new_kit` 模板都写 1；`tools/profile/tests/test_chassis_contract.py` 13 项 + `test_static.py` 5 项）
- [x] 依据边界报告核查接入前置条件。W8 对应脚手架选型，W10 对应 C++ 构建接入，W2 对应 L4 的档案和日志归属。B3/W12 作为选择新雷达时的依赖，使用已支持的传感器组合时记录可复用的驱动。（2026-11-28：W8、W10、W2 已改；B3/W12 记录在边界报告第 3 节，已支持的组合是 `livox_mid360`（MID360，自带 IMU）和 `rslidar_helios16p`（XYZITRR）+ `wit_hwt9073`）

### 2. 用现有 L1 验证可观察行为

- [x] 对照 `tools/conformance/conflib/chassis_checks.py`、`chassis_suite.py` 和现有 selftest，将已有用例映射到接口表。仅补实际存在的覆盖缺口。（2026-11-28：映射写在 `CHASSIS_CONTRACT.md` 对照表的"检查"列。原来没有自动检查的 4 项补了 3 项：第 8 项崩溃重启 → `C1.restart_disarmed`（L1 第 3 轮），第 14 项坏的急停消息 → `C6.estop_malformed_empty`、`_not_json`、`_no_key`、`_not_bool`，第 19 项 `odom` → `C2.odom_format`（只在驱动输出 `odom` 时）。第 18 项链路补发在 vcan 上做不到：断开链路要 root，积压帧是内核和适配器的行为，仍靠审查和 L4）
- [x] 核对启动与重启撤防、只读预检、畸形急停、急停解除后的重新武装、过期命令、底盘失联、遥控接管和源节点退出。验证适配器状态以及替身观察到的硬件命令。阿克曼另外覆盖正反向限速、转角限幅、禁止原地转。（2026-11-28：启动撤防 `C1.boot_disarmed`、重启撤防 `C1.restart_disarmed`、畸形急停 `C6.estop_malformed_*`、急停解除后重新武装 `C6.rearm` / `C11.after_estop`、过期命令 `C4.timeout_zero`、底盘失联 `C7.base_silent`、遥控接管 `C7.rc_override`、源节点退出 `C8.upstream_lost`；阿克曼 `C3.cmd_capped_neg`（倒车上限）、`C3.steer_capped`、`C3.no_turn_in_place`。只读预检是 L4 `live preflight`，不在 L1。每条都同时看 `state` 和替身收到的指令。顺带修了两处：参考驱动 `minimal_tracer_driver` 原来丢掉坏的急停消息（违反契约），现在按急停处理并输出 `odom`；`hunter_v2`、`ref_ackermann` 的驱动描述补上 `restart_policy`）
- [x] 每个新增判据至少由一个故障替身验证会失败。分别运行 Tracer、Hunter L1 与 selftest，报告包含驱动、档案、源码版本及失败检查编号。替身证据用于确认发出的指令，实车停止由 L4 核验。（2026-11-28：故障驱动 `B16` 重启后恢复武装 → C1，`B17` 忽略坏的急停消息 → C6，`B18` `odom` 用栈自己的坐标系 → C2；selftest 24/24。真 Tracer 节点（C++）、`hunter_v2`（Python）、`ref_ackermann` 的新检查全部 PASS（Tracer 重启后 1.05 s 回来，撤防）。报告 `<work>/report.json`：档案 `meta.robot`、源码版本 `meta.provenance.git_head`、驱动在 L0 `static.chassis_contract`、每条检查有编号。同一轮 Hunter L2 的仿真目标 D 有一次 ABORTED（`no_progress`，规划路径和以往不同），与本步无关，归计划 5）

### 3. 跑通第三方接入流程

- [x] 更新 `tools/conformance/new_kit.py` 和 `docs/ROBOT_KIT.md`。提供复用驱动和新增驱动两条入口，说明差速/阿克曼及传感器组合的选择。核对脚手架生成的文件、命令和 TODO 提示。（2026-11-29：`--driver <已有驱动>` 复用：只写档案和套件，运动学按驱动的配置推出，和 `--kinematics` 对不上就拒绝，`chassis.params` 按 `required_params` 列键；`--new-driver <名字>` 新增；`--imu`；生成后打印下一步。说明在 `docs/INTEGRATION.md` 第 4 节和 `docs/ROBOT_KIT.md` 第 1 步，测试在 `test_new_kit.py`）
- [x] 从干净检出按文档完成档案渲染、L0、L1、L2 和只读实车预检。明确工作目录、依赖、报告位置和启动实例与 `robot_id` 的对应关系。准备一个能直接照着跑的已有车型示例。（2026-11-29：指南 `docs/INTEGRATION.md`（`README.md` 指向它），写了名字的对应关系、依赖、构建、报告位置，例子是 `ref_ackermann` + `sim_box_3p2x4p6`，地图已放进仓库。从干净克隆 c6fb2eb 照指南走，不设 `DORA_NAV`：构建 11 分钟，ctest 463/463；ref_ackermann L2 52 PASS；Tracer L2 50 PASS（golden 106）；Hunter L2 除仿真目标 D 外全过（计划 5 的已知问题，第 2 步之前就有，A/B 3 次失败 1 次）；selftest 24/24。走查中补的通用能力：工具默认用当前检出的 `build/`，场地地图可以写相对场地目录的路径。只读实车预检（2026-11-29，用户 go）：在干净克隆里渲染 `hunter_se` + `area_3p2x4p6_20261127`，用 `dora start` 起 `hunter-nav`；雷达上电后约 40 s 才出点云；全局重定位被拒（以前也是这样），在标记点发了一次初始位姿后可信。`run.py live preflight --robot hunter_se`（不设 `NAV_LOG_DIR`，自己找到 `~/nvme/hunter_nav/dora_logs`）：`L4.trust`、`L4.refine`、`L4.chassis` 全 PASS。全程未武装，驱动退出时 0 个停车帧，CAN 上什么都没发）
- [x] 验证新底盘适配器的构建与启动只依赖自己的文件和公开入口。若需要编辑核心文件，记录具体阻塞，先单独修复通用能力，再从新的基线重做接入验证。（2026-11-29：在干净克隆里用 `new_kit --new-driver` 接了一台虚构的 `demo_cpp`，配一个最小的 C++ 底盘节点。结果：顶层 CMake 自动发现并编译；`render.py` 生成数据流；L0 全过；`dora start` 能起来，`state` 送到 `nav_logger`（目录 `demo_cpp_nav`）；`dora stop` 正常退出。`git status` 只有这台车自己的 8 个新文件，已跟踪文件 0 改动，没有遇到要改核心的阻塞。实验文件存档在 Xavier 的 `work/clean_demo_files/`）

### 4. 用厂商 SDK 和 AI 完成适配

- [ ] 收集厂商 SDK 版本、安装说明、官方示例和接口文档。把每条底盘契约映射到 SDK 调用或反馈字段，逐项记录单位、坐标、停车方式、控制权和反馈时效。对 SDK 未说明的行为保留待确认项，向厂商核实或安排台架验证。
- [ ] 把映射表、底盘契约、厂商示例和 Robot Kit 脚手架交给 AI。让 AI 起草适配器、驱动描述、机器人档案和 SDK 测试替身。测试替身记录适配器实际调用的 SDK 方法及参数，使同一套 L1 能核对运动、停车和撤防行为。
- [ ] 由集成者审查生成的代码和证据。核对单位换算、限速、急停、SDK 断连及重连行为。优先用替身验证，再按厂商说明做台架验证，确认硬件反馈与真实停车行为后进入受监督的 L4。SDK 缺少可验证的关键行为时，把该项记为未通过并补齐证据。

### 5. 第三台车验收

- [ ] 选择已有 lio3d 传感器驱动支持、且有厂商 SDK、需要一个新底盘适配器的车型。由未参与 Tracer/Hunter 实现的集成者按文档借助 AI 接入。将 SDK 版本和契约映射表一并纳入验收证据。记录基线提交、接入分支 diff、所有手工绕行和 L0–L2 报告。
- [ ] 在现场操作员逐步授权下完成 L4：只读预检、显式武装、短距离目标、撤防，以及现有 L4 停车检查。把报告关联到同一 `robot_id`、现场和源码版本。
- [ ] 验收同时要求第三台车的接入分支无核心修改、L0–L2 必需检查通过、L4 报告齐全，并保留 Tracer golden、Tracer/Hunter L2 与 selftest 的回归报告。人工例外单列，说明涉及哪项能力。

## 运行入口

在仓库根目录，按环境准备 Dora、构建产物和 L1 使用的 `vcan0`：

```bash
python3 tools/conformance/run.py check --robot <robot> --site <site> --level 2
python3 tools/conformance/run.py selftest --site <site>
python3 tools/conformance/run.py live preflight --help
```

L2 包含 L0 和 L1。L4 按 [一致性工具说明](../../../tools/conformance/README.md) 使用对应子命令，先从只读预检开始。

## 评审重点

- 第三台车、场地和日志能否完全脱离 Tracer 默认值。
- SDK 返回成功但底盘仍收到旧命令时，L1 能否判失败。
- 急停解除、节点重启和遥控归还控制权后，底盘是否保持撤防。
- 新 C++ 驱动能否通过公开入口构建，差速与阿克曼脚手架是否都能通过 L0。
- 现有 `apps/common` 部署解耦单独验证。其变更属于本计划的接入基线，不纳入第三台车的适配提交。
