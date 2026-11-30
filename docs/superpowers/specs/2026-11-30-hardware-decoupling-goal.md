# Dora Nav 与硬件解耦：总目标、目标架构和验收（总纲）

日期：2026-11-30。状态：**草稿，待用户审**。

这份是重构的总纲：定义最终要达到什么、分哪几层、怎么验收、现在到哪了、还剩什么。各阶段的设计和计划（见第 7 节）都指回这里，每做完一个阶段更新第 6 节的进度表。

## 1. 目标

**原始目标（2026-11-24，`specs/2026-11-24-robot-profile-design.md`）：** Dora Nav 和 Studio 要像 ROS 2 Nav2 那样按机器人配置，同一套代码适配不同硬件。换一台车时只需要：
1. 写一份这台车的档案；
2. 必要时加一个底盘驱动节点，或者一个传感器驱动节点。

共用的导航模块、启动脚本和 Studio 都不改。

**2026-11-28 用户再次明确（路线图计划 4 改向）：** 两台真车（Orin + Tracer Mini，Xavier + Hunter SE）是用来**验证解耦的结果**的，不是目的本身。衡量标准是"接入一台新车，核心不改"。

**本总纲把它细化成：** 核心、传感器驱动、车型包、上层应用、可视化五层分开；层与层之间只通过有版本的接口交互；车型的东西全部在核心仓库之外；用两台不同类别的真车各自从"只读核心 + 自己的车型包"跑到 L4 来证明。

**不在范围：** 全向底盘、多车同时调度、ROS 兼容层。

## 2. 目标架构

```
  上层应用         nav-base-dora-node → octos-dora-bridge → octos      （各自的 dora 版本）
      │  导航接口 v1（NAV_API.md：UDP 9999 本机 / Zenoh 远程）
  ┌───┴──────────────────────────────────────────────────────────┐
  │ 核心 Dora Nav：定位、里程计、规划、控制、安全门、导航命令、    │──── dviz 协议 ──── Studio（可视化、运维）
  │ 仿真、建图，以及工具（render、conformance、map、nav_ctl）     │
  └───┬───────────────────────────────┬──────────────────────────┘
      │ 驱动描述 + 传感器输出格式      │ 底盘接口约定 v1（CHASSIS_CONTRACT.md）+ 机器人档案
  传感器驱动（可选）                车型包（仓库外，每台车一个）
  livox / rslidar / wit_imu ...     底盘适配器、替身、档案、场地、驱动描述
```

| 层 | 内容 | 放在哪 | 依赖 |
|---|---|---|---|
| **核心** | `modules/` 里的定位、里程计、规划、控制（RPP）、安全门（cmd_gate）、接口（nav_command、goal_resume、nav_api_zenoh）、仿真（sim2d）、建图；`tools/` 的生成器、一致性测试、地图工具；参考车（`ref_ackermann` 等只用于测试的车） | DORA_NAV 仓库 | 不依赖任何具体车型或厂商 SDK |
| **传感器驱动** | 雷达、IMU 驱动节点和它们的驱动描述（`robots/_drivers/<传感器>.yaml`） | 先在 DORA_NAV 里单独成层（可选构建），以后可拆仓库 | 厂商 SDK；只向核心交约定格式的数据 |
| **车型包** | 底盘适配器（守底盘接口约定）、替身、机器人档案、场地、底盘驱动描述 | 每台车一个仓库（参考：`agilex-hunter-dora-node`） | 声明它需要的核心接口版本 |
| **上层应用** | 通过导航接口发目标、取消、急停、查状态 | 各自仓库（`nav-base-dora-node`） | 只依赖导航接口 v1 |
| **可视化** | Studio 的 dviz 面板和 nav 桥 | dorobot-studio 仓库 | 只依赖 dviz 协议和生成的 `bridge.json` |

**层间接口（都要有版本）：**

| 接口 | 文档 | 现在的版本 |
|---|---|---|
| 机器人档案格式 | `docs/ROBOT_PROFILE.md` | **没有版本号** |
| 驱动描述格式 | `docs/ROBOT_PROFILE.md` "驱动描述" | **没有版本号**（只有底盘驱动带 `chassis_contract_version`） |
| 底盘接口约定 | `docs/CHASSIS_CONTRACT.md` | v1 |
| 传感器输出格式 | `point_format`（MID360、XYZITRR、XYZI）、IMU JSON | 隐含，没有版本 |
| 导航接口 | `docs/NAV_API.md` | v1 |
| dviz 协议 | Studio `crates/dviz-protocol` | 隐含 |
| 车型包清单 | `dora_nav_package.yaml` | 写死一个核心提交，没有"最低版本" |

## 3. 验收标准

| # | 标准 | 怎么验证 |
|---|---|---|
| **G1** | 接入新车只加车型包（加可选的传感器驱动），核心零改动 | 只读的核心检出 + 车型包：生成、L0–L2 通过，`find -newer` 证明核心没被写 |
| **G2** | 两类真车各自从"只读核心 + 自己的包"通过 L4 | Tracer（差速、Livox、Orin）和 Hunter（阿克曼、Helios + WIT、Xavier），`live report` 判定 L4、`claims: 4` |
| **G3** | 核心仓库里没有具体车型 | `modules/chassis/`、`robots/` 只剩参考车和仿真车；静态检查：核心代码里搜不到车型名、厂商 SDK |
| **G4** | 层间接口都有版本和兼容规则 | 第 2 节表里每个接口有版本号；车型包声明需要的最低版本；版本不合时生成器给出明确的报错，而不是"unknown field" |
| **G5** | 核心不带任何厂商 SDK 也能构建、测试 | 关掉所有可选驱动构建，ctest、pytest、L2（仿真）照过 |
| **G6** | 上层应用和 Studio 只走接口 | nav-base 只用导航接口；Studio 没有车型写死的默认值（`robot_id`、外廓、模型、控制模式码表） |
| **G7** | 每类运动学有参考车、场景测试和一台真车 | 差速：Tracer；阿克曼：`ref_ackermann` + Hunter，场景测试（掉头、贴墙、近目标）多种子通过；新加同类车不需要改核心算法 |
| **G8** | 第三台车验证 | 一台没参与开发的车（或第三方）只读 `docs/INTEGRATION.md` 接入，记录改了核心几处（目标 0） |

## 4. 现状（2026-11-30）

**已经做到的：**
- **档案化（2026-11-24 起）：** 车的参数都来自 `robot.yaml`，`render.py` 生成所有节点配置和数据流；Tracer 档案化后行为不变（golden）。
- **套件和一致性测试（2026-11-25 起）：** L0 静态、L1 底盘（替身 + vcan0）、L2 仿真、L4 实车；selftest 25 个故意违约的坏底盘全部被抓到。
- **边界清点和修复（计划 4，2026-11-28/29）：** 清点出的核心写死项 B1–B4、W1–W12、2.3 全部改完（`plans/2026-11-28-hunter-se-p4-boundary.md` 第 3 节），Tracer、go2、ref_ackermann 生成结果逐字节不变。
- **底盘接口约定 v1**（含 L1 检查）；第三台演示车（C++ 节点）零核心改动接入。
- **车型包（M2，2026-11-29）：** `--package/--workspace`；只读核心 `aefa432` + Hunter 包验收：L0–L2 52 PASS，实车 A′ 到达，核心没被写。
- **导航接口 v1（M3）：** 本机 UDP + Zenoh 远程；nav-base 0.2 已合并，octos bridge 跟上。
- **Studio：** 两台车分别接都能用；遥控接管用和车型无关的 `rc`。
- **阿克曼类能力（2026-11-29/30）：** 换向点重规划、起点脱困、近目标瞄准点外延、自过滤、可标定的逼真仿真和场景测试；Hunter 实车 D → C → B 连续两轮全部到达（`plans/2026-11-30-hunter-se-l4-report.md`）。

**按验收标准看：**

| # | 状态 | 说明 |
|---|---|---|
| G1 | **部分** | 接入结构上成立（演示车、Hunter 包）。但 Hunter 上实车后核心改了 4 处（控制器、规划器、扫描自过滤、仿真），都是阿克曼类的通用能力，只对阿克曼车打开 |
| G2 | **部分** | Hunter：用的是树内 `hunter_se`，L4 还差急停 / 解除急停；包本身只在旧核心上跑过 A′。Tracer：完整 L4 是 11-25 用树内档案做的，还不是包 |
| G3 | **未做** | `modules/chassis/` 有 tracer、hunter、ranger、mickrobot、go2 的驱动；`robots/` 有 `tracer_mini`、`hunter_se`、`go2_mid360`、`sensor_rig_helios_wit`；Hunter 在树内和包里各一份 |
| G4 | **部分** | 只有底盘约定和导航接口有版本。档案没有版本：Hunter 包加了 `self_filter_margin` 后，旧核心 `aefa432` 直接报 unknown field，包只能锁死一个核心提交 |
| G5 | **未做** | 一套 CMake，底盘驱动按目录自动发现（`CHASSIS_EXCLUDE` 只能排除），传感器驱动不能整体关掉 |
| G6 | **部分** | nav-base 只走接口（完成）；Studio nav 桥默认 `robot_id`、外廓、模型还是 Tracer 的；C10 `vendor_control` 没定 |
| G7 | **部分** | 差速：Tracer 真车完整 L4（2026-11-25，含急停和解除，树内档案，`claims: 4`）；阿克曼：场景测试和 Hunter 实车都有了，但下一台阿克曼车零改动还没验证 |
| G8 | **未做** | — |

## 5. 剩余工作和顺序

| 顺序 | 工作包 | 内容 | 对应标准 | 要用户定 / go 的地方 |
|---|---|---|---|---|
| 1 | **R1 接口版本化** | 档案、驱动描述、传感器输出格式加版本号；车型包清单写"需要的核心接口最低版本"代替写死提交；生成器按版本检查、给明确报错；写兼容规则（加可选字段 = 小版本，改含义 = 大版本） | G4 | 版本号方案 |
| 2 | **R2 车型移出核心** | Tracer 做成包（像 Hunter 包）；Hunter 树内的驱动和档案删掉，只留包；ranger、mickrobot、go2 移走或归档；核心只留参考车（`ref_ackermann`、差速参考车）和仿真；树内的车型场地跟着走 | G2、G3 | Hunter 树内文件的去留；Tracer 包的仓库名和位置；Orin 上的 Tracer 部署怎么切换（要在 Orin 上做） |
| 3 | **R3 核心分层构建** | CMake 分 core / drivers / chassis；关掉所有可选驱动时核心照样构建、测试；静态检查核心里没有车型名和厂商 SDK | G3、G5 | 传感器驱动是否拆成单独仓库（可以以后再定） |
| 4 | **R4 包的工具链** | C++ 车型包的构建模板、`new_kit --package`、从工作区开机自启、`INSTALL_*.md` 的 dora 版本 | G1、G8 | — |
| 5 | **R5 Studio 去车型默认值** | nav 桥默认值改为必须从 `bridge.json` 来；C10 `vendor_control` | G6 | Studio 改动在 Orin 的仓库里，推送要用户说 |
| 6 | **R6 验收** | 只读核心（新的发布点）+ Tracer 包 + Hunter 包：各自生成、L0–L2，再各上实车 L4（Hunter 补急停 / 解除急停） | G1、G2、G7 | 实车每一步用户 go；Tracer 实车在 Orin 那边 |
| 7 | **R7 第三台车** | 选一台车（或第三方）只读 `docs/INTEGRATION.md` 接入，记录核心改动 | G8 | 选哪台车 |

每个工作包开始前单独写计划（`plans/`），做完更新第 6 节。

## 6. 进度

| 工作包 | 状态 | 计划 / 记录 |
|---|---|---|
| 档案化 | 完成（2026-11-24/25） | `specs/2026-11-24-robot-profile-design.md`、`plans/2026-11-24-robot-profile*.md` |
| 套件和一致性测试 | 完成（2026-11-25） | `specs/2026-11-25-robot-kit-conformance-design.md` |
| 阿克曼类（Hunter 计划 1–3） | 完成 | `specs/2026-11-26-hunter-se-ackermann-design.md`、`plans/2026-11-26-hunter-se-roadmap.md` |
| 边界清点和修复（计划 4） | 完成 | `plans/2026-11-28-hunter-se-p4-boundary.md`、`plans/2026-11-29-p4-wrapup.md` |
| 车型包（M2） | 大部分完成（C++ 模板、`new_kit --package`、工作区自启未做） | `plans/2026-11-29-robot-package-plan.md` |
| 导航接口（M3） | 完成（C10 未定） | `plans/2026-11-29-m3-nav-api-design.md` |
| 阿克曼实车能力（计划 5） | 完成到实车 D → C → B ×2；L4 差急停 / 解除急停（暂停） | `plans/2026-11-29-uturn.md`、`plans/2026-11-30-hunter-se-l4-report.md` |
| R1 接口版本化 | 未开始 | — |
| R2 车型移出核心 | 未开始 | — |
| R3 核心分层构建 | 未开始 | — |
| R4 包的工具链 | 部分（见 M2） | — |
| R5 Studio 去车型默认值 | 部分（W1、W11 已做） | — |
| R6 验收 | 未开始 | — |
| R7 第三台车 | 未开始 | — |

## 7. 规则（沿用）

- Tracer 的行为不变：golden、Tracer L2、selftest 照过；Orin 上已部署的检出不受影响，切换要用户安排。
- 先仿真和 vcan0，再实车；实车每一步用户 go。
- 不引入 ROS。
- DORA_NAV 只推私有库，只在用户说的时候推。

## 8. 相关文档

- 原始设计：`specs/2026-11-24-robot-profile-design.md`、`specs/2026-11-25-robot-kit-conformance-design.md`
- 给接入者看的：`docs/INTEGRATION.md`（总入口）、`docs/ROBOT_PROFILE.md`、`docs/CHASSIS_CONTRACT.md`、`docs/ROBOT_KIT.md`、`docs/NAV_API.md`
- Hunter：`specs/2026-11-26-hunter-se-ackermann-design.md`、`plans/2026-11-26-hunter-se-roadmap.md`、`plans/2026-11-26-hunter-se-progress.md`
- 计划 4 和之后：`plans/2026-11-28-hunter-se-p4-boundary.md`、`plans/2026-11-29-p4-wrapup.md`、`plans/2026-11-29-robot-package-plan.md`、`plans/2026-11-29-m3-nav-api-design.md`、`plans/2026-11-29-uturn.md`、`plans/2026-11-30-hunter-se-l4-report.md`
