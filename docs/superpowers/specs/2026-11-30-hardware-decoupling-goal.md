# Dora Nav 与硬件解耦：总目标、目标架构和验收（总纲）

日期：2026-11-30。状态：**用户已同意（第 3 版）**。第 2 版按 Codex 审查改了 R 的顺序、版本的两种用途、干净构建、算法可插拔；第 3 版加了目标目录布局（第 9 节）、车型包仓库、Tracer 包的现状。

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
| 车型包清单 | `dora_nav_package.yaml` | 写死一个核心提交，没有兼容范围 |

**版本的两种用途要分开（Codex 审查，2026-11-30）：**
- **兼容范围：** 车型包对每个接口声明它能用的范围（例如档案格式 `>=1.2,<2`）。生成器在解析字段之前先比版本，不合就报"这个包要档案格式 1.2–1.x，核心只有 1.1"，而不是 `unknown field`。
- **验收记录：** 报告和包清单另记"实际验收过的核心提交和包提交"（现在的 `commit:` 字段改名保留），保证可复现。

**每个接口由谁负责版本：** 档案格式、驱动描述、传感器输出格式、车型包清单、底盘约定、导航接口归 DORA_NAV；dviz 协议归 dorobot-studio（nav 桥和面板两边同时认）。

## 3. 验收标准

| # | 标准 | 怎么验证 |
|---|---|---|
| **G1** | 接入新车只加车型包（加可选的传感器驱动），核心零改动 | 只读的核心检出 + 车型包：生成、L0–L2 通过，`find -newer` 证明核心没被写 |
| **G2** | 两类真车各自从"只读核心 + 自己的包"通过 L4 | Tracer（差速、Livox、Orin）和 Hunter（阿克曼、Helios + WIT、Xavier），`live report` 判定 L4、`claims: 4` |
| **G3** | 核心仓库里没有具体车型 | `modules/chassis/`、`robots/` 只剩参考车和仿真车；检查**核心构建目标的源码和依赖边界**：核心目标的源码里没有车型名，链接里没有厂商 SDK。文档、迁移说明和测试记录可以保留车型名 |
| **G4** | 层间接口都有版本和兼容规则 | 第 2 节表里每个接口有版本号和负责的一方；车型包声明兼容范围，报告记实际验收的提交；回归用例：Hunter 包（带 `self_filter_margin`）对旧核心，要在解析字段之前得到明确的版本错误 |
| **G5** | 核心不带任何厂商 SDK 也能构建、测试 | 一次**干净构建**：没有安装厂商 SDK、不复用构建缓存的环境里，`BUILD_DRIVER=OFF`、`BUILD_CHASSIS=OFF`，核心照样构建，ctest、pytest 过，参考车（`ref_ackermann`）L2 过 |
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
| G2 | **达到**（2026-12-01，R4） | Hunter：只读核心 `52fc39e` + 包从工作区实车 L4（Xavier）。Tracer：只读核心 `90c80de` + 包 `tracer-mini-dora-node` `901c79c` 从工作区实车 L4（Orin，72 PASS，0 FAIL / SKIP），由 Orin 的 `dora-nav` 单元从工作区起；Orin 的部署已切到包 |
| G3 | **部分**（R6 后：边界检查完成，树内车型没移走） | 边界检查（R6，2026-12-01）：`tools/conformance/core_boundary.py` + pytest——核心目标的链接、实际包含的头文件、`ldd` 里没有厂商 SDK（干净构建和全量构建都 0 FAIL）；核心非测试源码里车型名 0 处（原 13 处注释已改），代码里的传感器名都登记了理由（格式名 `MID360`、上游枚举）；测试源码里 139 处车型名留给 R5。还差：`modules/chassis/` 有 tracer、hunter、ranger、mickrobot、go2 的驱动；`robots/` 有 `tracer_mini`、`hunter_se`、`go2_mid360`、`sensor_rig_helios_wit`；Hunter 在树内和包里各一份（R5） |
| G4 | **部分**（R1 后：核心这边完成） | R1（2026-11-30）：第 2 节每个接口都有版本和负责方（`contracts/versions.yaml`），包声明兼容范围、另记验收提交，版本不合在解析字段之前报错。R1 以前的核心（`aefa432`、`fd24411`）改不了，碰到新包仍只报 unknown field |
| G5 | **达到**（R6，2026-12-01，核心 `529815c`） | 新克隆、新 `build/`、没有 Livox-SDK2 / libpcap / libserial 的依赖前缀（镜像里也没有 ugv_sdk、rs_driver、unitree、ROS），`BUILD_DRIVER=OFF`、`BUILD_CHASSIS=OFF`、其余开关默认：构建 0 错误（571 s），ctest 457/457，pytest 1539 + `apps/common` 100 过，selftest 25/25（`tracer_timeout_5s` 由参考驱动顶替），`ref_ackermann` L2 67 PASS。干净构建暴露并修掉两处依赖：ctest `super_lio_app_paths` 要 Livox 驱动二进制、selftest 要真的 `tracer_dora_node` |
| G6 | **部分** | nav-base 只走接口（完成）；Studio nav 桥默认 `robot_id`、外廓、模型还是 Tracer 的；C10 `vendor_control` 没定 |
| G7 | **部分** | 差速：Tracer 真车完整 L4（2026-11-25，含急停和解除，树内档案，`claims: 4`）；阿克曼：场景测试和 Hunter 实车都有了，但下一台阿克曼车零改动还没验证 |
| G8 | **未做** | — |

## 5. 剩余工作和顺序

原则（Codex 审查，2026-11-30）：**先证明外部包能接管部署，再移走树内实现。** 导出包时保留现有的树内启动入口，外部包的生成、L0–L2、启动、停止和回滚都验证过，才删树内的。

| 顺序 | 工作包 | 内容 | 对应标准 | 要用户定 / go 的地方 |
|---|---|---|---|---|
| 1 | **R1 接口版本化** | 第 2 节每个接口加版本号和负责方；车型包清单声明兼容范围，`commit:` 改为"验收记录"；生成器在解析字段前比版本；写兼容规则（加可选字段 = 小版本，改含义或删字段 = 大版本）；回归用例：带 `self_filter_margin` 的 Hunter 包对旧核心报明确的版本错误；dviz 协议的版本在 Studio 仓库做 | G4 | 版本号方案 |
| 2 | **R2 包的工具链** | C++ 车型包的构建模板、`new_kit --package`、**从工作区开机自启和停止**、`INSTALL_*.md` 的 dora 版本 | G1、G8 | — |
| 3 | **R3 导出车型包（不删树内）** | Tracer 做成包（像 Hunter 包）；Hunter 包对齐树内的最新改动；两个包都从工作区：生成、L0–L2、启动、停止，以及**回滚到树内入口**都验证 | G2 | Tracer 包的仓库名和位置 |
| 4 | **R4 外部包验收** | 只读核心 + Tracer 包 + Hunter 包：各自 L0–L2，再上实车 L4（Hunter 补急停 / 解除急停）。**Tracer 在 Orin 上的部署切换单独验收**（在 Orin 上做，先能回滚） | G2、G7 | 实车每一步用户 go；Orin 的切换时间由用户定 |
| 5 | **R5 移走树内车型** | 4 通过后：删树内的 Tracer、Hunter 驱动和档案；ranger、mickrobot、go2 移走或归档；核心只留参考车和仿真；车型场地跟包走 | G3 | Hunter、ranger、mickrobot、go2 的去处 |
| 6 | **R6 核心干净构建** | 在干净环境（没有厂商 SDK、没有构建缓存）里 `BUILD_DRIVER=OFF`、`BUILD_CHASSIS=OFF` 构建核心，跑 ctest、pytest、参考车 L2；静态检查核心目标的源码和依赖边界 | G3、G5 | 传感器驱动是否拆成单独仓库（可以以后再定） |
| 7 | **R7 Studio 去车型默认值** | nav 桥默认值改为必须从 `bridge.json` 来；C10 `vendor_control` | G6 | Studio 改动在 Orin 的仓库里，推送要用户说 |
| 8 | **R8 第三台车** | 选一台车（或第三方）只读 `docs/INTEGRATION.md` 接入，记录核心改动 | G8 | 选哪台车 |

每个工作包开始前单独写计划（`plans/`），做完更新第 6 节。

### 后续里程碑（不在本总纲范围）：算法可插拔

G1–G8 证明的是"同一套导航栈接不同底盘"。接 Cartographer 2D、视觉 SLAM、NavDP 这类算法要另一组模块边界（定位 / 建图栈、规划栈之间的接口）。下一个里程碑定为：**同一个底盘包、同一个导航接口，在现有 3D 栈（super_lio + hdl）和 2D Cartographer 栈之间切换**，规划、控制、安全门复用；在 Studio 里看两套栈的位姿、障碍和定位健康状态。到时另写设计。

## 6. 进度

| 工作包 | 状态 | 计划 / 记录 |
|---|---|---|
| 档案化 | 完成（2026-11-24/25） | `specs/2026-11-24-robot-profile-design.md`、`plans/2026-11-24-robot-profile*.md` |
| 套件和一致性测试 | 完成（2026-11-25） | `specs/2026-11-25-robot-kit-conformance-design.md` |
| 阿克曼类（Hunter 计划 1–3） | 完成 | `specs/2026-11-26-hunter-se-ackermann-design.md`、`plans/2026-11-26-hunter-se-roadmap.md` |
| 边界清点和修复（计划 4） | 完成 | `plans/2026-11-28-hunter-se-p4-boundary.md`、`plans/2026-11-29-p4-wrapup.md` |
| 车型包（M2） | 完成（剩下的 C++ 模板、`new_kit --package`、工作区自启在 R2 做完） | `plans/2026-11-29-robot-package-plan.md` |
| 导航接口（M3） | 完成（C10 未定） | `plans/2026-11-29-m3-nav-api-design.md` |
| 阿克曼实车能力（计划 5） | 完成到实车 D → C → B ×2；L4 差急停 / 解除急停（暂停） | `plans/2026-11-29-uturn.md`、`plans/2026-11-30-hunter-se-l4-report.md` |
| R1 接口版本化 | **完成**（2026-11-30）：`contracts/versions.yaml`（档案 1.0、驱动描述 1.0、底盘约定 1.1、传感器格式 1.0、导航接口 1.0、包清单 1.0、`bridge.json` 1.0、dviz 协议 1.0），包清单 1.0 在读档案之前比版本，字段指纹测试；两个包的清单改成 1.0（本地提交）；Studio 分支 `feat/r1-versions` | `plans/2026-11-30-r1-interface-versioning.md`（"进度"） |
| R2 包的工具链 | **完成**（2026-11-30）：C++ 车型包模板（树外构建，只依赖 dora C API、nlohmann-json 和拷进包的 `contracts/cpp` 约定头文件）；`new_kit.py --package`（Python / C++，清单 1.0）；从工作区开机自启和停止（`NAV_WORKSPACE`、`NAV_PACKAGE`、`install_autostart.sh --workspace`），回滚到树内入口；`INSTALL_*` 改为 dora 1.1.0。演示 C++ 包 `demo-cpp-dora-node` L0–L2 67 PASS；Hunter 包的 vcan 拷贝在容器里从工作区真起真停 | `plans/2026-11-30-r2-package-tooling.md`（"进度"） |
| R3 导出车型包 | **完成**（2026-11-30，核心 `f032f23`）：对齐清点（生成结果只差底盘节点路径和模型路径；Tracer 包补了约定 1.1 的 `rc` 和 3 个 `super_lio` 值，Hunter 包不用改）；`run.py scenario --package`；两个包从工作区 L0–L2（Hunter 67、Tracer 64 PASS），Hunter 场景和同一核心上的树内结果相当，vcan 拷贝从工作区真起真停，回滚到树内入口（桩 dora）再回来；清单记了 `verified`。树内车型没删。未完成：近目标场景两边都约 80% | `plans/2026-11-30-r3-export-packages.md`（"进度"） |
| 近目标短动作（R4 之前，用户定先修控制器） | **完成**（2026-12-01，核心 `2eed28c`）：诊断——纯追踪只跟位置，0.3 m 前视把 3–4 cm 定位漂移放大成左右打满，近目标那串 0.1–0.5 m 短段只转出计划朝向变化的一半；同一种子不可重复是 dora 时序（同周期定时器一个，指令和 tick 竞争约 1 ms、仿真用墙钟、规划用时），场景报告写明种子只固定噪声，确定性比较用离线闭环。修法（只对阿克曼车，差速车生成逐字节不变，没放宽容差、没动仿真逼真度）：控制器 `feedback_tracking`（后轮反馈：路径曲率前馈 + 朝向 + 横向），规划器 `final_approach_m` 0.8（离目标 0.8 m 内、最后一段太短时经进场位姿直线进场）。近目标 32/32（同一核心关掉两样 28/32；R3 13/16），包 16/16；掉头 8/8（包 8/8）、C 从 B 8/8、B 从 C 8/8、B 贴墙 7/8（再跑 16/16）、会话 8/8；回归 ctest 531、pytest 1529、selftest 25/25、Tracer / Hunter / `ref_ackermann` L2 全过 | `plans/2026-11-29-uturn.md`（"近目标短动作二"） |
| R4 外部包验收 | **Hunter 部分通过（2026-12-01）**：只读核心 `52fc39e` + 包 `hunter-se-dora-node` `25565de`（从工作区）实车 **L4**，0 FAIL、0 SKIP，A′、弧、D、C、B 都到，急停 / 解除，核心没被写；包 `7baa271` `claims: 4`。**Tracer 部分通过（2026-12-01，Orin）**：只读核心 `90c80de`（干净克隆，`chmod -R a-w`）+ 包 `tracer-mini-dora-node` `901c79c`（从工作区）：L0–L2 64 PASS；`dora-nav` 单元切到工作区（`install_autostart.sh tracer --workspace --package`，env 的 `ROBOT` / `SITE` 换成包的名字），切换前在草稿目录演练回滚（两个单元只差 `NAV_WORKSPACE` / `NAV_PACKAGE`）；实车 **L4**，72 PASS、0 FAIL、0 SKIP（preflight、arm、0.51 m 目标 4.0 s 到、1.5 cm，disarm、急停 / 解除），核心没被写；包 `f403bb3` 记 `verified`，`claims: 4` 不变 | `plans/2026-12-01-r4-real-car-acceptance.md`、`reports/2026-12-01-hunter-r4-report_l4.json`、`reports/2026-12-01-tracer-r4-report_l4.json` |
| R5 移走树内车型 | 未开始 | — |
| R6 核心干净构建 | **完成**（2026-12-01，核心 `529815c`）：干净检出 + 不带厂商 SDK 的前缀，`BUILD_DRIVER=OFF`、`BUILD_CHASSIS=OFF`，构建 0 错误、ctest 457/457、pytest 1539、`apps/common` 100、selftest 25/25、`ref_ackermann` L2 67 PASS；边界检查 `core_boundary.py`（`links`：核心目标 0 个厂商 SDK，PCL io 带的 OpenNI / libusb / 系统 libpcap 列出；`names`：非测试源码车型名 0，代码里传感器名 33 处登记理由，测试源码 139 处车型名留 R5）；修了 `super_lio_app_paths`（只在 `BUILD_DRIVER` 时登记）和 selftest 没构建 Tracer 驱动时由参考驱动顶替；回归 ctest 531、pytest 1539、selftest 25/25、Tracer（重跑一次）/ Hunter / `ref_ackermann` L2 全过，四台车的生成逐字节不变 | `plans/2026-12-01-r6-clean-core-build.md`（"进度"） |
| R7 Studio 去车型默认值 | 部分（W1、W11 已做） | — |
| R8 第三台车 | 未开始 | — |
| 后续：算法可插拔 | 不在范围 | — |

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

## 9. 车型包仓库和目标目录布局（用户 2026-11-30）

**车型包仓库（都在 bobdingAI 下）：**

| 车 | 仓库 | 现状 |
|---|---|---|
| Tracer Mini | `tracer-mini-dora-node`（私有） | 已有，实车 L4（Orin，`fd24411`；R4 在只读核心 `90c80de` 上再过）；Orin 的部署从工作区用这个包（2026-12-01） |
| Hunter SE | `hunter-se-dora-node`（私有；原名 `agilex-hunter-dora-node`，已改名） | 已有，配套 `1df5cae` |
| mickrobot | `mickrobot-nav-dora-node`（**公开**） | 空仓库；推上去的内容所有人可见，推之前和用户确认 |
| Go2 | `go2-nav-dora-node`（私有） | 空仓库 |
| Ranger Mini | `ranger-mini-dora-node`（私有） | 空仓库 |

**时间：** Orin 上的 Tracer 部署已切到包（2026-12-01，R4）。

**目标目录布局（用户给的，逐步迁移）：**

```
DORA_NAV/
├── contracts/        # 接口版本（versions.yaml）、格式说明、一致性用例；以后放 automsgs Protobuf / gRPC
├── modules/
│   ├── slam/         # 2D 激光、3D 激光、视觉 SLAM
│   ├── localization/ # 在线定位、重定位、定位健康状态
│   ├── odometry/
│   ├── mapping/      # Costmap2D、Grid Map 2.5D、ESDF、语义地图
│   ├── planner/{global_planner, path_sources, local_planner}
│   ├── perception/   # YOLO26，C++ ONNX / TensorRT
│   ├── drivers/      # 传感器驱动（按需构建）
│   ├── safety/       # cmd_gate、控制权、数据过期与失效处理
│   └── interface/    # 导航接口、automsgs / gRPC 网关
├── apps/{workflows, map_service, autoviz}
├── profiles/{stacks, reference}
├── integrations/{autolink, simulation, automanip}
├── deploy/           # ARM64 / x86_64 Dockerfile 和启动入口
├── tools/            # profile 生成器、conformance 工具
└── docs/
```

车型代码放各自的车型包；主仓库保留参考配置和验收报告；YOLO26、NavDP、TensorRT、仿真器按需安装，基础 2D 导航可以独立部署。

**现在的目录怎么对上（迁移时按这张表）：**

| 现在 | 去处 | 说明 |
|---|---|---|
| `apps/<apps_dir>/`（生成的数据流）、`apps/common/`（开机脚本） | 生成结果进工作区（`--workspace`）；开机脚本进 `deploy/` | `apps/` 留给应用 |
| `modules/mapping/`（hdl_graph_slam、lightning_lm、ndt） | `modules/slam/` | 名字的含义变了 |
| `modules/planner/nav_costmap` | `modules/mapping/costmap` | |
| `modules/simulation/sim2d_dora` | 留在核心（一致性 L2 必须用） | `integrations/simulation` 只放 Habitat、Isaac；`mujoco_mickrobot` 跟 mickrobot 包走 |
| `modules/chassis/*` | 各自的车型包 | R5 |
| `robots/_drivers/<传感器>.yaml` | 跟着驱动（`modules/drivers/<x>/`） | 底盘驱动描述进车型包 |
| `robots/ref_ackermann`、`sites/sim_box_*` | `profiles/reference/` | 车型档案和场地进车型包 |
| `msg/` | `contracts/` | |
| `modules/visualization/rerun_*` | `apps/autoviz` 或工具 | 待定 |
| `tests/golden`、`third_party/` | 待定 | |

**迁移时机：** 新东西直接放新目录；`contracts/` 从 R1 开始用。现有模块等 R4 通过后按阶段挪，因为 Orin 上的 Tracer 开机自启、golden 和各种路径都指着现在的位置。换 Protobuf / gRPC 编码是单独的决定，不在 R1–R8 里。
