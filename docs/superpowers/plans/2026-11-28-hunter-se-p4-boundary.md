# 计划 4 第一步：核心和车型的边界清点（2026-11-28）

目标（用户 2026-11-28）：像 Nav2 一样，dora_nav 和 dorobot Studio 能给不同类型的车用。衡量标准是：**接入一台新车时，核心不改，只加这台车自己的驱动、档案和场地**，再过同一套 L0–L4 检查。

范围：分支 `feature/hunter-se` 从 `831fe26`（Tracer 部署版）到 `ce6b2e3`，共 65 个提交、140 个文件、+13.7k 行。再加上一次全面检索，找核心里仍然写死某台车的地方（核心 = `robots/`、`robots/_drivers/`、`modules/chassis/`、`sites/`、`apps/<apps_dir>/` 以外的全部，以及 Studio 的 nav bridge 和 dviz）。

## 1. 接入 Hunter 改了什么

| 类别 | 内容 | 行数（大约） | 以后再来一台同类车还要不要改 |
|---|---|---|---|
| **核心：新的一类车（阿克曼）** | Hybrid-A*（`modules/planner/global_planner/hybrid_astar_dora`，含 Reeds-Shepp）；RPP 阿克曼模式；`cmd_gate` 倒车下限；sim2d 自行车模型；档案 `kinematics.type: ackermann`，按运动学选规划器；一致性检查的阿克曼部分（L1 C3.steer_capped / no_turn_in_place、参考套件 `ref_ackermann`、selftest B13–B15）；合成场地 `sim_box_3p2x4p6` | 8.5k | 不用：下一台阿克曼车只写驱动和档案 |
| **核心：新的一类传感器配置** | 独立 IMU（`sensors.imu`、`@IMU@`）；驱动描述的 `point_format`；super_lio 和 hdl 读 `XYZITRR`；rslidar 从参数读配置路径、停止时不再崩溃 | 0.4k | 不用：下一台"机械旋转雷达 + 独立 IMU"的车只写档案 |
| **核心：新的传感器驱动** | `wit_imu_dora`（HWT9073，Modbus）；驱动描述 `rslidar_helios16p.yaml`、`wit_hwt9073.yaml` | 1.0k | 不用：同型号传感器直接复用；新型号只加驱动，相当于 Nav2 的传感器驱动包 |
| **核心：不用 ROS 做场地** | 建图和定位数据流；`pcd_to_grid`（含 `--floor-plane`、`--clear-box`）；`loc_check` | 2.6k | 不用：任何车都能用 |
| **核心：解耦修复** | nav 数据流里 `nav_logger` 的路径按 `apps_dir` 生成（`ce6b2e3`） | 小 | — |
| **车型：Hunter 自己的** | `modules/chassis/hunter_dora`（驱动、替身、测试、台架、README）；`robots/_drivers/hunter_v2.yaml`；`robots/hunter_se`；场地 `area_3p2x4p6_20261127`；档案里的 hdl 调参 | 1.2k | — |
| 过渡用 | `robots/sensor_rig_helios_wit`：建图时的传感器档案。它和 `hunter_se` 生成的建图、定位数据流完全相同（已核对），可以退役 | 小 | — |

**结论：**
- 车上测出的 Hunter 特有事实，比如转向角是内侧轮角、遥控模式是 2、前轮轮距，**全部收在驱动和档案里，没有动核心**。这说明约定（`CHASSIS_CONTRACT.md` 加档案）这一层是对的。
- 核心的改动都是"第一次支持某一类车或某一类传感器"的一次性扩展，以后同类的车可以直接复用。
- 但检索出约 25 处核心仍然写死 Tracer、Orin 或 Livox，见下一节。最大的缺口在**部署**和 **Studio** 这两侧：今天 Hunter 是手动启动的，开机自启的路径根本走不通。

## 2. 核心里仍然写死某台车的地方

严重程度分三级：**挡路**（新车用不了）、**要绕**（能用，但要手工处理或改环境）、**名字**（只是命名或注释）。标 ✓ 的已逐行核对。

### 2.1 挡路

| # | 位置 | 问题 | 建议 |
|---|---|---|---|
| B1 ✓ | `apps/tracer/autostart.sh`（`HERE` 决定 apps 目录，`apps_dir` 不是 `tracer` 就拒绝；`ROBOT`、`SITE` 默认是 Tracer 的） | 只有 `apps_dir: tracer` 的车能开机自启，Hunter 走不通。`ROBOT_KIT.md` 和 `ROBOT_PROFILE.md` 因此让接入者"不要写 `apps_dir`" | 启动脚本挪到公共目录（比如 `apps/common/` 或 `tools/deploy/`），apps 目录从 `bringup.env` 读；`ROBOT` 和 `SITE` 必须给 |
| B2 ✓ | `autostart.sh` 等时钟时要求 `timedatectl … NTPSynchronized = yes`，还用 `systemctl --user` | Hunter 跑在 Xavier 的容器里，容器里没有 systemd，会一直卡在等时钟 | 等时钟改成可选（或者由档案的 `bringup` 设置）；允许宿主机的 systemd 单元去拉起容器（启动方式和平台解耦） |
| B3 ✓ | `super_lio_dora_node.cpp:104-114` 按数据形状猜点云格式，只认 MID360 和 XYZITRR，不看驱动描述里声明的 `point_format` | 一个输出 `XYZI` 的新雷达能通过档案检查，但 super_lio 会丢掉每一帧，里程计为空，而且启动时不报错 | 把 `point_format` 传给 super_lio，不支持的格式在档案检查时就报错。点云格式的清单现在散在三处（schema、hdl、super_lio），合成一份 |
| B4 | `render_configs.py:439-443`：`cloud_to_scan` 只开放 `z_band` 和 `range`，角度范围固定 ±π | 视场不到 360° 的雷达，或者车身挡住一部分视野，都没法配置 | 档案的 `obstacles` 加 `angle_min/max`（默认 ±π） |

### 2.2 要绕

| # | 位置 | 问题 | 建议 |
|---|---|---|---|
| W1 ✓ | Studio `plugins/dviz/src/nav_panel.rs:188-195`、`dviz-protocol` | 控制模式按 Tracer 的码表显示，2 显示成 "UART"，可 Hunter 被遥控接管时报的就是 2。**Studio 会把"遥控接管中"显示成 UART** | 驱动的 `state` 里加一个和车型无关的字段（比如 `rc: bool` 或 `control: "rc"`），Studio 显示这个字段；`control_mode` 只作为原始值 |
| W2 ✓ | `live.py:113` 日志目录默认 `~/nvme/tracer_nav/dora_logs`；`live.py:781` 的 `--robot` 默认 `tracer_mini` | 别的车做 L4 时，可能读到 Tracer 的日志，或者用错档案 | `--robot` 改成必填；日志目录按 `robot_id` 生成。`nav_logger.py` 的默认目录同样处理 |
| W3 | `apps/tracer/autostop.sh` 没有记录时就停 `tracer-nav`；`dora-nav.service.in` 的描述和 `Conflicts=` 写死 | 别的车会停错数据流，单元文件也不对 | 从 `bringup.env` 读 `DATAFLOW_NAME`；单元文件由档案生成 |
| W4 | `autostart.sh:130-131` 的 `$HOME/dora-lab/env.sh`、`$HOME/nvme/...`；`chassis_suite.py:44`、`sim_suite.py:66-67` 的 `~/nvme/...` 默认值 | 都是 Orin 上的目录布局，换一台机器就要设一堆环境变量（Xavier 上就是这样绕过去的） | 不给默认值，改成必须设置；或者统一放进一个环境文件 |
| W5 ✓ | `render_configs.py:23-24` 的 `STOP_ZONE_MARGIN 0.10`、`PLAN_CLEARANCE 0.05` | 更快或更大的车要改核心代码 | 改成档案字段，默认值不变（Tracer 的 golden 文件不变） |
| W6 | `schema.py`：运动学只有差速和阿克曼两种，差速车强制 `max_reverse = 0` | 能倒车的差速车描述不了；全向车（比如 Go2 横移）也不行 | 差速车允许写 `max_reverse`；`holonomic` 等需要时再加 |
| W7 | `cmd_gate` 对 `vy` 不限幅，直接放行 | 现在规划器总是发 `vy = 0`，没出事；但能横移的车会缺一道保护 | 加 `max_vy`，默认 0，表示强制为零 |
| W8 | `tools/conformance/new_kit.py` 生成骨架时只会生成差速车加 Livox | 用它起一个阿克曼套件，生成器会拒绝（档案里 `modules.astar_planner` 不合法），要手改 | 生成器按运动学类型和雷达驱动给模板，并改掉过时的注释 |
| W9 | `templates/bridge.json` 写死转发端口 9998，而 `nav_command.py` 读 `NAV_COMMAND_PORT` | 改了端口以后，Studio 的指令就发不到了 | 两边用同一个渲染值 |
| W10 ✓ | `CMakeLists.txt:60-65` 底盘驱动的列表是手写的 | 新加一个 C++ 驱动要改顶层 CMake（Python 驱动不受影响） | 按目录自动发现 `modules/chassis/*/CMakeLists.txt` |
| W11 | Studio nav-bridge 的 `install.sh` 只装 `tracer.json`；回放和仿真测试只在 `tracer-nav` 运行时拒绝执行 | 别的车装和测都要手改 | 提示改成 `apps/<apps_dir>`；守卫改成任何 `*-nav` 在跑都拒绝 |
| W12 | hdl 的 `input_format` 默认 `MID360` | 驱动描述漏写 `point_format` 时，会被静默当成 Mid-360 解析 | 雷达驱动描述里 `point_format` 改成必填（和 B3 一起做） |

### 2.3 名字和注释（不挡路，接入指南写之前顺手改）

（2026-11-29 计划 4 收尾阶段 3 处理了，做了什么、没做什么见第 3 节"处理进度"的三行 2.3。）

- `tools/tracer_ctl.py` 改名为 `nav_ctl.py`，保留旧名做转发；同步改模板和 `sim_suite` 里的引用。
- `nav_logger.py` 和启动脚本放在 `apps/tracer/`，但其实是所有车共用的，应挪到公共目录（和 B1 一起做）。
- 零散的 Tracer 字样：`cmd_gate` 的注释、super_lio 默认配置里的 `/tmp/super_lio_tracer_unused` 和 `/livox/*`、`hdl_localization_tracer.json`、sim2d 默认配置里的 `/home/nvidia/...`、Studio nav-bridge 默认的 `robot_id`、footprint 和模型、`.gitignore` 只列了 `tracer-nav.viz.yml`、`static_checks.GOLDEN_TESTS` 只登记了 Tracer。
- 文档：`ROBOT_PROFILE.md` 和 `ROBOT_KIT.md` 里"开机自启只服务 tracer"的说法要随 B1 一起改；车型列表补上 `hunter_se`；`README.md` 的旧流程（"在 yml 里注释掉 livox/mickrobot"）要重写；几个模块 README 把 `apps/tracer/gen` 改成 `apps/<apps_dir>/gen`。

### 2.4 检查过、没问题的

- **规划器节点**（A*、Hybrid-A*）、**RPP**、`goal_resume`、`pose_fuser`、`loc_trust`、`loc_refine`、`nav_command`：车的参数全部来自档案。
- **`tools/map`**：默认值和车无关。
- **Studio**：Zenoh 主题按 `dviz/<robot_id>/…` 命名；里程计只显示速度 v，阿克曼车也能用；footprint 从生成的 `bridge.json` 来。
- **`CHASSIS_CONTRACT.md`**：已是最新。

## 3. 处理进度

| 项 | 状态 |
|---|---|
| B1 开机脚本只服务 `apps/tracer` | **已改**（2026-11-28）：`autostart.sh`、`autostop.sh`、`install_autostart.sh`、单元模板、`viz_overlay.py`、`viz_bridge.yml.in`、`nav_logger.py` 挪到 `apps/common/`；按 `ROBOT`、`SITE`、`NAV_APPS_DIR` 运行（必须给）；`apps/tracer/` 留包装（Tracer 默认值不变，Orin 上已装的单元照用），`nav_logger.py` 是链接（golden 不变）。测试：`go2_mid360` 从 `apps/go2/` 起停，`NAV_APPS_DIR` 指错时拒绝 |
| B2 容器里卡在等时钟 | **已改**：`timedatectl` 答不上（没有 systemd）时只看年份（`wait_clock.sh`，有测试）。容器里没有用户级 systemd：单元换成宿主机的服务 + `docker exec`（写在文档里，Xavier 上的宿主机单元等用户 go 再装） |
| W3 停止退回 `tracer-nav`、单元写死 | **已改**：停止先退到 `gen/bringup.env` 的 `DATAFLOW_NAME`；单元由 `install_autostart.sh <apps_dir>` 按生成结果写（描述、`NAV_APPS_DIR`、`Conflicts=`、`--enable` 检查） |
| W4 Orin 目录布局 | **大部分已改**：`env.sh` 路径可设（`NAV_ENV_SH`，默认不变）；一致性工具取 `build/` 默认用运行它的检出（`DORA_NAV` 只在二进制在别处时设）；`STUDIO_BRIDGE_DIR` 默认仍是 Orin 的路径（Studio 是另一个仓库，别的机器要设，`docs/INTEGRATION.md` 写了） |
| 场地地图只能写本机绝对路径（第 3 步走查发现） | **已改**：可以写相对场地目录的路径（加载时换成绝对路径）；`sim_box_3p2x4p6` 的地图放进仓库，例子在任何检出上都能直接跑 |
| 依赖说明（第 3 步走查发现） | **记下**：`docs/INSTALL_*.md` 还写 dora 1.0（这个分支用 1.1.0，`INTEGRATION.md` 写了）；开发容器和第三方库的构建脚本在 Xavier 上（`docker/Dockerfile`、`scripts/build_deps.sh`），不在仓库里 |
| W8 `new_kit` 只会差速加 Livox | **已改**：`--kinematics differential|ackermann` 和 `--lidar <驱动>`；阿克曼模板照 `hunter_se`（无 `astar_planner`、驱动输出 `[state]`、`from_profile` 带轴距和转角）；雷达的 `network` 字段按驱动读的生成，雷达不带 IMU 时生成 `sensors.imu`；不认识的雷达退出码 2 并列出已有的。过时注释（"唯一的类型 / 唯一的雷达"）删掉。测试：三种组合填上真车的值后 `static.profile`、`static.render`、`static.chassis_contract` 都通过 |
| W10 CMake 手写底盘列表 | **已改**：按 `modules/chassis/*/CMakeLists.txt` 自动发现（排序），`CHASSIS_EXCLUDE` 默认排除 `dora_mickrobot`（原来就注释掉）；`ranger_dora_node` 也加了 `if(NOT TARGET ugv_sdk)`，和 Tracer 谁先谁加。重新配置后 ctest 463 全过 |
| W2 L4 默认 Tracer | **已改**：`live` 每一步 `--robot` 必填；日志目录 = `$NAV_LOG_DIR`，没设时用这台车的 `~/nvme/<robot_id>_nav/dora_logs`。渲染器给 nav 和 localization 数据流的 `nav_logger` 写同一个目录；Tracer（`robot_id: tracer`）正好是 `nav_logger` 的原默认值，不写 `env`，golden 不变。Hunter 以后的日志在 `~/nvme/hunter_nav/dora_logs`（2026-11-28 之前的实车日志仍在 `tracer_nav` 下） |
| B3 / W12 点云格式 | **已改**（2026-11-29，计划 4 收尾阶段 1，`8e7988d`）：雷达驱动描述的 `point_format` 必填（别的驱动写了报错）；格式清单只在 `schema.py`（`POINT_FORMATS`，super_lio 能用的子集 `SUPER_LIO_POINT_FORMATS`），`test_point_formats.py` 对着 hdl 和 super_lio 的源码检查。super_lio 从生成的 `lio.dora.point_format` 读格式（MID360 是节点默认，不写，Tracer golden 不变；Hunter 的 `super_lio.yaml` 多一行 `XYZITRR`），只解声明的格式，不再猜。**`XYZI` 在档案检查 / 生成时报错**（没有每点时间，super_lio 去畸变要用），不在 super_lio 里硬解 |
| B4 雷达视场角 | **已改**（阶段 1）：档案 `obstacles.angle_min` / `angle_max`（rad，可不写，−π ≤ min < max ≤ π）；写了才进 `cloud_to_scan.json`，不写时生成文件逐字节不变 |
| W5 停车区余量 | **已改**（阶段 1）：`base.stop_zone_margin`（默认 0.10）、`base.plan_clearance`（默认 0.05），进 `pure_pursuit.json` 的 `stop_zone` 和 `hybrid_astar.json` 的 `footprint`；golden 不变 |
| W6 差速车倒车 | **已改**（阶段 1）：差速车可以写 `kinematics.max_reverse`（默认 0）。差速车上只有 `cmd_gate` 用它（> 0 时生成 `min_vx`）；A* 和差速控制器本来就不规划倒车，配置不变；不写或 0 时生成结果和以前一样 |
| W7 横向速度 | **已改**（阶段 1，`6477aaa`）：`cmd_gate` 加 `max_vy`（默认 0 = 输出的 vy 恒为 0）。核对时发现节点本来就把 `linear.y` 丢掉（`GateNodeCore::on_cmd` 传 0），只是 `GateLogic` 不限幅；现在节点读 `linear.y`，由 `max_vy` 限幅。生成器不写它（还没有全向运动学），golden 不变 |
| W9 指令端口 | **已改**（阶段 1）：档案 `nav_api.operator_port` / `app_port`（默认 9998 / 9999）。同一个值进 `navcmd` 的 `NAV_COMMAND_PORT` / `NAV_API_PORT`（导航和定位数据流）、Zenoh 网关的 `NAV_API_PORT`、`bridge.json` 的 `cmd.forward`；模板里删掉写死的 `forward`；默认值不写进数据流，golden 不变 |
| W1 遥控接管显示成 UART | **已改**（2026-11-29，计划 4 收尾阶段 2，`deb42d4`；Studio 分支 `feat/p4-either-robot` 的 `ee24266`）：契约 v1 的 `state` 加可选的布尔 `rc`（有人用遥控器接管 = `true`；驱动说不清或还没收到底盘的模式时不带；版本仍是 1，`control_mode` 照旧是原始值）。Tracer 驱动（C++）`rc` = `control_mode` 3（ugv_sdk 的 `CONTROL_MODE_RC`，`src/state_message.h`，gtest 2 个）；Hunter `rc` = `control_mode` 2 或 3；两个参考驱动跟上（Tracer 3、`ref_ackermann` 2）。L1 新检查 `C2.rc_flag`（带了就必须是布尔，不带的驱动 PASS）；`C7.rc_override` 对报 `rc` 的驱动还要求接管期间报 `true`、松开后不再报 `true`，不报的驱动照旧判。selftest 加 `B19`（`rc` 报成数字）→ C2，共 25 个。Studio：`dviz-protocol` 加 `chassis_rc`，桥原样转发，面板只按 `rc` 显示 "RC"，否则显示原始码（"mode 2"），-1 仍是 "no feedback"；旧桥不带这个字段照常工作。`dviz_probe` 的摘要多一个 `last_status`。车上的厂商包 `pkgs/agilex-hunter-dora-node` 里的适配器还没跟上（另一个仓库） |
| W11 安装和测试脚本只认 Tracer | **已改**（Studio `4865844`）：`install.sh --apps-dir <apps_dir>`（默认 `tracer`，和以前一样），提示里写 `apps/<apps_dir>/gen/bridge.json`，不是普通目录名的拒绝；`tests/replay/run_replay.sh` 和 `tests/sim/run_sim.sh` 在任何 `*-nav` 数据流运行时都拒绝（以前回放只认 `tracer-nav`，仿真没有这个守卫）。`install_sh` 测试加 2 个；守卫用假 `dora` 手工试过（`hunter-nav`、`tracer-nav` 拒绝，`nav-replay`、`conf-*` 放行） |
| 2.3 改名 | **已改**（2026-11-29，计划 4 收尾阶段 3，`bc2c588`）：`tools/nav_ctl.py`；`tools/tracer_ctl.py` 留作转发（同样的命令、输出、退出码，stderr 提示新名字），Orin 上的用法照旧。`run.py live`、L2 仿真、文档跟着改。模板注释改名后，每台车生成的数据流多一行注释不同（render id 跟着变），节点配置和 golden 不变 |
| 2.3 零散的 Tracer 字样 | **已改**（`f1ac3ed`）：super_lio 默认配置的 `save_map_dir`、`lio.ros.*` 改成中性值（节点不读这些话题，`save_map` 关着），Tracer 的旧值挪进 `robots/tracer_mini` 的 `modules.super_lio`，Tracer 生成结果逐字节不变；sim2d 不带配置时读中性的 `sim2d_default.json`（没有地图就报错），不再默认读 Tracer 的 `sim2d_garage.json`；`cmd_gate`、`loc_refine` 注释。**没改**：`hdl_localization_tracer.json`（设计 8. 定的模块示例，测试钉住它，名字本来就对）；Studio nav-bridge 默认的 `robot_id`、footprint、模型（在 Studio 仓库，本阶段不动）。**已经是好的**：`.gitignore` 早在 B1 就是 `apps/*/*.viz.yml`（`apps/tracer/.gitignore` 只管 Tracer 自己的旧名）；`static_checks.GOLDEN_TESTS` 按 `tests/golden/<robot>/` 登记，只有 Tracer 有基准文件（档案化以前手写的配置），别的车生来就是生成的，没有可比的手写版本，所以不登记 |
| 2.3 文档 | **已改**（阶段 3 最后一个提交）：`ROBOT_PROFILE.md`、`ROBOT_KIT.md` 的车型列表加 `hunter_se`（真车阿克曼例子，和 `tracer_mini` 真车差速例子并列），go2 的"开机脚本还不支持"、`sim_box` "地图不在仓库里"等过时说法删掉，指向 `docs/superpowers/` 的设计改成指向 `INTEGRATION.md`（设计只作记录）；`README.md` 的运行流程改成档案流程；模块 README 的 `apps/tracer/gen` → `apps/<apps_dir>/gen`；`INTEGRATION.md` 加"按车定的可选项"表和 `rc`，§8 两台真车的对照表补上运动学、传感器、主机、实车结果 |

## 4. 建议的处理顺序

1. **部署解耦（B1、B2、W3、W4）**：启动、停止、单元文件和环境改成按档案生成，并且能在容器里用。做完以后 Hunter 能和 Tracer 一样开机自启（Hunter 的开机自启另外要用户 go），接入指南里也能写一条所有车都一样的路径。
2. **点云格式（B3、W12），视场角度（B4）**：防止新雷达"能通过检查却静默失效"。
3. **Studio（W1、W11）**：遥控状态用和车型无关的字段，安装和测试脚本不再只认 Tracer。之后做"Studio 同时接两台车"时直接用得上。
4. **L4 工具和生成器（W2、W8、W9）**：`live` 的 `--robot` 必填、日志按 `robot_id` 分开，`new_kit` 能起阿克曼套件。
5. **参数化（W5、W6、W7、W10）**：默认值不变，Tracer 的 golden 不变。
6. **改名和文档（2.3）**：放在写接入指南之前。

每一项都要保证 Tracer 不变：golden、Tracer L2 和 selftest 照过，Orin 上已部署的检出不受影响（改动只在分支上）。
