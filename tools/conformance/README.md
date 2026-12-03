# tools/conformance：机器人套件一致性测试

给一台车的套件（档案、驱动、替身、场地目标点）做分级检查，并检查检查本身。怎么做一个新套件：`docs/ROBOT_KIT.md`。底盘要守的接口：`docs/CHASSIS_CONTRACT.md`。设计：`docs/superpowers/specs/2026-11-25-robot-kit-conformance-design.md`。

只用 Python 标准库和 PyYAML。所有命令在仓库根目录运行，`python3` 要装了 PyYAML（dora-lab 机器上就是 `source ~/dora-lab/env.sh` 之后的 `python3`，dora 的 venv）。

## 命令

```bash
python3 tools/conformance/new_kit.py <车> [--new-driver <驱动>] [--repo DIR]
python3 tools/conformance/new_kit.py <车> --package <包目录> [--lang python|cpp] [--new-driver <驱动> | --driver <驱动>] [--site <场地>]
python3 tools/conformance/run.py check --robot R --site S --level {0,1,2} [--work DIR] [--report FILE] [--repo DIR]
python3 tools/conformance/run.py selftest [--site SITE] [--work DIR] [--report FILE] [--repo DIR]
python3 tools/conformance/run.py live {preflight|arm|goal|disarm|estop|release|report} [...]
python3 tools/conformance/core_boundary.py names [--repo DIR] [-v] | links <构建目录> [--core-only] [-v]
python3 tools/conformance/run.py scenario <场景文件> [--seeds N] [--ideal] [--no-self-filter] [--no-start-escape] [--no-carrot-extend] [--no-feedback-tracking] [--no-final-approach] [--require K] [--work DIR] [--repo DIR] \
    [--robot <车>] [--site <场地>] [--package <包> --workspace <工作区>]
```

| 命令 | 做什么 |
|---|---|
| `new_kit.py` | 生成 `robots/<车>/robot.yaml`（物理量是 `TODO`）和 `kit.yaml`（`claims: 0`）。带 `--new-driver` 再生成驱动描述（`implemented: false`）、`modules/chassis/<驱动>_dora/README.md` 和替身骨架 `double/fake_<驱动>.py`。目标已存在就什么也不写，退出码 2。带 `--package` 时改为在树外写一个车型包（`new_kit_package.py`，模板 `templates/package/`：清单 1.0、档案、驱动描述、场地、Python 或 C++ 适配器、替身、测试；`docs/INTEGRATION.md` 第 9 节），树不被写 |
| `run.py check` | 跑到 `--level` 为止的所有等级，打印每个检查一行和 `level: L<n>`，报告写到 `<work>/report.json`（`--report` 可改）。工作目录默认 `$TMPDIR/conformance/<车>`，不许在仓库的 `apps/` 里。等级 4 在这里被拒绝，用 `live` |
| `run.py selftest` | 25 个用例：`guard`、`guard_double_args`、`good`、`B1`–`B12`、`B16`–`B19`、`tracer_timeout_5s`、`good_ackermann`、`B13`–`B15`、`sim_robot_id`。证明检查抓得住 19 种坏驱动、不会误伤两个好驱动（`B13`–`B15` 和 `good_ackermann` 用阿克曼参考车 `ref_ackermann`，自编的测试协议）。约 20 分钟，报告 `<work>/selftest_report.json`。`--site` 是所有用例用的场地（阿克曼的 L1 用例也用它，L1 不在地图上开），默认 `garage_20261121`（Orin 的地图路径）；别的机器用自己的场地，比如 opt5 用 `garage_20261121_opt5`。`tracer_timeout_5s` 用构建好的真 `tracer_dora_node`；只构建核心（`BUILD_CHASSIS=OFF`，R6）时没有它，由参考驱动 `minimal_tracer_driver.py` 以同样的 `cmd_timeout_s` 5.0 顶替，报告里记 `stand_in` |
| `core_boundary.py` | 核心的源码和依赖边界（总纲 G3，R6）。核心目标 = 顶层 `CMakeLists.txt` 里 `modules/drivers/`、`modules/chassis/` 以外的 `add_subdirectory`。`names`：核心目标的 C++ 源码和 CMake 里不许有车型名（tracer、hunter、agilex、ranger、mickrobot、go2、unitree、ugv_sdk，注释也不行，测试源码只列出）；传感器名（livox、mid360、rslidar、robosense、helios、witmotion…）注释里可以，代码里要在 `ALLOWED` 里写明理由（传感器格式约定的格式名、上游算法代码）。`links`：在构建树里查核心目标的链接命令、实际包含的头文件、`-I` 和 `ldd`，不许有厂商 SDK（Livox-SDK2、rs_driver、ugv_sdk、Unitree、ROS）和只给驱动用的 libpcap / libserial；通用库带进来的（PCL io → OpenNI、libusb、系统 libpcap）只列出；`--core-only` 另查构建树里没有驱动 / 底盘目录、`CMakeCache.txt` 里没有厂商 SDK。退出 0 通过、1 有 FAIL、2 用法错误。`tests/test_core_boundary.py` 对本检出跑 `names`，有 `build/` 时跑 `links` |
| `run.py scenario` | 仿真场景（不是一致性等级，和 L2 分开）：一个目标（或一串目标）、一个起点，在加了逼真度的仿真上跑 N 次，统计成功率、用时、最终朝向、各控制阶段的时间。见下面"场景" |
| `run.py live` | L4 实车清单，一次一步，只在用户说 go 之后运行。参数见 `run.py live --help` 和 `live <步骤> --help` |

`live` 的步骤：`preflight`（只读，查定位可信、重定位跟踪、底盘未武装无故障）、`arm`、`goal --x --y --yaw-deg [--id]`（一个目标，距离不超过 `kit.yaml` 的 `live.max_goal_dist_m`；被打断、超时或目标 ABORTED / CANCELED 时先撤防；等待 60 s，阿克曼车按记录里这个目标第一条 `plan_info` 定：30 + 8 × 长度 + 4 × 换向点数，不少于 60 s、最多 180 s，和场景同一个算法）、`disarm`、`estop`（车要静止：`chassis_state` 未武装且 1 s 内收到，1 s 内 `map_base` 散布 < 5 cm、至少 2 个位姿；定位静止时也抖 2–3 cm）、`release`、`report --robot R --site S`（把 `live.json` 合进检查报告，写 `report_l4.json`）。每一步都必须给 `--robot`（不再默认 `tracer_mini`）。它们默认连 UDP 9998，读 `$NAV_LOG_DIR` 里的 `nav_logger` 记录；没设时读这台车自己的目录 `~/nvme/<robot_id>_nav/dora_logs`（和 `tools/profile` 给 `nav_logger` 渲染的一致，Tracer 仍是 `~/nvme/tracer_nav/dora_logs`）。

## 等级

| 等级 | 内容 | 需要 |
|---|---|---|
| L0 | 静态：`static.*` | 只要仓库 |
| L1 | 底盘契约：`C1`–`C11`（比如 C3 是 `C3.cmd_match`、`C3.cmd_capped` 和反向限速、收到后退指令不许向前开的 `C3.cmd_capped_neg`；阿克曼车另有 `C3.steer_capped`、`C3.no_turn_in_place`，见下面"阿克曼"）；定位模块的描述有 `replay:` 时再跑 L1-loc 的 `loc.*`（`docs/LOCALIZATION_CONTRACT.md`） | `vcan0`、`dora`、驱动的二进制、替身 |
| L2 | 仿真整链：`S1`–`S3`，以及导航接口 `N1`（`docs/NAV_API.md`）；定位模块在环时（描述有 `sim:`）再加 `S.loc_in_loop`、`S.loc_accuracy` | `dora`、Studio 桥（`$STUDIO_BRIDGE_DIR`）、`$DORA_NAV/build/` 里的节点 |
| L3 | 录包回放（可选） | 没有实现，不参与 |
| L4 | 实车清单：`L4.*` | 真车、用户在场、每一步用户说 go |

- 顺序是 0、1、2、4。跑一个等级会连带跑所有更低的等级。
- **SKIP 不算通过。** 没有 `approved_by` 的例外按 FAIL 处理（`kit.exception.<检查编号>`）。有 `approved_by` 的例外把 FAIL 或 SKIP 变成 `EXEMPT`，算通过。
- 检查编号、证明的内容和对应的契约条款：`docs/ROBOT_KIT.md` 的"期望的结果"。代码在 `conflib/`：`static_checks.py`、`chassis_checks.py`（判定）、`chassis_suite.py`（L1 的运行）、`sim_checks.py` 和 `sim_suite.py`（L2）、`live.py`（L4）、`scenario_suite.py`（场景）、`selftest.py`、`stop_signals.py`（清理期间推迟停止信号）。

## 定位在环和 L1-loc（导航模块 P2、P3）

- **L2：** 数据流按模块描述装配（`profile_lib/assemble_sim.py`，`conflib/sim_suite.l2_dataflow`）：
  - 定位模块有 `sim:` 就真的在环跑，没有就由 `sim_truth` 顶替（Tracer、Hunter 照旧，结果不变）；
  - 在环时 S2 上电前先 `nav_ctl initialpose` 发场地的 `start_pose`，等 `nav_ctl status` 的定位 trust 变 0，最多 30 s
    （`sim_suite.ready_localization`；`sim_marks.json` 的 `loc_ready_s`，没等到是 null）；
  - 在环时录 `<work>/loc_rec.navrec`，判 `S.loc_in_loop`、`S.loc_accuracy`。
  - 场景套件仍用手写的 `sim_dataflow`。
- **L1-loc：** `conflib/loc_suite.py`，结果在 level 1，跟在底盘检查后面，工作目录 `<work>/l1loc/`；数据集找不到在底盘
  检查之前就报（退出码 2）。三次初始位姿（起点、近偏移、远偏移），9 项 `loc.*`，含 `loc.reconverges`。
- **数据集：** `make_dataset.py` 在仿真里做，数据流 `conf-<robot_id>-dataset`。
- **仿真建图：** `make_sim_map.py` 用档案的建图模块（描述要有 `sim:`）在仿真里建一个地图包，数据流
  `conf-<robot_id>-simmap`，成功的条件是 `--out` 的 `current` 换成一个核对得过的新版本（`docs/NAV_MODULES.md`"仿真和回放"）。
- **一圈：** 两个工具都用 `nodes/sim_tour.py` 开路点（`conflib/tour.py`），`--final-yaw-deg` 让它最后原地转到这个朝向；
  一圈里 sim2d 报过碰撞就是环境错误（退出码 2），路点要离墙远一些。
- **测试包：** `tests/fixtures/loc_noisy_pkg`（带噪真值的定位模块 `test_loc_noisy`、机器人 `twod_noisy`）。两条路都用它验证：

```
python3 tools/conformance/make_dataset.py --robot twod_noisy --site garage_20261121 \
  --package tools/conformance/tests/fixtures/loc_noisy_pkg --workspace $TMPDIR/ws_noisy --out $TMPDIR/datasets/garage_tour.navrec
NAV_DATASETS=$TMPDIR/datasets python3 tools/conformance/run.py check --robot twod_noisy --site garage_20261121 --level 2 \
  --package tools/conformance/tests/fixtures/loc_noisy_pkg --workspace $TMPDIR/ws_noisy
```

## 阿克曼

档案 `kinematics.type: ackermann` 的车，L1 和 L2 按它的运动学做（差速车的检查和探针不变）：

- **L1 的探针指令按转弯半径选**：档案里 `min_turning_radius = wheelbase / tan(max_steering_angle)` 是派生值。正常指令的曲率是 1/(2·`min_turning_radius`)，超限指令的曲率是 2/`min_turning_radius`（所以必然碰到转向限幅），不发车做不到的曲率。
- **替身的 `motion` 事件报 `steer`**（前轮转角，rad，等效中心角），不报 `w`；工具把它换成 `w = v·tan(steer)/wheelbase` 再判（`conflib/chassis_checks.py` 的 `steer_to_w`）。
- **新增检查**：`C3.steer_capped`（超限曲率指令，硬件收到的 \|steer\| ≤ `max_steering_angle`，余量 0.01 rad）、`C3.no_turn_in_place`（v = 0、w = 0.2 的指令不产生任何非零运动）；`C3.cmd_capped_neg` 的倒车下限是 −`max_reverse`（差速车是 −`max_v`）。
- **L2**：仿真用单车模型（`sim2d.json` 的 `kinematics`），全局规划器按运动学选（阿克曼车是 Hybrid-A*，节点 id 仍是 `astar_planner`）。
- **参考车 `ref_ackermann`**：一致性工具自带的阿克曼参考套件（档案 `robots/ref_ackermann/`，驱动描述 `robots/_drivers/ref_ackermann.yaml`）。车和它的 CAN 协议（`selftest/ackermann_can.py`）都是**自编的测试协议**，不对应任何真实硬件，所有数值都是测试值。`selftest` 的 `good_ackermann` 和 `B13`–`B15` 用它。要对它跑检查：

  ```bash
  python3 tools/conformance/run.py check --robot ref_ackermann --site sim_box_3p2x4p6 --level 1   # 要 vcan0；L1 不用地图
  python3 tools/conformance/run.py check --robot ref_ackermann --site sim_box_3p2x4p6 --level 2   # 仿真；场地是自编的 3.2 x 4.6 m 方盒子（`sim_box_3p2x4p6`），它的 test_goals 有直行、横移、转 90 度、掉头
  ```

  方盒子的地图是生成的，生成结果就放在场地目录里（`sites/sim_box_3p2x4p6/map.*`，`site.yaml` 用相对路径），所以任何检出都能直接跑。重新生成：`python3 tools/profile/make_box_site.py sites/sim_box_3p2x4p6`（在仓库根目录跑，每次逐字节相同；`tools/profile/tests/test_make_box_site.py` 核对仓库里的文件和生成器一致）。

## 场景（`run.py scenario`）

场景文件在 `scenarios/`：`hunter_uturn.yaml`（Hunter SE 的掉头，下面细说）、`hunter_c_from_b.yaml`（从 B 到 C，2026-11-29 实车在这里被车尾的自身点卡住）、`hunter_b_from_c.yaml`（从 C 的实车终点到 B）、`hunter_b_near_wall.yaml`（从 2026-11-30 实车卡住的位置 (2.05, 0.86, 25°) 到 B）、`hunter_session_dcb.yaml`（像 2026-11-30 实车那样从标记连着跑 D、C、B）和 `hunter_near_goal.yaml`（从离 C 0.25–0.43 m、朝向差 17–28° 的四个位姿到 C，第 k 次用第 (k−1) mod 4 个起点；"近目标短动作"）。后三个是 2026-11-30 实车 B 的 `start_in_lethal`（规划外廓压到左长墙的格）和规划器"起点脱困"的验收（`docs/superpowers/plans/2026-11-29-uturn.md` 的"起点脱困"）。`hunter_uturn.yaml` 是 Hunter SE 的掉头。从起点标记（场地 `area_3p2x4p6_20261127` 的 `start_pose`）只发目标 D（0.31, 0.23, −177.1°），Hybrid-A* 的路径有 11–17 个换向点。仿真加了从 2026-11-28 实车记录标定的逼真度（`modules.sim2d` 的 `actuator` / `pose_error`，数值和来历写在场景文件里，`docs/superpowers/plans/2026-11-29-uturn.md` 有诊断）。它复现了实车的失败：第 1 步时的代码 8 次都到不了 D，`--ideal`（理想仿真）从标记出发约 25 s 就 `ABORTED (no_progress)`；第 2 步（换向点重规划等，`docs/superpowers/plans/2026-11-29-uturn.md`）以后逼真仿真 8/8、理想仿真 3/3。标准 L2 不受影响：它还是在理想仿真上按 A、B、C、D 的顺序跑。

```bash
python3 tools/conformance/run.py scenario tools/conformance/scenarios/hunter_uturn.yaml                 # 8 个种子
python3 tools/conformance/run.py scenario tools/conformance/scenarios/hunter_uturn.yaml --seeds 3 --ideal
python3 tools/conformance/run.py scenario tools/conformance/scenarios/hunter_uturn.yaml --require 7     # 第 2 步的目标：>= 7/8
```

- **自身点**（`docs/superpowers/plans/2026-11-29-uturn.md` 的"自身点"）：两个场景的 `sim2d` 都有 `self_points`（车尾边缘的 9 个点，每帧各以 0.7 的概率缺席，按 2026-11-29 静止时的实车激光取的）。档案的 `obstacles.self_filter_margin` 把它们滤掉；`--no-self-filter` 去掉档案的自身点过滤（仿真激光的 `scan.self_filter` 和 `pure_pursuit.json` 的 `self_filter`），复现实车的 `collision_stop` / `collision_ahead` 来回切和 `ABORTED (no_progress)`。工作目录默认名加 `_noself`。`--ideal` 连自身点一起去掉。
- **起点脱困**：`--no-start-escape` 把生成的 `hybrid_astar.json` 的 `start_escape_m` 改成 0（规划器回到以前：起点外廓压到余量就 `start_in_lethal`），复现 2026-11-30 实车的 B。工作目录默认名加 `_noescape`。
- **前视点越过段末**：`--no-carrot-extend` 把生成的 `pure_pursuit.json` 的 `carrot_extend` 改成 false（控制器回到以前：前视点停在换向点 / 终点上），复现离目标 0.2–0.5 m 时短动作来回开到 `no_progress`（`docs/superpowers/plans/2026-11-29-uturn.md` 的"近目标短动作"）。工作目录默认名加 `_noextend`。
- **后轮反馈和最后进场**（2026-12-01，`docs/superpowers/plans/2026-11-29-uturn.md` 的"近目标短动作二"）：`--no-feedback-tracking` 把生成的 `pure_pursuit.json` 的 `feedback_tracking` 改成 false（控制器回到追前视点），`--no-final-approach` 把 `hybrid_astar.json` 的 `final_approach_m` 改成 0（规划器不再经进场位姿）。两个一起用就是修之前的近目标行为。工作目录默认名加 `_nofeedback` / `_noapproach`。
- **种子和可重复性**：第 k 次的种子只固定 sim2d 的噪声（`pose_error`、`self_points` 的缺席）。dora 的时序不可重复：同周期的定时器是一个，闸门的指令比它要赶的那一拍仿真只早约 1 ms 到（控制器的 tick 也和位姿抢先后），仿真时间是墙钟、每拍间隔抖 5–10 ms，规划用时也每次不同；一条指令早一拍晚一拍，后面的换向点 / 重规划就分叉。所以同一个种子两次可以结局不同，比的是多个种子上的成功率；报告和 `summary.txt` 末尾写着这句。要逐种子可重复地比较改动，用离线闭环（Xavier `work/ng2/`：仓库的 `Sim2D` + `HybridPlanner` / `HybridCore` + `RppController`，固定规划延迟和指令延迟，同输入同输出）。
- **车型包（R3）**：`--robot`、`--site` 换掉场景文件里的车和场地（同一台车、同一个场地在包里换了名字；目标按 id 在场地里找，所以场地要有场景的目标 id）；`--package`、`--workspace` 和 `check` 一样（先比清单的版本，包先查、不准重名，生成结果和工作目录都在工作区，默认 `<工作区>/conformance/scenario_<名字>…`）。报告里 `scenario` 记实际用的车和场地，换过的另记 `file_robot` / `file_site`，另有 `package`、`workspace`。例：`run.py scenario tools/conformance/scenarios/hunter_uturn.yaml --robot agilex_hunter_se --site agilex_hunter_lab_20261127 --package <hunter-se-dora-node> --workspace <工作区>`。
- **多个起点**：`start` 可以写成位姿列表，第 k 次从第 (k−1) mod n 个出发（`hunter_near_goal.yaml`）。
- **一串目标**：`goal` 可以写成列表（`[D, C, B]`），同一个数据流里依次发，前一个 SUCCEEDED 才发下一个（每个目标的等待时间按它自己的第一条路径算），哪一个没成功这一次就到此为止。每次的汇总行是整串的（全部成功才算 SUCCEEDED，否则是失败那一个的状态和 `<目标>: <原因>`；时间、阶段、重规划相加；`dxy`、朝向是最后一个目标的），下面每个目标再一行（`s<k>.<目标>`）；`result.json` 里有 `legs`。
- 每次一个数据流 `conf-<robot_id>-scenario`，在 `<work>/run_<k>/` 下：L2 的仿真整链（sim2d、空闲的 `sim_mission`、`nav_command`（UDP 19997 / 19999）、`goal_resume`、按运动学选的规划器、`pure_pursuit`、`cmd_gate`），**不带 Studio 桥**，另加只记录的 `nodes/scenario_recorder.py`。第 k 次的 `sim2d.json` = 档案的生成结果 + 场景的 `sim2d`（`pose_error.seed = k`）。要 `dora` 和 `$DORA_NAV/build/` 里的节点，不要 Studio、不要 `vcan0`。
- 一次的过程：`nav_command` 应答 → 武装（操作端口 19997）→ 发目标 → 收到这个目标的第一条路径，按路径定等待时间：`base_s + per_m_s × 长度 + per_cusp_s × 换向点数`，最多 `cap_s`（D：7.4 m、11 个换向点 → 133 s；不用 L2 固定的 60 s）→ 目标结束（SUCCEEDED / ABORTED / CANCELED）或等待到时（取消，记 `TIMEOUT`）→ 撤防、`dora stop`。每次开始前读 Jetson 的温度，超过 90 °C 就等降到 85 °C。
- 输出：每次一行（像调查时的 `batch1.log`）：用时、结束状态和原因、最终朝向（仿真真值）、各控制阶段（`follow`、`cusp_stop`、`final_heading`、`collision_stop`……，取自 `pure_pursuit` 日志里阶段变化的时间戳）、路径的换向点数和长度、不同路径的条数、`slip`（发布位姿的运动方向和朝向之差的 RMS，0.2 s 间隔、移动 ≥ 1 cm 的样本；同一算法在 2026-11-28 实车 D 的两次记录上是 33° / 37°）；最后一行是汇总。文件：`<work>/summary.txt`、`<work>/scenario_report.json`、`<work>/run_<k>/result.json`（及 `recorder.jsonl`、节点日志）。工作目录默认 `$TMPDIR/conformance/scenario_<名字>[_ideal]`。
- 退出码：至少 `--require` 次（默认全部）SUCCEEDED 为 0，否则 1；场景文件错、环境问题为 2（和 L2 一样：节点二进制缺、有残留 `conf-*` 数据流、端口被占、场地地图不在本机）。
- 每行另有 `dxy`（终点离目标的距离，仿真真值）和 `replans`（控制器按原因数的重规划请求：`cusp`、`final_heading`）；汇总行有每次的平均重规划数。
- 场景文件的键：`scenario`、`robot`、`site`、`goal`（场地的 `test_goals` 的 id，或它们的列表）、`start`（`null` = 场地的 `start_pose`，或 `{x, y, yaw_deg}`）、`seeds`、`wait`（`base_s`、`per_m_s`、`per_cusp_s`、`cap_s`、`no_path_s`）、`sim2d`（和档案的 `modules.sim2d` 同一套校验）。

## 退出码

| 命令 | 0 | 1 | 2 |
|---|---|---|---|
| `check` | 达到了要求的等级 | 有 FAIL，或没达到 | 用法或环境问题（stderr 一行原因，不产生检查结果） |
| `selftest` | 25 个全 PASS | 有 FAIL | 用法或环境问题（没有报告） |
| `live` | 这一步 PASS | 这一步 FAIL | 被拒绝（什么也没发）、环境问题或工具内部错误；**不一定什么也没发**，见下 |
| `new_kit.py` | 写好了 | 不用 | 目标已存在、名字不合法、`--repo` 不对（什么也没写） |

退出码 2 是环境或工具问题，**不是判定**：`vcan0` 不存在或没起来、`dora` 找不到或连不上、Studio 二进制缺失、替身中途退出、探针不应答、有残留的 `conf-*` 数据流或替身进程、端口被占、L2 场地的地图文件在本机不存在（场地里多是本机绝对路径，换机器要用这台机器的场地；`sim_box_3p2x4p6` 的地图在仓库里，哪里都能用）、运行被 Ctrl-C / SIGTERM / SIGHUP 打断（清理照样做完，只有 finally 开头切换处理函数之前的几条字节码不在保护之内。清理进行中到达的这三个信号先记下，不会打断清理，清理做完以后再停止运行；`run.py` 启动时已被忽略的信号，比如 `nohup` 下的 SIGHUP、后台作业的 SIGINT，仍然忽略）。其中"替身中途退出"和"探针不应答"可能是驱动引起的（崩溃或发了坏帧）：数据流启动以后的退出码 2，原因那一行会给出底盘节点日志 `<work>/l1/out/<uuid>/log_<底盘节点>.jsonl`。

`live` 的退出码 2 不一定表示什么也没发（每种情况 stderr 都会说明）：
- `goal` 发出目标以后、交出那一次撤防之前出了工具内部错误（stderr 是 `internal error (not a verdict)`）：退出之前 `cmd_live` 的兜底已经发了那一次撤防，并在 `live.json` 记下 `L4.goal` FAIL（`backstop: true`；`live.json` 写不进去时改为在 stderr 说明）；
- `goal` 已经交出那一次撤防以后（或者目标 SUCCEEDED、被 `nav_command` 拒绝，车仍然武装）出了工具内部错误：没有兜底（撤防不会发第二次），退出 2，结果可能没有记下；
- `arm`、`estop`、`release`、`disarm` 的命令发出以后（核实或记录时）出了工具内部错误（不是环境问题）：命令已经发出，退出 2，结果可能没有记下；
- 一步的命令发出以后结果写不进 `live.json`：命令已经发出，结果没有记下。`goal` 这时要么已经发了那一次撤防，要么目标 SUCCEEDED（或被 `nav_command` 拒绝），车仍然武装；
- `disarm` 找不到 `nav_logger` 记录：撤防照发，然后退出 2（没有核实）。

## 端口和名字

| 用途 | 端口 / 名字 |
|---|---|
| L1 探针控制 | UDP 19995 |
| L2 Studio 桥 | TCP 7452，只听 `127.0.0.1`（`tcp/127.0.0.1:7452`；客户端都在本机） |
| L2 导航接口 | UDP 19999（仿真里 `nav_command` 的应用端口；车上是 9999）；TCP 17460（N2 的 Zenoh 网关，只听 `127.0.0.1`；车上默认 7460） |
| L2 `nav_command` | UDP 19997 |
| L4（实车） | UDP 9998，只有 `live` 用 |
| 绝不使用 | TCP 7450、7451，UDP 19998 |
| 数据流名 | `conf-<车>-chassis`（L1）、`conf-<robot_id>-sim`（L2）、`conf-<robot_id>-scenario`（场景）、`conf-selftest-<用例>-chassis`（自检） |

测试里底盘配置的链路参数等于档案的真实值（Tracer 的 `port: can_usb`），或者替身的 `bind.params` 没有覆盖档案 `chassis.params` 的每一个键时，拒绝运行；数据流名和运行中的 `tracer-nav` 冲突、端口被占时也拒绝。Tracer 的替身 `fake_tracer_base.py` 自己也只接受 `vcan*` 接口。

## 环境

- `dora`：在 `PATH` 里，或设 `DORA_BIN`，或 `~/.local/bin/dora`。
- `DORA_NAV`：提供 `build/` 里的节点二进制，默认就是运行这个工具的检出（它的 `build/`）。只在二进制放在别的检出里时才设（比如 Orin 上用部署好的 `~/nvme/DORA_NAV`）。Python 脚本、替身和 `render.py` 总是取自运行这个工具的仓库。
- `STUDIO_BRIDGE_DIR`：Studio 桥的构建目录（L2 要用），桥在其下，`dviz_probe` 和 `dviz_cmd` 在其下的 `examples/`。默认是 Orin 上的 `~/nvme/dora-lab/tmp/nav-bridge-target/release`，别的机器要设。

### 建立 `vcan0`

L1（Tracer 的替身）和 `selftest` 要虚拟 CAN 口。每次开机建一次，**需要 sudo，由用户或主控来做**：

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

这三条也是 `run.py` 找不到或没起来 `vcan0` 时在 stderr 给出的提示（`conflib/chassis_suite.py` 的 `VCAN_SETUP`）。

## 目录

| 路径 | 内容 |
|---|---|
| `run.py` | 入口 |
| `new_kit.py` | 脚手架 |
| `make_dataset.py`、`make_sim_map.py` | 在仿真里做 L1-loc 的数据集、用档案的建图模块建地图包（"定位在环和 L1-loc"） |
| `conflib/` | 检查、运行、报告、自检、L4 |
| `nodes/` | L1 用的 Dora 测试节点：`contract_probe.py`（代替安全门发指令并记录 `state`）、`state_monitor.py`；场景用的 `scenario_recorder.py`（只记录）；L1-loc 和仿真工具用的 `sim_tour.py`（开路点）、`loc_driver.py`（发初始位姿） |
| `selftest/minimal_tracer_driver.py` | 自检的参考驱动，带 12 种可以打开的错误（`BAD=B1`…`B12`；`B12` 收到后退指令时向前开） |
| `selftest/minimal_ackermann_driver.py`、`fake_ackermann_base.py`、`ackermann_can.py`、`ref_ackermann_default.json` | 阿克曼参考车 `robots/ref_ackermann` 的驱动、替身、协议和默认配置。**协议是自编的测试协议，不对应任何真实硬件**。驱动带 3 种可以打开的错误（`BAD=B13` 不限转向角、`B14` 倒车不限到 `max_reverse`、`B15` 收到 v = 0、w ≠ 0 时往前挪着转） |
| `templates/mission_idle.json` | L2 里空闲的定位任务 |
| `scenarios/` | `run.py scenario` 的场景文件（`hunter_uturn.yaml`） |
| `tests/` | 本工具的单元测试：`python3 -m pytest -q tools/conformance/tests tools/profile/tests` |
