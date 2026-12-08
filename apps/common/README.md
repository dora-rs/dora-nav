# apps/common — 所有车共用的开机脚本和导航数据流附件

这里是所有车共用的：`autostart.sh` / `autostop.sh`（开机启动和停止）、`wait_clock.sh`、`install_autostart.sh` 和 `dora-nav.service.in`（按生成结果写 systemd 用户单元）、`viz_overlay.py` / `viz_bridge.yml.in`（可选的 Studio 桥）、`daemon_overlay.py`（档案写了 `dora.zenoh_real_time_queue` 时，`autostart.sh` 用它检查运行中的 Dora daemon 带着生成的 zenoh overlay，见 `docs/ROBOT_PROFILE.md`"开机"；测试 `test_daemon_overlay.py`）、`nav_logger.py`（黑匣子）、`test_viz_overlay.py`（它们的测试）。每台车的生成结果在 `apps/<apps_dir>/`（`apps/tracer/`、`apps/hunter/` …）。

- 环境：`ROBOT`、`SITE`、`NAV_APPS_DIR`（档案的 `apps_dir`）必须给，`NAV_ENV_SH` 可选（默认 `$HOME/dora-lab/env.sh`）。单元由 `install_autostart.sh <apps_dir>` 写好 `NAV_APPS_DIR`；`ROBOT`、`SITE` 写在 `~/.config/dora-nav/env`。
- `apps/tracer/autostart.sh`、`autostop.sh`、`install_autostart.sh` 是 Tracer 的包装（默认 `tracer_mini` + `garage_20261121`），Orin 上已装的单元用这两个路径。
- 没有 systemd 的地方（Xavier 的 `dnx` 容器）：等时钟只看年份；单元换成宿主机自己的服务，用 `docker exec` 带同样的环境运行这里的 `autostart.sh` / `autostop.sh`。
- Hunter SE（Xavier）：`ROBOT=hunter_se SITE=area_3p2x4p6_20261127 NAV_APPS_DIR=hunter NAV_ENV_SH=/home/demo/dora_nav_x/scripts/env.sh bash apps/common/autostart.sh`（在容器里）。容器里没有 `ping` 和 `ip`：`autostart.sh` 跳过等雷达（stderr 说一声，雷达驱动自己等数据），链路是否 UP 从 `/sys/class/net/<链路>/flags` 读。
- **从工作区启动（车型包，R2）：** 另给 `NAV_WORKSPACE=<工作区>`（绝对路径），需要时再给 `NAV_PACKAGE=<车型包>`（几个包用 `:` 隔开，按顺序查找，例如 2D Tracer 的 `<车型包>:<雷达包>:<定位包>`）。生成用 `render.py --workspace <工作区> [--package <包>]...`，结果在 `<工作区>/apps/<apps_dir>/`（节点路径是绝对路径），从那里启动；`autostop.sh` 带同样的 `NAV_WORKSPACE` 读那里的 `.started_name`。只给 `NAV_PACKAGE` 不给 `NAV_WORKSPACE`、路径不是绝对路径或有空格等字符（`NAV_PACKAGE` 的每一项，空项也算）、包里没有 `dora_nav_package.yaml`、同一个包写两次：退出码 2，不启动。包的清单版本不合：生成失败，没有上一次好的结果就不启动（退出码 1）。单元：`install_autostart.sh <apps_dir> --workspace <工作区> [--package <包>]... [--enable]`，单元里多两行 `Environment=NAV_WORKSPACE=…`、`NAV_PACKAGE=…`（几个 `--package` 按顺序用 `:` 连成一行）；不带 `--workspace` 写出的单元和以前逐字节相同。
- **回滚（工作区 → 树内）：** `systemctl --user stop dora-nav`（按工作区停）→ `install_autostart.sh <apps_dir>`（不带 `--workspace`）→ 确认 `~/.config/dora-nav/env` 里没有 `NAV_WORKSPACE`、`NAV_PACKAGE`（`EnvironmentFile=` 的值优先于单元里的 `Environment=`）→ `systemctl --user start dora-nav`。反过来同理。数据流名来自档案，两边相同，所以先重装单元、后停也能停掉同一个数据流。测试：`test_viz_overlay.py` 的 `test_rollback_from_the_workspace_to_the_tree`、`test_the_unit_for_a_workspace_and_back`。

下面以 Tracer Mini（Orin）为例写运行手册，原样适用于别的车：把档案、场地、`apps/tracer/` 换成那台车的。

## 例子：Tracer Mini 上的 Dora 导航全栈（Plan 7 M5）

一个数据流包含全部节点。数据流和各节点的配置都由机器人档案 `robots/tracer_mini/robot.yaml` 和场地档案 `sites/garage_20261121/site.yaml` 生成（`tools/profile/render.py`，见 `docs/ROBOT_PROFILE.md`）：数据流是 `apps/tracer/tracer-nav.gen.yml`，节点配置在 `apps/tracer/gen/`，都不进版本库，`autostart.sh` 每次启动前重新生成。档案化以前手写的 `tracer_nav.yml` 和各 `*_tracer.*` 配置现在只在 `tests/golden/tracer_mini/`，供一致性测试用。

- **定位链：** Mid-360（`livox`，MID360 格式）→ Super-LIO（`super_lio`，同时输出 `cloud_body`）→ hdl（`input_format MID360`）+ 自动重定位（`loc_refine`）+ 可信度（`loc_trust`）→ `pose_fuser`（map→base）→ `cloud_to_scan`。
- **导航链：** 目标入口 `goal_resume` → 规划 `astar_planner` → 控制 `pure_pursuit` → 安全门 `cmd_gate` → 底盘 `tracer_dora_node`。
- **命令入口：** `navcmd`（`nav_command`，只收本机 UDP）。
- **黑匣子：** `nav_logger`。

**开机不武装**：底盘只听 CAN，安全门输出零速，直到有人 `arm`。

## 前提

- Orin：雷达 `192.168.2.158` 在 `eno1`（`192.168.2.50`），底盘在 `can_usb`；DORA_NAV 已编译（`build/`）；`~/dora-lab/env.sh`（Dora 1.1）。
- 地图：`~/nvme/tracer_slam/maps/garage_20261121`，只写在场地档案 `sites/garage_20261121/site.yaml` 里（绝对路径）；hdl、`loc_refine` 的 `MAP_PCD`、规划器、桥节点的地图都由它生成。换图：新建一个场地档案，在 `~/.config/dora-nav/env` 里写 `SITE=<场地>`。
- 车的物理量（轮廓、雷达安装、限速、CAN 口、雷达 IP）只写在 `robots/tracer_mini/robot.yaml` 里。
- ROS 版自启（`superlio-loc` / `tracer-loc`）不能同时运行：同一个雷达。单元里有 `Conflicts=`，启动一方时 systemd 会停掉另一方。

## 运行

```bash
source ~/dora-lab/env.sh
bash apps/tracer/install_autostart.sh            # 装 systemd 用户单元（不 enable）；--enable 才开机自启
systemctl --user start dora-nav                  # 或手动：bash apps/tracer/autostart.sh
# 等 loc_trust 可信（日志 ~/nvme/<robot_id>_nav/dora_logs/<时间>/trust.jsonl，Tracer 是 tracer_nav；status 0）
tools/nav_ctl.py arm                             # 武装：安全门 + 底盘（底盘先检查：无故障、非遥控模式、电池 ≥ 22 V）；打印 ok 才算送到
tools/nav_ctl.py goal 0 1.0 0 --id P             # 目标（地图坐标 m、朝向度）；新图点位 P5 (0,0) P (0,1) Q (1.5,1.5) R (3,0.5)
tools/nav_ctl.py estop / release / disarm        # 急停（也撤防，松开后要重新 arm）/ 松开 / 撤防
tools/nav_ctl.py initialpose X Y YAW_DEG         # 人工初始位姿（或故障注入）
systemctl --user stop dora-nav                   # 停：底盘先发零速和回待机
```

**急停的硬件手段**是遥控器切到遥控模式：底盘立即只听遥控，节点检测到 `control_mode` 3 就撤防，切回来以后要重新 `arm`。

**撤防、急停、遥控接管都会取消当前目标**（Plan 7 M5b）：
- 安全门跟着底盘撤防，发带理由的取消（`disarm` / `estop` / `chassis:rc_override` 等）；
- 目标续行节点不会再重发这个目标；
- 重新 `arm` 后车不动，要发新目标。

## 自启（`autostart.sh` / `dora-nav.service.in`）

档案由环境变量选：`ROBOT`（默认 `tracer_mini`）、`SITE`（默认 `garage_20261121`），可以写在 `~/.config/dora-nav/env` 里（单元的 `EnvironmentFile=`）。不写就是 Tracer 和车库，和档案化以前启动的完全一样：同一个数据流名 `tracer-nav`、同样 14 个节点（带桥 15 个）、同样的等待和拒绝条件。

启动步骤：
1. **生成：** `timeout -k 5 60 python3 tools/profile/render.py --robot $ROBOT --site $SITE`，写 `tracer-nav.gen.yml` 和 `gen/`（节点配置、`bridge.json`、`bringup.env`），成功时打印一行，含 render id。60 s 没结束（SIGTERM，5 s 后 SIGKILL）按生成失败处理，原因是 `render.py timed out after 60 s`。
2. **读 `gen/bringup.env`：** 数据流名和文件（`DATAFLOW_NAME`、`DATAFLOW_FILE`）、底盘节点（`CHASSIS_NODE`）、要等的雷达（`WAIT_PING`）和链路（`WAIT_LINK`）、要拒绝的用户单元（`CONFLICTING_USER_UNITS`）。`autostart.sh` 里不再写这些值。Tracer 是 `192.168.2.158`、`can_usb`、`superlio-loc tracer-loc`。
3. `CONFLICTING_USER_UNITS` 里有单元在运行就拒绝启动（ROS 版自启，同一个雷达和底盘），退出码 1。
4. 和 ROS 版一样，先等时钟同步（没有 RTC 电池，开机是 1970 年，要等 NTP）。
5. 等 `WAIT_PING` 里的雷达能 ping 通，等 `WAIT_LINK` 里的链路（`can_usb`）起来。
6. `dora up`；把数据流名写进 `apps/tracer/.started_name`（不进版本库，给 `autostop.sh` 用）；`dora start tracer-nav.gen.yml --name tracer-nav --detach`（带桥时见下面"可视化桥"）。

**生成失败时**（档案写错、PyYAML 坏了、超时等）：
- 上次成功生成的结果还在，而且完整、对得上，就用它启动，stderr 打印 `dora-nav: profile render failed (<render.py 的出错行>) -- using the last good render <RENDER_ID> for <档案>/<场地> (file time <gen/bringup.env 的修改时间>, may predate NTP)`。开机时多半还没对时（没有 RTC 电池），那次生成的文件时间可能不对，以 render id 为准。
- "完整、对得上"指：`gen/bringup.env` 和它写的数据流文件都在；`bringup.env` 的 `RENDER_ID` 等于数据流开头 `# render id:` 的值（`render.py` 先换数据流、最后换 `bringup.env`，两个不等说明上次生成中途断了）；数据流第一行写的是 `robots/$ROBOT` + `sites/$SITE` 生成的（换了档案或场地、新的又生成失败时，不拿别的车或别的场地的结果启动）。
- 否则打印 `dora-nav: profile render failed (...) -- no usable last good render (<原因>): not starting`，退出码 1，不启动任何数据流，和以前配置错时一样。
- 生成成功、但 `apps/tracer/` 里的结果不是这次生成的（档案的 `apps_dir` 不是 `tracer`，生成到了别的目录）：也退出码 1，不启动。

ROS 自启单元在运行时拒绝启动；单元的 `Conflicts=` 也会让 systemd 停掉另一方。`Conflicts=` 由 `install_autostart.sh` 按生成结果的 `bringup.conflicting_user_units` 写（Tracer：`superlio-loc.service tracer-loc.service`）；改了这一项要重新生成、重新装单元。

**停止：** `autostop.sh`（单元的 ExecStop）读 `<app 目录>/.started_name`，`dora stop --name <记录的名字> --grace-duration 10s`，再 `dora destroy`。记录不在、读不了或不是一个只含字母、数字、`_`、`-` 的名字时，停 `gen/bringup.env` 里的 `DATAFLOW_NAME`（stderr：`using <名字> from ...`），那个也没有才停 `tracer-nav`（`falling back to tracer-nav`）。之前的任何错误都不会让它跳过 `dora destroy`。

**换参数：** 改档案（`robots/tracer_mini/robot.yaml` 的 `modules:` 只放调参），再 `systemctl --user restart dora-nav`（重新生成）。不要改 `gen/` 里的文件：下次启动会被覆盖。想先手动生成看看结果，在车上一定带 `--env-file ~/.config/dora-nav/env`：`python3 tools/profile/render.py --robot tracer_mini --site garage_20261121 --env-file ~/.config/dora-nav/env`。不带的话 `gen/bridge.json` 会写成 `goal_enabled: false`，到下次 `dora-nav` 启动重新生成之前，用它启动的桥都关着 Studio 的目标和初始位姿命令。`--configs-only` 不带 `--out` 也写的是这里正在用的 `gen/`；只想看结果就加 `--out /tmp/<目录>`。

数据流里 `navcmd` 和 `tracer` 配了 `restart_policy: on-failure`，有退避。底盘节点重启后是撤防状态；命令入口崩溃时，底盘收到 NodeFailed 就撤防。

已知限制：`dora destroy` 也会关掉手动 `dora up` 起的守护进程。另外单元是 oneshot，数据流挂了单元仍显示 active，看状态要用 `dora list` 或黑匣子。

## 实测（2026-11-21，车不动、不武装）

经 systemd 启动 3 次：
- 自动重定位发出 2.27–2.57 s，可信 4.56–4.86 s；
- 和建图终点位姿差 4.4–4.7 cm / 0.2°；
- CAN 上 0 条指令帧。

## 实车验收（2026-11-21，新正式图 `garage_20261121`，每次动车用户说 go）

| 项 | 结果 |
|---|---|
| 未武装 | CAN 上 0 条指令帧，控制模式不变 |
| 武装 / 撤防 | 一条 `0x421#01` + 50 Hz 速度帧；撤防：0.5 s 零速 → `0x421#00` → 控制模式 0 |
| 正常停止 / 强杀 | `systemctl stop`：57 ms 后零速 + 回待机；`kill -9`：最后一条是零速，底盘停在控制模式 1、不动 |
| 第一次动车 | 正前方 0.5 m：1.7 cm |
| P → Q → P5 | 2.5 / 2.5 / 1.6 cm、朝向 ≤ 6°，56 s（ROS 3.0 / 0.7 / 2.7 cm） |
| 遥控急停 | 节点 0.01 s 撤防；底盘 0.3 s 内停（0.2 m/s 时固件自己的减速）；切回后保持撤防 |
| 丢定位并续行（+0.5 m / +30°） | 0.12 s 零速，2.1 s 取消，6.0 s 恢复可信，7.1 s 续行，到达 R：1.4 cm |
| 软件停车（0.2 m/s，2026-11-22） | `estop` / `disarm`：0.16 s 零速，底盘 0.54–0.57 s 停住，滑行约 8 cm；`systemctl stop`：0.06 s 零速，0.42 s 停住，滑行约 5 cm。三种都是 0.5 s 零速后回待机 |
| 撤防即取消（M5b，2026-11-22） | 行驶中 `disarm`：0.17 s 目标 CANCELED(`disarm`)；遥控接管：0.10 s CANCELED(`chassis:rc_override`)；都不重发，再 `arm` 车不动（5 s 内 0 条非零速度帧）；新目标 P5 2.0 cm |
| 真断电重启（开机自启，2026-11-22） | 上电后 33.4 s 数据流启动（含等对时、雷达、CAN），41.5 s 可信，和断电前位姿差 0.8 cm；开机全程底盘未武装，指令帧 0 条 |
| 拔 CAN 线（武装、零速，2026-11-22） | 插回瞬间适配器补发 21 条排队帧；底盘回来 4 ms 后节点补发回待机，控制模式回到 0 |

`systemctl --user stop dora-nav` 约 1.5 s 返回。以前要约 10 s：雷达驱动收到 Stop 后进程不退出，要等宽限期满被强制结束，2026-11-22 已修。

## 可视化桥（可选，`NAV_VIZ_BRIDGE`）

不设置 `NAV_VIZ_BRIDGE`（或设为空）时，启动的命令和上面完全一样：`dora start tracer-nav.gen.yml --name tracer-nav --detach`，除了生成的数据流和 `gen/` 不再生成别的文件。

设置 `NAV_VIZ_BRIDGE=<dorobot-nav-bridge 二进制的路径>` 后，`autostart.sh` 用 `viz_overlay.py` 把 `viz_bridge.yml.in` 里的 `viz_bridge` 节点按文本追加到生成的 `tracer-nav.gen.yml` 的 `nodes` 末尾（原文件每一行原样保留），写成 `<数据流名>.viz.yml`，即 `tracer-nav.viz.yml`（档案化以前叫 `tracer_nav.viz.yml`），再 `dora start tracer-nav.viz.yml`。桥有 11 个输入（`pose`、`path`、`goal`、`goal_status`、`scan`、`cloud`、`trust`、`refine_state`、`gate_state`、`chassis`、`costmap`），`queue_size` 都是 2，没有输出，不影响其他节点。模板里底盘输入写成 `@CHASSIS@/state`，由 `bringup.env` 的 `CHASSIS_NODE`（档案的 `chassis.node_id`，Tracer 是 `tracer`）填入。

- 桥的配置：生成的 `gen/bridge.json`（机器人编号、轮廓、地图、模型都来自档案；命令通道只在 env 文件里有 `NAV_VIZ_CMD_GOAL_ENABLED=1` 时打开）。**不要再设置 `NAV_VIZ_BRIDGE_CONFIG`**：设置了它仍然优先于 `gen/bridge.json`（兼容档案化以前装在 `<nav-bridge>/tracer.json` 的配置，那份没有模型，命令通道要手改），所以部署时要从 env 文件里删掉这一行。
- **生成文件的位置：** 写在 `apps/tracer/tracer-nav.viz.yml`（顶层 `.gitignore` 的 `apps/*/*.viz.yml`，旧名在 `apps/tracer/.gitignore`），不写在 `out/`。Dora 以数据流 YAML 所在目录为节点的工作目录（节点 `path` 的相对路径、`args`、`env` 里的相对路径都以它为基准；日志写在 `<YAML 目录>/out/<dataflow_id>/log_<节点>.jsonl`，会话文件在 `<YAML 目录>/out/`）。放在 `out/` 里会让所有 `../../build/...` 路径失效，日志也会跑到 `out/out/`。放在 `apps/tracer/` 里路径和日志位置都和不带桥时一致，所以桥的 `NAV_VIZ_LOG_DIR` 用默认值（`<cwd>/out/<dataflow_id>/`）就是对的，不用设置。
- **能保证什么：** 接桥失败不能让车起不来。但 Dora 1.1 有两种情况会让整个数据流起不来，桥自己管不了：数据流里有一个输入引用了不存在的 `节点/输出`，Dora 整个拒绝；有一个节点在连上 Dora 之前就退出（不管退出码，也包括二进制不存在或不能执行），同一批启动的所有节点初始化都失败。所以分三道关，每一道失败都在 stderr 打一行原因，然后启动不带桥的 `tracer-nav.gen.yml`：
  1. **`viz_overlay.py` 生成之前检查**（失败打印 `dora-nav: viz bridge overlay failed -- starting tracer-nav.gen.yml without the bridge` 和一行 `viz_overlay: <原因>`，删掉半成品）：`CHASSIS_NODE` 要有，而且是节点名；桥的 11 个输入源都必须是 `tracer-nav.gen.yml` 里某个节点真有的输出（`dora/` 定时器除外）；替换进去的二进制、配置和数据流路径只能用字母、数字和 `_./+,:=%~-`（有空格、引号、反斜杠会被 Dora 拆成多个参数）；二进制、配置要存在；`<桥> --help` 要在 5 s 内退出 0 并打印桥的用法（不存在、不能执行、缺动态库、不是桥都会被挡住）。另外模板或 `viz_overlay.py` 缺失、没有 PyYAML、python 出错也回退。
  2. **`dora start tracer-nav.viz.yml` 不再用 `exec`**：返回非 0 就打印 `dora start tracer-nav.viz.yml failed` 并回退。
  3. **等它真的起来**：`dora start --detach` 在节点都连上 Dora 之前就返回，所以之后最多等 `NAV_VIZ_START_WAIT` 秒（默认 20），每秒 `dora list` 一次，要同时满足：`tracer-nav` 是 `Running`、节点数等于生成文件的节点数（现在 14 + 1 = 15）、桥的 Dora 日志 `out/<uuid>/log_viz_bridge.jsonl` 里有 `nav-bridge: started by Dora`（桥连上 Dora 后打印的第一行；Dora 只有在所有节点都订阅上之后才让它返回；2026-11-23 以前编译的桥第一行是 `nav-bridge: robot ...`，同样认）。`tracer-nav` 不再是 `Running`（失败、结束或不见了）就立刻回退；到时间还没满足也回退。回退时先 `dora stop --name tracer-nav --grace-duration 10s`（错误忽略），等它不再 `Running`（最多 15 s），再启动不带桥的数据流。

  过了这三关以后，桥自己（参数不对、配置坏了、端口被占、Zenoh 出错）只在它的 Dora 日志里记一行 `nav-bridge: ERROR: ...` 然后空转到 Stop、退出码 0，不让数据流失败。
- **安装：** 不要直接用开发目录 `target/release` 里的二进制（在那里重新编译会改掉正在运行的文件）。在 dorobot-studio 里用 `runtime/nav-bridge/install.sh <目录> [<二进制>]` 装一份（先写临时文件再改名替换，正在运行的那份不受影响），它会打印要写进 env 文件的行。推荐目录 `/home/nvidia/nvme/dora-lab/opt/nav-bridge`。以前的 `install.sh` 还会打印一行 `NAV_VIZ_BRIDGE_CONFIG=...`：不要照抄。
- **用 systemd 启动时：** 单元里有 `EnvironmentFile=-%h/.config/dora-nav/env`（`-` 表示文件可以不存在）。要开桥，在这个文件里写：

  ```
  NAV_VIZ_BRIDGE=/home/nvidia/nvme/dora-lab/opt/nav-bridge/dorobot-nav-bridge
  NAV_VIZ_CMD_GOAL_ENABLED=1
  ROBOT=tracer_mini
  SITE=garage_20261121
  ```

  - `NAV_VIZ_CMD_GOAL_ENABLED=1` 打开 Studio 的目标和初始位姿命令（E-STOP、撤防不受它影响），值必须正好是 `1`，别的值（`true`、`yes`）都算关。另外要有令牌文件 `~/.config/dviz/cmd_token`（600），桥启动时打印 `nav-bridge: goal/initialpose commands enabled` 才算开了。
  - `ROBOT=`、`SITE=` 可以不写，默认就是这两个值。
  - 不写 `NAV_VIZ_BRIDGE_CONFIG`（见上）。

  改了单元模板后要重新跑 `install_autostart.sh`，再重启 `dora-nav`。接了桥以后单元启动会多等最多约 20 s（等桥起来）。
- **测试：** `cd apps/common && python3 -m pytest -q test_viz_overlay.py`。测试在临时目录 `<tmp>/repo/apps/`（`common/` 放这里的脚本，`tracer/` 放 Tracer 的包装）里用 `DORA_DRYRUN=1` 跑 `autostart.sh` 和 `autostop.sh`：生成改成调用 `NAV_PROFILE_RENDER`（测试的 render.py 桩：拷入一份真实生成的结果、报错，或者挂住；这份结果由真的 render.py 在另一个临时仓库副本里生成），限时可以用 `NAV_PROFILE_RENDER_TIMEOUT` 改短（只在干跑时有效），跳过单元检查、等时钟 / 雷达 / 链路、`env.sh`、`dora up`（只打印一行被跳过的内容，含 `bringup.env` 里的值），所有 `dora` 命令改成调用 `DORA_DRYRUN_DORA`（测试的记录桩）。两个桩没设就拒绝运行（`autostop.sh` 要 `DORA_DRYRUN_DORA`，也不读 `env.sh`），所以干跑碰不到真的 dora，也不会改写仓库里的 `gen/`；`NAV_PROFILE_RENDER`、`NAV_PROFILE_RENDER_TIMEOUT` 不带 `DORA_DRYRUN=1` 时不起作用。测试还把 `dora`、`systemctl`、`timedatectl`、`ping`、`ip` 的桩放在 `PATH` 最前面、`HOME` 指向临时目录（不读 `~/dora-lab/env.sh`），并检查桩记下的每一次调用。只给测试用，不要在车上设。
