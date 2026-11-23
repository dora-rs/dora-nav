# apps/tracer — Tracer Mini 上的 Dora 导航全栈（Plan 7 M5）

一个数据流 `tracer_nav.yml` 包含全部节点：

- **定位链：** Mid-360（`livox`，MID360 格式）→ Super-LIO（`super_lio`，同时输出 `cloud_body`）→ hdl（`input_format MID360`）+ 自动重定位（`loc_refine`）+ 可信度（`loc_trust`）→ `pose_fuser`（map→base）→ `cloud_to_scan`。
- **导航链：** 目标入口 `goal_resume` → 规划 `astar_planner` → 控制 `pure_pursuit` → 安全门 `cmd_gate` → 底盘 `tracer_dora_node`。
- **命令入口：** `navcmd`（`nav_command`，只收本机 UDP）。
- **黑匣子：** `nav_logger`。

**开机不武装**：底盘只听 CAN，安全门输出零速，直到有人 `arm`。

## 前提

- Orin：雷达 `192.168.2.158` 在 `eno1`（`192.168.2.50`），底盘在 `can_usb`；DORA_NAV 已编译（`build/`）；`~/dora-lab/env.sh`（Dora 1.1）。
- 地图：`~/nvme/tracer_slam/maps/garage_20261121`（`hdl_tracer_live.json`、`loc_refine` 的 `MAP_PCD`、规划器配置里是绝对路径，换图要改这三处）。
- ROS 版自启（`superlio-loc` / `tracer-loc`）不能同时运行：同一个雷达。单元里有 `Conflicts=`，启动一方时 systemd 会停掉另一方。

## 运行

```bash
source ~/dora-lab/env.sh
bash apps/tracer/install_autostart.sh            # 装 systemd 用户单元（不 enable）；--enable 才开机自启
systemctl --user start dora-nav                  # 或手动：bash apps/tracer/autostart.sh
# 等 loc_trust 可信（日志 ~/nvme/tracer_nav/dora_logs/<时间>/trust.jsonl，status 0）
tools/tracer_ctl.py arm                          # 武装：安全门 + 底盘（底盘先检查：无故障、非遥控模式、电池 ≥ 22 V）；打印 ok 才算送到
tools/tracer_ctl.py goal 0 1.0 0 --id P          # 目标（地图坐标 m、朝向度）；新图点位 P5 (0,0) P (0,1) Q (1.5,1.5) R (3,0.5)
tools/tracer_ctl.py estop / release / disarm     # 急停（也撤防，松开后要重新 arm）/ 松开 / 撤防
tools/tracer_ctl.py initialpose X Y YAW_DEG      # 人工初始位姿（或故障注入）
systemctl --user stop dora-nav                   # 停：底盘先发零速和回待机
```

**急停的硬件手段**是遥控器切到遥控模式：底盘立即只听遥控，节点检测到 `control_mode` 3 就撤防，切回来以后要重新 `arm`。

**撤防、急停、遥控接管都会取消当前目标**（Plan 7 M5b）：
- 安全门跟着底盘撤防，发带理由的取消（`disarm` / `estop` / `chassis:rc_override` 等）；
- 目标续行节点不会再重发这个目标；
- 重新 `arm` 后车不动，要发新目标。

## 自启（`autostart.sh` / `dora-nav.service.in`）

启动步骤：
1. 和 ROS 版一样，先等时钟同步（没有 RTC 电池，开机是 1970 年，要等 NTP）。
2. 等雷达能 ping 通。
3. 等 `can_usb` 起来。
4. `dora up` + `dora start tracer_nav.yml --name tracer-nav --detach`。

ROS 自启单元在运行时拒绝启动；单元的 `Conflicts=` 也会让 systemd 停掉另一方。停止：`autostop.sh`（`dora stop --name tracer-nav` + `dora destroy`）。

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

不设置 `NAV_VIZ_BRIDGE`（或设为空）时，启动的命令和上面完全一样：`dora start tracer_nav.yml --name tracer-nav --detach`，不生成任何文件。

设置 `NAV_VIZ_BRIDGE=<dorobot-nav-bridge 二进制的路径>` 后，`autostart.sh` 用 `viz_overlay.py` 把 `viz_bridge.yml.in` 里的 `viz_bridge` 节点按文本追加到 `tracer_nav.yml` 的 `nodes` 末尾（原文件每一行原样保留），写成 `tracer_nav.viz.yml`，再 `dora start tracer_nav.viz.yml`。桥有 10 个输入（`pose`、`path`、`goal`、`goal_status`、`scan`、`cloud`、`trust`、`refine_state`、`gate_state`、`chassis`），`queue_size` 都是 2，没有输出，不影响其他节点。

- `NAV_VIZ_BRIDGE_CONFIG`（可选）：桥的配置文件。不设置时用二进制旁边的 `../../config/tracer.json`，即二进制在 `<nav-bridge>/target/release/` 时是 `<nav-bridge>/config/tracer.json`。
- **生成文件的位置：** 写在 `apps/tracer/tracer_nav.viz.yml`（已加进 `apps/tracer/.gitignore`），不写在 `out/`。Dora 以数据流 YAML 所在目录为节点的工作目录（节点 `path` 的相对路径、`args`、`env` 里的相对路径都以它为基准；日志写在 `<YAML 目录>/out/<dataflow_id>/log_<节点>.jsonl`，会话文件在 `<YAML 目录>/out/`）。放在 `out/` 里会让所有 `../../build/...` 路径失效，日志也会跑到 `out/out/`。放在 `apps/tracer/` 里路径和日志位置都和不带桥时一致，所以桥的 `NAV_VIZ_LOG_DIR` 用默认值（`<cwd>/out/<dataflow_id>/`）就是对的，不用设置。
- **失败回退：** 二进制不存在或不可执行、配置不存在、模板或 `viz_overlay.py` 缺失、python 出错，`autostart.sh` 都打印 `dora-nav: viz bridge overlay failed -- starting tracer_nav.yml without the bridge` 和原因（stderr 一行 `viz_overlay: ...`），删掉半成品，退回不带桥的 `tracer_nav.yml`。接桥失败不能让车起不来。桥自己启动出问题时也只记一行 ERROR 然后空转，不让数据流失败。
- **用 systemd 启动时：** 单元里有 `EnvironmentFile=-%h/.config/dora-nav/env`（`-` 表示文件可以不存在）。要开桥，在这个文件里写：

  ```
  NAV_VIZ_BRIDGE=/home/nvidia/nvme/dorobot-studio/runtime/nav-bridge/target/release/dorobot-nav-bridge
  ```

  改了单元模板后要重新跑 `install_autostart.sh`，再重启 `dora-nav`。
- **测试：** `cd apps/tracer && python3 -m pytest -q test_viz_overlay.py`。测试在临时目录里用 `DORA_DRYRUN=1` 跑 `autostart.sh`：跳过 ROS 单元检查、等时钟 / 雷达 / CAN、`env.sh`、`dora up`，最后把 `dora start ...` 换成 `echo dora start ...` 打印出来。只给测试用，不要在车上设。
