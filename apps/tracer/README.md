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
- ROS 版自启（`superlio-loc` / `tracer-loc`）不能同时运行：同一个雷达、同一个 CAN。

## 运行

```bash
source ~/dora-lab/env.sh
bash apps/tracer/install_autostart.sh            # 装 systemd 用户单元（不 enable）；--enable 才开机自启
systemctl --user start dora-nav                  # 或手动：bash apps/tracer/autostart.sh
# 等 loc_trust 可信（日志 ~/nvme/tracer_nav/dora_logs/<时间>/trust.jsonl，status 0）
tools/tracer_ctl.py arm                          # 武装：安全门 + 底盘（底盘先检查：无故障、非遥控模式、电池 ≥ 22 V）
tools/tracer_ctl.py goal 0 1.0 0 --id P          # 目标（地图坐标 m、朝向度）；新图点位 P5 (0,0) P (0,1) Q (1.5,1.5) R (3,0.5)
tools/tracer_ctl.py estop / release / disarm     # 急停（也撤防，松开后要重新 arm）/ 松开 / 撤防
tools/tracer_ctl.py initialpose X Y YAW_DEG      # 人工初始位姿（或故障注入）
systemctl --user stop dora-nav                   # 停：底盘先发零速和回待机
```

**急停的硬件手段**是遥控器切到遥控模式：底盘立即只听遥控，节点检测到 `control_mode` 3 就撤防，切回来以后要重新 `arm`。

## 自启（`autostart.sh` / `dora-nav.service.in`）

和 ROS 版一样，先等时钟同步（没有 RTC 电池，开机是 1970 年，要等 NTP），再等雷达能 ping 通，然后 `dora up` + `dora start tracer_nav.yml --name tracer-nav --detach`。ROS 自启单元在运行时拒绝启动。停止：`autostop.sh`（`dora stop --name tracer-nav` + `dora destroy`）。

## 实测（2026-11-21，车不动、不武装）

经 systemd 启动 3 次：
- 自动重定位发出 2.27–2.57 s，可信 4.56–4.86 s；
- 和建图终点位姿差 4.4–4.7 cm / 0.2°；
- CAN 上 0 条指令帧。
