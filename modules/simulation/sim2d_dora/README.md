# sim2d_dora

轻量 2D 运动学仿真，用来闭环测试规划 / 控制 / 安全门（Plan 7 M4，设计 §4.4）：独轮车模型、栅格射线投射当激光、碰撞计数。位姿是真值（定位完美）。

- 世界 = 地图的占用格（取格心当障碍点）− 和 `clear_polygons` / `clear_discs` 有重叠的格 + 按时间或按接近距离出现的箱子（`boxes`，`trigger_dist` > 0 时车第一次靠近到这个距离才出现）。
- 碰撞 = 有障碍点严格落在车体轮廓内（按步数累计）；`clearance` = 障碍点到轮廓的最近距离。
- 扫描从雷达位置（base 前 0.03 m）投射，再按 base_footprint 极坐标分格（与 `cloud_to_scan` 相同）。
- 指令超过 0.5 s 没更新就停（同底盘）。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `cmd_vel` | 输入 | `{"linear":{"x"},"angular":{"z"}}`（安全门的输出） |
| `tick` | 输入 | `dora/timer/millis/50`，每 tick 积分一步 |
| `map_base` | 输出 | 与 pose_fuser 相同的 Odometry JSON（map 系，带 v / w） |
| `scan` | 输出 | LaserScan 二进制，每 2 个 tick |
| `sim_state` | 输出 | `{"timestamp","x","y","yaw","v","w","collisions","clearance","min_clearance"}` |

配置：`argv[1]` 或环境变量 `SIM2D_CONFIG`，`SIM2D_MAP` 覆盖地图路径。平时给的是档案生成的 `sim2d.json`（`apps/<apps_dir>/gen/` 或 `--out` 的目录）。都不给时读中性的 `config/sim2d_default.json`，它没有地图，节点报错退出（以前默认读 Tracer 的 `sim2d_garage.json`）。手写的 `sim2d_garage.json` 是 Tracer 的例子（单元测试读它），用正式图 `garage_20261121`（2026-11-21 晚重建：用户整理了车库，通道都 ≥ 1 m），起点 = 建图起点 = P5 (0, 0, 0)，地图原样当世界、不清任何区域。（旧图 `garage_20261105` 在 P5 一带有建图后挪走的东西，当时要在实车停过的位姿处清掉半径 0.51 m 的圆，见 M4 验证文档。）

## 场景节点和示例数据流

`scripts/sim_mission.py`：按场景 JSON（`SCENARIO`）依次发目标、武装安全门、替 loc_trust / loc_refine 发状态和脚本事件（丢定位、急停、沉默…），`OUT_DIR` 下记录全部收发。`config/mission_garage.json` = P (0, 1) → Q (1.5, 1.5) → P5 (0, 0)（`garage_20261121` 上用户确认的点）。

`apps/nav_sim2d.yml`：sim2d → astar_planner → pure_pursuit → cmd_gate，goal_resume 当目标入口。sim2d 读由档案生成的 `sim_gen/sim2d.json`（地图、起点 = 场地的冷启动位姿、轮廓、雷达位置、`cmd_timeout_s`，不再手写），四个导航节点也读 `sim_gen/` 里的配置。在 `apps/` 下先生成，再运行：

```bash
python3 ../tools/profile/render.py --robot tracer_mini --site garage_20261121 --configs-only --out sim_gen
dora run nav_sim2d.yml
```

地图不在场地档案写的位置时，按 `nav_sim2d.yml` 开头的说明用 `SIM2D_MAP`（和规划器的 `PLANNER_MAP`）改。`config/sim2d_garage.json`（起点 P5）只是手写的例子，`nav_sim2d.yml` 不用它。

## 测试

`ctest --test-dir build -R "Sim2D|SimConfig|SimGarage"`（`SimGarage` 在本机没有正式图时跳过）。
