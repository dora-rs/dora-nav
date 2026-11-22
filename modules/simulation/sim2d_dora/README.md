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

配置：`argv[1]` 或环境变量 `SIM2D_CONFIG`（默认 `config/sim2d_garage.json`），`SIM2D_MAP` 覆盖地图路径。`sim2d_garage.json` 用正式图 `garage_20261105`，在起点和 ROS 版实车 11-07 停过的 P / Q / P5 位姿处清掉半径 0.51 m 的圆（碰撞停车区原地转一圈扫过的范围）：11-05 的地图里 P5 一带有当时在场、后来不在的东西，ROS 版实车在这些位姿原地转向时碰撞监控从没停车。

## 场景节点和示例数据流

`scripts/sim_mission.py`：按场景 JSON（`SCENARIO`）依次发目标、武装安全门、替 loc_trust / loc_refine 发状态和脚本事件（丢定位、急停、沉默…），`OUT_DIR` 下记录全部收发。`config/mission_garage.json` = P → Q → P5。

`apps/nav_sim2d.yml`：sim2d → astar_planner → pure_pursuit → cmd_gate，goal_resume 当目标入口。在 `apps/` 下 `dora run nav_sim2d.yml`（先按本机改地图路径）。

## 测试

`ctest --test-dir build -R "Sim2D|SimConfig|SimGarage"`（`SimGarage` 在本机没有正式图时跳过）。
