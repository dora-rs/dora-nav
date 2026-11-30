# sim2d_dora

轻量 2D 运动学仿真，用来闭环测试规划 / 控制 / 安全门（Plan 7 M4，设计 §4.4）：独轮车模型（阿克曼车是单车模型）、栅格射线投射当激光、碰撞计数。默认位姿是真值（定位完美）、执行器瞬时响应；可选的逼真度见下面"逼真度"。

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

## 逼真度（可选）

配置里可以有三组（`sim2d.h` 的 `SimConfig`；档案里写在 `modules.sim2d`，见 `docs/ROBOT_PROFILE.md`）。都没有时行为和以前完全相同。

- `actuator`：`latency_s`（底盘晚这么久才收到每条指令）、`start_delay_s`（静止时要收到这么久的非零指令才动；换向时速度先降到 0，所以每次换向后也要等）、`accel` / `decel`（加速 / 减速上限，0 = 瞬时）、`steer_rate`（阿克曼：转向角速率上限，0 = 瞬时）、`steer_zero_at_stop`（阿克曼：指令 v = 0 时转向回正，Hunter 驱动就是这样）、`v_gain`（实际速度 = 指令 × 它）。差速车保持指令的 w / v。
- `pose_error`：只加在发布的 `map_base` 上，`sim_state`、碰撞和激光用真值。误差 = AR(1) 漂移（稳态标准差 `drift_xy` m（每轴）/ `drift_yaw` rad，时间常数 `tau_s`，只在车动时推进：按 |v| / 0.1 m/s，最多 1；车停着时漂移保持不变）+ 每个发布位姿的白噪声（`white_xy` / `white_yaw`）。`seed`：随机种子，同一种子和同一指令序列给出同一误差序列。
- `self_points`：车身自己的点，`points`（`base_footprint` 下的 `[x, y]`，至少 1 个）在分扇区之前加进每帧激光（高度在带内），每个点每帧以概率 `dropout`（0 ≤ p < 1，默认 0）缺席，点数像实车一样在停车阈值上下跳。用自己的随机数发生器（种子 = `pose_error.seed`），位姿误差序列不受影响。`scan.self_filter`（档案的 `obstacles.self_filter_margin` 生成，和 `cloud_to_scan` 同一个多边形）把它们滤掉，像车上的 `cloud_to_scan` 一样。
- 未知的键、负数、`v_gain` 或 `tau_s` 不大于 0、`self_points` 没有点或 `dropout` 不在 [0, 1)、`scan.self_filter` 不到 3 个顶点：加载报错。开启时节点启动时打印 `[sim2d] actuator: ...` / `[sim2d] pose error: ...` / `[sim2d] self points: ...` / `[sim2d] scan self-filter: ...`。

Hunter SE 的标定值（2026-11-28 实车记录；车尾自身点：2026-11-29）和用它的场景：`tools/conformance/scenarios/hunter_uturn.yaml`、`hunter_c_from_b.yaml`（`run.py scenario`，见 `tools/conformance/README.md`）。

## 场景节点和示例数据流

`scripts/sim_mission.py`：按场景 JSON（`SCENARIO`）依次发目标、武装安全门、替 loc_trust / loc_refine 发状态和脚本事件（丢定位、急停、沉默…），`OUT_DIR` 下记录全部收发。`config/mission_garage.json` = P (0, 1) → Q (1.5, 1.5) → P5 (0, 0)（`garage_20261121` 上用户确认的点）。

`apps/nav_sim2d.yml`：sim2d → astar_planner → pure_pursuit → cmd_gate，goal_resume 当目标入口。sim2d 读由档案生成的 `sim_gen/sim2d.json`（地图、起点 = 场地的冷启动位姿、轮廓、雷达位置、`cmd_timeout_s`，不再手写），四个导航节点也读 `sim_gen/` 里的配置。在 `apps/` 下先生成，再运行：

```bash
python3 ../tools/profile/render.py --robot tracer_mini --site garage_20261121 --configs-only --out sim_gen
dora run nav_sim2d.yml
```

地图不在场地档案写的位置时，按 `nav_sim2d.yml` 开头的说明用 `SIM2D_MAP`（和规划器的 `PLANNER_MAP`）改。`config/sim2d_garage.json`（起点 P5）只是手写的例子，`nav_sim2d.yml` 不用它。

## 测试

`ctest --test-dir build -R "Sim2D|SimConfig|SimGarage"`（`Sim2DRealism` 是逼真度的测试）（`SimGarage` 在本机没有正式图时跳过）。
