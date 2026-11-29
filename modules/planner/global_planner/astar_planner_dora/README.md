# astar_planner_dora

全局规划：在 `nav_costmap` 代价地图上做 A*，代价按 Nav2 NavFn（代价 ≥ 253 不能走；每步 = 步长 ×（50 + 0.8 × 代价）；8 邻接不切角）。Plan 7 M4 重写了内部，节点名和输入不变。

- 车体轮廓膨胀（内切半径以内不能走，0.55 m 内按 `cost_scaling` 衰减）；`unknown_is_lethal` 时未知区不能走。
- 扫描障碍层（`scan` 输入）+ 按 `replan_period_s` 重规划；规划失败先清扫描障碍、再试一次（Nav2 的“清代价地图后重规划”），还不行才发错误路径（带原因：`start_off_map`、`start_in_lethal`、`start_blocked`、`goal_off_map`、`goal_blocked`、`no_path`）。
- 目标被挡时在 `goal_tolerance` 内找最近能走的格；起点被挡（在内切带 / 未知区里，但不在障碍格上）时也一样先挪到最近能走的格（旧节点的行为），压在障碍格上报 `start_in_lethal`；路径从精确起点到精确目标，按 `resample_m` 重采样，不做视线捷径（捷径不看代价，会贴墙）。
- 净空带（不是 Nav2 的）：离障碍小于 `clearance_radius` 的格，每步多 `clearance_penalty`。Tracer 0.35 m / 1000：碰撞停车区侧向够到 0.30 m 而且没有恢复动作，路径离障碍太近车就会停住；有余地时路径会让开 0.35 m。
- 目标先于位姿到达时，收到第一个位姿就规划（旧节点会一直不规划）；取消或目标结束（`goal_status`）后停止重规划。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `pose` | 输入 | pose_fuser `map_base` 或 hdl 位姿 JSON |
| `goal` | 输入 | `{"id"?,"x","y",...}` |
| `cancel` | 输入 | 安全门的取消 |
| `goal_status` | 输入 | 控制器的目标状态（可选） |
| `scan` | 输入 | LaserScan 二进制（可选，障碍层） |
| `tick` | 输入 | 定时器（可选；没有时每个输入事件后检查要不要规划） |
| `costmap` | 输出 | 全局代价地图（静态 + 激光障碍 + 膨胀），二进制小端：32 字节头（f64 stamp、u32 width、u32 height、f32 resolution、f32 origin_x、f32 origin_y、f32 origin_yaw = 0）+ width×height 个 u8 Nav2 代价，第 0 行是 y 最小的一行。有变化时最多 1 Hz，另每 5 s 补发（详见 `msg/README.md`） |
| `path` | 输出 | `{"header":{"timestamp","seq","frame_id":"map"},"goal_id","poses":[{"x","y"}],"error",("reason")}` |

## 参数

`argv[1]` = JSON。`config/astar_planner_config.json`（默认）= 旧节点的行为：地图 `../maps/pgm/map.yaml`、0.2 m 膨胀、未知可走、每个目标规划一次。车上用的是由机器人档案生成的 `apps/<apps_dir>/gen/astar_planner.json`（Tracer 以前手写的 `astar_planner_tracer.json` 在 `tests/golden/tracer_mini/`；superlio_bringup `nav2_tracer_map.yaml`：轮廓多边形、膨胀 0.55、`cost_scaling` 3.0、容差 0.3 m、未知不可走、障碍层 3.5 / 4.0 m、1 Hz 重规划）+ 净空带；环境变量 `PLANNER_MAP` 覆盖地图路径。

## 测试

`ctest --test-dir build -R "Astar\.|PlannerCore|PlannerConfig|PlannerGarage"`。
