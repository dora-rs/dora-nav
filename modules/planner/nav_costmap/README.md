# nav_costmap

规划、控制、2D 仿真共用的小库，外加一个点云转激光节点（Plan 7 M4）：

- `OccupancyGrid` / `loadMapYaml`：map_server 格式（P5 pgm + yaml），三值：`p = (255 − v)/255`，`p > occupied_thresh` 占用、`p < free_thresh` 空闲、其余未知；第 0 行在 y 最小处。
- `Footprint`：车体轮廓多边形（内切 / 外接半径、点在轮廓内、到轮廓的距离）。
- `Costmap2D`：Nav2 的代价语义（0 空闲、1–252 膨胀、253 内切、254 致命、255 未知）；膨胀 `252·exp(−s·(d − r_in))`；扫描障碍层：命中点标致命、射线经过的格清掉以前的标记（不清静态图）、无回波（inf）不清除。
- `LaserScan` 二进制格式（小端）：`f64 stamp, f32 angle_min, f32 angle_increment, f32 range_min, f32 range_max, u32 n, n×f32`；base_footprint 系，角度 0 = +x、逆时针，无回波 = +inf。
- `cloudToScan`：pointcloud_to_laserscan 的语义（高度带内、距离范围内、每个角度格取最近点）。

## cloud_to_scan_dora_node

| id | 方向 | 内容 |
|---|---|---|
| `cloud` | 输入 | XYZI `[f64 stamp][u32 n][n×(x,y,z,i) f32]`，base_footprint 系（super_lio_dora 的 `cloud_body`） |
| `scan` | 输出 | LaserScan 二进制，同时间戳 |

参数：可选 `argv[1]` JSON（`z_min`、`z_max`、`range_min`、`range_max`、`angle_min`、`angle_max`、`increment`、`self_filter`），默认就是 Tracer 值（superlio_bringup `scan_tracer.yaml`：0.10–0.60 m、0.15–8 m、±π、0.00873 rad）。基准包实测：每帧约 600 个有效点，端点全部落在 `garage_dev_121829` 的墙上（0.10 m 内 100%）。

`self_filter`（可选，`[[x, y]..]`，至少 3 个顶点，base_footprint 系）：**自身点过滤**，严格落在这个多边形里的点是车身自己，在分扇区之前丢掉（所以这个扇区保留多边形外最近的点）。`tools/profile` 只在档案写了 `obstacles.self_filter_margin` 时生成它（= `base.footprint` 外扩这么多，见 `docs/ROBOT_PROFILE.md`）；没有这个键时行为和以前完全相同。启动时打印 `self-filter polygon of N vertices` 或 `no self-filter`。来历：Hunter SE 静止时每帧有 1–6 个车尾的点（x −0.13…−0.19 m），落在停车区里，`pure_pursuit` 在 `collision_stop` / `collision_ahead` 之间来回切，目标 `ABORTED no_progress`（`docs/superpowers/plans/2026-11-29-uturn.md` 的"自身点"）。

## 测试

`ctest --test-dir build -R "^Map\.|Footprint|Costmap|Scan\."`。
