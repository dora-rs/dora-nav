# tools/map：不用 ROS 做地图、检查定位

以下脚本只依赖标准库和 NumPy。做一个新场地的完整步骤见 `docs/ROBOT_PROFILE.md` 的"做一个新场地（不用 ROS）"，这里只写工具本身。测试：`python3 -m pytest -q tools/map/tests`。

## 导出 A* v2 地图集

[在线建图示例](../../apps/hdl_online_mapping/README.md)退出后产生同一优化版本的点云和传感器位置。用 Python 3 和 NumPy 离线生成新的地图目录。以下高度范围适用于示例场景，实际场地需按地面高度和车体尺寸重新选取。

```bash
python3 tools/map/export_map_set.py --source hdl_graph_slam \
  --pcd "$RUN/map.pcd" --out "$RUN/site" \
  --z-min 0.12 --z-max 0.50 --res 0.05 --max-range 8
```

将 [A* v2 配置](../../apps/astar_global_planning/config.json)的 `map_set` 指向 site 目录，`unknown_is_lethal` 设为 true。将平滑器的 `map_yaml` 指向同一目录的 map.yaml。相对路径各自以配置文件目录为基准。

### 各建图后端的交付格式

| 输入 | 约定 |
|---|---|
| `--source` | 标识生成地图的后端，写入清单。文件格式对各后端相同 |
| `--pcd` | 已完成优化的 map 帧点云，米制。PCD 0.7，ASCII 或未压缩小端 binary，前三个字段为各一个 float32 的 x、y、z。上限 512 MiB 和 5000 万点 |
| `--keyframes` | 与点云同一快照的传感器原点。CSV 首行 `x,y,stamp_ns`，每帧一行。x、y 为 map 帧下的米，源时间为严格递增的正 int64 纳秒。默认路径为点云文件名追加 `.keyframes.csv` |
| `--z-min`、`--z-max` | map 帧下障碍物高度带，单位 m，含端点 |
| `--res`、`--max-range` | 格宽和单条射线最大长度，单位 m。默认分别为 0.05 和 8。单条射线不超过 4096 格，地图总计不超过 4194304 格 |
| `--out` | 尚不存在的目录。转换完成后一起发布 map.pcd、map.pgm、map.yaml 和 map_set.yml。清单记录来源、坐标系、最后关键帧源时间、关键帧数和文件名 |

HDL Graph SLAM 可开启 `map_saving.export_keyframes`，同时启用退出保存，使用全新的目的路径。最终优化可能移动历史位姿，应使用配套 CSV。FAST-LIO 等后端需要先将点云和带时间的传感器原点统一到同一 map 坐标系。Lightning-LM 的压缩 PCD 还需要先转为未压缩格式。这些后端需在导出侧完成适配。工具无法从文件名或 source 标签核实外参、时间基准和图优化版本。

高度带内的点标记为占用（0）。从关键帧位置向附近占用格投射射线，在遇到第一个占用格或受阻拐角时停止。射线覆盖的空格标为自由（254），其余为未知（205）。没有可用射线时拒绝发布。聚合点云不包含逐帧的原始回波对应关系，投射结果是估计值。上车前需复核遮挡、可见范围、地面坡度和禁行区。

## `pcd_to_grid.py`：点云地图 + 建图轨迹 → 栅格地图

```bash
python3 tools/map/pcd_to_grid.py --pcd <map.pcd> [<更多 .pcd> ...] --out <目录> --z-min <m> --z-max <m> \
    [--trajectory <lio_odom.jsonl 或 x,y 的 csv>] [--res 0.05] [--pad 1.0] [--max-range 8.0] \
    [--free-bounds XMIN YMIN XMAX YMAX] [--drop-isolated]
```

写 `<目录>/map.pgm` 和 `<目录>/map.yaml`（`site.yaml` 的 `map.grid_yaml` 指它）。格式和 ROS 的 `map_server` 一致：占用 0、空闲 254、未知 205；`mode: trinary`，`occupied_thresh 0.65`，`free_thresh 0.196`；`origin` 是栅格左下角。

- `--pcd`：一个或多个点云（ascii 或 binary 的 `.pcd`），合并后用。没有 `map.pcd`（建图没有正常停）时，传建图期间留下的分段文件 `<地图目录>/PCD/scans_*.pcd`，见 `docs/ROBOT_PROFILE.md`。
- `--z-min` / `--z-max`：高度带，**地图坐标系**里的高度（米）。地图原点是建图起点，高度相对建图起点的地面，不是相对雷达。只有高度在带内的点算障碍。
- `--trajectory`：建图期间传感器的位置。给了，只有从轨迹到障碍物的射线扫过的格子是空闲，其余是未知；不给，所有非障碍格都是空闲（会打印 `WARNING`：未知空间的保护没了，别这么用）。认两种文件：`x,y` 的 csv，或 nav_logger 记的 `lio_odom.jsonl`（每行 `{"recv", "msg"}`，位置取 `msg.pose.position.x/y`；不是里程计的行、坏行跳过并计数，打印出来）。会打印一行 `trajectory: N poses, first (x, y), last (x, y), end-to-origin D m, largest step S m, K skipped`：建图要回到起点标记，`end-to-origin` 应该很小；相邻两个位姿相距超过 0.5 m 就是 `super_lio` 重启过或里程计跳了（新的坐标系，点云和轨迹不在一个系里），工具报出是第几步、退出码 2，这次建图要重做。
- `--max-range`：射线的最远距离（米，默认 8.0）。
- `--free-bounds`：只在这个范围（地图坐标系，米）内算空闲，要有 `--trajectory`。
- `--drop-isolated`：把孤立的障碍格（8 邻域里没有别的障碍格）改成空闲（在 `--free-bounds` 之外的不改，仍是未知）。不加只列出它们的坐标。
- `--pad`：栅格在点云范围外多留的边（米，默认 1.0）。

输出里先打印地面高度直方图（0.1 m 一档），再打印细直方图（0.02 m 一档，−0.3 到 0.3 m）和一行 `floor estimate: z = Z m (densest 0.02 m bin below 0.3 m, N points)`、孤立障碍格的坐标，再打印格子数。**核对高度带读 `floor estimate:` 那一行**（0.1 m 的直方图只能看大概）：地面应该在 z ≈ 0（±0.05 m）；偏得多，说明传感器档案里的安装量不对，先改档案、重新建图，不要靠把高度带挪开去凑。`--z-min` 离估计值不到 0.05 m 时会打印 `WARNING`：地面的点可能进了高度带，变成一片散点障碍。

退出码：0 成功；2 输入有问题（文件打不开、不是 `.pcd`、没有点），原因写在 stderr。

## `loc_check.py`：判定一次定位运行

```bash
python3 tools/map/loc_check.py <运行目录> --phase still|drive [--expect X Y YAW_DEG] [--settle-s 5]
```

`<运行目录>` 是定位数据流的 nav_logger 写的 `<log-dir>/<YYYYmmdd_HHMMSS>/`，里面要有 `trust.jsonl`、`refine_state.jsonl`、`map_base.jsonl`（每行 `{"recv": 主机时间, "msg": ...}`）。所有时间都用 `recv`，不用消息里的时间戳。判定窗口从 `refine_state` 第一次出现 `TRACKING` 之后 `--settle-s` 秒开始，到三个文件里最后一条记录为止。

每个判据打印一行 `PASS|FAIL <名字>: <值>`，另有 `INFO` 行（`drive_from`、最后一行 `malformed_lines: N`，坏行跳过并计数）。

| 判据 | 阶段 | 通过条件 |
|---|---|---|
| `window_long` | still | 窗口 ≥ 60 s |
| `stream_trust`、`stream_refine_state`、`stream_map_base` | 都有 | 窗口内每个流：最后一条离窗口末尾 ≤ 2.0 s，行与行之间（包括窗口开头到第一条）没有 > 2.0 s 的空档。一个流中途死了不能算通过 |
| `tracking` | still | 窗口内 `refine_state` 全是 `TRACKING` |
| | drive | 窗口内没有 `FAILED` 或 `RELOCALIZING` |
| `trusted` | still | `trust` 里 `status == 0` 的比例 ≥ 95% |
| | drive | 只看**开车的那一段**，≥ 90%：从窗口里第一条离窗口第一个 `map_base` 位姿超过 0.2 m 的 `map_base` 行往前 2 s 起算（打印 `INFO drive_from: +X.X s`，是窗口开始之后的秒数），前面静止的部分不算，不会把它稀释掉。没找到开车 → `FAIL`（`no driving`） |
| `spread_xy`、`spread_yaw` | still | 窗口内 `map_base` 位姿离平均位姿的最大偏差：位置 < 0.05 m，偏航 < 1° |
| `no_jump` | drive | 窗口内 `trust` 里没有 `reason == "jump"`，也没有 `lio.reason == "jump"` |
| `moved` | drive | 窗口内 `map_base` 走过的路程 ≥ 2.0 m。没动的运行过不了 |
| `end_pose` | drive | 窗口内最后一条 `map_base` 离 `--expect X Y YAW_DEG`（地图坐标系，默认 `0 0 0`）≤ 0.10 m、≤ 3° |

`still`：车静止停着，看定位稳不稳；窗口要 ≥ 60 s，窗口从 `TRACKING` 之后 5 s 才开始，所以定位数据流要在 `TRACKING` 之后**再跑 ≥ 70 s**（留余量）。`still` 在定位数据流**还在跑、车还没开**的时候判。`drive`：然后遥控开一圈，**回到建图起点的标记上停住**，`dora stop`，对**同一个运行目录**判，看开车那一段和终点对不对；地图原点就是建图起点，所以默认 `--expect 0 0 0`。`tracking`、`no_jump`、`stream_*` 看整个窗口（含静止的那段），`trusted` 只看开车的那一段。

退出码：0 全部通过；1 有 FAIL；2 文件缺失或读不了（打印 `ERROR cannot read <路径>`）。
