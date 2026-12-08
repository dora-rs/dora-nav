# 定位契约

本文是定位契约的 **v1**，日期 2026-11-29。定位模块在描述里声明 `contract: {localization: 1}`；约定改到不兼容时才升版本，渲染器和一致性工具同时认新版本。总览见 `docs/NAV_MODULES.md`，传感器端口见 `docs/SENSOR_CONTRACT.md`。

定位模块（角色 `localization`，每次一个）给导航提供车在地图里的位置、这个位置能不能用来导航、以及定位自己的状态。今天的实现是 `lio3d_hdl`（super_lio、hdl、pose_fuser、loc_refine、loc_trust 组成的 3D 定位链）；别的实现，比如一个 2D 激光定位模块，守同一份契约。

## 端口

| 端口 | 类型 | 要求 |
|---|---|---|
| `localization.pose` | `pose.map_base/v1` | `pose_fuser/map_base` 那种 JSON：`header.timestamp`（秒），`pose.position`，`pose.orientation`，可选 `twist`。表示 map → base_footprint。≥ 5 Hz，相邻两条间隔 ≤ 0.3 s，从传感器数据到发出 ≤ 0.2 s。 |
| `localization.trust` | `loc.trust/v1` | `{"timestamp","status":0\|2,"reason",...}`。0 表示可以用来导航。≥ 5 Hz，间隔 ≤ 0.3 s：要稳稳低于 cmd_gate 的 `stale_status_s`（0.5 s），超过这个时间没更新就算不可信。模块只能在位姿真的可用时报 0。 |
| `localization.state` | `loc.state/v1` | `{"timestamp","state","reason"}`。状态取 WAIT_DATA、RELOCALIZING、CONVERGING、TRACKING、FAILED；变化时立即发，平时 ≥ 1 Hz，间隔 ≤ 1.0 s。丢失后恢复的顺序是先 RELOCALIZING 或 CONVERGING，再 TRACKING（goal_resume 依赖这个，见 `modules/interface/goal_resume_dora/README.md`）。 |
| `localization.map_odom` | `pose.map_odom/v1` | 可选。map → odom。 |
| 输入 `task.initialpose` | `initialpose/v1` | 人工给的初始位姿。收到后 ≤ 5 s 内进入 RELOCALIZING 或 CONVERGING，在它附近重新定位。 |
| 输入 `chassis.odom` | `odom.wheel/v2` | 可选。底盘契约的 `odom`，加上 `header.stamp_mono`（CLOCK_MONOTONIC 秒，见 `SENSOR_CONTRACT.md` 的"时间基准"）。 |

## 频率和"不发等于不可信"

- **频率只在输入数据在流的时候才要求。** 传感器停了，模块可以不再发。
- **不发就等于不可信。** 所有消费者都必须这样理解：`localization.trust` 超过 `stale_status_s`（0.5 s）没更新，就当 status 不是 0。cmd_gate 今天就是这样。
- lio3d 的 loc_trust、loc_refine 没有定时器，数据停了就不再发，所以它们就是这样工作的。
- lio3d 的实测（2026-11-29 实车 A 部分）：pose 10.0 Hz（最大间隔 0.133 s），trust 10.0 Hz（0.134 s），state 1.7 Hz（0.61 s），都满足。

## 地图坐标系

`localization.pose` 用的 `map` 坐标系，必须就是场地的地图坐标系：也就是 `grid_yaml`、`start_pose`、`test_goals` 所在的那个。模块自己的地图原点不同，就由模块把输出转换过来。

`localization.pose` 的 `header.timestamp` 是生产者自己的时钟；消费者不拿它和别的时钟比，判断数据新不新用自己的接收时间。

## 场地资源

模块在描述的 `requires.site` 里声明需要哪些场地资源（比如 lio3d 要 `pcd`）。场地缺了，渲染时报错。`requires.site` 可以按流程分开写。

## 建图

建图器（角色 `mapper`）在 mapping 流程里运行。

- 收到 dora 的 Stop（或者以后加的 `navcmd` 的 `save_map` 命令）时，把声明的地图文件写到 `NAV_MAP_OUT` 目录。地图类型在描述的 `writes_maps` 里声明：`pcd`、`pbstream`、`grid_yaml` 等。
- 要能用来导航，至少要能导出 `grid_yaml`：planner 和 sim2d 现在都读这个。如果建图器自己导不出来，就要有一个工具来导。
- 一个模块可以用 `also: [mapper]` 同时当定位模块和建图器。建图器只需要传感器和可选的 `odom`。

## 一致性检查

L0（静态）：

- `static.modules`：描述合乎格式，`contract` 版本核心支持，`requires` 满足。
- `static.types`：接线按类型对得上。
- `static.safety_wiring`：安全规则，见 `NAV_MODULES.md`。
- `static.no_ros`：节点没有 ROS 依赖。

L1-loc（回放）：把回放数据喂给定位模块，单独跑，不跑别的导航模块。回放数据是一段录下来的传感器流，可选带底盘 odom，最好带真值（仿真里有，实车录的没有）。

- `loc.pose_rate`、`loc.trust_rate`、`loc.state_rate`：按本契约的最低频率；
- `loc.formats`：每条消息按注册表解析得了；
- `loc.converges`：从给定的初始位姿出发，规定时间内 trust 变成 0、state 变成 TRACKING；
- `loc.accuracy`：有真值时，位置和朝向误差在限度内（限度写在套件里，按模块和数据来定）；
- `loc.initialpose`：中途再给初始位姿，每一次都在规定时间内进入 RELOCALIZING 或 CONVERGING；
- `loc.reconverges`：中途给的初始位姿故意偏离真值，每一次都要在规定时间内回到真值（有真值时；没有是 SKIP）；
- `loc.lost`：中途把传感器停掉，1 s 内 trust 变成 2，或者已经 0.5 s 不再发（不发也算不可信）。

数据集放在包里，或者 `NAV_DATASETS` 指向的目录。录制用核心的录制节点 `tools/conformance/nodes/recorder.py`：按端口把原始字节和接收时间写进文件，二进制也照存；回放工具 `tools/conformance/nodes/replay.py` 按原来的时间把它们发回去。`nav_logger` 的日志不能当回放数据，它把二进制消息只记成 `{"raw_bytes": n}`。

**怎么跑 L1-loc（导航模块 P2）：**
- **数据集：** 定位模块的描述写 `replay: {dataset: <文件>}`，`run.py check --level 1`（以及更高的等级）就在底盘的 L1 之后跑 L1-loc，结果算 level 1，编号 `loc.*`。没有 `replay:` 的模块（今天的 lio3d）不出 `loc.*` 结果。
- **找数据集：** 场地的 `site.yaml` 给这个模块写了 `replay: {<模块>: <文件>}`（`robot_profile` 1.4，导航模块 P4）时只用这个文件：它不在就是环境错误（消息写明场地文件和 `replay.<模块>`），不再去找模块自己的数据集。场地没写时，先在模块所在的包（或树）里按相对路径找，再找 `$NAV_DATASETS/<文件名>`。数据集和地图一样属于一个场地：一个定位模块要在几个场地过 L1，每个场地各写各的 `replay`。
- **数据集是环境问题，不是判定：** 找不到、不是 navrec v1、没有 `scan` 端口、端口类型不对，都是环境错误（退出码 2），不算 FAIL。
- **端口：** 数据集里 `scan`（`scan.sensor/v1`）必须有；可选 `odom`（`odom.wheel/v2`）、`truth`（`pose.map_base/v1`）。没有 `truth` 时 `loc.accuracy` 是 SKIP。
- **怎么跑：** 数据流 `conf-<robot_id>-l1loc`：
  - 回放节点把数据按原来的间隔发出，`mono` 时钟的时间戳平移成"现在"；
  - 被测模块单独跑：`sensor.lidar2d.scan`、`chassis.odom`、`sim.truth` 接回放，`task.initialpose` 接 `loc_driver`；
  - `loc_driver` 给三次初始位姿（导航模块 P3）：数据开始 0.5 s 给那一刻的真值；数据的 1/3 处给真值加"近偏移"
    (0.15, −0.15) m、+5°，2/3 处给真值加"远偏移" (0.7, 0.7) m、−15°（场地坐标系，`loc_checks.LIMITS` 的
    `reloc_near`、`reloc_far`），模块要从错的猜测重新定位回真值；没有真值就用场地的 `start_pose` 代替真值；
  - 录制节点录下模块的三个输出、扫描、初始位姿和真值，判定只用录制的接收时间。
- **限度（套件里的默认值）：**
  - 频率在第一条消息到最后一条扫描之间算：pose、trust ≥ 5 Hz 且间隔 ≤ 0.3 s，state ≥ 1 Hz 且间隔 ≤ 1.0 s；
  - `loc.converges`：第一次初始位姿后 ≤ 10 s；
  - 录到的初始位姿少于三次（起点、近、远），`loc.initialpose` 和 `loc.reconverges` 都 FAIL（规格 12.1）；
  - `loc.initialpose`：后两次初始位姿各自之后 ≤ 5 s；
  - `loc.reconverges`：后两次初始位姿各自之后 ≤ 10 s，出现一条 TRACKING、此前最近的 trust 是 0、误差在
    0.10 m 和 3° 以内的位姿；从模块的反应（第一个 RELOCALIZING 或 CONVERGING）算起才数，反应之前那几条可能还是旧的估计；
    evidence 的时刻从第一条扫描算起；
  - 这两项的时间窗都截到下一次初始位姿（或最后一条扫描）为止：数据短时窗口会重叠，远偏移之后的恢复不能算到近偏移头上；
  - `loc.lost`：最后一条扫描 1 s 以后不能再有 trust 0；
  - `loc.accuracy`：TRACKING 期间位置误差 p95 ≤ 0.10 m、朝向 p95 ≤ 3°。
- **找不到数据集在底盘套件之前就报**（导航模块 P3），省得底盘套件白跑一遍。
- **数据集属于录它的车和场地：** `make_dataset` 把 `--robot`、`--site` 写进文件的 meta（`robot`、`site`）。跑 L1 的车或场地
  和它不同，9 项 `loc.*` 都是 SKIP，evidence 写明录的是哪个、这次是哪个：别的场地的扫描对着这个场地的地图定位，结果没有意义
  （SKIP 不算过，这一级就不到 L1；确实要这样，在 kit 里写例外）。meta 里没有这两项的数据集（P3 以前录的，或别的录制工具录的）
  照旧回放。
- **做数据集：** `tools/conformance/make_dataset.py --robot <车> --site <场地> [--package <包>]... --workspace <工作区> --out <文件> [--waypoints "x,y;..."] [--final-yaw-deg D]`。它在仿真里开一圈（`sim_tour`，路点默认是场地的 `test_goals` 再回起点；给了 `--final-yaw-deg` 就最后原地转到这个朝向），录下 `scan`、`odom`（模块要的话）和 `truth`。一圈里撞过墙（sim2d 报的碰撞次数大于 0）是环境错误：路点离墙太近，数据不能用。
  它先录到 `<文件>.partial`，成功了才改名成 `<文件>`；失败时原来的数据集不动，录到的留在 `.partial` 里供查看（L1-loc 不会读到）。

L2 在仿真里跑。描述里有 `sim:` 的定位模块在环里真的跑（`NAV_MODULES.md`"仿真和回放"）。这时 S2 在上电（`nav_ctl arm`）
之前先用 `nav_ctl initialpose` 发场地的 `start_pose`，再每 0.5 s 看一次 `nav_ctl status`，等定位那一项 trust 变 0
（不是过期的），最多 30 s（导航模块 P3；实车上人也是这么做的）。头几次查到的可能还是发之前的 trust 0，所以模块先要有反应
（发之后见到过不是 0 的 trust），之后的 0 才算；5 s（模块对初始位姿的反应时限）里一直是 0 的，也算就绪（它本来就在那里）。L2 多出两项：
- `S.loc_in_loop`：S2 的每个目标都 SUCCEEDED，而且模块的 trust 到过 0。不过时只报第一个原因，按这个顺序：一条
  `localization.pose` 都没录到（模块没跑或没发）；发起点位姿后 30 s 内 trust 没变 0；目标没到；trust 从没 0。过了时
  evidence 写 trust 在发起点位姿后多少秒变 0；
- `S.loc_accuracy`：全程的位置和朝向误差，限度同上，对照 sim2d 的真值。

没有 `sim:` 的模块由 `sim_truth` 顶替，不出这两项。lio3d 目前只要求 L0、L2 和实车预检，L1-loc 等录到 Mid-360 加 IMU 的数据以后补。
