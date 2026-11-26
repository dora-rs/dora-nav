# 机器人档案和场地档案

DORA_NAV 按"机器人档案 + 场地档案"配置：一台车的物理量只写一处，一个场地的地图只写一处，生成器 `tools/profile/render.py` 由它们生成数据流、每个节点的配置、可视化桥的配置和开机参数。节点照旧读自己的配置文件；共用的导航模块、开机脚本和 Studio 都不按车改。

设计：`docs/superpowers/specs/2026-11-24-robot-profile-design.md`。底盘节点要守的接口：`docs/CHASSIS_CONTRACT.md`。

## 文件

| 文件 | 内容 |
|---|---|
| `robots/<档案名>/robot.yaml` | 机器人档案：车体、运动、底盘、传感器、按模块的调参、开机条件、Studio 模型 |
| `sites/<场地名>/site.yaml` | 场地档案：地图、冷启动位姿 |
| `robots/_drivers/<驱动>.yaml` | 驱动描述：底盘或雷达驱动在数据流里的节点块、它的配置怎么生成、是否已实现 |
| 各模块的 `config/*_default.*` | 模块的中性默认配置（不含任何车或场地的值）。`astar_planner` 的是 `astar_planner_config.json` |
| `tools/profile/templates/` | 数据流模板 `dataflow_common.yml`（雷达和底盘以外的全部节点）、桥配置模板 `bridge.json` |
| `tests/golden/tracer_mini/` | 档案化以前 Tracer 手写的配置和数据流（06fac01 的原样拷贝）和车上装的桥配置。只给一致性测试用 |

现有档案：`robots/tracer_mini`（AgileX Tracer Mini + Mid-360，车上在用）、`robots/go2_mid360`（Unitree Go2 + Mid-360，第二期做成的套件：替身和仿真上过了 L0–L2，L4 还没做，开机脚本还不支持）。现有场地：`sites/garage_20261121`（Orin 上的路径）、`sites/garage_20261121_opt5`（同一张地图，opt5 上的路径）。

## 约定（不进档案）

- 全局坐标系 `map`。车体坐标系 `base_footprint`：车体参考点在地面上的投影。差速车取转向中心，腿式机器人取机身中心正下方。轮廓、传感器安装、障碍物高度范围都相对 `base_footprint`。
- 档案里的角度都是**弧度**，位姿写成 `{xyz: [x, y, z], rpy: [roll, pitch, yaw]}`，旋转 R = Rz(yaw)·Ry(pitch)·Rx(roll)。`pitch` 为正是机头朝下。
- 两个名字：档案名（`tracer_mini`）只用来选档案，必须和目录名相同；`robot_id`（`tracer`）用于 Studio、Zenoh 话题前缀 `dviz/<robot_id>/…` 和数据流名的默认前缀。

## 机器人档案 `robot.yaml` 的字段

写错字段名、类型不对、缺必填字段、重复的键、非有限的数，都报出文件和字段路径，退出码 2，不会悄悄取默认值。

| 字段 | 必填 / 默认 | 说明 |
|---|---|---|
| `robot` | 必填 | 档案名，等于目录名 |
| `robot_id` | 必填 | Studio / Zenoh 用的机器人编号 |
| `apps_dir` | 默认 `robot_id` | 生成结果放在 `apps/<apps_dir>/`。Tracer 是 `tracer` |
| `dataflow_name` | 默认 `<robot_id>-nav` | 数据流名（`dora start --name`），也是文件名 `<dataflow_name>.gen.yml` |
| `base.footprint` | 必填 | 车体轮廓，凸多边形，≥ 3 个点 `[x, y]` |
| `base.base_link` | 默认不变换 | `base_link` 在 `base_footprint` 下的位姿（Go2：机身中心离地 0.30 m） |
| `kinematics.type` | 必填 | 只接受 `differential`（全向、阿克曼报"未实现"） |
| `kinematics.max_linear` / `max_angular` | 必填，> 0 | m/s、rad/s。限速的唯一来源：控制器、安全门、底盘节点都从这里取 |
| `kinematics.min_linear` | 默认 0 | 行走的最低线速度（死区），≤ `max_linear`。Go2 是 0.2 |
| `kinematics.rotate_to_heading` | `{min_angle: 0.785, angular_vel: max_angular}` | 行进中先原地转向的角度门限和角速度 |
| `kinematics.final_heading` | `{min_angular_vel: 0.15, gain: 1.5}` | 到点后原地转到目标朝向 |
| `chassis.driver` | 必填 | 底盘驱动描述的名字 |
| `chassis.node_id` | 必填 | 数据流里底盘节点的 id |
| `chassis.params` | 默认 `{}` | 原样并入底盘节点的配置（Tracer：`port: can_usb`） |
| `sensors.lidar.driver` | 必填 | 雷达驱动描述的名字 |
| `sensors.lidar.mount` | 必填 | 雷达坐标系（`livox_frame`）在 `base_footprint` 下的位姿 |
| `sensors.lidar.imu_in_lidar` | 默认不变换 | 雷达内置 IMU 在雷达坐标系下的位姿（Mid-360 手册：(0.011, 0.02329, −0.04412)） |
| `sensors.lidar.imu_accel_unit` | 默认 `g` | IMU 加速度单位：`g` 或 `mps2` |
| `sensors.lidar.network` | 默认 `{}` | `nic`、`host_ip`、`lidar_ip`。`host_ip` / `lidar_ip` 写进雷达配置，`lidar_ip` 也是开机要 ping 的地址；`nic` 现在只作说明 |
| `obstacles.z_band` | 默认 `[0.10, 0.60]` | 点云转激光的高度范围（相对 `base_footprint`） |
| `obstacles.range` | 默认 `[0.15, 8.0]` | 点云转激光的距离范围 |
| `modules.<模块>` | 默认无 | 按模块的调参，见下 |
| `bringup.wait_for` | 默认派生 | 开机前等什么：`[{ping: <ip>}, {link_up: <网口>}]`。不写时由 `lidar_ip` 和底盘驱动的链路参数派生（推荐）。写了就照用，但和档案里的 IP、链路不一致时报错 |
| `bringup.conflicting_user_units` | 默认 `[]` | 运行时要拒绝启动的 systemd 用户单元（Tracer：旧 ROS 版自启 `superlio-loc`、`tracer-loc`） |
| `studio.model` | 可不写 | `{file, color, pose}`：Studio 显示的 3D 模型（STL / OBJ / GLB，路径相对档案目录）、颜色 RGBA、模型在 `base_footprint` 下的位姿。不写时 Studio 不画模型 |

### `modules`：只放调参

`modules.<模块>` 覆盖该模块中性默认配置里的键（Nav2 参数文件式的深合并）。模块名：`hdl`、`super_lio`、`loc_refine`、`loc_trust`、`goal_resume`、`astar_planner`、`pure_pursuit`、`cmd_gate`。

- 只能写默认配置里已有的键，值的类型要相同（拼错键名会报错）。要加新的可调参数，先把它按代码默认值加进模块的默认配置。
- **物理量不许写在这里。** 下面"派生值"里的键由档案的物理字段决定，写了就报错，并告诉你该改哪个字段，比如 `modules.pure_pursuit.max_angular_vel: is derived from the profile; set kinematics.max_angular instead`。这样同一个量不会有两处来源。
- Tracer 的 `modules` 只有 `pure_pursuit` 和 `astar_planner` 的调参。规划器的 `clearance_radius`（0.35 m）属于调参：停车区伸到车侧 0.30 m（半宽 0.20 + 外扩 0.10），再加一个栅格 0.05 m。改了轮廓要按这个规则重算。

### 派生值（生成器算，不许手写第二份）

| 节点配置（`gen/`） | 键 | 来源 |
|---|---|---|
| `hdl.json` | `transform.lidar_to_base_link` | `mount` 的逆变换 |
| | `initial_pose` | 场地 `start_pose` 和 `mount` 复合（雷达在地图下的位姿） |
| | `map.pcd_file` | 场地 `map.pcd` |
| | `imu.acceleration_unit` | `imu_accel_unit` |
| `super_lio.yaml` | `lio.extrinsic.lidar_imu` | `imu_in_lidar` 的逆：平移 + 3×3 旋转（按列写，Eigen 的读法） |
| | `lio.extrinsic.odom_robo` | `mount` 和 `imu_in_lidar` 复合，即 IMU 在 `base_footprint` 下的位姿：平移 + roll/pitch/yaw（**度**） |
| `loc_refine.yaml` | （地图） | 数据流的环境变量 `MAP_PCD` = 场地 `map.pcd` |
| `astar_planner.json` | `map_yaml`、`footprint` | 场地 `map.grid_yaml`、`base.footprint`（删掉默认配置的 `robot_radius`，否则规划器优先用圆） |
| `pure_pursuit.json` | `footprint`、`stop_zone` | `base.footprint`；停车区 = 轮廓外扩 0.10 m（尖角延长） |
| | `desired_linear_vel`、`max_angular_vel`、`min_linear_vel`、`rotate_to_heading_*`、`final_heading_*` | `kinematics` |
| `cmd_gate.json` | `max_vx`、`max_wz` | `kinematics.max_linear` / `max_angular` |
| `cloud_to_scan.json` | `z_min`、`z_max`、`range_min`、`range_max` | `obstacles` |
| `chassis.json` | 驱动描述 `config.from_profile` 列的键 | Tracer：`max_v`、`max_w` ← `kinematics`；`port` ← `chassis.params` |
| `lidar.json` | 主机和雷达 IP | `sensors.lidar.network`。默认配置的 `_comment` 不写进去：解析它的是预编译的 Livox SDK2，没核对过它怎么对待未知成员 |
| `sim2d.json` | `map_yaml`、`start`、`footprint`、`sensor_xy`、`cmd_timeout_s` | 场地 `map.grid_yaml`；场地 `start_pose`（`[x, y, yaw_deg]`，仿真从冷启动位姿出发，不是手写文件的 P5 原点）；`base.footprint`；`sensors.lidar.mount` 的 xy；`chassis.json` 的 `cmd_timeout_s`（没有就用默认 0.5）。sim2d 不接受调参（没有 `modules.sim2d`） |
| `bridge.json` | `robot_id`、`map_yaml`、`map_pcd`、`footprint`、`robot_model*` | 档案和场地；模型的 sha256 由生成器算 |
| | `cmd.goal_enabled` | 只有环境里 `NAV_VIZ_CMD_GOAL_ENABLED=1` 时为 true |

## 场地档案 `site.yaml`

| 字段 | 说明 |
|---|---|
| `site` | 场地名，等于目录名 |
| `map.pcd` | 点云地图，**绝对路径**（hdl、`loc_refine`、Studio） |
| `map.grid_yaml` | 栅格地图的 yaml，**绝对路径**（规划器、Studio） |
| `start_pose` | 车体冷启动位姿 `{x, y, yaw_deg}`（角度单位是度）。hdl 的初始位姿由它和雷达安装复合得到 |
| `test_goals` | 可不写，默认 `[]`。一致性仿真用的目标点列表 `[{id, x, y, yaw_deg}]`（地图坐标系，`id` 不重复，`yaw_deg` 默认 0，单位度） |

## 驱动描述 `robots/_drivers/<驱动>.yaml`

| 字段 | 说明 |
|---|---|
| `name` | 驱动名，等于文件名 |
| `kind` | `chassis` 或 `lidar` |
| `implemented` | `false` 时生成数据流会拒绝（"driver X is not implemented"），`--configs-only` 照常 |
| `node` | 数据流里的节点块：`id`（只有雷达写；底盘的 id 是档案的 `chassis.node_id`）、`path`、`restart_policy`、`restart_delay`、`max_restart_delay`、`args`、`env`、`inputs`、`outputs`。占位符：`@GEN@`（`gen`）、`@LIDAR@`、`@CHASSIS@`（两个节点的 id）。未知字段报错 |
| `config` | 节点配置怎么生成：`default`（默认配置，相对仓库）、`from_profile`（`配置里的路径: 档案字段`，列表元素写 `[0]` 或 `[*]`）、`required_params`（底盘：`chassis.params` 必须有的键）。没写 `config` 的驱动不生成配置文件；已实现的驱动必须有 |
| `bringup_link_param` | 底盘：`chassis.params` 里哪个参数是开机要等 UP 的网口（Tracer：`port`） |
| `double` | 底盘：一致性测试（`tools/conformance`）用的硬件替身。`program`（相对仓库）、`args`、`bind.params`（测试时覆盖 `chassis.params` 的每个键，不许等于真实值）、`requires`（现在只认 `vcan0`）、`events`（`{事件: 驱动对它报的 reason}`，reason 互不相同）、`not_ready`（至少 `no_feedback`）。只是测试用，不进生成结果。详见 `docs/ROBOT_KIT.md` 的 3b |

## 命令行

```bash
python3 tools/profile/render.py --robot <档案名> --site <场地名> [--configs-only [--out DIR]] [--repo DIR] [--env-file FILE]
```

- **完整生成**写到 `apps/<apps_dir>/`：
  - `<dataflow_name>.gen.yml`：数据流。在这个目录里运行：`dora start tracer-nav.gen.yml --name tracer-nav`（开机时由 `autostart.sh` 做）；
  - `gen/`：各节点配置（`hdl.json`、`super_lio.yaml`、`loc_refine.yaml`、`loc_trust.json`、`goal_resume.json`、`astar_planner.json`、`pure_pursuit.json`、`cmd_gate.json`、`cloud_to_scan.json`、`chassis.json`、`lidar.json`，以及仿真 `sim2d` 用的 `sim2d.json`）、桥配置 `bridge.json`、开机参数 `bringup.env`。
  - 都是生成文件，不进版本库，不要手改：下次生成会覆盖。
- `--configs-only`：只生成节点配置和 `bridge.json`，不生成数据流和 `bringup.env`；底盘驱动没实现也不报错。
- `--out DIR`：只能和 `--configs-only` 一起用，写到 `DIR` 而不是 `apps/<apps_dir>/gen/`。仿真和测试用它，不碰车上用的 `gen/`。比如 `apps/nav_sim2d.yml` 和 `apps/super_lio.yml` 读 `apps/sim_gen/`，运行前在 `apps/` 下先跑：
  ```bash
  python3 ../tools/profile/render.py --robot tracer_mini --site garage_20261121 --configs-only --out sim_gen
  ```
- `--repo DIR`：从哪个 DORA_NAV 目录读、往哪写，默认是脚本所在的仓库。
- `--env-file FILE`：从 KEY=VALUE 文件读 `NAV_VIZ_CMD_GOAL_ENABLED`；不给时从环境变量读。开机时不给：systemd 单元已经把 `~/.config/dora-nav/env` 读进环境。
- **在车上手动生成**（车上的 `apps/tracer/` 就是正在用的结果）：
  - 一定带 `--env-file ~/.config/dora-nav/env`：
    ```bash
    cd ~/nvme/DORA_NAV && python3 tools/profile/render.py --robot tracer_mini --site garage_20261121 --env-file ~/.config/dora-nav/env
    ```
    不带的话，交互终端里没有 `NAV_VIZ_CMD_GOAL_ENABLED`，`gen/bridge.json` 会写成 `goal_enabled: false`。到下次 `dora-nav` 启动重新生成之前，用这份结果启动的桥（手动 `dora start`，或者开机生成失败时用的"上次的结果"）都关着 Studio 的目标和初始位姿命令。正在运行的桥不受影响（它只在启动时读配置）。
  - `--configs-only` 不带 `--out` 时，写的就是车上正在用的 `apps/tracer/gen/`。只想看结果时一律加 `--out /tmp/<目录>`。
- **退出码：** 0 写好了；2 档案错或参数错（stderr 一行 `<文件>: <字段>: <原因>`）；1 写不进去。
- **一组写入：** 先全部生成，再一起写：先把每个文件写成临时文件，最后一起改名；改名中途出错就恢复原来的文件。所以档案错或写入错时，上次的结果原样保留。
- **render id：** 数据流开头的 `# render id: <16 位十六进制>` 和 `bringup.env` 的 `RENDER_ID` 是同一次生成的指纹（全部输出的 sha256）。两个不等说明上次生成中途断电，开机脚本就不把它当作"上次成功生成的结果"。
- **输出确定：** 同样的输入逐字节相同。除了 `NAV_VIZ_CMD_GOAL_ENABLED`，别的环境变量都不影响输出（`NAV_VIZ_BRIDGE_CONFIG` 由开机脚本处理，不进生成结果）。

## 开机

`apps/tracer/autostart.sh`（`dora-nav.service` 的 ExecStart）每次启动先生成，再按 `gen/bringup.env` 等待、启动。`~/.config/dora-nav/env` 里可以写 `ROBOT=` 和 `SITE=` 选档案，不写就是 `tracer_mini` 和 `garage_20261121`。

- **生成限时：** `render.py` 在 `timeout -k 5 60` 下运行，60 s 没结束就发 SIGTERM，再过 5 s 发 SIGKILL，按生成失败处理（原因写 `render.py timed out after 60 s`），不会卡住开机直到 systemd 的 `TimeoutStartSec`。
- **生成失败时**用上次成功生成的结果（完整、而且是同一档案和场地的），stderr 打印 `dora-nav: profile render failed (<原因>) -- using the last good render <RENDER_ID> for <档案>/<场地> (file time <时间>, may predate NTP)`。开机时还没对时（没有 RTC 电池），文件时间可能是 1970 年那段时间写的，所以以 render id 为准。没有可用的结果就不启动，退出码 1。
- **停止：** `autostart.sh` 在第一次 `dora start` 之前把数据流名写进 `apps/tracer/.started_name`（不进版本库）。`autostop.sh`（单元的 ExecStop）停这个名字，再 `dora destroy`。文件不在、读不了、或者内容不是一个只含字母、数字、`_`、`-`（不以 `-` 开头）的名字时，停 `tracer-nav` 并在 stderr 说明。`autostop.sh` 在 `dora destroy` 之前不会因为任何错误退出。

详见 `apps/tracer/README.md`。

**现在的开机脚本只服务 Tracer**，档案里有三处要和脚本对上：
- `apps_dir` 必须是 `tracer`：`autostart.sh` 只启动它所在目录 `apps/tracer/` 里的生成结果，`apps_dir` 不是 `tracer` 的档案生成后会被拒绝启动（"the profile's apps_dir must be tracer"）。`autostart.sh`、`autostop.sh`、`viz_overlay.py`、`viz_bridge.yml.in`、`nav_logger.py` 现在都在 `apps/tracer/`；第二台车要上车时再把它们挪到公共目录。
- `dataflow_name` 保持 `tracer-nav`：`autostop.sh` 停的是记录下来的名字，但记录缺失时退回 `tracer-nav`；Studio 的回放脚本在 `tracer-nav` 运行时拒绝启动；运行手册和工具里也写的是它。
- `bringup.conflicting_user_units`（`superlio-loc`、`tracer-loc`）只决定 `autostart.sh` 拒绝启动的条件。单元模板 `apps/tracer/dora-nav.service.in` 的 `Conflicts=` 和 `install_autostart.sh --enable` 的检查是写死的同样两个名字（systemd 不读档案）。改了这一项，要同时改这两处，再重新运行 `install_autostart.sh`。

## 怎么加一台车

**一台新车要交一整套"套件"（档案、驱动、硬件替身、场地目标点），并通过一致性测试。步骤、规则、"做完"的定义和审查员检查表见 `docs/ROBOT_KIT.md`；脚手架：`python3 tools/conformance/new_kit.py <车> [--new-driver <驱动>]`；测试工具：`tools/conformance/README.md`。** 下面是档案本身的要点，`ROBOT_KIT.md` 以它们为基础。

1. **机器人档案。** 复制 `robots/tracer_mini/robot.yaml`（或 `robots/go2_mid360/robot.yaml`）到 `robots/<新档案名>/robot.yaml`，改 `robot`、`robot_id` 和物理量：
   - 选好 `base_footprint` 参考点，所有车体量都相对它；
   - 雷达安装量的是雷达坐标系的原点和朝向。资料给的是相对 `base_link` 的值时，先换算到 `base_footprint`（Go2 档案的注释里有算法）；
   - **`modules` 至少写 `pure_pursuit` 的安全项。** 模块的中性默认值是给仿真和单元测试用的：`pure_pursuit_default.json` 不做碰撞检查（`use_collision_detection: false`，也就没有停车区），也不检查路径和激光是否过期（`path_timeout_s`、`scan_timeout_s` 是 0）。照抄 Tracer 生成的 `pure_pursuit.json` 里的这几项（Go2 的档案就是这么写的）：
     ```yaml
     modules:
       pure_pursuit:
         use_collision_detection: true    # 停车区 = 轮廓外扩 0.10 m（派生）
         stop_zone_max_points: 3
         max_allowed_time_to_collision: 1.0
         path_timeout_s: 2.5
         scan_timeout_s: 1.0
         pose_timeout_s: 0.5
     ```
     其中 `stop_zone_max_points` 和 `max_allowed_time_to_collision` 和默认值相同，也写出来，免得默认值改了悄悄影响这台车。
   - 再逐个看要用的模块的默认配置（`modules/.../config/*_default.*`、`astar_planner_config.json`，里面的 `_comment` 或注释说明了这些值的来历），和 Tracer 档案的 `modules` 对比：超时、容差、膨胀半径之类按新车定；物理量（限速、轮廓、外参）不在这里写，由档案派生。
2. **驱动。** 底盘或雷达和现有的不同，就加一个驱动描述 `robots/_drivers/<驱动>.yaml`（先 `implemented: false`），实现底盘节点时守 `docs/CHASSIS_CONTRACT.md`，再补 `config:` 和节点块，改成 `implemented: true`。
3. **场地。** 新地图就加 `sites/<场地>/site.yaml`（地图用绝对路径）。
4. **检查。**
   ```bash
   python3 tools/profile/render.py --robot <新档案名> --site <场地> --configs-only --out /tmp/check   # 校验 + 节点配置
   python3 tools/profile/render.py --robot <新档案名> --site <场地>                                   # 数据流（驱动都实现了才行）
   ```
   对照生成的配置看派生值（雷达外参、限速、轮廓、IP）是否合理。第二条写进 `apps/<apps_dir>/`：不要在车上正在用的检出里对 `apps_dir: tracer` 的档案这样检查（会换掉车上的生成结果，见"命令行"的"在车上手动生成"），在开发用的检出里做。
5. **上车。** 在 `~/.config/dora-nav/env` 写 `ROBOT=<新档案名>`、`SITE=<场地>`，重启 `dora-nav`。现在只适用于 `apps_dir: tracer`、`dataflow_name: tracer-nav` 的档案（见上面"开机"）；别的车要先把开机脚本挪到公共目录。只换场地（`SITE=`）不受影响。

## 一致性测试

```bash
python3 -m pytest -q tools/profile/tests                    # 档案、生成器、Go2 档案、切换
cd apps/tracer && python3 -m pytest -q test_viz_overlay.py  # 开机脚本（干跑）和可视化桥叠加
ctest --test-dir <构建目录>                                  # 节点单元测试；4 个读 tests/golden/tracer_mini/
```

- `test_golden_configs.py`：`tracer_mini` + `garage_20261121` 生成的每个节点配置和 `tests/golden/tracer_mini/` 里档案化以前的手写文件**语义相等**：解析后比较，忽略以 `_` 开头的键，数值差 ≤ 1e-6。允许的差别只有两项，测试里单独列出：
  - `super_lio` 的 `odom_robo` 平移：以前的 (0.041, 0.023, 0.370) 是从 URDF 四舍五入来的，派生值是 (0.041, 0.02329, 0.36988)，按 1 mm 比较；
  - 任务 1 新加的键（`pure_pursuit` 的 `min_linear_vel`、`final_heading_*`，hdl 的 `imu.acceleration_unit`）只能出现在生成结果里，而且必须是代码默认值。
- `test_golden_dataflow.py`：生成的数据流和以前的 `tracer_nav.yml` 逐个节点比较（id、可执行路径、环境变量、输入来源和队列、输出、重启策略），只允许配置路径改成 `gen/…`，以及 `super_lio`、`loc_refine`、`loc_trust`、`cloud_to_scan` 多了 `args`；`bridge.json` 在 `NAV_VIZ_CMD_GOAL_ENABLED=1` 下等于车上装的桥配置（模型字段除外）；`bringup.env` 的值；命令行、一组写入、render id。
- `test_schema.py`、`test_geometry.py`：字段校验；位姿复合、求逆和带转角的安装（Go2 的 15° 俯仰按 4×4 矩阵手算比对）。
- `test_go2_draft.py`：Go2 档案（第一期是草稿，第二期起是 Go2 套件的档案）能通过校验，`--configs-only` 生成全部节点配置，包括 `chassis.json`（链路参数来自档案，`max_v`、`max_w` 来自 `kinematics`），斜装雷达一路带到 hdl 和 super_lio（hdl 的 `lidar_to_base_link` 俯仰是 −0.2618）；生成的 `pure_pursuit.json` 打开碰撞检查、有停车区，安全项和 Tracer 相同（`go2_draft_has_collision_stop`）。完整生成拒绝未实现的驱动由 `test_golden_dataflow.py`（`tracer_agilex`）测。
- `test_switch.py`：以前的手写配置只在 `tests/golden/tracer_mini/`；节点不带参数时读模块的中性默认文件；gtest 读基准文件；仿真读 `apps/sim_gen/`。
- `apps/tracer/test_viz_overlay.py`：开机脚本先生成再启动生成的数据流；生成失败或超时（`timeout -k 5 60`）时用或不用上次的结果（提示里有 render id）；名字、等待条件、要拒绝的单元都来自 `bringup.env`；`.started_name` 的记录和 `autostop.sh` 停的名字（干跑）；可视化桥叠加和各种回退。
- `test_golden_configs.py::test_rendered_lidar_json_has_no_comment`：生成的 `lidar.json` 没有 `_comment`。

改了档案、模板或模块默认值以后，`test_golden_*` 会指出和以前 Tracer 配置的每一处差别。Tracer 的行为有意改变时，要同时改测试并写明原因。
