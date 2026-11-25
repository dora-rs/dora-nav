# 机器人档案（DORA_NAV 和 Studio 与硬件解耦）实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal：** 用"机器人档案 + 场地档案 + 生成器"取代 Tracer 专用的手写配置。Tracer 的行为保持不变；档案格式要能写下 Go2 的差异；Studio 不再需要按机器人装文件。

**Architecture：**
- **DORA_NAV：**
  - 新增 Python 生成器 `tools/profile/`，由 `robots/<r>/robot.yaml`、`sites/<s>/site.yaml` 和 `robots/_drivers/*.yaml` 生成数据流、各节点配置、`bridge.json`、`bringup.env`；
  - 节点只做小的配置化改动；
  - `autostart.sh` 改成按档案启动。
- **Studio：**
  - 桥节点从档案拿模型文件，用 Zenoh queryable 提供给 Studio；
  - 插件按 sha 取模型并缓存，旧版桥节点照旧用内嵌的 Tracer 模型。

**Tech Stack：**
- DORA_NAV：C++17 / CMake / gtest；Python 3，只用标准库和 PyYAML 5.4.1；bash。
- Studio：Rust（Zenoh `=1.10.2`、Rerun 0.28、Makepad `44d8220f`）。

**Spec：**
- `docs/superpowers/specs/2026-11-24-robot-profile-design.md`（DORA_NAV，提交 `b8abf00`，下称"设计"）；
- Go2 参照资料在 epyc 的 `~/Public/go2_project/`，只读。

## Global Constraints

- **分支：**
  - DORA_NAV 在 `feature/robot-profile`（当前 `b8abf00`）；
  - Studio 新建 `feat/dviz-robot-profile`，从 `feat/dviz-p2-cmd` 的 `d6ed4e6` 开。
- **提交身份：**
  - DORA_NAV：`git -c user.name=bobd988 -c user.email=dingxinmin.bob@gmail.com commit`；
  - Studio：`git -c user.name=bobdingai -c user.email=dingxinmin@gmail.com commit`；
  - 提交信息最后一行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`；
  - 只在本地。
- **DORA_NAV 的构建和测试：**
  - 构建和测试一律在 `$HOME/nvme/dora-lab/tmp/dora-nav-build`（`cmake --build … -j8`，`ctest --test-dir …`），**不碰 `build/`**（车上正在用）；
  - Python 测试用 `python3 -m pytest -q`；
  - Orin 上不装包。
- **Studio 的约束沿用：**
  - `export TMPDIR=$HOME/nvme/dora-lab/tmp`，cargo 前缀 `LIBRARY_PATH=$HOME/nvme/dora-lab/linkshim`，一律 `--locked`；
  - **不加新依赖**；桥节点是独立工作区。
- **实现者不能做的事：**
  - 运行 `dora`、`autostart.sh`（只能通过已有的 `DORA_DRYRUN` 测试）、`systemctl`、CAN 工具；
  - 往 UDP 9998 发东西，或连 tcp 7450；
  - 不用 `pgrep -f` / `pkill -f`。
  - 离线运行 dora（任务 9）、部署和实车（任务 10）只由主控在用户同意后做。
- **约定（固定）：**
  - 全局坐标系 `map`；车体坐标系 `base_footprint` 是车体参考点在地面上的投影；
  - 档案里的角度用弧度；super_lio 的 `odom_robo` 角度是度，按 ZYX 顺序（`param_loader.cpp:82-86`）。
- **两个名字：** 档案名 `tracer_mini` 只用来选档案；`robot_id` 是 `tracer`，用于 Zenoh、Studio 和数据流名前缀。
- **生成文件的位置：**
  - 数据流 `apps/<apps_dir>/<dataflow_name>.gen.yml`，节点配置在 `apps/<apps_dir>/gen/`，都不进版本库；
  - Tracer 的 `apps_dir` 是 `tracer`，`dataflow_name` 是 `tracer-nav`。
- **一致性：**
  - Tracer 生成的各节点配置，和基准目录 `tests/golden/tracer_mini/` 里现在的文件在语义上相等：解析后比较，忽略以 `_` 开头的键，浮点差 ≤ 1e-6；
  - 唯一例外是 `odom_robo`，允许差 ≤ 1 mm（派生值是 (0.041, 0.02329, 0.36988)，现值是 (0.041, 0.023, 0.370)）。
- **命令通道开关：** 只有 `~/.config/dora-nav/env` 里有 `NAV_VIZ_CMD_GOAL_ENABLED=1` 时才打开；设置了 `NAV_VIZ_BRIDGE_CONFIG` 时以它为准。
- **输出要确定：** 同样的输入，逐字节相同的输出。
- **Tracer 的档案值**（照现在的配置，生成器从这里派生其余各项）：

  | 项 | 值 |
  |---|---|
  | 车身轮廓 | `[[0.09,0.20],[0.09,-0.20],[-0.31,-0.20],[-0.31,0.20]]` |
  | `base_link` | xyz (−0.11, 0, 0.065)，rpy 0 |
  | 雷达安装 `mount` | xyz (0.03, 0, 0.414)，rpy 0 |
  | `imu_in_lidar` | xyz (0.011, 0.02329, −0.04412)，rpy 0；`imu_accel_unit` 为 `g` |
  | 速度 | `max_linear` 0.2，`max_angular` 0.6，`min_linear` 0.0 |
  | 转向 | `rotate_to_heading` {0.785, 0.6}；`final_heading` {0.15, 1.5} |
  | 障碍物 | `obstacles.z_band` [0.10, 0.60]，`range` [0.15, 8.0] |
  | 底盘 | `chassis` {driver `tracer_agilex`，node_id `tracer`，params.port `can_usb`} |
  | 雷达网络 | nic `eno1`，host 192.168.2.50，lidar 192.168.2.158 |
  | 开机 | `bringup.wait_for` [ping 192.168.2.158，link_up can_usb]；`conflicting_user_units` [superlio-loc, tracer-loc] |
  | Studio 模型 | 文件 `model/tracer_mini.stl`，颜色 [64,64,64,255]，pose 不变换 |

  场地 `garage_20261121`：
  - pcd `/home/nvidia/nvme/tracer_slam/maps/garage_20261121/map.pcd`；
  - grid `/home/nvidia/nvme/tracer_slam/maps/garage_20261121/map.yaml`；
  - `start_pose` (−0.06, 0.015, yaw 4.4°)。

## Review Focus

1. **档案写错字段**（比如 `max_linaer`）或类型不对：生成器报出文件名和字段路径，退出码 2，不能悄悄用默认值。测试见任务 2 `unknown_field_is_an_error`、`wrong_type_is_an_error`。
2. **开机时生成失败：**
   - 上次成功生成的结果还在，就用它启动，并在 stderr 说明；
   - 不在，就以非零退出，不启动任何数据流。
   - 测试见任务 5 `render_failure_uses_last_good`、`render_failure_without_last_good_exits`。
3. **桥节点的模型文件缺失、超过 4 MiB 或读不了：** 桥节点照常启动和发数据，只打印一行 ERROR，不提供模型，状态里没有 sha。测试见任务 6 `missing_model_file_serves_nothing`、`oversized_model_is_refused`。
4. **Studio 连旧版桥节点（状态里没有 sha），或者模型查询超时：** 不崩溃；名字是 `tracer_mini` 时回退到内嵌模型，否则不画模型。同一个 sha 同时只查一次，失败后 30 s 内不重查。测试见任务 7 `old_bridge_uses_embedded_model`、`model_query_timeout_retries_after_30s_once`。
5. **环境变量对生成结果的影响：** 除了声明过的 `NAV_VIZ_CMD_GOAL_ENABLED` 和 `NAV_VIZ_BRIDGE_CONFIG`，其他环境变量都不影响生成结果。测试见任务 3 `render_is_deterministic_and_env_isolated`。

---

## 文件结构

**DORA_NAV（`feature/robot-profile`）**

| 文件 | 职责 | 任务 |
|---|---|---|
| `modules/localization/hdl_localization_dora/src/{json_serialization,config_manager}.*`、`src/hdl_localization_dora_node.cpp`、`test/test_json_serialization.cpp` | IMU 单位配置 | 1 |
| `modules/planner/local_planner/pure_pursuit_dora/src/{controller_params.h,controller_params.cpp,rpp_controller.cpp}`、`test/test_rpp.cpp` | 最低线速度；到点转向的常数改为配置 | 1 |
| `tools/profile/profile_lib/{__init__,schema,geometry}.py`（新）、`tools/profile/tests/test_schema.py`、`test_geometry.py`（新） | 档案加载、校验、几何派生 | 2 |
| `robots/tracer_mini/robot.yaml`、`robots/tracer_mini/model/{tracer_mini.stl,NOTICE.md}`、`robots/_drivers/{tracer_agilex,livox_mid360}.yaml`、`sites/garage_20261121/site.yaml`（都新建）；各模块 `config/*_default.*`（缺的新建）；`tools/profile/profile_lib/render_configs.py`（新）；`tests/golden/tracer_mini/*`（新）；`tools/profile/tests/test_golden_configs.py`（新） | 节点配置生成和一致性 | 3 |
| `tools/profile/profile_lib/render_dataflow.py`、`tools/profile/render.py`（新）、`tools/profile/templates/{dataflow_common.yml,bridge.json}`（新）、`tools/profile/tests/test_golden_dataflow.py`（新）、`.gitignore` | 数据流、`bridge.json`、`bringup.env` 生成和命令行 | 4 |
| `apps/tracer/{autostart.sh,viz_overlay.py,viz_bridge.yml.in,test_viz_overlay.py,README.md}`；6 个节点的默认配置路径；4 个 gtest；`apps/nav_sim2d.yml`、`apps/super_lio.yml`；删掉现在的 `*_tracer.*` 和 `tracer_nav.yml`（搬进 golden） | 切换到生成结果 | 5 |
| `robots/go2_mid360/robot.yaml`、`robots/_drivers/go2_twist.yaml`（新）、`docs/CHASSIS_CONTRACT.md`（新）、`docs/ROBOT_PROFILE.md`（新）、`tools/profile/tests/test_go2_draft.py`（新） | Go2 草稿档案和文档 | 5 |

**Studio（`feat/dviz-robot-profile`）**

| 文件 | 职责 | 任务 |
|---|---|---|
| `crates/dviz-protocol/src/lib.rs`、`runtime/nav-bridge/src/{config,run,status,worker}.rs`、`runtime/nav-bridge/src/model.rs`（新）、`tests/zenoh_loop.rs`、`README.md` | 桥节点提供模型 | 6 |
| `plugins/dviz/src/{session,route,rerun_sink,robot_model}.rs`、`plugins/dviz/tests/loopback.rs` | 插件取模型、缓存、显示 | 7 |
| `runtime/nav-bridge/tests/{sim,replay}/*` | 测试数据流改用生成的配置 | 8 |

---

### Task 1: 节点小改动（DORA_NAV C++，默认行为不变）

**Files:** 见文件结构表的第 1、2 行。

**Interfaces（Produces）：**
- hdl 配置新键 `imu.acceleration_unit`：`"g"`（默认，乘 9.80665）或 `"mps2"`（不乘）。别的值启动时报错并退出 2。
  - `JsonSerializer::jsonToImu` 加一个参数 `double accel_scale`（默认 9.80665）；
  - 节点从 `ConfigManager::imuAccelerationScale()` 取这个值。
- RPP 的 `ControllerParams` 新字段（JSON 键名和字段名一致）：
  - `double min_linear_vel = 0.0;`
  - `double final_heading_min_angular_vel = 0.15;`
  - `double final_heading_gain = 1.5;`
- 规则：
  - 前进时（`guarded` 前 `v > 0`）线速度取 `max(v, min_linear_vel)`，再受现有的 `desired_linear_vel` 上限约束；
  - `v == 0` 的情况不提升：到点、原地转向、碰撞停车、失败都是 0；
  - `rpp_controller.cpp:98` 的 0.15 和 1.5 换成这两个新字段。

- [ ] **Step 1：写失败的测试：**
  - `test_json_serialization.cpp`：
    - `ImuAccelScaleDefaultIsG`：`{"linear_acceleration":{"z":1.0}}` 用默认值解析，z 等于 9.80665；
    - `ImuAccelScaleMps2`：传 1.0，z 等于 1.0。
  - `test_config_manager.cpp`：
    - `AccelerationUnitDefaultsToG`：没有该键时返回 9.80665；
    - `AccelerationUnitMps2`：返回 1.0；
    - `AccelerationUnitUnknownIsError`：`"furlongs"` 报错。
  - `test_rpp.cpp`：
    - `MinLinearVelFloorsForwardSpeed`：`min_linear_vel=0.2`、接近目标的段（原来会降到 0.1），输出 `v == 0.2`；
    - `MinLinearVelKeepsStopsAtZero`：到点和 `rotate_to_heading` 时 `v == 0`；
    - `FinalHeadingConstantsFromParams`：`final_heading_min_angular_vel=0.3` 时，小误差下 `|w| == 0.3`；
    - `DefaultsUnchanged`：不设新键时，现有场景的 `v` / `w` 和原来逐个相等（用 `test_rpp.cpp` 现有的场景）。
- [ ] **Step 2：确认失败：**
  `cmake --build $HOME/nvme/dora-lab/tmp/dora-nav-build -j8 --target test_rpp hdl_localization_dora_tests && ctest --test-dir $HOME/nvme/dora-lab/tmp/dora-nav-build -R "rpp|hdl"`
  （目标名以 CMake 里实际的为准。）
- [ ] **Step 3：实现。** 参数文档注释写上默认值和"Tracer 行为不变"。
- [ ] **Step 4：确认通过：** `ctest --test-dir $HOME/nvme/dora-lab/tmp/dora-nav-build` 全部通过。
- [ ] **Step 5：提交** `feat(nodes): hdl IMU unit, RPP min_linear_vel and final-heading constants as config (defaults unchanged)`

### Task 2: 档案加载、校验、几何派生（Python）

**Files:** `tools/profile/profile_lib/{__init__.py,schema.py,geometry.py}`、`tools/profile/tests/{test_schema.py,test_geometry.py}`

**Interfaces（Produces）：**

```python
# geometry.py — 位姿 = (xyz: tuple[float,float,float], rpy: tuple[float,float,float])，rpy 是弧度，按 ZYX（yaw-pitch-roll）组合
def compose(a, b): ...          # 在 a 坐标系里表示的 b，复合成在 a 的父坐标系里的位姿
def inverse(p): ...
def rot(rpy) -> list[list[float]]           # 3x3
def quat(rpy) -> tuple[float,float,float,float]   # (x, y, z, w)
def rpy_from_rot(R) -> tuple[float,float,float]
# schema.py
class ProfileError(Exception): ...          # str(e) = "<文件>: <字段路径>: <原因>"
def load_robot(path) -> dict                 # 校验后补齐默认值的档案
def load_site(path) -> dict
def load_driver(name: str, drivers_dir) -> dict   # 含 implemented: bool
```

- **档案字段**按设计 §2、§4，并且：
  - 有 `robot_id`、`apps_dir`、`dataflow_name`；
  - `kinematics` 有 `rotate_to_heading` 和 `final_heading`；
  - `studio.model` 有 `pose`；
  - `modules` 下每个模块是一个字典，内容原样作为覆盖（只校验"必须是字典"）。
- **校验：**
  - 未知字段报错；缺必填字段报错；类型不对报错；
  - `kinematics.type` 不是 `differential` 时报"未实现"；
  - `footprint` 至少 3 个点；`min_linear` ≤ `max_linear`。

- [ ] **Step 1：写失败的测试：**
  - `test_geometry.py`：
    - `inverse_of_tracer_mount`：(0.03, 0, 0.414) 的逆是 (−0.03, 0, −0.414)，rpy 0；
    - `tracer_odom_robo`：`compose(mount, imu_in_lidar)` 的 xyz 是 (0.041, 0.02329, 0.36988)，误差 1e-9；
    - `go2_tilted_mount`：`base_link` 取 (0, 0, 0.30)，Go2 的雷达在 `base_link` 下是 (0.15825, 0, 0.14451)、pitch 0.2618；复合得到雷达在 `base_footprint` 下的位姿，再取逆。期望值在测试里用显式的 4×4 齐次矩阵相乘算出，不调用 `compose` / `inverse`，再和这两个函数的结果比对，误差 1e-9；
    - `quat_of_yaw_4_4_deg`：(0, 0, 0.0383878, 0.9992629)，误差 1e-6；
    - `rpy_roundtrip`：随机 50 组角度，`rpy_from_rot(rot(r))` 等于 r，pitch 在 (−π/2, π/2) 内。
  - `test_schema.py`：
    - `tracer_profile_loads`：加载任务 3 的 Tracer 档案。这时还没有那个文件，先用测试里写的最小档案；
    - `unknown_field_is_an_error`：`kinematics.max_linaer: 0.2` 报错，消息里有文件名和 `kinematics.max_linaer`；
    - `wrong_type_is_an_error`：`max_linear: "fast"` 报错；
    - `unsupported_kinematics`：`type: omni` 报错，消息含 "not implemented"；
    - `driver_not_implemented_flag`：驱动描述 `implemented: false` 能读出来。
- [ ] **Step 2：确认失败：** `python3 -m pytest -q tools/profile/tests`
- [ ] **Step 3：实现。** 只用 `math` 和 `yaml`，不用 numpy。
- [ ] **Step 4：确认通过**（同上命令）。
- [ ] **Step 5：提交** `feat(profile): profile schema and pose geometry`

### Task 3: 节点配置生成和一致性（Tracer）

**Files:** 见文件结构表的第 4 行。

**Interfaces：**
- Consumes：任务 2 的全部。
- Produces：

```python
# render_configs.py
def render_configs(robot: dict, site: dict, env: dict, repo) -> dict[str, object]
#   键 = gen/ 下的文件名；值 = JSON 用 dict，YAML 用 dict（写出时转 ROS 格式参数 yaml）
#   文件名固定：hdl.json, super_lio.yaml, loc_refine.yaml, loc_trust.json, goal_resume.json, astar_planner.json,
#               pure_pursuit.json, cmd_gate.json, cloud_to_scan.json, chassis.json, lidar.json
def write_configs(files: dict, out_dir) -> None   # 键排序、固定浮点格式（repr），确定性输出
```

**规则：**
- 每个节点配置 = 模块中性默认文件 + 档案 `modules.<模块>` 覆盖 + 派生的物理量（设计 §2）。模块中性默认文件现在没有的，新建 `config/<名>_default.<ext>`：内容是现在 Tracer 文件去掉物理量（速度上限、轮廓、外参、地图、网络、端口）后的样子，`_comment` 写明是"模块中性默认"。
- **物理量映射：**

  | 生成文件里的字段 | 来自档案 |
  |---|---|
  | hdl `transform.lidar_to_base_link` | `inverse(mount)` |
  | hdl `initial_pose` | `compose(start_pose, mount)` 的位置和四元数 |
  | hdl `map.pcd_file` | site.map.pcd |
  | hdl `imu.acceleration_unit` | `imu_accel_unit` |
  | super_lio `lio.extrinsic.lidar_imu` | `inverse(imu_in_lidar)`：3 个平移加 9 个旋转 |
  | super_lio `lio.extrinsic.odom_robo` | `compose(mount, imu_in_lidar)`：平移，加按度、ZYX 的角度 |
  | loc_refine | 地图仍由环境变量 `MAP_PCD`（数据流里）来自 site |
  | astar `footprint`、`map_yaml` | footprint、site.map.grid_yaml |
  | pure_pursuit `footprint` | footprint |
  | pure_pursuit `stop_zone` | footprint 向外扩 0.10 |
  | pure_pursuit `desired_linear_vel` | max_linear |
  | pure_pursuit `max_angular_vel` | max_angular |
  | pure_pursuit `rotate_to_heading_*`、`final_heading_*`、`min_linear_vel` | kinematics |
  | cmd_gate `max_vx` / `max_wz` | max_linear / max_angular |
  | chassis | 驱动默认 + chassis.params + `max_v` / `max_w` 来自 kinematics |
  | cloud_to_scan | obstacles |
  | lidar（livox） | `MID360` 和 `Mid360s` 两块里所有的 host ip 用 network.host_ip；`lidar_configs[0].ip` 用 lidar_ip |

- **规划器的 `clearance_radius`、`inflation_radius`**（裁定：不派生）：属于调参，放在 Tracer 档案的 `modules.astar_planner` 里，值照现在的配置。
- **基准目录：** 把现在的文件**复制**到 `tests/golden/tracer_mini/`。原文件在任务 5 才删。对应关系：

  | 基准文件 | 生成文件 |
  |---|---|
  | `hdl_tracer_live.json` | `hdl.json` |
  | `super_lio_tracer.yaml` | `super_lio.yaml` |
  | `loc_refine_tracer.yaml` | `loc_refine.yaml` |
  | `loc_trust_tracer.json` | `loc_trust.json` |
  | `goal_resume_tracer.json` | `goal_resume.json` |
  | `astar_planner_tracer.json` | `astar_planner.json` |
  | `pure_pursuit_tracer.json` | `pure_pursuit.json` |
  | `cmd_gate_tracer.json` | `cmd_gate.json` |
  | `tracer_mini.json` | `chassis.json` |
  | `MID360_tracer.json` | `lidar.json` |
  | `tracer_nav.yml` | — |
  | 车上的 `opt/nav-bridge/tracer.json`，复制为 `bridge_installed.json` | — |

  `cloud_to_scan.json` 没有基准文件，对比 `cloud_to_scan.h:14` 的默认值。

- [ ] **Step 1：写失败的测试** `test_golden_configs.py`：
  - `each_config_matches_golden`：参数化跑上表每一对，用 `semantic_equal(a, b)` 比较（忽略 `_` 开头的键，浮点差 ≤ 1e-6）。
    - `odom_robo` 单独比较，平移差 ≤ 1e-3；
    - 生成结果比基准多出的键只允许是任务 1 新加的配置项，而且取值必须等于代码默认值：pure_pursuit 的 `min_linear_vel: 0.0`、`final_heading_min_angular_vel: 0.15`、`final_heading_gain: 1.5`，hdl 的 `imu.acceleration_unit: "g"`。其他多出或缺少的键都算失败。
  - `cloud_to_scan_matches_code_defaults`：z 0.10..0.60，range 0.15..8.0；角度和步长不写（用代码默认值）。
  - `no_physical_value_in_module_defaults`：新建的 `*_default.*` 里找不到 0.414、192.168.2.、`can_usb`、`garage_20261121`。
  - `render_is_deterministic_and_env_isolated`：同样的输入渲染两次，写出的字节相同；加一个无关环境变量 `FOO=1` 结果也不变。
- [ ] **Step 2：确认失败：** `python3 -m pytest -q tools/profile/tests/test_golden_configs.py`
- [ ] **Step 3：实现。** 写 Tracer 档案、场地档案、两个驱动描述、各模块默认文件、`render_configs.py`。复制模型文件：从 Studio 仓库 `plugins/dviz/assets/tracer_mini.stl` 复制，`NOTICE.md` 写明来源 tracer-mini-ros2（Apache-2.0）。
- [ ] **Step 4：确认通过：** `python3 -m pytest -q tools/profile/tests`
- [ ] **Step 5：提交** `feat(profile): render node configs from the Tracer profile; golden equality`

### Task 4: 数据流、`bridge.json`、`bringup.env` 生成和命令行

**Files:** 见文件结构表的第 5 行。

**Interfaces：**
- Consumes：任务 2、3。
- Produces：

```python
# render_dataflow.py
def render_dataflow(robot, site, repo) -> str           # YAML 文本；驱动未实现时 raise ProfileError("... not implemented")
def render_bridge(robot, env, repo) -> dict             # 模板 + 档案；robot_model_sha256 用 hashlib 算
def render_bringup_env(robot) -> str                    # KEY=VALUE 行，见下
# render.py
# render.py --robot NAME --site NAME [--configs-only] [--repo DIR] [--env-file FILE]
#   写 apps/<apps_dir>/<dataflow_name>.gen.yml 和 apps/<apps_dir>/gen/*；成功 0，ProfileError 2（stderr 一行原因）
```

- **数据流：**
  - 通用部分放在 `templates/dataflow_common.yml`：除雷达和底盘之外的所有节点块，用占位符 `@LIDAR@`、`@CHASSIS@`、`@GEN@`、`@MAP_PCD@`；
  - 雷达和底盘的节点块来自驱动描述。
  - 和基准 `tracer_nav.yml` 比，只允许以下差别：
    - 配置路径指向 `gen/`；
    - `super_lio`、`loc_refine`、`loc_trust`、`cloud_to_scan` 多了 `args`。
- **`bringup.env` 的键：**
  - `ROBOT_ID`、`DATAFLOW_NAME`、`DATAFLOW_FILE`（`<dataflow_name>.gen.yml`）、`APPS_DIR`；
  - `CHASSIS_NODE`（底盘节点 id）、`WAIT_PING`（空格分隔）、`WAIT_LINK`（空格分隔）、`CONFLICTING_USER_UNITS`（空格分隔）。
- **`bridge.json`：**
  - 模板里的默认值照抄 Studio 仓库 `runtime/nav-bridge/config/tracer.json`（listen、inputs、rates_hz、颜色、线宽、log_forward）；
  - 档案提供 `robot_id`、`map_yaml`、`map_pcd`、`footprint`、`robot_model`（取 `studio.model.file` 的文件名主干，Tracer 是 `tracer_mini`）、`robot_model_file`（绝对路径）、`robot_model_color`、`robot_model_pose`、`robot_model_sha256`；
  - `cmd.goal_enabled` 只在 env 里 `NAV_VIZ_CMD_GOAL_ENABLED=1` 时为 true。

- [ ] **Step 1：写失败的测试** `test_golden_dataflow.py`：
  - `dataflow_matches_golden`：解析后逐个节点比较 id、path、env、inputs（来源和 queue_size）、outputs、重启策略，只允许上面列的差别；
  - `bridge_matches_installed_when_enabled`：`env={"NAV_VIZ_CMD_GOAL_ENABLED":"1"}` 时，除 `robot_model_*` 以外等于 `bridge_installed.json`；不设时 `cmd.goal_enabled` 为 false；
  - `bringup_env_values`：`WAIT_PING=192.168.2.158`、`WAIT_LINK=can_usb`、`CHASSIS_NODE=tracer`、`DATAFLOW_NAME=tracer-nav`；
  - `cli_writes_files_and_exits_2_on_error`：在临时 `--repo` 副本里跑命令行，生成文件齐全；档案写错字段时退出码 2，stderr 有字段路径；
  - `unimplemented_driver_refuses_dataflow_but_configs_only_ok`：底盘驱动 `implemented: false` 时完整生成退出 2，`--configs-only` 退出 0。
- [ ] **Step 2：确认失败：** `python3 -m pytest -q tools/profile/tests`
- [ ] **Step 3：实现。** `.gitignore` 加 `apps/*/gen/` 和 `apps/*/*.gen.yml`。
- [ ] **Step 4：确认通过**（同上）。
- [ ] **Step 5：提交** `feat(profile): render dataflow, bridge.json and bringup.env; render.py CLI`

### Task 5: 切换到生成结果、Go2 草稿、文档

**Files:** 见文件结构表的第 6、7 行。

- **`autostart.sh`**（仍放在 `apps/tracer/`，`dora-nav.service` 不改）：
  - 读 `ROBOT`（默认 `tracer_mini`）和 `SITE`（默认 `garage_20261121`）；
  - 先跑 `python3 ../../tools/profile/render.py`，再 `source` 生成的 `bringup.env`；
  - 雷达 IP、CAN 口、要拒绝的 ROS 单元、数据流名和文件都来自 `bringup.env`；
  - 生成失败时：`gen/` 和 `.gen.yml` 都还在（上次成功生成的），就用它们，并在 stderr 打印 `dora-nav: profile render failed (<原因>) -- using the last good render from <时间>`；不在，就 `exit 1`；
  - 别的逻辑不变：可视化叠加、兜底启动、等待桥节点的起始日志行。
- **`viz_overlay.py` 和 `viz_bridge.yml.in`：**
  - `@CHASSIS@` 取 `CHASSIS_NODE`；
  - 叠加结果写到 `<dataflow_name>.viz.yml`（Tracer 上是 `tracer-nav.viz.yml`；以前叫 `tracer_nav.viz.yml`，`.gitignore` 一并更新）；
  - 没有设置 `NAV_VIZ_BRIDGE_CONFIG` 时，用 `gen/bridge.json`。
- **删除和搬迁：**
  - 删除现在的 `*_tracer.*`、`hdl_tracer_live.json`、`tracer_mini.json`、`MID360_tracer.json`、`tracer_nav.yml`。它们已经在 `tests/golden/tracer_mini/`；
  - 6 个节点代码里的默认配置路径改为指向各自的中性默认文件；
  - 4 个 gtest 改读 `tests/golden/tracer_mini/` 里的同名文件；
  - `apps/super_lio.yml` 明确传 `args`，指向中性默认文件；
  - `apps/nav_sim2d.yml` 的 4 个配置改为 `tracer/gen/…`，开头注释写"先运行 render.py --configs-only"。
- **Go2 草稿档案** `robots/go2_mid360/robot.yaml`：
  - 值取自 Go2 参照资料：`robot_id` `go2`；`base_link` (0, 0, 0.30)；`mount` 由 `base_link` 下的 (0.15825, 0, 0.14451)、pitch 0.2618 换算到 `base_footprint`；轮廓 ±0.35 × ±0.155；`max_linear` 0.2，`min_linear` 0.2；网络 nic `eno1`，host 192.168.123.101，lidar 192.168.123.20；
  - 底盘驱动 `go2_twist`，`implemented: false`，参数里写 DDS domain 0、话题 `/cmd_vel`、CycloneDDS 配置路径占位；
  - 不配 Studio 模型。
- **文档：**
  - `docs/CHASSIS_CONTRACT.md`：设计 §6；
  - `docs/ROBOT_PROFILE.md`：字段说明、怎么加一台车、命令行用法、一致性测试；
  - `apps/tracer/README.md`：更新开机流程。

- [ ] **Step 1：写失败的测试：**
  - `test_viz_overlay.py`（用现有的 `DORA_DRYRUN` 测试架子）：
    - `autostart_renders_then_starts_generated`：桩记录下来的 dora 调用里，启动的是 `tracer-nav.gen.yml`（或加了桥节点的 `tracer-nav.viz.yml`）；
    - `render_failure_uses_last_good`：用一个会失败的 `render.py` 桩；`gen/` 已存在时照样启动，stderr 有 "last good render"；
    - `render_failure_without_last_good_exits`：没有 `gen/` 时以非零退出，桩没有收到任何 `start`；
    - `chassis_placeholder_filled`：叠加结果里的底盘输入是 `tracer/state`。
  - `test_go2_draft.py`：
    - `go2_profile_validates`；
    - `go2_configs_only_renders`：生成的 hdl `lidar_to_base_link` 里 pitch 是 −0.2618，误差 1e-6，平移和任务 2 的期望值一致；
    - `go2_full_render_refuses`：退出码 2，消息含 `go2_twist` 和 "not implemented"。
  - 已有 gtest 改路径后全部通过。
- [ ] **Step 2：确认失败：**
  - `cd apps/tracer && python3 -m pytest -q test_viz_overlay.py`
  - `python3 -m pytest -q tools/profile/tests`
- [ ] **Step 3：实现。**
- [ ] **Step 4：确认通过：**
  - 上面两个 pytest；
  - 重新构建 `$HOME/nvme/dora-lab/tmp/dora-nav-build` 后 `ctest` 全部通过；
  - `bash -n apps/tracer/autostart.sh`；
  - `python3 tools/profile/render.py --robot tracer_mini --site garage_20261121` 在真实仓库里生成成功；
  - 把生成的文件和 `tests/golden` 再用一致性测试比一遍。
- [ ] **Step 5：提交**（可以分几个提交）：
  - `refactor(apps): autostart renders the robot profile; tracer configs move to tests/golden`
  - `feat(profile): Go2 draft profile; chassis contract and profile docs`

### Task 6: 桥节点提供模型（Studio）

**Files:** 见文件结构表"Studio"的第 1 行。先建分支：`git -C ~/nvme/dorobot-studio checkout -b feat/dviz-robot-profile d6ed4e6`。

**Interfaces（Produces）：**
- `NavStatus.robot_model_sha256: Option<String>`（`#[serde(default)]`）。
- `BridgeConfig` 新字段：
  - `robot_model_file: Option<String>`；
  - `robot_model_color: [u8; 4]`，默认 [64, 64, 64, 255]；
  - `robot_model_pose: PoseCfg { xyz: [f64; 3], rpy: [f64; 3] }`，默认全 0；
  - `robot_model_sha256: Option<String>`。
- `model.rs`：
  - `pub fn load_model(cfg) -> Result<Option<ModelAsset>, String>`：没有文件时 `Ok(None)`；超过 4 MiB、读不了、扩展名不是 stl / obj / glb 时返回 `Err`；
  - `pub struct ModelAsset { bytes: Vec<u8>, media_type: &'static str, sha256: String, color, pose }`；
  - media type：`model/stl`、`model/obj`、`model/gltf-binary`。
- **queryable `dviz/<robot_id>/model`**：
  - 回复用 `dviz_protocol::serialize_message(MvizMessage{msg_type: "model", data: {sha256, media_type, color, pose:{xyz,rpy}}}, Some(bytes))`；
  - 和命令用的 queryable 在同一个会话上，回复不阻塞；
  - 没有模型时不声明这个 queryable。
- **状态：** 有模型时 `robot_model_sha256 = Some(cfg.robot_model_sha256)`。sha 不在 Rust 里算；配置里没给 sha 时视为没有模型，打印一行 ERROR。

- [ ] **Step 1：写失败的测试：**
  - 协议：`nav_status_model_sha_defaults_none`。
  - 桥节点单元测试：
    - `missing_model_file_serves_nothing`：文件不存在，返回 `Ok(None)` 并打印 ERROR；`Bridge::start` 照常启动，状态里没有 sha；
    - `oversized_model_is_refused`：4 MiB + 1 字节的文件返回 `Err`；
    - `media_type_from_extension`；
    - `status_carries_model_sha`。
  - `zenoh_loop.rs`：
    - `model_query_returns_bytes_and_header`：用一个 1 KiB 的假 STL，回复解析后 bytes、sha、media_type、color、pose 都对；
    - `no_model_no_queryable`：没有模型时查询没有回复，按超时结束。
- [ ] **Step 2：确认失败：**
  - `cd runtime/nav-bridge && cargo test --locked`
  - `LIBRARY_PATH=$HOME/nvme/dora-lab/linkshim cargo test --locked -p dviz-protocol`
- [ ] **Step 3：实现。** README 加一节"模型"。仓库里的 `config/tracer.json` 不加模型文件，仍是示例。
- [ ] **Step 4：确认通过：**
  - 桥节点全部测试（`zenoh_loop` 连跑 2 遍）和 clippy；
  - 协议测试；
  - 插件两种构建的测试（`NavStatus` 加了字段）。
- [ ] **Step 5：提交** `feat(nav-bridge): serve the robot body model over a Zenoh queryable`

### Task 7: 插件取模型、缓存、显示（Studio）

**Files:** 见文件结构表"Studio"的第 2 行。

**Interfaces：**
- Consumes：任务 6 的回复格式和状态字段。
- Produces：
  - `SinkAction::ModelData { entity: String, bytes: Arc<Vec<u8>>, media_type: String, color: [u8;4], pose: ([f64;3],[f64;3]) }`。Rerun 接收端把它作为静态的 `Asset3D` 记在 `<robot>/robot/pose/model`，模型位姿用 `Transform3D` 表示，就是现在 `Model` 用的那个实体。
  - 会话里的 `ModelCache`：键是 sha。

**规则：**
- 每次连接，`note_robot_model` 第一次看到状态时：
  - 有 sha 而且缓存里有：直接排队 `ModelData`；
  - 有 sha 而缓存里没有：在短线程上查一次 `<prefix>/<robot_id>/model`，超时 3 s，和发命令的方式相同；回复里的 sha 和请求的一致才收下，存进缓存，排队 `ModelData`。查询进行中不重复发；失败或超时后 30 s 内不再查。
  - 没有 sha、只有名字：照旧用内嵌模型（现在的 `Model`）。
- 切换连接时清掉旧机器人，沿用交付②的逻辑；缓存不清。

- [ ] **Step 1：写失败的测试：**
  - `route` / `session` 单元测试：
    - `status_with_new_sha_fetches_once`：连续 5 条状态只发一次查询；
    - `cached_sha_queues_model_without_query`；
    - `old_bridge_uses_embedded_model`：状态里没有 sha、名字是 `tracer_mini`，排的是 `Model`；
    - `model_query_timeout_retries_after_30s_once`：用可控的时钟，29 s 内不重查，30 s 后只查一次。
  - `rerun_sink`：`model_data_logs_asset_with_pose`：Asset3D 的 blob 等于给的 bytes，media type 一致，颜色写进 albedo，静态 Transform3D 的平移等于 pose。
  - `loopback.rs`：`model_fetched_over_zenoh`：假的桥节点提供 queryable 和带 sha 的状态，2 s 内 sink 收到 `ModelData`。
- [ ] **Step 2：确认失败：** `LIBRARY_PATH=$HOME/nvme/dora-lab/linkshim cargo test --locked -p dorobot-plugin-dviz --features rerun`
- [ ] **Step 3：实现。** `robot_model.rs` 的内嵌模型保留，作为回退。
- [ ] **Step 4：确认通过：**
  - 插件两种构建的测试；
  - `dorobot-flex --no-default-features --test plugins`；
  - clippy `--no-deps`（不新增问题）。
- [ ] **Step 5：提交** `feat(dviz): fetch the robot model from the bridge and cache it by sha`

### Task 8: Studio 的回放和仿真测试改用生成的配置

**Files:** `runtime/nav-bridge/tests/replay/{nav_replay.yml.in,run_replay.sh}`、`runtime/nav-bridge/tests/sim/{nav_sim_cmd.yml.in,run_sim.sh}`

- 模板里引用 DORA_NAV `*_tracer.*` 的地方，都改成 `@DORA_NAV@/apps/tracer/gen/<文件>`（任务 3 的文件名）。
- 两个脚本渲染模板之前，先运行 `python3 $DORA_NAV/tools/profile/render.py --robot tracer_mini --site garage_20261121 --configs-only`。失败就退出，并说明原因。
- 回放的桥节点配置仍用 Studio 仓库的 `config/tracer.json`，不变。

- [ ] **Step 1：** 修改。`RENDER_ONLY=1` 跑两个脚本，WORK 用全新的目录：渲染成功，结果里没有 `_tracer` 字样；`bash -n` 两个脚本。
- [ ] **Step 2：提交** `test(nav-bridge): replay and sim use the DORA_NAV generated configs`

### Task 9: 离线验证（主控执行；运行 dora 前问用户）

- [ ] 在 DORA_NAV 的 `$HOME/nvme/dora-lab/tmp/dora-nav-build` 构建出的二进制不进 `build/`。离线回放和仿真跑的是 `build/` 里的旧二进制。由于任务 1 的改动默认值不变，旧二进制读新生成的配置，结果应当和以前一样。这一轮验证的是"配置和数据流等价"。
- [ ] `run_sim.sh` 加 `check_cmds.sh`：10 项全部通过。
- [ ] `run_replay.sh` 加 `dviz_probe --expect`：通过。

### Task 10: 部署和实车（主控执行；每一步先问用户，用户同意后才做）

按下面的顺序做，不跳步。每一步后面写了检查；检查不过就停下，告诉用户，按本节末尾的"回滚"恢复。命令里的 `$D` 是部署当天的日期（`D=$(date +%Y%m%d)`，先确认时钟已对时）。

**0. 前提**（都满足才开始）
- 任务 9 通过：`run_sim.sh` + `check_cmds.sh` 10 项全过；`run_replay.sh` + `dviz_probe --expect` 通过。
- 两套 pytest 全过（在开发 worktree `/home/nvidia/nvme/dora-lab/tmp/DORA_NAV-profile`）：`python3 -m pytest -q tools/profile/tests`；`cd apps/tracer && python3 -m pytest -q test_viz_overlay.py`。
- 在临时构建目录（`$HOME/nvme/dora-lab/tmp/dora-nav-build-profile`，不是 `build/`）里 `cmake --build … -j8` 和 `ctest --test-dir …` 通过；只有 `super_lio_app_paths` 允许失败，原因是 worktree 里没有 `build/`（裁定 R4），第 4 步在主检出里复查。
- Studio 桥 `cd runtime/nav-bridge && cargo test --locked` 全过。
- 车停着，没有武装（这次开机后没人 arm 过；不确定就先 `tools/tracer_ctl.py disarm`，打印 ok），遥控器在手边。
- 记下现状，写进进度文档：`git -C ~/nvme/DORA_NAV log --oneline -1`（应是 `feature/viz-costmap` 的 `06fac01`）、`git -C ~/nvme/DORA_NAV status --short`（应为空）、`systemctl --user is-active dora-nav`、`cat ~/.config/dora-nav/env`。
- 部署期间不要重启 Orin。万一重启了，`dora-nav` 会按当时检出和编译的内容自启：先 `systemctl --user stop dora-nav`，再从中断的那一步继续。

**1. 备份**（三份都要有，回滚靠它们）
```bash
D=$(date +%Y%m%d)
cp -a ~/.config/dora-nav/env ~/.config/dora-nav/env.bak-$D
cp -a ~/nvme/dora-lab/opt/nav-bridge ~/nvme/dora-lab/opt/nav-bridge.bak-$D
mkdir -p ~/nvme/dora-lab/backup && cp -a ~/nvme/DORA_NAV/build ~/nvme/dora-lab/backup/build.bak-06fac01
```
- `build/` 的备份是 `06fac01` 编译出的、正在跑的二进制（约 1.8 GB）。放在仓库外面：放在 `~/nvme/DORA_NAV/` 里会作为未跟踪目录出现在 `git status` 里。CMake 构建目录里写的是绝对路径，所以只能恢复回原来的位置 `~/nvme/DORA_NAV/build`。
- 检查：`diff -rq ~/nvme/DORA_NAV/build ~/nvme/dora-lab/backup/build.bak-06fac01` 没有输出；`ls -la ~/nvme/dora-lab/opt/nav-bridge.bak-$D`（`dorobot-nav-bridge`、`tracer.json`）；`cmp ~/.config/dora-nav/env ~/.config/dora-nav/env.bak-$D`。

**2. 停 `dora-nav`：在切分支、编译之前**
```bash
systemctl --user stop dora-nav
systemctl --user is-active dora-nav                  # inactive
source ~/dora-lab/env.sh && dora list                # 没有 tracer-nav
```
- `autostop.sh` 最后做 `dora destroy`，所以 `dora list` 报连不上 coordinator 也说明什么都没在跑。
- **为什么一定要先停：**
  - 旧数据流 `tracer_nav.yml` 里 `super_lio` 不带 `args`，靠节点的默认路径读 `super_lio_tracer.yaml`。新编译的 `super_lio` 不带参数时读 `super_lio_default.yaml`，那里的外参是单位变换。
  - `super_lio` 配了 `restart_policy: on-failure`，会自己重启（IMU 回绕时退出码 3）。如果数据流还在跑时 `build/` 里的二进制被换掉，它一重启就是"新二进制 + 旧数据流"：用单位外参，定位悄悄变错，车可能正在导航。
  - 另外，切分支会删掉旧数据流还在引用的 `*_tracer.*` 配置文件，节点一重启就读不到。

**3. 主检出切到 `feature/robot-profile`**
```bash
cd ~/nvme/DORA_NAV
git status --short                                                       # 必须为空
git -C /home/nvidia/nvme/dora-lab/tmp/DORA_NAV-profile switch --detach   # 开发 worktree 放开这个分支
git merge-base --is-ancestor HEAD feature/robot-profile && echo fast-forward   # 06fac01 是它的祖先
git checkout feature/robot-profile
git log --oneline -1 && git status --short                               # 分支头（写进度文档）；仍为空
```
- `feature/robot-profile` 现在正被开发 worktree 检出，git 不允许两个 worktree 检出同一个分支，所以先把开发 worktree 切成分离头指针。文件都留着，`.superpowers/` 里的记录也不动。
- 不是快进（`fast-forward` 没打印）就停下：说明主检出不在 `06fac01`。

**4. 重新编译 `build/`，跑 ctest**
```bash
cd ~/nvme/DORA_NAV
cmake --build build -j8 2>&1 | tail -3
ctest --test-dir build 2>&1 | tail -5         # 全部通过，包括 super_lio_app_paths
```
- 有一项失败就回滚。

**5. 装新的桥节点**（`feat/dviz-robot-profile` 的头，和任务 9 用的是同一个提交）
```bash
cd ~/nvme/dorobot-studio && git status --short && git log --oneline -1
cd runtime/nav-bridge && export TMPDIR=$HOME/nvme/dora-lab/tmp
LIBRARY_PATH=$HOME/nvme/dora-lab/linkshim cargo build --release --locked
./install.sh /home/nvidia/nvme/dora-lab/opt/nav-bridge      # 或者第二个参数给任务 9 用过的 release 二进制
```
- `install.sh` 打印 `NAV_VIZ_BRIDGE=…`、`NAV_VIZ_CMD_GOAL_ENABLED=1` 和一行说明 `ROBOT` / `SITE` 的注释。如果打印了 `NAV_VIZ_BRIDGE_CONFIG=…`（旧版 `install.sh`），不要照抄。
- 它也会把仓库里的 `config/tracer.json` 装到 `opt/nav-bridge/tracer.json`（`goal_enabled: false`）。没有 `NAV_VIZ_BRIDGE_CONFIG` 时桥不读它。
- 检查：`/home/nvidia/nvme/dora-lab/opt/nav-bridge/dorobot-nav-bridge --help` 打印 `usage: dorobot-nav-bridge <config.json> …`。

**6. env 文件：整个文件正好是这四行**
```
NAV_VIZ_BRIDGE=/home/nvidia/nvme/dora-lab/opt/nav-bridge/dorobot-nav-bridge
NAV_VIZ_CMD_GOAL_ENABLED=1
ROBOT=tracer_mini
SITE=garage_20261121
```
- 没有 `NAV_VIZ_BRIDGE_CONFIG`：设置了它，它仍然优先于生成的 `gen/bridge.json`，桥就没有模型，命令通道也按旧文件走。
- `NAV_VIZ_CMD_GOAL_ENABLED` 必须正好是 `1`。
- 检查：
  - `diff ~/.config/dora-nav/env.bak-$D ~/.config/dora-nav/env`：只少了 `NAV_VIZ_BRIDGE_CONFIG` 那一行，多了后三行。备份里还有别的行时，先问用户，不要自己删。
  - `grep -c NAV_VIZ_BRIDGE_CONFIG ~/.config/dora-nav/env` 是 0。
  - `stat -c %a ~/.config/dviz/cmd_token` 是 600：没有令牌时，命令通道即使打开了也是关的。

**7. 第一次生成，手动跑**（带 `--env-file`，和开机时 systemd 读进环境的值一样）
```bash
cd ~/nvme/DORA_NAV
python3 tools/profile/render.py --robot tracer_mini --site garage_20261121 --env-file ~/.config/dora-nav/env; echo exit=$?
python3 -c 'import json; b = json.load(open("apps/tracer/gen/bridge.json")); print(b["cmd"]["goal_enabled"], b["robot_model_file"], b["robot_model_sha256"])'
sha256sum robots/tracer_mini/model/tracer_mini.stl
grep '^RENDER_ID=' apps/tracer/gen/bringup.env; grep '^# render id:' apps/tracer/tracer-nav.gen.yml
grep -c _comment apps/tracer/gen/lidar.json
```
- `exit=0`，打印 `render.py: robots/tracer_mini + sites/garage_20261121 -> tracer-nav.gen.yml + /home/nvidia/nvme/DORA_NAV/apps/tracer/gen (13 files), render id <ID>`。
- `goal_enabled` 是 `True`。
- `robot_model_file` 是 `/home/nvidia/nvme/DORA_NAV/robots/tracer_mini/model/tracer_mini.stl`，`robot_model_sha256` 等于 `sha256sum` 的结果。
- `RENDER_ID`、数据流开头的 `# render id:`、打印的 `<ID>` 三个相同。
- `lidar.json` 里 `_comment` 出现 0 次。

**8. 启动 `dora-nav`（先问用户）**
```bash
systemctl --user start dora-nav                        # 带桥会多等最多约 20 s
journalctl --user -u dora-nav -b --no-pager | tail -20
source ~/dora-lab/env.sh && dora list
```
逐项检查（`<uuid>` 取自 `dora list`，日志在 `~/nvme/DORA_NAV/apps/tracer/out/<uuid>/`）：
- **日志（journal）：**
  - 有生成那一行，render id 和第 7 步相同（同样的输入、同样的 `NAV_VIZ_CMD_GOAL_ENABLED`，输出逐字节相同）；
  - 有 `dora-nav: tracer-nav is Running with the viz bridge (15 nodes)`；
  - 没有 `profile render failed`，也没有 `without the bridge`。
- **数据流：**
  - `dora list` 里 `tracer-nav` 是 `Running`，15 个节点；
  - `cat apps/tracer/.started_name` 是 `tracer-nav`；
  - 日志目录还是 `apps/tracer/out/<uuid>/`，每个节点一个 `log_<节点>.jsonl`。
- **`log_viz_bridge.jsonl`** 里有：
  - `nav-bridge: started by Dora`；
  - `nav-bridge: goal/initialpose commands enabled`；
  - `nav-bridge: robot model /home/nvidia/nvme/DORA_NAV/robots/tracer_mini/model/tracer_mini.stl (model/stl, <n> bytes, sha256 <第 7 步的 sha>) on dviz/tracer/model`。
- **各节点：**

  | 日志 | 应有的行 |
  |---|---|
  | `log_livox.jsonl` | `Init lds lidar successfully!` |
  | `log_super_lio.jsonl` | `[super_lio_dora] parameters: gen/super_lio.yaml` |
  | `log_loc_refine.jsonl` | `[loc_refine_dora] parameters gen/loc_refine.yaml` |
  | `log_cloud_to_scan.jsonl` | `[cloud_to_scan] z 0.1..0.6 m, range 0.15..8 m` |
  | `log_cmd_gate.jsonl` | `max_vx 0.200000, max_wz 0.600000; starts DISARMED` |
  | `log_tracer.jsonl` | `[tracer_dora] gen/chassis.json: port can_usb, caps 0.2 m/s / 0.6 rad/s`，以 `DISARMED (listening only)` 结尾 |
- **车前检查：** 等到可信（约 40 s），`python3 ~/dora-lab/nav_test/m5/live_drive.py preflight` 三项 OK（`loc_trust` status 0、`loc_refine` TRACKING、底盘正常），位姿和车实际停的位置相符。

**9. epyc 上的 Studio**
- 把 Studio 更新到 `feat/dviz-robot-profile` 的头（和第 5 步同一个提交），编译，重启。
- 连上 `tracer`，检查 Studio 的 stderr：
  - `dviz: querying dviz/tracer/model for the robot body model <sha 前 12 位>` 恰好一行；
  - `dviz: got the robot body model <sha 前 12 位> (model/stl, <n> bytes)` 恰好一行；
  - 车的模型画在车的位姿上。
- 断开再连：不再查询（模型按 sha 缓存）。
- 已知限制：模型的 sha 在一次连接里不变。桥换了模型重启以后，Studio 要重连才会取新模型。

**10. 实车**
- 用 `2D Pose Estimate` 在车的真实位置给初始位姿（定位已经对的话可以跳过）。
- 用户说 go 以后：
  1. `tools/tracer_ctl.py arm`（打印 ok）；
  2. 用 Studio 的 `2D Goal Pose` 发一个短目标（前方空地，≤ 1 m）；
  3. 看到点（`goal_status` SUCCEEDED）；
  4. `tools/tracer_ctl.py disarm`。
- 可选（用户可以跳过）：车静止时按 Studio 的 E-STOP，安全门进入急停并撤防，再 `tools/tracer_ctl.py release`。

**11. 仓库外引用旧文件或旧默认值的脚本**

逐个问用户是更新还是停用，结果写进进度文档：

| 脚本 | 问题 |
|---|---|
| `~/nvme/dora-lab/nav_test/m5/rehearse_fault.py`（第 1、11 行） | 读 `apps/tracer/tracer_nav.yml`（已删；现在是生成的 `tracer-nav.gen.yml`） |
| `~/nvme/dora-lab/nav_test/m3_calib.sh`（第 4 行） | 默认 `loc_trust_tracer.json`（已删；现在是 `gen/loc_trust.json` 或 `tests/golden/tracer_mini/`） |
| `~/nvme/dora-lab/nav_test/trust_replay.py`（第 14 行） | 同上 |
| `~/nvme/dora-lab/nav_test/m5/livox_exit_check.sh`（第 12 行） | `LIVOX_CONFIG` 指向 `MID360_tracer.json`（已删；现在是 `gen/lidar.json`） |
| `~/nvme/dora-lab/nav_test/superlio_{smoke,bag,loop,twist,cloudbody}.yml`、`reloc_smoke.yml`、`hdl_cloudbody_smoke.yml`、`hdl_missing_map.yml`、`~/nvme/dora-lab/live/apps/super_lio_live.yml` | `super_lio`（`reloc_smoke.yml` 还有 `loc_refine`）不带 `args`。重新编译以后读中性默认配置：`super_lio_default.yaml` 的外参是单位变换。要用就补 `args:`，指向一份 `render.py --configs-only --out <目录>` 生成的配置 |
| `~/nvme/tracer-mini/RUNBOOK-tracer-nav.md:277` | 写的是 `apps/tracer/tracer_nav.yml` |

**12. 进度文档**

`docs/superpowers/plans/2026-11-24-robot-profile-progress.md`（中文），写：
- 各任务的提交；
- 测试数字；
- 离线和实车结果（含第 7、8 步的 render id、sha）；
- 裁定；
- 第 11 步的处理。

**回滚**（任何一步检查不过，或者用户要求）
```bash
systemctl --user stop dora-nav
cd ~/nvme/DORA_NAV && git checkout feature/viz-costmap && git log --oneline -1      # 06fac01
mv build ~/nvme/dora-lab/backup/build.failed-$D && cp -a ~/nvme/dora-lab/backup/build.bak-06fac01 build
cp -a ~/.config/dora-nav/env.bak-$D ~/.config/dora-nav/env
mv ~/nvme/dora-lab/opt/nav-bridge ~/nvme/dora-lab/opt/nav-bridge.failed-$D && cp -a ~/nvme/dora-lab/opt/nav-bridge.bak-$D ~/nvme/dora-lab/opt/nav-bridge
systemctl --user start dora-nav
source ~/dora-lab/env.sh && dora list                 # tracer-nav Running，15 个节点
rm -rf apps/tracer/gen apps/tracer/*.gen.yml apps/tracer/tracer-nav.viz.yml apps/tracer/.started_name apps/sim_gen
git status --short                                    # 为空
```
- 旧数据流不读 `gen/` 和 `*.gen.yml`，所以最后删也可以；`06fac01` 的 `.gitignore` 不忽略它们，不删的话 `git status` 不干净。
- 第 3 步之前回滚只需要恢复 env 和 `opt/nav-bridge`（如果动过），再启动。
- 开发 worktree 想回到分支上：`git -C /home/nvidia/nvme/dora-lab/tmp/DORA_NAV-profile switch feature/robot-profile`（主检出已经不在这个分支上时才行）。
- `build.failed-$D`、`nav-bridge.failed-$D` 留着查原因，以后再删。
