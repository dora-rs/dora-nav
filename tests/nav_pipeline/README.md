# A* v2 到 Pure Pursuit 的闭环回归

[示例图](flow.yml.in) 用 Sim2D 的真值位姿合成 HDL 格式的定位状态，在行驶中注入 10 帧失联。目标为地图坐标 (3, 1) m。探针检查失联期间停车、恢复后的新规划、重新起步、到点和碰撞次数。使用真实的规划、平滑、时间参数化和控制节点。仿真中没有真实定位器、底盘或独立安全门。

## 运行

在仓库根目录执行。准备 CMake、C++17、GTest、Eigen、yaml-cpp、nlohmann-json 和 Dora 1.1.0 C SDK。Dora 图还需要同版 CLI、Python 的 dora-rs 和 pyarrow。

```bash
work="$(mktemp -d)"
cmake -S . -B "$work/build" -DDORA_ROOT="$DORA_ROOT" -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF -DBUILD_LOCALIZATION=OFF -DBUILD_MAPPING=OFF \
  -DBUILD_ODOMETRY=OFF -DBUILD_VISUALIZATION=OFF -DBUILD_PERCEPTION=OFF \
  -DBUILD_GOAL_PUBLISHER=OFF -DBUILD_SAFETY=OFF
cmake --build "$work/build" -j4
ctest --test-dir "$work/build" -R '^Pipeline\.' --no-tests=error --output-on-failure
python3 tests/nav_pipeline/run_flow.py --build "$work/build" --work-dir "$work/run"
```

CTest 在进程内另测禁行区截断路线、消息乱序、重复和过期、控制上下文不匹配、取消和旧版兼容。构建需要同时启用 BUILD_GLOBAL_PLANNER、BUILD_LOCAL_PLANNER、BUILD_SIM2D。独立运行的 Dora 图使用新的工作目录，结束后查看 `result.json`。15 秒时限用于停止图中的定时器，缺少成功结果会让脚本失败。

## 端口和版本

Pure Pursuit 的 `plan_input` 默认为 `legacy`。选择 v2 时只支持前向差速路径。给规划器和控制器发送同一份目标和位姿，控制器仍需 tick 和原有的传感器输入。

| plan_input | 控制器需要接收的规划结果 | 行为 |
|---|---|---|
| `legacy` | `path` | 原有普通或 Hybrid A*。拒绝只有路径的 A* v2 接线 |
| `astar_v2` | A* 的 `plan_status` 和 `path` | 直接跟踪经过检查的 A* 折线 |
| `timed_v2` | A* 的 `plan_status`、平滑器的 `smooth_status`、时间参数化的 `timing_status` 和 `trajectory` | 按轨迹上的空间进度限制 Pure Pursuit 的速度 |

在 timed_v2 模式下，将 A* 的 path 接到平滑器，再将 smoothed_path 接到时间参数化。三个状态端口都必须直达控制器。A* 配置 `interface_version: 2`，成功路径的 schema 仍为 `path/v1`。失败时上游可能只发状态。各端口允许乱序，控制器仅在最新一次尝试的成功消息齐全时跟踪。检查 plan_id、revision、goal_id、可选 execution、请求目标、实际端点和源 header。一个控制器只接一个规划器。每次任务使用唯一目标 ID，重启规划器时一起重启处理链，避免复用进程内的 plan_id。

A* 在能检查当前约束的阶段处理栅格中心引起的端点折返。下游平滑器只有静态图，v2 时检查原折线的净空并保留关键点及几何，避免把拐角切进动态禁行区。时间参数化仍拒绝超过 90 度的折返。控制器以最近点的参考线速度为上限，端点旁使用相邻的移动样本，另有角速度和执行额度限制。实际行驶时间和加速度取决于控制器、扫描和底盘，不能据此推定精确的到达时刻。

## 停车和恢复

- 建议按[示例配置](controller.json)在规划器和控制器同时启用 `require_loc_status`，将同一 `loc_status` 接入两者。规划器将配对的 generation、header_seq 放到 plan_status.localization。控制器检查自己的最新位姿与健康状态有相同的代号和序号，且不早于该次规划所用的定位帧，丢失或失联后要求更新的定位配对与新计划。
- v2 要求正的 `pose_timeout_s` 和 `path_timeout_s`。定位心跳沿用位姿超时。路径有效期从收到该次尝试的第一条消息起算，重复消息不会续期。A* 按事件重算，路径超时要覆盖预期行程，或安排新的规划请求。
- 规划失败、结果冲突、失联或超时会停用当前路径。下一控制周期输出零速，等待期间不报告到点。已撤销或过期的尝试不能靠重放恢复。必要时重新发起任务。
- 示例只用于仿真。部署时保留独立的命令超时、安全门、执行授权和急停，并验证场地地图、车体净空和传感器配置。
