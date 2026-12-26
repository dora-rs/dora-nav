# 时间轨迹的 Sim2D 闭环示例

在 Ubuntu 上准备 CMake、C++17、nlohmann-json3-dev、Python 3 和匹配架构的 Dora CLI 与 C SDK 1.1.0，参见[安装说明](../../docs/INSTALL_x86.md)。确保 PATH 中的 `dora --version` 为 1.1.0，DORA_ROOT 指向含 include/node_api.h 与 lib/libdora_node_api_c.a 的 SDK。示例仅在进程内使用合成地图和模拟底盘。

从检出根目录执行以下命令。将 SDK 路径改为本机安装位置。

```bash
export DORA_ROOT=/path/to/dora
mkdir -p ../O-28
work=$(mktemp -d "$(realpath ../O-28)/demo-XXXXXXXX")
cmake -S . -B "$work/build" -DCMAKE_BUILD_TYPE=Release \
  -DDORA_ROOT="$DORA_ROOT" -DCMAKE_DISABLE_FIND_PACKAGE_PCL=ON \
  -DBUILD_LOCAL_PLANNER=ON -DBUILD_SIM2D=ON -DBUILD_GLOBAL_PLANNER=OFF \
  -DBUILD_CHASSIS=OFF -DBUILD_DRIVER=OFF -DBUILD_LOCALIZATION=OFF \
  -DBUILD_ODOMETRY=OFF -DBUILD_MAPPING=OFF -DBUILD_GOAL_PUBLISHER=OFF \
  -DBUILD_PERCEPTION=OFF -DBUILD_VISUALIZATION=OFF -DBUILD_SAFETY=OFF
cmake --build "$work/build" -j2 --target time_parameterization_dora_node time_parameterization_demo
python3 apps/time_parameterization/run_example.py --build-dir "$work/build" --work-dir "$work/run"
```

脚本要求新的仓库外工作目录，写入带边墙的 14 × 10 m 栅格地图（0.05 m 分辨率，原点 0,0）、配置、偏移量和带绝对路径的 dataflow.yml，在其中执行 `dora run dataflow.yml`。可复制[默认配置](../../modules/planner/local_planner/time_parameterization_dora/config/example.json)，修改限值后添加 `--config 文件路径`，也可添加 `--offset-m 0.10` 从参考左侧开始。每次运行指定新目录。关闭 BUILD_SIM2D 仍可单独构建生产节点。

## 执行与记录

demo 首次收到 50 ms 的 pulse 后发送 A 直线，按目标、序号和可选 execution 等待 timing/trajectory 与 timing/timing_status，仿真完成后依次发送 B 直线接四分之一圆弧再直行、C 正弦弯。三个请求独立，Dora 定时器只负责调度。每次等待上限 10 秒，整图墙钟上限 90 秒。端口早关、身份不符、拒绝、超时或跟踪失败时非零退出，三例完成后自动退出。检查工作目录的状态文件和 out 下的节点日志。

每例记录 A、B 或 C 前缀的 path.json、trajectory.json、status.json 原始消息，steps.csv 逐步记录和 result.json 结果。CSV 的 t 为仿真秒，rx、ry、ryaw、rv、rw 为该时刻参考值，x、y、yaw、v、w 为同一时刻真值，cmd_v、cmd_w 为刚执行的指令。单位依次是 m、m、rad、m/s、rad/s。collisions 是障碍格心落入足迹的累计步数。

每例新建差速 Sim2D，足迹 0.50 × 0.36 m，理想定位和瞬时执行器。从静止开始，先 step(0)，再按 0.02 s 积分，命令有效期 0.10 s。用[轨迹插值](../../modules/planner/local_planner/time_parameterization_dora/README.md)提供速度与角速度前馈，用测得的纵向、横向和航向误差反馈修正。指令上限取轨迹速度与演示上限（1.5 m/s、2 rad/s）较小值，变化率限制为 1 m/s²、4 rad/s²。跟踪修正可能使实测加速度与参考不同。示例只支持时长 ≤120 s 的轨迹。参考结束后最多再运行 5 s，要求终点距离 ≤0.10 m 且实测线速、角速均为零持续 0.5 s，全程无碰撞、最大横向误差 ≤0.20 m。

## 另接规划器

在自己的数据流中使用模板的 timing 节点，把输入 path 换为 `astar_planner/path` 或 `smoother/smoothed_path`，并把两个输出接到支持时间轨迹的消费者。配置文件相对于数据流工作目录。demo 只配对自己的三条请求。上游可能只发失败状态，消费者须监听上游失败并设置请求超时，切换、拒绝或超时时废止旧轨迹。主线 Pure Pursuit 自行选速，不消费该时间曲线。示例跟随器不会向外发送底盘指令。
