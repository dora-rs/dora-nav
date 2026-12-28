# 双通道全局规划

图中只有 C++17 规划器和有限输入兼结果展示节点。无需定位进程、传感器、底盘或 ROS。运行器只用 Python 3 标准库，节点使用 Dora C API。

在 Linux x86_64 上准备 GCC 11、CMake 3.22、Make、nlohmann-json3-dev、libyaml-cpp-dev 和 Python 3。安装 Dora 1.1.0 的独立 CLI 和 C SDK。以下命令从仓库根目录开始，将依赖和运行文件写到新的外部目录。

```bash
set -eu
work=$(mktemp -d)
base=https://github.com/dora-rs/dora/releases/download/v1.1.0
mkdir "$work/sdk" "$work/bin"
curl -fL "$base/dora-c-libraries-x86_64-unknown-linux-gnu.tar.gz" -o "$work/sdk.tar.gz"
curl -fL "$base/dora-cli-x86_64-unknown-linux-gnu.tar.gz" -o "$work/cli.tar.gz"
echo "8873dcd068c59572669cd33f071e30989543679b5e4fdeb647939f042ee66340  $work/sdk.tar.gz" | sha256sum -c -
echo "2b1600f33187c552f98e52f7280318808e1e2ed491c6a8340dea104dbba0c85b  $work/cli.tar.gz" | sha256sum -c -
tar xzf "$work/sdk.tar.gz" -C "$work/sdk" --strip-components=1
tar xzf "$work/cli.tar.gz" -C "$work/bin" --strip-components=1
export PATH="$work/bin:$PATH"
dora --version
cmake -S . -B "$work/build" -DCMAKE_BUILD_TYPE=Release -DDORA_ROOT="$work/sdk" \
  -DBUILD_GLOBAL_PLANNER=ON -DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF \
  -DBUILD_LOCALIZATION=OFF -DBUILD_ODOMETRY=OFF -DBUILD_MAPPING=OFF \
  -DBUILD_LOCAL_PLANNER=OFF -DBUILD_GOAL_PUBLISHER=OFF -DBUILD_PERCEPTION=OFF \
  -DBUILD_VISUALIZATION=OFF -DBUILD_SAFETY=OFF -DBUILD_SIM2D=OFF
cmake --build "$work/build" -j2 --target astar_planner_dora_node astar_demo
p=modules/planner/global_planner/astar_planner_dora
env -u PLANNER_MAP python3 apps/astar_global_planning/run_example.py \
  --planner "$work/build/$p/astar_planner_dora_node" --work-dir "$work/run"
```

已有匹配 SDK 和 CLI 可直接从 CMake 步骤开始，指定对应路径。非标准构建目录请显式构建两个目标并放在一起。运行器在外部工作目录生成配置、地图、步骤和 `dataflow.yml`，调用 `dora run dataflow.yml`。请使用专用目录，重跑会替换同名文件。正常自动退出，Ctrl+C 提前停止，单步等待上限 10 秒，总上限 90 秒。可在该目录检查 `results.jsonl`、`costmap.bin` 和 Dora 日志。

地图为 12 × 8 m，原点为零，分辨率 0.05 m，外墙厚 0.10 m。中墙占 x 从 5.5 到 6.5 m、y 从 2 到 6 m。点云每个占用格中心一个点，z 为零。关键帧数 1 表示一次合成快照，时间为仿真纳秒。半径 0.2 m 仅用于此示例，吸附关闭。

每次先等 `pose_ready` 确认本次位姿，再发目标。按关联号收齐状态及成功路径后才推进。G1 从 (1,3) 到 (11,3)，G2 从 (1,5) 到 (11,5)，G3 从 (10,4.5) 到 (2,3.5)。随后用独立 ID `G1-zones` 重用第一组坐标。观察下通道加价后改走上通道，撤销后回到下通道，禁行下通道后改走上通道，全部封闭时报 `no_path`，最后撤销并恢复。控制台显示长度、点数和时间。`elapsed_ms` 从该步发消息前到收齐结果，含调度、传输和接收端解析。

[配置与消息契约](../../modules/planner/global_planner/astar_planner_dora/README.md)
