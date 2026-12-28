# 路径平滑离线示例

从仓库根目录在 Ubuntu 上执行。需要 CMake、支持 C++17 的 GCC、nlohmann-json3-dev、Python 3、Dora CLI 和同架构 C SDK 1.1.0。按 [安装说明](../../docs/INSTALL_x86.md) 和 [CI 的 native 步骤](../../.github/workflows/ci.yml) 准备 SDK，设置 `DORA_ROOT` 指向含 `include/node_api.h` 和 `lib/libdora_node_api_c.a` 的目录。用 `dora --version` 核对 CLI。

一次构建（Bash）

```bash
build="$PWD/../build-smoothing"
cmake -S . -B "$build" -DDORA_ROOT="$DORA_ROOT" -DBUILD_LOCAL_PLANNER=ON \
  -DBUILD_{DRIVER,CHASSIS,LOCALIZATION,ODOMETRY,MAPPING,GLOBAL_PLANNER,GOAL_PUBLISHER,PERCEPTION,VISUALIZATION,SAFETY,SIM2D}=OFF \
  -DCMAKE_DISABLE_FIND_PACKAGE_PCL=ON
cmake --build "$build" -j2 --target path_smoother_dora_node path_smoothing_demo
```

每次运行指定新的外部目录

```bash
python3 apps/path_smoothing/run_example.py --build-dir "$build" --work-dir "$PWD/../smooth-run-01"
```

运行器写出完整的 `map.yaml`、`map.pgm`、`config.json`、`dataflow.yml`，随后在工作目录执行 `dora run dataflow.yml`。无需预启动 daemon。示例使用 12 × 8 m 静态地图，分辨率 0.05 m，原点为 (0,0)，外墙厚 0.10 m，中间障碍覆盖 x ∈ [5,7]、y ∈ [2,6] m。

C++ 发生器依次发送 L（单个直角）、Z（绕障多转角）、U（贴近障碍，需缩小圆角）。每条用目标和序号配对两个输出，收到后再发送下一条。终端与 `paths.jsonl` 展示原路径、平滑折线和状态。查看 `status.max_turn_rad` 与 `status.input_max_turn_rad` 比较最大转角，`kept_points` 只统计最终因障碍保留的角。详细定义见[模块说明](../../modules/planner/local_planner/path_smoother_dora/README.md)。

三条完成后自动退出。请求超时（10 秒）、数据流提前关闭或处理失败时检查终端和工作目录下的 Dora 日志。Ctrl+C 可中止。修改地图和配置后可在该外部目录重新执行 `dora run dataflow.yml`，这会重写 `paths.jsonl`。
