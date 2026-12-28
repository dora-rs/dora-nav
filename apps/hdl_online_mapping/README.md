# 独立在线建图示例

C++17 节点生成固定种子的非对称 3D 场景。移动的传感器采集部分可见区域，同时输出同时间域的 IMU。仿真 IMU 和雷达采用同一原点和轴向，加速度使用 m/s²，角速度使用 rad/s。发送姿态观测供图优化使用。接收端解码位姿、状态和地图快照，等待最后一帧的结果后结束数据流。示例需要 Dora 1.1.0 CLI 和 C SDK，运行环境可以离线，无需硬件和全局 daemon。

## 构建

在应用了 O-20 补丁的干净检出根目录执行。依赖安装见 [Ubuntu 构建说明](../../docs/INSTALL_x86.md)。确保 `DORA_ROOT` 下有 `include/node_api.h` 和 `lib/libdora_node_api_c.a`，`dora` 在 PATH 中，CMake 能找到 g2o 的 `g2o::solver_pcg` 等导出目标。g2o 使用仓库说明中的版本。若电脑同时安装了多个 g2o，通过 `-Dg2o_DIR` 选择对应 CMake 配置并保持运行时库一致。启用 BUILD_MAPPING 时顶层也会配置 lightning_lm_mapping，需要 glog 和 OpenCV。

```bash
BUILD="$(pwd)/../O-20/build/online-mapping-example"
cmake -S . -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DDORA_ROOT="$DORA_ROOT" \
  -DBUILD_MAPPING=ON -DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF \
  -DBUILD_LOCALIZATION=OFF -DBUILD_ODOMETRY=OFF -DBUILD_GLOBAL_PLANNER=OFF \
  -DBUILD_LOCAL_PLANNER=OFF -DBUILD_GOAL_PUBLISHER=OFF -DBUILD_PERCEPTION=OFF \
  -DBUILD_VISUALIZATION=OFF -DBUILD_SAFETY=OFF -DBUILD_SIM2D=OFF
cmake --build "$BUILD" --target hdl_graph_slam_dora_node hdl_mapping_demo -j2
```

## 运行

```bash
RUN="$(mktemp -d)"
python3 apps/hdl_online_mapping/run_example.py --build "$BUILD" --work-dir "$RUN"
```

启动脚本在新的空目录生成 YAML 和配置，然后运行 `dora run dataflow.yml`。输出中可见 `snapshot` 行的源时间、点数和 X 范围，以及 `position`、`frame` 行的位姿和状态。地图从首帧约 4 千点增长到约 9 千点，首个可见区域在更新后仍保留。末帧会看到非零 `imu.optimized_edges`，以及 `tracking` 和 `good` 状态。退出 PCD 为运行目录下的 `map.pcd`。测试实际道路时请使用对应的点云数据、时间基准和标定。

示例开启了 `map_saving.export_keyframes`，还会得到 `map.pcd.keyframes.csv`，记录退出时优化后的传感器平面位置和源时间。可直接[导出 A* v2 地图集](../../tools/map/README.md)。

```bash
python3 tools/map/export_map_set.py --pcd "$RUN/map.pcd" --source hdl_graph_slam \
  --z-min 0.12 --z-max 0.50 --out "$RUN/site"
```

[接口与参数说明](../../modules/mapping/hdl_graph_slam_dora/README.md)
