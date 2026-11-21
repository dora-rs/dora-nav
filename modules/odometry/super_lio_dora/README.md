# super_lio_dora：Super-LIO 激光惯性里程计（Dora 节点）

把 [Super-LIO](https://github.com/23garyd/Super-LIO)（提交 `885e9b4`）的核心原样拷进 `core/`（**GPLv3**，见 `LICENSE`、`PROVENANCE.md`），
用一个不含 ROS 的包装类 `DataWrapper` 取代原来的 `ROSWrapper`，做成 Dora 1.x 节点。算法本身一行没改。

## 输入 / 输出

| 名称 | 方向 | 格式 |
|---|---|---|
| `pointcloud` | 输入 | DORA_NAV **MID360** 二进制：`[u32 seq][4 pad][f64 时间戳 s][u8 lidar_id][3 pad]` + 每点 24 字节（`f32 x,y,z,intensity`、`u32` 相对时间 ns、`u8 tag`、`u8 line`、2 pad）。`livox_driver` 设 `POINT_CLOUD_FORMAT=MID360` |
| `imu` | 输入 | DORA_NAV IMU JSON：`header.timestamp`、`linear_acceleration`（Mid-360 单位 **g**，原样透传）、`angular_velocity` |
| `odom` | 输出 | 雷达频率，`lio.ros.robot_frame` 在 `lio.ros.global_frame` 下的位姿（Odometry JSON：`header{timestamp,seq,frame_id,child_frame_id}`、`pose{position,orientation}`、`twist{linear,angular}`；`twist.linear` 为机体系速度） |
| `odom_imu` | 输出 | 同上，IMU 频率（ESKF 预测），`twist.angular` 为陀螺状态 |
| `cloud_world` | 输出 | 去畸变后世界系点云，XYZI 二进制 `[f64 时间戳][u32 N][N×f32 x,y,z,intensity]`，每 `lio.output.pub_step` 帧一次 |

坐标关系与 ROS 版一致：IMU 在机器人系下的位置由 `lio.extrinsic.odom_robo` 给出，`odom` 输出的是机器人（Tracer 为 `base_footprint`）而不是 IMU 的位姿。

## 参数

`argv[1]` 指定 ROS 2 参数文件格式的 YAML（`/**: ros__parameters:`，点分键或嵌套都行），缺省为 `config/super_lio_tracer.yaml`（Tracer Mini + Mid-360，
与 ROS 版 `superlio_bringup/config/super_lio_tracer.yaml` 相同）。键名、类型、默认值与 Super-LIO ROS 节点完全一致。
`lio.map.save_map: true` 时，收到 Stop 后合并并保存地图到 `lio.map.save_map_dir`。

## 编译与测试

随 DORA_NAV 顶层一起编（`BUILD_ODOMETRY=ON`，默认开）；依赖 Eigen、PCL、glog、TBB、OpenMP、yaml-cpp、nlohmann-json、GoogleTest。

```bash
cmake -S . -B build [-DDORA_ROOT=<dora SDK>] [-DCMAKE_PREFIX_PATH=<依赖前缀>]
cmake --build build --target super_lio_dora_node test_super_lio_dora
ctest --test-dir build -R "super_lio|Mid360|ToLidarData|ImuJson|OdomJson|Xyzi|DataWrapper|ParamLoader"
```

测试包括：核心与上游逐文件一致（只允许 `super_lio.h` 的 3 行替换）、代码里没有 ROS 头文件、线格式、缓冲与同步（与 ROS 版逐行一致）、参数加载。

## 运行

```bash
cd modules/odometry/super_lio_dora && dora run dataflow.yml      # 实车：livox_driver(MID360) -> super_lio_dora
```
