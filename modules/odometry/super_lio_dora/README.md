# super_lio_dora：Super-LIO 激光惯性里程计（Dora 节点）

把 [Super-LIO](https://github.com/23garyd/Super-LIO)（提交 `885e9b4`）的核心原样拷进 `core/`（**GPLv3**，见 `LICENSE`、`PROVENANCE.md`），
用一个不含 ROS 的包装类 `DataWrapper` 取代原来的 `ROSWrapper`，做成 Dora 1.x 节点。算法本身一行没改。

## 输入 / 输出

| 名称 | 方向 | 格式 |
|---|---|---|
| `pointcloud` | 输入 | DORA_NAV **MID360** 二进制：`[u32 seq][4 pad][f64 时间戳 s][u8 lidar_id][3 pad]` + 每点 24 字节（`f32 x,y,z,intensity`、`u32` 相对时间 ns、`u8 tag`、`u8 line`、2 pad）。`livox_driver` 设 `POINT_CLOUD_FORMAT=MID360` |
| `pointcloud`（RoboSense） | 输入 | 或 **XYZITRR**（FLIO v1，`rslidar_sdk` 设 `POINT_CLOUD_FORMAT=XYZITRR`）。只解参数 `lio.dora.point_format` 声明的一种（`MID360` 或 `XYZITRR`，没写 = `MID360`；别的值节点启动失败），不按数据猜；生成器从雷达驱动描述的 `point_format` 填它。XYZITRR 的预处理照上游 `parseAiry`（最早的有限时间为 t0，按 `filter_rate` 抽点，去掉非有限点和盲区、量程以外的点，按时间排序；起止时间 = 帧时间 + t0、+ 最后一个点）。核心不读 `lio.sensor.lidar_type`，不用设它 |
| `imu` | 输入 | DORA_NAV IMU JSON：`header.timestamp`、`linear_acceleration`（Mid-360 单位 **g**，原样透传）、`angular_velocity` |
| `odom` | 输出 | 雷达频率，`lio.ros.robot_frame` 在 `lio.ros.global_frame` 下的位姿（Odometry JSON：`header{timestamp,seq,frame_id,child_frame_id}`、`pose{position,orientation}`、`twist{linear,angular}`；`twist.linear` 为机体系速度） |
| `odom_imu` | 输出 | 同上，IMU 频率（ESKF 预测）；`twist.linear` / `twist.angular` 都是机体系，取自 IMU 状态（ESKF 的机器人状态只填位姿） |
| `cloud_world` | 输出 | 去畸变后世界系点云，XYZI 二进制 `[f64 时间戳][u32 N][N×f32 x,y,z,intensity]`，每 `lio.output.pub_step` 帧一次 |
| `cloud_body` | 输出（可选） | 同一帧点云换到机器人系（`lio.ros.robot_frame`），时间戳与 `odom` 相同，给地图定位用；环境变量 `CLOUD_BODY=1` 时才发（数据流里要声明这个输出），同样受 `pub_step` 控制 |

坐标关系与 ROS 版一致：IMU 在机器人系下的位置由 `lio.extrinsic.odom_robo` 给出，`odom` 输出的是机器人（Tracer 为 `base_footprint`）而不是 IMU 的位姿。

## 参数

`argv[1]` 指定 ROS 2 参数文件格式的 YAML（`/**: ros__parameters:`，点分键或嵌套都行），缺省为 `config/super_lio_default.yaml`
（模块的中性默认：调参同 ROS 版 `superlio_bringup/config/super_lio_tracer.yaml`，外参是单位阵）。车上用的 `apps/<apps_dir>/gen/super_lio.yaml`
由机器人档案生成，外参 `lio.extrinsic.lidar_imu` / `odom_robo` 由雷达安装和 IMU 位置派生（`docs/ROBOT_PROFILE.md`）；
`apps/super_lio.yml` 读 `apps/sim_gen/super_lio.yaml`（先运行它开头注释里的 render.py 命令）。键名、类型、默认值与 Super-LIO ROS 节点完全一致。
`lio.map.save_map: true` 时，收到 Stop 后合并并保存地图到 `lio.map.save_map_dir`。

## 编译与测试

随 DORA_NAV 顶层一起编（`BUILD_ODOMETRY=ON`，默认开）；依赖 Eigen、PCL、glog、TBB、OpenMP、yaml-cpp、nlohmann-json、GoogleTest。

```bash
cmake -S . -B build [-DDORA_ROOT=<dora SDK>] [-DCMAKE_PREFIX_PATH=<依赖前缀>]
cmake --build build --target super_lio_dora_node test_super_lio_dora
ctest --test-dir build -R "super_lio|Mid360|ToLidarData|ImuJson|OdomJson|Xyzi|DataWrapper|RobotTwist|ParamLoader"
```

测试包括：核心与上游逐文件一致（只允许 `super_lio.h` 的 3 行替换）、代码里没有 ROS 头文件、`apps/super_lio.yml` 的路径都能解析、线格式、缓冲与同步（与 ROS 版逐行一致，IMU 回跳时额外清空雷达状态）、机体系速度、参数加载。单元测试需要 GoogleTest（`apt install libgtest-dev`），没装时只编节点。

## 运行

```bash
cd apps && dora run super_lio.yml      # 实车：livox_driver(MID360) -> super_lio_dora
```

数据流文件放在 `apps/`：dora 以数据流文件所在目录为节点工作目录，雷达驱动按 `../modules/drivers/livox_driver/config/MID360_config.json` 找配置。

IMU 时间戳回跳（录包循环、驱动重启）时，节点清空缓冲、保存地图并以退出码 3 退出，`restart_policy: on-failure` 让 dora 重启它，里程计从新的原点重新开始（核心的初始化状态在函数静态变量里，核心不改，所以用重启进程得到干净状态）。
