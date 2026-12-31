## DORA-NAV 

DORA-NAV 的目标是提供面向软硬件融合场景提供一体化导航整体方案，操作系统侧支持 Linux、开源鸿蒙、OpenEuler，硬件平台兼容 X86、NVIDIA Jetson、昇腾、此芯全系列算力设备。

开发者：(qiuji chen)2276606574@qq.com  、 cenruping@vip.qq.com  、 bob

室内导航案例视频：https://www.bilibili.com/video/BV199KJ6bEwj

## 硬件、操作系统支持列表

| 序号 |    硬件平台     |   系统    | 使用文档                                    |
| :--: | :-------------: | :-------: | ------------------------------------------- |
|  1   |     X86平台     |   linux   | 参考 [INSTALL_x86.md](doc/INSTALL_x86.md)   |
|  2   | Jetson AGX Orin |   linux   | 参考 [INSTALL_Orin.md](doc/INSTALL_Orin.md) |
|  3   |   瑞莎星睿O6    |   linux   | 已支持                                      |
|  4   |   瑞莎星睿O6    | 开源鸿蒙  | 已支持                                      |
|  5   |      昇腾       | OpenEuler | 参考 [INSTALL_310P.md](doc/INSTALL_310P.md) |
|  6   |     RK3588      | 开源鸿蒙  | 已支持                                      |

## 特性

- **模块化节点**：传感器驱动 / 定位 / 建图 / 规划 / 底盘 / 可视化各节点独立编译，按需启停。
- **数据流编排**：用 `dora run apps/xxx.yml` 一键运行，切换数据流即可组合不同任务。
- **跨平台**：x86 Ubuntu 22.04、Jetson Orin Ubuntu 20.04、昇腾 310P OpenEuler。
- **可视化**：基于 Rerun Viewer 实时显示点云、位姿、路径、预测轨迹与建图过程。

## 模块总览

| 类别       | 模块                                        | 说明                                             |
| ---------- | ------------------------------------------- | ------------------------------------------------ |
| 传感器驱动 | `drivers/livox_driver`                      | Livox MID360 驱动（点云 + IMU）                  |
|            | `drivers/rslidar_sdk`                       | RoboSense 速腾雷达驱动（点云 + IMU）             |
| 里程计     | `odometry/super_lio_dora`                   | Super-LIO 激光惯性里程计（GPLv3，输入 MID360 点云 + IMU） |
|            | `odometry/fast_lio_dora`                    | 可选 Rust FAST-LIO，支持 MID360 / XYZITRR；建图或接入现有 HDL 定位链（默认不编译，见[模块说明](modules/odometry/fast_lio_dora/README.md)与[来源记录](modules/odometry/fast_lio_dora/PROVENANCE.md)） |
| 定位       | `localization/hdl_localization_dora`        | 点云 + IMU 融合定位（NDT 配准，带雷达-底盘外参） |
| 定位       | `localization/pose_fuser`                   | 地图定位位姿 + 里程计 → `map→odom`，按里程计频率输出 `map→base_footprint` |
| 建图       | `mapping/hdl_graph_slam_dora`               | 移植自 hdl_graph_slam 的图优化 SLAM              |
|            | `mapping/lightning_lm_mapping`              | 基于 lightning-lm 的建图（带回环检测）           |
|            | `mapping/ndt_mapping_dora`                  | NDT 建图（默认不编译）                           |
| 全局规划   | `planner/global_planner/astar_planner_dora` | A* 全局路径规划                                  |
| 局部规划   | `planner/local_planner/pure_pursuit_dora`   | 纯跟踪路径跟踪                                   |
|            | `planner/local_planner/dwa_planner_dora`    | DWA 局部规划（避障，默认不编译）                 |
| 底盘       | `chassis/ranger_dora_node`                  | Ranger MiniV3 底盘驱动（UGV SDK）                |
|            | `chassis/dora_mickrobot`                    | MickrRobotX4 底盘驱动（默认不编译）              |
| 任务接口   | `interface/goal_publisher`                  | UDP 目标点发布                                   |
| 可视化     | `visualization/rerun_visualizer`            | 实时显示点云 / 位姿 / 路径                       |
|            | `visualization/rerun_lidar`                 | 雷达点云可视化                                   |

## 快速开始

> **按机器人档案运行、接入一台新车**：见 [docs/INTEGRATION.md](docs/INTEGRATION.md)。档案生成数据流（`tools/profile/render.py`），一致性工具 L0–L4 检查（`tools/conformance/`）。两台真车是例子：Tracer Mini（差速、Livox MID360、Orin）和 Hunter SE（阿克曼、RoboSense Helios-16P + WitMotion IMU、Xavier）。dora 版本以 INTEGRATION.md 为准（1.2.0）。

[运行 A* v2 闭环回归](tests/nav_pipeline/README.md)，可在 Sim2D 中验证路径、时间参数化和定位失联后的停车与恢复。

### 1. 环境安装

按目标平台选择安装文档：

- **x86 / Ubuntu 22.04** → [INSTALL_x86.md](docs/INSTALL_x86.md)
- **Jetson AGX Orin / Ubuntu 20.04** → [INSTALL_Orin.md](docs/INSTALL_Orin.md)
- **昇腾 310P / OpenEuler** → [INSTALL_310P.md](docs/INSTALL_310P.md)

安装内容包括：Dora 1.2.0（命令行、Python 绑定和 `third_party/dora/lib` 下 `libdora_node_api_c.a`）、第三方库（Livox-SDK2、ndt_omp、serial、g2o、nlohmann-json 等）、Rerun SDK 0.31.2，并手动创建空目录（`maps/pcd`、`maps/pgm`、`third_party/dora/...` 等）。

### 2. 编译

```shell
mkdir build && cd build
cmake .. && make -j$(nproc)
cd ..
```

子模块可通过 CMake 开关独立控制，如 `-DBUILD_MAPPING=OFF` 关闭建图节点（见 `CMakeLists.txt` 顶部）。

FAST-LIO 通过 `-DBUILD_FAST_LIO=ON` 编译（Rust ≥ 1.87、同版本 Dora C API）。机器人档案显式选择
`pipeline: {localization: fast_lio_hdl, mapper: fast_lio_map}` 后参与运行；已有档案和默认 Super-LIO 流程保持原样。
构建、移除旧 `modules.super_lio` 调参、建图导出和验证范围见 [FAST-LIO 模块说明](modules/odometry/fast_lio_dora/README.md)。

### 3. 运行（按机器人档案）

一台车 = 机器人档案 `robots/<车>/robot.yaml`（物理量、底盘、雷达、IMU、调参）+ 场地档案 `sites/<场地>/site.yaml`（地图、起点）。数据流和全部节点配置都由它们生成，不手改（[docs/ROBOT_PROFILE.md](docs/ROBOT_PROFILE.md)）。以 Tracer 为例（Hunter：`--robot hunter_se --site area_3p2x4p6_20261127`，目录 `apps/hunter`）：

```shell
python3 tools/profile/render.py --robot tracer_mini --site garage_20261121    # 写 apps/tracer/tracer-nav.gen.yml、gen/、bringup.env
python3 tools/conformance/run.py check --robot tracer_mini --site garage_20261121 --level 0 --work /tmp/conf   # 档案和生成结果的静态检查（L1、L2 见 INTEGRATION.md）
dora up
(cd apps/tracer && dora start tracer-nav.gen.yml --name tracer-nav --detach)  # 启动后底盘只听不动
python3 tools/nav_ctl.py arm                                                  # 车旁的人确认场地安全后武装
python3 tools/nav_ctl.py goal 1.0 0.5 0                                       # 目标：地图坐标 m、朝向度
python3 tools/nav_ctl.py disarm
```

- 换雷达、底盘、IMU：改档案的 `sensors`、`chassis`（驱动描述在 `robots/_drivers/`），重新生成；新车按 INTEGRATION.md 接入，不改核心。
- 开机自启：所有车共用 `apps/common/autostart.sh`，按 `ROBOT`、`SITE`、`NAV_APPS_DIR` 运行（[apps/common/README.md](apps/common/README.md)）。
- 上层应用通过导航接口 v1 发目标、取消、查状态（[docs/NAV_API.md](docs/NAV_API.md)）。
- 早期手写的数据流（`apps/run.yml`、`localization.yml`、`mapping.yml`、`lidar.yml`）还在，用 `dora run apps/xxx.yml` 运行；它们不走档案，节点的工作目录是 `apps/`。

### 4. 测试与 CI

```shell
sudo apt install nlohmann-json3-dev libgtest-dev                        # 只给 cmake 配置测试用
python3 -m pip install pytest pytest-xdist pyyaml numpy pyarrow
python3 -m pytest --ignore=tools/conformance/templates -q -rfEs -n auto    # 装了 ROS 的机器先 unset PYTHONPATH
```

GitHub Actions（[`.github/workflows/ci.yml`](.github/workflows/ci.yml)）在每个 PR 和推到 `main` 时运行，不碰硬件、不装 ROS：

- 在 ubuntu-latest 上用 Python 3.10 和 3.11 跑上面的 pytest；
- 对树内四台车（`tracer_mini`、`hunter_se`、`ref_ackermann`、`go2_mid360`）跑 L0 静态检查；
- 核心边界检查（`tools/conformance/core_boundary.py names`）；
- 执行合约测试向量的校验；
- 在 Ubuntu 24.04 上编译核心 C++（`-DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF -DBUILD_MAPPING=OFF -DBUILD_VISUALIZATION=OFF`，依赖用 apt 装，dora C API 用 v1.2.0 的 release 包，ndt_omp 从 `third_party/` 编），再以两倍于核数的并发、随机顺序跑 `ctest`，并用 `core_boundary.py links build --core-only` 检查核心二进制的链接依赖。建图（g2o）、可视化（Rerun SDK）和 `loc_refine_dora`（small_gicp / KISS-Matcher）要的库 Ubuntu 没有打包，这个 job 不编它们。
- 使用 Dora 1.2.0 的 CLI、Python 绑定和上述 C++ 节点运行 [Sim2D 定位恢复回归](tests/nav_pipeline/README.md)。

有些测试的前提这台机器上没有：本机构建产物（`build-execution-v2`、`build-sdk-contract`）、SDK 检出、dora 协调器、机器人包、场地地图。这些测试会跳过，并写明缺什么（`-rs` 会列出）。Orin / Xavier 上照旧用 `tools/sdk/` 的脚本构建后运行它们（[tests/runtime_v2/README.md](tests/runtime_v2/README.md)）。

## 地图工具

[导出 A* v2 地图集](tools/map/README.md)使用最终点云和配套关键帧。建图输入可从 [HDL 在线建图示例](apps/hdl_online_mapping/README.md)获得。

`tools/` 下为独立编译的离线工具（在主 CMake 之外单独编译）：

| 工具         | 用途                                                         |
| ------------ | ------------------------------------------------------------ |
| `map_trans`  | 将 PCD 点云地图转换为 PGM/YAML 栅格地图（`./pcd2pgm config/config.json`） |
| `pgm_editor` | 离线编辑 PGM 栅格地图，清除人影残留等干扰点，或添加虚拟障碍物 |

编辑完成后的栅格地图放至 `maps/pgm/`，供 A* 全局规划使用。

## 目录结构

```
NavigationFramework/
├── apps/               # dora dataflow 编排文件（run/localization/mapping/lidar）
├── modules/            # 功能节点（drivers/localization/mapping/planner/chassis/interface/visualization）
│   ├── drivers/        #   雷达驱动（livox / rslidar）
│   ├── localization/   #   hdl_localization（定位）、pose_fuser（位姿融合）
│   ├── mapping/        #   hdl_graph_slam / lightning_lm / ndt_mapping（建图）
│   ├── planner/        #   global(astar) / local(pure_pursuit, dwa)
│   ├── chassis/        #   ranger / mickrobot 底盘
│   ├── interface/      #   goal_publisher（UDP 目标点）
│   └── visualization/  #   rerun 相关
├── maps/               # 点云(pcd)与栅格(pgm)地图
├── tools/              # map_trans / pgm_editor 离线工具
├── third_party/        # dora SDK、Livox-SDK2、ndt_omp、serial 等
├── CHANGELOG.md        # 开发/更新日志
└── INSTALL_*.md        # 各平台安装文档
```

## 说明

- 传感器 / 定位 / 建图 / 全局规划等节点通过 `modules/**/config/` 下的 json/yaml 配置参数（文件内路径以 `apps/` 为工作根目录）。
- 开发中的问题记录与设计取舍见 [CHANGELOG.md](docs/CHANGELOG.md)。
