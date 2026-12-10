# AIRY 点云坐标转换测试

两套数据流复用 Dora 的回放节点和项目中的 HDL 定位、点云坐标转换及 `rerun_lidar`。`rerun_lidar` 直接使用输出点的 XYZ 绘制，不接入位姿。原始录包包含 550 帧 XYZI 点云和 11,122 条 IMU 消息，从第 2 节的 Google Drive 链接手动下载。[测试定位配置](config/hdl_localization_airy.json)读取仓库中的[配套 PCD 地图](data/hdl_slam_map_193435.pcd)。

导航项目的编译、数据校验和回放命令均从本仓库的 `test/` 目录执行。

## 测试环境

| 项目     | 参考环境                                                     |
| -------- | ------------------------------------------------------------ |
| 操作系统 | Ubuntu 22.04.5 LTS（x86_64）                                 |
| 编译工具 | CMake 3.22.1、GCC 11.4.0，项目按 C++17 构建。                |
| Dora     | Dora CLI 1.0.0。Dora C API 和 `dora-replay-node` 均使用 Dora v1.0.0 源码构建。 |
| 可视化   | Rerun C++ SDK 0.31.2，在可启动 Rerun Viewer 的桌面会话中观察点云。 |

原始回放使用表中的 Dora 版本。使用其他版本时，CLI、C API 和回放节点应配套使用。两套数据流默认按 `1.0` 倍速播放。

## 1. 编译整套项目

先按 [项目的安装说明](../README.md#快速开始)准备上表所列组件和其他编译依赖。使用项目的默认模块配置构建全部目标，编译完成后再测试。

```bash
cmake -S .. -B ../build -DCMAKE_BUILD_TYPE=Release
cmake --build ../build --parallel "$(nproc)"
dora --version
```

在 Dora v1.0.0 源码仓库根目录执行以下命令，编译回放节点。

```bash
cargo build --locked --release -p dora-replay-node
```

编译产物位于 Dora 源码仓库的 `target/release/dora-replay-node`。将它复制到导航项目根目录下的 `build/bin/`，保留文件名 `dora-replay-node`。两套回放 YAML 都从 `test/` 通过 `../build/bin/dora-replay-node` 加载该节点。

## 2. 手动下载并校验录包

从 [Google Drive 共享目录](https://drive.google.com/drive/folders/1E_gOnag2lTnOYQL3FiBHnlmhcHXHqLVe?usp=sharing) 手动下载约 727 MiB 的 `lidar-20261209-193435.drec`，保存到仓库根目录下的 `test/data/lidar-20261209-193435.drec`。如果浏览器下载的是压缩包，先解压，再把 `.drec` 放到该路径。

配套 PCD 已在 `test/data/hdl_slam_map_193435.pcd`。从 `test/` 执行下列命令，确认录包和地图都与 `SHA256SUMS` 匹配后再开始回放。

```bash
(cd data && sha256sum -c SHA256SUMS)
```

## 3. 回放 base_link

```bash
dora run airy_193435_base_link.yml
```

定位与转换接收同一份原始点云。转换节点只订阅点云，通过 [base_link 外参](config/airy_base_link.json)沿 X 轴平移 +0.45 米。固定 Rerun 的 3D 视角，选择录包中车辆直行并转弯的一段，跟踪同一面墙或同一根立柱。车体坐标系随车移动和旋转，因此这些静止地物在画面里会相对原点平移或转动。等回放退出或按 `Ctrl+C` 结束后，再运行下一条。

## 4. 回放 map

```bash
dora run airy_193435_map.yml
```

转换节点接入定位位姿，按点云帧时间戳与 `pose.header.timestamp` 精确配对。保持 3D 视角固定，观察同一段录包中的同一面墙或立柱。定位稳定后，静止地物应基本保持在同一位置和方向，每帧扫描覆盖的区域会随车辆位置变化。这个对比可定性验证输出坐标系。验证与地图的绝对对齐时，可用配套 PCD 中同一处地物作对照。

若输出缺帧，检查 HDL 的定位日志及转换节点是否报告等待位姿时淘汰帧。需要诊断定位处理速度时，可临时降低回放速度，记录结果时注明所用速度。

## PR 复现材料

仓库提供配套 PCD、回放 YAML、定位与转换配置和 `data/SHA256SUMS`。原始录包通过 [Google Drive](https://drive.google.com/drive/folders/1E_gOnag2lTnOYQL3FiBHnlmhcHXHqLVe?usp=sharing) 提供。PR 可附数据校验输出、两种回放截图和测试使用的代码提交。
