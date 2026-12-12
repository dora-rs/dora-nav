# fast_lio_dora：可选 FAST-LIO 建图与里程计节点

将 Rust FAST-LIO 核心封装为 Dora 节点，使用与仓库现有节点相同的 Dora C API 1.1.0。算法来源、快照校验和最小补丁见 [PROVENANCE.md](PROVENANCE.md)。默认构建和已有机器人档案继续使用 Super-LIO。

## 模块角色

| 描述 | 流程 | 行为 |
|---|---|---|
| `fast_lio_map` | mapping | FAST-LIO 增量建图，正常 Stop 时导出 `map.pcd` |
| `fast_lio_hdl` | nav、localization | FAST-LIO 里程计/去畸变点云 + 现有 HDL、pose_fuser、loc_refine、loc_trust |

FAST-LIO 的局部里程计不等于场地地图定位。`fast_lio_hdl` 保留 HDL 地图匹配和定位可信度链；规划、跟踪、安全门及底盘仍由原有模块提供。本版只支持常规 `/1` 数据流，不声明 execution `/2` 或 nav-source 来源协议能力。

## 编译

需要 Rust ≥ 1.87（edition 2024）和与运行时一致的 Dora C API 1.1.0。Cargo.lock 固定 Rust 依赖。随完整工程构建：

```bash
cmake -S . -B build -DBUILD_FAST_LIO=ON -DDORA_ROOT=/absolute/path/to/dora-c-api
cmake --build build --target fast_lio_dora
```

只编译本节点（不依赖 PCL、ROS 或厂商雷达 SDK；定位链其他节点仍需按仓库说明构建）：

```bash
cmake -S modules/odometry/fast_lio_dora -B build/modules/odometry/fast_lio_dora \
  -DDORA_ROOT=/absolute/path/to/dora-c-api
cmake --build build/modules/odometry/fast_lio_dora
```

输出统一位于 `build/modules/odometry/fast_lio_dora/fast_lio_dora_node`，与模块描述中的节点路径一致。同目录还会生成 `libfast_lio_dora_api.so`（Linux）或 `.dylib`（macOS），移动节点时需一起保留。该私有共享库只导出所需 C API，隔离预编译 Dora SDK 自带的 Rust 运行时；节点通过相邻目录加载它。当前 CMake 入口用于目标机器上的原生构建，不提供交叉编译配置。直接 Cargo 构建用于开发，默认绑定 Cargo 构建目录中的共享库；可用 `FAST_LIO_RUNTIME_LIB_DIR` 显式指定相邻库目录。

## 按机器人档案选择

在自己的机器人档案中增加：

```yaml
pipeline:
  localization: fast_lio_hdl
  mapper: fast_lio_map

modules:
  fast_lio:
    filter_size_surf: 0.5
    filter_size_map: 0.5
    map_voxel_size: 0.1
```

切换时移除该档案中不再使用的 `modules.super_lio` 调参块，并在 `modules.fast_lio` 中显式填写新算法参数。nav/localization 装配器会拒绝未选中模块的调参；mapping 流程沿用框架行为，只读取所选 mapper 的调参，旧 Super-LIO 参数不会自动转用给 FAST-LIO。保留其他 `modules` 项（例如 pure_pursuit、astar_planner、hdl）。新增档案时同时按 `ROBOT_PROFILE.md` 设置自己的 robot/robot_id/apps_dir/dataflow_name，已有已验证档案无需改动。

雷达格式、IMU 加速度单位、雷达→IMU 外参和 IMU 在底盘中的位姿由现有档案派生，禁止通过 `modules.fast_lio` 覆盖。旋转矩阵采用既有派生函数的按列顺序；`imu_in_base` 的 RPY 为度，传感器安装档案本身仍使用弧度。

MID360 和 XYZITRR 都依据实际逐点时间处理扫描，保留的 `scan_rate` 配置不改变这两种输入的时间解释。`fov_deg` 仅接受 180，因为输入核心没有实现可调视场裁剪。

常规配置生成入口不变：

```bash
python3 tools/profile/render.py --robot YOUR_ROBOT --site YOUR_SITE
python3 tools/conformance/run.py check --robot YOUR_ROBOT --site YOUR_SITE --level 0 --work /tmp/fast-lio-l0
```

## 建图与地图工具

```bash
python3 tools/profile/render.py --robot YOUR_ROBOT --flow mapping \
  --map-dir /absolute/path/to/new-map --map-origin=0,0,0
```

随后按生成的数据流启动 mapping 流程。`NAV_MAP_OUT` 和 `NAV_MAP_ORIGIN` 由模块描述填入；后者为 `x,y,yaw_deg`。节点在明确收到 Dora Stop 后将累计体素地图写入临时文件，再原子替换 `map.pcd`；运行错误、输入关闭或事件流异常结束不保存地图。建图不设自动重启，避免丢失累计状态后混用轨迹。

PCD 点云和黑匣子记录的 `lio_odom` 使用相同建图原点。继续使用仓库的转换工具，依据实际地面高度选择高度带，例如：

```bash
python3 tools/map/pcd_to_grid.py --pcd /absolute/path/to/new-map/map.pcd \
  --out /absolute/path/to/new-map --z-min 0.10 --z-max 0.60 \
  --trajectory /absolute/path/to/mapping-log/lio_odom.jsonl
```

将 PCD 和生成的栅格 YAML 路径登记到场地档案，再使用 `fast_lio_hdl` 定位。转换器的高度、轨迹及未知区域语义见 `tools/map/README.md`。

## 节点接口

| 端口 | 类型与语义 |
|---|---|
| 输入 `pointcloud` | 显式选择的 `cloud.MID360/v1` 或 `cloud.XYZITRR/v1`，保留逐点时间 |
| 输入 `imu` | `imu/v1` JSON，角速度 rad/s；加速度按 `g` / `mps2` 配置转换 |
| 输出 `odom` | 既有 Odometry JSON；odom → base_footprint，twist 在底盘坐标系 |
| 输出 `cloud_body` | 当前扫描去畸变后在 base_footprint 中的 XYZI 二进制点云 |
| 输出 `cloud_world` | 同一扫描在局部 odom 坐标中的 XYZI 点云；mapping 时应用建图原点 |

每个处理帧先发布 odom，再发布 cloud_body、cloud_world。三者使用同一实际帧末时间。IMU 时间修正为 `原始时间 + imu_time_offset_s`（秒，默认 0）；节点不猜测传感器时钟偏移。

XYZITRR 的相对时间按有符号浮点读取，以最早点重新建立扫描起点，保留原始绝对末端时间。相邻扫描部分重叠时，丢弃早于上一扫描末端的点，将余下点的偏移重新归零；已完全处理过的旧扫描仍报错。这样不需要用缺失的历史状态补偿重叠前缀。

无足够数据或正在初始化时不发布位姿。坏消息、非有限值、时间回退、无法同步的间隔和缓冲超限不会复用旧扫描；错误使节点非零退出。两个描述都不启用节点自动重启：修复输入后重启整个数据流，让定位融合、重定位和可信度节点一起清除旧坐标基准。建图应重新开始，避免将不同原点的地图和轨迹拼接。

## 测试与验证范围

```bash
cargo test --manifest-path modules/odometry/fast_lio_dora/Cargo.toml --workspace --locked
python3 -m pytest tools/profile/tests/test_fast_lio_modules.py modules/odometry/fast_lio_dora/test -q
FAST_LIO_RUN_RUNTIME_TESTS=1 python3 -m pytest modules/odometry/fast_lio_dora/test -q
```

常规 Rust 测试不链接 Dora SDK。运行时测试用受控的 C API 替身启动真实节点可执行程序，检查生命周期、事件释放、发布顺序及异常停止行为；可选构建测试检查默认关闭和独立构建入口。来源测试反向应用记录补丁并比较原快照 SHA-256。

合成数据测试与配置检查用于验证接口和软件行为，不构成实车精度、实时性、已有地图定位收敛或闭环建图性能的证明。3D 雷达和 IMU 的真实录制数据、地图及硬件未随该模块提供，需要单独完成回放和实车验收。
