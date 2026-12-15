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

`n_scans` 默认 `null`（省略也相同）：从已完整校验并接收的点云 line/ring ID 自动扩展容量，支持 0–255 的 ID。新 ID 出现时只扩展预处理缓冲区，不重置里程计或地图；后续扫描缺线也不会缩小容量。这里识别的是最大已观测 ID + 1，并非雷达物理线数，不依赖某一帧出现全部扫描线。32/64/128 线雷达默认可直接接入。若需要严格检查，可在 `modules.fast_lio` 显式设置整数 `n_scans: 16` / `32` / `64` / `128`（合法范围 1–256；不连续 ID 需至少为最大 ID + 1）；超出显式配置的点会报错并拒绝整包。XYZITRR 超过 255 的 ring ID 在自动模式下也会被拒绝。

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

随后按生成的数据流启动 mapping 流程。`NAV_MAP_OUT` 和 `NAV_MAP_ORIGIN` 由模块描述填入；后者为 `x,y,yaw_deg`。节点明确收到 Dora Stop 时，将累计体素地图写入临时文件、同步文件、原子替换 `map.pcd`，再同步目录；创建的新目录链也会同步到已有父目录。同步失败会报告错误；本次运行中未确认的父目录同步会保留到恢复重试，不能把原子替换等同于已经持久化。

首个成功建图帧会以标准 PCD `DATA binary`（小端 float32 XYZI、每点 16 字节）流式保存 `map.partial.pcd`，不克隆整张地图；正常 Stop 的 `map.pcd` 继续使用 ASCII。两种格式均可用现有 `pcd_to_grid.py` 读取。之后每 `map_checkpoint_frames` 个成功帧（默认 100）更新检查点。运行错误、输入关闭、异常事件流结束或发布失败时，会尽力把此前已接受的地图另存为同名未完成文件，并保持非零退出。已有 `map.pcd` 不会被错误恢复覆盖。空地图不覆盖已有文件；磁盘写入失败会同时报告原始运行错误和恢复错误。若最终保存的 rename 已成功、随后目录同步失败，文件可能已替换，错误会明确说明持久化未确认。

`map.partial.pcd` 头部标为 incomplete，只代表上次完成检查点或错误恢复时接受的扫描；旧目录中的文件可能来自之前一次运行，请结合日志和修改时间核对。它不会自动加载或拼接到下一次建图。强制杀进程、OOM 或断电只能保留此前已完成的检查点，不能保证最后几帧可恢复；文件系统与硬件仍影响断电持久性。检查点写入是同步操作，频率需按点云规模与磁盘速度调整。

保存地图仍按 `map_voxel_size` 去重，每个体素只保留首个点；`max_map_voxels`（默认 1,000,000，可调正整数）限制累计体素数。一帧将超过容量或含无效地图坐标时，整帧不写入累计地图，节点保存已有部分地图后退出，并提示增加容量或增大体素。此上限仅约束外部保存地图的条目数，不是整个进程的内存上限；算法内部树、扫描和工作缓冲另占内存。建图不设自动重启，避免新旧原点混用。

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

启动时先等待雷达扫描的实际起点和末端都被 IMU 覆盖，再交给算法。雷达先到、IMU 未到时只保留最新一帧；IMU 已在等待同步时保留当前候选直到覆盖完整，避免下一雷达帧抢先到达造成饥饿。IMU 先到时滚动保留有界历史，丢弃无法补齐起点覆盖的扫描。首个同步组并不代表 IMU 已初始化；首次有效位姿输出前，若仅因两流补发时序触发排队上限或跨流落后，会丢弃尚未发布的估计状态、保留有界 IMU 历史重新捕获完整扫描，并清除尚未使用的坐标基准。两传感器各自的时间回退/大跳、坏消息和非有限状态仍报错。首次有效位姿输出后，原有严格队列和传感器间隔限制继续生效。

无足够数据或正在初始化时不发布位姿。孤立的零匹配帧不发布里程计或点云、不加入外部保存地图，也不重置序号和坐标原点；正常帧恢复后继续同一条轨迹。达到 `max_consecutive_unmatched_scans`（默认 10）连续无匹配扫描才退出，计数在有效帧后清零。警告按 1、2、4、8… 次限频。算法内部增量树仍保留上游对无匹配扫描的处理，并非完整算法回滚。

坏消息、非有限状态/协方差/残差、时间回退、无法同步的间隔和稳态缓冲超限不会复用旧扫描；错误使节点非零退出。建图引擎发生致命错误后锁定，只允许导出部分地图，不能继续输入或保存为完成地图；导航接口保留原有重置行为，生产运行时仍会退出。`fast_lio_hdl` 中的里程计节点启用 Dora `on-failure` 自动重启，重试间隔从 1 秒按指数增长，最多 10 秒。`fast_lio_map` 不独立自动重启：先保存已有部分地图并退出，重新建图应使用新的会话，避免拼接不同原点的轨迹和地图。

## 自动重启与坐标基准

使用 `fast_lio_hdl` 时须同步重新构建 `pose_fuser_node`、`loc_refine_dora_node` 和 `loc_trust_dora_node`，使运行中的定位链包含本节的标识处理。

生产节点每次启动生成随机的 32 位十六进制 `odom_session`，作为里程计 JSON 顶层的可选字符串字段。它标识当前局部坐标原点，不依赖传感器时间是否跳变。pose_fuser、loc_refine、loc_trust 收到新标识时分别清除融合变换和待配对消息、扫描累积和旧异步求解结果、定位与里程计可信度。快速重启即使没有超过旧有的 0.5 秒时间间隔阈值也会重置。

融合输出 map_odom/map_base、自动重定位 initialpose/state、可信度 status 延续这一标识。下游绑定到某次里程计运行后，拒绝其他运行或缺失标识的派生变换、自动初始位姿和可信度消息，避免旧队列恢复旧状态。手动 initialpose 仍可接收，并覆盖尚未应用的自动请求。自动 initialpose 若先于对应里程计到达，最多暂存一条，仅在相同运行标识的里程计到达并完成重置后应用。变换先于对应新里程计到达时会被丢弃，等待后续新地图匹配；只有地图定位重新收敛且可信度恢复后，原有导航链才能继续。

这是常规 `/1` JSON 的可选扩展：通用解析允许非空、最多 128 字节的字符串；没有发送过标识的旧生产者继续按原有时间间隔规则处理。点云二进制格式及所有端口名保持原样，未增加 nav-source 或 execution `/2` 能力。点云仍通过扫描时间与里程计配对。Dora 不保证不同输入的到达顺序，loc_refine 会暂存先到的点云，在里程计到达后配对，再推进重定位；缓存最多 10 帧，向量容量合计最多 100 万个点槽（约 12 MB）。无法再匹配的旧帧被丢弃，坐标会话、时间或执行重置会清空缓存。不提供跨进程、跨来源的完整时间溯源保证。

## 测试与验证范围

```bash
cargo test --manifest-path modules/odometry/fast_lio_dora/Cargo.toml --workspace --locked
python3 -m pytest tools/profile/tests/test_fast_lio_modules.py modules/odometry/fast_lio_dora/test -q
FAST_LIO_RUN_RUNTIME_TESTS=1 python3 -m pytest modules/odometry/fast_lio_dora/test -q
```

常规 Rust 测试不链接 Dora SDK。运行时测试用受控的 C API 替身启动真实节点可执行程序，检查生命周期、事件释放、发布顺序及异常停止行为；可选构建测试检查默认关闭和独立构建入口。来源测试反向应用记录补丁并比较原快照 SHA-256。重定位的重启/消息顺序测试目标 `test_odom_restart` 只需 Eigen3、nlohmann-json 和 GoogleTest，在缺少 PCL、KISS-Matcher / small_gicp 的核心 CI 构建中也会运行。

合成数据测试与配置检查用于验证接口和软件行为，不构成实车精度、实时性、已有地图定位收敛或闭环建图性能的证明。3D 雷达和 IMU 的真实录制数据、地图及硬件未随该模块提供，需要单独完成回放和实车验收。


## 合成长时间内存与实时性检查

`benchmarks/long_run/` 提供独立、可复现的原生测试工具，直接执行本模块真实 Engine 的线格式解码、IMU/点云同步、算法、输出编码与检查点保存；不累积输出帧。它记录每帧服务耗时、p95/p99、100ms预算超限、当前/峰值RSS和固定10Hz的积压模型：

```bash
python3 modules/odometry/fast_lio_dora/benchmarks/long_run/run.py \
  --format MID360 --mode mapping --frames 36000 --points 12000 \
  --out /tmp/fast-lio-memory-run
```

输出目录须为新的或空的绝对目录，避免覆盖正式地图。默认是加速回放：36000帧等于1小时传感器时间，并非1小时墙钟运行；`--paced --frames 600` 可按墙钟10Hz运行1分钟。详情见工具README。固定三平面合成场景用于资源测试，不包含Dora SDK/调度/驱动，也不验证真实场景精度或目标设备硬实时；RSS包含分配器和有界测量数组，不能仅凭微小RSS变化判断泄漏。检查点二进制编码减少格式化时间和体积，但同步fsync仍可能有系统I/O尾延迟。
