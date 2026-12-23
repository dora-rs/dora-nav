# fast_lio_dora：可选 FAST-LIO 建图与里程计节点

将 Rust FAST-LIO 核心封装为 Dora 节点，使用与仓库现有节点相同的 Dora C API 1.1.0。算法来源、快照校验和最小补丁见 [PROVENANCE.md](PROVENANCE.md)。默认构建和已有机器人档案继续使用 Super-LIO。

## 模块角色

| 描述 | 流程 | 行为 |
|---|---|---|
| `fast_lio_map` | mapping | FAST-LIO 增量建图，正常 Stop 且地图完整时导出 `map.pcd`，超出容量时只保存部分图 |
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

按生成的数据流启动 mapping。模块描述会填入 `NAV_MAP_OUT` 和 `NAV_MAP_ORIGIN`，原点格式为 `x,y,yaw_deg`。建议每次使用新的地图目录。复用目录时，请按本次保存日志核对输出，避免误用旧的完整地图。

| 情况 | 本次写入 | 节点行为 |
|---|---|---|
| 定期保存 | `map.partial.pcd` | 后台写入，失败告警并在下个周期重试，里程计继续发布 |
| 收到 Stop，已收集有效地图且未截断 | `map.pcd` | 保存成功后正常退出 |
| 新体素超过容量 | 仅 `map.partial.pcd` | 告警并停止扩图，继续输出里程计。Stop 时部分图保存成功也会正常退出 |
| 输入关闭、事件流意外结束、输入或发布出错、可展开的 Rust panic | 尽力保存 `map.partial.pcd` | 保存后非零退出 |
| 完整图写入失败 | 尽力保存 `map.partial.pcd` | 报告原始错误和恢复结果，非零退出 |
| Stop 时没有有效地图点 | 不覆盖已有文件 | 报错并非零退出 |

### 容量与频率

每个体素保留首个点。`map_voxel_size` 默认 0.1 米，`max_map_voxels` 默认 2,000,000，仅限制导出地图的体素数。算法内部树、扫描和工作缓冲另占内存。若地图截断，需增大容量或体素尺寸并重新建图。

首个成功建图帧触发检查点，随后每 `map_checkpoint_frames` 个成功帧触发一次（默认 100）。快照共享已填满的点块，继续建图时至多复制一个 64 KiB 尾块。后台同时只写一份，写入未结束时跳过本轮。地图一旦截断，后台会在固定快照首次保存成功后停止定期写入。Stop 和异常恢复都会先等待后台写入结束。

### 文件格式与持久性

完整图使用 ASCII。部分图带 `incomplete` 标记，使用标准 PCD `DATA binary`，小端 float32 XYZI，每点 16 字节。`pcd_to_grid.py` 可读取两种格式。部分图不会自动加载或拼接到下次建图。

两种文件都先写临时文件并同步，原子替换对应文件后再同步目录。新建目录会同步到已有父目录，未确认的父目录同步会在本次运行的后续保存中重试。若文件已替换但目录同步失败，日志会提示持久化未确认。部分图写入不会替换完整图。断电、强制杀进程、内存耗尽或 `panic=abort` 时，只能依赖此前成功持久化的文件。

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

### 启动与失配处理

| 阶段 | 处理方式 |
|---|---|
| 等待首包 | 雷达先到时只保留最新扫描。IMU 先到时滚动保留有界历史。任一路首包尚未到达时继续等待 |
| 同步与初始化 | 等待 IMU 覆盖扫描起点和末端，丢弃无法补齐起点的扫描。首帧输出前若两路补发造成排队超限或跨流落后，保留有界 IMU 历史并重新捕获完整扫描，清除未发布的估计状态 |
| 预热中断流 | 两路均已收到数据后，若点云起点领先末条 IMU 或 IMU 领先末次扫描终点超过 `max_warmup_gap_s`（默认 5 秒），节点报错退出 |
| 预热停滞 | 两路均持续推进超过上述时长仍无输出时告警一次，继续尝试同步。检查时间戳和 `max_buffered_imu`，缓冲至少需要 2 条样本，实际需覆盖整帧、相邻扫描间隔及输入积压 |
| 初始地图建好后 | 零匹配、过滤后为空或降采样后不足 5 点的已同步扫描都计入连续失配。达到 `max_consecutive_unmatched_scans`（默认 10）时退出，有效帧清零计数 |

时钟检查使用雷达时间和修正后的 IMU 时间。两路同时静默时没有事件触发检查。各传感器自身的时间回退或大跳、坏消息、非有限状态、协方差或残差均会报错。首次输出后严格执行队列和传感器间隔限制。

失配帧不发布位姿或点云，也不加入导出地图。告警按第 1、2、4、8… 次限频。恢复后沿用原序号和坐标基准。算法内部增量树保留上游对无匹配扫描的处理，不做完整算法回滚。

建图引擎发生致命错误后锁定，只允许导出部分图。`fast_lio_map` 不单独自动重启，以免混合不同坐标原点的地图。`fast_lio_hdl` 的里程计节点启用 Dora `on-failure` 重启，重试间隔从 1 秒按指数增长，最多 10 秒。

## 自动重启与坐标基准

使用 `fast_lio_hdl` 时须同步重新构建 `pose_fuser_node`、`loc_refine_dora_node` 和 `loc_trust_dora_node`，使运行中的定位链包含本节的标识处理。

生产节点每次启动生成随机的 `odom_session`（16 字节编码为 32 个十六进制字符），作为里程计 JSON 顶层的可选字符串字段。它标识当前局部坐标原点，不依赖传感器时间是否跳变。pose_fuser、loc_refine、loc_trust 收到新标识时分别清除融合变换和待配对消息、扫描累积和旧异步求解结果、定位与里程计可信度。即使两帧间隔只有 0.1 秒，会话变化也立即重置。

同一带标识的会话允许相邻有效里程计相隔最多 1.1 秒，覆盖默认 10 Hz 下连续跳过 9 帧后的 1.0 秒间隔和一帧抖动。无标识或 source 模式仍使用原有的 0.5 秒重置阈值。时钟回退仍立即重置。数据过期保护（默认 0.5 秒）和位姿插值上限（默认 0.2 秒）保持不变。这只保护坐标基准的连续性。数据过期或恢复时位姿跳变仍可能使定位暂时失信，导航可能暂停。修改扫描频率或连续失配上限时需核对实际间隔，重置阈值不会随配置自动变化。

融合输出 map_odom/map_base、自动重定位 initialpose/state、可信度 status 延续这一标识。下游绑定到某次里程计运行后，拒绝其他运行或缺失标识的派生变换、自动初始位姿和可信度消息，避免旧队列恢复旧状态。手动 initialpose 仍可接收，并覆盖尚未应用的自动请求。自动 initialpose 若先于对应里程计到达，最多暂存一条，仅在相同运行标识的里程计到达并完成重置后应用。变换先于对应新里程计到达时会被丢弃，等待后续新地图匹配；只有地图定位重新收敛且可信度恢复后，原有导航链才能继续。

这是常规 `/1` JSON 的可选扩展：通用解析允许非空、最多 128 字节的字符串；没有发送过标识的旧生产者继续按原有时间间隔规则处理。点云二进制格式及所有端口名保持原样，未增加 nav-source 或 execution `/2` 能力。点云仍通过扫描时间与里程计配对。Dora 不保证不同输入的到达顺序，loc_refine 会暂存先到的点云，在里程计到达后配对，再推进重定位；缓存最多 10 帧，向量容量合计最多 100 万个点槽（约 12 MB）。

FAST-LIO 在 odom JSON 增加可选无符号整数 `cloud_body_fnv1a64`，对同帧 `cloud_body` 原始字节（含时间戳和点数）计算 64 位 FNV-1a。loc_refine 对带校验值的里程计同时核对时间戳和点云内容。重启时，先到的点云只有通过新会话对应里程计的校验才能参加累积。缺少校验值的旧版生产者在重置时仍清空缓存，执行重置也清空缓存。校验值仅用于配对，不提供身份认证。

## 测试与验证范围

```bash
cargo test --manifest-path modules/odometry/fast_lio_dora/Cargo.toml --workspace --locked
python3 -m pytest tools/profile/tests/test_fast_lio_modules.py modules/odometry/fast_lio_dora/test -q
FAST_LIO_RUN_RUNTIME_TESTS=1 python3 -m pytest modules/odometry/fast_lio_dora/test -q
```

常规 Rust 测试不链接 Dora SDK。启用 `FAST_LIO_RUN_RUNTIME_TESTS=1` 后，测试会使用 C API 替身运行 `dora-node` 特性下的 panic 恢复单元测试及节点可执行程序，核对事件释放、发布顺序和异常恢复的地图点。可选构建测试检查默认关闭和独立构建入口。来源测试反向应用记录补丁并比较原快照 SHA-256。重定位的重启/消息顺序测试目标 `test_odom_restart` 只需 Eigen3、nlohmann-json 和 GoogleTest，在缺少 PCL、KISS-Matcher / small_gicp 的核心 CI 构建中也会运行。

合成数据测试与配置检查用于验证接口和软件行为，不构成实车精度、实时性、已有地图定位收敛或闭环建图性能的证明。3D 雷达和 IMU 的真实录制数据、地图及硬件未随该模块提供，需要单独完成回放和实车验收。

## 合成长时间内存与实时性检查

`benchmarks/long_run/` 提供独立、可复现的原生测试工具，直接执行本模块真实 Engine 的线格式解码、IMU/点云同步、算法、输出编码与检查点保存；不累积输出帧。它记录处理耗时的 p95、p99、最慢帧序号、超过 100 毫秒的次数、当前与峰值 RSS，以及固定 10 Hz 下的估计积压。以下命令从仓库根目录运行。

```bash
python3 modules/odometry/fast_lio_dora/benchmarks/long_run/run.py \
  --format MID360 --mode mapping --frames 36000 --points 12000 \
  --out /tmp/fast-lio-memory-run
```

输出目录须为新的或空的绝对目录，避免覆盖正式地图。默认加速回放的 36,000 帧代表 1 小时传感器时间。改用 `--paced --frames 600` 可按 10 Hz 运行约 1 分钟。固定三平面场景不包含 Dora SDK、调度或驱动。RSS 包含分配器和有界测量数组，需结合运行时长观察变化。详见[压测工具说明](benchmarks/long_run/README.md)。
