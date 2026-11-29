# P3 前段：Cartographer 2D 包（编译、节点、地图包）和 RPLIDAR A2M8 驱动 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 和 P1a 同时做 P3 里不依赖核心改动的部分：
- 新包 `dora-nav-cartographer`：不用 ROS，从源码编出 Cartographer；`carto2d_dora_node` 有建图和定位两种模式，保存版本化的地图包，重定位，判断 trust；
- RPLIDAR A2M8 驱动：tracer-mini-dora-node 包里的 C++ 节点，输出 `scan.sensor/v1`；
- Tracer 包的底盘节点 odom 加 `header.stamp_mono`。

都用合成数据测试，最后在台架上接真雷达（不动车）。

**Architecture:**
- **Cartographer 包：** `tools/build.sh` 先把 gmock 和 Cartographer 编进包自己的前缀 `build/prefix`，再编节点。
- **节点分三层：**
  - `src/core/`：纯逻辑，不依赖 Cartographer 和 dora，单元测试覆盖面最大；
  - `src/engine/`：包一层 Cartographer 的 `MapBuilder`；
  - `src/node/`：dora 的输入输出。
- **雷达驱动同样分两层：** `ScanBuilder` 是纯逻辑，SDK 和 dora 在外层。

**Tech Stack:**
- C++17，CMake 3.22，gtest（从 `/usr/src/googletest` 编进前缀）；
- Cartographer `877157a`（`/home/nvidia/nvme/cartographer`，只读）；
- 系统包：abseil 20210324、Ceres 2.0、protobuf 3.12、Lua 5.2、Cairo、Eigen 3.4、glog、gflags、boost-iostreams、nlohmann-json 3.10、OpenSSL 3（sha256）；
- dora C 节点 API（`~/dora-lab/deps/install/dora`）；
- Slamtec `rplidar_sdk`（BSD-2，钉一个发布标签）；
- Python 3.10 + pytest，只给 dora 集成测试和 Tracer 包用。

**Spec:** `docs/superpowers/specs/2026-11-29-nav-modules-design.md`（`f9bc2ea`），主要是 6.2、6.3、8.2、11.2、12.1、12.2、14 节。另外参照同目录的 P1a 计划 `docs/superpowers/plans/2026-11-29-nav-modules-p1a.md`：类型注册表的写法和决定 5（`angle_increment` 可以为负）。

## Global Constraints

- **没有 ROS：** 不 include、不链接、不 source `/opt/ros`。每个 shell 先 `source ~/dora-lab/env.sh >/dev/null 2>&1; export TMPDIR=$HOME/nvme/dora-lab/tmp`。
  - 配置后检查 `CMakeCache.txt`，编完检查 `ldd` 和 `readelf -d`。出现 `/opt/ros` 就失败。
  - CMake 3.22 没有 `CMAKE_IGNORE_PREFIX_PATH`，所以靠干净的环境、`CMAKE_PREFIX_PATH` 只给包自己的前缀，再加上这两道事后检查。
- **Cartographer 源码只读：** 编译目录在包的 `build/_carto`，不往 `/home/nvidia/nvme/cartographer` 写任何东西。
  - 编之前核对 `git -C … rev-parse --short HEAD` 是 `877157a`，`git status --porcelain` 为空，不符就停下来报告。
- **下载的代码不可信：** `rplidar_sdk` 克隆到一个新的空目录 `build/_deps/rplidar_sdk`。不运行它的任何脚本和 Makefile，源文件由我们的 CMake 列出来编译。记下标签和提交号。
- **Cartographer 包：** 目录 `~/nvme/dora-lab/tracer_node/dora-nav-cartographer`，本地 `git init`，**没有远程**；用户在 GitHub 建好 `bobdingAI/dora-nav-cartographer` 以后再推，要用户点头。
- **tracer-mini-dora-node：** 允许推送（用户已授权），但这份计划的提交**先不推**，等台架验证完一起报给用户。
- **不改核心工作区**（P1a 在改）。只读核心，用来校验描述（任务 8、11）。
- **硬件：** 接雷达、改串口权限（dialout 组或 udev 规则）都要先问用户。台架那一步不连车，也不动车。`dora-nav` 单元和自启动一律不碰。
- 提交身份用核心提交 831fe26 的作者，不配全局身份：
  `C=~/nvme/dora-lab/tmp/DORA_NAV-modules; A=$(git -C $C log -1 --format=%an 831fe26); E=$(git -C $C log -1 --format=%ae 831fe26); git -c user.name="$A" -c user.email="$E" commit ...`。
  提交说明最后一行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。
- 核心代码和核心文档里不出现 "cartographer"（`git grep -il cartographer -- ':!docs/superpowers'` 为空）。
- 消息格式和核心完全一致：
  - `pose.map_base/v1` 照 `modules/localization/pose_fuser/src/pose_json.h`；
  - `loc.trust/v1` 照 `loc_trust_node.cpp:7`；
  - `loc.state/v1` 照 `loc_refine_node.cpp:11`；
  - `initialpose/v1` 照 `nav_command.py:18-19`；
  - `grid.costmap/v1` 照 `modules/planner/nav_costmap/src/costmap_wire.h`。

## 我替用户做的决定（交计划时一起列给用户）

1. **gmock** 不装系统包（`libgmock-dev` 没装），从 `/usr/src/googletest` 编进包的前缀。Cartographer 配置时要它，但我们只编库和它要安装的 4 个工具，不编上游测试。
2. **`scan.sensor/v1` 按扫描方向排射线：**
   - RPLIDAR 是顺时针扫，所以 `angle_increment = −2π/n`；
   - 第 k 条射线是设备角度第 k 格的中心：`angle = rad(angle_offset_deg) − (k + 0.5)·2π/n`，不折回 ±π；
   - `angle_offset_deg` 默认 180，和 rplidar_ros 的 `angle = π − θ` 一致；P4 台架上用一个放在 +x 的物体核实。
3. **`stamp`、`scan_time`：**
   - `scan_time` 取相邻两圈收齐时刻之差的滑动平均，第一圈用 0.1 s；
   - `stamp` 是这一圈收齐的本机 CLOCK_MONOTONIC 时刻减去 `scan_time`；
   - `time_increment = scan_time / n`。
4. **默认 720 格**（0.5°），每格取最近的有效回波；没有回波，或者不在 `[range_min, range_max]` 里，写 +inf。
5. **trust 阈值的初值：** `min_match_ratio` 0.6，`match_dist_m` 0.10，`max_dist_without_constraint_m` 2.0。Lua 初值见任务 4。都写进默认配置，可以按 `modules.carto` 调。
6. **地图版本目录名** 用 `YYYYmmddTHHMMSSZ`（UTC），同一秒重复时加 `-1`、`-2`。`current` 是相对链接，指向 `versions/<名>`。
7. **测试世界：** 一个 10 m × 8 m 的房间，里面有 3 个箱子。C++ 版放在 `test/sim_world.*`，Python 版放在 `tests/synth_world.py`，两份用同一组墙和箱子的坐标（`tests/world.json`）。
8. **Tracer 包底盘节点的 `odom`** 加 `header.stamp_mono`：取这条里程计所用的那帧 0x221 收到时的 `time.monotonic()`。别的字段不动。

## Review Focus

1. **定位时刚启动、车还停着：** trust 要能在 10 s 内变成 0，并且一直保持，不能因为车不动就掉回 2（规格 12.1 节的理由）。测试：任务 7 的 `test_localization_converges_while_standing_still`。
2. **重定位以后还有旧轨迹的回调进来：** 必须丢掉，不能把位姿拉回旧的地方。测试：任务 5 的 `Engine.OldTrajectoryResultsAreDroppedAfterRelocalize`。
3. **保存地图时被打断：**
   - 磁盘写满，或者某个文件写不进去：`current` 要保持指向旧版本，节点以非零码退出，state 报 FAILED；
   - 没有清单的版本目录，以后解析时一律忽略。

   测试：任务 3 的 `MapStore.FailedWriteLeavesCurrent`、`MapStore.VersionWithoutManifestIsIgnored`。
4. **雷达拔掉，或者中途没有数据：** 驱动退出非零码，靠 dora 的 `on-failure` 重启；不能卡住不发，也不能发空扫描。carto2d 那边没有扫描时，按契约不再发 pose 和 trust（不发等于不可信）。测试：任务 10 的 `NodeLoop.GrabTimeoutExitsNonzero`（假设备）；任务 7 的 `test_silence_when_scans_stop`。
5. **非单位的地图坐标变换 T：** 输出位姿、输入的初始位姿、导出的栅格三者一致。只测单位变换，这三处都可能各自错。测试：任务 2 的 `SiteFrame.RelativeInitialPoseWithReference`、任务 6 的 `Grid.CornerInSiteFrame`，都用 yaw 4.4° 和 90°。

---

## File Structure

**`dora-nav-cartographer/`**

| 文件 | 职责 |
|---|---|
| `dora_nav_package.yaml` | 包清单：名字、钉的 Dora Nav、`provides: {modules: [carto2d]}` |
| `README.md` | 编译、没有 ROS、时间戳、地图包、trust 判据、Lua 参数 |
| `tools/build.sh` | 超级构建：gmock → Cartographer → 节点；最后跑 `check_no_ros.sh` |
| `tools/check_no_ros.sh` | 检查 `CMakeCache.txt`、`ldd`、`readelf -d` 里有没有 `/opt/ros` |
| `CMakeLists.txt` | 节点工程：`carto2d_core`、`carto2d_engine`、`carto2d_dora_node`、`carto2d_maps`、测试 |
| `src/core/scan_msg.{h,cpp}` | `scan.sensor/v1` 解析和序列化 |
| `src/core/site_frame.{h,cpp}` | 平面刚体变换、T、`relative_initial_pose` |
| `src/core/messages.{h,cpp}` | 位姿、trust、state 的 JSON；解析初始位姿、`odom.wheel/v2` |
| `src/core/trust_gate.{h,cpp}` | trust 的三条判据和状态机 |
| `src/core/match_ratio.{h,cpp}` | 栅格的距离场，算扫描贴合度 |
| `src/core/map_store.{h,cpp}` | 版本目录、清单、sha256、原子切换、解析 `current`、清理 |
| `src/engine/carto_engine.{h,cpp}` | 包 `MapBuilder`：两种模式、保存顺序、重定位顺序、约束计数 |
| `src/engine/grid_export.{h,cpp}` | 在场地坐标系里画栅格（`submap_painter`），写 pgm 和 yaml |
| `src/node/carto2d_dora_node.cpp` | dora 输入输出、配置和 env、退出码 |
| `tools/carto2d_maps.cpp` | 命令行：`verify`、`resolve`、`prune`、`to-grid`（pbstream → 栅格） |
| `config/carto2d.lua`、`config/carto2d_default.json` | Lua 参数；节点的默认配置 |
| `modules/_catalog/carto2d.yaml` | 模块描述（规格 8.2 节例二） |
| `test/*.cpp`、`test/sim_world.{h,cpp}` | gtest |
| `tests/world.json`、`tests/synth_world.py`、`tests/synth_feeder.py`、`tests/sink.py`、`tests/test_node_dora.py` | dora 集成测试 |

**`tracer-mini-dora-node/`**

| 文件 | 职责 |
|---|---|
| `drivers/rplidar/CMakeLists.txt`、`drivers/rplidar/build.sh` | 取 SDK（钉版本）并编译；最后检查没有 ROS |
| `drivers/rplidar/src/scan_builder.{h,cpp}` | 采样点 → `scan.sensor/v1`（决定 2–4） |
| `drivers/rplidar/src/lidar_io.h` | 设备接口（真 SDK 和测试用的假设备都实现它） |
| `drivers/rplidar/src/sdk_lidar.cpp` | 用 rplidar_sdk 实现 `lidar_io.h` |
| `drivers/rplidar/src/rplidar_dora_node.cpp` | dora 节点 |
| `drivers/rplidar/src/rplidar_bench.cpp` | 台架工具，不用 dora |
| `drivers/rplidar/test/test_scan_builder.cpp`、`test_node_loop.cpp` | gtest |
| `drivers/rplidar/config/rplidar_a2m8_default.json` | 默认配置 |
| `robots/_drivers/rplidar_a2m8.yaml` | 新格式的驱动描述 |
| `tracer_mini_node/chassis_node.py`、`tests/test_tracer_core.py` | odom 加 `stamp_mono` |

---

### Task 1: 包的骨架和不用 ROS 的超级构建

**Files:**
- Create: `dora_nav_package.yaml`, `README.md`（先写编译一节）, `.gitignore`（`build/`）, `tools/build.sh`, `tools/check_no_ros.sh`, `CMakeLists.txt`（先只有一个空的 `carto2d_core` 和一个 smoke 测试）, `test/test_smoke.cpp`

**Interfaces:**
- Produces:
  - `tools/build.sh [--jobs N] [--carto-src DIR]`：编出 `build/prefix/{lib/libcartographer.a, include/cartographer/…, share/cartographer/configuration_files/…}` 和 `build/node/`；
  - `tools/check_no_ros.sh <build dir>…`：有 `/opt/ros` 就退出 1，并打出位置。

**`build.sh` 的步骤：**
1. **检查环境：**
   - 环境里不许有 `ROS_*`、`AMENT_*` 变量；
   - `PATH` 里不许有 `/opt/ros`；
   - `CARTO_SRC`（默认 `/home/nvidia/nvme/cartographer`）在 `877157a`，而且是干净的。
2. **编 gmock：** `cmake -S /usr/src/googletest -B build/_gtest -DCMAKE_INSTALL_PREFIX=build/prefix -DCMAKE_BUILD_TYPE=Release && cmake --build … && cmake --install …`。
3. **编 Cartographer：**
   - 配置：`cmake -S $CARTO_SRC -B build/_carto -DCMAKE_INSTALL_PREFIX=build/prefix -DCMAKE_PREFIX_PATH=build/prefix -DCMAKE_BUILD_TYPE=Release -DBUILD_GRPC=OFF -DBUILD_PROMETHEUS=OFF -DBUILD_SHARED_LIBS=OFF`，环境里 `GMOCK_DIR=build/prefix`；
   - 编译：`cmake --build build/_carto --target cartographer cartographer_autogenerate_ground_truth cartographer_compute_relations_metrics cartographer_pbstream cartographer_print_configuration -j N`；
   - 安装：`cmake --install build/_carto`。
4. **`check_no_ros.sh build/_carto build/_gtest`。**
5. **编节点：** `cmake -S . -B build/node -DCMAKE_PREFIX_PATH=build/prefix -DDORA_ROOT=$HOME/dora-lab/deps/install/dora && cmake --build build/node -j N`。
6. **`check_no_ros.sh build/node`：** 查 CMakeCache，加上 `build/node` 下每个 ELF 的 `ldd` 和 `readelf -d`。

- [ ] **Step 1: 写 smoke 测试**
  - `test/test_smoke.cpp` include `cartographer/mapping/map_builder.h`，调 `cartographer::mapping::CreateMapBuilder` 的选项解析，用 Lua 读 `map_builder.lua`。
  - 断言 `use_trajectory_builder_2d` 能读出来。
- [ ] **Step 2: 跑 `tools/build.sh`，确认 smoke 测试先因为缺库失败**
  - 第一次只跑到 gmock 那一步也算。
  - 失败原因要看得出是缺 Cartographer。
- [ ] **Step 3: 写完 `build.sh`、`check_no_ros.sh`、`CMakeLists.txt`**
  - 节点工程里 `find_package(cartographer REQUIRED PATHS build/prefix NO_DEFAULT_PATH)`。
  - 再造一个反例：在 `$TMPDIR/noros_probe/` 写一个只有一行 `X:PATH=/opt/ros/humble` 的 `CMakeCache.txt`，确认 `check_no_ros.sh $TMPDIR/noros_probe` 退出 1 并打出这一行；做完删掉。
- [ ] **Step 4: 完整跑一次**
  - 命令：`tools/build.sh --jobs 8 && ctest --test-dir build/node --output-on-failure`
  - 期望：编译成功（第一次 Cartographer 大约 30–60 分钟）；`check_no_ros.sh` 两次都过；smoke 测试 PASS。
  - 在 README 记下实际用时和 `ldd build/node/test_smoke` 的依赖列表。
- [ ] **Step 5: 提交**（新包的第一个提交）`build: cartographer from source into the package prefix, no ROS`

---

### Task 2: 扫描消息和坐标系

**Files:**
- Create: `src/core/scan_msg.{h,cpp}`, `src/core/site_frame.{h,cpp}`
- Test: `test/test_scan_msg.cpp`, `test/test_site_frame.cpp`

**Interfaces:**
- Produces：

```cpp
struct ScanSensorV1 { double stamp, scan_time; float angle_min, angle_increment, time_increment, range_min, range_max;
                      std::vector<float> ranges; };
std::optional<ScanSensorV1> parse_scan(const uint8_t* data, size_t len, std::string* err);   // 长度对不上 -> nullopt
std::string serialize_scan(const ScanSensorV1&);
struct Mount { double x, y, z, roll, pitch, yaw; };   // base_footprint 里的传感器位姿
// Cartographer 要的点：tracking 坐标系 = base_footprint；时间 = 这一圈的结束；每个点的相对时间 <= 0
struct TimedPoint { float x, y, z, t_rel; };
std::vector<TimedPoint> to_tracking_points(const ScanSensorV1&, const Mount&, double* t_end);   // 跳过 inf 和超范围的
struct Pose2 { double x, y, yaw; };
Pose2 compose(const Pose2& a, const Pose2& b); Pose2 inverse(const Pose2&);
struct SiteFrame { Pose2 T; Pose2 to_site(const Pose2& carto) const; Pose2 to_carto(const Pose2& site) const; };
Pose2 relative_initial_pose(const Pose2& ref_global, const SiteFrame& f, const Pose2& requested_site);
    // = inverse(ref) ∘ inverse(T) ∘ requested（规格 12.1 节）
```

- [ ] **Step 1: 写失败的测试**

```cpp
// 两边包共用的字节样本（雷达驱动的测试用同一个十六进制串，保证两边的布局一致）：
// python3 -c "import struct,math;print((struct.pack('<ddfffffI',100.0,0.1,1.0,-0.5,0.05,0.15,12.0,2)+struct.pack('<2f',1.5,math.inf)).hex())"
TEST(ScanMsg, ParsesTheSharedSample) { /* parse -> 每个字段等于上面的值，ranges[1] 是 inf */ }
TEST(ScanMsg, RoundTrip) { /* serialize(parse(x)) == x */ }
TEST(ScanMsg, LengthMismatchIsRejected) { /* n 和实际长度不符 -> nullopt，err 写明 */ }
TEST(ScanMsg, NegativeIncrementAndTiming) {
  // n=4，angle_min=π，inc=-π/2，ti=0.025，stamp=10，scan_time=0.1，mount 是单位变换，ranges 全 1
  // 点 i 在角度 π - iπ/2；t_end = 10.1；t_rel_i = 10 + 0.025 i - 10.1
}
TEST(ScanMsg, MountYawAndOffsetMoveThePoints) { /* mount (0.2, 0, 0.1, 0, 0, π/2)，+x 方向 1 m 的回波 -> base 里是 (0.2, 1.0) */ }
TEST(SiteFrame, RoundTrip) { /* T=(1.5,0.5,4.4°)：to_carto(to_site(p)) == p，误差 1e-9 */ }
TEST(SiteFrame, RelativeInitialPoseWithReference) {
  // ref=(3,-2,30°)，T 取 (1.5,0.5,4.4°) 和 (0,0,90°)，requested=(4,1,120°)：
  // compose(ref, relative_initial_pose(...)) 要等于 T.to_carto(requested)，误差 < 1e-9
}
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现。** 3D 安装位姿用 roll / pitch / yaw 转到 base 里，z 照实际值保留；Cartographer 2D 会把点投影到平面上。
- [ ] **Step 4: 跑**
  - 命令：`cmake --build build/node -j8 && ctest --test-dir build/node -R "ScanMsg|SiteFrame" --output-on-failure`
  - 期望：全部 PASS。
- [ ] **Step 5: 提交** `feat(core): scan.sensor/v1 and the site frame transform`

---

### Task 3: 地图包的存储（版本目录、清单、原子切换）

**Files:**
- Create: `src/core/map_store.{h,cpp}`, `tools/carto2d_maps.cpp`（先只有 `verify`、`resolve`、`prune`）
- Test: `test/test_map_store.cpp`

**Interfaces:**
- Produces：

```cpp
struct BundleFile { std::string name; std::string bytes; };   // map.pbstream, map.pgm, map.yaml, map.carto.yaml
struct CommitResult { bool ok; std::string version_dir, error; };
CommitResult commit_bundle(const std::string& map_dir, const std::vector<BundleFile>& files,
                           const std::string& manifest_extra_yaml, std::function<std::string()> now_utc = utc_now);
    // 写进 versions/<名>/，每个文件 fsync，最后写 manifest.yaml 并 fsync，再 fsync 版本目录；
    // 建 current.tmp -> versions/<名>，rename 成 current，fsync map_dir
std::optional<std::string> resolve_current(const std::string& map_dir, std::string* err);   // 版本目录的绝对路径；清单不对 -> nullopt
bool verify_bundle(const std::string& version_dir, std::string* err);   // 4 个文件齐全，sha256 和清单一致
std::vector<std::string> prune(const std::string& map_dir, int keep);   // 删掉最旧的完整版本和没有清单的版本，永远不删 current 指的那个
```

**`manifest.yaml`：**

```yaml
bundle: carto2d_map
bundle_version: 1
created_utc: ...
files: [{name, sha256, bytes}, ...]
extra: {...}   # 由 manifest_extra_yaml 写进来：map_origin、cartographer 提交号、包的提交号
```

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(MapStore, CommitThenResolve) { /* commit -> resolve_current 返回 versions/<名>，verify 通过 */ }
TEST(MapStore, SecondCommitSwitchesCurrentAtomically) { /* 两次 commit：current 指向第二个，第一个还在 */ }
TEST(MapStore, FailedWriteLeavesCurrent) {
  // 第二次 commit 时把一个文件名设成目录名，让写入失败 -> ok == false；current 还指向第一个；没有 current.tmp 留下
}
TEST(MapStore, VersionWithoutManifestIsIgnored) { /* 手工建一个没有清单的版本目录 -> prune 删掉它，resolve 不受影响 */ }
TEST(MapStore, TamperedFileFailsVerify) { /* 改 map.pgm 的一个字节 -> verify_bundle 为 false，err 写明是哪个文件 */ }
TEST(MapStore, PruneKeepsCurrentAndNewest) { /* 7 个版本，current 指向最旧的那个；keep 5 -> 剩 5 个，current 指的还在 */ }
TEST(MapStore, SameSecondGetsSuffix) { /* now_utc 固定 -> 第二个版本叫 <名>-1 */ }
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现。**
  - 用 OpenSSL EVP 算 sha256；
  - 文件写法：`open`、`write`、`fsync`、`close`；
  - 符号链接：`symlink`，再 `rename`；
  - `carto2d_maps verify|resolve|prune` 只是包一层这些函数，退出码 0 / 1。
- [ ] **Step 4: 跑，确认全部 PASS。**
- [ ] **Step 5: 提交** `feat(core): carto2d_map bundle store -- versions, manifest, one atomic switch`

---

### Task 4: 消息、扫描贴合度和 trust 判据

**Files:**
- Create: `src/core/messages.{h,cpp}`, `src/core/match_ratio.{h,cpp}`, `src/core/trust_gate.{h,cpp}`, `config/carto2d_default.json`, `config/carto2d.lua`
- Test: `test/test_messages.cpp`, `test/test_match_ratio.cpp`, `test/test_trust_gate.cpp`

**Interfaces:**
- Produces：

```cpp
std::string pose_json(double t, const Pose2& site);                       // pose.map_base/v1，键照 pose_json.h
std::string trust_json(double t, int status, const std::string& reason, double match_ratio, int constraints);
std::string state_json(double t, const std::string& state, const std::string& reason);
std::optional<Pose2> parse_initialpose(const std::string& json, std::string* err);   // initialpose/v1
struct WheelOdom { double stamp_mono, x, y, yaw; };
std::optional<WheelOdom> parse_odom_v2(const std::string& json, std::string* err);   // 缺 header.stamp_mono -> nullopt
class OccupancyField {   // 从 map.pgm 和 map.yaml 建（场地坐标系，yaw 0）；距离场用两遍扫描的近似欧氏距离
 public: static std::optional<OccupancyField> load(const std::string& yaml_path, std::string* err);
         double distance(double x, double y) const; };   // 到最近占据格的距离，地图外是 +inf
double match_ratio(const OccupancyField&, const std::vector<std::pair<double,double>>& endpoints_site, double match_dist);
struct TrustParams { double min_match_ratio = 0.6, match_dist_m = 0.10, max_dist_without_constraint_m = 2.0; };
class TrustGate {   // 规格 12.1 节的三条判据和状态机
 public: explicit TrustGate(TrustParams);
  void on_relocalize();                                       // -> RELOCALIZING，trust 2
  void on_scan(double t, double ratio, int constraints_to_map_since_reloc, double dist_since_last_constraint);
  int status() const; std::string reason() const; std::string state() const;   // WAIT_DATA / RELOCALIZING / CONVERGING / TRACKING
};
```

**`carto2d.lua` 的初值**（规格 16 节交给实现者；照上游的 `trajectory_builder_2d.lua` 和 cartographer_ros 的 2D 例子，按 A2M8 改）：
- 公共：
  - `use_trajectory_builder_2d = true`，`num_accumulated_range_data = 1`；
  - `min_range = 0.15`，`max_range = 12.0`，`missing_data_ray_length = 5.0`；
  - `use_imu_data = false`，`use_online_correlative_scan_matching = true`；
  - `motion_filter.max_angle_radians = math.rad(0.5)`；
  - `collate_by_trajectory = true`。
- 建图：`POSE_GRAPH.optimize_every_n_nodes = 35`，`constraint_builder.min_score = 0.55`。
- 定位：
  - `pure_localization_trimmer = {max_submaps_to_keep = 3}`，`optimize_every_n_nodes = 20`；
  - `global_localization_min_score = 0.6`，`constraint_builder.sampling_ratio = 0.3`。

两种模式用同一个 Lua 文件，里面按 `CARTO_MODE` 分支：节点先把模式写进一个 Lua 全局变量，再读这个文件。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(Messages, PoseHasTheCoreKeys) { /* 解析回来以后有 header.timestamp、pose.position.{x,y,z}、pose.orientation.{x,y,z,w}；yaw 能还原 */ }
TEST(Messages, InitialPoseFromNavcmd) { /* 用 nav_command.py 那种格式的样本（在 nav_command 的测试里找一条）-> Pose2 */ }
TEST(Messages, OdomV1IsRejected) { /* 没有 stamp_mono -> nullopt，err 写 "odom.wheel/v2" */ }
TEST(MatchRatio, PerfectAndShifted) { /* 墙上的点 ratio 1.0；整体平移 0.3 m -> < 0.2 */ }
TEST(TrustGate, ConvergesThenTracks) { /* reloc -> 有扫描没约束：RELOCALIZING / 2 -> 有约束：CONVERGING -> ratio 够：TRACKING / 0 */ }
TEST(TrustGate, StandingStillKeepsTrust) { /* TRACKING 以后，dist 保持 0、约束数不变，扫 100 帧 -> 一直 0 */ }
TEST(TrustGate, MovingWithoutConstraintLosesTrust) { /* dist 超过 2.0 m 还没有新约束 -> 2，reason 写 "no_constraint_for_2.0m" */ }
TEST(TrustGate, PoorMatchLosesTrust) { /* ratio 0.4 -> 2，reason 写 "match_ratio 0.40 < 0.60"；state 回到 RELOCALIZING */ }
TEST(TrustGate, RelocalizeResetsTheConstraintCount) { /* 新的一次 on_relocalize 以后，旧的约束不算 */ }
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现，写好默认配置和 Lua。**
  - `carto2d_default.json` 的键：`lua_file`、`lua_dirs`（包的 `config/` 加上前缀的 `share/cartographer/configuration_files`）、`trust`（`TrustParams` 的三项）、`lidar_mount`（默认单位变换；描述里由 `sensor_mount` 派生覆盖）、`publish_grid_period_s`（建图时 5）、`state_period_s`（0.5）。
- [ ] **Step 4: 跑，确认全部 PASS。**
- [ ] **Step 5: 提交** `feat(core): messages, scan match ratio, trust gate; Lua and default config`

---

### Task 5: Cartographer 引擎（两种模式、保存顺序、重定位）

**Files:**
- Create: `src/engine/carto_engine.{h,cpp}`, `test/sim_world.{h,cpp}`, `tests/world.json`
- Test: `test/test_carto_engine.cpp`

**Interfaces:**
- Consumes: 任务 2–4。
- Produces：

```cpp
struct EngineOptions { std::string lua_file; std::vector<std::string> lua_dirs; bool localization; SiteFrame frame; Mount mount; };
class CartoEngine {
 public:
  explicit CartoEngine(const EngineOptions&);                 // SLAM：开一条轨迹
  bool load_frozen(const std::string& pbstream, std::string* err);   // 定位：LoadState(frozen=true)，记下冻结轨迹的 id
  void start_localization(const Pose2& initial_site);         // 按重定位的第 3 步开新轨迹
  void relocalize(const Pose2& requested_site);               // 规格 12.1 节第 1–5 步的 2–5（第 1 步由节点做）
  void add_scan(const ScanSensorV1&);                          // 只喂当前轨迹
  void add_odom(const WheelOdom&);
  std::optional<std::pair<double, Pose2>> latest_site_pose() const;   // (时间, 场地位姿)：最新的局部结果 × map<-local
  int constraints_to_frozen_since_reloc() const;               // pose_graph()->constraints() 里 INTER_SUBMAP、
                                                               // 节点在当前轨迹、子图在冻结轨迹的条数
  Pose2 frozen_last_node_global() const;                       // GetTrajectoryNodePoses() 里冻结轨迹最后一个节点
  // SLAM 保存：FinishTrajectory -> RunFinalOptimization -> 从同一个状态导出（pbstream 字节、子图位姿和网格）
  struct Snapshot { std::string pbstream; /* 给 grid_export 的子图数据 */ };
  Snapshot finish_and_snapshot();
};
```

**重定位的实现要点**（规格 12.1 节，照这个顺序）：
1. `FinishTrajectory(当前)`；
2. 用 `relative_initial_pose(frozen_last_node_global(), frame, requested)` 算相对位姿；
3. 开新轨迹，`initial_trajectory_pose` 填 `{to_trajectory_id = 冻结轨迹, relative_pose, timestamp = 冻结轨迹最后一个节点的时间}`；
4. 当前轨迹 id 换成新的；
5. 局部 SLAM 回调里，凡是轨迹 id 不是当前的结果，一律丢掉。

- [ ] **Step 1: 写失败的测试**（用 `sim_world` 合成扫描和里程计，噪声种子固定）

```cpp
TEST(Engine, MapsTheRoom) {           // 沿一圈路点开 60 s，最后停在 carto 坐标系的 (3,-2,30°)
  // finish_and_snapshot -> pbstream 不为空；重新加载以后，冻结轨迹最后一个节点距 (3,-2,30°) < 5 cm、< 1°
}
TEST(Engine, FirstGlobalPoseAfterRelocalizeIsTheRequest) {
  // T 取 (1.5,0.5,4.4°) 和 (0,0,90°)，都要测：加载上一步的图，relocalize(requested)，喂第一帧
  // -> 第一个全局位姿和 T.to_carto(requested) 相差 < 1 cm、< 0.5°（规格 12.1 节的单元测试）
}
TEST(Engine, ConvergesAfterThreeInitialPoses) {
  // 依次给 3 次初始位姿：在真值附近（偏 0.3 m、10°）、更近一点、远处（"绑架"：车被搬到房间另一头，给的初始位姿接近新的真值）
  // 每次 15 s 内 constraints_to_frozen_since_reloc() > 0，位姿和真值相差 < 5 cm、< 1°
}
TEST(Engine, OldTrajectoryResultsAreDroppedAfterRelocalize) {
  // relocalize 之后，旧轨迹 id 的回调用一个测试钩子注入 -> latest_site_pose 不变
}
TEST(Engine, OdomIsOptional) { /* 不喂 odom 也能建图和定位（精度放宽到 10 cm） */ }
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现。**
  - `sim_world`：读 `tests/world.json`（墙和箱子的线段），720 条射线，σ = 1 cm 的距离噪声，扫描时长 0.1 s，射线按决定 2 的顺时针顺序排列。
- [ ] **Step 4: 跑**
  - 命令：`ctest --test-dir build/node -R Engine --output-on-failure`
  - 期望：全部 PASS，大约 1–3 分钟。如果"绑架"那一项不收敛，先调 `global_localization_min_score` 和 `sampling_ratio`，并在 README 写明改了什么。
- [ ] **Step 5: 提交** `feat(engine): MapBuilder wrapper -- SLAM, frozen localization, relocalization against the frozen trajectory`

---

### Task 6: 在场地坐标系里导出栅格

**Files:**
- Create: `src/engine/grid_export.{h,cpp}`；`tools/carto2d_maps.cpp` 加 `to-grid <pbstream> --map-origin x,y,yaw_deg --out DIR`
- Test: `test/test_grid_export.cpp`

**Interfaces:**
- Produces：

```cpp
struct GridFiles { std::string pgm, yaml; };   // yaml：image、resolution、origin [x, y, 0.0]、negate、occupied_thresh、free_thresh
GridFiles export_grid(const CartoEngine::Snapshot&, const SiteFrame&, double resolution = 0.05);
    // 每个子图的位姿先乘上 T，再交给 io/submap_painter 的 PaintSubmapSlices；所以 pgm 和场地坐标轴对齐，yaml 的 yaw 是 0
```

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(Grid, CornerInSiteFrame) {
  // 在合成房间里建图，T 取 (1.5,0.5,4.4°) 和 (0,0,90°)：
  // 房间一个已知的墙角（world.json 里的坐标，世界 = carto 坐标系）用 T 换算到场地坐标系，
  // 在导出的栅格里找离它最近的占据格，距离 < 1 格（0.05 m）
}
TEST(Grid, YamlHasNoYaw) { /* origin 第三项是 0.0 */ }
TEST(Grid, PoseAndGridAgree) {
  // 定位模式下 latest_site_pose 换算出来的扫描端点，在导出的栅格里的 match_ratio > 0.9
}
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现**，栅格格式照 `nav_costmap/src/occupancy_grid.cpp` 的读法。
- [ ] **Step 4: 跑，确认全部 PASS。**
- [ ] **Step 5: 提交** `feat(engine): occupancy grid painted in the site frame (yaw 0)`

---

### Task 7: dora 节点 `carto2d_dora_node`

**Files:**
- Create: `src/node/carto2d_dora_node.cpp`, `tests/synth_world.py`, `tests/synth_feeder.py`, `tests/sink.py`, `tests/test_node_dora.py`
- 照着写：dora 的用法照核心的 `modules/localization/loc_trust_dora/src/loc_trust_node.cpp`；Python 节点照 `tools/conformance/nodes/state_monitor.py`

**Interfaces:**
- Consumes: 任务 2–6。
- Produces：

**节点的接口：**
- **命令行和 env：**
  - 参数：`<gen>/carto2d.json`；
  - `CARTO_MODE`：`mapping` 或 `localization`；
  - `NAV_MAP_OUT`：建图时的地图目录；
  - `CARTO_MAP_ORIGIN`：`x,y,yaw_deg`，空就是单位变换；
  - `CARTO_MAP`：定位时用的版本目录。渲染器在渲染时把场地的 `current` 解析好，填版本目录的绝对路径。
- **输入：** `scan`、`odom`（可选）、`initialpose`（可选）、`tick`。
- **输出：**
  - `map_base`：每处理完一帧扫描发一次；
  - `trust`：每帧扫描发一次；
  - `state`：变化时立即发，平时每 0.5 s 一次；
  - `grid`：`grid.costmap/v1`；定位时启动后发一次，然后每 10 s 一次；建图时每 `publish_grid_period_s` 一次。
- **没有扫描就不发 `map_base` 和 `trust`**，契约规定不发等于不可信。`state` 照发：一直没有过扫描时报 WAIT_DATA，有过扫描以后停了，就停在最后的状态，但 reason 写 `no_scan`。
- **定位模式启动：**
  1. `verify_bundle(CARTO_MAP)`，再 `load_frozen`；
  2. 读栅格建 `OccupancyField`；
  3. 初始位姿取地图最后一个节点的位置，换算到场地坐标系，再用 `start_localization` 开轨迹；
  4. 然后等扫描。
- **收到初始位姿：** 先发 trust 2 和 RELOCALIZING，然后 `engine.relocalize`，再 `gate.on_relocalize`。
- **建图模式收到 dora 的 Stop：**
  1. `finish_and_snapshot`、`export_grid`，写 `map.carto.yaml`（`T`、包的提交号、Cartographer 的提交号）；
  2. `commit_bundle(NAV_MAP_OUT, …)`；
  3. 成功：打 `carto2d: saved <版本目录>`，退出码 0；失败：state 发 FAILED 并写原因，退出码 3。
- **退出码：**
  - 0：正常；
  - 2：配置或地图包不对，启动就失败；
  - 3：保存失败。

**集成测试**（`tests/test_node_dora.py`，用 `dora up`、`dora start`、`dora stop --grace-duration 120s`）：
- **`synth_feeder.py`：**
  - 按 `world.json` 用 numpy 做光线投射，按决定 2–4 输出 `scan`；`odom` 是 v2；
  - 路线是 `FEEDER_ROUTE` 指定的一组路点；
  - 可以在给定时刻把车"搬走"（`FEEDER_KIDNAP_AT=秒,x,y,yaw`），并在给定时刻发初始位姿（`FEEDER_INITIALPOSE_AT=秒,x,y,yaw`）。
- **`sink.py`：** 把收到的每条消息连同接收时间写成 JSONL。

```python
def test_mapping_saves_a_versioned_bundle(tmp_path):
    # 建图数据流跑 60 s，再 dora stop --grace-duration 120s
    # -> <map>/current 指向 versions/<名>；verify 通过；4 个文件加清单都在；日志里有 "carto2d: saved"
def test_localization_meets_the_contract(tmp_path):
    # 用上一步的地图，T = (1.5,0.5,4.4°)，跑 40 s
    # -> pose ≥ 5 Hz 且间隔 ≤ 0.3 s；trust 同样；state ≥ 1 Hz 且间隔 ≤ 1.0 s；
    #    10 s 内 trust 0、TRACKING；全程位置误差 < 5 cm、朝向误差 < 1°（真值从 feeder 的日志取，换算到场地坐标系）
def test_localization_converges_while_standing_still(tmp_path): ...   # 路线只有一个点；10 s 内 trust 0，之后 20 s 一直 0
def test_initialpose_relocalizes_and_reconverges(tmp_path): ...       # 第 15 s 搬车 + 第 15.5 s 发初始位姿 -> 5 s 内 RELOCALIZING，15 s 内误差回到限度内
def test_silence_when_scans_stop(tmp_path): ...                       # feeder 第 20 s 停发扫描 -> 0.5 s 内不再有 map_base 和 trust
def test_bad_bundle_exits_2(tmp_path): ...                            # 改一个字节 -> 节点退出码 2，日志写明哪个文件
```

- [ ] **Step 1: 写失败的测试**（上面 6 个）。
- [ ] **Step 2: 跑，确认失败**（节点还没有）。
- [ ] **Step 3: 实现节点和三个 Python 辅助文件。**
- [ ] **Step 4: 跑**
  - 命令：`python3 -m pytest -q tests/test_node_dora.py`
  - 期望：6 个 PASS，大约 6 分钟。
  - 跑之前确认 dora 协调器的状态：Tracer 的 `dora-nav` 单元可能正在跑。测试用自己的数据流名字，不停别人的数据流，也不执行 `dora destroy`。
- [ ] **Step 5: 提交** `feat(node): carto2d_dora_node -- mapping with a versioned save, localization per contract v1`

---

### Task 8: 模块描述、包清单、README

**Files:**
- Create: `modules/_catalog/carto2d.yaml`；`README.md` 写全
- Modify: `dora_nav_package.yaml`（`provides: {modules: [carto2d]}`，`dora_nav` 钉 `feature/nav-modules` 当时的提交）

**内容：**
- **`carto2d.yaml`：** 照规格 8.2 节例二。
  - 节点 env 加 `CARTO_MAP: "@MAP_CARTO2D_MAP@"`（地图包的版本目录，由渲染器填）；
  - `config`：`carto: {node: carto, gen: carto2d.json, default: config/carto2d_default.json, derive: [{sensor_mount: {slot: lidar2d, key: [lidar_mount]}}]}`，键照 P1a 的决定 4；
  - `sim: {slots: [lidar2d], odom: true}`；
  - `writes_maps: [carto2d_map]`。
- **README 各节：**
  - 编译（用时、没有 ROS 的检查）；
  - 节点接口（输入、输出、env、退出码）；
  - 时间（CLOCK_MONOTONIC，扫描结束时刻，点的相对时间为负）；
  - 地图包（文件、清单、版本目录、`current`、`carto2d_maps` 的用法）；
  - 坐标系对齐（T 的三处换算）；
  - trust 判据和阈值；
  - Lua 参数和调参的记录；
  - 已知限制。

- [ ] **Step 1: 写测试 `tests/test_package_files.py`：**
  - YAML 能解析；`provides.modules` 里每一项都有对应的描述文件；
  - 描述里的 `config.carto.default` 文件存在，其中有 `lidar_mount` 这个键；
  - 节点的 `path`（`build/node/carto2d_dora_node`）在编完以后存在。
- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 写描述、清单、README。**
- [ ] **Step 4: 跑，确认通过。**
  - 如果 P1a 的任务 4 和 5 已经提交到 `feature/nav-modules`，再用核心的加载器校验一次：

```bash
cd ~/nvme/dora-lab/tmp/DORA_NAV-modules/tools/profile && python3 -c "
from profile_lib.layout import Layout; from profile_lib.modules import load_module; from profile_lib.types import load_types
L = Layout('$HOME/nvme/dora-lab/tmp/DORA_NAV-modules', '$HOME/nvme/dora-lab/tracer_node/dora-nav-cartographer', '$TMPDIR/ws_carto')
print(load_module(L, 'carto2d', load_types(L.roots()))['provides'])"
```

  期望：打印出 4 个端口，没有报错。P1a 那两步还没好的话，在 README 的"已知限制"里记一笔，留到 P1b。
- [ ] **Step 5: 提交** `feat(package): carto2d module description, package manifest, README`

---

### Task 9: RPLIDAR 的 `ScanBuilder` 和 SDK 编译

**Files**（都在 tracer-mini-dora-node 包里）：
- Create: `drivers/rplidar/CMakeLists.txt`, `drivers/rplidar/build.sh`, `drivers/rplidar/src/scan_builder.{h,cpp}`, `drivers/rplidar/src/lidar_io.h`
- Test: `drivers/rplidar/test/test_scan_builder.cpp`

**Interfaces:**
- Produces（`ScanSensorV1` 在这个包里自己定义一份，字段和 Cartographer 包任务 2 的完全一样；两边靠同一个字节样本对齐）：

```cpp
struct ScanSensorV1 { double stamp, scan_time; float angle_min, angle_increment, time_increment, range_min, range_max;
                      std::vector<float> ranges; };
struct Sample { double angle_cw_deg; double dist_m; uint8_t quality; };   // SDK 的一个点：角度顺时针，距离 0 = 没有回波
struct ScanConfig { int n_bins = 720; double angle_offset_deg = 180.0, range_min = 0.15, range_max = 12.0; };
class ScanBuilder {
 public: explicit ScanBuilder(ScanConfig);
  // 一整圈收齐：t_done = 收齐时的 CLOCK_MONOTONIC；scan_time 按决定 3 做滑动平均
  ScanSensorV1 build(const std::vector<Sample>& revolution, double t_done);
};
std::string serialize_scan(const ScanSensorV1&);   // 布局和 Cartographer 包里的同名函数一样（同一份字节样本）
class LidarIO {    // lidar_io.h：节点只认这个接口；测试用假的，真的在 sdk_lidar.cpp
 public: virtual ~LidarIO() = default;
  virtual bool open(const std::string& port, int baud, std::string* err) = 0;
  virtual bool healthy(std::string* err) = 0;
  virtual bool start(std::string* err) = 0;
  virtual bool grab(std::vector<Sample>* out, double timeout_s, std::string* err) = 0;   // 一整圈，按角度升序
  virtual void stop() = 0;                             // 停扫描、停电机
};
```

**`build.sh`：**
1. 检查环境里没有 ROS；
2. 取 SDK：`git ls-remote --tags https://github.com/Slamtec/rplidar_sdk` 选最新的发布标签，`git clone --depth 1 --branch <标签>` 到新的空目录 `build/_deps/rplidar_sdk`；
3. 把标签和 `git rev-parse HEAD` 写进 `drivers/rplidar/SDK_PIN`。以后只按 `SDK_PIN` 取：提交号对不上就停下来；
4. `cmake -S drivers/rplidar -B build/rplidar … && cmake --build …`；
5. 用 `ldd` 和 `readelf -d` 检查编出来的东西里没有 `/opt/ros`。

`CMakeLists.txt` 自己列出 SDK 要编的源文件（核心库和 Linux 串口 HAL）。具体文件照钉的那个标签的目录结构，列表写进 CMakeLists。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(ScanBuilder, SharedByteSample) {
  // 照 Cartographer 包任务 2 的同一个十六进制串：用那组字段拼 ScanSensorV1 -> serialize_scan 和十六进制串逐字节相同
}
TEST(ScanBuilder, ClockwiseBecomesNegativeIncrement) {
  // n=4，offset=180：一个点在设备角 10°（第 0 格）-> ranges[0] 是它；angle_min = π - π/4；increment = -π/2
}
TEST(ScanBuilder, NearestReturnPerBinAndInfForEmpty) { /* 同一格两个点取近的；空格是 inf；dist 0 或 quality 0 不算 */ }
TEST(ScanBuilder, OutOfRangeIsInf) { /* 0.10 m 和 13 m 都写 inf */ }
TEST(ScanBuilder, StampIsDoneMinusScanTime) {
  // 第一圈 scan_time = 0.1；之后用相邻两圈 t_done 的差做滑动平均；stamp = t_done - scan_time；time_increment = scan_time / n
}
TEST(ScanBuilder, ObjectAtPlusXIsAtAngleZero) {
  // offset 180：设备角 180° 的点（rplidar_ros 约定里的正前方）-> 换算出的角度 ≈ 0（差半格以内）
}
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现 `ScanBuilder`、`build.sh`、`CMakeLists.txt`。** 第一次跑 `build.sh` 会取 SDK 并生成 `SDK_PIN`。
- [ ] **Step 4: 跑**
  - 命令：`drivers/rplidar/build.sh && ctest --test-dir build/rplidar --output-on-failure`
  - 期望：全部 PASS；`SDK_PIN` 里有标签和提交号。
- [ ] **Step 5: 提交** `feat(rplidar): scan builder (scan.sensor/v1, clockwise rays) and the pinned SDK build`

---

### Task 10: RPLIDAR 的 dora 节点、台架工具和驱动描述

**Files:**
- Create: `drivers/rplidar/src/sdk_lidar.cpp`, `drivers/rplidar/src/rplidar_dora_node.cpp`, `drivers/rplidar/src/rplidar_bench.cpp`, `drivers/rplidar/config/rplidar_a2m8_default.json`, `robots/_drivers/rplidar_a2m8.yaml`
- Modify: `README.md`（加"RPLIDAR A2M8"一节）、`tests/test_package_files.py`（描述能解析，路径存在）
- Test: `drivers/rplidar/test/test_node_loop.cpp`

**Interfaces:**
- Consumes: 任务 9。
- Produces:
  - 节点的主循环抽成 `int run_loop(LidarIO&, const ScanConfig&, Sender send, StopFlag stop)`，返回退出码。dora 和 SDK 只在 `main()` 里接上。
    - `using Sender = std::function<void(const std::string& output, const std::string& bytes)>;`
    - `using StopFlag = std::function<bool()>;`：收到 dora 的 Stop 或者 SIGTERM、SIGINT 时为真。
  - **退出码：**
    - 0：收到 Stop；
    - 2：打不开设备，或者健康检查不过；
    - 1：运行中 `grab` 超时（2 s）或者出错。

    每次退出前都调 `stop()`。
  - **默认配置：** `{"port": null, "baud": 115200, "n_bins": 720, "angle_offset_deg": 180.0, "range_min": 0.15, "range_max": 12.0, "scan_mode": "Standard", "grab_timeout_s": 2.0}`。
  - **驱动描述**（新格式，按 P1a 计划的任务 4）：

```yaml
module: rplidar_a2m8
role: sensor
kind: lidar2d
contract: {sensor: 1}
flows: [nav, localization, mapping]
provides:
  scan: {from: "@SELF@/scan", type: scan.sensor/v1}
nodes:
  - id: "@SELF@"
    path: build/rplidar/rplidar_dora_node        # 相对包根
    restart_policy: on-failure
    restart_delay: 1.0
    max_restart_delay: 10.0
    args: "@GEN@/@SELF@.json"
    outputs: [scan]
config:
  rplidar: {node: "@SELF@", gen: "@SELF@.json", default: drivers/rplidar/config/rplidar_a2m8_default.json,
            from_profile: {port: self.params.port}, required_params: [port]}
```

- [ ] **Step 1: 写失败的测试**（`FakeLidar` 实现 `LidarIO`）

```cpp
TEST(NodeLoop, UnhealthyExits2AndStops) { /* healthy 为 false -> 2；stop() 调过 */ }
TEST(NodeLoop, SendsOneScanPerRevolution) { /* 3 圈 -> 发 3 条 scan，每条长度 = 44 + 4·n_bins */ }
TEST(NodeLoop, GrabTimeoutExitsNonzero) { /* grab 返回 false -> 1；stop() 调过；没有发空扫描 */ }
TEST(NodeLoop, StopFlagStopsCleanly) { /* 第 2 圈后设 stop -> 0；stop() 调过 */ }
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现。**
  - `sdk_lidar.cpp` 用 SDK 的 `getHealth`、`startScan`（标准模式）、`grabScanDataHq`、`ascendScanData`、`stop`、`setMotorSpeed(0)`。具体函数名照钉的那个版本。
  - `rplidar_bench`：参数 `--port`、`--seconds 10`；打印健康状态、每秒圈数、平均有效点数，以及最近的一团回波的角度（按决定 2 换算以后的角度）。不用 dora，只读设备。
- [ ] **Step 4: 跑，确认通过**
  - 命令：`drivers/rplidar/build.sh && ctest --test-dir build/rplidar --output-on-failure && python3 -m pytest -q tests`
  - 期望：全部 PASS。包原有的 Python 测试（87 个）照过。
- [ ] **Step 5: 提交** `feat(rplidar): dora node, bench tool and the rplidar_a2m8 driver description (sensor/lidar2d)`

---

### Task 11: Tracer 包的底盘节点 odom 加 `stamp_mono`

**Files:**
- Modify: `tracer_mini_node/chassis_node.py`（`odom()` 加 `header.stamp_mono`；调用处传入那帧 0x221 收到时的 `time.monotonic()`）、`README.md`（odom 一节写明 v2）
- Test: `tests/test_tracer_core.py`

- [ ] **Step 1: 写失败的测试**

```python
def test_odom_carries_stamp_mono():
    core = make_core()                       # 用这个文件里现有的辅助函数
    o = core.odom(12.5, 7, stamp_mono=1000.25)
    assert o["header"]["stamp_mono"] == 1000.25 and o["header"]["timestamp"] == 12.5 and o["header"]["seq"] == 7

def test_replayed_car_odom_has_monotonic_stamps(): ...   # 用 test_replay_car 的回放：stamp_mono 严格递增，和 0x221 的接收时间一致
```

- [ ] **Step 2: 跑，确认失败。**
- [ ] **Step 3: 实现。** 先看 `t` 本来是什么时钟：如果它就是 `time.monotonic()`，`stamp_mono` 取同一个值，并在 README 写明。
- [ ] **Step 4: 跑全部测试，再跑一次包的 L2**

```bash
python3 -m pytest -q tests && TAG=stampmono bash ~/nvme/dora-lab/tmp/pkg_l2_only.sh
```

  期望：Python 测试全部 PASS（比任务 10 结束时多 2 个）；L2 是 63 PASS / 0 FAIL / 0 SKIP，和以前一样。L2 对着 `fd24411` 的实验工作区跑，不碰 P1a 的工作区。
- [ ] **Step 5: 提交** `feat(chassis): odom header.stamp_mono (CLOCK_MONOTONIC; odom.wheel/v2)`

---

### Task 12: 台架验证真雷达（先问用户，不动车）

- [ ] **Step 1: 先问用户。** 下面几件事要用户同意：
  1. 把 A2M8 插到 Orin 的 USB 上；车可以不上电。
  2. 串口权限。用户 `nvidia` **不在 dialout 组**（2026-11-29 核过）。二选一：
     - (a) `sudo usermod -aG dialout nvidia`：要重新登录，`dora-nav` 用户单元也要重启才生效；
     - (b) 加一条 udev 规则 `/etc/udev/rules.d/60-rplidar.rules`，把 CP210x（`10c4:ea60`）给 `plugdev` 组（`nvidia` 已经在这个组里），`MODE="0660"`。不用重新登录，重插就生效。

     我推荐 (b)。
  3. sudo 照 `sudo -S -p '' <命令> < ~/sudo.txt`，不打印、不复制那个文件。
- [ ] **Step 2: 查设备**

```bash
ls -l /dev/serial/by-id/ | grep -i -E "cp210|silicon"
```

  期望：有一个 `usb-Silicon_Labs_CP2102…` 指向 `ttyUSB*`。把完整的 by-id 路径记下来，填进 2D 变体的档案（P3 后段）。

- [ ] **Step 3: 跑台架工具（只读设备，不起数据流）**

```bash
build/rplidar/rplidar_bench --port /dev/serial/by-id/<上一步的名字> --seconds 20 | tee ~/nvme/dora-lab/tracer_node/live_rplidar/bench_1.txt
```

  期望：
  - 健康状态 OK；每秒约 10 圈；有效点 300–800 个，看环境；
  - 退出以后电机停转，现场的人确认。
- [ ] **Step 4: 核对角度约定**
  - 请现场的人在雷达标记的正前方（准备作为车头 +x 的方向）约 0.5 m 处放一个箱子，再跑一次。
  - 期望：最近一团回波的角度在 0° ± 5° 以内。不在的话，记下实际角度，改 `angle_offset_deg` 的默认值并说明理由，回到任务 9 补一个测试。
- [ ] **Step 5: 写记录** `~/nvme/dora-lab/tracer_node/live_rplidar/NOTE_bench_<日期>.md`（中文）。内容：设备路径、权限是怎么解决的、圈数、点数、角度核对结果、电机能停。然后把两个包的提交报给用户，问要不要推 tracer-mini-dora-node。

---

## 本计划之后（P3 后段，等 P1b、P2）

- Tracer 2D 变体 `agilex_tracer_mini_2d`：要 `sensors:` 表和 `pipeline`（P1b），以及 Tracer 包的底盘驱动描述声明 `odom.wheel/v2`。
- 仿真建图（`sim_tour`）、`sim_garage_carto` 场地、L1-loc 回放和 L2 在环：要 P2 的 sim2d 输出和 L1-loc 套件。
- 用实车录的 A2M8 数据离线建图、离线定位。然后进 P4 实车。
