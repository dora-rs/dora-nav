# R6 核心干净构建（计划）

日期：2026-12-01。总纲：`docs/superpowers/specs/2026-11-30-hardware-decoupling-goal.md`（第 5 节 R6，验收标准 G3、G5；第 9 节目标布局——本包**不挪模块**）。

## 目标

- **G5：** 在没有安装厂商 SDK、不复用构建缓存的环境里，`BUILD_DRIVER=OFF`、`BUILD_CHASSIS=OFF`，核心照样构建，ctest、pytest 过，参考车 `ref_ackermann` L2 过。
- **G3（边界检查部分）：** 核心构建目标的链接里没有厂商 SDK；核心目标的源码里没有车型名。检查做成仓库里的脚本 + 测试，能像 CI 一样重复跑。文档、迁移说明和测试记录可以保留车型名。

**不在范围：** 移走树内车型（R5）、按第 9 节挪目录、改传感器格式约定的名字（公开接口，见"已知限制"）、实车、推送。

## "厂商 SDK"的定义

厂商 SDK = 某个具体车型或传感器厂商给的、只为跟这家硬件说话的库或源码，不管是装在依赖前缀里还是拷在树里：

| 名字 | 在哪 | 谁用 |
|---|---|---|
| Livox-SDK2（`liblivox_lidar_sdk_*`、`livox_lidar_*.h`） | `deps/install`；源码 `third_party/Livox-SDK2` | `modules/drivers/livox_driver` |
| RoboSense `rs_driver` | 源码 `modules/drivers/rslidar_sdk/src/rs_driver` | `rslidar_sdk` |
| AgileX `ugv_sdk` | 源码 `modules/chassis/ranger_dora_node/ugv_sdk` | `ranger_dora_node`、`tracer_dora_node` |
| Unitree（Go2，ROS 2 消息） | 系统里没有；`go2_twist_dora` 里 | `go2_twist_dora` |
| WitMotion | 没有 SDK（自己写的 Modbus 驱动 `wit_imu_dora`） | — |

另外两个**只给驱动用的硬件 I/O 库**也不让核心碰：`libpcap`（`rs_driver` 读 pcap）和 `libserial`（`dora_mickrobot`，本来就不构建）。它们是通用库，不算厂商 SDK，但核心不需要，干净前缀里也去掉，检查一起查。

**不算厂商 SDK（通用库）：** dora C 节点 API、PCL、Eigen、nlohmann-json、yaml-cpp、Boost、TBB、glog、OpenMP、g2o、small_gicp、ndt_omp、robin / kiss_matcher / pmc、xenium、rerun SDK（及其自带的 arrow）。PCL 的 `io` 组件在 Ubuntu 打包里传递链接 OpenNI / OpenNI2 / libusb（深度相机库，和我们支持的车、传感器无关）：通用库的传递依赖，允许，检查里单列。

## 做法

1. **干净环境：** 在 `work/r6/core` 新 `git clone` 核心（不拷 `build/`），新建 `build/`；容器镜像 `dora-nav-dev:22.04`（没有 ccache，没有 ROS）。依赖前缀 `work/r6/deps-core`：从 `deps/install` 逐项链接通用库，去掉 Livox、pcap、serial 的头文件和库，`lib/cmake` 拷贝（导入前缀落在 `deps-core` 里，不会绕回 `deps/install/include`）。镜像里本来没有 Livox / ugv_sdk / rs_driver / unitree（`find /` 查过）。
2. **配置：** `-DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF`，其余开关保持默认 ON（除非某项只因为厂商 SDK 才失败，那就写理由）；`-DCMAKE_PREFIX_PATH=deps-core -DDORA_ROOT=deps-core/dora`；打开 CMake 文件 API（codemodel）和 `compile_commands.json` 给边界检查用。`-j6`。
3. **测试：** 这个检出上跑 ctest、README 那组 pytest（+ `modules/interface/nav_command`、`apps/common`）、selftest、`ref_ackermann` L2（`sim_box_3p2x4p6`，`DORA_NAV` 指向干净检出，Studio 桥用重建的 `build/nav-bridge-git-target/release`）。L2 或测试要用到驱动 / 底盘目标的，记下来并在核心里修掉依赖（或写明理由）。
4. **边界检查**（新 `tools/conformance/core_boundary.py` + pytest）：
   - `links <build>`：从 CMake 文件 API 取核心目标（源码目录不在 `modules/drivers/`、`modules/chassis/` 下的全部可执行文件和库），查每个目标的链接命令（静态库 `ldd` 看不到）、编译命令的 `-I`、`ldd` 结果，不许出现厂商 SDK / 驱动专用库；另查构建树里没有被编译的厂商目录。正常全量构建（驱动开着）上也能跑：只看核心目标。
   - `names [<repo>]`：扫核心目标的 C++ 源码和 CMake（同一份核心目录清单，排除模块里拷来的第三方代码 `third_party/`、`3rdparty/`），按车型名 / 厂商名列出每一处；注释允许（列出），代码里的标识符和字符串必须在允许清单里（每条写理由），否则失败。测试源码（`test/`）单列。
5. **便宜的就修：** 中性命名、中性默认值；Tracer 行为和 golden 不变。剩下的写进"已知项"留给 R5。
6. **干净构建碰到的问题就修**（缺 `find_package` 保护、核心目标无条件包含厂商头文件、测试依赖驱动目标等），正常全量构建不变。
7. **回归**（正常检出 `src/DORA_NAV` + 它的全量构建）：ctest -j6、pytest 那组、selftest 25/25、Tracer L2（`C2.state_rate` 偶发就重跑一次）、Hunter L2、`ref_ackermann` L2；Tracer / go2 / `ref_ackermann` / `hunter_se` 生成结果不变（除非有意）。

## 任务

1. 计划（本文件），先提交。
2. 干净前缀 + 干净检出 + 配置 + 构建 + ctest。
3. pytest、selftest、`ref_ackermann` L2（干净检出）。
4. 边界检查脚本和测试；名字命中清单；便宜的修掉。
5. 修干净构建暴露的问题（如有）。
6. 回归（正常检出）。
7. 更新本文"进度"、总纲第 6 节 R6 行和第 4 节 G3 / G5 状态。不推送。

## 验收

- 干净检出 + 干净前缀，`BUILD_DRIVER=OFF`、`BUILD_CHASSIS=OFF`，构建 0 错误；ctest 全过；pytest 全过；selftest 全过；`ref_ackermann` L2 全过。
- `core_boundary.py links` 在干净构建和正常全量构建上都 0 违规；`names` 0 个未登记的代码命中；两者有 pytest。
- 正常检出回归全过，生成结果不变。

## 已知限制（先写下的）

- 传感器线格式名 `MID360`（`lio.dora.point_format`、`scan_matching.input_format`）是传感器格式约定 1.0 的公开名字，改名是破坏性变更，本包不改，登记在允许清单里。
- 上游算法代码里的传感器枚举（Super-LIO 的 `LIVOX`、lightning-lm 的 `LIVOX` / `MID360`）是上游的，不改。
- G3 的另一半（`modules/chassis/`、`robots/` 只留参考车和仿真车）是 R5。

## 进度

**2026-12-01 完成。** 提交：`49c47c0`（计划）、`5388e00`（边界检查、注释去车型名、selftest 顶替）、`529815c`（`super_lio_app_paths` 只在 `BUILD_DRIVER` 时登记；`docs/INTEGRATION.md` 只构建核心）、本次（进度、总纲第 4、6 节）。脚本和日志：`/home/demo/dora_nav_x/work/r6/`（`build_core.sh`、`run_core.sh`、`reg.sh`、`final.sh`、`render_cmp.sh`），`logs/r6_*.log`、`logs/r6_first/`（`5388e00` 那一轮）。

### 干净环境

- 检出：`work/r6/core`，每轮都是新 `git clone`（没有 `build/`），新建 `build/`。镜像 `dora-nav-dev:22.04` 没有 ccache、没有 ROS，`find /` 查不到 Livox、ugv_sdk、rs_driver、unitree。
- 依赖前缀 `work/r6/deps-core`：`deps/install` 的通用库逐项链接，**去掉** `livox_lidar_*.h`、`liblivox_lidar_sdk_*`（Livox-SDK2）、`pcap*`、`libpcap*`、`serial/`、`libserial.so`；`lib/cmake` 是拷贝（导入前缀落在 `deps-core`，不会绕回 `deps/install/include`）。dora C API 1.1.0 来自 `deps-core/dora`。
- 配置：`-DCMAKE_BUILD_TYPE=Release -DDORA_ROOT=deps-core/dora -DCMAKE_PREFIX_PATH=deps-core -DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF`，**其余开关都是默认 ON**——没有别的开关因为厂商 SDK 要关。`ndt_omp`、g2o、rerun、small_gicp、robin / kiss_matcher 都从 `deps-core` 找到；`fast_gicp` 本来就是可选、没找到（和全量构建一样）。
- 三轮：`90c80de`（改动前的基线）构建 0 错误，649 s；`5388e00` 608 s；`529815c`（最终）配置 7 s、构建 **571 s**（`-j6`，最高温度 50 °C）。

### 结果（干净检出）

| 项 | `5388e00` | `529815c`（最终） |
|---|---|---|
| 构建 | 0 错误 | 0 错误 |
| ctest | 457/458：`super_lio_app_paths` 失败（见下） | **457/457**（`loc_refine_provenance` 照旧跳过：要上游仓库，exit 77） |
| `core_boundary.py names` / `links --core-only` | 0 FAIL / 0 FAIL | 0 FAIL / 0 FAIL |
| pytest（README 那组 + `nav_command`） | **1539 过** | 只改了 CMake 的测试登记，沿用 |
| `apps/common` | **100 过** | 沿用 |
| selftest | **25/25**（`tracer_timeout_5s` 由参考驱动顶替，抓到 `C4.timeout_zero`） | 沿用 |
| `ref_ackermann` L2（`sim_box_3p2x4p6`，重编的 Studio 桥） | **rc=0、67 PASS、0 FAIL/SKIP**，A–D 4.5 / 14.6 / 18.5 / 24.0 s | 沿用 |

ctest 少了 74 项（全量 531）：驱动、底盘自己的测试和 `super_lio_app_paths`。

### 干净构建暴露的依赖，已修

1. **ctest `super_lio_app_paths`**：检查 `apps/super_lio.yml`（Livox 的建图/里程计应用）的节点路径能解析，其中一个是 Livox 驱动的二进制。核心构建里本来就没有它。改成只在 `BUILD_DRIVER` 时登记（`529815c`），全量构建照旧有这一项。
2. **selftest `tracer_timeout_5s`** 用真的 `tracer_dora_node`（底盘目标，链接 AgileX `ugv_sdk`），没构建时整个 selftest 会以环境错误退出。改成：构建了就用真驱动（全量构建不变）；没构建（`BUILD_CHASSIS=OFF`）时参考驱动 `minimal_tracer_driver.py` 以同样的 `cmd_timeout_s` 5.0 顶替，报告的 `meta` 和证据里写 `stand_in`，并像别的用例一样核对驱动日志（`5388e00`）。R5 移走 Tracer 以后这就是唯一的路径。
3. L2（`ref_ackermann`）只用核心目标（`sim2d`、`goal_resume`、A* / Hybrid-A*、`pure_pursuit`、`cmd_gate`）和 Python 节点，不需要任何驱动 / 底盘 C++ 目标，没有要改的。pytest 用到的 `tracer_dora_node/double`、`hunter_dora` 是 Python，不需要 SDK。

### 边界检查（G3）

`tools/conformance/core_boundary.py`（`tests/test_core_boundary.py`，9 项）。核心目标 = 顶层 `CMakeLists.txt` 里 `modules/drivers/`、`modules/chassis/` 以外的字面 `add_subdirectory`（19 个目录，正好是 `BUILD_DRIVER=OFF BUILD_CHASSIS=OFF` 构建的东西）。

- **`links`**：每个核心目标查 `link.txt`（静态库 ldd 看不到）、`compiler_depend.make`（实际包含的每个头文件）、`flags.make` 的 `-I`、链出来的可执行文件和共享库的 `ldd`（`readelf -d` 区分直接依赖）。
  - 干净构建 54 个核心目标、正常全量构建 54 个核心目标：**0 FAIL**。
  - 通用库带进来的共享库（7 个链 PCL io 的目标）：`libOpenNI`、`libOpenNI2`、`libusb-1.0`、系统 `libpcap.so.0.8`——都是 Ubuntu 的 `libpcl-io` 的依赖，不是二进制自己的 NEEDED，列出不算 FAIL。
  - 正常全量构建里，核心目标的 `-I` / rpath 有 `deps/install/include`、`deps/install/lib`，里面**放着** Livox / pcap / serial 的文件（混合前缀），但没有一个核心目标包含或链接它们（"reachable"，只列出）；干净前缀里 0 处。
  - 对照（正向）：把检查对准 `livox_driver`、`rslidar_sdk`、`tracer_dora_node` 的目标，Livox-SDK2、rs_driver、ugv_sdk、libpcap 都被报出来。
- **`names`**：核心目标的 C++ / CMake 源码 357 个文件（模块里拷来的 `third_party/` 等不扫）。
  - 车型名（tracer、hunter、agilex、ranger、mickrobot、go2、unitree、ugv_sdk）在非测试源码里：**原来 13 处（全是注释），全部改掉**，现在 0。lightning-lm 的 `ParseLivoxPointCloud` 改名 `ParseXyziPointCloud`（它解析的是 XYZI 格式）。都只动注释和一个内部函数名，行为不变。
  - 传感器名在代码里 33 处，全部在 `ALLOWED` 里写了理由：`MID360` 是传感器格式约定 1.0 的格式名（hdl 的 `scan_matching.input_format`、super_lio 的 `lio.dora.point_format`，以及跟着格式名的解析函数 / 点结构）；Super-LIO `core/` 和 lightning-lm `params` 的上游传感器枚举；super_lio 的"没有 ROS"检查里的 `livox_ros_driver2`。
  - 传感器名在注释里 50 处：允许，列出。
  - 测试源码 195 处（车型名 139：`pure_pursuit` 43、`cmd_gate` 29、A* 23、Hybrid-A* 20、`nav_costmap` 14、hdl 4、super_lio 4、`loc_refine` 1、`sim2d` 1——基本是 Tracer 的参数做测试数据和 golden）：列出，不算 FAIL，留给 R5。

### 回归（正常检出 `src/DORA_NAV`，全量构建，`529815c`）

日志 `logs/r6_main_*.log`，汇总 `logs/r6_main_summary.log`。

- 增量构建 0 错误；ctest **531/531**（数目和以前一样，`super_lio_app_paths` 仍在）；`core_boundary.py names` / `links build` 0 FAIL；pytest（README 那组 + `nav_command`）**1539 过**（原 1529 + 新增 10：边界检查 9、selftest 顶替 1）；`apps/common` **100 过**。
- selftest **25/25**，`tracer_timeout_5s` 用的是构建好的真 `tracer_dora_node`（报告里没有 `stand_in`）。
- Tracer L2：第一次 `C2.state_rate` 0.312 s（已知偶发，限 0.3 s），重跑一次 rc=0、**65 PASS**（最大间隔 0.221 s）；Hunter L2 rc=0、**67 PASS**（A–D 4.4 / 21.2 / 32.1 / 32.1 s）；`ref_ackermann` L2 rc=0、**67 PASS**（A–D 4.4 / 14.6 / 24.4 / 30.4 s）。
- 生成结果：`tracer_mini`、`go2_mid360`、`ref_ackermann`、`hunter_se` × 三块场地（`area_3p2x4p6_20261127`、`garage_20261121`、`sim_box_3p2x4p6`）的 `--configs-only` 和完整生成（含 render id），在同一路径的检出上 `90c80de` 和 `5388e00` **逐字节相同**（`work/r6/render_before|after`；`529815c` 只改 CMake 测试登记和文档，不影响生成）。

### 已知项（留给 R5 或以后）

- 测试源码里的车型名（上面 139 处）：随 Tracer 的 golden 一起在 R5 处理（换成参考车的测试数据，或者跟着包走）。
- 格式名 `MID360`：公开接口，改名要走传感器格式约定的大版本；可以先加中性别名。
- selftest 的用例名 `tracer_timeout_5s` 和 `ROBOT = "tracer_mini"`：L1 自检的差速参考套件还是 Tracer 的档案和替身（Python）。R5 移走 Tracer 时要换成一个差速参考车（像 `ref_ackermann` 那样）。
- 核心的 Python 工具（`tools/`、`apps/common/`）不在 G3 "核心构建目标"的范围里，这次没扫；`tools/profile` 和 conformance 还认识树内车型，R5 后再收。
- 正常全量构建用的是混合前缀 `deps/install`（Livox 和通用库在一起）。核心目标没用它们，但要彻底分开，可以把 Livox-SDK2 装到单独的前缀，只给 `livox_driver`。
- `modules/drivers/`（传感器驱动）是否拆成单独仓库：总纲 R6 的待定项，没动。
