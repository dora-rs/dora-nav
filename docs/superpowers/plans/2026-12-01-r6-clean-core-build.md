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

（做完再填。）
