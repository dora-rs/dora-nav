# 接入一台新车（集成指南）

目标：像 ROS 2 Nav2 那样，一套导航核心给不同的车用。**接入一台新车时核心不改**，只加这台车自己的东西：

| 这台车自己的 | 位置 |
|---|---|
| 机器人档案（物理量、底盘、传感器、调参）和一致性套件 | `robots/<车>/robot.yaml`、`robots/<车>/kit.yaml` |
| 底盘驱动（复用已有的就不用写） | `robots/_drivers/<驱动>.yaml`、`modules/chassis/<驱动>_dora/`（节点、替身、测试） |
| 场地（地图、起点、测试目标） | `sites/<场地>/site.yaml` |

然后过同一套检查：L0 静态、L1 底盘约定（用替身）、L2 仿真、L4 实车。两个实际接入的例子：Tracer Mini（差速、Livox Mid-360、C++ 驱动 `tracer_agilex`、Orin）和 Hunter SE（阿克曼、RoboSense Helios-16P + WitMotion IMU、Python 驱动 `hunter_v2`、Xavier）。

相关文档：底盘约定 `docs/CHASSIS_CONTRACT.md`（驱动要做到什么，末尾有逐条对照表），档案字段 `docs/ROBOT_PROFILE.md`，逐步做法和审查清单 `docs/ROBOT_KIT.md`，检查工具 `tools/conformance/README.md`。

## 1. 名字和它们的对应关系

| 名字 | 从哪来 | Tracer / Hunter | 用在哪 |
|---|---|---|---|
| `robot` | 目录名 `robots/<robot>/` | `tracer_mini` / `hunter_se` | 所有命令的 `--robot` |
| `robot_id` | 档案 `robot_id` | `tracer` / `hunter` | Studio 的 `dviz/<robot_id>/...`；L4 和 `nav_logger` 的日志目录 `~/nvme/<robot_id>_nav/dora_logs` |
| `apps_dir` | 档案，默认等于 `robot_id` | `tracer` / `hunter` | 生成的数据流、`gen/` 配置、`bringup.env` 都在 `apps/<apps_dir>/` |
| `dataflow_name` | 档案，默认 `<robot_id>-nav` | `tracer-nav` / `hunter-nav` | `dora start ... --name`、停止、开机单元 |
| 一致性检查的数据流 | 固定格式 | `conf-<robot>-chassis`（L1）、`conf-<robot>-sim`（L2） | 检查结束会停掉；残留时检查拒绝运行 |
| 工作目录 | `--work`，默认 `$TMPDIR/conformance/<robot>` | | `report.json` 和全部原始日志；不许放在 `apps/` 里 |

一台机器上同时只跑一个导航数据流。

## 2. 依赖

Dora 1.2.0 的核心构建与仿真已在 Ubuntu 22.04 x86_64 上验证。此前测试过的硬件环境包括 Orin（Ubuntu 20.04，原生）和 Xavier（Ubuntu 22.04 容器，没有 ROS）。

- **dora 1.2.0**：命令行和 Python 包 `dora-rs`（同一个 venv，`dora up` 的守护进程用它跑 Python 节点），以及 C 节点 API（`libdora_node_api_c.a` + `node_api.h`，C++ 节点要链接）。三者版本要一致，安装步骤见 `docs/INSTALL_*.md`。
- 系统库：PCL、Eigen、yaml-cpp、nlohmann-json、Boost、OpenCV、Ceres、TBB、spdlog、fmt、gflags/glog、googletest（Ubuntu 22.04 用 apt 装）。
- 第三方库（装进一个前缀目录，构建时给 `CMAKE_PREFIX_PATH`）：仓库 `third_party/` 里的 Livox-SDK2、ndt_omp、serial，以及 libpcap 1.10.5、g2o（20241228_git）、Rerun C++ SDK 0.31.2、small_gicp、kiss_matcher。
- Python 3.11 venv：`dora-rs`、`numpy`、`pyarrow`、`pyyaml`、`pytest`。
- L1：虚拟 CAN `vcan0`（`sudo modprobe vcan; sudo ip link add dev vcan0 type vcan; sudo ip link set up vcan0`，重启后要重建）。
- L2：Studio 的 nav-bridge 构建（dorobot-studio 仓库 `runtime/nav-bridge`，连同 `examples/` 下的 `dviz_probe`、`dviz_cmd`），设 `STUDIO_BRIDGE_DIR=<它的 release 目录>`；TCP 7452 和 UDP 19997 要空闲。
- 实车：车的接口（比如 CAN 适配器）、雷达网口、IMU 串口。
- 远程导航接口（可选，档案 `nav_api.zenoh`）：dora 守护进程的 Python 要有 eclipse-zenoh 1.10.2。不能往 venv 里装时，可以用 `uv pip install --target <目录>`，再把它加进 `PYTHONPATH`（Xavier 就是这样做的）。L2 的 N2 也要它。

## 3. 构建和自测

在仓库根目录：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDORA_ROOT=<dora C API 目录> -DCMAKE_PREFIX_PATH=<第三方库前缀>
cmake --build build -j<N>
(cd build && ctest -j<N>)
python3 -m pytest -q tools/conformance/tests tools/profile/tests tools/map/tests
```

`DORA_ROOT` 不给时用 `third_party/dora`（里面放 `lib/libdora_node_api_c.a` 和 `include/node_api.h`）。底盘驱动不用登记：顶层 `CMakeLists.txt` 会构建每个带 `CMakeLists.txt` 的 `modules/chassis/<目录>/`（`CHASSIS_EXCLUDE` 可以排除）。Python 驱动没有构建步骤。

**只构建核心（不装任何厂商 SDK）：** 加 `-DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF`，第三方库前缀里只要通用库（PCL、Eigen、nlohmann-json、yaml-cpp、TBB、glog、g2o、small_gicp、ndt_omp、robin / kiss_matcher / pmc、xenium、rerun SDK）和 dora C API，不要 Livox-SDK2、libpcap、libserial。ctest、pytest、selftest（`tracer_timeout_5s` 由参考驱动顶替）和参考车 `ref_ackermann` 的 L2 都照样过（R6，`docs/superpowers/plans/2026-12-01-r6-clean-core-build.md`）。核心的边界检查：`python3 tools/conformance/core_boundary.py names` 和 `core_boundary.py links build [--core-only]`。

一致性工具从运行它的检出里取一切：Python 节点、档案、渲染器，以及 `build/` 里的二进制。二进制在别的检出里时才设 `DORA_NAV=<那个检出>`。

## 4. 两条入口：复用驱动，或者新写驱动

先看车的底盘：**它说的协议和某个已有驱动一样吗**（比如再来一台 Hunter SE，或者同一厂商同一协议的车）？

### 4a 复用已有驱动

```bash
python3 tools/conformance/new_kit.py <车> --driver hunter_v2 --lidar rslidar_helios16p --imu wit_hwt9073
```

只写 `robots/<车>/robot.yaml` 和 `kit.yaml`。运动学类型从驱动推出来：驱动的配置读轴距、转角就是阿克曼，读最大角速度就是差速；和 `--kinematics` 对不上会拒绝。`chassis.params` 按驱动的 `required_params` 列出要填的键（比如 `{port: TODO}`）。已有的底盘驱动：`tracer_agilex`（差速，CAN）、`hunter_v2`（阿克曼，CAN，AgileX 协议 V2）、`go2_twist`（腿式，DDS）。`ref_ackermann` 是测试用的参考车，协议是编的，不能上真车。

### 4b 新写驱动

```bash
python3 tools/conformance/new_kit.py <车> --new-driver <驱动> --kinematics ackermann --lidar rslidar_helios16p --imu wit_hwt9073
```

另外写出驱动描述 `robots/_drivers/<驱动>.yaml`（`implemented: false`）、`modules/chassis/<驱动>_dora/README.md`（驱动必须做到的事）和替身骨架 `double/fake_<驱动>.py`。然后：

1. 照 `docs/CHASSIS_CONTRACT.md` 写节点，末尾的对照表逐条核对。Python 节点放在模块目录里就行；C++ 节点在模块目录放自己的 `CMakeLists.txt`，会被自动发现。底盘报得出控制模式时，`state` 里带可选的 `rc`（布尔，遥控器接管中；按自己的码表填，比如 Tracer `control_mode` 3、Hunter 2 或 3，还不知道时不带）：Studio 按它显示 "RC"，L1 的 `C2.rc_flag`、`C7.rc_override` 会查它。
2. 写替身：替身模拟的是硬件，不是驱动（`docs/ROBOT_KIT.md` 第 3c 节）。
3. 驱动描述补上 `config:`，填 `node.path`，改成 `implemented: true`。

### 怎么选运动学和传感器

| 选项 | 可选值 | 说明 |
|---|---|---|
| `--kinematics` | `differential`（默认）、`ackermann` | 差速车的规划器是栅格 A*；阿克曼车是会倒车的 Hybrid-A*，档案写轴距、**中心**转角和倒车速度 |
| `--lidar` | `livox_mid360`（默认，自带 IMU，点云格式 MID360）、`rslidar_helios16p`（没有 IMU，XYZITRR） | 档案的 `network` 字段按驱动要读的生成 |
| `--imu` | `wit_hwt9073` | 雷达没有 IMU 时必须给；雷达有 IMU 时给了就代替雷达的 |

新型号的雷达或 IMU 要先加传感器驱动（`robots/_drivers/<名字>.yaml`，`kind: lidar` / `imu`）。别的传感器（比如 2D 雷达）写新格式的描述（顶层 `module:`、`role: sensor`、`kind:`，`docs/NAV_MODULES.md`），档案的 `sensors.<名字>` 用 `{driver, mount, params}` 选它，再用 `pipeline` 选用它的模块。雷达驱动描述必须写 `point_format`（`MID360`、`XYZITRR`、`XYZI` 之一，和雷达节点真实输出的格式一致），生成器把它传给 hdl 和 super_lio。里程计 super_lio 要靠每个点的时间去畸变，只能用 `MID360` 和 `XYZITRR`；声明 `XYZI` 的雷达在档案检查（`static.profile` / `render.py`）时就报错，这种雷达要让节点输出 `MID360` 或 `XYZITRR`。

### 按车定的可选项

不写就是默认值，生成结果和不写时一样（Tracer 一项都没写）。字段的范围和细节见 `docs/ROBOT_PROFILE.md`。

| 档案字段 | 默认 | 什么时候要写 |
|---|---|---|
| `obstacles.angle_min` / `angle_max` | ±π | 雷达视场不满 360°，或车体挡住一部分（rad，进 `cloud_to_scan.json`） |
| `base.stop_zone_margin` / `base.plan_clearance` | 0.10 / 0.05 m | 车更快、更大，要更大的停车区（控制器）或离障碍更远的路径（Hybrid-A*） |
| `kinematics.max_reverse`（差速车） | 0 | 差速车也要倒车时（只进安全门的 `min_vx`；规划器和控制器照旧不规划倒车）。阿克曼车本来就必填 |
| `nav_api.operator_port` / `nav_api.app_port` | 9998 / 9999 | 端口被占用，或一台机器上跑两套；同一个值进数据流和 Studio 桥的 `bridge.json`，命令行工具要带 `--port` |

安全门 `cmd_gate` 的 `max_vy` 默认 0（横向速度恒为 0），档案还不能设：没有全向的运动学类型。

## 5. 场地

`sites/<场地>/site.yaml`：地图（`map.pcd` 点云、`map.grid_yaml` 栅格）、冷启动位姿 `start_pose`、L2 用的 `test_goals`。地图路径写绝对路径，或者相对场地目录的路径。`map` 是资源表：除了 `pcd` 和 `grid_yaml`，模块描述用 `bundles` 声明的资源类型也写在这里，值是版本化地图包的 `<地图目录>/current`（`docs/ROBOT_PROFILE.md`"场地档案"）；选中的模块不需要的资源可以不写。没有地图、也没有 ROS 时，用档案的建图数据流建图（`docs/ROBOT_PROFILE.md`"做一个新场地（不用 ROS）"，工具在 `tools/map/`）。`test_goals` 怎么选见 `docs/ROBOT_KIT.md` 第 5 步（阿克曼车要能用倒车掉头）。

## 6. 检查：L0 → L1 → L2

```bash
python3 tools/conformance/run.py check --robot <车> --site <场地> --level 0 --work <工作目录>   # 档案、渲染、驱动描述、替身
python3 tools/conformance/run.py check --robot <车> --site <场地> --level 1 --work <工作目录>   # + 底盘约定：要 vcan0 和 dora up
python3 tools/conformance/run.py check --robot <车> --site <场地> --level 2 --work <工作目录>   # + 仿真：要 STUDIO_BRIDGE_DIR
```

- 退出码：0 达到要求的等级，1 有 FAIL，2 是环境或工具问题（不是判定）。
- 报告 `<工作目录>/report.json`：`meta.robot`、`meta.site`、`meta.provenance.git_head`（源码版本，`dirty` 列出没提交的文件），每条结果有检查编号（`C1.boot_disarmed` 这类）和证据。驱动名和约定版本在 L0 `static.chassis_contract` 的证据里。
- 原始日志：L1 在 `<工作目录>/l1/`（替身、探针、每个节点的日志），L2 在 `<工作目录>/out/`。
- 每条检查证明什么：`docs/ROBOT_KIT.md` 第 6 步"期望的结果"。

## 7. 上车

```bash
python3 tools/profile/render.py --robot <车> --site <场地>      # 写 apps/<apps_dir>/<dataflow_name>.gen.yml、gen/、bringup.env
cd apps/<apps_dir> && dora start <dataflow_name>.gen.yml --name <dataflow_name> --detach
```

启动后底盘只听、不动，直到显式 `arm`。实车检查 L4 每一步都要现场的人同意，第一步只读：

```bash
python3 tools/conformance/run.py live preflight --robot <车> --work <工作目录>   # 只读：定位可信、底盘未武装无故障
python3 tools/conformance/run.py live arm --robot <车> --work <工作目录>
python3 tools/conformance/run.py live goal --robot <车> --x X --y Y --yaw-deg A --work <工作目录>
python3 tools/conformance/run.py live disarm --robot <车> --work <工作目录>
```

`live` 读这台车的 `nav_logger` 日志（`~/nvme/<robot_id>_nav/dora_logs`，或 `$NAV_LOG_DIR`）。开机自启用 `apps/common/`（`ROBOT`、`SITE`、`NAV_APPS_DIR`，见 `apps/common/README.md`）；车型包从工作区启动再加 `NAV_WORKSPACE`、`NAV_PACKAGE`（第 9 节）。

## 8. 能直接照着跑的例子

**`ref_ackermann`（不需要任何硬件，地图在仓库里）：**

```bash
python3 tools/conformance/run.py check --robot ref_ackermann --site sim_box_3p2x4p6 --level 2 --work /tmp/conf_ref
```

它是一致性工具的阿克曼参考车：驱动 `tools/conformance/selftest/minimal_ackermann_driver.py`，替身 `fake_ackermann_base.py`，在 `vcan0` 上跑 L1，在自编的 3.2 × 4.6 m 方盒子里跑 L2。结果应该是 `level: L2`，全部 PASS。

**真车：**

| | Hunter SE | Tracer Mini |
|---|---|---|
| 运动学、规划器 | 阿克曼，会倒车的 Hybrid-A* | 差速，栅格 A* |
| 传感器 | RoboSense Helios-16P（`rslidar_helios16p`，XYZITRR，没有 IMU）+ WitMotion HWT9073-485（`wit_hwt9073`，RS-485 230400） | Livox Mid-360（`livox_mid360`，自带 IMU） |
| 主机 | AGX Xavier（Ubuntu 22.04 容器，没有 ROS） | AGX Orin（原生） |
| 档案 | `robots/hunter_se/` | `robots/tracer_mini/` |
| 驱动 | `robots/_drivers/hunter_v2.yaml`、`modules/chassis/hunter_dora/`（Python） | `robots/_drivers/tracer_agilex.yaml`、`modules/chassis/tracer_dora_node/`（C++） |
| 场地 | `sites/area_3p2x4p6_20261127`（地图在车上那台机器） | `sites/garage_20261121`（同上） |
| L1 / L2 | `run.py check --robot hunter_se --site <场地> --level 2` | `run.py check --robot tracer_mini --site <场地> --level 2` |
| 实车 | L4 的 A′、B、C 到过，掉头 D 还没到 | L4 通过（`kit.yaml` 的 `claims: 4`） |
| 仓库外的版本 | 机器人包 `hunter-se-dora-node`（原名 `agilex-hunter-dora-node`，第 9 节） | — |

## 9. 在仓库外接入：机器人包

前面几节都把这台车的文件放进 Dora Nav 的源码树。也可以完全放在仓库外：做一个**机器人包**，Dora Nav 固定在某个版本、只读，所有生成物和报告写进你自己的**工作区**（计划 `docs/superpowers/plans/2026-11-29-robot-package-plan.md`）。

包的布局和 Dora Nav 同构，根目录有清单 `dora_nav_package.yaml`：

```
<包>/
  dora_nav_package.yaml           # 清单：包名、需要的接口版本（requires）、验收记录（verified）、提供什么（provides）
  robots/<车>/robot.yaml, kit.yaml
  robots/_drivers/<驱动>.yaml     # 底盘、雷达、IMU 的驱动描述；新格式的传感器描述也放这里
  modules/_catalog/<模块>.yaml    # 模块描述（定位、建图、路径来源……），可选
  types/types.yaml                # 包自己的端口类型，可选；名字要带包的前缀
  sites/<场地>/site.yaml
  <python 包>/                    # 厂商 SDK 封装（client）、底盘适配器节点、替身
  nodes/                          # dora 和一致性工具启动用的入口脚本
  # 或者 C++ 适配器：CMakeLists.txt、src/、tests/、double/、config/、third_party/dora_nav/（下面"C++ 车型包"）
```

### 清单 `dora_nav_package.yaml`

**接口版本：`package_manifest` 1.1**（`contracts/versions.yaml`；规则见 `contracts/README.md`）。1.1 比 1.0 多了可选的 `depends` 和 `provides.modules`（导航模块）；用到它们的清单写 `manifest_version: "1.1"`，没用到的写 `1` 就行（1.0 的 Dora Nav 也能读）。例子（Hunter 包）：

```yaml
manifest_version: 1                 # 清单格式（package_manifest 的大版本；"1.0" 也行）
package: hunter-se-dora-node
requires:                           # 兼容范围：Dora Nav 在读包里任何档案之前检查
  robot_profile: ">=1.0,<2"
  driver_description: ">=1.0,<2"
  chassis_contract: ">=1.1,<2"      # 用了可选的 rc（约定 1.1）
  sensor_formats: [XYZITRR]         # 用到的传感器格式（contracts/sensor_formats.md），Dora Nav 必须有
verified:                           # 验收记录：可复现，不参与兼容判断
  - core: {repo: https://github.com/dora-rs/dora-nav, commit: 1df5cae50b7a96ff1eff299d63ac835d3f7bc96d}
    package_commit: 404b86a…
    date: 2026-11-30
    levels: "L0-L2 (sim), L4 real car partial"
    report: <路径或说明>
provides:
  robots: [agilex_hunter_se]
  drivers: [agilex_hunter_v2]
  sites: [agilex_hunter_lab_20261127]
```

| 键 | 必填 | 说明 |
|---|---|---|
| `manifest_version` | 是 | 清单格式。大版本要和 Dora Nav 的 `package_manifest` 相同，小版本不能比它新。用了 `depends` 或 `provides.modules` 就要写 `"1.1"`（写 1.0 却用了它们会被拒绝） |
| `package` | 是 | 包名（仓库名） |
| `requires` | 是 | 每个用到的接口的范围：`robot_profile`、`driver_description`、`chassis_contract`、`nav_api`、`bridge_json`、`module_description`、`port_types` 写 `">=a.b,<c"` 这样的范围（逗号分隔，`>=`、`>`、`<=`、`<`、`==`；不写上限会警告）；`sensor_formats` 写格式名列表。至少写包里实际有的东西：档案（`robot_profile`）、驱动描述（`driver_description`）、底盘驱动（`chassis_contract`）、雷达的点云格式（`sensor_formats`） |
| `verified` | 否 | 验收过的组合：`core: {repo, branch?, commit}`、`package_commit`、`date`、`levels`、`report`。只是记录 |
| `provides` | 否 | 包里的 `robots`、`drivers`、`sites`，以及（1.1）`modules` |
| `depends` | 否 | （1.1）依赖的包：`[{package: <名>, commit: <sha>}]`，见下面"几个包一起用" |

**检查：** `render.py`、`run.py check`、`run.py live` 带 `--package` 时，第一步读清单、按 `contracts/versions.yaml` 比版本，然后才读包里的档案、场地和驱动描述。不合就退出（`render.py` 退出码 2，`run.py` 2），报错写明两边的版本，例如：

```
render.py: <包>/dora_nav_package.yaml: hunter-se-dora-node requires robot_profile >=1.1,<2; this Dora Nav provides robot_profile 1.0 (contracts/versions.yaml). Use a newer Dora Nav or an older package.
```

**老格式**（没有 `manifest_version`：顶层 `dora_nav: {repo, branch, commit}`、`chassis_contract_version`）照读：`dora_nav` 当作一条验收记录，`chassis_contract_version: N` 当作 `chassis_contract: ">=N.0,<N+1"`，另给警告"没声明兼容范围"。R1 以前的 Dora Nav（比如 `aefa432`、`fd24411`）不看清单里的版本：新格式的包拿给它们，碰到新字段仍然只报 `unknown field`，所以包的 README 写明"需要 R1 之后的 Dora Nav"。

一致性报告记两边的版本：`meta.provenance.interfaces`（Dora Nav 的接口版本）、`meta.package_provenance.requires`（包要的范围）和 `manifest_version`。

规则：
- **查找**：档案、场地、驱动描述、模块描述先在包里找，再在 Dora Nav 里找，所以 Dora Nav 自带的雷达、IMU 驱动和模块可以直接复用。包里和 Dora Nav 有同名的，直接报错，包不能覆盖 Dora Nav 的东西。
- **路径**：包里驱动描述的相对路径（`node.path`、`config.default`、`double.program`）都相对包根。`node.path` 写一个不带 `/` 的名字时，按 PATH 查找，比如 pip 装出来的入口。
- **输出**：渲染写到 `<工作区>/apps/<apps_dir>/`，数据流里的节点路径都是绝对路径；检查默认写到 `<工作区>/conformance/<车>/`。报告除了 Dora Nav 的版本，也记下包的路径和它自己的 git 版本（`meta.package_provenance`）。

包可以提供模块和类型：
- **模块**：`modules/_catalog/<模块>.yaml`，格式见 `docs/NAV_MODULES.md`；在 `dora_nav_package.yaml` 里写 `provides: {modules: [<模块>, …]}`。列了的模块没有这个文件，报错；目录里有文件却没列，警告。档案用 `pipeline: {<角色>: <模块>}` 选它（`docs/ROBOT_PROFILE.md`）。包里的模块不能写 `fixed: true`，也不能是骨干角色；模块描述里的相对路径（`nodes[].path`、`config.default`）相对包根。模块要的地图包资源类型，写在描述的 `bundles` 里，场地的 `map` 用它。
- **类型**：`types/types.yaml`，每个名字要以 `<包名>.` 开头（包名里的 `-` 换成 `_`）。Dora Nav 核心的契约只引用核心的类型；包的类型不能和核心、别的包的同名。

几个包一起用：`--package` 可以写多次（`render.py`、`run.py`），按给出的顺序查找，最后才查 Dora Nav；所有包和 Dora Nav 之间都不许重名（报错会列出全部命中的位置）。每个节点的路径相对于提供它的那个包。`dora_nav_package.yaml` 可以写 `depends: [{package: <名>, commit: <sha>}]`：依赖的包没用 `--package` 给出就报错（说明要加哪个包），提交号和给出的那个包的 git 版本不同、或者那个包不是 git 工作区，只是警告（不会自动下载）。包自己的类型名要以 `<包名>.` 开头（如 `my_pkg.esdf/v1`）。报告里的 `meta.packages_provenance` 是列表，每个包一项（`package`、`path`、`git_head`、`dirty`：未提交的路径），只有一个包时也是列表；`meta.package_provenance` 照 R1 只记第一个包（清单的版本和 `requires`），`meta.package_warnings` 是所有清单的警告。

命令（在 Dora Nav 检出里运行）：

```bash
python3 tools/profile/render.py --robot <车> --site <场地> --package <包> --workspace <工作区>
python3 tools/conformance/run.py check --robot <车> --site <场地> --level 2 --package <包> --workspace <工作区>
cd <工作区>/apps/<apps_dir> && dora start <dataflow_name>.gen.yml --name <dataflow_name> --detach
python3 tools/conformance/run.py live preflight --robot <车> --package <包> --workspace <工作区>
python3 tools/conformance/run.py scenario <场景文件> --robot <车> --site <场地> --package <包> --workspace <工作区>
```

例子：`hunter-se-dora-node`（Hunter SE，原名 `agilex-hunter-dora-node`），按 `agibot-d1-dora-node` 的结构组织：
- `agilex_hunter_node/client/`：CAN V2 编解码、SocketCAN 收发、转向几何；
- `chassis_node.py`：底盘适配器；
- `double/`：替身；
- 档案、驱动描述 `agilex_hunter_v2`、场地。

### 新建一个包：`new_kit.py --package`

```bash
python3 tools/conformance/new_kit.py <车> --package <包目录> [--lang python|cpp] [--kinematics differential|ackermann] \
    [--lidar <雷达驱动>] [--imu <IMU 驱动>] [--new-driver <驱动名> | --driver <已有驱动>] [--site <场地>] [--package-name <名>]
```

- 目录不存在或为空：写一个完整的包（模板在 `tools/conformance/templates/package/`）：
  - 清单 1.0：`requires` 按这个 Dora Nav 的 `contracts/versions.yaml` 填（`">=X.Y,<X+1"`，`sensor_formats` 取所选雷达的点云格式和 `IMU_JSON`），`verified: []`，`provides`；
  - `robots/<车>/robot.yaml`、`kit.yaml`（和树内的 `new_kit.py` 一样，物理量都是 `TODO`）；
  - `robots/_drivers/<驱动>.yaml`：路径相对包根，`implemented: false`，`double.bind` 是 `TODO`；
  - `sites/<场地>/site.yaml`（`TODO`）；
  - 底盘适配器分三块：**约定逻辑**（撤防启动、武装条件、急停、命令超时、上游断开、停止序列、`state` 节奏，模板里已经写完）、**硬件链路**（厂商协议，`TODO`）、**dora 节点外壳**（写完）；
  - 替身（stdin/stdout 协议写完，硬件模型 `TODO`）、测试、README、`.gitignore`。
- `--lang python`（默认）：`<py 包>/core.py`、`link.py`、`chassis_node.py`、`double/`、`config/`、`nodes/chassis.py`、`nodes/fake_base.py`、`pyproject.toml`、`tests/`。
- `--lang cpp`：见下一节。
- 目录已经是包（有清单）：只加这台车（和场地），底盘驱动要用 `--driver` 指已有的（包里的或 Dora Nav 的）；一个包只脚手架一个适配器。之后自己把新车写进清单的 `provides`。
- 什么都不覆盖：有任何目标已存在就一个都不写，退出码 2。Dora Nav 树不会被写。
- 填完 `TODO`、写完链路和替身、`implemented: true` 以后，按上面的命令生成、跑 L0 → L1 → L2。

### C++ 车型包

`new_kit.py <车> --package <包> --lang cpp` 写出的包有自己的 `CMakeLists.txt`，在 Dora Nav 树外构建：

```bash
cmake -S <包> -B <包>/build -DDORA_ROOT=<dora C 节点 API 1.2.0> && cmake --build <包>/build -j4 && (cd <包>/build && ctest)
```

- 节点是 `build/<驱动>_node`（驱动描述的 `node.path`，相对包根）。`src/<驱动>_core.{h,cpp}` 是约定逻辑（不碰硬件、单元测试），`src/<驱动>_link.cpp` 是硬件链路（`TODO`），`src/<驱动>_node.cpp` 是 dora 外壳；`tests/test_<驱动>_core.cpp` 不依赖 gtest。
- **C++ 适配器需要核心的什么：** 构建时什么都不需要核心的内部文件。只要 dora C 节点 API（第三方，`DORA_ROOT`）、nlohmann-json、C++17，以及底盘约定的**帮助头文件** `contracts/cpp/include/dora_nav/chassis_contract.hpp`（只有头文件：`cmd_vel` / `arm` / `estop` 的解析，坏的急停消息当急停；阿克曼和差速的换算、限幅；`state` 的必填字段和节奏；约定版本号）。`new_kit` 把它拷进包（`third_party/dora_nav/`，头部写明来源），所以包不需要 Dora Nav 源码就能构建；`-DDORA_NAV_ROOT=<Dora Nav 检出>` 改用那份（拿到新版本）。头文件只是帮助代码，兼容靠清单的 `requires.chassis_contract`，检查靠 L1。
- 例子：R2 的演示包 `demo-cpp-dora-node`（Xavier 上 `/home/demo/dora_nav_x/work/r2/demo-cpp-dora-node`，本地 git）：用上面的命令生成，链路填成自编的 `ref_ackermann` 测试协议（只认 vcan），替身是 `fake_ackermann_base.py` 的拷贝。树外构建，L0–L2 67 项全过（`plans/2026-11-30-r2-package-tooling.md`）。

### 从工作区开机自启和停止

`apps/common/` 的开机脚本（`apps/common/README.md`）认两个可选变量：

| 变量 | 意思 |
|---|---|
| `NAV_WORKSPACE` | 工作区（绝对路径）。`autostart.sh` 用 `render.py --workspace` 生成到 `<工作区>/apps/<apps_dir>/`，从那里启动；`autostop.sh` 读那里的 `.started_name` |
| `NAV_PACKAGE` | 车型包（绝对路径，要和 `NAV_WORKSPACE` 一起给）：`render.py --package`，清单先比版本，不合就不启动。几个包用 `:` 隔开（同 `PATH`），按顺序各成一个 `--package`；空项、相对路径、没有清单的目录、同一个包写两次都不启动（退出码 2） |

```bash
ROBOT=<车> SITE=<场地> NAV_APPS_DIR=<apps_dir> NAV_WORKSPACE=<工作区> NAV_PACKAGE=<包> bash apps/common/autostart.sh
NAV_APPS_DIR=<apps_dir> NAV_WORKSPACE=<工作区> bash apps/common/autostop.sh
bash apps/common/install_autostart.sh <apps_dir> --workspace <工作区> --package <包> [--package <包>]... [--enable]   # systemd 用户单元
```

- 几个包的例子：2D 的 Tracer（`agilex_tracer_mini_2d`）要车型包、2D 雷达包、定位模块包三个：`NAV_PACKAGE=<车型包>:<雷达包>:<定位包>`；`install_autostart.sh` 写 `--package` 三次，单元里是同一行 `Environment=NAV_PACKAGE=<车型包>:<雷达包>:<定位包>`。
- 两个变量都不给时和以前完全一样（Tracer 的 `apps/tracer/` 包装、Orin 上已装的单元不受影响；不带 `--workspace` 装出来的单元和以前逐字节相同）。
- **回滚到树内入口：** 先 `systemctl --user stop dora-nav`（单元按工作区停），再不带 `--workspace` 重装单元（`install_autostart.sh <apps_dir>`），确认 `~/.config/dora-nav/env` 里没有 `NAV_WORKSPACE` / `NAV_PACKAGE`（那里的值优先于单元里的），再 `systemctl --user start dora-nav`。树内要有这台车的档案（`robots/<车>`）。数据流名来自档案，两边一样，所以顺序弄错时树内的 `autostop.sh` 停的也是同一个名字。

## 10. 上层应用：导航接口

上层应用（Octos 的导航 Skill、巡检、命令行）通过**导航接口 v1**（`docs/NAV_API.md`）使用 Dora Nav：
- **命令**：发目标（带 id）、取消、急停、撤防、查状态；
- **状态**：目标的生命周期（`ACTIVE / SUCCEEDED / ABORTED / CANCELED` + reason）、位姿、定位、安全门、底盘。

传输是本机回环 UDP，和 dora 版本无关：
- **应用端口 9999**：拒绝 `arm` 和 `release`，这两件事只留给车旁的人；
- **操作员端口 9998**：`tools/nav_ctl.py` 用它，也能 `cancel` 和 `status`。

两个端口可以在档案里改（`nav_api.operator_port` / `nav_api.app_port`）：同一个值同时进数据流（`nav_command`、Zenoh 网关）和 Studio 桥的 `bridge.json`（`cmd.forward`），两边不会对不上；改了以后命令行工具要带 `--port`。

要从别的机器访问，在档案里写 `nav_api.zenoh`，导航数据流里就会多一个 Zenoh 网关。它要令牌，急停和撤防除外，见 `docs/NAV_API.md`"远程传输"。远程参考客户端是 `tools/nav_api/nav_zenoh_client.py`。

本机参考客户端是 `tools/nav_api/nav_client.py`，只用标准库，用法：

```bash
python3 tools/nav_api/nav_client.py status
python3 tools/nav_api/nav_client.py goal 1.0 0.5 0.0 --wait 60      # 安全门要先由车旁的人武装
python3 tools/nav_api/nav_client.py cancel
```

Octos 用 `nav-base-dora-node` 时，要它做导航接口的**客户端**，就像 TB3 的 vendor node 是 Nav2 action 接口的客户端：
- 它和 Octos 桥在自己的数据流里，用自己的 dora 版本；
- `go_to_pose` 对应 `goal`，`stop` 对应 `cancel`，`robot.estop` 对应 `estop`。

每台车都复用这一个导航 Skill，车只需要实现底盘适配器。厂商包里还有直控入口时，按 `docs/CHASSIS_CONTRACT.md`"运动控制权"一节处理。

L2 的 N1 检查（`N1.*`）在仿真里检查这个接口的规则和时限。

## 11. 自查：核心有没有被改

接入完成后在仓库根目录看 `git status`。改动只应该在第一节表里的那几处（`apps/<apps_dir>/` 里生成的文件不进 git）。要是不得不改别的地方，说明核心少了一种通用能力：把具体卡在哪里记下来，单独给核心提修改（带测试，Tracer 的 golden、L2 和 selftest 照过），不要混在这台车的改动里。

已知还没做的核心缺口（不影响已支持的传感器组合）：

- 全向车（能横移）：`cmd_gate` 已有 `max_vy`（默认 0 = 横向速度恒为 0），但档案还没有全向的运动学类型。

计划 4 收尾已补上：雷达驱动的 `point_format` 必填（B3）、上面"按车定的可选项"里的字段（B4、W5、W6、W9）、底盘 `state` 的 `rc`（W1）；Studio 的安装脚本 `install.sh --apps-dir <apps_dir>` 不再只装 Tracer（W11，Studio 分支 `feat/p4-either-robot`）。

见边界清点报告 `docs/superpowers/plans/2026-11-28-hunter-se-p4-boundary.md`。
