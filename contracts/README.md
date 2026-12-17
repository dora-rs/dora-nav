# 接口契约和版本

`contracts/` 放核心和外面（车型包、传感器驱动、上层应用、Studio）之间的接口约定。现在有：
- `versions.yaml`：每个接口的版本、负责方、文档、字段指纹。核心只在这一处声明版本；
- `CHANGELOG.md`：每个接口的版本变化，以及"1.0 之前"的清点；
- `sensor_formats.md`：传感器输出格式（雷达点云、IMU JSON）；
- `cpp/include/dora_nav/chassis_contract.hpp`：底盘约定的 C++ 帮助头文件（R2，只有头文件，C++17 + nlohmann-json）：`cmd_vel` / `arm` / `estop` 的解析、阿克曼和差速的换算与限幅、`state` 的必填字段和节奏，头部的 `DORA_NAV_CHASSIS_CONTRACT_MAJOR/MINOR` 等于 `versions.yaml` 的 `chassis_contract`（`tools/conformance/tests/test_new_kit_package.py` 核对）。C++ 车型包拷一份进去（`new_kit.py --package --lang cpp`），所以不需要 Dora Nav 源码就能构建；`contracts/cpp/test/` 是它的 ctest。它只是帮助代码，不改约定本身，不单独记版本。

以后的 Protobuf / gRPC 定义、一致性用例也放这里（总纲第 9 节的目标布局）。R1 只定版本，没改任何接口的编码。

## 接口和负责方

| 接口 | 文档 | 版本 | 负责方 | 说明 |
|---|---|---|---|---|
| `robot_profile` 机器人档案和场地档案 | `docs/ROBOT_PROFILE.md` | 1.6 | DORA_NAV | `robot.yaml`、`site.yaml`；1.1 加了传感器表、`pipeline`、场地资源表（导航模块）；1.2 加了 `modules.sim2d` 的 `scan_sensor`、`odom`（导航模块 P2）；1.3 加了 `modules.sim2d.scan_sensor.dropout`（导航模块 P3）；1.4 加了场地的 `replay`（导航模块 P4）；1.5 加了 `dora`（节点的共享内存池、zenoh 实时队列：P4B 的 Dora 修复 A、B）；1.6 加了可选的 `safety`（`cmd_gate` 分层防撞与速度平滑）和 `modules.sim2d.boxes`（仿真动态障碍盒） |
| `driver_description` 驱动描述 | `docs/ROBOT_PROFILE.md` "驱动描述" | 1.2 | DORA_NAV | `robots/_drivers/<驱动>.yaml`；1.1 加了底盘的 `odom_type`，顶层有 `module:` 的按模块描述读；1.2 加了可选的 `execution` 声明（SDK 执行 /2） |
| `chassis_contract` 底盘接口约定 | `docs/CHASSIS_CONTRACT.md` | 1.3 | DORA_NAV | 1.0 = 原来的 v1；1.1 加了 `state` 里可选的 `rc`；1.2 加了可选的实测反馈、源时间和本地就绪（SDK 执行）；1.3 加了可选的执行 /2 端口。驱动描述的 `chassis_contract_version: 1` 写的是大版本 |
| `sensor_formats` 传感器输出格式 | `contracts/sensor_formats.md` | 1.1 | DORA_NAV | MID360 1.0、XYZITRR 1.0、XYZI 1.0、IMU JSON 1.0；1.1 加了 SOURCE_CLOUD 1.0 信封（nav-source/1），原始格式不变 |
| `nav_api` 导航接口 | `docs/NAV_API.md` | 1.5 | DORA_NAV | 应答里的 `"v": 1` 是大版本；1.1–1.4 加了可选的 SDK 执行（nav-exec/1、`_backend_instance`、到达证据、执行 /2），1.5 加了只读的 `capabilities` |
| `package_manifest` 车型包清单 | `docs/INTEGRATION.md` 第 9 节 | 1.1 | DORA_NAV | `dora_nav_package.yaml` 的 `manifest_version`；1.1 加了 `depends`、`provides.modules` |
| `bridge_json` Studio 桥配置 | `docs/ROBOT_PROFILE.md` "生成的文件" | 1.0 | DORA_NAV（生成） | 生成的 `bridge.json` 带 `"format": "1.0"`；Studio 的 nav 桥遇到不认识的大版本就拒绝启动 |
| `module_description` 模块描述 | `docs/NAV_MODULES.md` "模块描述" | 1.2 | DORA_NAV | `modules/_catalog/<模块>.yaml`（核心或包里）、新格式的传感器描述；1.1 在两条分支上各发布过一次：`sim:`、`replay:` 的键和保留的 `sim.*` 端口（导航模块 P2），可选的 `execution`（SDK 执行 /2）；1.2 两样都有（合并） |
| `port_types` 端口类型注册表 | `docs/NAV_MODULES.md` "端口命名" | 1.4 | DORA_NAV | `types/types.yaml` 的条目格式和核心的类型；每个类型的版本写在名字里（`/vN`）；1.1–1.4 加了 SDK 执行和源时间的类型 |
| `dviz_protocol` dviz 协议 | dorobot-studio `crates/dviz-protocol` | 1.0 | dorobot-studio | Studio 的 `PROTOCOL_VERSION`，桥在 `nav/status` 里带 `protocol`；这里只记核心验证时用的版本 |

## 版本规则

1. **格式：** 每个接口一个 `MAJOR.MINOR`。
   - **小版本 +1：** 加可选字段、加枚举值、加可选的命令或输出。老的使用者不受影响。
   - **大版本 +1：** 删字段、改名、可选变必填、改含义或单位。
2. **起点：** 1.0 = R1 完成时的核心（2026-11-30）。R1 以前的核心（比如 `aefa432`、`fd24411`、`1df5cae`）没有版本号，当作"无版本"；它们和 1.0 的差别见 `CHANGELOG.md` 的"1.0 之前"。
3. **核心只支持当前大版本。** 车型包要的范围不包含核心的版本，就拒绝，报错里写明两边的版本和该换哪边。以后真有第二个大版本时，再定要不要同时支持两个。
4. **防漏改：** `versions.yaml` 记每个接口的字段指纹（档案、驱动描述、`bridge.json`、包清单、模块描述的字段表（包括哪些字段必填）、枚举值和名字规则，端口类型注册表的条目格式和核心的类型，取哈希，`tools/profile/profile_lib/versions.py` 的 `field_tables`）。代码里的字段变了而 `versions.yaml` 没变，`tools/profile/tests/test_versions.py` 就失败。改法：按上面的规则升版本，在 `CHANGELOG.md` 记一条，再把新指纹写进 `versions.yaml`。
   - 没有字段表的接口（底盘约定、导航接口、dviz 协议）指纹写 `null`，以文档为准，人工按同样的规则升版本。
   - 档案里 `modules.<模块>` 下的键由各模块的默认配置决定，指纹只覆盖模块名；模块内部的键变了，记在模块 README，并按同样的规则人工升 `robot_profile` 的小版本。
5. **文档和 `versions.yaml` 一致：** 每份接口文档开头写"接口版本：`<接口>` X.Y"，`test_versions.py` 核对。

## 车型包怎么声明

车型包清单（`dora_nav_package.yaml`，格式 1.1，`docs/INTEGRATION.md` 第 9 节；1.0 的清单照读）里：
- `requires`：每个用到的接口的**兼容范围**，例如 `robot_profile: ">=1.0,<2"`；`sensor_formats` 写用到的格式名列表。只用于兼容判断。
- `verified`：**实际验收过**的核心提交和包提交（可复现），不参与兼容判断。

`render.py`、`run.py`（`check`、`live`）带 `--package` 时，**第一步**读清单、比版本（`profile_lib/layout.py` 的 `read_manifest`），然后才读包里的档案、场地和驱动描述。不合时的报错，例如：

```
render.py: /path/pkg/dora_nav_package.yaml: hunter-se-dora-node requires robot_profile >=1.1,<2; this Dora Nav provides robot_profile 1.0 (contracts/versions.yaml). Use a newer Dora Nav or an older package.
```

老格式清单（没有 `manifest_version`，只有 `dora_nav: {commit}`）照读：当作一条验收记录，给警告"没声明兼容范围"。

一致性报告（`report.json`、`report_l4.json`）的 `meta.provenance.interfaces` 记核心的接口版本，带包时 `meta.package_provenance.requires` 记包要的范围。

## 已知限制

- R1 以前的核心没有版本检查：新格式的包拿给它们，仍然只会报 `unknown field`（老核心不看 `manifest_version`、`requires`）。包的 README 要写明"需要 R1 之后的 Dora Nav"。
