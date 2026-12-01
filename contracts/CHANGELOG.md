# 接口版本变更记录

规则见 `contracts/README.md`。每次升版本在最上面加一节：日期、接口和新版本、改了什么、属于小版本还是大版本、对车型包的影响。

## 1.0（2026-11-30，R1）

第一次给接口编版本：版本号描述的是 R1 完成时的核心，没有倒推历史。

- `robot_profile` 1.0
- `driver_description` 1.0
- `chassis_contract` 1.1（1.0 = 原来的 v1，1.1 = `state` 里可选的 `rc`，`deb42d4`）
- `sensor_formats` 1.0（MID360 1.0、XYZITRR 1.0、XYZI 1.0、IMU_JSON 1.0；新文档 `contracts/sensor_formats.md`）
- `nav_api` 1.0（应答里的 `"v": 1` 是大版本，不变）
- `package_manifest` 1.0（新格式：`manifest_version`、`requires`、`verified`、`provides`）
- `bridge_json` 1.0（生成的 `bridge.json` 新加 `"format": "1.0"`）
- `dviz_protocol` 1.0（dorobot-studio 负责；Studio 加了 `PROTOCOL_VERSION`，桥在 `nav/status` 带 `protocol`）

## 1.0 之前（`aefa432` → R1）

`aefa432`（2026-11-28）是 M2 验收时只读挂载的核心，也是 Hunter 包第一次验收用的核心。下面是从它到 R1 之间各接口的变化（清点：`git diff aefa432 78dc6f8`）。这些核心都没有版本检查；碰到用了新字段的包，只会报 `unknown field`。

### 机器人档案（→ `robot_profile` 1.0）

| 提交 | 变化 | 按现在的规则算 |
|---|---|---|
| `fd24411` | 可选的 `nav_api.zenoh`（`listen` 必填、`token_file`、`max_goal_per_s`）：Zenoh 远程网关 | 小 |
| `7549d1d` | 可选的 `obstacles.angle_min` / `angle_max`（扫描扇区）；`base.stop_zone_margin`（默认 0.10）、`base.plan_clearance`（默认 0.05）；差速车也可以写 `kinematics.max_reverse`（原来只给阿克曼车）；`nav_api.operator_port`（默认 9998）、`nav_api.app_port`（默认 9999） | 小 |
| `bc25aed`、`49e1760` | 可选的 `modules.sim2d`（`actuator`、`pose_error`，仿真的逼真度；`self_points`，车体在扫描里的点） | 小 |
| `49e1760` | 可选的 `obstacles.self_filter_margin`（扫描自过滤，必须小于 `base.stop_zone_margin`）。Hunter 包用了它，`aefa432` 读这个包就报 `unknown field`：R1 的起因 | 小 |
| `1979550`、`bb6f329`、`c7292db` | 阿克曼车的 `modules.pure_pursuit` 多了掉头、换向点、`carrot_extend` 等键，`modules.hybrid_astar` 多了 `start_escape_m` 等（模块默认配置，只对阿克曼车加） | 小（模块内部键，指纹不覆盖） |
| `2eed28c` | 阿克曼车的 `modules.pure_pursuit` 多了 `feedback_tracking`、`feedback_k_heading`、`feedback_k_lateral`、`feedback_preview_s`，`modules.hybrid_astar` 多了 `final_approach_m`（近目标短动作；模块默认配置，只对阿克曼车加） | 小（模块内部键，指纹不覆盖；机器人包的档案不用改） |
| `8e7988d` | 档案用的雷达驱动的 `point_format` 也决定 super_lio 的输入格式；声明 XYZI 的雷达被拒绝（super_lio 要每点时间） | 收紧（XYZI 雷达的档案原来能生成，结果跑不起来） |

场地档案（`site.yaml`）没有变化。

### 驱动描述（→ `driver_description` 1.0）

| 提交 | 变化 | 按现在的规则算 |
|---|---|---|
| `8e7988d` | 雷达驱动的 `point_format` 由可选变成**必填**；别的类型的驱动写了就报错 | 大 |

`chassis_contract_version`（只有底盘驱动有，现在只认 1）在 `aefa432` 已经有了。

### 底盘接口约定（→ `chassis_contract` 1.1）

| 提交 | 变化 | 按现在的规则算 |
|---|---|---|
| `deb42d4` | `state` 里可选的布尔 `rc`（遥控接管，和车型无关）；L1 `C2.rc_flag`、`C7.rc_override` | 小：1.0 → 1.1 |
| `e149890` | 文档加了"运动控制权"一节（厂商直控入口和适配器共存的规则，没有自动检查） | 说明，不改接口 |

### 传感器输出格式（→ `sensor_formats` 1.0）

格式本身没变；`8e7988d` 以后格式名只有一份（`schema.POINT_FORMATS`），hdl 和 super_lio 都按驱动描述声明的格式解析，不按数据猜。R1 把它们写成 `contracts/sensor_formats.md`。

### 导航接口（→ `nav_api` 1.0）

| 提交 | 变化 |
|---|---|
| `e149890` | 导航接口 v1：`nav_command` 的操作员端口 9998 和应用端口 9999，`goal` / `cancel` / `estop` / `status` / `arm` / `release` / `initialpose`，应答 `"v": 1`（`aefa432` 的 `nav_command` 只有操作员端口，应答是 `{"ok", "outputs"}`，没有 `cancel`、`status`） |
| `fd24411` | 远程传输：Zenoh 网关 `nav_api_zenoh`（令牌） |
| `bc2c588` | 工具改名 `tools/tracer_ctl.py` → `tools/nav_ctl.py`（旧名转发），接口不变 |

### `bridge.json`（→ `bridge_json` 1.0）

| 提交 | 变化 |
|---|---|
| `7549d1d` | `cmd.forward` 不再写在模板里，由档案的 `nav_api.operator_port` 生成（默认值时内容不变） |
| R1 | 加 `"format": "1.0"` |

### 车型包清单（→ `package_manifest` 1.0）

`aefa432` 的清单只有 `package`、`dora_nav: {repo, branch, commit}`、`chassis_contract_version`、`provides`，核心只检查文件在不在。R1 的 1.0 格式见 `docs/INTEGRATION.md` 第 9 节；老格式照读（警告）。
