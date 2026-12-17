# 接口版本变更记录

规则见 `contracts/README.md`。每次升版本在最上面加一节：日期、接口和新版本、改了什么、属于小版本还是大版本、对车型包的影响。

## robot_profile 1.6（2026-12-16，骨干安全管线 `safety` 与仿真动态障碍 `boxes`）

- `robot_profile` 1.6（小）：机器人档案增加可选的 `safety:` 块和 `modules.sim2d.boxes`：
  - `safety.collision_monitor`：`enabled`、`scan_timeout_s`、`zones`（`stop` / `slowdown` / `approach`，支持从 `base.footprint` 按 `margin_m` 外扩派生多边形或 `radius` 圆形，与 `obstacles.self_filter_margin` 校验 `margin_m > self_filter_margin`，`min_range_m` / `max_range_m` 从 `obstacles.range` 派生）。启用时在 `nav` 流程为 `spine.gate`（`cmd_gate`）自动连线 `obstacle.scan`（`scan.base/v1`）并派生写入 `gen/cmd_gate.json` 的 `collision_monitor` 块。
  - `safety.velocity_smoother`：`enabled`、`scale_velocities`、`max_accel`、`max_decel`、`deadband_velocity`（可选 `default_dt_s` / `max_dt_s`），速度上下限由 `kinematics` 自动派生，写入 `gen/cmd_gate.json` 的 `velocity_smoother` 块，且纳入派生键保护（禁止在 `modules.cmd_gate` 中手写覆盖）。
  - `modules.sim2d.boxes`：支持仿真动态障碍盒列表 `[{x, y, w, h, yaw_deg?, t_on?, t_off?, trigger_dist?}]`，校验正尺寸与 `t_off > t_on`。
- 不写 `safety:` 和 `modules.sim2d.boxes` 的存量档案生成的数据流与配置逐字节不变；树内 `robots/` 全部保持不变。
- **对车型包的影响：** 使用 `safety:` 或 `modules.sim2d.boxes` 的包声明 `robot_profile: ">=1.6,<2"`；其余包无需改动。
- **不变：** `module_description` 保持 `1.2`（指纹不变）及所有其余接口的版本和指纹。

## robot_profile 1.5（2026-12-08，P4B 的 Dora 修复 A、B 进生产渲染）

- `robot_profile` 1.5（小）：机器人档案多一个可选的 `dora:` 块，是 P4B 验收时用户定下的两项 Dora 投递设置（2026-12-06），以前只在 `tests/runtime_v2/graph_p4b.py` 里：
  - `dora.shared_memory_pool_size: {<节点 id>: <N>MiB}`（修复 A）：渲染器给每个流程里这些节点写 Dora 的 `shared_memory_pool_size`（字节）。整数 MiB，8 到 256；流程里没有这个节点就报错。模块描述和驱动描述不能自己写这个键。
  - `dora.zenoh_real_time_queue: <2 到 16>`（修复 B）：渲染器写 `gen/zenoh-overlay.json5`（`real_time` 是这个值，`wait_before_drop` 保持 1000 µs），在 `bringup.env` 里加 `ZENOH_OVERLAY=gen/zenoh-overlay.json5`。范围由渲染器自己检查：overlay 的叶子绕过 zenoh 对队列长度的检查，17 也会被收下。
  - **overlay 只能交给 Dora 的 daemon。** Dora 1.1 的 daemon 从节点的 `env:` 里丢掉 `DORA_ZENOH_CONFIG_OVERLAY` 和 `ZENOH_CONFIG`（只打一条警告），只认它自己环境里的、并传给它启动的每个节点（`binaries/daemon/src/spawn/spawner.rs` 的 `DEPLOYMENT_ZENOH_ENV`）。所以渲染器不往节点 env 里写它。`autostart.sh` 在 `dora up` 之前导出它，并在启动数据流之前检查正在运行的 daemon 带着同一个文件，不带就不启动（见 `docs/ROBOT_PROFILE.md`"开机"）。手动启动不会自动检查，所以每个带 overlay 的流程，数据流开头都写了可以直接粘贴的命令：带着它启动 daemon，用 `daemon_overlay.py` 检查，检查通过（`&&`）才 `dora start`。
  - **描述和驱动的 `env:` 不能写 Dora 会丢掉的 zenoh 部署变量和控制面变量。** 包括 `DEPLOYMENT_ZENOH_ENV` 的三个（`ZENOH_CONFIG`、`DORA_ZENOH_CONFIG_OVERLAY`、`DORA_ZENOH_OPEN_TIMEOUT_MS`），以及 `CONTROL_PLANE_ENV` 里 daemon 给每个节点自己设的接线变量。写了就报错，消息写明原因。Dora 1.1 从来不把这些变量交给节点，所以以前写了它们的描述也没有生效过。这一条只拒绝原本就无效的写法，`module_description` 和 `driver_description` 的版本不变。树里和两个车型包都没有写。Dora 还会丢掉另外两组变量，这里没有拒绝：搜索路径（`LD_LIBRARY_PATH`、`DYLD_LIBRARY_PATH`）和它禁止的变量（`LD_PRELOAD` 等）。要不要也拒绝，以后另定。
- 不写 `dora:` 的档案生成结果逐字节不变；Tracer、仿真车和树里的档案都没写。
- **对车型包的影响：** 写了 `dora:` 的包要写 `robot_profile: ">=1.5,<2"`（1.4 的核心按"未知字段"拒绝它）。其余包不用改。
- **不变：** 其余接口的版本和指纹；P4A 的图保持 Dora 的默认值，P4B 的图保持它验收时的做法（`dora run` 的启动环境），两者都不读档案的 `dora:`。

## module_description 1.2（2026-12-08，合并 `feature/hunter-se` 和 SDK 执行 P1–P4B）

- `module_description` 1.2（小）：两条分支各自发布过一个内容不同的 1.1：
  - 导航模块 P2（`feature/hunter-se`）：`sim:`、`replay:` 的键和保留的 `sim.*` 端口（下面"module_description 1.1（2026-12-02，导航模块 P2，终审修正）"一节）；
  - SDK 执行 /2 的 execution overlay（下面"2026-12-04 execution overlay"一节）：可选的顶层 `execution`。
  - 1.2 是第一个两样都有的核心。字段表正好是两个 1.1 的并集，没有删改任何字段、也没有把任何键改成必填，所以是小版本。
- **对车型包的影响：**
  - 写 `>=1.0,<2` 或 `>=1.1,<2` 的包，1.2 的核心照样按版本接受。
  - 只在 SDK 执行这条线的 1.1（`2811c6e1` 及以前）上检查过的包，1.2 会多拒绝这些（都来自导航模块 P2，`feature/hunter-se` 的 1.1 已经这样拒绝）：`sim:`、`replay:` 里的未知键或类型不对；`replay:` 没有 `dataset`；`sim.slots` 写了 `lidar2d` 以外的种类（渲染时报错）；模块 `provides` 了 `sim.*` 端口；档案的 `pipeline` 选了对 `sim.*` 有必需输入的模块。
  - 只在 `feature/hunter-se` 的 1.1 上检查过的包：1.2 多认识一个可选的 `execution`，不多拒绝什么。
  - **模块写了 `sim:` 或 `replay:` 的包必须写 `module_description: ">=1.2,<2"`。** `>=1.1,<2` 也放行 SDK 执行线上的 1.1 核心：它只检查 `sim:` 是不是映射，L2 会悄悄用 `sim_truth` 顶替在环的定位模块，正是 P2 升 1.1 要防的事。写了 `execution` 的包也写 `>=1.2,<2`：`feature/hunter-se` 的 1.1 会按"未知字段"拒绝它，写 `>=1.2` 让它改按版本拒绝，消息更清楚。
- **不变：** 其余接口的版本和指纹；`nav-exec/2` 的 schema、测试向量和 `source_basis` 向量逐字节不变（open-robot-stack `SYNC.md` 钉的 `3fb5d54e`、`2811c6e1`）。

## 2026-12-06 capabilities — `nav_api` 1.5

Adds the read-only `capabilities` command on both nav_command ports (and the operator port in execution mode), a
`NavClient.capabilities()` helper and `nav_client.py capabilities`, and an optional `api_capabilities` block in the
nav-exec/2 `describe`. The object follows the shape agreed with arm_api 1.0: api, version, robot, a per-start
version-4 `instance_id`, `config_sha256`, resources `["base"]`, commands with their ports and params, limits
(`max_linear`, `max_angular`, `max_reverse`, `reverse`), frames, units, ports and the observed chassis `rc` flag.
Minor version: an added command and an added optional field; the replies keep `"v": 1` and no existing field changes
meaning. Limits come from the optional `NAV_CAPABILITIES_CONFIG` file and are `null` without it. The profile
generator does not write it yet, so generated dataflows and the P4A/P4B manifests are byte-for-byte unchanged. The
Zenoh gateway does not forward `capabilities` yet (`bad_request`). Vehicle packages need no change.

## 2026-12-04 execution overlay — `driver_description` 1.2, `module_description` 1.1, `port_types` 1.4

Optional `execution` declarations specify exact private capabilities, measured feedback roles, implemented nodes and typed inputs/outputs. Added distinct /2 relay and gate state port types. Rendered /2 graphs require immutable source startup, explicit simulation and deadlines; legacy node blocks and default graphs stay unchanged. Hardware execution remains unadmitted.


## 2026-12-03 opt-in execution /2 — `chassis_contract` 1.3, `nav_api` 1.4, `port_types` 1.3

Adds optional private execution /2 wire schemas, source startup binding and explicit chassis execution port types. Existing /1 fields and default ports retain their meaning. This commits codec contracts first; runtime capability advertisement is withheld until the provider/driver integration is complete. Driver-description fields remain at 1.1 until their renderer implementation.

## 2026-12-02 SDK arrival evidence — `nav_api` 1.3

Adds optional goal-bound arrival `result` to execution snapshots and RPP goal status.
Legacy profiles retain their existing behavior; SDK success requires independently
validated source-stamped arrival evidence. Minor version adds fields without changing
legacy field meanings. Also detects local suspend clock discontinuities at the gate.

## SDK provider integration — `nav_api` 1.2

Optional `_backend_instance` routing guard fences delayed reads/resets after a
Nav process restart. The SDK provider always supplies it. No goal/frame/clock
semantics change; legacy local diagnostics remain available.


## robot_profile 1.4（2026-12-02，导航模块 P4：场地写自己的回放数据集）

- `robot_profile` 1.4（小）：`site.yaml` 多一个可选表 `replay: {<模块名>: <数据集文件>}`，值是绝对路径或相对场地目录（和 `map` 一样，加载时换成绝对路径）。L1-loc 先看场地有没有给选中的定位模块写数据集：写了就只用它（文件不在是环境错误，消息写明场地文件和 `replay.<模块>`），没写照旧找模块描述的 `replay.dataset`。L0 多一项 `static.site_replay`，只在场地有 `replay:` 时出现：写了选中的定位模块、而它的描述没有 `replay:` 时 FAIL。
- **兼容：** 不写 `replay` 的场地什么都不变（L1-loc 照旧，L0 不多一项）。用了 `replay` 的车型包要在 `requires` 写 `robot_profile: ">=1.4,<2"`。
- **不变：** 其余接口；`make_dataset.py` 不变（数据集的 meta 照旧记 `robot`、`site`，L1-loc 照旧在场地或车对不上时 SKIP）。

## robot_profile 1.3（2026-12-02，导航模块 P3：定位模块在仿真里建图和回放）

- `robot_profile` 1.3（小）：`modules.sim2d.scan_sensor` 多一个可选键 `dropout`：仿真 2D 雷达的每条射线有回波时，以这个概率读成没有回波（+inf），`0 <= dropout < 1`。规格第 15 节的风险"仿真扫描太理想"：距离噪声（`noise_sigma`）以外再加丢点。只调 L2 的仿真器。
- **兼容：** 不写 `dropout` 的档案渲染结果不变（`gen/sim2d.json` 里没有这个键，sim2d 按 0 算，扫描逐位相同）。用了 `dropout` 的车型包要在 `requires` 写 `robot_profile: ">=1.3,<2"`：1.2 的 Dora Nav 不认识这个键，会按版本拒绝，而不是在渲染时报"未知键"。
- **不变：** 其余接口。
- **sim2d 的行为（接口不变）：** `scan_sensor` 的 `scan_time` 从周期（0.1 s）改为 0。射线本来就都在 `stamp` 这一刻投射（`time_increment = 0`），`scan_time` 是一圈的时长，所以是 0；按 `stamp + scan_time` 算一圈结束的消费者以前会晚一个周期（见 `docs/SENSOR_CONTRACT.md`）。用旧版本录的数据集里还是 0.1，要用 `make_dataset` 重录。

## module_description 1.1（2026-12-02，导航模块 P2，终审修正）

- `module_description` 1.1（小）：两个早就能写、但以前没有意义的字段有了意义；另外 `sim.*` 端口成了保留名。
  - `sim: {slots: [<传感器种类>...], odom: true|false}`：定位模块能在 L2 的仿真里在环跑。现在只有 `lidar2d` 能仿真，写别的槽位在渲染时报错。
  - `replay: {dataset: <文件>}`：L1-loc 的回放数据集。
  - 两者的键都要检查：未知键、类型不对都报错。以前这两个字段只检查是不是映射。
  - `sim.*` 端口只有仿真器和回放能提供，模块不能 `provides`；对 `sim.*` 的输入不可选的模块只能在仿真里跑，档案的 `pipeline` 不能选它。
- **对车型包的影响：** 包里的模块写了 `sim:` 或 `replay:`，就在 `requires` 写 `module_description: ">=1.1,<2"`。1.0 的 Dora Nav 会按版本拒绝它，而不是在 L2 里悄悄用假的定位。现有的包不改照样能用（写 `>=1.0,<2` 的包，1.1 的核心照样接受）。

## robot_profile 1.2（2026-12-02，导航模块 P2：仿真里的定位）

- `robot_profile` 1.2（小）：`modules.sim2d` 多两组可选的调参，都只调 L2 的仿真器，不调车上的任何东西。
  - `scan_sensor`：`n`、`range_min`、`range_max`、`noise_sigma`、`period_ticks`。仿真出的 2D 雷达，给在环的定位模块用。
    - 安装位置不能调，它来自档案里的 2D 雷达（`sensors.<名字>.mount`）；
    - 选中的定位模块描述里没有 `sim.slots: [lidar2d]` 时，写这一组是错误。
  - `odom`：`w_gain`、`sigma_v`、`sigma_w`、`seed`。仿真出的轮速里程计（`odom.wheel/v2`）；模块描述里没有 `sim.odom: true` 时，写这一组是错误。
- **兼容：** 现有档案不改照样能用，渲染结果和 `90c80de` 逐字相同（`tests/render_baseline/90c80de`、`-packages`）。只有用了这两组的车型包，才要在 `requires` 写 `robot_profile: ">=1.2,<2"`。
- **不变：** 其余接口。

## 1.1（2026-12-01，导航模块 nav-modules C4）

导航模块（`feature/nav-modules` P1a、P1b）给档案、驱动描述和包清单加的东西都是可选的：现有的档案、场地、驱动描述和车型包不改照样能用，渲染结果和 `90c80de` 逐字相同（`tests/render_baseline/90c80de`，5 台树内机器人 × 3 个流程，加两个车型包）。所以这三个接口升小版本；另外新登记两个接口。用了新东西的车型包要在 `requires` 里写新的下限（例如 `robot_profile: ">=1.1,<2"`），1.0 的 Dora Nav 就会按版本拒绝它，而不是报 `unknown field`。

- `robot_profile` 1.1（小）：
  - `sensors` 是按名字的表：`lidar`、`imu` 照旧，别的名字是通用实例 `{driver, mount, params}`（新格式的传感器描述，比如 2D 雷达）。
  - `sensors.lidar` 由必填变成可选：选中的模块要哪个槽位才必须有。1.0 的档案都有它，照样能用。
  - 可选的 `pipeline: {<角色>: <模块>, bindings: {<模块>.<槽位>: <传感器>}}`，角色是 `localization`、`mapper`、`obstacle`、`path_source`、`tracker`。
  - 场地的 `map` 是资源表：`pcd`、`grid_yaml` 由必填变成可选（选中的模块要才必须有）；另外可以写模块描述的 `bundles` 声明的资源类型，值是版本化地图包的 `<目录>/current`；`out`、`origin` 是保留名。
- `driver_description` 1.1（小）：
  - 底盘驱动可选的 `odom_type`：`odom.wheel/v1`（默认）或 `odom.wheel/v2`（多 `header.stamp_mono`）。
  - `robots/_drivers/` 里顶层有 `module:` 的文件按模块描述读（`module_description` 1.0，`role: sensor`）。没有 `module:` 的照旧。
- `package_manifest` 1.1（小）：
  - 可选的 `depends: [{package, commit}]`：依赖的包要同时用 `--package` 给出，提交号对不上只警告。
  - 可选的 `provides.modules`：列了没有文件报错，有文件没列警告。
  - `requires` 可以写 `module_description`、`port_types`。
  - 用了 `depends` 或 `provides.modules` 的清单要写 `manifest_version: "1.1"`；写 1.0 的清单用了它们会被拒绝（报错说要写 1.1），这样 1.0 的 Dora Nav 按清单格式拒绝它。老格式（没有 `manifest_version`）照 R1 读，不认 `depends`。
- `module_description` 1.0（新）：模块描述的格式，即 `modules/_catalog/*.yaml`（核心或包里）和新格式的传感器描述：字段、角色、传感器种类、契约版本、流程、各节的键、派生函数和整文件生成器的名字（`docs/NAV_MODULES.md`"模块描述"）。包里有模块描述时写 `module_description: ">=1.0,<2"`。
- `port_types` 1.0（新）：端口类型注册表 `types/types.yaml` 的条目格式和核心的类型清单（`docs/NAV_MODULES.md`"端口命名"）。每个类型自己的版本仍然写在名字里（`/vN`）：不兼容的改动用新名字，和旧的并存（`odom.wheel/v1`、`odom.wheel/v2`）。`port_types` 管的是注册表：加类型、加时钟是小版本，删类型、改条目格式、原地改一个已发布类型的编码 / 时钟 / 坐标系 / 布局是大版本。包的模块用了核心的类型（比如 `scan.sensor/v1`、`scan.base/v1`、`odom.wheel/v2`）时写 `port_types: ">=1.0,<2"`。
- 不变：`chassis_contract` 1.1、`sensor_formats` 1.0、`nav_api` 1.0、`dviz_protocol` 1.0、`bridge_json` 1.0（键不变，现有档案生成的 `bridge.json` 逐字不变；`map_pcd` 只在场地没有点云地图时是 `null`，那只可能是 `robot_profile` 1.1 的场地。Studio 的桥认不认 `null` 还没核实，是 P1b 决定 12 的待办）。
- 指纹补全（C4 审查，2026-12-01，不改版本）：`module_description` 1.0 的指纹原来只有各节的键名，现在也包括各节哪些键必填（`tools/profile/profile_lib/modules.py` 的 `*_REQUIRED` 表和 `bundles.SPEC_REQUIRED`，检查读的就是这些表）和 `bundles` 资源类型的名字规则；`robot_profile` 1.1 的指纹加了 `site.map` 资源类型和 `sensors` 实例名的名字规则（`schema.MAP_TYPE_RE`、`schema.SENSOR_NAME_RE`）。接口本身没变，只是指纹覆盖得更全，所以 `versions.yaml` 里这两个指纹值换了，版本号不变。以后把一个键改成必填、收紧名字规则（都是大版本）不改版本号，`test_versions.py` 就会失败。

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


## 2026-12-02 — local SDK execution extension

- `nav_api` 1.1: optional authenticated nav-exec/1 ingress, stable goal identities,
  bounded reconciliation, gate renewal/retirement/revoke/reset and source evidence.
- `chassis_contract` 1.2: optional measured feedback, source time and local readiness;
  required only when enabling SDK execution.
- `port_types` 1.1: nav.execution_control/v1 and nav.execution_reply/v1 with protected
  directions. No AIEP interoperability or physical-stop acceptance claim.

## 2026-12-03 source provenance

- `port_types` 1.2: cloud.execution/v1 and sensor.execution_imu/v1; optional basis/source_id/source_timestamp/valid/simulated on existing JSON outputs, no JSON port rename.
- `sensor_formats` 1.1: SOURCE_CLOUD 1.0 envelope; raw format enumeration unchanged.
- nav-source/1 is an opt-in internal observation contract; no change to chassis or execution authorization.
