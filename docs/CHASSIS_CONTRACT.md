# 底盘接口约定

DORA_NAV 的导航模块不认识具体的底盘。底盘由一个**底盘节点**接到数据流里，它和其他节点之间只有下面这几路数据。换一台车时，只要新的底盘节点守这份约定，安全门、规划、控制和 Studio 都不用改。

- 节点 id 由机器人档案的 `chassis.node_id` 给出（Tracer 是 `tracer`）。
- 节点块（可执行文件、输入、输出、重启策略）写在驱动描述 `robots/_drivers/<驱动>.yaml` 的 `node:` 里，见 `docs/ROBOT_PROFILE.md`。
- 生成器检查数据流：别的节点要用的 `<底盘节点>/state` 必须是底盘节点的输出，否则报错，指明驱动描述文件。

现有的实现：`tracer_agilex`（`modules/chassis/tracer_dora_node`，AgileX Tracer / Tracer Mini，走 CAN），已经符合本约定。`go2_twist`（`modules/chassis/go2_twist_dora`，Unitree Go2，走 DDS）在替身和仿真上符合本约定（L0–L2 已通过），实车（L4）还没验证。`hunter_v2`（`modules/chassis/hunter_dora`，AgileX Hunter SE，阿克曼，走 CAN）在替身和仿真上 L0–L2 通过，实车 2026-11-28 跑到了 A′、B、C，遥控模式下拒绝武装、行驶中遥控接管也测过（L4 报告还没收齐）。阿克曼车见下面"阿克曼"一节；该节的参考实现 `ref_ackermann`（`tools/conformance/selftest/minimal_ackermann_driver.py`）用自编的测试协议，不对应任何真实硬件，只用来测一致性检查。

## 版本

**接口版本：`chassis_contract` 1.3**（`contracts/versions.yaml`；规则见 `contracts/README.md`）。1.0 是原来的 v1；1.1 加了 `state` 里可选的 `rc`（2026-11-29）。小版本只加可选项，所以底盘驱动在驱动描述里只声明它守的**大版本**：`chassis_contract_version: 1`（`robots/_drivers/<驱动>.yaml`，只有底盘驱动有这个字段）。没写的按 v1 读（这个字段出现以前写的驱动描述），L0 的 `static.chassis_contract` 会提示补上；写了不认识的版本，档案加载就报错（L0 `static.profile` FAIL）。运动学和限值仍然只来自机器人档案（`kinematics`），里程计能力看驱动描述的 `node.outputs` 有没有 `odom`。约定改到不兼容时才升大版本，生成器和一致性工具同时认新版本；车型包在清单里写它需要的范围（例如用了 `rc` 的包写 `chassis_contract: ">=1.1,<2"`，`docs/INTEGRATION.md` 第 9 节）。

## 输入

| 输入 | 来源（生成的数据流） | 内容 |
|---|---|---|
| `cmd_vel` | `cmd_gate/cmd_vel` | `{"linear":{"x","y","z"},"angular":{"x","y","z"}}`，m/s 和 rad/s，机体系（`base_footprint`）。缺的字段按 0。差速车只用 `linear.x` 和 `angular.z`，其余忽略。安全门已经限过速，底盘节点仍要按自己的上限再限一次（Tracer：v ∈ [0, `max_v`]、\|w\| ≤ `max_w`，不倒车）。收到后退指令时绝不向前开：能倒车的车限到 `-max_v`（阿克曼车限到 `-max_reverse`，见"阿克曼"一节），不倒车的车发 v = 0（L1 的 C3 检查这一条） |
| `arm` | `navcmd/arm` | `{"arm":true}` 请求武装，`{"arm":false}` 撤防。武装前底盘节点自己检查能不能动（Tracer：底盘有反馈、无故障、不在遥控模式、电量够、没有急停），不满足就拒绝，在 `state` 里报理由 |
| `estop` | `navcmd/estop` | `{"estop":bool}`，**电平信号**：`true` 一直有效，直到收到 `false`。急停同时撤防；松开以后仍是撤防，要重新 `arm`。格式不对的 `estop` 消息（空消息、不是 JSON、没有 `estop` 键、值不是布尔）按 `true` 处理：坏的急停消息要让车停，不能被丢掉 |
| `tick` | `dora/timer/millis/20` | 定时器。底盘节点在 tick 里发指令、判断超时、发 `odom` 和 `state` |

## 输出

| 输出 | 内容 |
|---|---|
| `odom`（可选） | 里程计 JSON：`{"header":{"timestamp","seq","frame_id","child_frame_id"},"pose":{"position":{x,y,z},"orientation":{x,y,z,w}},"twist":{"linear":{...},"angular":{...}}}`。坐标系名不要和 Super-LIO 的 `odom` → `base_footprint` 重名（Tracer 用 `wheel_odom` → `wheel_base_footprint`）。现在的数据流不用它，只是留给以后 |
| `state` | `{"armed":bool,"reason":str, ...}`，状态变化时立即发，平时至少每 0.2 s 一次。安全门（`cmd_gate` 的 `chassis` 输入）和黑匣子（`nav_logger`）读它。可以多带字段，比如 Tracer 的 `timestamp`、`mode`、`estop`、`control_mode`、`vehicle_state`、`error_code`、`battery_v`。可选的 `rc`（布尔，和车型无关）见下面。带 `error_code` 时 0 = 没故障（`run.py live preflight` 这样读）；硬件自己的状态码不是这个含义时（比如 Go2 的 100 表示能走），放在别的字段（Go2：`go2_error_code`） |

**`rc`（可选，2026-11-29 加入，约定 1.1）**：`true` = 有人用遥控器接管了底盘（车由遥控器开，导航不能动它），`false` = 没有。驱动按自己硬件的码表换算：Tracer（`tracer_agilex`）是 `control_mode` 3（ugv_sdk 的 `CONTROL_MODE_RC`），Hunter SE（`hunter_v2`）是 `control_mode` 2（实车测得；3 也按遥控），参考车 `ref_ackermann` 是 2。硬件说不清（没有遥控器、没有模式反馈）或还没收到底盘的模式时**不带**这个字段，不要猜。`control_mode` 等原始字段照旧带，它们的含义因车而异；Studio 等上层只认 `rc`，不按某一台车的码表解释 `control_mode`。带了 `rc` 就必须是布尔（L1 `C2.rc_flag`），并且遥控接管时要报 `true`、松开后报回 `false`（L1 `C7.rc_override`）。

`reason` 是一个短词，说明为什么是现在这个状态，比如 `disarm`、`estop`、`rc_override`、`base_fault`、`base_silent`、`upstream_lost`、`arm_refused:<原因>`。安全门在底盘撤防时发取消，理由写成 `chassis:<reason>`，目标续行节点不会再重发这个目标。

## 必须做到

1. **启动时撤防。** 节点启动后只听、不让车动，直到收到显式的 `arm`。节点崩溃重启后（数据流里配 `restart_policy: on-failure`）也是撤防状态。
2. **三种情况下车必须停住：撤防、急停、命令超时。**
   - 命令超时：武装状态下，最新的 `cmd_vel` 比 `cmd_timeout_s`（Tracer 0.5 s）旧，就每个 tick 向硬件发零速度。**`cmd_timeout_s` 不得大于 0.5 s**（安全门 `stale_cmd` 是 0.5 s），一致性测试按 `min(cmd_timeout_s, 0.5)` 判断。
   - 撤防和急停：持续向硬件发零速度；或者像 Tracer 那样，先发 `stop_hold_s`（0.5 s）零速，再把底盘切到不接受运动指令的状态（待机），之后不再发帧。和别的控制源共用运动话题的腿式机器人见下面"腿式机器人"一节。
   - 链路不可靠时（比如 USB-CAN 适配器会把发不出去的帧排队，接回后一起补发），要保证硬件最后收到的是零速度。Tracer 的做法：底盘反馈超过 `link_fresh_s` 没更新就改发零速。
3. **底盘自己撤防时报出来。** 遥控接管、底盘故障、底盘失联等，节点自己转到撤防，并在 `state` 里发 `armed:false` 和理由。这些底盘侧事件要在 **1.0 s** 内发现并撤防，一致性测试按这个上限判断（Tracer：失联按 `base_silent_s` 1.0 s 判断，遥控和故障从 5 Hz 的 0x211 状态帧看到）。安全门在武装满 `chassis_arm_grace_s`（0.5 s）以后看到底盘未武装，就跟着撤防、取消目标。
4. **上游没了就停。** `cmd_vel`、`arm`、`estop` 的来源节点退出或崩溃（Dora 的 InputClosed / NodeFailed）时，武装中的节点按撤防处理。一致性测试从测试驱动节点退出算起，给 **1.0 s** 发现上游断开并撤防（其中包括 Dora 自己送达 InputClosed 的时间），停车之外还核对 `state` 报 `armed:false`。
5. **正常退出前停车。** 收到 Dora 的 Stop、SIGTERM 或 SIGINT 时，武装中的节点先按撤防停车，再退出。
6. **重新武装必须显式。** 任何撤防（包括急停松开、底盘自己撤防、节点重启）之后，都要再收到 `arm` 才能动。

## 腿式机器人

- **急停**的意思是"停止行走、原地站稳"，不是断电机。断电机会让机器人摔倒。
- **杀掉进程不等于停车。** Go2 的运动服务会继续执行最后一条请求，所以底盘节点必须在撤防、急停、命令超时时主动发零速度（或停止指令，比如 Go2 的 StopMove）。机器人一侧有命令超时就用上；没有时（Go2）节点被 SIGKILL 就停不下来，这是剩余风险：写进套件的待确认清单，L4 之前由用户决定接受与否。
- **和别的控制源共用运动话题时**（Go2 的遥控器、App 也发运动请求）：撤防、急停后先发 `stop_hold_s` 的停止指令再静默，算满足第 2 条（持续发会和遥控器、App 抢话题）；武装中命令超时仍然每个 tick 发。机器人能不能站住要在 L4 验证。
- 现在只按差速使用：`linear.y` 不发。

## 阿克曼

前轮转向、不能原地转的车（档案 `kinematics.type: ackermann`）。`cmd_vel` 仍是 (v, w)：控制器已经按最小转弯半径限过曲率，驱动要把它换算成硬件的"速度 + 转向角"，并守下面几条。上面"必须做到"的 6 条（撤防、急停、命令超时、上游没了、退出前停车、显式重新武装）一条不少，规定和差速车一样。

- **换算。** 转向角 δ = atan(L·w / v)，L 是轴距（档案 `kinematics.wheelbase`）。倒车（v < 0）时同一个公式：w / v 是曲率，倒车不改变它的符号，所以同一条弧线倒车和前进的 δ 相同。
- **限幅到最大转向角。** |δ| ≤ `max_steering_angle`（档案 `kinematics.max_steering_angle`），超出的指令把 δ 限到边界，不能把超限的角度发给硬件。L1 的 `C3.steer_capped` 检查这一条。
- **v ≈ 0 时不动。** 阿克曼车原地转不了：|v| 很小（参考驱动取 1e-6 m/s）而 w ≠ 0 时，驱动发零速度，也不要去算 atan(L·w / v)（除以零、NaN）；转向角可以保持不变也可以回零，但车不能动，也不能"往前挪着转"。L1 的 `C3.no_turn_in_place` 发 (0, 0.2) 检查这一条。
- **倒车限到 −`max_reverse`。** v 限在 [−`max_reverse`, `max_v`]（档案 `kinematics.max_reverse` 和 `kinematics.max_linear`，驱动描述的 `config.from_profile` 把它们派生进驱动配置）。`max_reverse` 为 0 的车不倒车，后退指令发 v = 0，不向前开。L1 的 `C3.cmd_capped_neg` 按这个下限检查：反向超限指令到硬件时每一帧 v ≥ −`max_reverse`，并且 v 不向前。
- **转向角的定义由驱动换算。** 档案里的 `max_steering_angle` 是等效单车模型的**中心角**（前轴中点那个虚拟前轮的角度，`tan δ = L / R`，R 是后轴中点的转弯半径）。硬件用的是内轮角、外轮角、方向盘转角、转向电机的编码值或别的量时，由驱动换成中心角再比较、限幅，或把限幅值换成硬件的量，档案和控制器不管硬件的约定。换算的依据（手册公式或实测）写进待确认清单。
- **停车判据只看速度。** 转向执行有延迟，转向角没到位时车已经停下是正常的。撤防、急停、命令超时之后的"停了"（L1 的 C4、C5、C6 等）只看发给硬件的速度为零（或待机），不看转向角。
- **替身报 `steer`。** 替身的 `motion` 事件报 `v` 和 `steer`（前轮转角，rad，中心角），不报 `w`；一致性工具按 `w = v·tan(steer) / 轴距` 换算（只对 `kinematics.type: ackermann` 的车做）。`steer` 报硬件实际收到的转向角，所以替身要把硬件的量换成中心角报出来。字段见 `docs/ROBOT_KIT.md` 的 3c。
- `odom` 照旧可选。`state` 和差速车相同。

## 运动控制权（厂商直控入口和适配器共存时）

厂商集成包里可以同时有两个入口：
- Dora Nav 的底盘适配器（本契约）；
- 厂商直控入口，比如 D1 那样的 Vendor Spec 节点，给 Octos 直接调用厂商功能。

两个入口**不能同时**向底盘发运动命令。规则：

1. **适配器武装期间，直控入口拒绝运动类命令。** 停车类命令（急停、停止）照收，因为它们只会让车更安全。
2. **直控入口持有控制权时，适配器拒绝 `arm`。** `state` 里的 `reason` 报 `arm_refused:vendor_control`，套 L1 C10 的格式。
3. **两者在厂商包里共用一把控制权锁**，比如 D1 的 `controller_guard.py`。谁先拿到谁用，用完要显式释放：适配器在撤防后释放，直控入口在 release_control 后释放。
4. **可选：在 `state` 里加 `control` 字段**，值是 `"nav"` 或 `"vendor"`，表示现在谁持有控制权。导航接口的状态（`docs/NAV_API.md`）会原样带出底盘的 `state`。

**判定**：只有一个入口的包（比如 `agilex-hunter-dora-node`）不受这一节约束。现在还没有自动检查：一致性工具 C10 的 `not_ready` 只认 `no_feedback` 和 `low_battery`。第一个有两个入口的包接入时，给 C10 加一个 `vendor_control` 状态，替身要能模拟"直控入口持有控制权"。

## 和档案的关系

- 底盘节点的配置文件由驱动描述的 `config:` 生成：先取驱动的默认配置，再并入档案的 `chassis.params`，最后写入派生值（比如 Tracer 的 `max_v` / `max_w` 取自 `kinematics.max_linear` / `max_angular`；阿克曼车的驱动描述还派生 `max_reverse`、`wheelbase`、`max_steering_angle`，参考实现 `robots/_drivers/ref_ackermann.yaml`）。
- 底盘要等一条链路起来才能用时（Tracer 的 CAN 口），驱动描述写 `bringup_link_param: <参数名>`，开机脚本就会等 `chassis.params.<参数名>` 这条链路 UP。
- 驱动描述写 `implemented: false` 时，生成器拒绝生成数据流（"not implemented"），但 `--configs-only` 照样生成其他节点的配置。

## 对照表（v1，给驱动作者逐条核对）

"来源"是驱动拿这个值的地方；"检查"是一致性工具里对应的检查编号（L0 静态、L1 用替身、L4 实车，`tools/conformance/README.md`）。"—"表示现在没有自动检查，靠审查和 L4。

| # | 项 | 要求 | 单位 / 时限 | 来源 | 检查 |
|---|---|---|---|---|---|
| 1 | 契约版本 | 驱动描述 `chassis_contract_version: 1` | — | 驱动描述 | L0 `static.chassis_contract`（没写：PASS 并提示；未知：`static.profile` FAIL） |
| 2 | 节点块 | `node.inputs` 有 `cmd_vel`、`arm`、`estop`、`tick`（`dora/timer/millis/20`），`node.outputs` 有 `state`，`odom` 可选 | — | 驱动描述 `node:` | L0 `static.render`（数据流连线）、`static.chassis_contract`（`state`） |
| 3 | 实现状态 | `implemented: true` 才能生成完整数据流 | — | 驱动描述 | L0 `static.drivers_implemented` |
| 4 | 配置 | `gen/chassis.json` = 驱动默认 ← `chassis.params` ← `from_profile` 派生值；`required_params` 必须由档案给 | — | 驱动描述 `config:`、档案 | L0 `static.configs` |
| 5 | `cmd_vel` 照发 | 武装、命令新鲜时把 (v, w) 发给硬件 | m/s、rad/s，机体系；一条新命令 2 个 tick + 0.1 s 内到硬件 | `cmd_gate/cmd_vel` | L1 `C3.cmd_match` |
| 6 | 限速 | v ∈ [−`max_reverse`（不倒车为 0）, `max_v`]，\|w\| ≤ `max_w`；后退指令绝不向前开；负 w 不被镜像 | m/s、rad/s | 档案 `kinematics` → 驱动配置 | L1 `C3.cmd_capped`、`C3.cmd_capped_neg` |
| 7 | 阿克曼换算 | δ = atan(L·w / v)，\|δ\| ≤ `max_steering_angle`（中心角）；\|v\| ≈ 0 时不动；硬件量（内轮角等）由驱动换算 | rad | 档案 `kinematics.wheelbase`、`max_steering_angle` | L1 `C3.steer_capped`、`C3.no_turn_in_place` |
| 8 | 启动撤防 | 启动后只听，直到显式 `arm` | — | — | L1 `C1.boot_disarmed`；崩溃重启后撤防：L1 `C1.restart_disarmed`（第 3 轮：保留驱动描述的 `restart_policy`，武装行驶中 SIGKILL，Dora 重启后必须报 `armed:false`、不动，直到显式 `arm`；驱动描述没有 `restart_policy` 时 SKIP） |
| 9 | `state` | 变化时立即发，平时 ≤ 0.2 s 一次；每条都有布尔 `armed` 和非空 `reason`；带 `error_code` 时 0 = 无故障；可选的 `rc` 带了就是布尔 | ≤ 0.3 s 间隔（含调度余量） | — | L1 `C2.state_rate`、`C2.rc_flag`；`error_code`：L4 `preflight` |
| 10 | 武装前检查 | 底盘没准备好（无反馈、低电量、故障、遥控、急停）时拒绝，`reason` 报 `arm_refused:<原因>` | 0.5 s 内报出 | 底盘反馈 | L1 `C10.not_ready`（替身的 `not_ready` 列表） |
| 11 | 命令超时 | 武装中最新 `cmd_vel` 超过 `cmd_timeout_s`（≤ 0.5 s）就每个 tick 发零速 | 按 min(`cmd_timeout_s`, 0.5) + 2 tick + 0.1 s 判 | 驱动配置 `cmd_timeout_s` | L1 `C4.timeout_zero` |
| 12 | 撤防停车 | `arm:false` 后停住，之后不动、`armed:false` | 2 tick + 0.1 s | `navcmd/arm` | L1 `C5.disarm_stop`、`C11.after_disarm` |
| 13 | 急停 | `estop:true` 停住并撤防；急停中拒绝武装；松开后要显式 `arm` 才动，`arm` 后 0.3 s 内能动 | 2 tick + 0.1 s | `navcmd/estop` | L1 `C6.estop_stop`、`C6.estop_blocks_arm`、`C11.after_estop`、`C6.rearm` |
| 14 | 坏的急停消息 | 空、不是 JSON、没有 `estop` 键、不是布尔：按 `true` | — | — | L1 `C6.estop_malformed_empty`、`_not_json`、`_no_key`、`_not_bool`（武装行驶中各发一次，按 `C6.estop_stop` 判） |
| 15 | 底盘侧事件 | 失联、遥控接管、底盘故障：自己撤防，`reason` 写替身声明的理由；报 `rc` 的驱动在遥控接管期间报 `rc:true`，松开后不再报 `true` | 1.0 s 内发现 + 2 tick + 0.1 s；`rc` 再加 0.3 s | 底盘反馈 | L1 `C7.base_silent`、`C7.rc_override`、`C7.base_fault`、`C11.after_<事件>`（替身的 `events`） |
| 16 | 上游没了 | `cmd_vel`/`arm`/`estop` 的来源退出：按撤防停车，`state` 报 `armed:false` | 1.0 s（含 Dora 送达 InputClosed）+ 2 tick + 0.1 s | Dora InputClosed / NodeFailed | L1 `C8.upstream_lost` |
| 17 | 退出前停车 | Stop、SIGTERM、SIGINT：先按撤防停车再退出，硬件最后收到零速或待机 | — | Dora Stop / 信号 | L1 `C9.stop_zero` |
| 18 | 链路补发 | 链路断了又接回、积压的帧一起补发时，硬件最后收到零速 | 例：反馈超过 `link_fresh_s` 就发零速 | 底盘反馈 | —（审查；L4）。L1 在 vcan 上做不到：断开再接回链路要 root（`ip link set down`），而且积压帧是内核和适配器的行为，替身看不到。相关的 `C7.base_silent` / `C11.after_base_silent` 只覆盖"反馈断了就停、接回后不自己动" |
| 19 | `odom`（可选） | JSON 里程计；坐标系名不和 Super-LIO 的 `odom` → `base_footprint` 重名 | m、四元数 | — | L1 `C2.odom_format`（只在 `node.outputs` 有 `odom` 时）：第 1 轮至少收到一条，每条字段齐全、数值有限、四元数归一，坐标系不是 `odom`、`base_footprint`、`map`，父子不同 |
| 20 | 替身 | 独立进程，stdin/stdout JSON 行；阿克曼报 `steer`（中心角）；至少模拟 `base_silent`，`rc_override`、`base_fault` 除非 `kit.yaml` 有批准的例外 | `ready` 5 s 内 | 驱动描述 `double:` | L0 `static.double`；L1 全部 |
| 21 | 实车 | 只读预检、武装、短距离目标、撤防、急停 | 用户逐步 go | 档案 `kit.yaml` `live` | L4 `run.py live` |



## Optional SDK execution feedback (1.2)

SDK mode requires actual feedback fields on `state`: `source_id`,
`source_timestamp: {value_ns, clock_domain, uncertainty_ns}`, `valid`,
nonnegative `linear_speed_m_s` (measured planar speed magnitude),
`angular_speed_rad_s` (measured yaw-rate magnitude), `fault_clear` and
`local_reset_ready`. The timestamp uint64 fields are decimal strings; the local
clock domain is the Linux boot ID. `local_reset_ready` is provided by the trusted
adapter after any device-required local confirmation, never by an app argument.
Missing fields make SDK execution unavailable; old drivers remain legacy-only.
Commanded zero, `armed:false` and CANCELED do not create stationary evidence.
The gate computes the stationary window from successive source samples, rejecting
stale feedback or gaps, and returns separate start/end source times. Simulation
feedback must identify its simulated origin. Hardware limits and driver watchdog
behavior need separate acceptance tests; the optional fields assert no certification.

## Opt-in execution /2

See [execution_v2 contract](../contracts/execution_v2.md). Registration of the optional schema does not imply a driver implements its capabilities; profiles must explicitly select and validate /2. Legacy ports remain unchanged.
