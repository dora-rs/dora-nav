# 导航接口（上层应用 → Dora Nav）

上层应用（Octos 的 `nav-base-dora-node`、巡检、命令行工具、以后的 Studio）通过这个接口使用 Dora Nav：发目标、取消、急停、查状态。这一层和"底盘契约"（`docs/CHASSIS_CONTRACT.md`，Dora Nav 对底盘）是一对：
- 底盘契约规定 Dora Nav 怎么指挥车；
- 本接口规定别人怎么指挥 Dora Nav。

设计比较和决定见 `docs/superpowers/plans/2026-11-29-m3-nav-api-design.md`。**接口版本：`nav_api` 1.5**（`contracts/versions.yaml`；规则见 `contracts/README.md`）。应答里的 `"v": 1` 是大版本，加可选的命令或字段只升小版本，`"v"` 不变。

## 传输

- **服务端**：`nav_command` 节点（`modules/interface/nav_command/nav_command.py`）。
- **传输**：回环 UDP，只在本机 `127.0.0.1`。每个数据报是一个 JSON 请求，服务端回一个 JSON 应答。没有应答表示结果未知，不能据此认定未送达；运动请求须查原 ID，不使用新 ID 自动重发。
- **两个端口：**

| 端口 | 默认 | 给谁 | 规则 |
|---|---|---|---|
| 操作员端口 | `NAV_COMMAND_PORT`，9998 | 车旁的人和工具（`tools/nav_ctl.py`、`run.py live`、Studio 桥的转发） | 所有命令都收，`arm`、`release` 也收 |
| 应用端口 | `NAV_API_PORT`，9999 | 上层应用 | `arm`、`release` 拒绝（`not_allowed`）。武装和松开急停只留给车旁的人 |

传输和 dora 版本无关：客户端不用 dora，也可以在另一个 dora 版本的数据流里运行。要远程访问，可以走 Studio 桥（Zenoh，有令牌），或者以后加一个外层传输，它们用的是同一份契约。

## 远程传输（Zenoh）

要从别的机器访问，在档案里打开网关：

```yaml
nav_api:
  zenoh:
    listen: [tcp/0.0.0.0:7460]                        # Zenoh 端点；只给本机用就写 tcp/127.0.0.1:7460
    token_file: ~/.config/dora-nav/nav_api_token      # 默认值
    max_goal_per_s: 2                                 # goal + initialpose 的限速（令牌桶，突发 2）
```

渲染后，导航数据流里多一个 `nav_api_zenoh` 节点（`modules/interface/nav_api_zenoh/`）：
- 它在 `navapi/<robot_id>/v1/cmd` 上提供一个 Zenoh queryable：查询的内容是一个 v1 请求加 `"token"`，应答就是 `nav_command` 的 v1 应答；
- 规则仍然只在 `nav_command` 里执行；网关只加网络需要的东西：令牌、限速，以及在网关就拒绝 `arm` / `release`。

| 命令 | 令牌 | 网关自己的拒绝 |
|---|---|---|
| `estop`、`disarm` | 不要 | 无：网络上谁都能让车停下 |
| `goal`、`cancel`、`initialpose`、`status` | 要 | `bad_token`（没带或不对）、`disabled`（车上没有可用的令牌文件）、`rate_limited`（只限 goal 和 initialpose） |
| `arm`、`release` | — | `not_allowed`：网络上永远不开放 |
| 别的、或者超过 1024 字节 | — | `bad_request`（1.5 的 `capabilities` 也在这里：网关还不转发它，只在车上本机问） |

`nav_command` 不应答时，网关回 `unavailable`。

- **令牌**：放在车上的文件里，必须是 600 权限：`( umask 077; mkdir -p ~/.config/dora-nav; head -c 24 /dev/urandom | base64 > ~/.config/dora-nav/nav_api_token )`。把同一个令牌安全地复制到客户端。比较是常数时间的；令牌不会出现在应答或日志里。
- **状态不主动发布。** Zenoh 的订阅没法逐个检查令牌，所以状态只能通过带令牌的 `status` 查询来取，客户端自己轮询。以后要推送，用 Zenoh 自带的访问控制（ACL 加 TLS 或用户名密码）。
- **网络**：令牌在 Zenoh 的 TCP 上是明文的。要跨网段用，就放在 VPN 或 Tailscale 里，或者给 Zenoh 配 TLS。
- **依赖**：车上 dora 守护进程的 Python 要能 `import zenoh`（eclipse-zenoh 1.10.2，和 Studio 桥的 Zenoh 版本相同）。
- **参考客户端**：`tools/nav_api/nav_zenoh_client.py`，方法和本机客户端一样：
  ```bash
  python3 tools/nav_api/nav_zenoh_client.py --connect tcp/<车的地址>:7460 --robot <robot_id> status
  ```
- **一致性检查**：L2 的 N2 在仿真里检查网关：查状态要令牌、`arm` 被拒、带令牌的目标送到 `nav_command`、错误令牌被拒、限速、不带令牌的急停。运行检查的 Python 里没有 Zenoh 时，N2 是 SKIP。

## 请求

每个请求：`{"cmd": <命令>, "id"?: <请求 id>, ...}`。`id` 由客户端给，1–64 个 `[A-Za-z0-9_-]` 字符，应答原样带回。

| 命令 | 参数 | 做什么 | 应用端口的条件 |
|---|---|---|---|
| `goal` | `x`、`y`（m，地图坐标系），`yaw`（rad，可选），`goal_id`（可选，默认等于请求 `id`，再默认自动生成） | 发一个导航目标。新目标会顶掉旧目标，旧目标变成 `CANCELED`（`preempted`） | 安全门已武装、没有急停、安全门状态 2 s 内收到过，否则分别是 `not_armed`、`estop_active`、`gate_unknown` |
| `cancel` | `goal_id`（可选） | 取消当前目标，它变成 `CANCELED`（`user`），车停下，**不撤防**。给了 `goal_id` 时只取消这个目标或它的续发（`<goal_id>-r<n>`）：`goal_id` 经安全门一路带到控制器、规划器和目标续行节点，取消晚到、车已经换成别的目标时，那个目标不受影响 | 给了 `goal_id` 但它不是当前活动目标（也不是它的续发）：`not_active`，什么也不做 |
| `estop` | — | 急停：立即停车并撤防，一直保持到车旁的人 `release` | 永远收 |
| `disarm` | — | 撤防：停车，当前目标变成 `CANCELED`（`disarm`） | 永远收 |
| `status` | — | 查状态，不改变任何东西 | 永远收 |
| `capabilities` | — | 查这个服务端提供什么（1.5，见"能力"一节），不改变任何东西 | 永远收 |
| `initialpose` | `x`、`y`、`yaw` | 给定位一个初始位姿 | 收（它不会让车动） |
| `arm`、`release` | — | 武装 / 松开急停 | **拒绝**：`not_allowed` |

## 应答

```json
{"v": 1, "id": "<请求 id>", "cmd": "<命令>", "result": "ok", "reason": "", "ok": true, ...}
```

- `result`：`ok`、`not_allowed`、`not_armed`、`estop_active`、`gate_unknown`、`not_active` 或 `bad_request`。
- `ok` 等于 `result == "ok"`。操作员端口的应答还带 `outputs`（向数据流发出的消息），兼容以前的 `tools/nav_ctl.py` 和 Studio 桥。
- `goal` 被接受时带上 `goal_id`。
- `status` 的应答带上 `status`（见下节）。
- `capabilities` 的应答带上 `capabilities`（见"能力"一节）。1.4 及更早的 `nav_command` 不认识它，回 `bad_request`。

`ok` 只表示命令送进了数据流，不表示目标已经完成。目标完成与否要看状态。

## 状态

```json
{"robot_id": "hunter", "time": 1795920039.1,
 "goal": {"id": "g2", "state": "ACTIVE", "reason": "", "age_s": 0.4},
 "recent_goals": [{"id": "g2", "state": "ACTIVE", "reason": "", "age_s": 0.4},
                  {"id": "g1", "state": "CANCELED", "reason": "preempted", "age_s": 0.4}],
 "pose": {"x": 0.75, "y": 0.28, "yaw": 0.066, "frame": "map", "age_s": 0.02},
 "localization": {"status": 0, "reason": "ok", "age_s": 0.05},
 "gate": {"armed": true, "estop": false, "reason": "ok", "age_s": 0.03},
 "chassis": {"armed": true, "reason": "armed", "age_s": 0.04, "...": "the driver's own state fields"},
 "stale": []}
```

- `goal`：最近一个目标，状态是 `ACTIVE`、`SUCCEEDED`、`ABORTED` 或 `CANCELED`，后面三种是终态，带 reason（比如 `no_path`、`no_progress`、`preempted`、`user`、`disarm`、`estop`、`chassis:<理由>`）。还没有目标时是 `null`。
- `recent_goals`：最近 8 个目标各自的最新状态，新的在前（`goal` 就是第一个）。新目标顶掉旧目标时，控制器同时发出旧目标的 `CANCELED`（`preempted`）和新目标的 `ACTIVE`，`goal` 只剩新目标；旧目标的结局在这里还查得到。等某个目标结束（`tools/nav_api/nav_client.py` 的 `wait_goal`）就按 id 在这里找，目标续发的 `<id>-r<n>` 算同一个目标，取最新的一条。
- 目标 id：`goal_id` 也可以以 `-r<数字>` 结尾（比如 `dock-r2`），按它自己的 id 取消和等待都没问题；只是 `cancel` 给 `dock` 时，`dock-r2` 会被当成 `dock` 的续发一起取消。
- `pose`：地图坐标系下的位姿（`pose_fuser/map_base`）。
- `localization`：`loc_trust` 的状态，0 表示可信。
- `gate`：安全门是否武装、是否急停。
- `chassis`：底盘驱动的 `state`，字段照底盘契约（`armed`、`reason`，以及驱动自己加的字段）。
- `age_s`：这部分数据距离上次收到过了多久。超过 2 s 或者从没收到过的部分，名字会列在 `stale` 里，它的值是最后一次收到的（没收到过就是 `null`）。
- **流程不同，状态里有的部分也不同**：定位流程里没有安全门、底盘和目标，这三项就是 `null`，也会列在 `stale` 里。

## 能力

`capabilities`（1.5 起）是只读的：两个端口一样回答，和安全门的状态无关，执行模式（下面 nav-exec）里操作员端口也收。客户端启动时问一次，就知道这台车的导航接口提供什么。形状和机械臂接口 `arm_api` 1.0 的 `capabilities` 一致（`api`、`version`、`robot`、`instance_id`、一个配置哈希、`resources`、`commands`、`limits`、`frames`、`units`、`ports`）。

```json
{"api": "nav_api", "version": "1.5", "robot": "hunter",
 "instance_id": "1e04c6eb-0c34-472c-8352-97554bff09df",
 "config_sha256": "<64 个小写十六进制>",
 "resources": ["base"],
 "commands": {"goal": {"ports": ["app", "operator"],
                       "params": {"x": "number, m, map frame, required", "...": "..."}},
              "arm": {"ports": ["operator"], "params": {}}, "...": "..."},
 "limits": {"max_linear": 0.15, "max_angular": 0.1472, "max_reverse": 0.1, "reverse": true},
 "frames": ["map"],
 "units": {"position": "m", "angle": "rad", "linear_speed": "m/s", "angular_speed": "rad/s"},
 "ports": {"operator": 9998, "app": 9999},
 "rc": true}
```

- `robot`：`NAV_ROBOT_ID`，没设就是 `null`。`resources`：导航只管底盘，永远是 `["base"]`。`frames`：目标和位姿的坐标系，`["map"]`。
- `commands`：这次运行**实际收**的每个命令，带收它的端口和每个参数的一句话说明。应用端口关掉（`NAV_API_PORT=off`）时只剩 `["operator"]`。执行模式只列 `status`、`disarm`、`estop`、`capabilities`；有定位重置序列（`NAV_SOURCE_CONFIG`）时 `initialpose` 只在操作员端口，还要带 `request_ref`：对象 `{source_id, source_instance, seq}`，来源须是重置策略里绑定的生产者，`seq` 是十进制 uint64 字符串，按生产者严格递增。
- `limits`：机器人档案 `kinematics` 的 `max_linear`（m/s）、`max_angular`（rad/s）、`max_reverse`（m/s，0 = 不倒车）和由它得出的 `reverse`。值来自 `NAV_CAPABILITIES_CONFIG` 指向的 JSON 文件 `{"limits": {"max_linear", "max_angular", "max_reverse"}}`；没设这个变量时四项都是 `null`（未知，不猜）。文件写错（多了或少了键、重复键、不是有限数、`max_linear` 或 `max_angular` 不大于 0、`max_reverse` 小于 0 或大于 `max_linear`），节点在绑定端口之前就报错退出：报错的限值比没有更糟。限值只是告诉客户端，执行仍由安全门和底盘按档案限。现在的生成器还不写这个变量（见 `contracts/CHANGELOG.md` 1.5）。
- `ports`：两个端口号；`app` 在应用端口关掉时是 `null`。
- **`instance_id`**：节点启动时生成一次的随机 UUID（版本 4），这次运行的每个 `capabilities` 应答（以及 nav-exec/2 的 `describe`）都一样。客户端看到它变了，就知道 `nav_command` 重启了。
- **`config_sha256`**：下面这些字段组成的对象的规范 JSON 的 SHA-256（小写十六进制）：`robot`、`resources`、`commands`、`limits`、`frames`、`units`。配置不变时重启前后一样，变了就不一样；端口号、`instance_id` 和 `rc` 不算在里面。规范 JSON：键排序，分隔符 `","`、`":"` 不带空格，保留非 ASCII 字符，UTF-8；限值都是浮点数（`0.0`，不是 `0`）。
- `rc`：底盘驱动报不报遥控接管（底盘契约 1.1 的可选 `rc`）：收到过一次布尔的 `rc` 以后是 `true`；有底盘状态但都不带 `rc` 是 `false`；还没收到底盘状态是 `null`。这是观察到的，不是配置，所以不在哈希里。

## 时限（L2 检查 N1 按这些判）

| 项 | 时限 |
|---|---|
| 应答 | 收到请求后 0.5 s 内 |
| `cancel` 以后目标变成 `CANCELED`（`user`），状态反映出来 | 1.0 s |
| `estop` 以后状态里 `gate.estop` 为真 | 1.0 s |
| 状态的各部分 | 每部分至少每 2 s 更新一次，否则标为陈旧 |

## 运动控制权

Dora Nav 是导航时唯一给底盘发运动命令的：路径经过安全门 `cmd_gate`，再到底盘适配器。厂商包里如果另有直控入口（比如 D1 那样的 Vendor Spec 节点），它和底盘适配器**不能同时**控制底盘：
- 适配器武装期间，直控入口拒绝运动类命令；
- 直控入口拿着控制权时，适配器拒绝 `arm`，报 `arm_refused:vendor_control`。

两者在厂商包里共用一个控制权锁，见 `docs/CHASSIS_CONTRACT.md`"运动控制权"一节。导航接口不直接给底盘发速度（v1 没有 `set_velocity`）；要手动开车，用厂商的直控入口，并遵守上面的规则。

## 版本

本文是 1.5（`contracts/versions.yaml` 的 `nav_api`）。只加字段、加命令，不改原有的含义时升小版本（1.5 加了 `capabilities`，仍是 v1）；改了含义、删了命令或字段要升大版本（2.0，v2）。应答里的 `"v": 1` 是大版本号。车型包和上层应用按 `contracts/README.md` 的规则声明它需要的范围。

## SDK execution extension: nav-exec/1

The private execution extension is native Nav API plumbing, not an AIEP wire
implementation or a robot driver. The SDK gateway translates its shared model
into this interface. Ordinary navigation profiles retain the existing API.

An execution profile supplies `NAV_EXECUTION_CONFIG`, a local JSON file with
`robot_id`, `resource`, `port` (loopback UDP), `token`, and `max_goals` (1–4096).
The node creates a fresh backend instance ID on startup, reads the host boot ID,
and starts without execution authority. Its `execution_control` bind message
does not arm anything. The profile must wire the matching gate control/state
contract; without a gate acknowledgement admission stays disabled. The SDK
the optional gate execution configuration and matching control/reply ports are required.
Enabling this environment variable on an old dataflow is unsupported.

A private request has exactly `v="nav-exec/1"`, `id`, `token`, `op`, and `params`.
Credentials never appear in outputs, error replies, or logs. Duplicate JSON keys,
non-finite numbers, extra envelope fields and oversized datagrams are rejected.
The node processes at most 64 private datagrams per tick. An application cannot
submit a gate acknowledgement through this interface.

Since nav_api 1.2, the production SDK provider includes `_backend_instance` in
`params` for every operation after discovery. Nav removes this routing guard
only after matching the current process instance, before any read or mutation.
A stale instance is rejected, including delayed reset and evidence requests.
Direct local diagnostic calls may omit the guard; they must never be used as
an SDK execution provider. This is separate from the goal execution metadata.

| Operation | Parameters | Result |
|---|---|---|
| `describe` | `{}` | Current instance/boot/resource/epoch, admission state, capacity, implemented operations |
| `dispatch` | `{goal}` | Backend goal snapshot; record precedes dataflow emission |
| `lookup` | `{goal_id}` | Recorded phase or explicit `phase: null` for unknown |
| `cancel` | `{goal_id, backend_instance, control_epoch}` | Current snapshot; emits only a scoped cancellation |

A goal contains `id`, `source="sdk"`, `frame="map"`, finite `x,y`, optional
`yaw` (metres/radians), and `execution`. The execution object contains
`robot_id, resource, task_id, backend_goal_id, backend_instance, control_epoch,
boot_id, hard_deadline_ns, limits`. Goal `id` equals `backend_goal_id`.
`control_epoch` and `hard_deadline_ns` are canonical decimal uint64 strings;
limits are finite nonnegative `linear_speed_m_s` and `angular_speed_rad_s`.
No source timestamp is fabricated by this translation.

Same ID and same content returns the recorded result without re-emission;
changed content is rejected. Duplicate deliveries also cannot reset either
planner or the tracker. Execution metadata travels with paths, velocity outputs,
status and scoped cancels. SDK IDs are opaque: a suffix such as `-r2` is not a
recovery family. A cancel for one goal must not affect a successor.

Since nav_api 1.3, backend snapshots have optional `result` (null when absent).
A succeeded RPP goal snapshots `goal` (map x/y and requested yaw, or null),
`final_pose` (map x/y/yaw with the actual pose source_id and source_timestamp),
`tolerance` (configured position_m and yaw_rad), `completed_at` (local monotonic
source-time object with boot ID) and `basis="dora-nav/rpp-controller"`.
All source-time uint64 fields use decimal strings. Omitting goal yaw imposes no
final-heading requirement. The ingress copies this result when accepting the
terminal status; subsequent poses/goals cannot rewrite it. Missing source metadata
leaves result absent; the SDK does not substitute a later read_state or claim a
proven arrival. Task outcome and independently measured physical stop stay separate.

The ingress journal retains history for the whole backend instance and refuses
new goals at capacity. It never silently deletes dedup records to admit another
motion. Restart creates a new instance and requires a freshly initialized
backend/dataflow; old-instance requests are refused. The gateway remains the
durable task authority. Losing an emission/reply is an unknown delivery outcome,
not proof of non-execution and not permission to resend with another ID.

In execution mode the old app port is disabled. The operator port permits
status, disarm, estop and (since 1.5) the read-only capabilities; direct goals, initial poses, arm/release and unscoped
cancels must not bypass the execution authority. A task terminal phase or a
cancellation acknowledgement is not physical stopped evidence. Lease, retirement,
revocation and reset acknowledgements remain distinct from feedback; these
additional operations use the trusted gate channel described below.

Software validation uses `tools/sdk/build_contract_tests.sh` with an explicitly
verified `DORA_ROOT`. It builds actual node executables and the gate/planner/
tracker core tests. `execution_chain_probe` is a test-only process with an
in-memory map, no Dora context and no driver. The Python test sends real
nav_command outputs through this process to check cancellation identity across
the gate, planner and tracker. None of this is physical-stop acceptance evidence.


### SDK gate control and source evidence

The private endpoint additionally supports `renew` (the full 11-field renewal),
`retire` (the nine-field execution context), `revoke` (`control_epoch`),
`rearm` (`expected_epoch,new_epoch,reason`), `state` and `evidence` (empty parameters).
Renewal adds canonical uint64 `sequence` and `valid_until_ns` to the goal context.
The relay does not reply successfully on emission: it waits for the gate's
correlated acknowledgement. Its queue and response wait are explicitly bounded;
`gate_result_unknown` is not a denial or a fence receipt. The gate's control
channel cannot be wired from a tracker; `static.safety_wiring` checks both
`nav.execution_control/v1` and `nav.execution_reply/v1` directions.

The gate binds one backend instance per process lifetime and starts unarmed.
Its own timer enforces `min(hard_deadline, valid_until, received_renewal + lease)`;
commands never extend that deadline. Same/lower sequence, larger budget or caps,
wrong boot/instance/epoch, overlapping goals and retired targets are rejected.
Expired authority latches off and cannot be renewed back to life. Per-task
retirement fences only that goal; resource revoke/fault/expiry requires an
explicit reset. Reset checks fresh source localization, a stationary feedback
window after fencing, fault clearance, local reset readiness and epoch transition.
It does not issue motion or claim a hardware emergency-stop reset.

`cmd_gate.json.execution` is opt-in and requires all scope, lease, source-age,
stationary-window, speed-threshold, speed-cap, source identity and capacity fields.
The gate reads the Linux boot ID at startup and uses absolute `CLOCK_MONOTONIC`
nanoseconds. A configured mismatching boot ID is an error. The profile overlay
renderer `render_execution_configs` requires explicit parameters and
`goal_resume.max_resumes=0`; historical robot profiles are not implicitly enabled.
The test overlay is `tests/sdk_execution/profile.yaml`, with simulation-only values.

Localization and chassis producers must supply `source_id`, `source_timestamp`
(`value_ns`, `clock_domain`, `uncertainty_ns`) and boolean `valid`. The clock domain
must equal this host boot ID in this local milestone. External clock conversion
belongs to a validated producer/adapter; no receive-time substitution is made.
Missing, future, uncertain beyond the age bound, invalid or stale samples deny
execution. A source timestamp is preserved through the relay, never synthesized
by nav_command. The existing legacy status cache's receipt-age flag remains a
UI diagnostic; it is not execution evidence. Hardware producer mappings and
watchdogs still require device-specific validation.

SDK integration applies `wire_execution_ports` explicitly to the assembled graph.
It registers both control types and runs the existing safety check before and
after wiring; the historical catalog and rendered robot graphs remain unchanged.

`read_state {}` returns raw trusted `sources` (pose/localization/chassis) plus
last observed gate state. Each source retains its original payload under `value`
and separate `received_at_ns`. Missing source stamps stay missing. Consumers
must validate origin, domain, uncertainty and age; the legacy cache's receive-age
flag is not reused as evidence. This read does not mint a gate acknowledgement.

The execution gate brackets a CLOCK_BOOTTIME read with CLOCK_MONOTONIC reads.
A discontinuity in their offset latches the gate before another command can pass,
invalidates previous source evidence and refuses renewal. Recovery needs fresh
post-discontinuity localization/chassis evidence and an authorized epoch reset.
This is a software fault-injection-tested defense; deployment still requires
no suspend during operation and separately verified driver watchdogs.

## Opt-in execution /2

See [execution_v2 contract](../contracts/execution_v2.md). Registration of the optional schema does not imply a driver implements its capabilities; profiles must explicitly select and validate /2. Legacy ports remain unchanged.

Since nav_api 1.5 the /2 `describe` value also carries `api_capabilities`: the same object as the operator port's
`capabilities` reply (same `instance_id`, observed `rc`). It is optional and additive. The existing `capabilities`
list of execution capability names keeps its meaning, and a provider must not require the new block.
