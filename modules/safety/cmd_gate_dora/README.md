# cmd_gate_dora

底盘前的最后一道门：速度指令只有在“已武装、没急停、定位可信、指令新鲜”时才放行，并按档案生成的限速限幅、默认不倒车（配置带 `min_vx` 时才倒车：阿克曼车，或写了 `max_reverse` 的差速车，见下）；定位连续丢失 2 s 时取消当前目标一次。逻辑 `GateLogic` 是 superlio_stack `superlio_nav/gate.py` 的逐行移植（Apache-2.0），ROS 版 21 条 pytest 用例 + M3 留下的 2 条“跳变 → 经安全门取消目标”交叉用例都移植成了 GoogleTest。

## 判断顺序

`estop`（急停）→ `disarmed`（未武装）→ `no_status` / `stale_status`（定位状态没有或超过 0.5 s）→ `not_localized`（状态不是 0）→ `no_cmd` / `stale_cmd`（指令没有或超过 0.5 s）→ `ok`（限速后放行）。除了 `ok`，输出都是零速。

Dora 版比 ROS 版多的（`GateNodeCore`，设计 §4.5）：开机**未武装**，输出恒为零，直到收到 `arm`；急停同时撤防，松开急停后仍是 `disarmed`，要再 `arm`；急停期间的 `arm` 不理。每 50 ms 由定时器判一次，所以**所有输入都停了也会在 0.5 s 内变零速**（loc_trust 沉默时由这里兜底，M3 终审 I4）。取消是一条消息（没有“服务未就绪”）。

**撤防即取消目标（Plan 7 M5b）：**
- 每次武装→撤防的跳变都会在下一个 tick 发一次取消，带理由：
  - `disarm`：撤防；
  - `estop`：急停；
  - `chassis:<底盘理由>`：底盘撤防。
- 仍处于撤防状态时，0.2 s 后把这条取消再补发一次（终审 I1）：撤防那一刻如果目标续行节点的重发正在路上，补发的取消会把它取消掉。期间重新武装就不补发。
- 已撤防时再撤防、急停，不再发。
- 同一 tick 里的丢定位取消合并成这一条。
- 接了可选输入 `chassis`（底盘节点的 `state`）时：武装满 0.5 s 后，底盘报告未武装（遥控接管、故障、失联、上游故障、武装被拒、节点重启），安全门跟着撤防。
- 重新武装后车不动，等新目标。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `cmd_vel` | 输入 | 控制器的 `{"linear":{"x","y"?},"angular":{"z"}}`（`y` 可不写，按 `max_vy` 限幅） |
| `status` | 输入 | loc_trust_dora 的 `{"status":0\|2,...}`（0 = 可信） |
| `estop` | 输入 | `{"estop":bool}`，电平：`true` 锁住直到收到 `false`，并撤防 |
| `arm` | 输入 | `{"arm":bool}` |
| `chassis` | 输入（可选） | 底盘节点的 `state`：`{"armed":bool,"reason",...}` |
| `tick` | 输入 | `dora/timer/millis/50` |
| `cmd_vel` | 输出 | 每个 tick 都发（含零速） |
| `state` | 输出 | `{"timestamp","reason","armed","estop"}`，变化时 + 每秒一次 |
| `cancel` | 输出 | `{"timestamp","reason"}`：`loc_lost` 每次丢失只发一次；`disarm` / `estop` / `chassis:<理由>` 每次撤防发一次，仍撤防时 0.2 s 后补发一次 |

## 参数

`argv[1]` = JSON（默认 `config/cmd_gate_default.json`，不含限速；车上用的 `apps/<apps_dir>/gen/cmd_gate.json` 由机器人档案生成，限速取自 `kinematics`，见 `docs/ROBOT_PROFILE.md`）：`stale_cmd_s` 0.5、`stale_status_s` 0.5、`cancel_after_s` 2.0、`max_vx` 0.2、`max_wz` 0.6（≤ 0、null 或不写 = 不限）、`min_vx`（可选，≤ 0 的数才读入，如 -0.2：倒车下限，vx 夹在 [min_vx, max_vx]；不写或正数 = 不倒车，阿克曼车的生成配置带它，差速车只在档案写了 `max_reverse` > 0 时带；需同时有 `max_vx`）、`max_vy`（可选，≥ 0，默认 0：输出的 `vy` 恒为 0；> 0 时 vy 夹在 [−max_vy, max_vy]，和别的限速无关；负数或非数字时节点拒绝启动；生成器不写它，计划 4 收尾 W7）、`chassis_arm_grace_s` 0.5（武装后多久才相信底盘的"未武装"）。来源：superlio_bringup `nav_tracer_map.launch.py`。时间用本节点的单调时钟（收到时间，同 ROS 节点）。

## 测试

`ctest --test-dir build -R "GateLogic|GateWith|GateNodeCore"`（交叉用例在编译了 loc_trust_dora 时才有）。
