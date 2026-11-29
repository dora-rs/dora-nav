# goal_resume_dora

导航目标的入口，也负责“丢定位后续行”：所有目标都经它转发给规划和控制；用户下的目标如果在定位丢失期间被安全门取消，等重定位完成（loc_refine `TRACKING`、loc_trust 可信满 1 s）后自动重发，最多 2 次。逻辑 `ResumeLogic` 是 superlio_stack `superlio_nav/goal_resume.py` 的逐行移植（Apache-2.0），13 条 pytest 用例 + 节点端到端用例都已移植。

## 规则（同 ROS 版）

- 记住 `source == "user"` 的目标；其他来源（如巡检桥 `bridge`）当“外来目标”，并忘掉记住的目标（ORS 自己重试）。
- 目标在定位可信时结束（用户取消、规划失败）、成功、被新目标替换 → 忘掉。
- 只有丢失 ≥ 1.5 s 时的取消 / 中止才算“丢定位造成的”，进入待续行；120 s 内没恢复就放弃。
- 丢失后必须见过 `RELOCALIZING` / `CONVERGING`，且现在 `TRACKING`、可信满 1 s，才重发。
- 超过 1 s 没收到 loc_trust 状态 = 不可信，丢失从最后一次收到状态算起（Dora 里 loc_trust 所有输入停了会沉默；安全门在最后状态后 0.5 + 2.0 s 取消，这样续行不受定时器相位影响）。

**Plan 7 M5b（撤防即取消）：** 安全门的取消理由不是 `loc_lost` 时（`disarm`、`estop`、`chassis:<理由>`），忘掉当前目标，包括正在等着重发的那个，所以重新武装后不会续行。`loc_lost` 的取消照旧走续行。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `goal` | 输入 | `{"id"?,"source"?,"x","y","yaw"?}`；缺 `id` 编 `g<n>`，缺 `source` 当 `user` |
| `goal_status` | 输入 | 控制器的 `{"id","state":"ACTIVE"\|"SUCCEEDED"\|"ABORTED"\|"CANCELED",...}` |
| `trust` | 输入 | loc_trust_dora 的 `status` |
| `refine_state` | 输入 | loc_refine_dora 的 `state`（取第一个词） |
| `gate_cancel` | 输入 | 安全门的 `cancel`：`{"timestamp","reason"}` |
| `tick` | 输入 | `dora/timer/millis/100` |
| `goal` | 输出 | 转发的目标和重发的目标（`source` `"resume"`，`id` `<原 id>-r<n>`） |

## 参数

`argv[1]` = JSON（默认 `config/goal_resume_default.json`；车上用的 `apps/<apps_dir>/gen/goal_resume.json` 由机器人档案生成，见 `docs/ROBOT_PROFILE.md`）：`max_resumes` 2、`settle_s` 1.0、`min_loss_s` 1.5、`pending_timeout_s` 120、`trust_stale_s` 1.0（同 ROS 节点默认和 Tracer launch）。

## 测试

`ctest --test-dir build -R "ResumeLogic|ResumeNodeCore"`。
