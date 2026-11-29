# nav_command

人发命令进导航数据流的入口（Plan 7 M5；设计 §4.5：武装只能来自人）。只在本机回环地址 `127.0.0.1:${NAV_COMMAND_PORT:-9998}` 收 UDP，车外的机器发不进来。配套命令行工具 `tools/nav_ctl.py`。生成的数据流里，端口来自档案的 `nav_api.operator_port` / `app_port`（默认 9998 / 9999 时不写环境变量），Studio 桥 `bridge.json` 的 `cmd.forward` 用同一个值。

| 数据报 `{"cmd":...}` | 输出 | 内容 |
|---|---|---|
| `arm` / `disarm` | `arm` | `{"arm":true/false}`（同时接安全门和底盘） |
| `estop` / `release` | `estop` | `{"estop":true/false}`（急停也会撤防，松开后要重新武装） |
| `goal` + `x`、`y`、可选 `yaw`（弧度）、`id` | `goal` | `{"id","source":"user","x","y","yaw"?}`（接 goal_resume） |
| `initialpose` + `x`、`y`、`yaw` | `initialpose` | `{"header":{"timestamp","frame_id":"map"},"pose":{...},"source":"manual"}`（接 loc_refine、hdl、loc_trust 的 `manual_initialpose`） |

每个 `tick`（100 ms）把收到的命令转成输出：
- 输出发出后给发送方回一个数据报 `{"ok":true,"outputs":[...]}`；坏消息丢弃、计数，回 `{"ok":false,"outputs":[]}`。
- 解析不会抛异常，什么数据报都弄不死这个节点：超长数字、深层嵌套也一样。
- 数据流里配了 `restart_policy: on-failure`。这个节点一崩，底盘节点收到 NodeFailed 就撤防。

`tools/nav_ctl.py`（旧名 `tools/tracer_ctl.py` 仍可用，转发到它）等回复（`--timeout`，默认 1 s）：
- 有回复：打印 `ok`，退出码 0。
- 被拒：打印 `REJECTED`，退出码 1。
- 没有回复：打印 `NOT CONFIRMED`，退出码 2。急停 / 撤防没确认时会提示用遥控器停车。

```bash
tools/nav_ctl.py arm
tools/nav_ctl.py goal 1.5 1.5 0 --id Q           # x y 朝向（度）
tools/nav_ctl.py initialpose 0.5 0 30            # 人工 / 故障注入的初始位姿
tools/nav_ctl.py estop ; tools/nav_ctl.py release ; tools/nav_ctl.py disarm
```

测试：`~/dora-lab/.venv/bin/python -m pytest modules/interface/nav_command/test -q`。
