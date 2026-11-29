# loc_trust_dora

一个“定位能不能信”的状态（0 = 可信，2 = 不可信 + 原因），给安全门、自动重定位和巡检桥用；同时判断 Super-LIO 里程计是否健康。逻辑是 superlio_stack `superlio_nav` 的 `LocTrust` / `LioHealth` 逐行移植（Apache-2.0），ROS 版 pytest 用例逐条移植成 GoogleTest（28 + 10 条）。

## 判断什么（顺序同 ROS 版）

`no_initialpose`（还没有初始位姿）→ `lio:<code>`（里程计不健康：断了、跳了、点云断了）→ `stale`（输入过期）→ `mcl_status`（hdl 这一帧没配准上）→ `low_match`（最近 10 帧里配准好的比例 < `min_match_ratio`）→ `large_std`（hdl UKF 标准差过大）→ `jump`（map→odom 在机器人位置处跳了 > 15 cm / 4°，转向时偏航放宽到 7°，保持 3 s）→ `converging`（新初始位姿或跳变之后，map→odom 还没稳定 2 s）→ `ok`。

hdl 信号的映射（`HdlSignals`）：位姿 `status` 不是 `CORRECTED` → mcl_status 2；匹配率 = 最近 `match_window_n` 帧里“CORRECTED 且 fitness ≤ `max_fitness`”的比例；`std_xy` / `std_yaw_deg` 直接用 hdl 位姿里的 UKF 标准差。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `initialpose` | 输入 | loc_refine_dora 或人工给的初始位姿（每次都重新进入“收敛中”） |
| `odom` | 输入 | super_lio_dora/odom：LioHealth 的输入；每条 odom 判一次并输出 |
| `cloud` | 输入 | 任一点云（只看时间戳，判断点云是否断了；Tracer 用 `super_lio/cloud_body`） |
| `map_pose` | 输入 | hdl 位姿（`status`、`fitness`、`std_xy`、`std_yaw_deg`） |
| `map_odom` | 输入 | pose_fuser 的 map→odom |
| `status` | 输出 | `{"timestamp","status","reason","lio":{"status","reason"}}` |

## 参数

`argv[1]` = JSON（默认 `config/loc_trust_default.json`；车上用的 `apps/<apps_dir>/gen/loc_trust.json` 由机器人档案生成，见 `docs/ROBOT_PROFILE.md`）：`trust`（LocTrust 参数，名字和默认值同 ROS 版）、`lio_health`（`require_scan` 同 ROS 节点为 true）、`hdl`（`max_fitness`、`match_window_n`）。Tracer 的阈值由三个车库包 + 故障注入标定（Plan 7 M3 验证文档）。

## 测试

`ctest --test-dir build -R "LocTrust|LioHealth|HdlSignals"`。没移植的 3 条 ROS 用例：两条和安全门 GateLogic 一起测的（Plan 7 M4 在 cmd_gate_dora 里移植了：`GateWithLocTrust` / `GateWithLioHealth`）、一条检查 ROS 话题名的。
