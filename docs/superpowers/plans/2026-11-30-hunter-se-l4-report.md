# Hunter SE 实车 L4 报告（2026-11-30）

车：AgileX Hunter SE（阿克曼，CAN AgileX V2），RoboSense Helios-16P，WitMotion HWT9073-485，Jetson AGX Xavier（容器 `dora-nav-dev:22.04`，dora 1.1.0，无 ROS）。档案 `robots/hunter_se`，场地 `area_3p2x4p6_20261127`（3.2 × 4.6 m，四周有墙，地面坡 1.37°），转弯半径 2.04 m。所有实车步骤都是用户在场、遥控器在手、每一步说 go。

## 结论

- **导航能力：** 最终版本 `1df5cae`（报告记录在 `131b7fe`）连续两轮跑完 D（掉头）→ C（转 90°）→ B（侧移、贴左墙），6 个目标全部 SUCCEEDED，到点误差 3.8–8.0 cm、1.3–7.6°（容差 10 cm、11.5°）；没有碰撞停车，没有 `no_progress`。
- **L4 判定：** `run.py live report` 给出 **L2**：L4.trust / refine / chassis / arm / goal / disarm 都 PASS，**L4.estop、L4.release 还没在实车上跑过**（SKIP）。下次上车补这两步（车撤防、静止，约 2 分钟），重跑 `live report` 才能写 `claims: 4`。
- 机器报告：`work/hunter_car/live/report_l4.json`（L2 检查 67 PASS 在同一目录 `report.json`；实车结果 `live.json`）。报告提示"L4 结果早于检查报告"，因为 L2 是收尾后补跑的，代码没有变化（`131b7fe` 只在 `1df5cae` 上加了文档）。

## 各次实车会话（`live.json` 的 L4.goal，误差是到达后 map_base 的平均）

| 会话 | 版本 | 目标 | 结果 |
|---|---|---|---|
| 1：11-28（计划 4 前） | `hunter_v2` 首版 | A′ 直行 0.9 m | PASS，4.8 s，9.4 cm、4.8° |
| | | C 转 90° | 先 ABORTED `final_heading`（转向按中心角发）；改为内侧轮角后 PASS，38.2 s，8.9 cm、4.3° |
| | | B 侧移 | PASS，11.0 s，7.0 cm、4.7° |
| | | D 掉头 | 两次 FAIL：60 s 超时停在 −99°；120 s 时限下 99 s `final_heading` 停在 −127° |
| 2：11-29 晚 | `db066e4`（换向点重规划等） | A′、B | PASS（5.1 s、19.3 s） |
| | | C | 三次 ABORTED `no_progress`：雷达看到车尾自身（每帧 1–6 点在停车区） |
| 3：11-30 早 | `d71f832`（雷达升到 0.799 m、自过滤 0.05 m） | **D 掉头** | **PASS，75.5 s，6.2 cm、5.0°**（第一次） |
| | | C | PASS，34.8 s，3.8 cm、6.9° |
| | | B | ABORTED `no_progress`：贴墙时换向点重规划 `start_in_lethal` |
| 4：11-30 晚，第一轮 | `1df5cae`（起点脱困、`carrot_extend`） | D | PASS，86.2 s，5.5 cm、1.3° |
| | | C | PASS，33.3 s，4.7 cm、7.6° |
| | | B | PASS，60.7 s，6.9 cm、4.8° |
| 4：第二轮 | 同上 | D | PASS，87.9 s，3.8 cm、5.3° |
| | | C | PASS，35.9 s，5.5 cm、5.0° |
| | | B | PASS，54.8 s，8.0 cm、4.0° |

会话 1 里另有几次 FAIL 属于调试（车架高时 `start_in_lethal`、底盘不在 CAN 模式、用户遥控接管）。

## 每次失败的原因和修复

| 问题 | 原因 | 修复（都先在仿真里复现、验收） |
|---|---|---|
| 掉头 D 做不完（会话 1） | 进度检查不认多点掉头；短段转不出朝向；换向点附近来回 | `pure_pursuit`：朝向进展算进度、换向点锁存、实测静止计停顿、换向点从当前位姿重规划、`final_heading` 有限次重规划；Hunter `change_penalty` 3；时限按规划算。仿真 D 0/8 → 8/8 |
| C 卡住（会话 2） | 前置雷达看到车尾自身的结构（离后轴 0.16 m，过了 0.15 m 的距离过滤） | 雷达升到顶层（0.799 m，按点云拟合）；`obstacles.self_filter_margin` 0.05（cloud_to_scan 和控制器都过滤车体外廓内的点）。仿真加车尾自身点：C 0/3 → 8/8 |
| B 贴墙卡住（会话 3） | 跟踪误差把车推进规划器的外扩余量，重规划报 `start_in_lethal` | Hybrid-A* 起点脱困：停车区外廓还空着时，开头 1 m 内允许离开余量。仿真 0/3 → 8/8 |
| 近目标短动作来回（仿真发现） | 段末前视点太近，定位误差让曲率左右跳 | `carrot_extend`：前视点越过段末沿路径方向延长（Nav2 RPP 做法）。仿真 5/8 → 8/8 |

所有修复只对阿克曼车生效，Tracer 的生成结果逐字节不变；最终回归 ctest 521/521、pytest 1427、selftest 25/25、Tracer / Hunter / ref_ackermann L2 65 / 67 / 67 PASS。仿真的逼真度（执行器延迟、起步延迟、转向速率、位姿漂移、车尾自身点）按会话 1–2 的实车日志标定，见 `docs/superpowers/plans/2026-11-29-uturn.md`。

## 其他实车验证过的项

- **遥控：** 遥控模式下 arm 被拒（`arm_refused:rc_mode`）；行驶中接管，同一个 20 ms 周期内撤防（`rc_override`），车走约 0.17 m（11-28）。`rc` 标志端到端到 Studio 只在 vcan0 上验证过，实车上 Studio 显示 RC 还没看过。
- **导航接口 v1：** 应用端口发目标、取消 → 0.30 s 内 CANCELED（user），仍武装，再撤防（11-29）。
- **定位：** 全局重定位收敛 120 s（会话 2，最后手给标记初始位姿）、48 s、12 s（会话 3、4，自己收敛）；起点读数比标记 (-0.086, 0.208, 2.87°) 偏约 4–12 cm，到点误差不受影响。

## 还没做 / 风险

1. **L4.estop、L4.release**（实车上补，然后 `live report` → `claims: 4`）。
2. 实车只用了 Dora Nav 树内的 `hunter_se`；机器人包 `agilex-hunter-dora-node`（`404b86a`，配套 `1df5cae`，档案取值相同）还没直接跑过实车。
3. **近处盲区：** 雷达在 0.799 m，最低一线 −15°，0.3 m 高的东西离车头约 1.7 m 以内看不到。车边要补近距离检测（雷达前倾、超声或防撞条）才能在有人的场地用。
4. 每个换向点约多 1–2 s 停顿；D 用时 75–88 s。实车停车时转向会被驱动回零（台架上静止能转向，0.8–1.2 rad/s），以后可以做静止预打方向。
5. 起点脱困开头 1 m 只剩停车区 0.10 m 的余量；定位偏几厘米时可能碰撞停车。
6. 开机自启（can0、容器、`dora up`、数据流）还没装，需要用户 go。
