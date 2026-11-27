# Hunter SE + Helios-16P + HWT9073：进度

设计：`docs/superpowers/specs/2026-11-26-hunter-se-ackermann-design.md`（`49e1f05`）。路线图：`2026-11-26-hunter-se-roadmap.md`。

分支 `feature/hunter-se`，worktree `~/nvme/dora-lab/tmp/DORA_NAV-hunter`，只在本地。仓库外的实验目录是 `~/nvme/dora-lab/hunter/`；标准答案（`answer_key/`）的内容不写进这里。

## 计划 1：准备和传感器（`2026-11-26-hunter-se-p1-prep-sensors.md`）

| 任务 | 状态 | 提交 / 结果 |
|---|---|---|
| 0.1 实验目录和厂家资料 | 进行中 | `~/nvme/dora-lab/hunter/` 建好；`agx_sdk` 克隆（`0170c3b`，2020-12）；它的 `HUNTER_UserManual_v1.2.6_S.pdf` 是初代 Hunter 的，不是 SE。缺三份手册（已向用户要） |
| 0.2 可行性试验 | 完成（2026-11-27 用户定了目标） | A 直走、B 侧移 0.5 m、C 转 90°、D 掉头在 3.2 × 4.6 m（四周有墙、外扩 0.15 m）里都有解；R = 1.9 m 时 C 换向 4 次，D 换向 4–6 次、8–10 m。`spike/REPORT.md` |
| 0.3 接线 | 等用户 |  |
| 0.4 CAN 只听 | 等用户 go |  |
| 0.5 Tracer 自启（条件） | 等用户 |  |
| 1.1 rslidar 配置路径 | 完成 | `ec6706b`；GTest 4 + `no_ros_rslidar_sdk` |
| 1.2 独立 IMU、`point_format`、`@IMU@` | 完成 | `633606e`；pytest 9 个新用例；golden 不变 |
| 1.3 Helios 驱动描述 | 完成 | `47bcece`；pytest 3 个新用例 |
| 1.4 WIT 驱动 | 代码完成，第 6 步等用户 go | `3854ed5`；GTest 11（含伪终端上的超时、CRC 错、拔插）+ `no_ros_wit_imu_dora`；pytest 6 + 4 |
| 1.5 super_lio 读 XYZITRR | 完成 | `63e62eb`；GTest 6；`super_lio_provenance` 过（核心没动） |
| 1.6 hdl 读 XYZITRR | 完成 | `2fe957d`；GTest 3；不认识的 `input_format` 启动时报错 |
| 1.7 传感器档案和台架 | 第 1–3 步完成，第 4–5 步等硬件和 go | `da40a17`；台架文件在 `~/nvme/dora-lab/hunter/bench/` |
| 1.8 回归和进度 | 第 1、2、4 步完成，第 3 步（Tracer L2）等 vcan0 | 完整编译 8 分 23 秒；ctest 380/380；pytest 985；viz_overlay 76；四个新的或改过的节点 `ldd` 里没有 `/opt/ros` |

## 用户的决定

- 2026-11-26：设计批准（`49e1f05`）；路线图和计划 1 批准，由主控在会话里执行（`acea55b`）。
- 2026-11-27：测试目标：L2 的 `test_goals` 用 A 直走、B 侧移、C 转 90°、D 掉头四种；L4 先做 A–C，D 放最后、可选。
- 2026-11-27：硬件先不接，Orin 留在 Tracer 上。顺序：先写并做计划 2（阿克曼框架，只用仿真和 vcan0）；传感器台架在桌上搭，Orin 不动；Hunter 的 CAN 和 Orin 换车等到计划 3（建图）。

## 执行中的裁定（详见执行账本）

- `imu_in_lidar` 不写时仍默认单位变换（现有行为，`test_schema.py:37`）。只有雷达驱动没有 `imu` 输出、档案又没写 `sensors.imu` 时才报错；两个都写也报错。
- `imu` 类驱动生成 `imu.json` 和数据流里的 IMU 节点块放在 Task 1.4 做（要先有 WIT 的驱动描述）。
- WIT 驱动的 `timeout_ms` 默认 8（计划写的是 4）：115200 下 25 字节约 2.2 ms，再加传感器的应答延迟。
- 先做不需要硬件的任务，再把所有硬件步骤一次交给用户。

## 其他

- Orin 在 2026-11-26 20:57 重启过；部署（`831fe26`）的 `dora-nav` 开机自己起来了。重启后 vcan0 没了，Tracer 的 L2 要用户重建 vcan0。

## 待确认的项（已回答的）

（只写"已回答、记入 answer_key"，不写内容。）
