# 机器人档案进度：DORA_NAV 和 Studio 与硬件解耦

日期：2026-11-25。设计：`docs/superpowers/specs/2026-11-24-robot-profile-design.md`（`b8abf00`）。计划：`docs/superpowers/plans/2026-11-24-robot-profile.md`（`d4a94ff`，任务 10 在整体审查后改写为部署步骤，`82e181c`）。

分支（都只在本地，未推送）：
- DORA_NAV `feature/robot-profile`，从 `feature/viz-costmap` 的 `06fac01` 开，头 `82e181c`。2026-11-25 起车上主检出 `~/nvme/DORA_NAV` 就在这个分支上。
- Studio `feat/dviz-robot-profile`，从 `feat/dviz-p2-cmd` 的 `d6ed4e6` 开，头 `03d0c37`。

## 总结

| 任务 | 内容 | 提交 | 状态 |
|---|---|---|---|
| 1 | 节点小改动，默认行为不变：hdl `imu.acceleration_unit`，RPP `min_linear_vel` 和末端转向两个常数做成配置 | `746b80a` | ✅ |
| 2 | 档案加载、校验（重复键、非有限数报错）、位姿几何 | `91450b2`、`874cf93` | ✅（修了 1 轮） |
| 3 | 由 Tracer 档案生成 11 个节点配置；和原手写配置逐项一致（golden） | `5c9ba14` | ✅ |
| 4 | 生成数据流、`bridge.json`、`bringup.env`；`render.py` 命令行；整组写入可回滚；生成编号 `RENDER_ID`；`--out` | `593c6ef`、`63a68b8` | ✅（修了 1 轮） |
| 5 | `autostart.sh` 按档案生成后启动；手写配置移到 `tests/golden/tracer_mini/`；Go2 草稿档案；`docs/CHASSIS_CONTRACT.md`、`docs/ROBOT_PROFILE.md` | `3fea766`、`071f8ad` | ✅ |
| 6 | Studio 桥节点用 Zenoh queryable 提供车体模型；模型字段类型错只关模型，不停桥 | Studio `2150036`、`24f38af` | ✅（修了 1 轮） |
| 7 | Studio 插件按 sha 取模型、缓存、显示；失败时退回内嵌的 Tracer 模型 | Studio `1df30b4`、`abb56e3` | ✅（修了 1 轮） |
| 8 | Studio 的回放和仿真改用生成的配置 | Studio `70c1fa1`、`a42f674` | ✅ |
| 整体审查 | 一轮修复：部署步骤先停 dora-nav、备份和回滚；生成加超时；`.started_name`；`lidar.json` 去掉 `_comment`；Go2 草稿带上安全键；`install.sh` 输出新的 env 行 | `0ef9368`、`a437c71`、`82e181c`；Studio `a42f674`、`03d0c37` | ✅ |
| 9 | 离线验证：仿真命令核对、录包回放 | — | ✅ |
| 10 | 部署和实车 | — | ✅ |

## 测试

- **生成器**（`python3 -m pytest -q tools/profile/tests`）：148 项通过。
- **可视化叠加**（`apps/tracer`，`test_viz_overlay.py`）：76 项通过。
- **C++**（主检出 `build/`，`ctest`）：324 / 324 通过，包括 `super_lio_app_paths`。开发 worktree 的临时构建是 323 / 324，缺的就是这一项，原因是 worktree 里没有 `build/`（裁定 R4）。
- **Studio 桥节点**（`runtime/nav-bridge`，`cargo test --locked`）：lib 109、dora_node 6、install_sh 5、zenoh_loop 15、dviz_cmd 5、dviz_probe 5，全部通过。
- **Studio 插件**：默认 133 / 20 / 18，`--features rerun` 173 / 20 / 19，`dorobot-flex --no-default-features --test plugins` 24，全部通过。

## 离线验证（任务 9，2026-11-25）

- **仿真**：`run_sim.sh` 用 `DORA_NAV_SRC=<worktree>` 生成配置（编号 `8ec6caa5913bb15c`），节点程序是主检出 `build/` 里的旧版（`06fac01`），桥节点是新版 `03d0c37`。`check_cmds.sh` 10 项全部通过：
  - 未武装发目标被拒；
  - 去 P 点的目标到点；
  - 行驶中急停，目标被取消；
  - 外部发 arm / release 被拒；
  - 不带令牌发目标被拒，不带令牌发急停照样执行。
- **录包回放**：先停 dora-nav，再跑 `run_replay.sh`。
  - 11 个节点，`super_lio` 等节点读 `$WORK/gen/` 里生成的配置；
  - 开始后 7 s 定位可信，`goal_once` 发出目标；
  - `dviz_probe --seconds 75 --expect expect.json`：11 项预期全部满足；
  - 回放结束后重新启动 dora-nav。

## 部署和实车（任务 10，2026-11-25 08:03–09:20 PST）

| 步骤 | 结果 |
|---|---|
| 0 前提 | 上面各套测试通过；车撤防；主检出 `06fac01`，干净；env 文件两行（`NAV_VIZ_BRIDGE`、`NAV_VIZ_BRIDGE_CONFIG`） |
| 1 备份 | `~/nvme/dora-lab/backup/{env,nav-bridge,build}.bak-robot-profile`，和原件逐字节一致（`build` 1.8 GB，是 `06fac01` 的编译结果） |
| 2 停 dora-nav | 停了，9998 / 7450 端口都已释放 |
| 3 切分支 | worktree 改成分离头指针；主检出从 `06fac01` 快进到 `82e181c`，干净 |
| 4 编译 | `cmake --build build -j8` 成功；ctest 324 / 324 |
| 5 桥节点 | `install.sh` 装上 `03d0c37` 的 release 版（和编译结果逐字节一致） |
| 6 env 文件 | 正好四行：`NAV_VIZ_BRIDGE`、`NAV_VIZ_CMD_GOAL_ENABLED=1`、`ROBOT=tracer_mini`、`SITE=garage_20261121`；令牌权限 600 |
| 7 手动生成 | 编号 `14d8b8cc123af20a`，`bringup.env` 和数据流开头的编号相同；13 个文件；`goal_enabled` 为 True；模型 sha256 `f13235431306a6b36264f9a3a56f24191c177c85bec0a1403a64e5c6ab8e065c`，等于 `sha256sum`；`lidar.json` 里没有 `_comment` |
| 8 启动 | 开机脚本重新生成，编号同上；`tracer-nav is Running with the viz bridge (15 nodes)`；桥节点 `started by Dora`、`goal/initialpose commands enabled`，在 `dviz/tracer/model` 上提供模型（979134 字节）；各节点都读 `gen/` 下的配置；底盘 `DISARMED`；车前检查 3 项 OK |
| 9 epyc Studio | 用 git bundle 更新到 `03d0c37` 并编译。连接 `tracer`：查询模型、拿到模型各 1 行；Rerun 里车体模型画在车的位姿上。断开重连后没有新的查询（按 sha 缓存） |
| 10 实车 | 用户说 go 后，`tracer_ctl.py arm`。用户在 Studio 发目标 `s2-2gn4`（1.68, −0.94, 4°）：5.7 s 走了 0.59 m，`SUCCEEDED`，停在（1.665, −0.977, 9.6°），误差 4.0 cm / 5.6°（限值 5 cm / 8°）。随后用户在 Studio 按 Disarm（49 ms 后安全门撤防，目标取消），车静止时按 E-STOP（按下即发，48 ms 后安全门锁定急停） |
| 11 仓库外脚本 | 见下节 |

实车测试结束时：车静止，撤防，安全门还锁在急停状态，下次开车前要先 `tools/tracer_ctl.py release`。

## 仓库外的脚本（第 11 步，用户决定全部更新）

改之前整体备份到 `~/nvme/dora-lab/backup/outside-scripts.bak-robot-profile/`（15 个文件）。都改成直接读 `/home/nvidia/nvme/DORA_NAV/apps/tracer/gen/`：这个目录每次启动 dora-nav 时都会重新生成，所以总和车上实际用的配置一致。

- **原来一运行就报错（引用的文件已经移走）：**
  - `nav_test/m5/rehearse_fault.py` 改读 `tracer-nav.gen.yml`；
  - `nav_test/m3_calib.sh`、`nav_test/trust_replay.py` 的默认 `--trust-cfg` 改为 `gen/loc_trust.json`；
  - `nav_test/m5/livox_exit_check.sh` 的 `LIVOX_CONFIG` 改为 `gen/lidar.json`。
- **原来能运行但结果悄悄出错**（`super_lio` 不带参数，会读中性默认配置，外参是单位变换）：下面这些都给 `super_lio` 加了 `args: …/gen/super_lio.yaml`，有 `loc_refine` 的同时加了 `gen/loc_refine.yaml`：
  - `nav_test/superlio_{smoke,bag,loop,twist,cloudbody}.yml`
  - `nav_test/hdl_cloudbody_smoke.yml`、`nav_test/hdl_missing_map.yml`
  - `nav_test/reloc_smoke.yml`
  - `live/apps/super_lio_live.yml`
  - `nav_test/loc_bag.py` 和 `nav_test/trust_replay.py` 生成的数据流（`trust_replay.py` 这一处是部署时新发现的）
- **文档**：`~/nvme/tracer-mini/RUNBOOK-tracer-nav.md` 第 277 行改为说明数据流由档案生成。
- **不用改：**
  - `eval_loc.py`、`eval_hdl.py`：只是注释里提到旧文件名；
  - `ros_ref_superlio.sh`、`~/nvme/tracer_nav/build_map.sh`：用的是 ROS 版 `superlio_stack` 自己的配置；
  - `superlio_savemap.yml`：自带配置文件；
  - `plan_bag.yml`、`plan_short.yml`、`t_three.yml`：astar 和 RPP 的模块默认值没有变；
  - 历史文档。
- **检查**：`bash -n`、`py_compile`、YAML 能加载且 `args` 指向的文件存在；`rehearse_fault.py` 转换后的路径都存在。这些脚本没有实际运行过：要先停 dora-nav 才能跑。

## 裁定（执行中替用户做的决定）

| 编号 | 内容 | 如果错了的代价 |
|---|---|---|
| R1 | DORA_NAV 的实现都在单独的 worktree 里做，主检出留在 `06fac01`，因为车上运行的就是主检出 | 无（任务 10 再切分支） |
| R2 | 新建临时构建目录 `dora-nav-build-profile` | 多一次完整编译 |
| R3 / R12 | Studio 的回放和仿真脚本分两个变量：`DORA_NAV` 管节点程序，`DORA_NAV_SRC` 管生成器；模板里生成的配置用 `@DORA_NAV_GEN@` | 两个变量 |
| R4 | worktree 里 `super_lio_app_paths` 失败是环境原因（没有 `build/`），部署时在主检出复查（已通过） | 无 |
| R5 | 位姿约定：ZYX，R = Rz·Ry·Rx，compose = T_parent_a·T_a_b；档案字段和默认值按任务 2 的说明 | 小的格式改动 |
| R6 | 档案里的重复键、非有限数一律报错 | 几行代码 |
| R7 | `bringup` 等待的雷达 IP 和 CAN 口从传感器和底盘字段推出，显式写的必须一致 | 几行代码 |
| R8 | 生成结果整组写入，失败就回滚；加生成编号 `RENDER_ID` 和 `--out` | 小 |
| R9 | 开机时只有生成编号一致、机器人和场地相同，才把上次的生成结果当作"上次成功"；开机调用 `render.py` 不带 `--env-file` | 改注释和路径 |
| R10 | 桥节点的模型字段逐项宽松解析，错了只关模型，数据和急停通道照常 | — |
| R11 | 模型查询用 `Priority::DataLow`，超时 10 s，同一 sha 同时只查一次，失败后 30 s 再试，缓存跨重连 | 无 |
| R13 | 整体审查的一轮修复包括：部署先停、备份和回滚、回放模板补参数、文档、Go2 安全键、开机细节、`lidar.json` 去掉 `_comment` | 小 |
| R14 | 部署备份统一用 `.bak-robot-profile` 后缀，放在 `~/nvme/dora-lab/backup/`，回滚不依赖当天的日期变量 | 无 |

## 已知问题和以后的事

- **Go2（以后的 Go2 项目再做）：**
  - Go2 草稿档案要加 `astar_planner.replan_period_s: 1.0`。现在它的 `path_timeout_s` 是 2.5，而中性默认只规划一次，每个目标会在约 2.5 s 后因路径过期停下（往安全方向失效）；
  - `go2_twist` 底盘驱动还没实现（`implemented: false`）；
  - `autostop.sh`、`install_autostart.sh`、systemd 单元还只针对 Tracer。
- **Studio**：一次连接里模型的 sha 不变。桥节点换了模型并重启后，Studio 要重新连接才会取新模型。
- **小问题**（审查判定可以留）：
  - 生成被强杀时 `gen/` 里可能留下隐藏的临时文件；
  - 覆盖值不区分整数和小数；
  - 一些边界情况没有测试。

详细记录在开发 worktree 的 `.superpowers/sdd/2026-11-24-robot-profile/progress.md`。

## 回滚

按计划任务 10 末尾的"回滚"做，备份名换成 `.bak-robot-profile`：

```bash
systemctl --user stop dora-nav
cd ~/nvme/DORA_NAV && git checkout feature/viz-costmap                      # 06fac01
mv build ~/nvme/dora-lab/backup/build.failed-robot-profile && cp -a ~/nvme/dora-lab/backup/build.bak-robot-profile build
cp -a ~/nvme/dora-lab/backup/env.bak-robot-profile ~/.config/dora-nav/env
mv ~/nvme/dora-lab/opt/nav-bridge ~/nvme/dora-lab/opt/nav-bridge.failed-robot-profile && cp -a ~/nvme/dora-lab/backup/nav-bridge.bak-robot-profile ~/nvme/dora-lab/opt/nav-bridge
systemctl --user start dora-nav
rm -rf apps/tracer/gen apps/tracer/*.gen.yml apps/tracer/tracer-nav.viz.yml apps/tracer/.started_name apps/sim_gen
```

仓库外的脚本从 `~/nvme/dora-lab/backup/outside-scripts.bak-robot-profile/` 拷回原处。
