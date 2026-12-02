# R4 外部包实车验收（计划 + 实车执行单）

日期：2026-12-01。总纲：`docs/superpowers/specs/2026-11-30-hardware-decoupling-goal.md`（第 3 节 G1、G2、G7，第 5 节 R4，第 6 节进度）。接在 R3（`plans/2026-11-30-r3-export-packages.md`，"R4 要做的"）和"近目标短动作二"（`plans/2026-11-29-uturn.md`，核心 `2eed28c`）之后。M2 的只读核心验收做法见 `plans/2026-11-29-robot-package-plan.md`（"验收的做法"）。

## 目标

**G2 的 Hunter 那一半：** 只读的核心检出 + 车型包 `hunter-se-dora-node`，从工作区生成、过 L0–L2，再在实车上过 L4（preflight、arm、目标、disarm、**estop、release**），`run.py live report` 判 **L4**；`find -newer` 证明整个过程核心一个文件都没被写。同时是 G7 阿克曼那一类的真车证据：新的跟踪律（`feedback_tracking`）和最后进场（`final_approach_m`）第一次上实车。

**Tracer 那一半（G2 的另一台车）单独验收：** 在 Orin 上由 Orin 的会话做，时间由用户定（总纲第 5 节 R4、第 9 节"时间"）。这里只列出切换要的东西（下面"Tracer（Orin）"）。

**不在范围：** 删除或移动树内车型（R5）；开机自启单元（要用户 go，另做）；推送；改 Orin 上的任何东西。

## 输入

| 项 | 值 |
|---|---|
| 核心 | `clean/DORA_NAV`（`/home/demo/dora_nav_x/clean/DORA_NAV`），`feature/hunter-se` **`eb59e16`**（分离头），`chmod -R a-w`；origin 是本机的 `src/DORA_NAV`（`eb59e16` 还没推送，不影响） |
| 核心的构建 | 它自己的 `build/`，在 `eb59e16` 上重新构建（Release，`DORA_ROOT`、`CMAKE_PREFIX_PATH=deps/install`，`CHASSIS_EXCLUDE=dora_mickrobot`，和 `src/DORA_NAV/build` 同一套配置，`scripts/build_nav.sh` 的参数） |
| 车型包 | `pkgs/agilex-hunter-dora-node`（仓库 `hunter-se-dora-node`）**`25565de`**，干净；车 `agilex_hunter_se`，驱动 `agilex_hunter_v2`，场地 `agilex_hunter_lab_20261127` |
| 工作区 | `/home/demo/dora_nav_x/ws/hunter_r4`（生成结果 `apps/hunter/`，检查报告和 L4 记录 `conformance/agilex_hunter_se/`） |
| Studio 桥（L2） | `STUDIO_BRIDGE_DIR=/home/demo/dora_nav_x/build/nav-bridge-git-target/release`（R3 重编的那个） |

**包和树内的核对（`eb59e16`）：** 包的档案和树内 `robots/hunter_se/robot.yaml` 去掉注释后只差 `robot`、`chassis.driver` 两个名字：雷达 `mount` z 0.799、`obstacles.self_filter_margin` 0.05、`modules.hybrid_astar.change_penalty` 3.0 都在。包的场地和树内 `sites/area_3p2x4p6_20261127` 只差 `site` 名字：同一张地图（`maps/area_3p2x4p6_20261127/site/`）、同一个标记（地图里 (-0.086, 0.208, 2.87°)，`start_pose` (-0.09, 0.21, 2.9°)）、同样的 `test_goals` A–D。`eb59e16` 的新键（`feedback_tracking` 等、`final_approach_m`）是阿克曼车的生成默认值，包不用改：工作区的 `gen/pure_pursuit.json` 有 `feedback_tracking: true`、增益 3.0 / 4.0 / 0.4 s，`gen/hybrid_astar.json` 有 `final_approach_m: 0.8`、`change_penalty: 3.0`、`start_escape_m: 1.0`，`gen/cloud_to_scan.json` 有 4 点的 `self_filter`。

## 步骤和验收

| # | 步骤 | 验收 | 谁 / 要不要 go |
|---|---|---|---|
| 1 | 本计划 | 提交 | 这里 |
| 2 | 干净克隆更新到 `eb59e16`：`chmod -R u+w`、`git fetch origin`、`checkout eb59e16`、容器里 `-j6` 重新构建、ctest，再 `chmod -R a-w` | 构建 0 错误；ctest 全过（和 `src/DORA_NAV` 同数）；宿主机和容器（uid 1000）里 `touch` 都被拒；`git status` 干净 | 这里 |
| 3 | 只读核心 + 包，工作区 `ws/hunter_r4`：生成、L0–L2（L1 替身在 vcan0，L2 仿真）、场景（近目标、掉头、会话 D→C→B，各 8 个种子）、执行单里的两个新目标（A′ 直行、弧 E）的场景、退路配置的场景；前后 `find -newer` | L0–L2 全 PASS（R3 同包 67）；场景 ≥ 7/8；报告的 `provenance` 核心 `eb59e16`、包 `25565de`，`dirty` 都空；核心没有比时间戳新的文件 | 这里 |
| 4 | 实车执行单（下面），验证每条命令的写法（`--help`、不碰 can0 的空跑） | 命令都能被工具接受；空跑没写核心、没碰 can0 | 这里 |
| 5 | 总纲第 6 节 R4 一行改成"准备完成，等实车" | 提交 | 这里 |
| 6 | **实车**：按执行单，从 eth0 / 雷达检查到 `live report` | `report_l4.json` 的 `level: L4`（L4.trust / refine / chassis / arm / goal / disarm / estop / release 都 PASS）；`find -newer` 核心 0 个文件；`provenance` 核心 `eb59e16`、包 `25565de`（或者用了退路时说明） | 主会话，用户在场，**每一步用户 go** |
| 7 | 实车之后：包的 `kit.yaml` `claims: 4`、清单 `verified` 加一条（核心 `eb59e16`、包提交、L4）——包的本地提交；本计划"进度"；总纲第 6 节 R4、第 4 节 G2 | 提交（不推送） | 主会话；`claims` 和 `verified` 写不写由用户定 |

## 回滚

- **行驶中：** 遥控器接管（`rc_override`，20 ms 周期内撤防，2026-11-28 实测车走约 0.17 m）；或另一个终端 `nav_ctl.py disarm`（容器里，见执行单的 `c`）。`live goal` 自己在到时、ABORTED / CANCELED、Ctrl-C 时先撤防一次。**注意：** 宿主机上 `docker exec -i`（没有 tty）里按 Ctrl-C 只结束宿主机这边的客户端，容器里的 `run.py` 收不到信号、照样在跑，所以停车靠遥控器或 `disarm`，不要靠 Ctrl-C。
- **新跟踪律不行（退路，核心和包都不改）：** 车撤防、静止 → `dora stop hunter-nav` → 用工作区的拷贝起：`work/r4/make_fallback.sh` 把工作区的生成结果拷到 `ws/hunter_r4/apps/hunter_pp/`，只把 `gen/pure_pursuit.json` 的 `feedback_tracking` 改成 false（纯追踪 + `carrot_extend`，进场位姿保留）；`FA0=1` 再把 `gen/hybrid_astar.json` 的 `final_approach_m` 改成 0（`apps/hunter_pp0/`，控制器和规划器的行为回到 2026-11-30 实车 D → C → B 两轮全到的 `1df5cae`）。两个拷贝已经做好、`dora validate` 过。正式要长期用时走包的档案：`modules.pure_pursuit.feedback_tracking: false`（包的提交，重新生成；已用包的拷贝 `work/r4/pppkg` 试过，只改这一个值）。
- **回到树内入口：** 和 R3 一样，`src/DORA_NAV` 的 `hunter_se`（`render.py --robot hunter_se --site area_3p2x4p6_20261127`，`apps/hunter/`，`dora start hunter-nav.gen.yml --name hunter-nav --detach`）。代码和这里的核心相同（`src/DORA_NAV` 也在 `eb59e16`），所以这只排除"包 / 工作区"的问题，不是回到旧代码。
- **停掉：** `dora stop hunter-nav`；can0 由主会话在用户 go 后 `ip link set can0 down`。

## 风险

1. **新跟踪律第一次上实车，而且在每个方向段上生效**（不只是近目标）。第一次动车只走一段直线（A′）和一段弧（E），看轨迹、`controller_phase`、转向是否左右摆，再上 D / C / B。直线上横向增益 4 对 2–4 cm 的定位抖动应只给很小的曲率（仿真 0.08 1/m），实车定位抖动更大时会看到小幅摆动；弧上前馈用路径曲率，规划半径 2.24 m，转向余量只有 10 %，弧末朝向靠反馈补。
2. **到点误差可能比 2026-11-30 大 2–3 cm**（横向增益换朝向精度，仿真真值平均 9.4 cm），离 0.10 m 的容差更近，可能多一次 `final_heading` 重规划。
3. **进场位姿的路径更长**：离目标 0.8 m 内的第一条路径可能先退到进场位姿再直线进来；`live goal` 的时限按第一条路径算（30 + 8 × 长度 + 4 × 换向点，60–180 s）。
4. **定位：** 全局重定位 12–150 s，不收敛时在标记上给初始位姿；车抬起放下后 super_lio 坏（`lio:2`），要重起数据流；雷达上电约 40 s 后才出点云；以太网断过时 NetworkManager 会去掉 10.0.0.100（rslidar 绑不上）。
5. **自身点**：车尾挂了东西会变，静止扫描探针先看停车区里有没有点。
6. **近处盲区**（雷达 0.799 m，0.3 m 高的东西离车头约 1.7 m 内看不到）：场地里不能有人和低矮物体，用户手里拿遥控器。
7. **IMU 设备进容器：** 容器起的时候才把 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` 传进去；USB 重新枚举成别的 ttyUSB 时要 `scripts/dnx.sh start` + `dora up`。
8. **`live report` 合并多个 nav_logger 运行时只警告**（比如中途换退路数据流），不拒绝；报告要写明。

## Tracer（Orin）：切换要的东西（Orin 的会话做，用户定时间）

照 R3 计划的"R4 要做的"：
1. 拿到核心（`eb59e16` 或之后）和 Tracer 包 `901c79c`（都还没推送：用户说推了以后 Orin 从私有库拉，或者用 bundle）；Orin 上包的检出要能和那边会话本地的改动合并。
2. Orin 上先从工作区跑 L0–L2（只读核心检出 + 包，像这里）。
3. 切换：`systemctl --user stop dora-nav` → `install_autostart.sh tracer --workspace <W> --package <P>` → 确认 `~/.config/dora-nav/env` 里没有冲突的 `NAV_WORKSPACE` / `NAV_PACKAGE` → 启动；回滚按 `apps/common/README.md`（不带 `--workspace` 重装）。切换前先演练一次回滚。
4. 实车 L4（preflight、arm、目标、disarm、estop、release）用包的节点在新核心上再跑一遍（`fd24411` 上的 L4 是旧核心）。

## 实车执行单（Hunter，Xavier）

所有命令在 Xavier 的宿主机 shell 里，从仓库外的 `/home/demo/dora_nav_x` 起；工具在 `dnx` 容器里以**只读核心**为 `$DORA_NAV` 运行。每一步之前用户说 go；动车的每一步用户在场、遥控器在手。

### 0. 变量和容器助手（不发任何东西）

```bash
X=/home/demo/dora_nav_x; CORE=$X/clean/DORA_NAV; PKG=$X/pkgs/agilex-hunter-dora-node; WS=$X/ws/hunter_r4
W=$WS/conformance/agilex_hunter_se; APP=$WS/apps/hunter
c() { docker exec -i dnx bash -c 'source /home/demo/dora_nav_x/scripts/env.sh; export DORA_NAV=/home/demo/dora_nav_x/clean/DORA_NAV PYTHONDONTWRITEBYTECODE=1; cd $DORA_NAV && "$@"' c "$@"; }
R="--robot agilex_hunter_se --package $PKG --workspace $WS --work $W"   # every live step
LOGS=$X/home/nvme/hunter_nav/dora_logs                                  # nav_logger (the container's HOME)
lastlog() { ls -td $LOGS/*/ | head -1; }
```

核对：
```bash
git -C $CORE log --oneline -1            # eb59e16
git -C $PKG log --oneline -1; git -C $PKG status --short    # 25565de, empty
touch $CORE/x                            # must fail: Permission denied
ls $W/report.json                        # the L0-L2 check report (step 3) that live report merges into
python3 -c "import json;print(json.load(open('$APP/gen/pure_pursuit.json'))['feedback_tracking'])"   # True
touch $X/work/r4/stamp_car; find $CORE -newer $X/work/r4/stamp_car | wc -l                         # 0
nvpmodel -q | grep "Power Mode"         # NV Power Mode: MAXN
cat /sys/devices/virtual/thermal/thermal_zone*/temp | sort -n | tail -1   # < 90000
c dora list                              # no Running hunter-nav / conf-*
```
核心和包没变就**不要重新生成**（重新生成后 `report.json` 就旧了，要重跑步骤 3 的 `check`，再跑 `work/r4/make_probe.sh $APP`）。

### 1. 以太网、雷达、IMU（只读）

车上电，雷达上电至少 40 s。
```bash
ip -br addr show eth0                    # UP, 10.0.0.100/24 (no gateway / DNS on eth0)
ping -c 3 -W 1 10.0.0.200                # the Helios answers
readlink -f /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0                    # /dev/ttyUSB0
docker exec dnx test -c /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0 && echo imu-in-container
```
- 没有 10.0.0.100：NetworkManager 在链路断过以后去掉了地址，**网络改动要用户 go**：`nmcli con up "Wired connection 1"`，再查。
- 容器里没有 IMU（或宿主机不是 ttyUSB0）：用户 go 后 `scripts/dnx.sh start`，然后 `c dora up`。

### 2. can0（主会话，用户 go）

车停在标记上（后轴中心对标记，车头朝远处短墙），遥控器在手，底盘切到 CAN 控制。
```bash
sudo -S -p "" ip link set can0 up type can bitrate 500000 < ~/sudo.txt
ip -details link show can0 | grep -E "state|bitrate"     # UP, bitrate 500000
cat /sys/class/net/can0/statistics/rx_packets; cat /sys/class/net/can0/statistics/rx_packets   # rising: the base talks
```
适配器只在武装时往 can0 发。

### 3. 起数据流（用户 go）

带只读扫描探针的版本（`hunter-nav-probe.yml` = 工作区的 `hunter-nav.gen.yml` + 一个只记录的 `scan_probe` 节点，`work/r4/make_probe.sh` 生成；名字仍是 `hunter-nav`，`live` 不看数据流名）：
```bash
c bash -c "cd $APP && dora start hunter-nav-probe.yml --name hunter-nav --detach"
c dora list                              # hunter-nav Running, 16 nodes
OUT=$(ls -td $APP/out/*/ | head -1)
grep -h "listening" $OUT/log_base.jsonl | tail -1               # the package adapter on can0, disarmed (listening only)
grep -h "final approach" $OUT/log_astar_planner.jsonl | head -1  # final approach 0.800000 m
grep -h "self-filter" $OUT/log_cloud_to_scan.jsonl | head -1     # self-filter polygon of 4 vertices
grep -c clean/DORA_NAV $APP/hunter-nav-probe.yml                  # core nodes from the read-only core
lastlog                                  # the new nav_logger run (live reads the newest)
```

### 4. 定位

```bash
c python3 tools/nav_ctl.py status        # repeat; localization converges by itself in 12-150 s
```
看位姿接近标记 (-0.086, 0.208, 2.87°)（以前起点读数偏 4–12 cm）、定位可信。150 s 不收敛（用户 go）：
```bash
c python3 tools/nav_ctl.py initialpose -0.086 0.208 2.87
```

### 5. 静止扫描探针（只读）

车静止、车周围 1 m 内没人，等 30 s：
```bash
python3 -c "import json;L=[json.loads(l) for l in open('$WS/scan_probe/scans.jsonl')];print(len(L),'scans,',sum(1 for x in L if x['in_zone']),'with points in the stop zone')"
```
预期停车区 0 点（2026-11-30：150 帧 0 点）。有点：先看是不是车尾挂了东西；`self_filter_margin` 要改（< 0.10）就是包的改动，用户定。

### 6. preflight → arm（用户 go；arm 要在 preflight 后 120 s 内）

```bash
c python3 tools/conformance/run.py live preflight $R     # PASS L4.trust / L4.refine / L4.chassis, prints the pose
c python3 tools/conformance/run.py live arm $R           # PASS L4.arm
```

### 7. 第一次动车：直线 A′，再一段弧 E（用户 go）

```bash
c python3 tools/conformance/run.py live goal $R --x 0.81 --y 0.25 --yaw-deg 2.9 --id r4-ap      # A': 0.9 m straight
tail -2 $(lastlog)plan_info.jsonl; tail -5 $(lastlog)controller_phase.jsonl
```
看：路径 0 个换向点；`phase` 只有 `follow`（和最后的 `final_heading`）；车不左右摆；SUCCEEDED。**摆动、偏出直线 > 0.15 m、反复 `collision_stop`：遥控器接管，换退路（"回滚"）。**

A′ 到达后车仍武装，从 A′ 的终点接着走弧 E（场地里向左 25°，标记系 (0.9, 0, 0) 起半径 3 m；离 A′ 约 1.3 m，在 `max_goal_dist_m` 2.6 以内）：
```bash
c python3 tools/conformance/run.py live goal $R --x 2.07 --y 0.60 --yaw-deg 27.9 --id r4-arc   # arc E
c python3 tools/conformance/run.py live disarm $R
```
看：路径 0 个换向点、一段弧；弧末朝向不欠太多（`final_heading` 时间短）；SUCCEEDED。

然后用户用遥控器把车开回标记（遥控模式下 arm 会被拒，开完切回 CAN 控制）。

### 8. D → C → B（用户 go）

```bash
c python3 tools/conformance/run.py live preflight $R
c python3 tools/conformance/run.py live arm $R
c python3 tools/conformance/run.py live goal $R --x 0.31 --y 0.23 --yaw-deg -177.1 --id r4-D   # U-turn, 75-90 s
c python3 tools/conformance/run.py live goal $R --x 1.21 --y 0.27 --yaw-deg 92.9 --id r4-C     # 90 deg
c python3 tools/conformance/run.py live goal $R --x 2.39 --y 0.83 --yaw-deg 2.9 --id r4-B      # lateral, near the left wall
c python3 tools/conformance/run.py live disarm $R
```
一个目标 ABORTED / 到时：`live goal` 已经撤防；看 `plan_info`、`controller_phase`、`goal_status` 后用户定重试（重试前重新 preflight、arm）。

### 9. 急停和解除（用户 go；车撤防、静止至少 2 s）

```bash
c python3 tools/conformance/run.py live estop $R         # PASS L4.estop (gate_state.estop true within 2 s)
c python3 tools/conformance/run.py live release $R       # PASS L4.release
```
`estop` 被拒（退出 2，什么也没发）多半是车还没静止（1 s 内 `map_base` 散布 ≥ 5 cm）或 `chassis_state` 是武装的：等几秒再来。

### 10. 报告

```bash
c python3 tools/conformance/run.py live report --robot agilex_hunter_se --site agilex_hunter_lab_20261127 --package $PKG --workspace $WS --work $W
python3 -c "import json;r=json.load(open('$W/report_l4.json'));print(r['level'],r['meta']['provenance']['git_head'][:7],r['meta']['package_provenance']['git_head'][:7])"   # L4 eb59e16 25565de
find $CORE -newer $X/work/r4/stamp_car | wc -l           # 0
```
报告写在 `$W/report_l4.json`（检查报告旁边），实车每一步的记录在 `$W/live.json`。

### 11. 收尾（用户 go）

```bash
c dora stop hunter-nav
sudo -S -p "" ip link set can0 down < ~/sudo.txt
```
日志：`$(lastlog)`（nav_logger）、`$APP/out/<uuid>/`（各节点）、`$WS/scan_probe/scans.jsonl`。

### 退路的命令（只在需要时，用户 go）

车撤防、静止以后：
```bash
c dora stop hunter-nav
c bash -c "cd $WS/apps/hunter_pp && dora start hunter-nav-probe.yml --name hunter-nav --detach"    # feedback_tracking false
# or, back to the 2026-11-30 behaviour (also final_approach_m 0):
c bash -c "cd $WS/apps/hunter_pp0 && dora start hunter-nav-probe.yml --name hunter-nav --detach"
```
然后从第 4 步（定位）重来；`live` 的命令不变（同一个 `$R`）。两个拷贝在工作区生成后用 `work/r4/make_fallback.sh $APP`、`FA0=1 work/r4/make_fallback.sh $APP $WS/apps/hunter_pp0` 重做。报告里写明哪些目标用了退路（`live report` 会警告合并了多个 nav_logger 运行）。

## 进度

**2026-12-01：Tracer 部分通过，实车 L4，Orin 的部署切到包。** Orin 会话，Tracer Mini，车库，用户在场，动车、改部署的每一步用户 go。记录 `~/nvme/dora-lab/r4/progress.md`（Orin）。

| 项 | 值 |
|---|---|
| 核心 | `~/nvme/dora-lab/clean/DORA_NAV`，`feature/hunter-se` **`90c80de`**（分离头，`git status` 干净），自己的 `build/`（Release，和部署的 `~/nvme/DORA_NAV` 同一套 CMake 参数），`chmod -R a-w` |
| 车型包 | `~/nvme/dora-lab/tracer_node/tracer-mini-dora-node` **`901c79c`**（= 远程 master，含 `rc`、清单 1.0、`odom_yaw_scale`）；车 `agilex_tracer_mini`，场地 `tracer_garage_20261121` |
| 工作区 | `~/nvme/dora-lab/ws/tracer_r4`（生成 `apps/tracer/`，报告 `conformance/agilex_tracer_mini/`） |
| 原部署（没动） | `~/nvme/DORA_NAV` `fd24411`，单元是 11-23 装的旧版（`ExecStart=apps/tracer/autostart.sh`） |

- **干净克隆：** 0 错误。ctest 第一次 530/531：`ParamLoader.MissingKeyUsesRosDefault` 失败，单独跑过，再跑两次全量 **531/531**。原因是测试互相干扰：`test_param_loader.cpp` 的 `tmp_yaml` 让每个用例都写 `TempDir()/super_lio_dora_params.yaml`，`ctest -j` 把每个用例当单独进程并行跑，一个用例会读到另一个写的文件。要改的话每个用例用自己的文件名（核心是只读的，这里只记录）。`chmod -R a-w` 后根目录、`build/`、`apps/tracer` 里 `touch` / `mkdir`、往 README 追加都 Permission denied。
- **只读核心 + 包，从工作区：** 生成 14 个文件（13 个核心节点来自只读核心，底盘是包的 `nodes/chassis.py`）；L0–L2 **64 PASS**，0 FAIL / SKIP（`C2.rc_flag`、`C7.rc_override`、P、P5、N1、N2 都过；R3 在 Xavier 上同样 64）；`provenance` 核心 `90c80de`、包 `901c79c`，`dirty` 都空；`find -newer` 核心 0。注意：Orin 上 `env.sh` 设了 `PYTHONNOUSERSITE=1`，N2 要 `PYTHONPATH=~/nvme/dora-lab/pydeps/zenoh`（不这样 6 个 N2 SKIP，等级掉到 L1）；不要靠去掉 `PYTHONNOUSERSITE`，`~/.local` 里有旧的 `dora_rs 0.2.6`，会盖住 venv 的 dora 1.1，网关节点起不来、整个仿真数据流失败。
- **回滚演练（没停部署）：** `NAV_UNIT_DRYRUN=1` **仍然写 `NAV_UNIT_DIR`（默认 `~/.config/systemd/user`）**，演练必须指到草稿目录。同一个 `90c80de` 检出（树内单元要树内生成结果，只读核心放不下，用一个临时可写克隆）写出的树内单元和工作区单元只差 `Environment=NAV_WORKSPACE=…`、`Environment=NAV_PACKAGE=…` 两行；只读核心写的工作区单元和它只差核心路径。Orin 装着的单元是旧版，和 `fd24411` 的 `install_autostart.sh` 今天写出的不同（注释、`ExecStart`、`NAV_APPS_DIR`），所以回滚是把切换前存下的单元和 env 原样放回 + `daemon-reload`，不是重装。
- **env 文件：** 单元的 `EnvironmentFile=~/.config/dora-nav/env` 会盖过单元自己的 `Environment=`。Orin 的 env 里有 `ROBOT=tracer_mini`、`SITE=garage_20261121`（树内名字），切换时改成包的 `agilex_tracer_mini`、`tracer_garage_20261121`（另两行 `NAV_VIZ_*` 不变）；env 里没有 `NAV_WORKSPACE` / `NAV_PACKAGE` / `NAV_APPS_DIR`。
- **切换（用户 go）：** `systemctl --user stop dora-nav`（`fd24411` 的 autostop 停 tracer-nav 并 `dora destroy`）→ 只读核心的 `install_autostart.sh tracer --workspace W --package P`（和演练写出的逐字节相同，仍 enabled）+ env → `systemctl --user start dora-nav`：3 s 内 `tracer-nav is Running with the viz bridge (15 nodes)`，适配器 `DISARMED (listening only)`。启动时重新生成的 render id 和步骤 3 不同，只因为单元的 env 有 `NAV_VIZ_CMD_GOAL_ENABLED=1`（`gen/bridge.json` 的 `goal_enabled` 为 true，和原部署一样），其余配置逐字节相同（`--configs-only` 带 / 不带 env 比过）。
- **实车：** 定位自己收敛在标记上 (0.01, 0.02, −0.5°)，没给初始位姿。第一次 go 时底盘还在遥控模式（`control_mode 3`、`rc` true，包的适配器会拒绝 arm），停下等用户交给 CAN（`control_mode 0`）。preflight（trust、refine TRACKING、chassis）→ arm（0.08 s）→ 目标 (0.48, 0.03, 0°)，离车 0.51 m：SUCCEEDED，4.0 s，1.5 cm，朝向差 6.85° → disarm → 急停（0.09 s，静止散布 1.07 cm）→ 解除（0.08 s）。
- `live report`：**L4，72 PASS**（L0–L2 64 + L4 8），0 FAIL、0 SKIP；报告记核心 `90c80de`、包 `901c79c`，没有警告。存档：`docs/superpowers/reports/2026-12-01-tracer-r4-report_l4.json`、`…-tracer-r4-live.json`。整个过程 `find clean/DORA_NAV -newer`（`.git` 以外）是 **0**。
- 包 `tracer-mini-dora-node` `f403bb3`（本地分支 `r4-tracer-l4`）：清单加 `verified` 一条（核心 `90c80de`、包 `901c79c`、实车 L4），README 状态；`kit.yaml` `claims: 4` 不变。包测试 103 过、4 跳过，提交后 L0 过。
- **现在：** Orin 的 `dora-nav` 单元从工作区起（只读核心 `90c80de` + 包），开机自启。回滚：`systemctl --user stop dora-nav`，放回存下的单元和 env（`~/nvme/dora-lab/r4/units/installed/`），`daemon-reload`，`start`（`~/nvme/dora-lab/r4/rollback.sh`）。

**2026-12-01：Hunter 部分通过，实车 L4。** 只读核心 `clean/DORA_NAV` `52fc39e`（= 改写前的 `eb59e16`）+ 包 `25565de`，工作区 `ws/hunter_r4`；Xavier，Hunter SE，3.2 × 4.6 m 场地，用户在场，每一步用户 go。

- 上车前：L2 检查在 `52fc39e` 上重跑（报告的核心哈希要对上），67 PASS；探针数据流重新生成。
- 起数据流（16 个节点，核心节点来自只读核心，底盘适配器来自包，只听不发）；全局重定位 24 s 自己收敛 (-0.100, 0.062, 4.2°)；静止扫描 323 帧停车区 0 点；preflight 全过。
- 动车（新跟踪律 `feedback_tracking`，没用退路）：

| 目标 | 结果 |
|---|---|
| A′ (0.81, 0.25, 2.9°) | SUCCEEDED，6.7 s，6.1 cm；起点偏右 19 cm，先退 3 cm 再走平缓 S 弯，朝向 4° → 14° → 5°，不摆 |
| 弧 E (2.07, 0.60, 27.9°) | SUCCEEDED，6.4 s，7.8 cm；一段弧，0 个换向点，朝向平滑 5° → 28° |
| 开回标记 | SUCCEEDED，12.4 s，7.3 cm |
| D 掉头 | SUCCEEDED，**67.6 s**（11-30 是 86–88 s），6.4 cm；规划 10 次全成功 |
| C | SUCCEEDED，50.7 s（11-30 是 33–36 s，多出的是进场段），8.7 cm；1 次起点脱困 |
| B（贴左墙） | SUCCEEDED，**44.1 s**（11-30 是 55–61 s），7.8 cm |

- 撤防后 estop（0.12 s 进入急停，静止散布 2.15 cm）和 release（0.06 s）都 PASS。
- `live report`：**L4**，0 FAIL、0 SKIP；报告记核心 `52fc39e`、包 `25565de`。存档：`docs/superpowers/reports/2026-12-01-hunter-r4-report_l4.json`、`…-hunter-r4-live.json`。
- 全部做完 `find clean/DORA_NAV -newer work/r4/stamp_car`（`.git` 以外）是 **0**：核心没被写。
- 包 `hunter-se-dora-node` `7baa271`：`kit.yaml` `claims: 4`，清单加 `verified` 一条，README 状态。
- 收尾：数据流停，can0 down。
- **Tracer 部分（Orin）还没做**，由 Orin 会话在用户定的时间做（见上面"Tracer"一节）。

**2026-12-01：准备完成（步骤 1–5），等实车（步骤 6–7）。** Xavier，`dnx` 容器，最高温度 50 °C。脚本 `work/r4/`（`cstep.sh` 以只读核心为 `$DORA_NAV` 跑一步，`runall.sh`、`runfb.sh`、`make_probe.sh`、`make_fallback.sh`），日志 `logs/r4_*.log`，汇总 `logs/r4_summary.log`。

**提交（本地，没推送）：** `d13a3a8` 本计划；本提交：进度、总纲第 6 节 R4 一行。核心代码没改，包没改。

**步骤 2，干净克隆：** `aefa432` → **`eb59e16`**（分离头，`git status` 干净）。`build/` 用 `scripts/build_nav.sh` 的配置在容器里 `-j6` 增量重编：122 s，0 错误。ctest **531/531**（和 `src/DORA_NAV` 同数；`loc_refine_provenance` 照常 SKIP：本机没有 superlio_stack 仓库，两边一样）。然后 `chmod -R a-w`：宿主机 `touch DORA_NAV/x`、`build/x`、往 `README.md` 追加都 Permission denied；容器（uid 1000）里 `touch` 也被拒；剩下唯一可写的是一个符号链接（`apps/tracer/nav_logger.py`，链接本身的权限，写不进去）。

**步骤 3，只读核心 + 包 `25565de`，工作区 `ws/hunter_r4`：** 时间戳 `work/r4/stamp_core`（只读之后、生成之前）；每一步之后 `find clean/DORA_NAV -newer stamp_core` 都是 **0**，全部做完也是 0。

| 项 | 结果 |
|---|---|
| 生成 | `render.py --package --workspace`：15 个文件 + `hunter-nav.gen.yml`，render id `5b7cfac9e0ea36be`；核心节点路径都指 `clean/DORA_NAV/build/...`，底盘是包的 `nodes/chassis.py` |
| L0–L2 | **67 PASS**，0 FAIL / SKIP，`level: L2`（R3 同包 67）；L2 仿真 A 4.4 s、B 21.4 s、C 40.2 s、D 27.0 s；`provenance` 核心 `eb59e16`、包 `25565de`，`dirty` 都空。报告 `ws/hunter_r4/conformance/agilex_hunter_se/report.json`（实车 `live report` 合并进它） |
| 近目标（`hunter_near_goal`） | **7/8**（种子 3 `no_progress`，离 C 0.18 m、朝向差 19°），14.0 / 33.7 / 65.9 s。"近目标短动作二"的包 16/16、树内 32/32 之后又一次失败：同一种子不可重复，比的是成功率 |
| 掉头 D（`hunter_uturn`） | **8/8**，61.1 / 76.5 / 93.8 s，到点 4.6–9.8 cm |
| 会话 D→C→B（`hunter_session_dcb`） | **8/8**，140.1 / 156.8 / 173.0 s |
| 执行单的 A′（标记 → (0.81, 0.25, 2.9°)） | **8/8**，5.1–5.8 s；每次 1 条路径、0 个换向点、只有 `follow` |
| 执行单的弧 E（A′ → (2.07, 0.60, 27.9°)） | **8/8**，6.4–7.4 s；每次 1 条路径（1.29–1.32 m）、0 个换向点、只有 `follow`；终点朝向 25.9–28.4° |

A′、E 不在场地里，用包的拷贝 `work/r4/arcpkg`（只在场地加了两个目标 `AP`、`E`）和场景文件 `work/r4/scen_ap.yaml`、`scen_arc.yaml`（逼真度同 `hunter_near_goal`），工作区 `ws/r4_arccheck`。

**退路配置（同一个只读核心、同一个包，`--no-feedback-tracking` 对应工作区拷贝 `apps/hunter_pp`，再加 `--no-final-approach` 对应 `apps/hunter_pp0`）：**

| 场景 | `feedback_tracking` 关 | 两样都关（= `1df5cae` 的行为） |
|---|---|---|
| 近目标 | 8/8 | 7/8（1 次到时，离 C 0.11 m） |
| 会话 D→C→B | 7/8（1 次 B `no_progress`，离 B 0.54 m） | 8/8 |

两种退路都能用，新跟踪律在实车上不行时可以换。

**步骤 4，执行单的验证（不碰 can0，不动车）：** `run.py live` 每一步的 `--help`（`--robot`、`--package`、`--workspace`、`--work`、`--port`，`goal` 的 `--x --y --yaw-deg --id`，`report` 的 `--site`）；容器助手 `c` 的空跑：`live preflight` 用临时 `--work work/r4/dryrun_live` 读旧的 nav_logger 记录（什么也不发，3 个 FAIL 是预期的），`live report` 也空跑过（写出的 `report_l4.json` 删了；**注意它写在检查报告旁边**，不在 `--work`）；`nav_ctl.py status` 没有数据流时退出 2（status 是只读命令）。`dora validate` 对 `hunter-nav.gen.yml`、`hunter-nav-probe.yml`、两个退路拷贝都 OK；`dora stop` 收数据流名作位置参数。日志里要看的三行（`disarmed (listening only)`、`final approach`、`self-filter polygon of N vertices`）对过源码。`nvpmodel -q` 现在是 MAXN；can0 一直 DOWN，eth0 现在 DOWN（车没接）。退路走包的档案（`modules.pure_pursuit.feedback_tracking: false`）的做法也试过：包的拷贝 `work/r4/pppkg` 生成后只有这一个值不同。

**实车之前要用户定的：**
1. 实车步骤每一步的 go（can0、起数据流、初始位姿、arm、每个目标、estop / release、can0 down）。
2. 弧 E 这个目标（A′ 之后接着走，向左 25°，标记系 (0.9, 0, 0) 起半径 3 m）合不合适；场地右侧那排东西不在路上。
3. 实车通过以后，包的 `kit.yaml` `claims` 改成 4、清单加一条 `verified`（包的提交），写不写；推送等用户说。
4. 近目标在只读核心上这次 7/8，是"近目标短动作"剩下的问题（不可重复的时序）；实车上 B、C 离目标 0.8 m 以内时会用进场位姿。

## 提交改写（2026-12-01）

GitHub 开始拒绝暴露 831fe26 邮箱的推送，用户定：DORA_NAV 的提交改用 noreply 邮箱 `4655609+bobdingAI@users.noreply.github.com`（作者名不变）。推送前把还没推的 4 个提交改写了，内容（树）完全相同，只是哈希变了。文档里出现的旧哈希按下表对应：

| 旧 | 新 | 提交 |
|---|---|---|
| `2eed28c` | `19f5ea2` | feat(ackermann)：近目标，后轮反馈跟踪 + Hybrid-A* 进场段 |
| `eb59e16` | `52fc39e` | docs(near-goal) |
| `d13a3a8` | `3c86e56` | docs(plan)：R4 计划 |
| `365927b` | `5e89f78` | docs(R4)：进度 |

只读核心 `clean/DORA_NAV` 已切到 `52fc39e`（和 `eb59e16` 同一棵树，`git checkout` 没改任何文件，`build/` 照用）。旧提交保留在本地分支 `backup/pre-noreply-20261201`。

## Tracer（Orin）：部署换到 3f09e30（2026-12-01）

R4 之后，Orin 的 `dora-nav` 单元从 90c80de 换到合并了导航模块的 feature/hunter-se **3f09e30**（用户说 go，21:44）。做法和 R4 相同：
- 只读干净克隆 `clean/DORA_NAV_3f09e30`：编译后 ctest 531，然后 `chmod -R a-w`；
- 工作区 `ws/tracer_3f09e30`；
- 包 tracer-mini-dora-node 84a80d5；
- `install_autostart.sh --workspace --package`。

- **结果：** 先跑 L0-L2，69 PASS（R4 的 64，加导航模块的 5 项静态检查），然后跑实车 L4 8 项。合计 77 PASS / 0 FAIL / 0 SKIP，核心里没写入任何文件（`find -newer`）。L4 的目标 0.39 m，3.4 s SUCCEEDED，偏 2.8 cm / 1.3°。
- **报告：** `reports/2026-12-01-tracer-3f09e30-report_l4.json`，执行记录 `reports/2026-12-01-tracer-3f09e30-live.json`。
- **退路：** 回到 R4 的单元（90c80de）用 Orin 的 `r4/rollback3f.sh`，它同时把包的检出退回 84a80d5。包 master 现在要 `robot_profile` / `driver_description` >= 1.1，90c80de 不认。

**2026-12-02：读状态的注意。** Mid-360 关着（2D 实验时用户关掉，网口无载波）时，3D 栈的状态停在雷达最后一帧：`localization.reason` 仍是 "ok"，位姿是旧的。`nav_ctl.py status` 会把这两部分列进 `stale`，并给出 `age_s`。读状态要看 `stale` 和 `age_s`，不能只看 `reason`。
- 原因：`loc_trust` 只在有输入时重判，雷达断了它就不再发新状态，停在最后的 "ok"。
- 不会动车：`cmd_gate` 按自己的单调钟计状态的年龄（`stale_status_s` 0.5），超时就输出零。
