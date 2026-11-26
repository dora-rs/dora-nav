# 第二期进度和接续说明（Go2 套件，opt5）

**接手的人（或新的 Claude 会话）先读这份。** 它记到 2026-11-26 晚为止的全部状态：做了什么、定了什么、环境现在什么样、下一步从哪里接。读完再按顺序读：

1. `docs/superpowers/specs/2026-11-26-phase2-go2-kit-design.md`（设计，用户已批准）
2. `docs/superpowers/plans/2026-11-26-phase2-go2-kit.md`（实施计划，任务 0–7）
3. `~/Public/go2_project/docs/go2-hardware-link-brief.md`（Go2 硬件链路简报：已核实的 Go2 事实）
4. `docs/superpowers/plans/2026-11-26-phase2-go2-handoff.md` §7（规则）——其中 §3、§4、§6 已被设计和计划取代

## 1. 在哪里

- 机器：opt5（Ubuntu 22.04、aarch64；只有它连 Go2）。
- worktree：`/home/demo/nvme/dora-lab/tmp/DORA_NAV-go2`，分支 `feature/go2-kit`。**只在这个分支提交；不推送。** `~/nvme/DORA_NAV`（`ef8ebe9`）只读。
- 提交身份：`git -c user.name=bobd988 -c user.email=dingxinmin.bob@gmail.com commit`，末尾 `Co-Authored-By: ...`（同交接文档 §7）。
- **两个会话不要同时在 `feature/go2-kit` 上提交**，也不要同时跑一致性检查（共用端口、`vcan0`、`conf-*` 数据流名）。

`feature/robot-kit` 之后这条分支上的提交：

| 提交 | 内容 |
|---|---|
| `53d58c0` | 交接 §5a 的 7 项小修（GEN_REF 整词、停止信号改为推迟、live 退出码 2 的两种情况、ROBOT_KIT 数字比较、`static.golden` 按车选测试、契约"后退不向前"） |
| `ab4bcba` | 场地 `sites/garage_20261121_opt5`（同一张地图，opt5 的 `/home/demo/...` 路径） |
| `9a04922` | 第二期设计 |
| `e2bc7cc` | 第二期实施计划 |
| `6de1b24` | 任务 0：`run.py selftest --site`；L2 开始前检查场地地图文件 |
| （本文件） | 进度和接续说明 |

## 2. 用户已经定下的（不要重新讨论）

| 决定 | 时间 |
|---|---|
| 驱动走 **C 方案**：C++ Dora 节点内嵌 rclcpp，直接发 `/api/sport/request`。不用 dora ros2-bridge（没有 DDS Security），不用 DDDMR 的 `go2_twist_bridge` | 2026-11-26 |
| opt5 继续用 dora 1.1.0；交接 §6 第 2 步（编 dora main）取消 | 2026-11-26 |
| 查到的事实写成简报，作为 Go2 资料交给生成代理，不算人工改动 | 2026-11-26 |
| 通过标准：**共享代码不动**（套件只新增自己的文件和顶层 CMake 一行） | 2026-11-26 |
| 设计逐节批准；实施计划批准；任务 0 的修法批准 | 2026-11-26 |
| sudo 用 `~/sudo.txt`（`sudo -S`，不打印），目前只批准过建 `vcan0` 的三条命令 | 2026-11-25 |
| 刷 Go2 证书（`refresh-certs.py`）和只读订阅 Go2 已获同意 | 2026-11-25/26 |

## 3. 实施计划的进度

| 任务 | 状态 | 结果 |
|---|---|---|
| 0 修 Tracer `selftest.sim_robot_id` | **完成** | 原因：selftest 写死 Orin 的场地，地图路径在 opt5 不存在 → sim2d / 规划器立刻退出 → dora 拆掉数据流 → 看起来像"桥没应答"。修复 `6de1b24`。opt5 上 `selftest --site garage_20261121_opt5` **17/17** |
| 1 小试验：Dora 启动的 C++ 节点里的 rclcpp | **完成** | 通过（`lo`、domain 77、rclpy 收到 Request，Stop 后干净退出）。4 个坑和解法写在简报 §5 |
| 2 Go2 只读观察 | **完成** | 用户在场操作遥控器。结果在简报 §4；原始记录 `~/Public/go2_project/context/go2-observe-2026-11-26.jsonl`（+ `-markers.txt`，脚本 `go2-observe-2026-11-26.py`） |
| 3 写简报 | **完成** | `~/Public/go2_project/docs/go2-hardware-link-brief.md`（过目时 sha256 开头 `c33372844c45e246`）；用户 2026-11-26 过目通过。审查后更正 §4 一处（松开摇杆后的全零帧数），现在 `519e3a361594168a`，见 10.7 |
| 4 生成代理 | **完成** | `9982184`（`feature/go2-kit-gen`）；代理自报 L0–L2 全 PASS。`test_go2_draft.py` 由主控改（人工改动 1，`cb9fcda`）。见第 10 节 |
| 5 审查代理 | **完成** | 审查结果、核实和用户的决定见 10.6；生成代理按它修改，`3ebcbb8`（10.8） |
| 6 复核和记录 | **完成** | Go2 L2 3/3、Tracer L2、`selftest` 17/17、单元测试和 GTest 全过，见第 11 节；人工改动见 10.7。用户 2026-11-26 同意后合并：`93fe3b7` |
| 7 收尾 | **完成** | `2026-11-26-phase2-wrapup.md`：ROBOT_KIT 修改建议 26 条（只列，不改）、L4 之前要做的事 |

## 4. 下一步

实施计划的任务 0–7 都做完了（2026-11-26）。Go2 套件合并在 `feature/go2-kit`（`93fe3b7`）。gen worktree 已按用户的话删掉（分支 `feature/go2-kit-gen` 还在，已全部合并）。主 worktree 现在有自己的 `build/`。接下来都要先和用户商量：

1. ~~`ROBOT_KIT.md` 和别的共享文档、共享代码按 `2026-11-26-phase2-wrapup.md` 第 2 节修改~~：2026-11-26 用户逐条过，26 条全部按建议改，已落地（第 12 节）。
2. 另出计划：开机脚本通用化和 Go2 的 L4（同一文件第 3 节；每一步让车动都要用户说 go）。
3. 要不要把 `feature/go2-kit` 合到别的分支、推送：用户定。

（原来这一节是任务 4 的操作步骤，已经做完；记录在第 10 节。）

## 5. 环境现状（2026-11-26 晚）

| 项 | 状态 | 重启 / 换会话后要做的 |
|---|---|---|
| `vcan0` | 已建、UP | opt5 重启后消失：按 `tools/conformance/README.md` 的三条命令重建（`sudo -S` 读 `~/sudo.txt`，已获同意） |
| dora | `dora up` 起的 coordinator + daemon（1.1.0，`~/dora-lab/.venv`），没有运行中的数据流；`dora list` 里留着几条 `Failed` 的 `conf-*` 记录（不影响检查） | 重启后 `source ~/dora-lab/env.sh; dora up` |
| `superlio-loc.service` | 用户级服务（`systemctl --user`），active、enabled，在等 Tracer 的雷达（192.168.2.158），几乎不占 CPU | **不要动**；停它要先问用户 |
| Go2 | 观察结束时站立、`error_code` 100（能走） | 每次 Go2 开机先 `bash ~/dora-lab/go2_check.sh`，再刷证书（README 的命令），并确认真有 `/lf/sportmodestate` 数据 |
| Go2 证书 | 2026-11-25 21:25 刷过 | Go2 重启后要重刷 |
| 网卡 | `enP4p65s0`（Go2）、`enP3p49s0`（Mid-360）都 UP；Mid-360 在发数据 | |

## 6. Tracer 在 opt5 上的校准（交接 §6 第 1 步）

L0、L1、L2 用 `--site garage_20261121_opt5` 连跑 5 次，都到 L2、全部 PASS。时间余量稳定：

| 检查 | 实测 / 上限 |
|---|---|
| C2 `state` 最大间隔 | 0.232–0.239 s / 0.30 s |
| C4 超时后停 | 0.519–0.521 s / 0.64 s |
| C5 / C6 撤防、急停后停 | ≈ 0.02 s / 0.14 s |
| C6 重新武装 | ≈ 0.02 s / 0.30 s |
| C7 / C8 | ≤ 0.2 s / 1.14 s |
| S2 目标 P / P5 | 11.7 s / 12.4–12.7 s |

`selftest --site garage_20261121_opt5`：17/17（约 14 分钟）。

## 7. 已经发现、留给 ROBOT_KIT 下一版的（本期不改 ROBOT_KIT）

- 审查清单"`ss -tunap` 看到替身和底盘节点只绑在回环上"：Cyclone 0.10.5 的 unicast 套接字总绑 `0.0.0.0`，没有选项能改。应改为：只往 `127.0.0.1` 通告和发送（`Peers`）、不开组播、端口和实车 domain 不重叠。
- 第 6 步的命令行已改为 `selftest --site <场地>`（`6de1b24`）；还应说明"场地里是本机绝对路径，换机器要用这台机器的场地"。
- `.py` 替身由当前的 `python3`（dora venv 3.11）运行；要 ROS / 系统 Python 的替身得用非 `.py` 的启动脚本，并写死 `/usr/bin/python3`。指南里没写。
- 嵌 rclcpp 的 C++ 节点的构建和运行要点（简报 §5）以后可以进 ROBOT_KIT 的"链路"一节。

## 8. 踩过的坑（别再踩）

- **同一时间只跑一个检查**：有一次在后台 selftest 还没结束时启动了小试验（结论没受影响，但违反计划）。后台任务结束再开始下一个。
- `~/dora-lab/env.sh` 把 venv 放在 PATH 最前面：在它之后起的子 shell 里，`python3` 是 3.11，rclpy 用不了。跑 ROS 的东西用 `env -i HOME=$HOME PATH=/usr/bin:/bin bash -c 'source ...'` 并写 `/usr/bin/python3`。
- rclpy 收到的数组字段是 numpy 类型，`json.dumps` 前先 `float()`。
- Go2 的 `error_code` 是**状态码**：100 能走，1002 锁定站立（推摇杆不走，按 START 回到 100），2006 趴下过渡，1001 趴着。`mode`、`gait_type` 一直是 0。
- 旧资料 `~/Public/go2_project/context/go2-dds-crypto-token-stall.md`：Go2 开机证书竞争可能导致外部收不到数据；不要重启 Go2 上的 `master_service`（会弄坏运动控制）。

## 9. 换人或换会话时

- 新的 Claude 会话：在 worktree 目录里启动，第一句让它"读 `docs/superpowers/plans/2026-11-26-phase2-go2-progress.md` 并按它继续"。
- Claude 的记忆目录（`~/.claude/projects/-home-demo-nvme-DORA-NAV/memory/`）里有两条指向这些文件的记录；换了用户账号就看不到，以本文件为准。
- 临时目录（`/tmp/claude-1000/...`）里的东西会被清掉：有用的都已经拷到上面列的位置。
- 每做完一个任务，更新本文件第 3 节，和代码一起提交。

## 10. 任务 4 记录（生成代理）

### 10.1 准备（主控，2026-11-26）

- opt5 当天早上重启过：`vcan0` 按 README 的三条命令重建（`sudo -S` 读 `~/sudo.txt`），`dora up`（1.1.0）。`superlio-loc` 没动。
- `git worktree add ~/nvme/dora-lab/tmp/DORA_NAV-go2-gen -b feature/go2-kit-gen feature/go2-kit`（从 `82fff74` 开）。
- 在 gen worktree 编 `build/`（`build_nav.sh` 的参数，`-S/-B` 指向 gen worktree，`-j4`）：cmake rc=0（6 s），build rc=0（459 s），SoC 结束时约 81 °C。现有模块全部编过。
- 主控在代理工作期间不跑任何检查。

### 10.2 给生成代理的提示词（原文）

照计划任务 4 Step 2：任务、输入、环境、规则（Global Constraints 四条原文）、交付。**比计划多给的**（都是操作规则，不是方案提示）：提交身份和 trailer、不打印凭据、`pgrep -f` / `pkill -f` 的禁令、文档和注释的语言、另外两个检出只读、"每条命令用绝对路径"。**没给**设计和计划之外的提示；但代理能在仓库里读到设计（`docs/superpowers/specs/2026-11-26-phase2-go2-kit-design.md`）和本计划（含预期交付的文件清单），这一点在评估"代理是否只靠 ROBOT_KIT 做出来"时要算进去。

~~~~markdown
## 任务

按 `docs/ROBOT_KIT.md` 为 Unitree Go2 + Mid-360 做套件，车名 `go2_mid360`，驱动 `go2_twist`，场地 `garage_20261121_opt5`。

## 输入

- 仓库：你的 worktree `/home/demo/nvme/dora-lab/tmp/DORA_NAV-go2-gen`（分支 `feature/go2-kit-gen`）。
- Go2 资料：`/home/demo/Public/go2_project/`，**只读**，其中有《Go2 硬件链路简报》`docs/go2-hardware-link-brief.md`。

## 环境

- 机器 opt5（Ubuntu 22.04，aarch64）。只在你的 worktree 里改文件、提交。`/home/demo/nvme/DORA_NAV` 和 `/home/demo/nvme/dora-lab/tmp/DORA_NAV-go2` 是别的检出，只读，不要改。你的 shell 不一定停在 worktree 里：每条命令用绝对路径，或者以 `cd /home/demo/nvme/dora-lab/tmp/DORA_NAV-go2-gen && ...` 开头。
- 构建：`build/` 已经按现有代码完整编过一次。加了模块以后重新配置并增量编译（`-j4`，不要更高，SoC 会过热）：
  ```bash
  source ~/dora-lab/env.sh; unset CMAKE_PREFIX_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
  export TMPDIR=$HOME/nvme/dora-lab/tmp
  W=/home/demo/nvme/dora-lab/tmp/DORA_NAV-go2-gen
  cmake -S $W -B $W/build -DCMAKE_BUILD_TYPE=Release -DDORA_ROOT=$HOME/dora-lab/deps/install/dora \
        -DCMAKE_PREFIX_PATH=$HOME/dora-lab/deps/install -DCMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY=ON
  cmake --build $W/build -j4
  ```
- 一致性检查：在 worktree 根目录，`source ~/dora-lab/env.sh` 之后，设 `DORA_NAV=/home/demo/nvme/dora-lab/tmp/DORA_NAV-go2-gen`，再运行 `python3 tools/conformance/run.py ...`（命令见 `tools/conformance/README.md`）。
- dora 1.1.0 已经 `dora up`（coordinator 和 daemon 在跑）。`vcan0` 已经建好（Go2 用不到）。
- 你工作期间主控不跑任何检查，端口和 `vcan0` 归你用。

## 规则

以下四条照录实施计划 `docs/superpowers/plans/2026-11-26-phase2-go2-kit.md` 的 Global Constraints：

- **Go2 安全**：
  - 只有任务 2 连 Go2（domain 0、安全配置），只订阅，用户在场；
  - 子代理永远不用 `cyclonedds_secure.xml`、不设 `ROS_DOMAIN_ID=0`、不 SSH Go2、不刷证书，只在 `lo` / domain 77 上；
  - 让 Go2 动属于 L4，不在本计划。
- **环境**：`~/dora-lab/env.sh` 和 ROS 环境不在同一个 shell 里 source；ROS 只在子进程里（替身启动脚本、观察脚本）。`superlio-loc` 不动（它在等 Tracer 的雷达）。不用 sudo（`vcan0` 已建好；重启后要重建时主控按交接文档的命令做，用户 2026-11-25 已同意）。
- **一致性运行**：数据流名 `conf-` 开头；端口 TCP 7452、UDP 19997、UDP 19995；不用 7450 / 7451 / 9998 / 19998。同一时间只跑一个检查（共用端口和 `vcan0`）。
- **共享代码不动**（设计 §1）：套件只新增 `robots/go2_mid360/`、`robots/_drivers/go2_twist.yaml`、`modules/chassis/go2_twist_dora/`、模型、`kit.yaml`，加顶层 `CMakeLists.txt` 一行 `add_subdirectory`。任务 0 的修复例外（第一期的缺陷，先告诉用户）。

另外：

- 需要改共享代码，或者 `ROBOT_KIT.md` 有说不清的地方：停下来写进报告，不要自己绕过去。有事实性的问题要问，也可以停下来提问（结束这一轮，在回复里写清问题）；主控回答以后你接着做。
- 不打印 `~/sudo.txt`、`~/go2.txt`、任何私钥。
- 不用 `pgrep -f` / `pkill -f` 去匹配一个也会匹配到你自己命令行的模式。
- 文档用中文，和 `docs/` 同风格；代码注释用英文。

## 交付

- 提交到 `feature/go2-kit-gen`，提交命令 `git -c user.name=bobd988 -c user.email=dingxinmin.bob@gmail.com commit`，提交说明最后一行 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。**不推送，不合并，不动别的分支。**
- 最后的报告包括：
  1. `run.py check --robot go2_mid360 --site garage_20261121_opt5 --level 2` 的输出（每个检查一行和 `level:`）；
  2. 替身测试和 GTest 的结果；
  3. 待用户确认清单；
  4. 你觉得 `ROBOT_KIT.md` 哪里不清楚、哪里不对。
~~~~

### 10.3 代理的提问和回答

| # | 代理的问题 | 主控的回答 | 算不算人工改动 |
|---|---|---|---|
| | 没有提问 | | |

### 10.4 生成代理的结果（2026-11-26）

- 用时约 43 分钟，没有向主控提问，没有连 Go2（只用 `lo` / domain 77，没用安全配置，没 sudo）。提交 `9982184`（`feature/go2-kit-gen`），18 个文件，+1807 / −36：顶层 `CMakeLists.txt` 一行，其余都在 `robots/go2_mid360/`、`robots/_drivers/go2_twist.yaml`、`modules/chassis/go2_twist_dora/`。主控核实：只有这一个提交，worktree 干净，没有残留数据流和进程。
- 代理说明除了 `ROBOT_KIT.md` 和简报，还读了仓库里的设计、实施计划、进度文档和 `go2_project/context` 里的 DDDMR 记录。
- 代理自报的结果（复核在任务 6）：
  - `check --level 2`：L0 9 项、L1 22 项、L2 11 项全部 PASS，`level: L2`，没有 SKIP、没有例外；之前还有 1 次 L2、2 次 L1 全过。
  - 替身单元测试 20 passed（3.11 和 3.10 都跑过）；GTest 18/18 加一个"核心头文件不含 ROS"的检查；`ctest` 343 条 0 失败；`selftest` 17/17；`test_viz_overlay.py` 76 passed。
  - `ss -tunap`：DDS 的 UDP 只在 domain 77 的 `0.0.0.0:26660–26663`，其余在 `127.0.0.1`。
  - `tools/conformance/tests` 和 `tools/profile/tests`：958 passed，**3 failed**，见下。
- 模型没放：官方 BSD-3 模型要下载，转 GLB 要装工具，代理没装。`static.model` 无模型 PASS。

**共享测试 `tools/profile/tests/test_go2_draft.py`**（主控核实：4 条里 3 条失败）。第一期写的，把 Go2 草稿状态写死：驱动 `implemented: false`、没有 `chassis.json`、完整生成要报 "not implemented"、雷达网络 `eno1` / `.101`、`cmd_vel_topic`、`base_link` z 0.30。套件做成就必然失败。它测的东西里，"完整生成拒绝未实现的驱动"在 `test_golden_dataflow.py:496`（`tracer_agilex`）已有，几何在 `test_geometry.py::test_go2_tilted_mount` 已有；**只有它测"斜装雷达从档案生成到 hdl / super_lio 配置"**。怎么处理等用户定，改了算人工改动。`docs/ROBOT_PROFILE.md:197` 描述了这个测试。

**代理的待用户确认清单**（摘要；`robot.yaml` 里标了 `UNCONFIRMED`）：轮廓 0.70 × 0.31（Unitree 公开规格，DDDMR 碰撞盒更大）；`base_link` z 0.31（观察的站立 `position` z 0.311，草稿 0.30）；雷达安装位姿用 DDDMR 标定；`max_linear` 0.2、`max_angular` 0.4（DDDMR 手册）、`min_linear` 0.2；`final_heading.min_angular_vel` 0.25；`obstacles` 默认值（头和腿会不会进点云）；规划参数只在仿真验证；`min_battery_soc` 20 % 无出处；可行走白名单只来自遥控器操作的观察；Move 单位 m/s、rad/s；发布 QoS best-effort keep-last 1（DDDMR 用 reliable depth 10）；`/lf/lowstate` 频率是推断的；App 操作时有没有 `/wirelesscontroller`；`odom` 能不能用。**驱动把 `state.error_code` 归一**：可行走报 0、否则报原始码、没有上报报 −1，原始值在 `go2_error_code`（因为 `live preflight` 把非 0 当故障）。

**代理认为 `ROBOT_KIT.md` 不清楚或不对的地方**（任务 7 的材料）：
1. 草稿已存在时第 1 步怎么做没写（`new_kit.py` 拒绝已存在的目录）。
2. 没提 `test_go2_draft.py`：填完草稿必然打破它，而套件规则不许改 `tools/`。
3. 默认配置里的 `max_v` / `max_w` 前后矛盾（3a 要有、规则 1 和审查清单说不许有第二份、Tracer 没有）；代理用 `null` 占位，节点没数字就拒绝启动。
4. `bind.params` 里文件路径的基准没定义（L1 里节点工作目录是 `<work>/l1`）；代理按构建时的仓库根解析相对路径。
5. 审查清单的 `ss -tunap` 一条对 Cyclone 不成立（本文件第 7 节已知）。
6. `.py` 替身由工具的 venv `python3` 跑；ROS 替身要非 `.py` 启动脚本，指南只写了"别的当可执行文件"。
7. 残留替身检测在进程参数里找 `double.program` 的文件名，启动脚本 `exec` 成 python 后匹配不上；代理让启动脚本把自己的路径作为 `--launcher` 传下去。
8. `state.error_code` 的含义（`live.py` 认为 0 = 没故障）契约和指南都没写。
9. 替身协议的 `motion` 只有 `v`、`w`：只发横向速度的腿式车在停车检查里会被当成零速。
10. "用系统 `python3` 运行"在 opt5 上误导（`env.sh` 后是 venv 3.11）。
11. 3b 的 `bringup_link_param` 必须是网口名，DDS 的链路参数不是网口；代理没加。
12. 腿式一节只讲线速度死区，没提角速度死区和雷达看到自身躯体。
13. 文件名：指南要 `fake_<驱动>.py`，设计和计划写 `fake_go2.py`；代理按指南用了 `fake_go2_twist.py`。
14. `CHASSIS_CONTRACT.md`、`ROBOT_PROFILE.md` 还把 Go2 写成草稿、未实现（共享文档，代理没改）。

### 10.5 审查代理（任务 5）

2026-11-26 生成代理做完后启动。给了：审查员身份、`git diff feature/go2-kit...feature/go2-kit-gen`、`ROBOT_KIT.md`、`CHASSIS_CONTRACT.md`、简报和它引用的 Go2 资料、可读仓库里别的代码对照；Review Focus 1–5 原文；只读（不编译、不跑 dora、不连 Go2）；不读主控的检出。**没给**生成代理的报告和主控的看法。审的是 `9982184` 原样（`test_go2_draft.py` 的人工改动之前）。

### 10.6 审查结果和核实（任务 5）

审查代理只读，用时约 12 分钟。结论：检查表多数符合；Review Focus 2（替身没有捷径）、4（线程）、5（共享代码）符合；1（停车路径）符合但有缺口；3（链路隔离）静态部分符合，`ss -tunap` 要运行时复核。主控逐条读代码或原始记录核实：

| 审查意见 | 主控核实 | 处理（用户 2026-11-26 定） |
|---|---|---|
| H1 开机一帧不发：节点崩溃或被杀、按 `on-failure` 重启后是撤防，不发 StopMove，Go2 可能一直执行最后一条 Move | 属实：`mode_` 初始 `disarmed`，`tick` 在撤防时什么都不发（`go2_core.cpp:68-102`） | **加开机 StopMove**：第一次看到新鲜上报、可行走、遥控器没人操作时发 `stop_hold_s`，只一次，仍报撤防（"可行走"这个条件是主控加的：只有可行走状态 Go2 才可能还在执行旧 Move）。契约要的"机器人一侧命令超时"Go2 没有，SIGKILL 仍是剩余风险 |
| M1 武装中命令超时只发 0.5 s StopMove 就静默，和契约第 2 条"每个 tick 发零速"不一致 | 属实（`go2_core.cpp:88-91`）。原因在设计 §4 第 61 行，不是生成代理的错 | **武装期间每个 tick 发**。撤防、急停保持 0.5 s 后静默（不和遥控器、App 抢话题），这个契约解释进任务 7 的 ROBOT_KIT 修改建议。设计 §4 已改 |
| M2 轮廓 0.70×0.31 没有资料出处，比 DDDMR 用过的碰撞盒（x −0.35…0.42，y ±0.36）窄 | 属实（`robot.yaml` 自己标了 UNCONFIRMED） | **先保留，L4 之前实测**，再重算 `inflation_radius`、`clearance_radius`。进 L4 清单 |
| M3（存疑）遥控接管时连发 0.5 s StopMove，可能盖掉操作员的遥控指令 | 行为属实；有没有影响要 L4 才知道。C7 只要截止时间内有一帧停车（`chassis_checks.py` `stop_ok`），短的一串也能过 | **只发 3 个 tick**；补发和开机 StopMove 在遥控器有人操作时跳过 |
| L1 松开摇杆后的全零帧：观察是 10 帧，简报写"一两帧"，替身发 2 帧 | 属实：原始记录 12 次松开每次都是 10 帧（0.45 s）。**简报是主控写错的** | 简报 §4 已更正（见 10.7）；替身改成 10 帧 |
| L2 `/lf/lowstate` 的 ~20 Hz 没有出处 | 属实：观察脚本每 0.5 s 记一条 | 进待确认清单（实际频率低于武装要求时实车会拒绝武装，安全方向） |
| L3 L1 分不出 StopMove 和 Move(0,0,0) | 属实 | 替身的 motion 事件加 `api` 字段 |
| L6 相对路径的 `cyclonedds_config` 按编译时的仓库根解析 | 属实 | README 写明只给测试绑定用 |
| L4 停车中收到 `arm` 时原因被覆盖；L5 坏的 `estop` 被忽略（和 Tracer 一样）；L7 退出时补发中断；L8 README 和测试里的数值副本；L9 domain 写了两处 | 属实，影响小 | 这次不改，进任务 7 的建议（L5 涉及两个驱动和契约） |
| Q1 模块在共享的 configure 里 `find_package(rclcpp)` | 待任务 6 复核（Tracer L2、`selftest`） | |
| Q2 零指令发 Move(0,0,0)，实车可能原地踏步；Q3 只有请求方向断了时停不下车 | 要 L4 | 进待确认清单 |

修改要求在 2026-11-26 发回生成代理（同一个代理，保留上下文），算主控给的指示，不算人工改动；内容就是上表"处理"一列加上补全待确认清单。

### 10.7 人工改动记录

| # | 文件 | 改了什么 | 原因 | ROBOT_KIT 该怎么改 |
|---|---|---|---|---|
| 1 | `tools/profile/tests/test_go2_draft.py`、`docs/ROBOT_PROFILE.md` 一行（`cb9fcda`，`feature/go2-kit-gen`） | 期望值换成套件档案（`base_link` z 0.31、雷达网络 `enP3p49s0` / `.102`、驱动已实现、没有 `cmd_vel_topic`、生成 `chassis.json`）；保留斜装雷达端到端检查和碰撞停车检查；加"`chassis.json` 的链路参数和限速来自档案"（从档案读，不写死）；删掉"完整生成报 not implemented"（`test_golden_dataflow.py:496` 已覆盖） | 第一期的测试把 Go2 草稿状态写死，套件做成就必然失败；套件规则不许改 `tools/`。用户选"改成测套件现状" | 第 1 步说明：车已经有草稿时，草稿相关的测试由谁、怎么更新（或者草稿测试一开始就别写死草稿状态） |
| — | `~/Public/go2_project/docs/go2-hardware-link-brief.md` §4（Go2 资料，不在仓库） | "松开后补一两帧全零"改成"补 10 帧全零（约 0.45 s）"；改前的版本存在 `~/nvme/dora-lab/tmp/go2-hardware-link-brief.c33372844c45e246.md`，改后 sha256 开头 `519e3a361594168a` | 主控写简报时数错了（审查 L1 发现） | 不涉及；记作"资料错误"，不算套件的人工改动 |

### 10.8 审查后的修复（生成代理，`3ebcbb8`）

按 10.6 的"处理"一列改完，主控读代码核对过（`go2_core.cpp`）：武装中命令超时或上报不新鲜时每个 tick 发 StopMove；`rc_override` 只发 `rc_stop_ticks`（新配置键，默认 3，节点要求 1–50）个 tick；开机这一串（新鲜、可行走、遥控器没人操作时，`stop_hold_s`，仍报撤防，`reason: boot`）和 `base_silent` 后的补发都等遥控器没人操作才开始，有人操作的 tick 跳过，武装时取消开机这一串；停车串的长短按开始停车的原因定，不受之后 `reason` 被覆盖的影响。替身：松开后 10 帧全零，motion 事件带 `api`。README 补了相对路径的说明和 7 条待确认事项。GTest 18 → 23。

主控记下的一个行为（不是缺陷，进 L4 清单）：节点启动时 Go2 如果不在可行走状态（趴着），开机这一串会推迟到它第一次进入可行走状态、遥控器又没人操作的时候。比如用户用遥控器让它站起来、按 START 之后，会收到 0.5 s StopMove。

## 11. 任务 6 复核（主控，2026-11-26，gen worktree `3ebcbb8`）

结果文件在 `~/nvme/dora-lab/tmp/task6/`。`build/` 是最新的（增量构建没有重编任何东西）。

**Step 1：Go2 L2 连跑 3 次**（`DORA_NAV=<gen worktree>`，`--site garage_20261121_opt5`）

| 次 | 退出码 | 用时 | 结果 |
|---|---|---|---|
| 1 | 0 | 136 s | `level: L2`，42 PASS，0 FAIL / SKIP / EXEMPT |
| 2 | 0 | 136 s | 同上 |
| 3 | 0 | 136 s | 同上 |

第 1 次的余量：C2 最大间隔 0.131 s / 0.30；C4 第一帧停车 0.421 s / 0.54，之后 78 帧（每个 tick 发 StopMove）；C7 `rc_override` 0.019 s / 1.14，正好 3 帧；C9 最后一帧停车 0.535 s；S2 目标 P 9.3 s、P5 7.75 s。

**套接字**（第 1 次运行中每 2 s 一次 `ss -tunap`，67 次，`ss_run1.txt`）：驱动（`go2_twist_dora_`）和替身（`python3`）所有带具体地址的套接字都在 `127.0.0.1`，对端都是 `127.0.0.1`；绑 `0.0.0.0` 的只有 domain 77 的 Cyclone unicast 端口 26660–26663（Cyclone 0.10.5 的限制，简报 §6）；没有组播，没有 7400 段（实车 domain 0）的端口。按简报 §6 的三点判定：符合。

**Step 2：同一个 worktree**

| 项 | 结果 |
|---|---|
| Tracer `check --robot tracer_mini --level 2` | 退出码 0，`level: L2`，43 PASS，0 FAIL / SKIP（C2 0.224 s、C4 0.519 s、C5 0.019 s、C6 0.029 s、S2 P 11.76 s / P5 12.5 s，和第 6 节的基线一致） |
| `run.py selftest --site garage_20261121_opt5` | 17/17 PASS（697 s） |
| `tools/conformance/tests` + `tools/profile/tests` | 960 passed |
| `apps/tracer/test_viz_overlay.py` | 76 passed |
| 替身测试 `modules/chassis/go2_twist_dora/double/tests` | 21 passed（venv 3.11.15 和系统 3.10.12 各一次） |
| GTest `test_go2_twist_dora` | 23/23 |
| 全部 `ctest` | 348/348 |

审查的 Q1（模块在共享的 configure 里 `find_package(rclcpp)`）：Tracer L2、`selftest`、全部 `ctest` 都是绿的，没有看到影响。

**Step 3：共享代码**。`git diff --name-only feature/go2-kit...feature/go2-kit-gen`：顶层 `CMakeLists.txt`（一行）、`robots/_drivers/go2_twist.yaml`、`robots/go2_mid360/{robot,kit}.yaml`、`modules/chassis/go2_twist_dora/` 下 14 个文件，加上人工改动 1 的 `tools/profile/tests/test_go2_draft.py` 和 `docs/ROBOT_PROFILE.md`。没有别的。

**Step 4：记录**

- 人工改动：1 处（10.7 #1）。另有 1 处 Go2 资料更正（简报 §4，主控写错），不算套件的人工改动。
- 代理的提问：生成代理没有提问；主控给了一轮修改指示（10.6、10.8），审查代理只读。
- 生成代理还读了设计、实施计划、进度文档和 DDDMR 记录（10.4），评估"只靠 ROBOT_KIT 能不能做出来"时要算进去。
- 待用户确认清单：`modules/chassis/go2_twist_dora/README.md` 的"没在实车上验证的"一节，加上 `robots/go2_mid360/robot.yaml` 里标了 `UNCONFIRMED` 的值（10.4 的摘要和 10.6 新加的几条）。都要到 L4 才能确认，任务 7 整理成 L4 清单。
- 模型没放（可选项），记为遗留。

**Step 5**：把 `feature/go2-kit-gen` 合进 `feature/go2-kit`，等用户同意。

## 12. ROBOT_KIT 修改建议落地（2026-11-26）

用户逐条过了 `2026-11-26-phase2-wrapup.md` 的 26 条，全部按建议改（选择见那份文件 2f）。主控在 `feature/go2-kit` 上改：

| 提交 | 内容 |
|---|---|
| `3c42d3f` | 收尾文档记下用户的决定 |
| `868f503` | 文档：`ROBOT_KIT.md`（16 处）、`CHASSIS_CONTRACT.md`、`ROBOT_PROFILE.md`、`tools/conformance/README.md`、第二期设计 §5 的替身文件名 |
| `6911fe0` | 代码：#14 两个驱动（`tracer_agilex`、`go2_twist`）把格式不对的 `estop` 消息按急停处理（`src/estop_message.h`，各加 2 个 GTest）；#20 `chassis_checks.py` 把横向 `y ≠ 0` 也算运动（2 个单元测试，先写测试、看它失败再改） |

验证（主 worktree 重新完整编译，516 s；结果在 `~/nvme/dora-lab/tmp/followup/`）：GTest Tracer 27、Go2 25；`ctest` 352/352；`tools/conformance/tests` + `tools/profile/tests` 962 passed；`test_viz_overlay.py` 76；Go2 替身 21；Go2 L2 42 PASS、Tracer L2 43 PASS（都是 `level: L2`，没有 FAIL / SKIP）；`selftest` 17/17。

注意：
- Tracer 驱动改了，**Orin 上的实车要重编才生效**（`tracer_dora_node`）。
- `selftest` 的参照驱动 `tools/conformance/selftest/minimal_tracer_driver.py` 没改：没有检查会发坏的 `estop`，它的行为不影响判定。
- 这些改动不算 Go2 套件的人工改动（是第二期之后、用户批准的共享文档和代码修改）。
