# R2 车型包的工具链（计划）

日期：2026-11-30。总纲：`docs/superpowers/specs/2026-11-30-hardware-decoupling-goal.md`（第 5 节 R2，验收标准 G1、G8；第 9 节目标布局）。接在 M2（`plans/2026-11-29-robot-package-plan.md` 第 4 步"构建入口"只做了 Python 包）和 R1（`plans/2026-11-30-r1-interface-versioning.md`，清单 1.0）之后。

## 目标

第三方只靠 Dora Nav 的工具和文档，就能在仓库外做出一个车型包（Python 或 C++），构建、生成、检查（L0–L2），并且从工作区开机自启、停止、回滚到树内入口。核心零改动接入（G1），第三台车只读 `docs/INTEGRATION.md` 就能走完（G8 的前提）。

**不在范围：** 移动现有模块、把 `apps/common/` 挪到 `deploy/`（总纲第 9 节：R4 通过后再挪）；实车；在宿主机装 systemd 单元；推送。

## 范围和做法

### a. C++ 车型包模板

- **C++ 适配器需要核心的什么：** 构建时什么都不需要核心的内部文件。要的只是：
  - dora C 节点 API（`libdora_node_api_c.a` + `node_api.h`，1.1.0，`DORA_ROOT`），第三方库，不是核心；
  - nlohmann-json（系统包）；
  - **底盘约定的 C++ 帮助头文件**（新，公开接口，跟着 `chassis_contract` 的版本走）：`contracts/cpp/include/dora_nav/chassis_contract.hpp`，只有头文件，只依赖 C++17 + nlohmann-json。内容：约定版本常量，`cmd_vel` / `arm` / `estop` 的解析（坏的 estop 当急停），`state` 的必填字段和节奏（变化时 + 每 0.2 s），阿克曼 `(v, w) → (v, steer)` 的换算和差速的限幅。tracer、go2 现有的同类代码不动（Tracer 不变）。
- **怎么给出去：** `new_kit --lang cpp` 把这个头文件**拷进包**（`third_party/dora_nav/chassis_contract.hpp`，头部记版本和来源），包不需要 Dora Nav 源码树就能构建；CMake 给 `-DDORA_NAV_ROOT=<检出>` 时改用核心那份（同步用）。核心的 ctest 编译并测试这个头文件，pytest 核对头文件里的版本和 `versions.yaml` 一致。
- **模板（`tools/conformance/templates/package/`）：**
  - `CMakeLists.txt`（`DORA_ROOT` 必填，构建 `build/<驱动>_node`，`ctest` 跑核心逻辑测试和"没有 ROS"检查）；
  - `src/<驱动>_core.{h,cpp}`：约定的状态机（撤防启动、武装条件、急停、命令超时、上游断开、停止序列、`state` 节奏），完整、不碰硬件；
  - `src/<驱动>_link.{h,cpp}`：硬件链路（TODO：打开、读反馈、发运动和模式命令）；
  - `src/<驱动>_node.cpp`：dora 外壳（完整）；
  - `tests/test_<驱动>_core.cpp`：不依赖 gtest 的小测试；
  - 替身 `double/fake_<驱动>.py`（stdin/stdout 协议已做，硬件 TODO），配置默认值，驱动描述（`node.path: build/<驱动>_node`，相对包根）。
- **证明：** 用模板在核心外（`/home/demo/dora_nav_x/work/r2/`）生成演示包 `demo-cpp-dora-node`：车 `demo_cpp_ackermann`（阿克曼，参数同 `ref_ackermann`，场地用核心的 `sim_box_3p2x4p6`），链路填成 `ref_ackermann` 的自编测试协议（只认 vcan，替身是 `fake_ackermann_base.py` 的拷贝）。构建、`render --package --workspace`、L0、L1（vcan0）、能做就 L2。

### b. `new_kit.py --package <目录>`

- `new_kit.py <车> --package <目录> [--lang python|cpp] [--package-name 名] [--site 名] [--new-driver 名 | --driver 名] [--kinematics] [--lidar] [--imu]`。
- 目录不存在或为空：写完整骨架——清单 1.0（`requires` 按 `contracts/versions.yaml` 的当前版本填 `">=X.Y,<X+1"`，`sensor_formats` 取所选雷达 / IMU 驱动的格式，`verified: []`，`provides`），`robots/<车>/robot.yaml`、`kit.yaml`，`robots/_drivers/<驱动>.yaml`（路径相对包根，`implemented: false`），`sites/<场地>/site.yaml`（TODO），适配器骨架（Python：`<py 包>/core.py`、`link.py`、`chassis_node.py`、`nodes/*.py`、`pyproject.toml`；C++：上面 a），替身骨架，测试，README、`.gitignore`。
- 目录已经是包（有清单）：只加这台车（和新驱动）的文件，提示把它们写进 `provides`。
- 包里不给 `--driver` / `--new-driver` 时，新驱动默认叫 `<车>_base`。`--driver` 在包和核心里找。
- 什么都不覆盖：有任何目标已存在就一个都不写，退出 2。树内（不带 `--package`）的行为和输出不变。
- 测试：骨架的形状、清单能被 `read_manifest` 读、填好 TODO 后包的 L0（`static.*`）通过（两种语言）；Python 骨架自带的测试能跑过；C++ 骨架能用 cmake 构建并通过自带测试（有 dora C API 时）。

### c. 从工作区开机自启和停止

- `apps/common/autostart.sh`、`autostop.sh` 加两个可选变量：`NAV_WORKSPACE`（工作区）和 `NAV_PACKAGE`（车型包，要和 `NAV_WORKSPACE` 一起给）。给了 `NAV_WORKSPACE` 时：`render.py ... --workspace $NAV_WORKSPACE [--package $NAV_PACKAGE]`，`NAV_APPS_DIR` 写名字时指 `<工作区>/apps/<名字>`；其余（完整性检查、最后一次好的生成、等待、`.started_name`、可视化桥）不变。没给时和现在一模一样（Tracer 的包装脚本、Orin 已装的单元照用）。
- `install_autostart.sh <apps_dir> [--workspace W [--package P]] [--enable]`：单元里多 `Environment=NAV_WORKSPACE=…`、`NAV_PACKAGE=…` 两行，从 `W/apps/<apps_dir>/gen/bringup.env` 取车的信息。不带 `--workspace` 时写出的单元和现在逐字节相同（测试）。
- **回滚：** 先 `systemctl --user stop dora-nav`（按工作区的 `.started_name` 停），再不带 `--workspace` 重装单元、启动。数据流名字来自档案，同一台车两边一样，所以就算顺序弄错，`autostop.sh` 停的也是同一个名字。写进 `apps/common/README.md` 并测试（工作区 → 树内 → 工作区，桩 dora）。
- 测试（不碰 systemd，照现有 `test_viz_overlay.py` 的做法：桩 dora、真 `render.py`、草稿树）：车型包 + 工作区启动和停止；树内机器人（go2_mid360）不受影响；`NAV_PACKAGE` 没有 `NAV_WORKSPACE` 拒绝；`NAV_APPS_DIR` 不对拒绝；单元文件。
- **容器里的真跑（dora 是真的）：** Hunter 包的一个 vcan 变体（拷到 `work/r2/`，底盘口 `vcan0`、雷达网络在 `lo`、IMU 口不存在：只听不发，不碰 can0、不碰真 IMU），`autostart.sh` 从工作区起 `hunter-nav`，`dora list` 看到 Running，`autostop.sh` 停掉；然后回滚到树内入口的演示用桩 dora（树内的 Hunter 档案用 can0，不能真起）。

### d. 文档

- `docs/INSTALL_x86.md`、`INSTALL_Orin.md`、`INSTALL_310P.md`：dora 1.0.0 → 1.1.0（命令行、C API、`dora-rs` 三者一致），以及查出来的其它过时内容。
- `docs/INTEGRATION.md`：第 2 节去掉"INSTALL 还是 1.0.0"，第 7 节开机自启加工作区，第 9 节写 C++ 模板、`new_kit --package`、从工作区自启和回滚，删掉"还没做"。
- `apps/common/README.md`、`tools/conformance/README.md`、`contracts/README.md`（C++ 头文件）。

## 任务

1. 计划（本文件），先提交。
2. `contracts/cpp/`：头文件、核心 ctest、版本一致的 pytest。
3. 模板和 `new_kit.py --package`（Python、C++），单元测试。
4. 演示 C++ 包：生成、填链路、构建、L0、L1、L2。
5. 工作区开机自启：脚本、单元模板、测试、容器真跑、回滚演示。
6. 文档。
7. 回归：README 那一组 pytest（+ `modules/interface/nav_command`）、ctest -j6、selftest 25/25、Tracer L2（`C2.state_rate` 偶发就重跑一次）、Hunter L2、ref_ackermann L2（用重新构建的 Studio 桥），三个包的 L0（Hunter、Tracer、演示 C++）。
8. 进度、总纲第 6 节 R2 一行。

## 验收

- 演示 C++ 包在核心外构建，`--package/--workspace` 生成，L0 通过，L1（vcan0）通过；L2 能做就做。
- `new_kit --package` 生成的 Python 和 C++ 骨架：清单 1.0 能读，填完 TODO 后 L0 通过（测试）。
- 工作区自启和停止：测试通过；容器里真起真停 Hunter 包的 vcan 变体；回滚到树内入口有文档、有测试。
- Tracer 行为和生成结果不变（golden），R1 的指纹测试照过。
- 回归全过。

## 已知限制（预先）

- 头文件是拷进包的：核心升级约定后，包要自己重新拷（或者用 `DORA_NAV_ROOT`）。清单的 `requires.chassis_contract` 管兼容，拷贝的头文件只是帮助代码。
- 不在宿主机装单元：`install_autostart.sh` 只在草稿目录里用 `NAV_UNIT_DRYRUN=1` 测。
- 树内 Hunter 档案用 can0，所以回滚到树内入口只用桩 dora 演示，不真起。

## 进度

**2026-11-30：完成**（Xavier）。a–d 都做了；和计划不同的地方见"偏差"。

**提交（DORA_NAV，`feature/hunter-se`，都只在本地）：**
- `af9765c` 本计划；
- `1ffc479` C++ 模板、`new_kit.py --package`、`contracts/cpp` 头文件；
- `a960e86` 从工作区开机自启（`NAV_WORKSPACE`、`NAV_PACKAGE`、`install_autostart.sh --workspace`）；
- `cfb95a1` 容器里没有 `ping` / `ip` 时的等待（第一次真跑发现的）；
- `d00ff2f` 文档（`INSTALL_*`、`INTEGRATION.md` 第 9 节、各 README）；
- 本提交：进度和总纲第 6 节。

**车型包（本地提交，没推送）：**
- 演示 C++ 包 `demo-cpp-dora-node`（新，本地 git：`/home/demo/dora_nav_x/work/r2/demo-cpp-dora-node`）：`5f3ff6e` 生成并填好，`04b2006` 档案的口改成 `can_demo`，`5261413` `verified`（核心 `d00ff2f`，L0–L2 67 PASS），`kit.yaml` `claims: 2`；
- Hunter 包 `bc0ea06`：README 加"从工作区启动"一节。Tracer 包没改。

**a. C++ 模板需要核心的什么：** 构建时不需要核心的任何内部文件。依赖只有 dora C 节点 API 1.1.0（`DORA_ROOT`，第三方）、nlohmann-json、C++17，以及新的公开头文件 `contracts/cpp/include/dora_nav/chassis_contract.hpp`：
- 内容：约定版本宏（1.1，pytest 核对 `versions.yaml`），`cmd_vel` / `arm` / `estop` 的解析（坏的急停消息当急停），阿克曼和差速的换算与限幅，`state` 的必填字段和节奏；
- 只有头文件，核心的 ctest 测它（`contracts/cpp`，ctest 多 1 项）；
- `new_kit` 拷一份进包（`third_party/dora_nav/`，头部写来源），`-DDORA_NAV_ROOT=<检出>` 改用核心那份。

模板里的适配器分三块：约定逻辑 `<驱动>_core`（完整，不碰硬件，有不依赖 gtest 的测试）、硬件链路 `<驱动>_link`（`TODO`，没写之前节点退出 2）、dora 外壳 `<驱动>_node`（完整）。Python 模板同样分 `core.py`、`link.py`、`chassis_node.py`。

**演示 C++ 包：**
- 用 `new_kit.py demo_cpp_ackermann --package … --lang cpp --kinematics ackermann --new-driver demo_cpp_base --site demo_box_3p2x4p6` 生成；
- 填的东西：档案（`ref_ackermann` 的测试值）、场地（`sim_box_3p2x4p6` 的拷贝，地图在包里）、驱动描述、链路（自编的 `ref_ackermann` 测试协议走 SocketCAN，只认 vcan；编解码 `src/ref_protocol.h`，有测试）、替身（`fake_ackermann_base.py` 的拷贝）；
- 在核心树外 `cmake` 构建，ctest 3/3；
- `render.py --package --workspace` 写进 `/home/demo/dora_nav_x/ws/demo_cpp`；
- L0 10 PASS；L0–L2（L1 用 vcan0 上的替身，L2 仿真 A–D）：67 PASS，0 FAIL / SKIP。做了两次（开发中一次，回归里在 `d00ff2f` 上又一次）。

**b. `new_kit --package`：**
- 用法见 `docs/INTEGRATION.md` 第 9 节；
- 测试 `tools/conformance/tests/test_new_kit_package.py`（23 项）：
  - 形状；
  - 清单 1.0 能被 `read_manifest` 读、`requires` 等于当前版本、`verified: []`；
  - 驱动描述的路径相对包根；
  - 没填时 L0 指出 `TODO`；
  - 两种语言 × 两种运动学填好以后 L0 全过；
  - Python 骨架自带 10 项测试通过；
  - C++ 骨架在树外构建、自带 ctest 通过；
  - 没写链路的节点退出 2；
  - 头文件拷贝和版本；
  - 往已有的包加第二台车；
  - 各种拒绝什么都不写。
- 树内模式不变（`test_new_kit.py` 照过）。

**c. 从工作区开机自启：**
- `autostart.sh` / `autostop.sh` 认 `NAV_WORKSPACE`、`NAV_PACKAGE`。`install_autostart.sh <apps_dir> --workspace W [--package P]` 在单元里加两行 `Environment=`，不带时写出的单元和改之前逐字节相同（手工比过，测试也比）。
- 测试（`apps/common/test_viz_overlay.py`，真 `render.py`、桩 dora，新增 18 项）：
  - 工作区启动和停止（go2）；
  - 车型包启动和停止；
  - 包的版本不合就不启动；
  - 设置不对时拒绝；
  - 回滚：工作区 → 树内 → 工作区，以及顺序弄错的情况；
  - 单元文件。
- **容器里真跑（dora 是真的）：**
  - 用 Hunter 包的拷贝 `work/r2/hunter_vcan_pkg`：底盘 `vcan0`、雷达在 `lo`、IMU 口不存在；
  - `autostart.sh`（`NAV_WORKSPACE=/home/demo/dora_nav_x/ws/r2_hunter_vcan`、`NAV_PACKAGE`）生成、等 vcan0、`dora start`：`hunter-nav` Running，15 个节点，适配器"on vcan0; disarmed (listening only)"；
  - `autostop.sh` 停掉并 `dora destroy`，适配器"stopped (stop), 0 stop frames"；
  - can0 的 TX 计数前后不变（34693）；
  - 之后重新 `dora up`。
  - 日志：`logs/r2_autostart_hunter_ws.log`、`logs/r2_autostop_hunter_ws.log`。
- **回滚到树内入口：** 只用桩 dora 测了（树内的 Hunter 档案用 can0，不能真起）。步骤写在 `apps/common/README.md` 和 `docs/INTEGRATION.md` 第 9 节。

**d. 文档：**
- `INSTALL_x86 / Orin / 310P`：
  - dora 1.0.0 → 1.1.0（命令行、`dora-rs`、C API 从 v1.1.0 构建，三者一致）；
  - 运行一节改成生成数据流 + `dora start`；
  - Orin 那份去掉装 ROS 的一行，改成 apt 装的库；
  - 补上 libpcap 1.10.5、small_gicp、kiss_matcher，g2o 的 tag。
- `INTEGRATION.md`：
  - 第 2 节去掉"INSTALL 还是 1.0.0"；
  - 第 7 节写工作区启动；
  - 第 9 节写 `new_kit --package`、C++ 包、从工作区自启和回滚，删掉"还没做"。
- `apps/common/README.md`、`tools/conformance/README.md`、`contracts/README.md`。

**回归（核心 `d00ff2f`，Studio 桥用 `build/nav-bridge-git-target/release`）：**
- pytest（README 那一组 + `nav_command`）：1525 过（R1 时 1502，新增 23）；
- `apps/common/test_viz_overlay.py`：100 过；
- ctest -j6：522/522（多了 `chassis_contract_hpp`）；
- selftest：25/25；
- Tracer L2：第一次 `C2.state_rate` 0.31 s（已知偶发，上限 0.3），重跑一次：65 PASS，L2（含 `static.golden`）；
- Hunter L2（`hunter_se` + `area_3p2x4p6_20261127`）：67 PASS；
- ref_ackermann L2：67 PASS；
- 包的 L0：Hunter 10 PASS，Tracer 10 PASS；
- 演示 C++ 包 L0–L2：67 PASS；
- 温度最高 50 °C。

**偏差：**
1. **R1 留下的测试问题：** `apps/common/test_viz_overlay.py` 从 R1（`5364ffe`）起整个文件在会话 fixture 就失败。原因是草稿仓库没拷 `contracts/`，而 R1 以后的 `render.py` 要读 `versions.yaml`。R1 的回归没跑这个文件。`a960e86` 修好了。
2. **容器里没有 `ping` 和 `ip`：** 以前 CLAUDE.md 里写的容器内 `autostart.sh` 命令会一直等雷达。现在没有 `ping` 就跳过等雷达（stderr 说一声），没有 `ip` 就读 `/sys/class/net/<链路>/flags`。有这两个命令的主机（Orin）不变。这两条回退没有单元测试：干跑会跳过等待，只在容器真跑时验证过。
3. **一包一个适配器：** 往已有的包加车时只能 `--driver` 复用驱动，`--new-driver` 拒绝。
4. **档案的口不能等于替身的口：** 演示包的档案口不能写 `vcan0`。一致性工具拒绝档案的"真实链路"等于替身的绑定，所以改成 `can_demo`，像 `ref_ackermann` 的 `can_ref`。因为这样，演示包本身不能用 `autostart.sh` 真起，真起用的是上面 Hunter 包的 vcan 拷贝。
5. **模板测试依赖：** 模板生成的 `tests/test_package_files.py` 要 pyyaml。C++ 包的 ctest 不需要 Python。
6. **没有改目录布局：** 开机脚本还在 `apps/common/`，没有挪到 `deploy/`（总纲第 9 节，等 R4）。模板放在 `tools/conformance/templates/package/`。

**还剩：**
- 推送（DORA_NAV、Hunter 包、演示包）等用户说；演示包要不要有远程仓库由用户定。
- 宿主机上的 systemd 单元：没装，要用户同意。
- R3：Hunter 包对齐树内最新改动，两个包从工作区在同一个核心上验收；Tracer 在 Orin 上的部署切换（R4，Orin 会话）。
- 一个包多个适配器：以后要用到时再做。
