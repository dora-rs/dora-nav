# Hunter SE 计划 1：准备和传感器 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 做完设计的阶段 0（准备、可行性试验、硬件事实、CAN 只听）和阶段 1。阶段 1 把 Helios-16P 和 HWT9073-485 接进 dora_nav：驱动、档案，以及 super_lio 和 hdl 读 `XYZITRR`。做完以后，台架上能看到实时点云、IMU，super_lio 的里程计静止时不漂。

**Architecture:**
- RoboSense 用现有的 `rslidar_sdk` 节点，只改成从参数读配置路径。WIT 写一个新的 C++ 节点，用 Modbus RTU 轮询。
- 档案加 `sensors.imu`；驱动描述加 `imu` 类和 `point_format` 字段；数据流模板加 `@IMU@` 和 `@IMU_NODE@`。
- super_lio 的外壳和 hdl 各自加一个 `XYZITRR` 读法。super_lio 的核心不动。

**Tech Stack:** C++17、CMake、GTest、nlohmann-json、yaml-cpp、termios（模块）；Python 3.11、PyYAML、pytest（`tools/profile`）；dora 1.1.0。

**Spec:** `docs/superpowers/specs/2026-11-26-hunter-se-ackermann-design.md`（`49e1f05`）。路线图：`docs/superpowers/plans/2026-11-26-hunter-se-roadmap.md`。

## Global Constraints

- **不依赖 ROS。** 新的和改动的代码不引用 ROS 头文件，不链接 `/opt/ros` 下的任何库（包括 OMPL）。每个新的或改动的 C++ 模块都有一条 `no_ros_<模块>` ctest，照 `modules/planner/global_planner/astar_planner_dora/CMakeLists.txt:18` 写。新节点二进制的 `ldd` 里不能有 `/opt/ros`。
- **super_lio 的 `core/` 一行不改**，ctest `super_lio_provenance` 照过。
- **Tracer 不变。** `tools/profile/tests` 的 golden 测试照过（解析后比较）；计划末尾 Tracer 的 L2 照过。
- 只在 worktree `~/nvme/dora-lab/tmp/DORA_NAV-hunter`（分支 `feature/hunter-se`）里改。部署的检出 `~/nvme/DORA_NAV` 不动；不推送。
- 提交时用这个仓库现有的作者：`A=$(git log -1 --format=%an 831fe26); E=$(git log -1 --format=%ae 831fe26); git -c user.name="$A" -c user.email="$E" commit ...`。提交信息末尾带 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。
- **编译：** `source ~/dora-lab/env.sh; export TMPDIR=$HOME/nvme/dora-lab/tmp; cmake --build build -j4`，在 worktree 里做。第一次配置照 `~/dora-lab/README.md`：`cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDORA_ROOT=$HOME/dora-lab/deps/install/dora -DCMAKE_PREFIX_PATH=$HOME/dora-lab/deps/install`。注意温度。
- **Python** 用 `source ~/dora-lab/env.sh` 之后的 `python3`。不装包：这台机器没有 pyserial，也没有 matplotlib，只用标准库和已有的 numpy、PyYAML。
- **硬件。** 接线、改设备设置、在 CAN 上监听，都要先问用户，用户说 go 才做。sudo 由用户在另一个终端执行。不碰 `can_usb`（Tracer 的），除非用户明确把它接到 Hunter 上。
- 仓库外的实验目录是 `~/nvme/dora-lab/hunter/`（`vendor/`、`answer_key/`、`facts/`、`spike/`、`bench/`），不进 git。
- **阿克曼车的 `base_footprint`** 取**后轴中点在地面上的投影**。这是计划的决定：单车模型和 Hybrid-A* 都以后轴为参考点。所有安装位置都相对它来量。

## Review Focus

1. Helios 的一帧里有 NaN 点，或者所有点都被过滤掉：super_lio 和 hdl 跳过这一帧并计数，不崩，也不把空帧交给核心。测试在 Task 1.5、1.6。
2. `XYZITRR` 一帧里点的时间不是单调的（RoboSense 按线束和列排列）：super_lio 的外壳按时间排序，结束时间取最大的那个。测试在 Task 1.5。
3. IMU 串口：应答超时、CRC 错、从站地址不对、半截帧。驱动计数并报警，继续轮询，从坏帧里不发出任何样本。测试在 Task 1.4。
4. IMU 的串口设备被拔掉再插上：节点每 1 s 重试打开，不退出，也不发旧样本。测试在 Task 1.4。
5. 档案里 `sensors.lidar.imu_in_lidar` 和 `sensors.imu` 都写了，或者都没写：报错，并写出两个字段名。测试在 Task 1.2。

---

## 阶段 0：准备

### Task 0.1：实验目录和厂家资料（仓库外）

**Files:**
- Create: `~/nvme/dora-lab/hunter/README.md`
- Create: `~/nvme/dora-lab/hunter/facts/hardware_facts.md`
- Create: `~/nvme/dora-lab/hunter/answer_key/README.md`
- Create: `~/nvme/dora-lab/hunter/vendor/`

- [ ] **Step 1:** 建目录。`git clone --depth 1 https://github.com/agilexrobotics/agx_sdk ~/nvme/dora-lab/hunter/vendor/agx_sdk`，把提交号记进 `README.md`。
- [ ] **Step 2:** 打开 `vendor/agx_sdk/docs/HUNTER_UserManual_v1.2.6_S.pdf`，看它是不是 Hunter SE 的手册（看封面和规格表）。结论写进 `README.md`。
- [ ] **Step 3:** 向用户要三份资料，放进 `vendor/`：
  - Hunter SE 用户手册（如果上一步不是 SE 的）；
  - RS-Helios-16P 用户手册；
  - HWT9073-485 的说明书和 Modbus 寄存器表。
  
  拿不到哪一份，就在 `README.md` 里写明缺哪份。
- [ ] **Step 4:** 写 `facts/hardware_facts.md` 模板。每一项写成"值 / 怎么量的 / 日期 / 谁量的"：
  - 车外形长 × 宽 × 高；
  - 轮距、轴距（能量就量）；
  - 后轴中点到车头、车尾的距离；
  - Helios 安装位置（xyz、rpy，相对后轴中点地面投影）；
  - IMU 安装位置（同上）；
  - Helios 的 IP、目的 IP、MSOP 和 DIFOP 端口；
  - IMU 的 `/dev/serial/by-id/` 路径、Modbus 地址、波特率；
  - Hunter 接的 CAN 口。
  
  只写量到的值，不写解读。
- [ ] **Step 5:** 写 `answer_key/README.md`：这里放阶段 0 得出的解读（协议版本、转向角含义、使能帧、超时、遥控接管怎么报）。这是审查员的标准答案，代理的 worktree 里不能有它（设计 §9）。

完成判据：四个路径都在；`README.md` 写清了有什么、缺什么。

### Task 0.2：可行性试验（一次性，不进仓库）

**Files:**
- Create: `~/nvme/dora-lab/hunter/spike/feasibility.py`（只用标准库和 numpy）
- Create: `~/nvme/dora-lab/hunter/spike/REPORT.md`
- Create: `~/nvme/dora-lab/hunter/spike/case_*.svg`（手写 SVG）

- [ ] **Step 1:** 在 `feasibility.py` 里写一个最小的 Hybrid-A*：
  - 状态 (x, y, yaw)；栅格 0.05 m；yaw 分 72 箱。
  - 运动基元：前进、倒车，各配 5 个转向角（−δmax、−δmax/2、0、δmax/2、δmax），沿圆弧走 0.10 m，δmax = atan(L / R)。
  - 代价：长度，倒车 ×2，每次换向 +1.0 m。启发式：到目标的欧氏距离。
  - 到达：位置差 ≤ 0.10 m，朝向差 ≤ 5°。每个用例上限 60 s。
  
  试验不需要 Reeds-Shepp 解析扩展。
- [ ] **Step 2:** 场景：
  - 区域 3.2 m（y）× 4.6 m（x），四周是墙；
  - 车体是 0.82 × 0.64 m 的矩形，后轴中点到车尾 r = 0.15 m（假设，用户量到实际值后重跑）；
  - 碰撞时车体每边外扩 0.15 m（停车区 0.10 + 余量 0.05）。
  
  参数网格：R ∈ {1.6, 1.9, 2.2} m，L ∈ {0.55, 0.65} m。起点 (1.0, 1.6, 0°)。
- [ ] **Step 3:** 四个用例：
  - A 正前方 1 m：(2.0, 1.6, 0°)
  - B 侧移 0.5 m：(2.5, 2.1, 0°)
  - C 转 90°：(2.3, 1.6, 90°)
  - D 掉头：(1.0, 1.6, 180°)
  
  如果"四周是墙"这一点不确定（待确认第 4 条），D 另外按"四周开放、只限车体在区域里"再跑一次。
- [ ] **Step 4:** 运行 `python3 feasibility.py`，每种组合输出：有没有解、换向次数、路径长度、展开的节点数、用时。画出每个用例的 SVG。
- [ ] **Step 5:** 写 `REPORT.md`：结果表、能做和不能做的动作，以及对场地和 `test_goals` 的建议。**拿给用户看，让用户决定**场地和测试目标（比如是否放宽余量、换场地、只用 A–C）。决定记进进度文档。

完成判据：用户确认了 L2 和 L4 用的目标类型。计划 2 依赖这个结论。

### Task 0.3：接线（用户做，车不动）— 要 go

- [ ] **Step 1（用户）：**
  - 用 RSView 或网页把 Helios 改成 IP 192.168.2.200、目的 IP 192.168.2.50；
  - Helios 接 eno1（Mid-360 也在 eno1 上时加交换机；Helios 的端口 6699、7788 和 Mid-360 的不冲突）；
  - USB 转 485 适配器和 HWT9073 上电（5–36 V）。
- [ ] **Step 2（用户，sudo）：** 给适配器加一条 udev 规则，按它的 `/dev/serial/by-id/` 序列号匹配，`MODE="0660", GROUP="nvidia"`。然后 `sudo udevadm control --reload && sudo udevadm trigger`。用 udev 而不是 `dialout` 组，是因为加组要重新登录，dora 的 daemon 才能拿到权限。
- [ ] **Step 3（我，只读）：**
  - `ping -c3 192.168.2.200`；
  - `ls -l /dev/serial/by-id/`；
  - `test -r <dev> -a -w <dev> && echo rw`。
  
  结果写进 `facts/hardware_facts.md`。

完成判据：三项都通过。

### Task 0.4：Hunter CAN 只听（确定协议版本）— 要 go

- [ ] **Step 1（用户）：** Hunter 上电，遥控器在手上，车停着（轮子垫起来或在空地上）。把它的 CAN 接到用户指定的适配器上。然后（sudo）以**只听模式**起口：`sudo ip link set <can> up type can bitrate 500000 listen-only on`。只听模式下不应答也不发送。
- [ ] **Step 2（我）：** `timeout 10 candump -t a <can> > ~/nvme/dora-lab/hunter/answer_key/candump_$(date +%Y%m%d_%H%M).log`，然后统计每个帧 ID 的频率和字节。
  - V2 的特征：0x211（系统状态，约 5 Hz）、0x221（运动状态，约 50 Hz，第 6–7 字节是转向角，int16，单位 0.001 rad）。
  - 老协议是另一组 ID，速度和转向用百分比编码（`agx_sdk` 的 `hunter_base.cpp`）。
- [ ] **Step 3（用户配合）：** 用户拨一下遥控器的模式开关、转一下方向（不走车），我再听 10 s，看 0x211 的 `control_mode` 怎么变、0x221 的转向角怎么变。
- [ ] **Step 4：** 结论写进 `answer_key/protocol.md`：协议版本、帧 ID 和频率、`control_mode` 的取值、转向角的单位和正负号。这个文件不给代理。
- [ ] **Step 5（用户）：** `sudo ip link set <can> down`。

完成判据：`answer_key/protocol.md` 写好了。

### Task 0.5：Orin 换车时的 Tracer 自启（条件）— 要 go

只有 Orin 要装到 Hunter 上的时候才做。阶段 1 的台架可以在 Orin 留在 Tracer 上时做，这时不需要这一步。
- [ ] **Step 1（用户同意后）：** `systemctl --user disable --now dora-nav`，然后在进度文档里记下"实验结束要 `enable --now`"。

---

## 阶段 1：传感器

### Task 1.1：`rslidar_dora_node` 从参数读配置路径

**Files:**
- Create: `modules/drivers/rslidar_sdk/node/config_path.h`
- Modify: `modules/drivers/rslidar_sdk/node/rslidar_dora_node.cpp:86`
- Modify: `modules/drivers/rslidar_sdk/CMakeLists.txt`（GTest 目标 `test_rslidar_dora_node`；ctest `no_ros_rslidar_sdk`）
- Test: `modules/drivers/rslidar_sdk/test/test_config_path.cpp`

**Interfaces:**
- Produces: `std::string rslidar_dora::configPath(int argc, char** argv)`。有 `argv[1]` 并且不为空时返回它，否则返回 `"../modules/drivers/rslidar_sdk/config/config.yaml"`（原来的值）。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(ConfigPath, DefaultWithoutArg) { char a0[] = "node"; char* v[] = {a0};
  EXPECT_EQ(rslidar_dora::configPath(1, v), "../modules/drivers/rslidar_sdk/config/config.yaml"); }
TEST(ConfigPath, ArgWins) { char a0[] = "node", a1[] = "gen/lidar.json"; char* v[] = {a0, a1};
  EXPECT_EQ(rslidar_dora::configPath(2, v), "gen/lidar.json"); }
TEST(ConfigPath, JsonLoadsAsYaml) {   // the generator writes gen/lidar.json; yaml-cpp must read it
  // write {"common":{"msg_source":1,"send_point_cloud_dora":true},
  //        "lidar":[{"driver":{"lidar_type":"RSHELIOS_16P","msop_port":6699}}]} to a temp file
  const YAML::Node c = YAML::LoadFile(path);
  EXPECT_EQ(c["lidar"][0]["driver"]["lidar_type"].as<std::string>(), "RSHELIOS_16P");
  EXPECT_EQ(c["lidar"][0]["driver"]["msop_port"].as<uint16_t>(), 6699); }
```

- [ ] **Step 2:** 编译，跑 `ctest --test-dir build -R rslidar`。预期：编译失败（`configPath` 不存在）。
- [ ] **Step 3:** 写 `config_path.h`。`rslidar_dora_node.cpp:86` 改成 `std::string config_path = rslidar_dora::configPath(argc, argv);`。
- [ ] **Step 4:** `ctest --test-dir build -R "rslidar|no_ros_rslidar"`。预期：全部 PASS。
- [ ] **Step 5:** 提交 `feat(rslidar): config path from argv[1] (default unchanged); no-ROS check`。

### Task 1.2：档案的独立 IMU、`imu` 类驱动、`point_format`、`@IMU@`

**Files:**
- Modify: `tools/profile/profile_lib/schema.py`
  - 可选的 `sensors.imu`：`driver` 必填，`mount` 必填（`_pose(True, False)`），`accel_unit` 默认 `"g"`，`params` 默认 `{}`；
  - 驱动的 `kind` 接受 `imu`；
  - 驱动可选字段 `point_format`，取值 `MID360`、`XYZITRR`、`XYZI`。
- Modify: `tools/profile/profile_lib/render_configs.py`
  - `_DRIVERS["imu"] = "imu.json"`；
  - `_render_driver` 对 `imu` 类像 `chassis` 那样并入 `sensors.imu.params`；
  - `_derive_hdl`、`_derive_super_lio` 支持独立 IMU；
  - 驱动有 `point_format` 时推出 hdl 的 `scan_matching.input_format`。
- Modify: `tools/profile/profile_lib/render_dataflow.py`
  - `DRIVER_KEYS` 加 `point_format`；
  - 加占位符 `@IMU@` 和 `@IMU_NODE@`。`@IMU_NODE@` 为空时整行删掉。
- Modify: `tools/profile/templates/dataflow_common.yml`
  - 第 24、31 行的 `@LIDAR@/imu` 改成 `@IMU@/imu`；
  - `@LIDAR_NODE@` 后面加一行 `@IMU_NODE@`；
  - 开头的说明里写上这两个占位符。
- Modify: `robots/_drivers/livox_mid360.yaml`：加 `point_format: MID360`。
- Test: `tools/profile/tests/test_separate_imu.py`（新）。测试档案写进 `tmp_path/robots/<名字>/robot.yaml`，用 `load_robot` 和 `render_configs(robot, site, {}, REPO)`，照 `test_go2_draft.py` 的写法。

**Interfaces:**
- Produces（Task 1.3、1.4、1.7 要用）：
  - 档案的 `sensors.imu` 字段；
  - 驱动描述的 `kind: imu`，生成文件 `gen/imu.json`；
  - 驱动字段 `point_format`；
  - 模板的 `@IMU@`：有 `sensors.imu` 时是 IMU 驱动的 `node.id`，否则等于 `@LIDAR@`。

- [ ] **Step 1: 写失败的测试**（测试档案的雷达用 `livox_mid360`，等 Task 1.3 有了 Helios 驱动以后再加 Helios 的用例）

```python
def test_both_imu_sources_is_an_error(tmp_path):        # Review Focus 5
    # sensors.lidar.imu_in_lidar AND sensors.imu -> ProfileError naming both fields
def test_no_imu_source_is_an_error(tmp_path):           # Review Focus 5
def test_separate_imu_super_lio_extrinsics(tmp_path):
    # lidar mount xyz (0.10, 0, 0.60); imu mount xyz (0.00, 0.05, 0.40); both rpy 0
    sl = render_configs(...)["super_lio.yaml"]   # read lio.extrinsic.* from the ros__parameters block
    assert lidar_imu[:3] == approx([0.10, -0.05, 0.20])               # the lidar in the IMU frame
    assert lidar_imu[3:] == approx([1, 0, 0, 0, 1, 0, 0, 0, 1])
    assert odom_robo == approx([0.0, 0.05, 0.40, 0.0, 0.0, 0.0])
def test_separate_imu_matches_equivalent_imu_in_lidar(tmp_path):
    # imu mount with rpy (0, 0, 1.5708); a second profile with imu_in_lidar = inverse(lidar.mount) * imu.mount:
    # super_lio.yaml and hdl.json extrinsics equal to 1e-6
def test_hdl_accel_unit_from_separate_imu(tmp_path):    # sensors.imu.accel_unit "g" -> hdl imu.acceleration_unit "g"
def test_point_format_derives_hdl_input_format():       # tracer: hdl.json scan_matching.input_format == "MID360"
def test_tracer_dataflow_imu_wiring_unchanged():        # tracer render: super_lio and hdl imu source "livox/imu",
                                                        # no line containing "@IMU" left in the dataflow
```

- [ ] **Step 2:** `python3 -m pytest -q tools/profile/tests/test_separate_imu.py`。预期：FAIL。
- [ ] **Step 3:** 照上面的 Files 实现。独立 IMU 时：
  - `imu_in_lidar = compose(inverse(lidar.mount), imu.mount)`，然后沿用现有的 `_derive_super_lio` 公式；
  - `odom_robo` 取 `imu.mount`；
  - hdl 的 `acceleration_unit` 取 `sensors.imu.accel_unit`。
- [ ] **Step 4:** `python3 -m pytest -q tools/profile/tests tools/conformance/tests`。预期：全部 PASS（golden 不变）。
- [ ] **Step 5:** 提交 `feat(profile): separate IMU (sensors.imu, imu drivers), driver point_format, @IMU@ in the template`。

### Task 1.3：Helios-16P 驱动描述

**Files:**
- Create: `modules/drivers/rslidar_sdk/config/helios16p_default.json`：`config.yaml` 的 JSON 版。`lidar_type: RSHELIOS_16P`，`msop_port 6699`，`difop_port 7788`，`imu_port 0`，`host_address "0.0.0.0"`，`min_distance 0.2`，`max_distance 150`，`use_lidar_clock false`，`ts_first_point true`，`dense_points true`，`msg_source 1`，`send_point_cloud_dora true`。不加 `_comment`：雷达配置由厂家 SDK 解析，`render_configs` 会删掉它。
- Create: `robots/_drivers/rslidar_helios16p.yaml`：
  - `name: rslidar_helios16p`，`kind: lidar`，`implemented: true`，`point_format: XYZITRR`；
  - `config.default` 指向上面的文件；
  - `from_profile`：`"lidar[0].driver.host_address": sensors.lidar.network.host_ip`、`"lidar[0].driver.msop_port": sensors.lidar.network.msop_port`、`"lidar[0].driver.difop_port": sensors.lidar.network.difop_port`；
  - `node`：`id: rslidar`，`path: ../../build/modules/drivers/rslidar_sdk/rslidar_dora_node`，`args: "@GEN@/lidar.json"`，`env: {POINT_CLOUD_FORMAT: XYZITRR}`，`outputs: [pointcloud]`。
- Test: `tools/profile/tests/test_separate_imu.py`（加用例）

**Interfaces:**
- Consumes: Task 1.1 的 `configPath`（节点的 `args`）；Task 1.2 的 `point_format`。
- Produces: 驱动 `rslidar_helios16p`，节点 id `rslidar`，输出 `pointcloud`（XYZITRR）。

- [ ] **Step 1: 写失败的测试**

```python
def test_helios_lidar_config(tmp_path):   # profile: sensors.lidar.driver rslidar_helios16p, network host_ip 192.168.2.50,
                                          # msop_port 6699, difop_port 7788; sensors.imu present
    d = render_configs(...)["lidar.json"]["lidar"][0]["driver"]
    assert d["lidar_type"] == "RSHELIOS_16P" and d["host_address"] == "192.168.2.50"
    assert d["msop_port"] == 6699 and d["difop_port"] == 7788 and d["use_lidar_clock"] is False
def test_helios_hdl_input_format_xyzitrr(tmp_path):   # hdl.json scan_matching.input_format == "XYZITRR"
```

- [ ] **Step 2:** 跑测试。预期：FAIL。
- [ ] **Step 3:** 写两个文件。
- [ ] **Step 4:** `python3 -m pytest -q tools/profile/tests`。预期：PASS。
- [ ] **Step 5:** 提交 `feat(drivers): rslidar_helios16p driver description (XYZITRR, host clock)`。

### Task 1.4：HWT9073-485 驱动 `wit_imu_dora`

**Files:**
- Create: `modules/drivers/wit_imu_dora/CMakeLists.txt`：节点、GTest、`no_ros_wit_imu_dora`。在顶层 `CMakeLists.txt` 里加 `add_subdirectory`。
- Create: `modules/drivers/wit_imu_dora/src/modbus_rtu.h`、`.cpp`
- Create: `modules/drivers/wit_imu_dora/src/wit_hwt9073.h`、`.cpp`
- Create: `modules/drivers/wit_imu_dora/src/serial_port.h`、`.cpp`
- Create: `modules/drivers/wit_imu_dora/src/wit_imu_dora_node.cpp`
- Create: `modules/drivers/wit_imu_dora/config/hwt9073_default.json`：`{"_comment": ..., "port": null, "baud": 115200, "slave_id": 80, "timeout_ms": 4, "frame_id": "imu"}`。`port` 必须由档案给，没有就拒绝启动。
- Create: `modules/drivers/wit_imu_dora/tools/wit_config.py`（只用标准库：termios、os）和 `tools/test_wit_config.py`
- Create: `modules/drivers/wit_imu_dora/README.md`：寄存器表的出处（手册版本和页码）。开机等待条件（串口设备存在）这次不做：Hunter 的栈手动启动，开机脚本通用化是设计的非目标。
- Create: `robots/_drivers/wit_hwt9073.yaml`：
  - `kind: imu`；
  - `config.default` 指向上面的 JSON；`required_params: [port]`；
  - `node`：`id: imu`，`path: ../../build/modules/drivers/wit_imu_dora/wit_imu_dora_node`，`args: "@GEN@/imu.json"`，`inputs: {tick: {source: dora/timer/millis/5, queue_size: 1}}`，`outputs: [imu]`。
- Test: `modules/drivers/wit_imu_dora/test/test_modbus_rtu.cpp`、`test_wit_hwt9073.cpp`、`test_poller_pty.cpp`

**寄存器（标准 WIT Modbus，以 Task 0.1 拿到的 HWT9073 手册为准；手册不同时改成手册的值，并把测试的期望值一起改）：**
- 默认从站地址 0x50，默认波特率 9600。
- 读：功能码 0x03，从 0x34 读 6 个寄存器（AX、AY、AZ、GX、GY、GZ，都是 int16）。加速度 = raw / 32768 × 16 g，角速度 = raw / 32768 × 2000 °/s，再换算成 rad/s。
- 写（`wit_config.py`）：功能码 0x06。先解锁（0x69 写 0xB588），再写 BAUD（0x04，115200 对应 0x06）、RRATE（0x03，200 Hz 对应 0x0B），最后保存（0x00 写 0x0000）。

**Interfaces:**
- Produces：
  - `uint16_t modbus::crc16(const uint8_t*, size_t)`；
  - `std::vector<uint8_t> modbus::readRequest(uint8_t slave, uint16_t start, uint16_t count)`；
  - `enum class modbus::Err { Ok, Short, BadCrc, BadSlave, BadFunction, BadLength }`；
  - `modbus::Err modbus::parseReadResponse(const std::vector<uint8_t>&, uint8_t slave, uint16_t count, std::vector<int16_t>& regs)`；
  - `struct wit::ImuSample { double t; double acc[3]; double gyr[3]; }`（加速度单位 g，角速度单位 rad/s）；
  - `wit::ImuSample wit::fromRegisters(const std::vector<int16_t>& regs, double t)`；
  - `class wit::Poller`（构造参数：`const std::string& port, int baud, uint8_t slave, int timeout_ms`）：`std::optional<ImuSample> pollOnce()`；`const Counters& counters()`，计数 `timeouts`、`bad_crc`、`bad_slave`、`short_frames`、`open_failures`；
  - 节点每个 tick 输出 `imu`：`{"header":{"timestamp":<s>,"seq":<n>,"frame_id":"imu"},"linear_acceleration":{"x","y","z"},"angular_velocity":{"x","y","z"}}`，和 Livox 的 IMU JSON 一样（`lddc_dora.cpp:241`）。时间戳取收到应答时的主机时间（`CLOCK_REALTIME`，秒）。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(Modbus, Crc16KnownVector) {          // classic Modbus example: 01 03 00 00 00 0A -> CRC bytes C5 CD (low first)
  const uint8_t f[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x0A};
  EXPECT_EQ(modbus::crc16(f, 6), 0xCDC5); }
TEST(Modbus, ReadRequestBytes) { auto r = modbus::readRequest(0x50, 0x34, 6);
  ASSERT_EQ(r.size(), 8u); EXPECT_EQ(r[0], 0x50); EXPECT_EQ(r[1], 0x03); EXPECT_EQ(r[3], 0x34); EXPECT_EQ(r[5], 6);
  EXPECT_EQ(r[6] | (r[7] << 8), modbus::crc16(r.data(), 6)); }
TEST(Modbus, ParseErrors) {               // Review Focus 3
  // a valid 0x50 response for 6 regs parses Ok; the same with one CRC byte flipped -> BadCrc;
  // slave 0x51 -> BadSlave; truncated to 10 bytes -> Short; byte count 10 -> BadLength }
TEST(Wit, Scaling) {
  // regs {2048, -2048, 0, 0, 0, 1638}: acc {1.0, -1.0, 0} g; gyr z = 1638/32768*2000 deg/s in rad/s (1.7450, 1e-3)
}
TEST(Poller, PtyHappyPath)    // fake sensor on a pty answers valid frames: 5 polls -> 5 samples, counters all 0
TEST(Poller, PtyTimeoutAndBadCrc)   // Review Focus 3: no answer -> nullopt, timeouts 1; bad CRC -> nullopt, bad_crc 1;
                                    // the next valid answer -> a sample (no stale sample in between)
TEST(Poller, ReopensAfterUnplug)    // Review Focus 4: the pty slave closed -> nullopt, open_failures counts; a new pty
                                    // at the same path (a symlink the test swaps) -> samples again, no exit
```

```python
def test_write_frame():   # wit_config.write_frame(0x50, 0x69, 0xB588) == bytes 50 06 00 69 B5 88 + CRC (low first)
def test_crc_matches_cpp_vector():   # crc16(01 03 00 00 00 0A) == 0xCDC5
```

- [ ] **Step 2:** 编译，跑 `ctest --test-dir build -R wit` 和 `python3 -m pytest -q modules/drivers/wit_imu_dora/tools`。预期：FAIL。
- [ ] **Step 3:** 实现：
  - 串口用 termios 原始模式，8N1，`VMIN=0`，用 `VTIME` 或 `poll()` 做超时；
  - `Poller` 打开失败时，每 1 s 重试一次；
  - 节点每个 tick 调一次 `pollOnce()`，有样本才发；
  - 每种错误每 100 次打印一行到 stderr。
- [ ] **Step 4:** 跑上面两个命令和 `ctest -R no_ros_wit`。预期：PASS。`ldd build/modules/drivers/wit_imu_dora/wit_imu_dora_node | grep -c /opt/ros` 输出 0。
- [ ] **Step 5:** 提交 `feat(drivers): wit_imu_dora -- HWT9073-485 over Modbus RTU (no ROS), driver description, config tool`。
- [ ] **Step 6（要 go，写的是 IMU 的设置，不涉及车）：**
  - 先用 `wit_config.py read --port <by-id>` 读出现在的波特率和输出频率（只读）；
  - 用户说 go 以后，`wit_config.py set --port <by-id> --baud 115200 --rate 200`；
  - 再读一次确认。结果写进 `facts/hardware_facts.md`。

### Task 1.5：super_lio 外壳读 `XYZITRR`

**Files:**
- Modify: `modules/odometry/super_lio_dora/src/wire_format.h`、`.cpp`
- Modify: `modules/odometry/super_lio_dora/src/super_lio_dora_node.cpp:101-108`（按格式头分发）
- Modify: `modules/odometry/super_lio_dora/README.md`（输入一节加 XYZITRR）
- Test: `modules/odometry/super_lio_dora/test/test_wire_format.cpp`

**Interfaces:**
- Produces：
  - `struct XyzitrrPoint { float x, y, z, intensity, time; uint16_t ring; };`
  - `bool isXyzitrr(const char* data, size_t len)`：前 4 字节是 `"FLIO"`；
  - `bool parseXyzitrr(const char* data, size_t len, double& stamp, std::vector<XyzitrrPoint>& pts)`：magic `FLIO`、版本 1、`header_size` 40、`stride` 24，`len == 40 + count × 24 == 40 + payload`；格式见 `rslidar_sdk/src/point_cloud_format.hpp` 的 `serializeXyzitrr`；
  - `bool xyzitrrToLidarData(double stamp, const std::vector<XyzitrrPoint>& pts, int filter_rate, double blind2, double maxrange2, LI2Sup::LidarData& out)`：照上游 `parseAiry`（`~/nvme/superlio/src/super_lio/src/super_lio/include/ros/airy_parser.h`）：
    - t0 = 有限的 `time` 里最小的；
    - 每 `filter_rate` 个点取一个，跳过非有限的点和 d² ≤ blind2 或 d² ≥ maxrange2 的点；
    - offset = time − t0，按 offset 排序；
    - `start_time = stamp + t0`，`end_time = start_time + 最后一个 offset`；
    - 输入少于 10 个点，或过滤后为空，返回 false。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(Xyzitrr, ParseRoundTrip)        // build a frame per serializeXyzitrr (seq 7, stamp 100.5, 3 points) -> same values
TEST(Xyzitrr, RejectsBadFrames)      // wrong magic / version 2 / stride 20 / length off by one -> false
TEST(Xyzitrr, IsXyzitrrNotMid360)    // a MID360 frame and an XYZI frame -> isXyzitrr false; an XYZITRR frame -> true
TEST(Xyzitrr, FiltersAndSorts)       // Review Focus 2 + 1: 12 points, times shuffled in [0, 0.1], one NaN point,
                                     // one inside blind -> 10 points, offsets ascending, end_time - start_time == 0.1
TEST(Xyzitrr, AllFilteredIsFalse)    // Review Focus 1: 12 NaN points -> false
```

- [ ] **Step 2:** `ctest --test-dir build -R super_lio`。预期：新测试 FAIL。
- [ ] **Step 3:** 实现。节点里：`isXyzitrr` 为真时走新读法，否则仍然走 MID360。坏帧照现在的做法每 100 次报一次。
- [ ] **Step 4:** `ctest --test-dir build -R "super_lio|no_ros_in_super_lio"`。预期：全部 PASS，其中 `super_lio_provenance` 也 PASS（`core/` 没动）。
- [ ] **Step 5:** 提交 `feat(super_lio): XYZITRR input (RoboSense spinning lidar), core unchanged`。

### Task 1.6：hdl 读 `XYZITRR`

**Files:**
- Modify: `modules/localization/hdl_localization_dora/src/binary_serialization.h`：加 `xyzitrrToPointCloud`。
- Modify: `modules/localization/hdl_localization_dora/src/hdl_localization_dora_node.cpp:96,249`：输入格式改成枚举 {XYZI、MID360、XYZITRR}；**格式名不认识时启动失败**（退出码 2，stderr 写出这个名字）。现在是"不是 MID360 就当 XYZI"，会悄悄出错。
- Modify: `modules/localization/hdl_localization_dora/src/config_manager.cpp`（如果格式校验放在这里）
- Test: `modules/localization/hdl_localization_dora/test/test_binary_serialization.cpp`、`test_config_manager.cpp`

**Interfaces:**
- Produces：`pcl::PointCloud<pcl::PointXYZI>::Ptr xyzitrrToPointCloud(const char* data, size_t len, double& timestamp)`。帧头校验和 Task 1.5 相同；只保留有限的点；时间戳取帧头的 stamp；帧格式不对时返回 nullptr。

- [ ] **Step 1: 写失败的测试**

```cpp
TEST(BinarySerialization, XyzitrrRoundTrip)      // 3 points + stamp 100.5 -> cloud of 3, timestamp 100.5
TEST(BinarySerialization, XyzitrrMalformed)      // bad magic / short -> nullptr
TEST(BinarySerialization, XyzitrrDropsNaN)       // Review Focus 1: 3 points, one NaN -> 2 points
TEST(ConfigManager, InputFormatXyzitrrAccepted)  // "XYZITRR" accepted; "XYZ" rejected (an error, not XYZI)
```

- [ ] **Step 2:** `ctest --test-dir build -R hdl`。预期：FAIL。
- [ ] **Step 3:** 实现。
- [ ] **Step 4:** `ctest --test-dir build -R hdl`；再跑 `python3 -m pytest -q tools/profile/tests`（Tracer 的 hdl 仍是 MID360）。预期：PASS。
- [ ] **Step 5:** 提交 `feat(hdl): XYZITRR input; an unknown input_format is an error`。

### Task 1.7：传感器档案和台架 — 台架运行要 go

**Files:**
- Create: `robots/sensor_rig_helios_wit/robot.yaml`：
  - `robot: sensor_rig_helios_wit`，`robot_id: rig`；
  - 底盘只为了通过 schema：`chassis: {driver: tracer_agilex, node_id: base, params: {port: vcan0}}`，差速，`max_linear 0.3`、`max_angular 0.5`；
  - `base.footprint` 写 Hunter 的外形（来自事实表）；
  - `sensors.lidar`：`driver: rslidar_helios16p`，台架上的 `mount`（事实表），`network: {nic: eno1, host_ip: 192.168.2.50, lidar_ip: 192.168.2.200, msop_port: 6699, difop_port: 7788}`；
  - `sensors.imu`：`driver: wit_hwt9073`，台架上的 `mount`，`params: {port: <by-id>, baud: 115200, slave_id: 80}`；
  - 开头的注释写明："阶段 1–2 的传感器档案（设计 §9），安装位置是台架值，建图前换成 Hunter 上量到的值；代理的 worktree 里删掉这个目录"。
- Create（仓库外）: `~/nvme/dora-lab/hunter/bench/sensor_bench.yml`、`bench_monitor.py`
- Test: `tools/profile/tests/test_separate_imu.py`（加：这个档案能加载，`--configs-only` 生成的配置齐全）

- [ ] **Step 1:** 写测试 `test_sensor_rig_renders()`：`load_robot(robots/sensor_rig_helios_wit/robot.yaml)`，`render_configs(..., site=garage_20261121)` 里有 `lidar.json`、`imu.json`、`super_lio.yaml`、`hdl.json`；`imu.json` 的 `port` 等于档案的值。跑测试，预期 FAIL；写档案；再跑，预期 PASS。提交 `feat(robots): sensor_rig_helios_wit (phase 1-2 sensor profile; removed in the agent worktree)`。
- [ ] **Step 2:** `python3 tools/profile/render.py --robot sensor_rig_helios_wit --site garage_20261121 --configs-only --out ~/nvme/dora-lab/hunter/bench/gen`。super_lio 的存图目录指向 `~/nvme/dora-lab/hunter/bench/maps`，不要写进 `~/nvme/tracer_nav`。
- [ ] **Step 3:** 写 `sensor_bench.yml`，节点：
  - `rslidar`（worktree 的二进制，`args: gen/lidar.json`，`POINT_CLOUD_FORMAT: XYZITRR`）；
  - `imu`（`args: gen/imu.json`，tick 5 ms，`queue_size: 1`）；
  - `super_lio`（`args: gen/super_lio.yaml`，输入接 `rslidar/pointcloud` 和 `imu/imu`）；
  - `monitor`：`bench_monitor.py` 把每路输入的到达时间和 super_lio 的 `odom` 写成 jsonl。
  
  数据流名用 `hunter-sensor-bench`，和 `tracer-nav`、`conf-*` 都不冲突。
- [ ] **Step 4（要 go：传感器上电接好，台架静止）：**
  - `dora start sensor_bench.yml --name hunter-sensor-bench --detach`（用现有的 coordinator，不 `dora up`）；
  - 跑 120 s，然后 `dora stop --name hunter-sensor-bench`。
- [ ] **Step 5:** 判据，忽略前 10 s：
  - IMU ≥ 100 Hz（目标约 200 Hz）；
  - 点云 10 ± 1 Hz；
  - 最后 60 s 里 super_lio `odom` 的位置散布 < 0.05 m，偏航散布 < 1°；
  - 节点日志里没有持续出现的坏帧计数。
  
  结果写进进度文档。没过就停下，报告给用户，不调参硬凑。

### Task 1.8：回归和进度

- [ ] **Step 1:** 在 worktree 里完整编译，然后 `ctest --test-dir build -j4`。预期：全部 PASS，比 352 多出新加的测试。
- [ ] **Step 2:** `python3 -m pytest -q tools/conformance/tests tools/profile/tests`，`cd apps/tracer && python3 -m pytest -q test_viz_overlay.py`。预期：PASS。
- [ ] **Step 3:** Tracer L2（要 vcan0，没有的话请用户建）：`DORA_NAV=<worktree> python3 tools/conformance/run.py check --robot tracer_mini --site garage_20261121 --level 2 --work ~/nvme/dora-lab/tmp/conformance/hunter_p1_tracer_l2`。预期：退出码 0，`level: L2`，43 PASS。
- [ ] **Step 4:** 新节点不依赖 ROS：`for b in build/modules/drivers/wit_imu_dora/wit_imu_dora_node build/modules/drivers/rslidar_sdk/rslidar_dora_node build/modules/odometry/super_lio_dora/super_lio_dora_node build/modules/localization/hdl_localization_dora/hdl_localization_dora_node; do ldd $b | grep -c /opt/ros; done`。预期：每行都是 0。
- [ ] **Step 5:** 更新 `docs/superpowers/plans/2026-11-26-hunter-se-progress.md`：每个任务的提交、测试数字、可行性结论和用户的决定、台架数字、待确认里已经回答的项。标准答案的内容不写进仓库，只写"已记入 answer_key"。提交 `docs: Hunter SE plan 1 progress`。
