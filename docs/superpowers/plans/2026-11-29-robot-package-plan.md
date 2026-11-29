# 计划：独立的机器人包（Dora Nav 当作可复用节点，第三方在仓库外接入）

2026-11-29，接在 `2026-11-28-chassis-adapter-v1-draft.md` 第 1–3 步之后，取代它的第 4、5 步的做法（厂商 SDK + AI 写适配器仍然要做，但写进独立的包里）。

## 目标

把 Dora Nav 当作一组可复用的 Dora 节点和配套工具：规划、定位、控制、安全门、生成器、一致性工具。第三方用自己的数据流组装它们。

第三方的**厂商集成包**里放：
- 厂商 SDK 的封装；
- 一个或几个硬件适配节点；
- 机器人档案、场地配置；
- 测试替身。

Dora Nav 自带的传感器驱动（Mid-360、Helios、WIT IMU）直接复用。

两个接口：

| 接口 | 方向 | 内容 | 现状 |
|---|---|---|---|
| 底盘契约 v1 | Dora Nav → 底盘适配器 | 输入 `cmd_vel`、`arm`、`estop`、`tick`，输出 `state`，`odom` 可选。厂商 SDK 的单位、转向定义和反馈由适配器处理 | 已定（`docs/CHASSIS_CONTRACT.md`，L0/L1 检查） |
| 导航接口 | 上层应用 → Dora Nav | 目标、取消、导航状态、位姿。需要 Octos Skill 时由 `nav-base-dora-node` 包装，每个厂商底盘包复用同一个导航 Skill | 未定：现在目标只能经 `navcmd` 的 UDP 或 Studio 桥进来 |

**两个里程碑**："不用改核心算法"和"完全在仓库外接入"。
- **M1 已达成。** Tracer 和 Hunter 在树内接入；第 3 步用一台虚构的 `demo_cpp`（C++ 节点）接入，核心文件零改动。
- **M2 是本计划。** 现在的标准工具链从 Dora Nav 仓库的 `robots/`、`robots/_drivers/`、`sites/` 读配置，把数据流写到 `apps/`。`--repo` 指整棵源码树。所以第三方走现成流程时，接入文件还得放进一个符合这个布局的工作区。

## 现在绑在源码树上的地方

| 处 | 位置 |
|---|---|
| 档案和场地的查找 | `tools/profile/render.py` `load_profiles`（`<repo>/robots/<车>/`、`<repo>/sites/<场地>/`） |
| 驱动描述的查找 | `profile_lib/render_configs.py` `DRIVERS_DIR`、`load_driver(<repo>/robots/_drivers)`；`render_dataflow.load_drivers` |
| 驱动描述里的路径 | `node.path` 相对 `apps/<apps_dir>/`（`../../build/...`、`../../modules/...`）；`config.default`、`double.program` 相对仓库根 |
| 模板 | `templates/dataflow_*.yml` 里 18 处 `../../build`、`../../modules` |
| 输出 | `render.py` 写 `<repo>/apps/<apps_dir>/`（`--out` 只对 `--configs-only`）；dora 把节点日志写在数据流文件旁边 `out/<uuid>/` |
| 一致性工具 | `run.py`、`new_kit.py`、`conflib/chassis_suite.py`、`conflib/live.py` 用 `--repo` 找档案和驱动 |
| 构建 | C++ 底盘驱动只能放进 `modules/chassis/` 让顶层 CMake 发现；包外的 C++ 节点没有构建入口 |

## 设计

### 包的布局（和 Dora Nav 同构，学 D1 的结构）

```
<包>/
  dora_nav_package.yaml          # 包名、依赖的 Dora Nav 版本（提交或 tag）、底盘契约版本
  robots/<车>/robot.yaml, kit.yaml
  robots/_drivers/<驱动>.yaml     # 这个包提供的驱动描述
  sites/<场地>/site.yaml (+ 地图)
  <python 包>/                   # 像 agibot_d1_node/：client/（SDK 封装，可单独导入）、
                                 # 底盘适配器节点（python -m 入口）、替身、可选的 Vendor Spec 节点和 plugin.yaml
  tests/  pyproject.toml  README.md
```

C++ 适配器：包里有自己的 `CMakeLists.txt`，只依赖 dora C API。Dora Nav 提供一个小的 CMake 模块或模板，不需要 Dora Nav 源码树。

### 查找和路径规则
- **查找顺序**：先在包里找档案、场地、驱动描述，然后在 Dora Nav 自带的里面找，这样传感器驱动可以复用。包里的驱动和核心的同名时报错，不许偷偷覆盖。
- **路径相对谁**：驱动描述里的路径，相对持有它的那个根（包根或 Dora Nav 根）。
- **`node.path` 的三种写法**：
  - 包里的文件；
  - Dora Nav 的 `build/...`；
  - PATH 上的可执行文件，也就是 pip 装出来的入口（要先确认 dora 1.1 怎么找）。
- **两种渲染模式**：
  - 包外渲染：节点路径一律写成绝对路径，因为数据流不在 Dora Nav 的 `apps/` 里了。
  - 树内渲染：保持现在的相对路径，Tracer 的 golden 不变。

### 输出：工作区
- 渲染和检查都写到 `--workspace <目录>`：
  - 生成的数据流和 `gen/` 写到 `<工作区>/apps/<apps_dir>/`；
  - 检查报告写到 `<工作区>/conformance/<车>/`；
  - dora 的节点日志也在工作区。
- **Dora Nav 只读**。验收时用只读挂载来证明它真的没被写。

### 工具入口

| 命令 | 新增参数 |
|---|---|
| `tools/profile/render.py` | `--package <包> --workspace <工作区>` |
| `tools/conformance/run.py check / live / selftest` | 同上（selftest 不需要包） |
| `tools/conformance/new_kit.py` | `--package <包>`：脚手架写进包里 |

没给 `--package` 时行为完全不变。

## 验收（M2）

1. 把 Dora Nav 固定在一个提交，并以只读方式挂载（容器 `:ro`）。
2. 只在一个独立的机器人包里新增文件。
3. 完成以下几步：生成；L0、L1、L2；受监督的实车验证（只读预检，加一个短目标，每一步要用户 go）。
4. 回归不变：Tracer golden、Tracer / ref_ackermann L2、selftest 24/24。

参考包用 Hunter SE：它是这台 Xavier 上唯一能做实车验收的车。

## 上层接口（M3，部署侧，另开计划）
- **导航接口**：生成的数据流留出扩展节点的口，让包或部署方加 `nav-base-dora-node`、Octos bridge 等节点，接到公开的话题上：
  - 输出：位姿、导航状态、障碍；
  - 输入：目标、取消。

  目标现在只有 `navcmd` 一个来源，要加一个合流点，并且安全门的规则不变。
- **dora 版本**：同一个数据流里的节点必须用同一个 dora 版本。现在 `nav-base-dora-node` 用 0.2.6，D1 用 1.0.1，Dora Nav 这个分支用 1.1.0。
- **运动控制权**：厂商直控入口（D1 那样的 Vendor Spec 节点）和 Dora Nav 底盘适配器放在同一个包里时，部署要规定谁持有运动控制权，不能两个入口同时给底盘发命令。比如适配器武装时，vendor node 拒绝运动类命令，两者共用一个 `controller_guard`。
- D1 现在公开的端口和底盘契约不同，不能直接填进 `chassis.driver`。要在同一个包里另写一个底盘适配器节点，和 vendor node 共用 SDK 封装。

## 步骤

1. **查找和路径的抽象。** 在 `profile_lib` 里加一个"布局"：核心根、包根、工作区。档案、场地、驱动描述按上面的规则查找；路径相对持有者。加测试，树内行为不变。
2. **渲染。** `render.py --package/--workspace`；模板里的 `../../` 换成一个占位符，树内渲染时还原成 `../../`，golden 不变。
3. **一致性工具。** `run.py`、`new_kit.py`、`live` 支持包：
   - L0 读包里的驱动描述；
   - L1 的替身路径相对包；
   - L2 照用核心的仿真。
4. **构建入口。** C++ 包的 CMake 模板（只依赖 dora C API）；Python 包的模板（`pyproject.toml`、`python -m` 入口）；`new_kit --package` 生成它们。
5. **把 Hunter SE 做成包外的参考包**，按 D1 的结构：
   - `client/` 放 AgileX CAN V2 编解码和 HunterClient；
   - Dora Nav 底盘适配器节点；
   - 替身、档案、场地、测试。
6. **验收。** 只读的 Dora Nav 加上这个包，完成生成、L0–L2、实车（用户 go）。

M3（导航接口、`nav-base-dora-node`、dora 版本、控制权）另开计划。

## 进度

| 步骤 | 状态 |
|---|---|
| 1. 查找和路径的抽象 | **完成**（`f3cb083`）：`tools/profile/profile_lib/layout.py`；`test_layout.py` 11 项 |
| 2. 渲染 | **完成**（`f3cb083`）：`render.py --package/--workspace`；树内渲染不变（golden 照过） |
| 3. 一致性工具 | **完成**（`f3cb083`）：`run.py check / live --package/--workspace`，报告记下包和它的 git 版本；`test_package.py` 5 项 |
| 4. 构建入口 | **部分**：Python 包按 D1 的结构做（`pyproject.toml`、入口脚本、`python -m`）；C++ 包的 CMake 模板和 `new_kit --package` 还没做 |
| 5. Hunter SE 参考包 | **完成**：`agilex-hunter-dora-node`（Xavier 上 `/home/demo/dora_nav_x/pkgs/agilex-hunter-dora-node`，本地 git，`3b5bf78`）：`client/`（CAN V2 编解码、SocketCAN、转向几何）、底盘适配器、替身、档案 `agilex_hunter_se`、驱动描述 `agilex_hunter_v2`、场地 `agilex_hunter_lab_20261127`、台架工具、10 项测试。仓库里原来的 Hunter 文件还在，等用户决定 |
| 6. 验收 | **通过**（2026-11-29） |

**验收的做法：**
- Dora Nav 用干净克隆 `aefa432`，`chmod -R a-w` 设成只读，在宿主机和容器里都确认写不进去；
- 包固定在 `3b5bf78`；
- 工作区 `/home/demo/dora_nav_x/ws/hunter_acc`。

**结果：**
1. **生成**：`render.py --package --workspace` 写进工作区。
2. **L0–L2**：52 PASS，L2。仿真目标 A–D 都到；L1 新检查全过，其中适配器被杀后 2.2 s 重启回来，保持撤防。
3. **受监督实车**（用户 go）：
   - 从工作区用 `dora start` 起 `hunter-nav`，底盘节点是包里的适配器，雷达和 IMU 用 Dora Nav 的驱动；
   - 在标记点发一次初始位姿；
   - `live preflight`、`arm`、目标 A′ (0.813, 0.253, 2.9°)、`disarm` 全部 PASS。A′ 用 4.8 s 到达，误差约 6.7 cm、0.9°；
   - L4 报告 `<工作区>/conformance/agilex_hunter_se/report_l4.json`。急停和松开这一对没有做（SKIP），不属于这次验收。
4. **只读核对**：两次用 `find -newer` 检查（L0–L2 期间、实车期间），Dora Nav 里没有一个文件被改。报告里记的版本是 Dora Nav `aefa432`、包 `3b5bf78`，两边都没有未提交的改动。

**还没做：**
- C++ 适配器包的构建模板；
- `new_kit.py --package`；
- 从工作区开机自启；
- 仓库里 Hunter 文件的去留（用户决定）；
- 包的远程仓库（bobdingAI 下，私有，等用户 go）；
- M3。
