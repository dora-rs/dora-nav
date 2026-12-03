# 导航模块化 P4：2D Tracer 在实车场地上拿到 level 4（设计）

- 日期：2026-12-02。上级规格：`docs/superpowers/specs/2026-11-29-nav-modules-design.md`，第 14 节 P4 那一行。
- 基线：`feature/hunter-se` `88ae13d`（P3 合并以后）。分支 `feature/nav-modules-p4`。
- 机器人 `agilex_tracer_mini_2d`，三个包：`tracer-mini-dora-node`、`dora-nav-lidar2d`、`dora-nav-cartographer`。

## 1. 目的

P4 的验收是：`agilex_tracer_mini_2d` 实车 L4 通过，包的 `kit.yaml` 写 `claims: 4`。

**用户 2026-12-02 定下的含义（选项 a）：** `claims: 4` 担保的是车上实际跑的那一套——真实车库的地图，以及规划器用的栅格——它本身过了仿真检查（L0–L2），再加上实车 L4。
不是"软件在一个仿真的车库副本里过了 L0–L2，车在真车库里过了 L4"（选项 b）。选项 b 要在核心里加一个"孪生场地"的关联，没有选。

## 2. 现状

- **硬件那几步已经做完：**
  - A2M8 已经装好，安装位置量过；
  - 车库的图用核心的 mapping 流程建好了：`garage_20261201_carto_core`，当前版本 `20261202T172325Z`；
  - 2026-12-01 实车上 8 项 L4 检查都过了，但那不是正式运行。
- **正式的 L4 报告怎么来：** `run.py live report` 把 L0–L2 的检查报告和实车的 L4 结果合在一起，并要求两者是同一辆车、同一个场地（`tools/conformance/conflib/live.py` 的 `step_report`）。
- **实车场地 `tracer_garage_carto` 上，检查报告过不了：**
  - L1-loc 的 9 项是 SKIP：carto2d 的回放数据是在 `sim_garage_carto` 上录的，P3 终审的修正（I3）只让它在录它的场地回放。
  - L2 过不了：仿真世界用的是 `garage_20261121`（3D 时代的栅格），它和 A2M8 建的真图对不上，carto2d 一直不信任自己的位姿（P3 开工前的探查）。
- **车上本身也有个不一致：** 规划器用 `garage_20261121` 的栅格，定位却用 A2M8 的真图（P3 执行时 Ruling 13 记下的代价）。
- **核心已经有的支持：**
  - 地图包 `carto2d_map` 自带一份导出的栅格（`map.pgm`、`map.yaml`），在场地坐标系里，yaw 0。carto2d 的模块描述写了 `provides: {grid_yaml: map.yaml}`。
  - 场地不写 `map.grid_yaml` 时，规划器、Studio 桥和 sim2d 都用这份栅格，而且和定位钉在同一个地图版本上（`profile_lib/assemble.py` 的 `site_grid_yaml`，`profile_lib/render_configs.py` 的 `_render_sim2d`）。
  - 真图的栅格里，起点 (-0.06, 0.015)、目标 P (0, 1)、P5 (0, 0) 都是空闲格。
  - sim2d 只让占据格挡射线，未知格是透明的。规划器 `astar_planner` 在这辆车上 `unknown_is_lethal: true`。

## 3. 目标、非目标、反目标

**目标：**
- 实车场地 `tracer_garage_carto` 自己过 L0–L2：L1-loc 9 项 PASS，L2 里 carto2d 在环。
- 它的检查报告和实车 L4 合成 level 4；Tracer 包写 `claims: 4`。
- 车上的规划器和定位用同一张图、同一个版本。
- `sim_garage_carto` 照样 L0–L2 全过（回归）。

**非目标：**
- 用实车录的数据做 L1-loc：车上没有真值，`loc.accuracy` 和 `loc.reconverges` 判不了。
- lio3d 的 Mid-360 录制：用户做 2D 时 Mid-360 是关着的。
- P3 推迟的小问题（M5–M15）。
- 3D Tracer、Hunter：不动。

**反目标（技术上过了也算失败）：**
- 为了凑 level 4 而放宽 `live report` 的"同一个场地"检查，或者在 kit 里写例外。
- 车上的行为，除了"规划器换成真图的栅格"以外，还有别的变化。
- 没有用户的 go 就动车、切 Orin 的 `dora-nav` unit、合并 PR。

## 4. 方案

**L2 和 L4 怎么连起来（用户选了 a）：**
- **(a) 实车场地自己过 L0–L2。** 选了：`claims: 4` 担保的就是车上那套图；核心不需要新概念。
- (b) 孪生场地，跨场地合并报告。没选：担保的不是车上的图；核心要加一个新的场地关联。

**每个场地自己的回放数据（用户选了 1）：** 今天一个定位模块只能写一份回放数据。
1. **场地文件写 `replay: {<模块>: <文件>}`。** 选了：
   - 回放数据和地图一样，属于一个具体的世界；场地已经替每个模块存着地图（`map.carto2d_map`）；
   - P3 加的"数据集属于录它的车和场地"的检查照样当护栏；
   - 代价：`robot_profile` 1.3 → 1.4，次版本，兼容，旧场地不受影响。
2. 约定在 `$NAV_DATASETS/<site>/` 下面找。没选：规则在场地文件里看不见；实车场地的文件名还叫 `sim_garage`。
3. 只留一份数据，改成实车场地的。没选：`sim_garage_carto` 掉到 L0，少了一个用仿真建图的回归检查。

## 5. 设计

### 5.1 核心：场地的 `replay:`（`robot_profile` 1.4）

- `site.yaml` 加一个可选的表 `replay:`。键是定位模块的名字（比如 `carto2d`），值是数据集文件：绝对路径，或者相对场地目录。和 `map:` 的规则一样，`schema.load_site` 把它变成绝对路径。
- **L1-loc 找数据集的顺序：**
  - 场地给了这个模块的 `replay`，就只用它，不再往下找；
  - 场地没给，照旧：模块描述的 `replay.dataset`（先包里，再 `$NAV_DATASETS/<文件名>`）。
- L1-loc 仍然只对模块描述里有 `replay:` 的定位模块跑：模块说它能回放，场地只决定用哪个文件。
- **场地给的文件不在：** 环境错误（退出码 2），消息写明是哪个场地的哪一行、怎么做一份（`make_dataset.py`）。和现在一样，在底盘套件之前就报。
- **数据集 meta 的检查不变（P3 I3）：** 场地指定的文件如果是给别的车或别的场地录的，9 项 `loc.*` 照样 SKIP，并写明原因。
- **L0 检查（我的决定）：** 场地的 `replay` 里，键是本次选中的定位模块、而这个模块没有 `replay:` 时，FAIL（不然这一行什么也不做，没人知道）。键是别的模块时不管：一个场地可以给好几辆车用。
- `make_dataset.py` 不变：场地文件里写的就是它的 `--out`。
- **版本和文档：**
  - `robot_profile` 1.4：`contracts/versions.yaml`（版本、指纹）、`docs/ROBOT_PROFILE.md` 文件头和 site 一节、`contracts/CHANGELOG.md`；
  - `docs/LOCALIZATION_CONTRACT.md`：找数据集的顺序；
  - `docs/NAV_MODULES.md`：场地的回放数据。

### 5.2 Tracer 包（`tracer-mini-dora-node`）

- **`sites/tracer_garage_carto/site.yaml`：**
  - 去掉 `map.grid_yaml`。这样规划器、Studio 桥、sim2d 都用地图包自带的栅格，和定位是同一个版本。`map.pcd` 留着，只给 Studio 的 3D 视图。
  - 加 `replay: {carto2d: /home/nvidia/nvme/tracer_slam/datasets/tracer_mini_2d_garage_carto.navrec}`。
- **录这份数据的脚本：** 在 `tracer_garage_carto` 上跑 `make_dataset.py`。这时仿真世界就是真图的栅格；地图不用建，就是车上那张。
  - 路点是一圈在真图里离墙够远的点，最后回到起点朝向 4.4°，思路和 `sim_garage_carto` 那一圈一样；
  - 撞墙是环境错误（P3 的规则）。
- **`sites/sim_garage_carto/site.yaml`：** 也显式写上 `replay: {carto2d: …/tracer_mini_2d_sim_garage.navrec}`，行为不变。
- **`dora_nav_package.yaml`：** 要求 `robot_profile >=1.4`。
- **`kit.yaml`：** 先不动 `claims`。等正式的 L4 报告出来，再改成 4，同时加 `verified` 记录。
- `dora-nav-cartographer` 包不用改：模块的 `replay.dataset` 留着，当场地没写时的默认。

### 5.3 做的顺序

1. **核心和 Tracer 包的改动：** 测试先失败再通过（TDD）。核心 PR 先合，Tracer 包 PR 后合。合并要用户的 go。
2. **先探一次：** 改完 Tracer 的场地以后，先在 `tracer_garage_carto` 上跑一次 L2，看 carto2d 的 trust 和精度（第 6 节第一个风险）。
3. **Orin 的候选：** 做法和 P3 一样：
   - 只读核心，加三个包的新克隆，各自编译；
   - 三个包里只有 Tracer 包变。`dora-nav-lidar2d`、`dora-nav-cartographer` 钉在现在部署的提交（`f895064`、`a09c6d7`），不取各自 `main` 的最新（审阅后，我的决定，见第 8 节）；
   - 把要部署的渲染和现在跑的比：这次车上规划器和 Studio 桥的栅格**会变**，对比结果应该只有这两处；
   - 切换要用户的 go；回滚用保存的 unit 和旧的克隆。
4. **检查报告：** 用部署的那套（同一个版本），在 `tracer_garage_carto` 跑 `run.py check --level 2`。期望 L0–L2 全部 PASS。
5. **车上（用户在场，每一步都要 go）：**
   - 先拔掉充电线，遥控交还（`control_mode` 0，没有故障）；
   - 拔掉充电线以后，车可能不在起点附近：先由人用遥控开回起点附近，再交还；
   - 然后 `run.py live preflight`、`arm`、`goal`、`estop`、`release`、`disarm`；
   - `goal` 只要一个短目标（L4 里只有一项 `L4.goal`）：离车当时的位姿不超过 kit 的 `live.max_goal_dist_m`（1.0 m，不改），落在真图的空闲格上，在现场按车的位置定（审阅后，我的决定，见第 8 节）；
   - 最后 `run.py live report --site tracer_garage_carto`，得到 `report_l4.json`，level 4。
6. **Tracer 包收尾：** `claims: 4`，`verified` 记录（核心、包的提交号，报告的路径），README 写上；开 PR，合并要用户的 go。

## 6. 风险

- **真图的栅格当仿真世界：**
  - 导出的墙按概率阈值（0.65）画，可能有缺口；未知格不挡射线，仿真的射线会从缺口穿出去；
  - carto2d 匹配用的是概率子图，匹配可能比 `sim_garage_carto` 差。
  - 第 5.3 节第 2 步先探。不行的话怎么改（比如仿真世界里把未知格也当墙）是一个新的决定，回来问用户。
- **规划器换图：** 真图里有未知格，这辆车上未知格不能走。起点、P、P5 是空闲格，但路径可能绕。L2 和实车 L4 都会显示出来。
- **地图重建以后：** `current` 一换，规划器和定位一起换（同一个钉住的版本），检查报告要重跑才能再合 L4。
- **Orin 要再切一次：** 回滚的做法和 P3 一样，旧的东西都不动。

## 7. 留给实现者决定的

- L0 那项检查的编号和消息措辞；
- 录数据那一圈的路点（离墙至少 0.25 m，最后回到起点朝向 4.4°）；
- 脚本的名字，以及要不要把 `tools/sim_garage_carto.sh` 改成带场地参数的通用脚本。

## 8. 审阅后定下的（我的决定）

一位没参加讨论的审阅者按"拿着这份文档去做计划"读了一遍，核对了几处技术判断（去掉 `map.grid_yaml` 以后规划器、Studio 桥、sim2d、`make_dataset` 都用地图包的栅格；`step_report` 只查车和场地；起点、P、P5 离最近的占据格或未知格约 1 m），都对。它问的两件事，我这样定：

- **实车 L4 的目标：** 只走一个短目标，在现场按车的位置定，不超过 kit 的 1.0 m，不改这个限度。
  - 原来写的"P，再 P5"会撞上限度：P 离起点 0.987 m，P5 离 P 正好 1.0 m，车停的位置有几厘米误差，第二个目标大约一半会被拒；
  - 改限度是安全参数的变化，违反"车上别的行为不变"这条反目标；
  - 以前 2D 实车跑的也是临时定的目标，比如 (0.85, 0.08)。
- **Orin 候选里的两个不变的包：** `dora-nav-lidar2d` 钉在 `f895064`，`dora-nav-cartographer` 钉在 `a09c6d7`，也就是现在部署的提交。
  - `dora-nav-lidar2d` 有一个没合并、也没开 PR 的分支 `fix/recover-scanning`（`c941e2b`，2026-12-02），改的是驱动在节点被杀以后怎么重新开始扫描；
  - 把它带进这次切换，会让车上的激光驱动也变，违反同一条反目标，也让"渲染对比只有两处变化"的验收失效；
  - 要不要带上它，是另外一件事。
