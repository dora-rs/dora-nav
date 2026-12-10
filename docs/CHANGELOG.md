#### Init
第一次初始化仓库，现有的节点为：
- Livox驱动
- hdl_localization(目前只能用纯激光雷达定位，加上IMU会漂)
- 全局A*
- mickrobot底盘驱动
- rerun点云显示
#### change .ignore
修改了.ignore，忽略了一些不必要的文件/文件夹。
#### fix: 修复路径
由于目前是在根目录执行dora指令，但是yml文件又在apps目录下，代码程序会以yml文件的目录作为根目录，因此代码中所给的路径也需要按照yml作为根目录来写。
#### update 2026.04.07
优化mickrobot底盘节点的代码框架，更新根目录CMakeLists和README
#### update 2026.04.10
- 优化了文档，现在有3个md文档:  
README.md:项目介绍(暂时留空)  
INSTALL.md:环境安装配置教程  
CHANGELOG.md:更新日志  
- 优化hdl_localization节点的Cmake文件，自动识别并适配不同平台
#### fix: 调整hdl算法
之前不知道怎么改的，问题有点多，现在是能通过雷达点云定位，但是加上IMU没用（现在雷达驱动节点有问题，没有IMU数据输出），默认是匀速模型，一旦速度/加速度变化过大，直接就drift了。
#### feat: 新增pure_pursuit_planner
新增移植的纯跟踪算法，目前只进行了简单的测试，还没有完整验证，后续借助rerun可视化来查看
#### fix: 同步控制器上的代码
仓库有些代码没有和控制器上同步，现同步一下，目前rerun节点问题很大，暂时还用不了。
而且，我发现有些节点可能只跟上下节点之间有数据传输，没有用到定时器timer，但是可能会导致进不了dora循环，因此暂时现在yml文件里把每个节点都加上timer的订阅，只不过不用在代码中写接收逻辑，这样可以解决。
#### fix: 主要修改了rerun
重构rerun，目前只显示了全局路径以及位姿，但是位姿显示有延迟，另外对A*算法做了平滑处理，实际效果要好得多，最后就是local_planner，现在这个纯跟踪算法还是有问题，完全不能正确跟随路径。
#### feat: 新增pure_pursuit_v2
似乎之前的纯跟踪算法底层逻辑有些问题，于是重新写了一个，但是目前的效果还是不太好，只测试了走直线，但是走了前面一段后续就开始左右摆动，完全跟不准了。暂时还没排查出问题所在（猜测是定位节点的计算延迟）。
#### fix: 大幅优化雷达、定位节点
之前所遇见纯跟踪无法使用的情况以及rerun显示点云、位姿延迟大等一系列问题，经过debug均可定位到雷达节点和定位节点。
首先呢，之前为了统一数据传输接口，均采用CJSON格式来封装数据，但是每一帧的点云数据量特别大，而且由于JSON格式的特性，导致内存开销巨大，所以下游节点在接收点云数据的时候本身就慢了许多，数据在接收和解析同样耗时，所以在雷达节点处单独做处理，传输原本的二进制数据，不做JSON封装，下游解析同样的直接解析。
然后就是定位节点进行了一些参数整定，让原本高达100、200ms的配准耗时，现在基本可以稳定达到50ms以下，效果很不错，然后也测试了纯跟踪算法，目前只走了直线，基本上是没问题了。  
**注意**：之前说在每个节点加上定时器防止卡死，也已经找到了原因，dora_next_event是一个阻塞函数，如果没等到事件来会一直卡在这里。后续开发也要注意这个问题。
#### feat: 更新优化rerun显示
rerun显示从最初的单箭头显示位姿到现在通过模型描述来完整的显示车辆模型以及位姿。同时还加载了本地的点云地图并显示。
#### feat: 更新rerun
新增实时点云显示并对齐到全局点云地图。
#### feat: 更新纯跟踪算法节点，新增位姿对齐
位姿对齐包括两个部分。
首先是开始的时候如果当前位姿yaw和路径的方向相差45度以上就触发起始位姿对齐，通过一个P控制器来对齐。
现在节点新增goal话题的订阅，解析得到目标点的yaw值。然后就是到达目标点的时候，根据当前位姿yaw和目标yaw的差值来实现yaw对齐。
#### fix: 修复雷达节点
之前在发布数据的时候，通过定时器timer来触发，实际上这个设计是有很大的问题。因为实际的数据是通过底层硬件触发，定时器这里就慢了，会阻塞，另外点云数据和IMU数据都在同一个线程里面，是一个顺序关系，这样就会导致IMU数据的发布受点云数据发布的影响，总之就是问题很大，设计不合理。
现在是通过两个子线程各自负责对应的数据发布。
同时也发现了新的问题，就是Dora不能同时发布数据，也就是说**dora_send_output**这个函数如果在多个地方被调用，那就需要加互斥锁，避免同时发布，产生冲突，节点直接挂掉。
#### feat: 优化HDL定位节点
利用IMU数据实现融合定位，目前测试出来发现效果相较于单点云配准定位效果好得多。
#### fix: 调整底盘节点
将串口接收、解析以及发布里程计从while循环放到了timer下，让结构更清晰。
#### style: 调整纯跟踪算法节点命名
去掉v2字样，同时对根目录Cmake进行了调整，去掉了冗余。
#### docs: 地图转换工具和INSTALL文档纠正
map_trans工具调整config文件路径和config文件中的地图路径。
INSTALL.md中编译指令写错了，纠正了一下。
#### fix: 修复定位节点的问题
在最新测试DWA算法的时候，发现定位节点在做NDT匹配的时候，延迟偏大，之前已经是修复了，但是在这里好像又出现问题了，主要是修复了IMU和雷达时间戳的偏移，之前是有1s多的偏移，但是实际上根本不需要。
另一方面降采样的参数再进行了调整，从0.2到0.4，点云数量减半。目前测试出来定位耗时在20-80ms左右，不知道还会不会有什么问题，后续有问题再调整。
#### feat: 新增DWA算法节点
局部规划器新增DWA算法节点，目前是搭建了整体的框架，实现了局部代价地图的构建以及无障碍情况下的路径跟踪。
经过测试，目前还尚未能够实现避障功能。
#### feat: 新增DWA预测轨迹显示
DWA节点发布每次预测的全部轨迹，rerun节点订阅并实时显示。
#### feat: DWA新增速度平滑
在起步节点容易有抖动，新增速度平滑避免突变。
#### fix: 调整评价函数的设计
新增局部代价地图距离场函数，方便在对障碍物距离进行评价的时候得到对应的索引值。
目前的评价函数：避障+路径跟踪+速度+终点距离。
仍无法避障，还需调整。
#### fix: 更新DWA算法 2026.05.14
目前是对评价函数进行了简化，只由避障+角度偏移作为指标来测试简单的避障。新增OpenCV来显示预测轨迹与局部代价地图。
在调试过程中遇到了一些容易忽略但是很致命的问题：
 - 使用MID360的时候，扫描角度是有范围的，主要是上方，而下方的扫描角度只有7度左右，所以如果障碍物太近+障碍物很矮，就会出现局部代价地图中障碍物突然消失的情况。
 - 在点云打在障碍物上的时候是会有波动的，哪怕机器人和障碍物均保持不动，会发现局部代价地图是一直都在变化的，这就会导致在上一时刻机器人是在障碍物（经过膨胀）周围的一个可行域，但是下一时刻由于波动就直接被判定在障碍物中间了，这就会导致判断上直接碰撞以及预测轨迹同样的全部碰撞。
#### fix: 更新DWA算法 2026.05.14 v2
由于点云波动可能会导致在贴近障碍物时位置随机性的被判定在障碍物中，于是在对预测轨迹进行碰撞检测部分跳过了前面几个点。
整定参数，并进行了直线测试，针对部分静态障碍物已经可以实现避障并且避障后继续走向终点。由于现在的参数原因，如果障碍物在正前方，则会一次性导致全部轨迹均发生碰撞。所以能通过的测试都是障碍物没有完全在正前方，而且往左右都有一些偏移。
#### fix: 调整DWA参数 2026.05.15
降低避障的权重，权重过大会更倾向于大幅度转角，这样避障后可能导致无法顺利偏移回原来的方向。
同时经过测试发现用OpenCV会大幅增加计算耗时，在无CV显示时，DWA耗时在1ms以内，加上CV会到10ms以上，所以后续在测试的时候一定要关掉CV。
#### fix: 调整DWA参数 2026.05.31
继续调整参数，经过多次测试看起来效果还不错，但是不知道会有什么偶然情况。
#### fix: 优化DWA目标朝向的评价函数
在headingscore评价指标中，向前选取第五个路径坐标作为局部的终点，而不是直接选用全局路径的终点。
由于现在是固定线速度，终点处的处理不能直接采用DWA的逻辑去执行，待完善。
#### fix: 优化固定线速度下DWA终点的处理
在终点附近对预测轨迹进行截断，这样就避免了朝向评分突变导致乱动。
#### style: 优化Cmake
删除各节点冗余的Cmake内容，并进行了统一。
对于map_trans工具，从主Cmake中独立出来单独编译，方便运行。
#### feat: 新增NDT_Mapping
新增NDT建图节点。纯激光雷达，默认是匀速模型，暂时无IMU。
同步更新mapping.yml以及新增rerun_mapping节点用于实时观察建图效果。
#### feat: 新增lighting-lm用于建图
新增lighting-lm算法，目前是提取其中的建图算法。
修改rerun_mapping的显示逻辑，不再是增量式更新地图，而是定时从建图节点中发布完整的地图，这样避免了回环检测的时候会对地图进行整体调整时导致地图显示有偏差。
目前有残影的情况。
#### feat: 新增AIRY雷达节点
将AIRY雷达合并到框架中，并发布了点云和IMU数据。
目前是对点云数据进行了测试。结合visualization的rerun_lidar就能看到实时点云。
尚未对IMU进行测试。
#### feat: 新增ranger节点
将ranger底盘合并到框架中，进行了简单的自动模式测试，通信正常。
#### feat: 新增雷达标定节点
主要是两个雷达之间的标定，目前是使用AIRY(parent)+MID360(child)。
在测试的时候遇到了一个问题，二者的时间戳基准不同，AIRY是以上电时刻开始计算，MID360使用UTC时间戳(1970开始)。但是AIRY的配置文件中有一个时间戳配置选项，设置为false采用系统时间戳即可解决。
#### feat: 新增HDL建图节点
将hdl_graph_slam从ROS1移植到当前dora框架中，分别使用MID360和AIRY进行了简易的建图测试。
#### fix: 修复了一些问题
 - 对AIRY雷达的输出进行了处理，过滤NAN点以及将IMU的方向调整为了Z轴朝上。
 - HDL建图算法继续将IMU的部分移植过来（尚未测试）。
 - 新增离线栅格地图编辑功能，当建图的时候出现人影、动态障碍物之类的干扰点时，避免对路径规划产生干扰，可以手动调整。
#### feat: 定位节点新增雷达-底盘外参
有的时候雷达不一定在车底盘的中心位置，如果车身比较长且雷达放在末端，如果不加雷达-底盘的外参会导致旋转过程中会带入额外的XY坐标变化。因此需要将雷达的位姿变换到底盘的位姿。
#### docs: 优化文档
完善INSTALL文档
#### style: 调整部分文件内容
删除当前本地的地图，避免上传至远程仓库
#### fix: 修复HDL建图节点存在的问题
部分参数硬编码，没有正常加载配置文件参数，修复IMU数据的时间戳读取格式。
#### fix: 完善HDL+MID360室外建图
目前的修改是适配了MID360在室外进行建图，回环误差较小。
#### fix: 优化室外重定位
目前室外定位基本稳定，正常跑圈能闭环。
因为尚未加上IMU，针对原地大角度旋转还需优化。
#### fix: 重定位带IMU
给重定位加上IMU，完善了原地大角度旋转的情况，但是这个大角度还是有限，速度不能太快。
另外，优化了RSLIDAR的底层驱动。Z轴是反向的，不仅是加速度，角速度一样的要反向才行。
#### style: 删除HDL重定位部分调试内容
删除坐标点保存的操作
#### style: 删除多雷达部分的内容
删除雷达标定以及雷达拼接。
#### style: 调整dora目录
补充include目录，之前误删了。
#### style: 调整run.yml
master/dev分支不包含和机械臂协同的部分，删除pure_pursuit发布的到达话题。
#### style: 调整ranger节点
注释掉测试代码，改用正常逻辑。
#### style: 调整Cmake
删除多雷达标定的程序
#### style: 删除cmake残留的雷达拼接节点
#### style: 调整文档
完善INSTALL文档，新增Orin的配置文档，调整yml文件。
#### style: 完善INSTALL文档
补充细节。
#### docs: 新增310P对应INSTALL文档
310P+OpenEuler

#### feat: 适配 dora 1.0.0
整体中间件由 dora v0.5.0 升级到 v1.0.0（仓库内置正式版源码 `dora-1.0.0/`）。主要动作：
- C 节点 API（`node_api.h` / `libdora_node_api_c.a`）**签名不变**，节点 C/C++ 源码无需改 dora 调用；只需用 1.0 的静态库重编译所有节点。
- 三个 INSTALL 文档的 dora 安装步骤更新为 v1.0.0：`rustup update stable`（Rust>=1.95）、命令行用 `pip install -U dora-rs-cli`（需 Python3.11+）或 `cargo install dora-cli --locked`、编译 `apis/c/node` 并拷贝 `libdora_node_api_c.a` 与 `node_api.h` 到 `third_party/dora`。
- dataflow yml 结构（`nodes:[{id,path,inputs,outputs}]`）与 `dora run`/timer（`dora/timer/millis|hz`）在 1.0 保持不变；节点进程的工作目录仍默认为数据流 yml 所在目录，现有相对路径配置（`../modules/...` 等）无需改动。
- 说明：如需 `dora stop/logs/list` 管理，改用 `dora up` + `dora start --detach` + `dora stop` + `dora down`；`dora run` 为本机隔离运行。

- 完善README

#### feat(modules): 档案的传感器表、pipeline、场地资源和地图包，几个包，模块描述装配数据流
渲染器改用模块描述装配数据流和配置（`tools/profile/profile_lib/assemble.py`），三个数据流模板删掉；所有现有机器人和包的渲染，除了注释和 render id，一个字不变。文档：`docs/ROBOT_PROFILE.md`、`docs/INTEGRATION.md`、`docs/NAV_MODULES.md`。
- **档案：** `sensors` 变成按名字的表（`lidar`、`imu` 保留专用字段，别的名字写 `{driver, mount, params}`，驱动用新格式的描述，`@SELF@` 和 `self.*`）；`sensors.lidar` 不再必填，选中的模块需要的槽位必须绑上。新增 `pipeline`（每个角色用哪个模块）和 `pipeline.bindings`（槽位绑哪个传感器）。旧格式底盘描述可选 `odom_type`（`odom.wheel/v1` 默认，或 `v2`）。
- **场地和地图包：** `map` 是资源表；模块描述的 `bundles` 声明版本化地图包（`<地图目录>/current`，清单和 sha256 核对），渲染只解析一次，占位符 `@MAP_<类型>@`；`map.grid_yaml` 可以由包提供。`render.py --flow mapping --map-origin X,Y,YAW_DEG`，占位符 `@FLOW_MODE@`、`@MAP_OUT@`、`@MAP_ORIGIN@`。
- **包：** 可以提供 `modules` 和带包名前缀的 `types`；`--package` 可以写多次（`render.py`、`run.py`），按给出的顺序查找，同名报错；`dora_nav_package.yaml` 的 `depends`；报告的 `meta.package_provenance` 改成每个包一项的列表（只有一个包也是列表）。
- **只听的底盘：** localization 和 mapping 流程里有模块读 `chassis.odom` 时，多一个只保留定时器输入的底盘节点。
- **U 形掉头的补充：** 模块描述里有只给阿克曼车的端口和默认值（`when: {kinematics: [...]}`：`replan`、`phase`、`plan_info`，尖点参数），黑匣子可选地记录它们；差速车的渲染不变。
- **报错信息有两处变了：** `modules.<名字>: unknown module (known: …)` 的括号里，现在只列这个机器人用得上的调参名（以前列核心的全部）；场地没有 `map.pcd`、而选中的模块要它时，信息指出是哪份描述要求的（`map.pcd: missing (module <名字> needs it: <描述文件>: requires.site)`），只有地图包的场地不再被要求有 `map.pcd`（`bridge.json` 的 `map_pcd` 写 `null`）。
- **`gen/ports.json` 和升级：** nav 渲染多写 `gen/ports.json`（角色端口到 `节点/输出`），Studio 桥的叠加按角色端口取来源（`@PORT:<端口>@`）。这次改动之前渲染的 `gen/` 没有它：Studio 叠加拒绝，开机脚本退回启动没有 Studio 桥的纯数据流。**升级后要重新渲染一次。**
- **L0 新增四项检查：** `static.modules`、`static.types`、`static.safety_wiring`、`static.map_bundle`。`kit.yaml` 的 `stack` 可以写 `lio3d` 或任何定位模块的名字（只用来显示）。

#### fix(modules): 最终评审的修补
- 同时是定位和建图的模块（`also: [mapper]`）在 `--flow mapping` 里用 `grid_yaml`、`map_pcd`、`lidar_initial_pose` 这几个读场地的推导，以前是 Python 回溯，现在报 `<文件>: <推导名> needs a site; the mapping flow has none`。
- 资源类型 `out`、`origin` 是保留名（它们的占位符 `@MAP_OUT@`、`@MAP_ORIGIN@` 是流程占位符），场地的 `map:` 表和模块描述的 `bundles` 都拒绝。
- `dora_nav_package.yaml` 解析不了，或者顶层不是映射，现在报错并写明文件名；以前被当成空文件，`depends` 和 `provides.modules` 的检查被跳过。没有这个文件的包不变。
- 新格式驱动描述有 YAML 语法错误时，报 YAML 的错误（文件名在前），不再说成"旧格式驱动描述"。
- `--map-origin` 在没有任何节点用 `@MAP_ORIGIN@` 时，`render.py` 往 stderr 打一行警告；渲染和 render id 不变。
- 包依赖的警告（依赖提交对不上）在渲染出错时也打印，在错误之前。
- `apps/common/viz_overlay.py` 的 `PORT_SRC` 和 `ID_RE` 对齐：输出名里的 `-` 不再让整个 `gen/ports.json` 被拒。
- L0 的 TODO 扫描：机器人没有 `sensors.lidar` 时，以前丢掉底盘驱动；现在底盘驱动和每个 `sensors.*` 的驱动各自读取。

#### feat(modules): 跟上 feature/hunter-se 1bdb95d（自身点过滤、起步脱困）
派生 `footprint_self_filter`（pure_pursuit 的 `self_filter`，只在写了 `obstacles.self_filter_margin` 时有）和 `footprint_stop_zone`（hybrid_astar 的 `start_escape_footprint`）进了模块描述，两个键在 `modules.*` 里都不许写（报错和 1bdb95d 一样）；`modules.sim2d.self_points` 在带 `pipeline` 的档案里照样生效；渲染基准换成 1bdb95d 自己的渲染器生成的 `tests/render_baseline/1bdb95d/`。

#### feat(modules): 跟上 feature/hunter-se 131b7fe（pure_pursuit 的 `carrot_extend`）
阿克曼车的 `pure_pursuit.json` 多了默认键 `carrot_extend: true`（写在 `modules/_catalog/pure_pursuit.yaml` 的 `extra_defaults`，只有阿克曼车有，可调；差速车不变）；渲染基准换成 131b7fe 自己的渲染器生成的 `tests/render_baseline/131b7fe/`；冻结的 oracle 对到 131b7fe。1df5cae..131b7fe 只有文档提交。

#### feat(modules): 跟上 feature/hunter-se 90c80de（近目标短动作二、R1 接口版本）
阿克曼车的 `pure_pursuit.json` 多了默认键 `feedback_tracking: true`、`feedback_k_heading: 3.0`、`feedback_k_lateral: 4.0`、`feedback_preview_s: 0.4`（写在 `modules/_catalog/pure_pursuit.yaml` 的 `extra_defaults`，只有阿克曼车有，可调）；`hybrid_astar.json` 的 `final_approach_m: 0.8` 来自它的默认文件；每个 `bridge.json` 多了 R1 的 `"format"`。渲染基准换成 90c80de 自己的渲染器生成的 `tests/render_baseline/90c80de/`（Tracer 包的基准对到 901c79c：包已推送的 master，R4 在 90c80de 上实车验收时包就在这个提交）；冻结的 oracle 对到 90c80de。
- **接口版本**（`contracts/versions.yaml`，记录 `contracts/CHANGELOG.md` 的"1.1"）：导航模块加的东西都是可选的，所以 `robot_profile` 1.1（传感器表、`pipeline`、场地资源表）、`driver_description` 1.1（`odom_type`；顶层有 `module:` 的描述）、`package_manifest` 1.1（`depends`、`provides.modules`；用到它们的清单写 `manifest_version: "1.1"`）都只升小版本；新登记 `module_description` 1.0（模块描述）和 `port_types` 1.0（端口类型注册表；每个类型的版本仍在名字的 `/vN` 里），包可以在 `requires` 里写它们。`bridge_json` 仍是 1.0。`new_kit.py --package` 生成的清单写这个 Dora Nav 的清单格式。
- **报告：** R1 的 `meta.package_provenance`（第一个包的清单版本和 `requires`）保留；每个包一项的列表叫 `meta.packages_provenance`，所有清单的警告在 `meta.package_warnings`（上面 P1b 那一条说的"`package_provenance` 改成列表"以此为准）。

#### feat: 新增点云坐标转换节点
新增 `pointcloud_transform` 节点，支持按雷达外参转换到 `base_link`，或按点云帧时间戳匹配 HDL 位姿并转换到 `map`。输入和输出均使用 `XYZI` 二进制格式。
新增 `apps/pointcloud_transform.yml` 示例和 AIRY 回放材料。
