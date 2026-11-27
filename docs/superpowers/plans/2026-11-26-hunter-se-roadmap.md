# Hunter SE + Helios-16P + HWT9073：路线图

设计：`docs/superpowers/specs/2026-11-26-hunter-se-ackermann-design.md`（`49e1f05`，用户 2026-11-26 批准）。

设计里有四个相对独立、有先后的子项目。后面的计划要依赖前面的实际结果：
- 阶段 0 的可行性试验，决定场地和测试目标；
- CAN 只听检查，决定 Hunter 讲哪一版协议；
- 建好的地图，决定 L2 的场地。

所以每个计划等前一个做完再写细，免得按猜的值写计划。

| 计划 | 设计里的阶段 | 内容 | 依赖 | 要用户 go 的地方 | 做完的判据 |
|---|---|---|---|---|---|
| **1 准备和传感器**（`2026-11-26-hunter-se-p1-prep-sensors.md`） | 0、1 | 实验目录和厂家资料；可行性试验；接线；CAN 只听；Helios 和 HWT9073 接进 dora_nav（驱动、档案、super_lio 和 hdl 读 `XYZITRR`）；台架上看实时数据 | 无 | 接线；CAN 只听；改 IMU 的波特率和频率；台架运行 | 设计"分阶段"表里阶段 0、1 的判据 |
| 2 阿克曼框架 | 3 | 档案 `ackermann`；Hybrid-A*（拷 bmegli，换掉 OMPL）；RPP 阿克曼模式；`cmd_gate` 倒车；sim2d 单车模型；契约；L1 阿克曼检查、自编协议的参考驱动、`selftest`；指南 | 计划 1 的可行性结论（场地和目标）。代码上和计划 1 独立，可以在等硬件的时候并行写 | 无（只在仿真和 vcan0 上） | 阶段 3 的判据 |
| 3 建图 | 2 | Orin 装上 Hunter；遥控建图；做场地；定位检查 | 计划 1 | Orin 换车（disable Tracer 的 `dora-nav`）；建图时上电（车由用户遥控） | 阶段 2 的判据 |
| 4 代理生成套件 | 4 | 简报；代理的 worktree（拿掉 `docs/superpowers/` 和传感器档案）；生成；审查（对照标准答案） | 计划 1、2、3 | 无 | 阶段 4 的判据 |
| 5 实车和收尾 | 5、6 | 轮子离地的台架；L4；报告；Orin 恢复 | 计划 4 | 每一步 | 阶段 5、6 的判据 |

仓库外的实验目录：`~/nvme/dora-lab/hunter/`。它不进 git，放：
- `vendor/`：厂家资料；
- `answer_key/`：标准答案，不给代理；
- `facts/`：用户量出来的硬件事实表；
- `spike/`：试验；
- `bench/`：台架数据流和记录。

进度记在 `docs/superpowers/plans/2026-11-26-hunter-se-progress.md`，和这份路线图、计划 1 一起建。
