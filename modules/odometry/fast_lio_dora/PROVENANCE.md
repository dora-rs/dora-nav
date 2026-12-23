# FAST-LIO 来源与适配记录

## 输入快照

本模块的 `core/fast-lio/` 来自用户提供的 `FAST-LIO-main/crates/fast-lio/`，于 2026-12-12 接入。输入是下载目录，没有 Git 元数据，因此无法确定该快照的上游提交；这里不编造提交号。

原项目 Cargo 元数据声明仓库为 https://github.com/DoraCN/FAST-LIO ，源码注明是 HKU FAST-LIO2 的 Rust 移植。仅复制算法 crate；不复制 `fast-lio-driver`、`fast-lio-app`、`lidar-map`、`lidar-nav` 或 `nav-app`。

`UPSTREAM_SHA256.json` 记录输入 crate 的逐文件 SHA-256，以及原 workspace Cargo.toml、Cargo.lock、README 和两份许可证的摘要。模块根 Cargo.toml 提供算法 crate 原有的 workspace 元数据与 nalgebra 0.33 依赖；新的 Cargo.lock 用于本模块独立、可复现地构建。

## 最小核心改动

完整逐行差异保存在 `LOCAL_PATCHES.patch`，其余算法文件维持输入快照：

- 设置扫描线数量时同步分配内部缓冲，避免默认 Avia/16 线访问原先仅 6 条的缓冲。
- 增加待处理扫描计数和成功帧的只读视图（实际起止时间、当前扫描去畸变点云）。每次尝试处理前取消旧视图的有效性。
- 增加 IMU 队列计数和可选的原始扫描末端时间输入；显式末端用于同步，避免预处理抽点丢掉最后一点后提前结束扫描。旧输入 API 的时间估计保持原样。
- 空 IMU 组不保留旧的点云输出；扫描时间回退时清除已暂存扫描标志，避免后续同步复用旧扫描。
- 修正去畸变遍历的边界：帧首点与最早保留点各处理一次，补偿跨扫描间隔时使用真实 IMU 状态时刻，初始化状态锚定到已消费扫描末端。平移及旋转的手算场景有独立回归测试。
- 修正 IEKF 小测量分支的矩阵拷贝边界：`K*H` 为 23×23，不应按匹配点数量截断列。少于 12 条对应时也保留全部位姿/外参列；使用解析后验及真实五点扫描回归核对。
- 移除 Avia 未开启特征提取时的整帧与逐线冗余预留，只保留等价的相邻点比较状态；特征开启时逐线按实际点增长，不按整帧大小为每线预留。输出逐字段位级对照与资源回归覆盖该分配优化。
- 修正可选特征提取的 `plane_judge` 扫描线末端边界：未达到最小跨度就耗尽扫描线时拒绝不完整候选，清除方向，避免后续几何访问和闭区间标记越界；实际末点已满足条件时照常分类。Avia/Ouster/Velodyne 与短/盲线有回归。
- 增加对应回归测试（含新增 `tests/review_low_features.rs`、`tests/feature_boundaries.rs`）；不改 IEKF、点面残差、增量树等估计公式。

原 `LioResult.time` 的帧首语义保持不变。适配器使用新增帧视图的实际末端时间，不能直接把原字段标为帧末位姿时间。适配层另外负责线格式、单位、外参、底盘位姿/速度、原点、错误和缓冲约束，位于 `src/`。

校验不需要原始下载目录：

```bash
python3 modules/odometry/fast_lio_dora/test/check_provenance.py
```

校验器在临时目录反向应用记录补丁，再按 `UPSTREAM_SHA256.json` 核对还原后的完整 crate 文件集合及内容。额外或缺失的文件、没有记入补丁的算法改动都会失败。

## 许可证与待澄清的来源差异

保留用户输入的 `LICENSE-MIT`、`LICENSE-APACHE`；vendored crate 的 Cargo 元数据保留其原始声明。新增适配器代码按 GPL-2.0-only 发布，模块根 Cargo.toml 的 license 字段指该适配器声明。

输入快照 README 声称移植部分保留“BSD 风格”原始条款，但其引用的 [HKU FAST_LIO 上游 LICENSE](https://github.com/hku-mars/FAST_LIO/blob/main/LICENSE) 实际是 GNU GPL Version 2。本模块另保留其文本为 `LICENSE-GPL-2.0`。Rust 语言移植本身不能证明原作品的许可证义务已经消失。

这项来源声明冲突尚未取得原作者解释或额外授权证明。上述文件用于保留证据和明确本地改动，不构成对整份输入快照重新授权的确认。公开分发前应核对移植来源和适用条款；不能直接沿用输入 README 的 BSD 说法。本次工作不执行远程提交或发布。

## Dora API

生产节点使用仓库安装说明固定的 Dora C node API 1.1.0；`build.rs` 针对提供的 `node_api.h` 检查枚举和函数签名，将同目录的 `libdora_node_api_c.a` 封装成仅导出所需 C 函数的私有共享库。这样隔离 SDK 自带的 Rust 标准库，避免与节点工具链产生重复符号。测试替身只用于生命周期和错误路径验证，不冒充完整 Dora 运行时。
