# FAST-LIO 合成长跑工具

对真实 `Engine` 的线格式解码、IMU/点云同步、算法、输出编码和后台检查点执行连续压力测试。无雷达/底盘连接，不包含 Dora SDK、coordinator、驱动或传输队列；这是模块软件测量，不是实车、精度或硬实时认证。

需要原生 macOS/Linux、Rust >=1.87 和 C 编译器。独立 workspace 的 Cargo.lock 固定依赖；不会修改模块主 Cargo.lock。默认每秒10扫描、200个IMU样本，静止三平面场景；先生成输入，再计时处理。输出即时校验/释放，不累积点云。RSS是当前进程内存，包含分配器和测量工具；每100帧采样，峰值来自内核getrusage。记录所有逐帧耗时需要8字节/帧有界指标数组，因此小幅RSS增长也可能来自指标数组触页，并不自动证明泄漏。

```bash
python3 run.py --frames 36000 --points 1200 --format MID360 --mode nav --out /tmp/lio-stress-nav
python3 run.py --frames 36000 --points 12000 --format MID360 --mode mapping --out /tmp/lio-stress-map
python3 run.py --frames 600 --points 12000 --mode mapping --paced --out /tmp/lio-stress-paced
```

在本目录运行；`--out` 必须是新的或空的绝对目录，不应使用正式地图目录。`--offline` 适用于依赖已缓存时，`--target-dir` 可将编译产物放到其他目录。原始 CLI 参数亦可从 `cargo run --release --locked -- FORMAT FRAMES POINTS MODE OUT_DIR fast|paced CHECKPOINT_FRAMES` 调用。

`summary.json` 包含输出数、平均/p50/p95/p99/最大服务耗时、超过100ms的次数、当前/峰值RSS、结束保存耗时。`slowest_frame` 是处理耗时最长的输入帧序号，从 0 开始计数。`samples.csv` 每 100 帧及最后一帧记录一次，最长耗时帧可能落在两个采样点之间。输入生成与采样记录不在服务时间内；输出JSON校验和释放在内。`modeled_max_queue_delay_ms` 是以固定100ms到达周期和实测服务时间递推的单服务器积压模型，不是 Dora 实际队列。`--paced` 另外记录按墙钟10Hz提交时的末端迟到量；这同样不包含独立驱动/传输调度。

默认加速模式的36000帧代表1小时**传感器时间**，实际用时取决于机器；不要称为1小时墙钟实测。固定场景适于观察时间性增长，但不能代表移动大场景、真实传感器噪声或Xavier性能。每帧服务耗时包含请求快照的开销，后台写盘与帧处理并行。结束时等待后台写入和保存最终 ASCII 地图的总耗时单独统计，不混入正常处理帧。
