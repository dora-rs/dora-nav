# HDL 状态离线回放

从仓库根目录运行，使用 Ubuntu x86_64、Python 3.11+（含 venv）、curl、CMake、Ninja、C++17、OpenMP、MPI、Threads 和 CI native 作业列出的开发包。包括 PCL、Eigen3、Boost system/filesystem、nlohmann-json、yaml-cpp、TBB、glog、gflags、GTest 和 GMock。不要启用 Python -O。使用本机独立的 Dora CLI、Python 和 C SDK 1.1.0，所有数据在新目录生成。详见[端口和配置](../../modules/localization/hdl_localization_dora/README.md)。

```bash
set -euo pipefail
W=$(mktemp -d)
export TMPDIR="$W" XDG_CACHE_HOME="$W/cache" PYTHONDONTWRITEBYTECODE=1
unset PYTHONPATH
python3.11 -m venv "$W/venv"
source "$W/venv/bin/activate"
python -m pip install dora-rs-cli==1.1.0 dora-rs==1.1.0 pyarrow numpy pyyaml pytest
dora --version
mkdir "$W/sdk"
curl -fL --retry 3 -o "$W/sdk.tgz" https://github.com/dora-rs/dora/releases/download/v1.1.0/dora-c-libraries-x86_64-unknown-linux-gnu.tar.gz
echo "8873dcd068c59572669cd33f071e30989543679b5e4fdeb647939f042ee66340  $W/sdk.tgz" | sha256sum -c -
tar -xzf "$W/sdk.tgz" --strip-components=1 -C "$W/sdk"
printf 'enable_language(C)\nfind_package(MPI COMPONENTS C)\n' > "$W/mpi.cmake"
cmake -S third_party/ndt_omp -B "$W/ndt" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$W/deps" -DCMAKE_PROJECT_INCLUDE="$W/mpi.cmake"
cmake --build "$W/ndt" -j2
cmake --install "$W/ndt"
cmake -S . -B "$W/build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DDORA_ROOT="$W/sdk" \
  -DCMAKE_PREFIX_PATH="$W/deps" -DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF \
  -DBUILD_MAPPING=OFF -DBUILD_VISUALIZATION=OFF
cmake --build "$W/build" -j2 --target hdl_localization_dora_node test_hdl_localization_dora
H="$W/build/modules/localization/hdl_localization_dora"
ctest --test-dir "$H" --no-tests=error --output-on-failure
EX=apps/hdl_localization_status
python -m pytest -q -o cache_dir="$W/pytest" "$EX"
for scenario in nominal reject recovery legacy edges; do
  python "$EX/run_example.py" --node "$H/hdl_localization_dora_node" \
    --case "$scenario" --out "$W/$scenario" --timeout 120
done
```

每次使用新输出目录。运行器创建 PCD、点云、plan.json、config.json、启动脚本和 dataflow.yml，并在该目录执行 `dora validate dataflow.yml` 和 `dora run dataflow.yml`。固定种子 2301，墙面、地板和不同高度的柱子，在单位位姿下逆变换为扫描。bad 将局部 1500 点沿 y 移动 1.2 m。NDT 单线程，阈值固定 0.01，连续 3 次失败即 lost。此合成几何只验证功能。

- nominal 检查连续校正和几何偏差。reject 检查四次真实拒绝，分开验证高分与未收敛。未触发的分支可由 C++ 单测覆盖。
- recovery 先好、连续坏、恢复，再两次重置并各匹配一帧。legacy 移除 status 连线，仅读旧 pose。
- edges 等待初值，重复输入同一重置，再发一个完全超出裁剪距离的扫描和一个正常扫描。对齐点云开启，算法时间偏移 0.05 s。

replay.py 在 50 ms tick 上发送，等待每条事件对应的 ack 文件，期间持续发 pulse，单条最多等待 30 s。check.py 独立解析 UInt8，按代与序号配对，逐条核实后确认。最后一条确认后源退出。sent.jsonl、received.jsonl、两阶段日志和 report.json 用于核对接纳、处理、传输、退出码及耗时。valid_poses 只计 ok，legacy 按已核实的校正位姿计。legacy 没有处理时长字段。命令返回非零或报告缺失均应排查。

## 独立真值自检

先冻结室内直行、转弯、走廊、停驻和特征变化段、初始化排除窗口、标定、时间转换与允许的最大间隙。保留完整输入、原始轨迹、标定版本、精度、采样率及摘要。真值必须来自独立测量系统。按独立外参把真值转换到相同车体参考点，禁止用 HDL 输出事后拟合。对基线和新节点使用相同的输入与配置。

三份 UTF-8 CSV 首行如下，列顺序不限。frame_id 为 map，child_frame 与标定一致，clock_domain 标识已统一的算法时间轴，三者须在所有记录中相同。stamp_ns 是正整数 ns，严格递增，重复或倒序报错，换代后时间也须连续。

```csv
stamp_ns,frame_id,child_frame,clock_domain,x_m,y_m,z_m,qw,qx,qy,qz
stamp_ns,frame_id,child_frame,clock_domain,x_m,y_m,z_m,qw,qx,qy,qz,generation,header_seq,state,validity
stamp_ns,frame_id,child_frame,clock_domain,generation,scene
```

1. truth.csv 按测量系统原始采样时刻导出。位置 m，四元数 wxyz，范数允许偏差 0.001，再归一化。
2. poses.csv 从实收 pose 与 cloud 状态按 generation 和 header_seq 合并。从 pose.header.timestamp 秒转 ns，四舍五入，不再加扫描偏移。无坐标 invalid 记录可留空七个数值列。无输出时不要虚构记录。旧版无独立状态时，用回放重置日志和扫描时间恢复代和递增关联号，按原始大写匹配结果标记 corrected 为 converged/ok、其他预测为 degraded/low_confidence，记录这种基线标签的局限。
3. scans.csv 从输入扫描和受理重置时间线预先导出，包含缺输出、低置信及丢失时刻。按原始扫描秒加一次偏移后转 ns，与估计按代和时间精确配对。scene 可省略，默认 all。期望外估计报错。

```bash
python "$EX/evaluate_truth.py" --truth truth.csv --estimates poses.csv \
  --expected scans.csv --max-gap-ms 20 --out evaluation
```

20 ms 仅为已知 100 Hz 真值允许跨两个周期的示例。真值精确配对或包围插值，位置线性、姿态最短弧 SLERP，不外推。frames.csv 保留逐帧差值和缺口。metrics.json 按全程、场景、有效性和可用帧报告均值、RMSE、P50、P95、最大值、超限时刻、覆盖与联合通过率。二维为平面距离，三维含高度，航向取绕回 ±180° 后绝对差。带数值的 lost 仍参与关联误差统计，不计入可用覆盖。低置信单列且保留在总体分母。

保守内部规则要求全覆盖且每帧三维 ≤0.15 m、航向 ≤5°，边界仅留 1e-12 浮点容差。退出码 0 表示通过该自检，2 为输入或参数错误，3 为缺真值，4 为零关联，5 为覆盖缺口，6 为覆盖完整但超限。此规则不替代正式验收协议。
