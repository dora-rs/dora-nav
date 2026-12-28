# O-28 路径时间参数化

`time_parameterization_dora_node CONFIG.json` 为普通二维前向折线分配速度和相对时间。开启 `BUILD_LOCAL_PLANNER` 即可编译。独立数值入口见 [profile.h](src/profile.h)，不依赖 Dora、JSON 或仿真。参见[离线示例与构建命令](../../../../apps/time_parameterization/README.md)。

## 接口与时钟

[端口定义](config/ports.json)中的版本仅标识本模块协议。Dora C API 按实际字节数传输 UTF-8 JSON。每个 `path` 触发一次处理，正常通信下恰好一个 `timing_status`，仅成功时另发一个 `trajectory`。

* 另支持 A* v2 的成功路径（`interface_version=2`、`schema=path/v1`）。先校验完整 header、规划身份和关键点索引。轨迹保留源 header，状态和轨迹均带上通过校验的 interface_version、plan_id、revision。轨迹按弧长重新采样，原关键点索引只适用于输入折线。见[闭环接线与测试](../../../../tests/nav_pipeline/README.md)。
* 输入 Path v1 可省略 version，显式值仅接受 `"Path v1"`。header 为 map 帧，seq 为非负 uint64 整数，timestamp 为有限非负源秒数，主线 A* 使用启动后时间。goal_id 为 1–256 字节字符串。poses 仅有 x、y，单位 m，绝对值 ≤10⁶。error 必须为布尔值，reason 可选字符串，最多 1024 字节。拒绝未知键，包括 yaw、dir、replan_seq、start_escape 和额外约束。相邻完全重合点合并，保留非相邻重复位置。
* trajectory 保留 header、goal_id 和可选 execution。limits 为本次生效值。points 含 map 中的 x、y 和累计弧长 s_m（m），yaw_rad（从 +x 逆时针为正，rad），curvature_inv_m（左转为正，1/m），v_mps（前向 m/s），a_mps2（到下一点的恒定切向加速度，末点 0，m/s²），time_from_start_s（从 0 严增至 duration_s，s）。执行开始时单独建立相对时钟，不把源秒数与 epoch、仿真时间或轨迹时间相减。
* timing_status 包含可确认的 goal_id、seq、input_points（原数组长度），未知为 null。失败时 output_points 为 0，省略不可得的度量。成功时另含长度、时长、速度峰值、加速与减速峰值（正幅值）。compute_ms 按 steady_clock 计解析至轨迹序列化，排除状态序列化、排队和发送。
* 可选 execution 经 `dora_nav::execution::valid(execution, goal_id)` 校验，合法时在可解析请求的状态中保留。其线速和角速上限与配置取较小值。消费者仍须检查执行授权和期限。按 goal_id、seq、可选 execution 匹配两路乱序结果。失败、超时、切换请求时立即停用旧轨迹，另行执行停车策略。上游只有状态时可能无输入，静默不保证停车。

以下为可复算的示例。采用默认配置，0.04 m 直线对半分，峰值为 √0.02 m/s，数值已舍入，计算耗时仅为示意。

```json
{"header":{"timestamp":1.25,"seq":7,"frame_id":"map"},"goal_id":"line","poses":[{"x":0,"y":0},{"x":0.04,"y":0}],"error":false}
```

```json
{
  "version":"time_parameterization.trajectory/v1",
  "header":{"timestamp":1.25,"seq":7,"frame_id":"map"},"goal_id":"line",
  "limits":{"v_max_mps":1,"a_max_mps2":0.5,"d_max_mps2":0.5,"w_max_rad_s":1,"a_lat_max_mps2":0.5},
  "duration_s":0.565685425,
  "points":[
    {"x":0,"y":0,"s_m":0,"yaw_rad":0,"curvature_inv_m":0,"v_mps":0,"a_mps2":0.5,"time_from_start_s":0},
    {"x":0.02,"y":0,"s_m":0.02,"yaw_rad":0,"curvature_inv_m":0,"v_mps":0.141421356,"a_mps2":-0.5,"time_from_start_s":0.282842712},
    {"x":0.04,"y":0,"s_m":0.04,"yaw_rad":0,"curvature_inv_m":0,"v_mps":0,"a_mps2":0,"time_from_start_s":0.565685425}
  ]
}
```

```json
{"version":"time_parameterization.status/v1","goal_id":"line","seq":7,"input_points":2,"output_points":3,"success":true,"reason":"ok","length_m":0.04,"duration_s":0.565685425,"peak_v_mps":0.141421356,"peak_a_mps2":0.5,"peak_d_mps2":0.5,"compute_ms":0.1}
```

## 配置和预算

复制 [example.json](config/example.json) 后修改并重启。全部字段必填，拒绝额外键和重复键。前六项为有限数值，范围均为 [10⁻⁶, 1000]，布尔值无效。

| 字段 | 含义 |
|---|---|
| limits.v_max_mps | 线速上限 m/s |
| limits.a_max_mps2 | 切向加速上限 m/s² |
| limits.d_max_mps2 | 切向减速上限的正幅值 m/s² |
| limits.w_max_rad_s | 角速绝对值上限 rad/s |
| limits.a_lat_max_mps2 | 侧向加速度上限 m/s² |
| sample_step_m | 单边细分目标最大步长 m |
| max_input_points | 原始点数预算，整数 [2, 50000] |
| max_output_points | 输出点数预算，整数 [3, 100000] |

配置 ≤64 KiB，输入 ≤8 MiB，解析回调深度 ≤12、事件 ≤400000，每对象 ≤32 键，每键 ≤64 字节。按边估算点数后分配输出，轨迹 ≤32 MiB。配置错误、Dora 初始化、事件或发送错误非零退出。输入关闭、Stop 或事件流结束正常退出。

## 离散模型与插值

1. 用 double 在每条原边上等分，保留所有顶点。两点路径至少分两段。过短的非零段（小于 10⁻⁹ m）或弧长增量相对失真大于 10⁻⁷ 时拒绝。
2. 每条非零原边的所有细分段共用该原边的方向，同一原边内转角为零。原顶点处的相邻原边方向差按最短角展开至 [−π,π] 得 δ，内点航向为入边角加 δ/2 后归一化，曲率为 2δ/(前段长+后段长)。端点用单边航向和最近内点曲率。超过 π/2 的转角拒绝（容差 10⁻¹⁰ rad）。折线尖角没有连续切向，非均匀采样和短边会放大曲率变化，建议先平滑。
3. 每段取 K=max(|κ₀|,|κ₁|,|展开航向差|/ds)。对两端施加 min(V,Ω/K,√(a_lat/K))，直段 K=0 只限 V。首尾静止，先正向用 √(v²+2A ds)，再反向用 √(v²+2D ds) 降低上限。用 dt=2ds/(v₀+v₁) 积分，a=(v₁−v₀)/dt。逐段检查，限值绝对和相对容差各 10⁻⁹，积分距离残差 ≤10⁻⁹ m。
4. 在段内 τ=t−t₀，v=v₀+aτ，s=s₀+v₀τ+aτ²/2。用 (s−s₀)/ds 插值位置和展开航向，角速度为 v 乘展开航向差再除以 ds。到末端保持位置，参考速度归零。

约束仅覆盖离散参考模型，采样会影响峰值及总时间。无全局最优、加加速度、连续曲率、倒车、原地转向、指定终点姿态、碰撞或实车动力学保证。

## 状态原因与恢复

| reason | 操作 |
|---|---|
| ok | 匹配成功状态与轨迹后消费 |
| parse、duplicate_key | 修复非法 JSON、重复键、编码或数值溢出 |
| upstream_error | 查看 upstream_reason，处理上游失败后重发 |
| protocol、unsupported_field、unsupported_version、unsupported_path、frame、coordinate | 核对字段、版本、坐标范围与 map 帧，带控制语义的路径交给支持该协议的节点 |
| execution、execution_limit | 核对执行身份与额度，线速或角速额度小于 10⁻⁶ 时拒绝 |
| message_budget、input_budget、output_budget | 减小负载或在硬上限内调整点数与步长 |
| degenerate、sharp_turn、infeasible | 提供不同点、先平滑急弯或重新规划不可行段 |
| precision | 调整尺度或移除精度不足的短边后重发 |

请求彼此独立。拒绝时仅发失败状态。
