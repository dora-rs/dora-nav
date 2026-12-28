# O-27 路径平滑

`path_smoother_dora_node CONFIG.json` 按输入触发，处理普通前向 A* 的 map 折线。[独立示例](../../../../apps/path_smoothing/README.md) 说明依赖、构建和运行。打开 `BUILD_LOCAL_PLANNER` 即可构建，C++17 库 `path_smoother_lib` 也可单独链接。默认导航图保持原状。

## 接口

[端口清单](config/ports.json) 中的版本仅在本模块标识接口。Dora C API 按字节长度接收 UTF-8 JSON。每次请求有一个状态，两个输出端口的到达顺序不作保证。按 `goal_id`、`seq` 和可选的 `execution` 匹配。

| 方向、端口 | 类型 | 语义 |
|---|---|---|
| 输入 `path` | Path v1 或 A* v2 | 主线 A* 的扁平坐标数组，顺序线性连接 |
| 输出 `smoothed_path` | 与输入相同 | 成功保留原始 header、目标、执行上下文和首尾坐标。失败行为见下表 |
| 输出 `smooth_status` | path_smoother.status/v1 | `version`、可识别的目标和序号、可用的执行上下文、`success`、`changed`、`reason`、统计量 |

A* v2 仅接受 `interface_version=2`、`schema=path/v1` 的成功路径。节点校验完整 header、plan_id、revision 与 key_waypoints，并在静态图上复核净空。静态地图无法表示全部动态禁行区，因此保留原始折线和索引，成功时返回 `validated` 和 `changed=false`。失败只发状态。状态保留通过校验的规划身份。见[闭环接线与测试](../../../../tests/nav_pipeline/README.md)。

下例及普通错误信封适用于 Path v1。

```json
{"header":{"timestamp":1.25,"seq":1,"frame_id":"map"},"goal_id":"turn-L","poses":[{"x":1,"y":1},{"x":3,"y":1},{"x":3,"y":7}],"error":false}
```

`header.timestamp` 为非负源秒数，当前规划器从启动起计时。不得与 epoch 或其他时钟直接相减。`seq` 为非负整数，`goal_id` 是非空字符串，坐标以米计，绝对值不超过 10⁶。`error` 必须为布尔值，`reason` 可选字符串。若带执行上下文，节点先用非空字符串 `goal_id` 和仓库的 `dora_nav::execution::valid` 校验。即使因帧或协议被拒绝，状态也会原样保留通过校验的 `execution`。未提供或未通过校验时，状态省略该字段。仅接受这组字段，不推断扩展时钟、有效性或协议。没有速度、时间参数化或轨迹控制。

`input_points` 为原数组长度，`points` 为输出点数，失败为 0。`kept_points` 只计因碰撞回退仍受阻的不同原始顶点，每个索引最多一次。`length_m`、`max_turn_rad`、`sum_turn_sq_rad2` 分别表示折线长度、最大转角和转角平方和，前缀 `input_` 表示输入值。相邻完全重合的点只算一次，对非零相邻边 u、v 用 atan2(|u×v|, u·v) 计算转角。不可得的身份或度量为 null。`duration_s` 用 steady_clock 计算，从进入报文处理到构造回复对象结束，含解析和碰撞校验，不含序列化、发送和排队。

| reason | 处理和恢复 |
|---|---|
| `smoothed` | 成功，有圆角，转角平方和下降且最大角不增加（容差 10⁻⁸ rad） |
| `already_straight` | 安全的两点或直线路径，可能加密，changed 为 false |
| `invalid_json`、`message_too_large` | 仅状态。检查 JSON、重复键、深度（≤16）、解析事件数（≤100000）及载荷（≤1 MiB） |
| `unsupported_path` | 仅状态。拒绝 yaw、dir、换向、replan_seq、start_escape、未知约束和不匹配的版本字段。请选择支持相应协议的处理链 |
| `wrong_frame` | 普通请求的帧名为字符串但不是 `map`，仅发状态。请上游先转换坐标。含不支持的协议扩展时优先报 `unsupported_path` |
| `invalid_path`、`invalid_point` | 检查必填字段、类型、身份、执行上下文和数值。帧缺失或类型错误、身份或执行上下文无效时仅发状态，原因是 `invalid_path` |
| `upstream_error` 或上游原始原因 | 上游已报错，优先传递非空原因。待上游重新规划 |
| `too_few_points`、`too_many_points` | 保留至少两个不同的相邻点，限制原始点数 |
| `unsafe_input`、`unsafe_output` | 原始或最终折线碰撞、越界或净空不足。检查同源地图并重新规划 |
| `no_safe_improvement` | 弯路无法安全改善。检查原路、拐角和回退参数 |
| `budget_exceeded` | 超过输出点数或单请求 2000 万候选栅格预算。调整采样步长或缩短单次规划范围 |

失败时不发布可执行几何。只有普通协议、身份可信且 header 合法的 `map` 请求通过上述检查后，才会在上游报错、点数不足、碰撞等失败时另发 `error=true, poses=[], reason` 信封，保留 header、goal_id 和可选的合法 execution。上游原因为 `wrong_frame` 的合法 map 错误请求也会发信封。仅发状态时，`smoothed_path` 没有任何消息。

下一个请求独立处理，无缓存、无重发。Stop、输入关闭或事件流结束时释放资源退出，未知事件忽略，初始化、Dora 错误事件或发送失败时非零退出。

Pure Pursuit 对匹配目标与上下文的普通错误路径会终止目标，忽略不匹配的上下文，其他目标的路径可能被暂存。消费者应同时监听状态，在请求更新时停用旧结果，并设路径超时、失联停用和独立安全门。静默不会主动撤销下游路径，本节点没有制动功能。

## 静态地图与参数

以 [example.json](config/example.json) 为例，七项均必填，无隐式默认值。`src/config.cpp` 中的 loadSettings 和 preflight 检查配置和地图，缺项、多余字段、越界或坏文件均报错并非零退出。修改后重启节点。

| 参数 | 示例 | 范围及单位 |
|---|---:|---|
| map_yaml | map.yaml | 非空路径，相对配置文件解析 |
| clearance_m | 0.15 | [0,10] m，中心线到禁区边界的净空，可按外接半径加裕量选取 |
| corner_trim_m | 0.8 | [0.001,10] m，单侧最大切入距离 |
| sample_step_m | 0.05 | [0.002,10] m，输出相邻点间距上界 |
| max_backtracks | 8 | 整数 [0,16]，首次尝试之外的减半次数 |
| max_input_points | 10000 | 整数 [2,10000]，输入点数上限 |
| max_output_points | 50000 | 整数 [2,50000]，输出点数上限 |

与规划器使用同一份静态栅格。配置及 YAML 分别限 64 KiB。map_server 子集每行一项，支持空行和整行注释。仅接受未加引号的 image 路径（相对 YAML 解析）、resolution（0.001 至 10 m/格）、origin（JSON 数组 [x,y,0]，米制原点各分量绝对值 ≤10⁶，yaw 必须为零）、negate（0 或 1）、free_thresh 和 occupied_thresh（0 ≤ free < occupied ≤ 1）。可选 `mode` 只接受 `trinary`。使用二进制 P5，每边 1 至 65536 格，总计 ≤16777216 格，头部 ≤64 KiB，最大灰度 255 后紧接 LF 和精确数量的单字节像素。启动时保持文件不变。

预检后由 `nav_costmap::loadMapYaml` 翻转图像行序，使栅格第 0 行对应最小 y。negate 为 0 时占据概率为 (255−灰度)/255，为 1 时为灰度/255。仅低于 free_thresh 的自由格（0）可通行。占用（100）、未知（−1）和图外均禁止。不接收二进制动态代价地图。

## 几何与边界

1. `src/geometry.cpp` 先检查全部原始边，合并同向共线点（角容差 10⁻¹² rad）。保留近回折（≥3.13 rad）及邻边小于 10⁻⁶ m 的顶点。
2. 从顶点 B 沿两侧各切入一次，取配置上限与两邻边长度的 45% 中的最小值 d。用切点 P、Q 和 B 生成二次 Bézier，均分至少两段，按参数导数上界 2d 限制弦长。直线逐段加密，保留切点。连接或弦受阻就减半重试，切入小于 10⁻⁷ m 或次数耗尽时保留原角。
3. 每条边按扩展包围盒枚举栅格，对禁止格用两个闭矩形条带和四个角圆盘精确表示欧氏净空区域。检查整条线段与这些区域的相交，净空额外加 10⁻⁸ m，触边、擦角也拒绝。发布前重新遍历最终折线的全部边。

安全检查范围限于配置的静态图和输出折线，不覆盖连续 Bézier、图外信息、未入图的临时禁行区、实时障碍或车辆动力学。示例数值仅供仿真，实际系统还需感知避障和安全门。
