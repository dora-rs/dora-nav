# loc_refine_dora

开机自动全局重定位（没有初始位姿时自己在地图里找到车的位置），以及定位丢失后的自动重定位。算法是 superlio_stack 的 `loc_refine_core`（KISS-Matcher 粗配准 + small_gicp 精配准 + 歧义检查 + 状态机），逐字节拷在 `core/`（来源见 `PROVENANCE.md`，Apache-2.0）；本模块只把 ROS 节点换成 Dora 节点。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `cloud_body` | 输入 | `super_lio_dora` 的去畸变点云（XYZI，base_footprint 系，时间戳与 odom 相同；super_lio 要设 `CLOUD_BODY=1`） |
| `odom` | 输入 | `super_lio_dora/odom`（odom→base_footprint）；每条 odom 驱动一次状态机 |
| `trust` | 输入 | `loc_trust_dora/status`（`status` 0 = 可信）；超过 `trust_stale_s` 没更新当作不可信 |
| `map_pose` | 输入 | hdl 位姿（只用 `CORRECTED` 的）；新解与它一致时不重复发布 |
| `manual_initialpose` | 输入（可不接） | 人工给的初始位姿：它优先，正在算的解作废 |
| `initialpose` | 输出 | `{"header":{"timestamp","frame_id":"map"},"pose":{...},"source":"loc_refine"}`，给 hdl 和 loc_trust |
| `state` | 输出 | `{"timestamp","state","reason"}`，每 0.5 s（数据时间）一条；状态 WAIT_DATA / RELOCALIZING / CONVERGING / TRACKING / FAILED |
| `result` | 输出 | 每次求解一行 JSON，键同 ROS 版 `loc_refine/result`（`accepted`、`reason`、`x/y/yaw`、`inliers`、`overlap`、`ms`、`t_scan`、`t_published`…） |

## 参数

`argv[1]` = ROS 参数文件格式的 YAML（默认 `config/loc_refine_default.yaml`，拷自 superlio_bringup，门限在 Plan 5c 用 24 个车库时刻 + 132 个故障例标定，不含地图；车上用的 `apps/<apps_dir>/gen/loc_refine.yaml` 由机器人档案生成，见 `docs/ROBOT_PROFILE.md`）；环境变量 `MAP_PCD` 覆盖 `map_pcd`。地图或参数文件读不到时打印路径、退出码 2。

和 ROS 节点的区别：点云直接是 base 系的 `cloud_body`（不再查 TF）；所有时间都用数据时间戳（回放可复现）；求解在后台线程，地图也在后台加载（加载期间照常累积扫描）。

## 示例

```yaml
  - id: loc_refine
    path: ../build/modules/localization/loc_refine_dora/loc_refine_dora_node
    env: {MAP_PCD: ../maps/pcd/map.pcd}
    inputs:
      cloud_body: {source: super_lio/cloud_body, queue_size: 20}
      odom: {source: super_lio/odom, queue_size: 100}
      trust: loc_trust/status
      map_pose: hdl/pose
    outputs: [initialpose, state, result]
```

## 测试

`ctest --test-dir build -R "loc_refine|Reloc|ScanAccumulator|PoseUtil|Fsm|DriverConfig|LocRefineDriver"`：核心 32 个用例（原样）、`LocRefineDriver` 9 个、来源一致性检查、无 ROS 检查。离线 bench：`reloc_bench_dora <map.pcd> <scan.pcd>...`（同 ROS 版 `reloc_bench`）。依赖：`bash ~/dora-lab/deps/build_deps.sh small_gicp kiss_matcher`，没装时本模块跳过、其余照常编译。
