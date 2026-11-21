# pose_fuser

把地图定位的位姿（低频、有延迟）和里程计（高频、平滑）合在一起：算出 `map→odom`，再按里程计的频率输出机器人在地图里的位姿 `map→base_footprint`。DORA_NAV 没有 TF 树，坐标关系都在消息里显式传递（与 ROS 版语义相同：`odom→base_footprint` 来自 Super-LIO，`map→odom` 来自地图定位）。

## 输入 / 输出

| id | 方向 | 内容 |
|---|---|---|
| `odom` | 输入 | Odometry JSON，`odom→base_footprint`（`super_lio_dora/odom`） |
| `map_pose` | 输入 | 位姿 JSON，扫描时刻的 `map→base_footprint`（`hdl_localization_dora/pose`）。带 `"status"` 且不是 `CORRECTED` 的位姿（只是 UKF 预测、没配准上）**不用**；没有 `status` 字段的位姿源一律当作有效 |
| `map_odom` | 输出 | 每次重算时的 `map→odom`（`frame_id` = `map`，`child_frame_id` = `odom`） |
| `map_base` | 输出 | 每条 odom 一条：Odometry JSON，`map→base_footprint` = `map→odom ∘ odom→base_footprint`，`twist` 原样照搬 odom（机体系） |

## 怎么算

- 地图位姿的时刻 t 一般就是某条 odom 的时刻（hdl 吃 `super_lio_dora` 的 `cloud_body`，时间戳与 odom 相同）；不相同时在前后两条 odom 之间插值（位置线性、姿态 slerp）。
- 地图位姿比最新 odom 还新：先挂起（最多 10 条），等后面的 odom 到了再算。
- 比 2 s 的 odom 历史还旧，或前后两条 odom 相隔超过 0.2 s：丢弃，节点退出时打印丢弃数。
- odom 时间戳回跳（录包循环、`super_lio_dora` 重启）：清空历史和 `map→odom`，直到下一个地图位姿才再输出 `map_base`。
- 地图位姿停了以后 `map→odom` 保持上一次的值，**不判断是否过期**——定位是否可信由 loc_trust 判断（Plan 7 M3）。

## 示例

```yaml
  - id: pose_fuser
    path: ../build/modules/localization/pose_fuser/pose_fuser_node
    inputs:
      odom: {source: super_lio/odom, queue_size: 100}
      map_pose: {source: hdl/pose, queue_size: 10}
    outputs: [map_odom, map_base]
```

## 测试

`ctest --test-dir build -R PoseFuser`（需要 GoogleTest，`apt install libgtest-dev`；没装时只编节点）：合成、插值、挂起、过旧丢弃、间隔过大、时钟回跳、`status` 过滤、坏 JSON、JSON 往返。
