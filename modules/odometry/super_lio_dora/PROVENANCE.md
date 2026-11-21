# super_lio_dora 中 Super-LIO 核心的来源

- **上游：** https://github.com/23garyd/Super-LIO （Super-LIO 的分支），提交 `885e9b4`（2026-09-28，“lio.map.save_map_dir: absolute paths used as is”）。
- **许可证：** GPLv3（`LICENSE` 原样拷自上游）。本目录下 `core/` 的代码以及链接它的 `super_lio_dora_node` 都按 GPLv3 发布。
- **拷贝范围**（目录结构与上游 `src/` 一致，便于逐文件比对）：
  - `core/basic/include/basic/*`、`core/basic/src/{logs,Manifold}.cpp` ← 上游 `src/basic/`
  - `core/super_lio/include/{lio,common,OctVoxMap}/*` ← 上游 `src/super_lio/include/`（**不拷** `lio/super_lio_reloc.h`、`ros/`）
  - `core/super_lio/src/lio/{ESKF,params,super_lio}.cpp` ← 上游 `src/super_lio/src/lio/`（**不拷** `super_lio_reloc.cpp`、`src/ros/`、`src/apps/`）
- **唯一的改动**（只在 `core/super_lio/include/lio/super_lio.h`，3 行）：
  1. `#include "ros/ROSWrapper.h"` → `#include "data_wrapper.h"`
  2. `void setROSWrapper(const ROSWrapper::Ptr& wrapper)` → `void setDataWrapper(const DataWrapper::Ptr& wrapper)`
  3. `ROSWrapper::Ptr data_wrapper_;` → `DataWrapper::Ptr data_wrapper_;`
- **核心不再依赖 ROS：** ROS 相关的输入、同步、输出由本模块的 `src/data_wrapper.*`、`src/wire_format.*`、`src/param_loader.*` 和 `src/super_lio_dora_node.cpp` 取代（逻辑逐行对照上游 `src/ros/ROSWrapper.cpp`）。
- **自动检查：** `test/check_provenance.sh`（ctest `super_lio_provenance`）逐文件对比上游；`no_ros_in_super_lio_dora` 检查 `core/`、`src/` 里没有 ROS 头文件。
