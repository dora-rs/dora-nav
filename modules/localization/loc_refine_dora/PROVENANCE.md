# loc_refine_core 来源

`core/` 来自 superlio_stack 仓库 `superlio_loc_refine` 包在提交 **`36bee3d`**（2026-11-07，“ambiguity check cannot be skipped or crowded out; no stuck solves”）的快照，许可 Apache-2.0（原包 `package.xml`），本目录的 `LICENSE` 是 Apache-2.0 全文。生产头文件和实现保持逐字节一致，测试文件的本地修正记录在 `LOCAL_PATCHES.patch`。

| 本目录 | 原包路径 |
|---|---|
| `core/include/superlio_loc_refine/{reloc_solver,scan_accumulator,reloc_fsm,pose_util}.hpp` | `include/superlio_loc_refine/…` |
| `core/src/{reloc_solver,scan_accumulator,reloc_fsm}.cpp` | `src/…`（库 `loc_refine_core`） |
| `core/src/reloc_bench.cpp` | `src/reloc_bench.cpp`（离线 bench，这里叫 `reloc_bench_dora`） |
| `core/test/{scene.hpp,test_*.cpp}` | `test/…`（合成场景，带随机种子） |

**没拷：** `src/loc_refine_node.cpp`（ROS 节点；它的逻辑在 `src/driver.*` 里重写成不依赖 ROS 的 `LocRefineDriver`）。

**本地测试修正**

`LOCAL_PATCHES.patch` 只修改 `core/test/test_reloc_solver.cpp`。原歧义测试使用的空房间在默认 KISS-Matcher 粗配准中可能只有 7 个内点，低于 10 个的默认门槛，正确地提前返回 `few_inliers`，因此不能稳定覆盖后续歧义检查。

修正后的场景由带特征的房间及其绕中心旋转 180° 的副本构成，保留两个等价位姿。在三个固定采样种子下，测试要求粗配准内点数和主匹配重叠率达到原有门槛，仍严格要求 `ambiguous`，并验证第二个解的重叠率达到歧义拒绝条件。原空房间另行保留为安全拒绝测试。运行算法、默认阈值、公共场景辅助函数和 Dora 节点架构未改动。

`test/check_provenance.sh`（ctest `loc_refine_provenance`）在临时副本中反向应用记录补丁，再将全部 13 个文件和 `git show 36bee3d:superlio_loc_refine/<path>` 逐字节比较，仍检查缺失和额外文件。校验器只允许补丁触及上述测试文件，生产文件的补丁或未记录改动会失败。本机没有 superlio_stack 仓库时仍以退出码 77 结束，ctest 记为跳过。

`test/test_provenance.py` 使用独立的临时 Git 测试夹具，验证记录补丁、篡改、额外和缺失文件及上游不可用等处理。该测试不冒充真实上游来源比对。

依赖（`~/dora-lab/deps/build_deps.sh small_gicp kiss_matcher`，与 ROS 版同一提交、同一编译选项）：KISS-Matcher `8b58b118`（MIT-SPARK/KISS-Matcher，FetchContent 拉 ROBIN v.1.2.7 和 pmc），small_gicp `2c6c7831`（koide3/small_gicp，`BUILD_HELPER/OPENMP/TBB=ON`）。
