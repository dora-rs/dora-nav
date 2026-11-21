# loc_refine_core 来源

`core/` 是 superlio_stack 仓库 `superlio_loc_refine` 包在提交 **`36bee3d`**（2026-11-07，“ambiguity check cannot be skipped or crowded out; no stuck solves”）的逐字节拷贝，许可 Apache-2.0（原包 `package.xml`），本目录的 `LICENSE` 是 Apache-2.0 全文。

| 本目录 | 原包路径 |
|---|---|
| `core/include/superlio_loc_refine/{reloc_solver,scan_accumulator,reloc_fsm,pose_util}.hpp` | `include/superlio_loc_refine/…` |
| `core/src/{reloc_solver,scan_accumulator,reloc_fsm}.cpp` | `src/…`（库 `loc_refine_core`） |
| `core/src/reloc_bench.cpp` | `src/reloc_bench.cpp`（离线 bench，这里叫 `reloc_bench_dora`） |
| `core/test/{scene.hpp,test_*.cpp}` | `test/…`（合成场景，带随机种子） |

**没拷：** `src/loc_refine_node.cpp`（ROS 节点；它的逻辑在 `src/driver.*` 里重写成不依赖 ROS 的 `LocRefineDriver`）。

**改动：无。** `test/check_provenance.sh`（ctest `loc_refine_provenance`）逐文件和 `git show 36bee3d:superlio_loc_refine/<path>` 比对，并检查没有缺文件、没有多文件；本机没有 superlio_stack 仓库时以退出码 77 结束，ctest 记为“跳过”而不是“通过”。

依赖（`~/dora-lab/deps/build_deps.sh small_gicp kiss_matcher`，与 ROS 版同一提交、同一编译选项）：KISS-Matcher `8b58b118`（MIT-SPARK/KISS-Matcher，FetchContent 拉 ROBIN v.1.2.7 和 pmc），small_gicp `2c6c7831`（koide3/small_gicp，`BUILD_HELPER/OPENMP/TBB=ON`）。
