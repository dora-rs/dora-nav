project(loc_refine_dora)

# State-machine and input-order regressions do not need the registration solver.
# Keep them in the core CI build even when KISS-Matcher / small_gicp are absent.
find_package(GTest QUIET)
if(GTest_FOUND)
  find_package(Eigen3 QUIET)
  find_package(nlohmann_json QUIET)
  if(Eigen3_FOUND AND nlohmann_json_FOUND)
    find_package(Threads REQUIRED)
    enable_testing()
    add_executable(test_odom_restart test/test_odom_restart.cpp src/driver.cpp
      core/src/scan_accumulator.cpp core/src/reloc_fsm.cpp)
    set_target_properties(test_odom_restart PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
    target_include_directories(test_odom_restart PRIVATE src core/include
      ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include)
    target_link_libraries(test_odom_restart PRIVATE Eigen3::Eigen nlohmann_json::nlohmann_json
      GTest::gtest_main Threads::Threads)
    include(GoogleTest)
    gtest_discover_tests(test_odom_restart)
  endif()
endif()
# Plan 7 M3: global relocalization. loc_refine_core (KISS-Matcher + small_gicp, Apache-2.0) is a byte copy of
# superlio_stack/superlio_loc_refine at 36bee3d (PROVENANCE.md); the dora wrapper replaces the ROS node.
# Without KISS-Matcher / small_gicp this module is skipped and the rest of DORA_NAV still builds.
# ignore ~/.cmake/packages: user registries can hold stale build-tree entries (seen on the Orin for robin)
set(CMAKE_FIND_PACKAGE_NO_PACKAGE_REGISTRY ON)
find_package(robin QUIET)
find_package(kiss_matcher QUIET)
find_package(small_gicp QUIET)
if(NOT kiss_matcher_FOUND OR NOT small_gicp_FOUND)
  message(STATUS "loc_refine_dora: KISS-Matcher / small_gicp not found, solver/node skipped "
                 "(bash ~/dora-lab/deps/build_deps.sh small_gicp kiss_matcher)")
  return()
endif()
find_package(Eigen3 REQUIRED)
find_package(TBB REQUIRED)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

# the solver takes ~2 s per solve optimised; keep it optimised even in a Debug DORA_NAV build (as upstream: Release)
set(LOC_REFINE_OPT $<$<NOT:$<CONFIG:Release,RelWithDebInfo,MinSizeRel>>:-O3>)

add_library(loc_refine_core STATIC core/src/reloc_solver.cpp core/src/scan_accumulator.cpp core/src/reloc_fsm.cpp)
set_target_properties(loc_refine_core PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_compile_options(loc_refine_core PRIVATE ${LOC_REFINE_OPT})
target_include_directories(loc_refine_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/core/include)
target_link_libraries(loc_refine_core PUBLIC kiss_matcher::kiss_matcher_core small_gicp::small_gicp Eigen3::Eigen
                      OpenMP::OpenMP_CXX)

add_executable(reloc_bench_dora core/src/reloc_bench.cpp)
set_target_properties(reloc_bench_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_compile_options(reloc_bench_dora PRIVATE ${LOC_REFINE_OPT})
target_include_directories(reloc_bench_dora PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(reloc_bench_dora loc_refine_core ${PCL_LIBRARIES})

# the ROS node's logic without ROS (LocRefineDriver) + the ROS-format parameter file reader
find_package(yaml-cpp REQUIRED)
add_library(loc_refine_driver STATIC src/driver.cpp src/driver_config.cpp)
set_target_properties(loc_refine_driver PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(loc_refine_driver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include)
target_link_libraries(loc_refine_driver PUBLIC loc_refine_core yaml-cpp)

find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
add_executable(loc_refine_dora_node src/loc_refine_node.cpp)
set_target_properties(loc_refine_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(loc_refine_dora_node PRIVATE ${DORA_INCLUDE_DIR} ${PCL_INCLUDE_DIRS})
target_compile_definitions(loc_refine_dora_node PRIVATE LOC_REFINE_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(loc_refine_dora_node loc_refine_driver ${PCL_LIBRARIES} nlohmann_json::nlohmann_json
                      ${DORA_NODE_API_LIB} Threads::Threads dl rt)

enable_testing()
add_test(NAME loc_refine_provenance COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/check_provenance.sh)
set_tests_properties(loc_refine_provenance PROPERTIES SKIP_RETURN_CODE 77)
add_test(NAME no_ros_in_loc_refine_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|pcl_conversions|mcl_3dl_msgs)' ${CMAKE_CURRENT_SOURCE_DIR}/core ${CMAKE_CURRENT_SOURCE_DIR}/src")

# unit tests only where GoogleTest is installed (libgtest-dev); the node and the bench build without it
find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  foreach(t test_reloc_solver test_scan_accumulator test_pose_util test_reloc_fsm)
    add_executable(${t} core/test/${t}.cpp)
    set_target_properties(${t} PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
    target_compile_options(${t} PRIVATE ${LOC_REFINE_OPT})
    target_link_libraries(${t} loc_refine_core GTest::gtest_main)
  endforeach()
  if(NOT DEFINED NAV_SOURCE_TASK)
    gtest_discover_tests(test_reloc_solver PROPERTIES TIMEOUT 300 DISCOVERY_TIMEOUT 60)
  endif()
  add_executable(test_loc_refine_driver test/test_driver.cpp)
  set_target_properties(test_loc_refine_driver PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_compile_options(test_loc_refine_driver PRIVATE ${LOC_REFINE_OPT})
  target_include_directories(test_loc_refine_driver PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/core/test)
  target_compile_definitions(test_loc_refine_driver PRIVATE LOC_REFINE_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(test_loc_refine_driver loc_refine_driver GTest::gtest_main)
  gtest_discover_tests(test_loc_refine_driver PROPERTIES TIMEOUT 120)
  if(NOT DEFINED NAV_SOURCE_TASK)
    gtest_discover_tests(test_scan_accumulator)
    gtest_discover_tests(test_pose_util)
    gtest_discover_tests(test_reloc_fsm)
  endif()
endif()
