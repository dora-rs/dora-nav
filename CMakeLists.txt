cmake_minimum_required(VERSION 3.10)
project(NavigationFramework)

# ── 全局编译设置 ──────────────────────────────────────────────
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type: Debug/Release/RelWithDebInfo")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

# ── dora SDK（唯一入口，所有子模块直接使用这两个变量）────────
set(DORA_ROOT ${CMAKE_SOURCE_DIR}/third_party/dora CACHE PATH
    "dora C node API (lib/libdora_node_api_c.a + include/node_api.h); override with -DDORA_ROOT=<dir>")
set(DORA_INCLUDE_DIR ${DORA_ROOT}/include)
set(DORA_NODE_API_LIB ${DORA_ROOT}/lib/libdora_node_api_c.a)

if(NOT EXISTS ${DORA_NODE_API_LIB})
    message(FATAL_ERROR "dora SDK not found at ${DORA_ROOT}. "
        "Please ensure third_party/dora/lib/libdora_node_api_c.a exists.")
endif()
 
# 如果PCL库报错就需要指定 Qt 的路径（如果需要使用 Qt，且 Qt 安装在 Conda 环境中）
# set(QT_HOST_PATH $ENV{CONDA_PREFIX})
# ── 公共第三方依赖（子模块直接使用查找结果，无需重复 find）───
find_package(PCL 1.7 QUIET COMPONENTS common io filters kdtree registration)
if(PCL_FOUND)
    message(STATUS "PCL ${PCL_VERSION} found")
endif()

find_package(Eigen3 QUIET)
find_package(OpenMP QUIET)
find_package(Boost QUIET COMPONENTS system filesystem)
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp QUIET)
find_package(PkgConfig QUIET)
find_package(Threads REQUIRED)

# ── 子模块编译开关 ────────────────────────────────────────────
enable_testing()   # module unit tests (ctest --test-dir build)

option(BUILD_DRIVER             "Build driver node"                 ON)
option(BUILD_CHASSIS            "Build chassis node"                ON)
option(BUILD_LOCALIZATION       "Build localization node"           ON)
option(BUILD_ODOMETRY           "Build odometry (Super-LIO) node"   ON)
option(BUILD_FAST_LIO           "Build optional Rust FAST-LIO node" OFF)
option(BUILD_MAPPING            "Build mapping node"                ON)
option(BUILD_GLOBAL_PLANNER     "Build global planner node"         ON)
option(BUILD_LOCAL_PLANNER      "Build local planner node"          ON)
option(BUILD_GOAL_PUBLISHER     "Build goal publisher node"         ON)
option(BUILD_PERCEPTION         "Build perception node"             ON)
option(BUILD_VISUALIZATION      "Build Rerun visualization node"    ON)
option(BUILD_SAFETY             "Build cmd_gate / goal_resume nodes" ON)
option(BUILD_SIM2D              "Build the 2D kinematic simulator"  ON)

# ── 子模块 ────────────────────────────────────────────────────
# The chassis contract's C++ helper header (contracts/cpp: header-only, robot packages copy it) and its test.
add_subdirectory(contracts/cpp)
include_directories(${CMAKE_SOURCE_DIR}/contracts/cpp/include)

if(BUILD_DRIVER)
    add_subdirectory(modules/drivers/livox_driver)
    add_subdirectory(modules/drivers/rslidar_sdk)
    add_subdirectory(modules/drivers/wit_imu_dora)       # WitMotion HWT9073-485 IMU (Modbus RTU)
endif()

# Chassis drivers are found, not listed: every modules/chassis/<dir>/CMakeLists.txt is built (sorted by name), so a
# new C++ driver needs no change here (a Python driver such as hunter_dora has no CMakeLists.txt and no build step).
# Today: go2_twist_dora (rclcpp inside; its node is skipped without ROS), ranger_dora_node, tracer_dora_node (both
# share ugv_sdk: whichever comes first adds it). CHASSIS_EXCLUDE names directories to leave out.
set(CHASSIS_EXCLUDE "dora_mickrobot" CACHE STRING
    "modules/chassis directories not to build (;-list). dora_mickrobot: needs the serial library, never built here")
if(BUILD_CHASSIS)
    file(GLOB _chassis_cmake RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/modules/chassis
         ${CMAKE_CURRENT_SOURCE_DIR}/modules/chassis/*/CMakeLists.txt)
    list(SORT _chassis_cmake)
    foreach(_f IN LISTS _chassis_cmake)
        get_filename_component(_dir ${_f} DIRECTORY)
        if(_dir IN_LIST CHASSIS_EXCLUDE)
            message(STATUS "chassis driver ${_dir}: excluded (CHASSIS_EXCLUDE)")
        else()
            message(STATUS "chassis driver ${_dir}")
            add_subdirectory(modules/chassis/${_dir})
        endif()
    endforeach()
endif()

if(BUILD_LOCALIZATION)
    add_subdirectory(modules/localization/hdl_localization_dora)
    add_subdirectory(modules/localization/pose_fuser)
    add_subdirectory(modules/localization/loc_refine_dora)
    add_subdirectory(modules/localization/loc_trust_dora)
endif()

if(BUILD_ODOMETRY)
    add_subdirectory(modules/odometry/super_lio_dora)
endif()

if(BUILD_FAST_LIO)
    add_subdirectory(modules/odometry/fast_lio_dora)
endif()

if(BUILD_MAPPING)
    # add_subdirectory(modules/mapping/ndt_mapping_dora)
    add_subdirectory(modules/mapping/lightning_lm_mapping)
    add_subdirectory(modules/mapping/hdl_graph_slam_dora)
endif()

if(BUILD_GLOBAL_PLANNER OR BUILD_LOCAL_PLANNER OR BUILD_SIM2D)   # shared by the planner, controller and 2D sim
    add_subdirectory(modules/planner/nav_costmap)
endif()

if(BUILD_GLOBAL_PLANNER)
    add_subdirectory(modules/planner/global_planner/astar_planner_dora)
    add_subdirectory(modules/planner/global_planner/hybrid_astar_dora)
endif()

if(BUILD_LOCAL_PLANNER)
    add_subdirectory(modules/planner/local_planner/pure_pursuit_dora)
    add_subdirectory(modules/planner/local_planner/path_smoother_dora)
    add_subdirectory(modules/planner/local_planner/time_parameterization_dora)
    # add_subdirectory(modules/planner/local_planner/dwa_planner_dora)
endif()

if(BUILD_GOAL_PUBLISHER)
    add_subdirectory(modules/interface/goal_publisher)
endif()

if(BUILD_SIM2D)
    add_subdirectory(modules/simulation/sim2d_dora)
    if(BUILD_LOCAL_PLANNER)
        add_subdirectory(apps/time_parameterization)
        if(BUILD_GLOBAL_PLANNER)
            add_subdirectory(tests/nav_pipeline)
        endif()
    endif()
endif()

if(BUILD_SAFETY)   # after localization: the gate's pair tests link loc_trust_lib when it is built
    add_subdirectory(modules/safety/cmd_gate_dora)
    add_subdirectory(modules/interface/goal_resume_dora)
endif()

if(BUILD_VISUALIZATION)
    add_subdirectory(modules/visualization/rerun_visualizer)
    add_subdirectory(modules/visualization/rerun_mapping)
    add_subdirectory(modules/visualization/rerun_lidar)
endif()

# ── 编译摘要 ──────────────────────────────────────────────────
message(STATUS "")
message(STATUS "========== NavigationFramework Build Configuration ==========")
message(STATUS "Build type      : ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ standard    : ${CMAKE_CXX_STANDARD}")
message(STATUS "dora SDK        : ${DORA_ROOT}")
message(STATUS "---")
message(STATUS "driver          : ${BUILD_DRIVER}")
message(STATUS "chassis         : ${BUILD_CHASSIS}")
message(STATUS "localization    : ${BUILD_LOCALIZATION}")
message(STATUS "fast_lio        : ${BUILD_FAST_LIO}")
message(STATUS "mapping         : ${BUILD_MAPPING}")
message(STATUS "global_planner  : ${BUILD_GLOBAL_PLANNER}")
message(STATUS "local_planner   : ${BUILD_LOCAL_PLANNER}")
message(STATUS "goal_publisher  : ${BUILD_GOAL_PUBLISHER}")
message(STATUS "perception      : ${BUILD_PERCEPTION}")
message(STATUS "visualization   : ${BUILD_VISUALIZATION}")
message(STATUS "safety          : ${BUILD_SAFETY}")
message(STATUS "sim2d           : ${BUILD_SIM2D}")
message(STATUS "=============================================================")
message(STATUS "")

option(BUILD_SDK_CONTRACT_PROBES "Build test-only SDK execution core-chain probe" OFF)
if(BUILD_SDK_CONTRACT_PROBES)
    if(NOT BUILD_SAFETY OR NOT BUILD_GLOBAL_PLANNER OR NOT BUILD_LOCAL_PLANNER)
        message(FATAL_ERROR "SDK probes require safety, global planner and local planner")
    endif()
    add_subdirectory(tools/sdk)
endif()
