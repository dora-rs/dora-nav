project(hdl_localization_dora)

include_directories(
    include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include
    ${DORA_INCLUDE_DIR}
)

link_directories(
    ${PCL_LIBRARY_DIRS}
    ${Boost_LIBRARY_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

add_executable(hdl_localization_dora_node
    src/hdl_localization_dora_node.cpp
    src/json_serialization.cpp
    src/config_manager.cpp
    src/pose_estimator.cpp
)

target_link_libraries(hdl_localization_dora_node
    ${PCL_LIBRARIES}
    ${Boost_LIBRARIES}
    OpenMP::OpenMP_CXX
    Threads::Threads
    ${DORA_NODE_API_LIB}
)

# ndt_omp（可选）
find_library(NDT_OMP_LIBRARY
    NAMES ndt_omp
    PATHS /usr/local/lib /usr/lib
)
if(NDT_OMP_LIBRARY)
    message(STATUS "Found ndt_omp: ${NDT_OMP_LIBRARY}")
    target_link_libraries(hdl_localization_dora_node ${NDT_OMP_LIBRARY})
    find_path(NDT_OMP_INCLUDE_DIR NAMES pclomp/ndt_omp.h PATHS /usr/local/include /usr/include)
    if(NDT_OMP_INCLUDE_DIR)
        include_directories(${NDT_OMP_INCLUDE_DIR})
    endif()
else()
    message(WARNING "ndt_omp library not found. Please install it or specify the path.")
endif()

# fast_gicp（可选）
find_library(FAST_GICP_LIBRARY
    NAMES fast_gicp
    PATHS /usr/local/lib /usr/lib
)
if(FAST_GICP_LIBRARY)
    message(STATUS "Found fast_gicp: ${FAST_GICP_LIBRARY}")
    target_link_libraries(hdl_localization_dora_node ${FAST_GICP_LIBRARY})
    find_path(FAST_GICP_INCLUDE_DIR NAMES fast_gicp/gicp/fast_gicp.hpp PATHS /usr/local/include /usr/include)
    if(FAST_GICP_INCLUDE_DIR)
        include_directories(${FAST_GICP_INCLUDE_DIR})
    endif()
else()
    message(STATUS "fast_gicp library not found (optional)")
endif()

# unit tests only where GoogleTest is installed (libgtest-dev); the node builds without it
find_package(GTest)
if(GTest_FOUND)
    enable_testing()
    add_executable(test_hdl_localization_dora test/test_json_serialization.cpp src/json_serialization.cpp
        test/test_config_manager.cpp src/config_manager.cpp test/test_binary_serialization.cpp test/test_filter_trace.cpp
        test/test_localization_status.cpp)
    target_link_libraries(test_hdl_localization_dora ${PCL_LIBRARIES} GTest::gtest_main)
    include(GoogleTest)
    gtest_discover_tests(test_hdl_localization_dora)
endif()
