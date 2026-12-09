project(livox_dora_driver)

add_definitions(-DBUILDING_DORA)

find_library(LIVOX_SDK_LIBRARY
    NAMES livox_lidar_sdk_static
    PATHS /usr/local/lib /usr/lib
    REQUIRED
)
find_path(LIVOX_SDK_INCLUDE_DIR
    NAMES livox_lidar_api.h
    PATHS /usr/local/include /usr/include
    REQUIRED
)

include_directories(
    ${LIVOX_SDK_INCLUDE_DIR}
    src
    src/include
    3rdparty
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include
    ${DORA_INCLUDE_DIR}
)

add_executable(${PROJECT_NAME}
    src/livox_dora_driver.cpp
    src/dora_node.cpp
    src/lddc_dora.cpp
    src/lds.cpp
    src/lds_lidar.cpp
    src/comm/cache_index.cpp
    src/comm/comm.cpp
    src/comm/ldq.cpp
    src/comm/lidar_imu_data_queue.cpp
    src/comm/pub_handler.cpp
    src/comm/semaphore.cpp
    src/call_back/lidar_common_callback.cpp
    src/call_back/livox_lidar_callback.cpp
    src/parse_cfg_file/parse_cfg_file.cpp
    src/parse_cfg_file/parse_livox_lidar_cfg.cpp
)

target_link_libraries(${PROJECT_NAME}
    ${LIVOX_SDK_LIBRARY}
    nlohmann_json::nlohmann_json
    Threads::Threads
    ${DORA_NODE_API_LIB}
)

# Tests (Tracer Mini T2), like rslidar's and wit's when GTest is found: the /2 receipt plumbing, frame timer, packet
# queue and poll paths with synthetic packets; no lidar, network or Dora runtime (test_poll_paths.cpp stands in for
# Dora's dora_send_output). The SDK-independent /2 source logic is tested in build-execution-v2
# (tests/runtime_v2/test_livox_source.cpp).
find_package(GTest)
if(GTest_FOUND)
  enable_testing()
  add_executable(test_livox_receipt_plumbing
      test/test_receipt_plumbing.cpp
      test/test_poll_paths.cpp
      src/lddc_dora.cpp
      src/dora_node.cpp
      src/lds.cpp
      src/comm/cache_index.cpp
      src/comm/comm.cpp
      src/comm/ldq.cpp
      src/comm/lidar_imu_data_queue.cpp
      src/comm/pub_handler.cpp
      src/comm/semaphore.cpp
  )
  target_link_libraries(test_livox_receipt_plumbing ${LIVOX_SDK_LIBRARY} nlohmann_json::nlohmann_json Threads::Threads GTest::gtest_main)
  add_test(NAME livox_receipt_plumbing COMMAND test_livox_receipt_plumbing)
endif()
