cmake_minimum_required(VERSION 3.10)
project(ourrosbag LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)
find_package(SQLite3 QUIET)

add_library(ourrosbag_core STATIC
    src/config.cpp
    src/stats.cpp
    src/bag_reader.cpp
    src/msg_decoder.cpp
    src/wire_serializer.cpp
    src/player.cpp
    src/recorder.cpp
)

target_include_directories(ourrosbag_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(ourrosbag_core PUBLIC Threads::Threads)
target_compile_options(ourrosbag_core PRIVATE -Wall -Wextra)

if(SQLite3_FOUND)
    target_compile_definitions(ourrosbag_core PUBLIC OURROSBAG_HAVE_SQLITE3)
    if(TARGET SQLite3::SQLite3)
        target_link_libraries(ourrosbag_core PUBLIC SQLite3::SQLite3)
    else()
        target_link_libraries(ourrosbag_core PUBLIC SQLite::SQLite3)
    endif()
    message(STATUS "ourrosbag: SQLite3 (.db3) support enabled")
else()
    message(STATUS "ourrosbag: SQLite3 not found; .db3 support disabled (ROS1 .bag and ROS2 .mcap enabled)")
endif()

add_executable(ourrosbag_cli src/cli_main.cpp)
target_link_libraries(ourrosbag_cli PRIVATE ourrosbag_core)
target_compile_options(ourrosbag_cli PRIVATE -Wall -Wextra)

# Optional Dora C API node (built automatically when third_party/dora or -DDORA_ROOT=... is present)
if(NOT DEFINED DORA_ROOT)
    set(DORA_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/dora")
endif()
set(DORA_INCLUDE_DIR "${DORA_ROOT}/include")
set(DORA_NODE_API_LIB "${DORA_ROOT}/lib/libdora_node_api_c.a")

if(EXISTS "${DORA_NODE_API_LIB}" AND EXISTS "${DORA_INCLUDE_DIR}/node_api.h")
    add_executable(ourrosbag_dora_node src/dora_node_main.cpp)
    target_include_directories(ourrosbag_dora_node PRIVATE "${DORA_INCLUDE_DIR}")
    target_link_libraries(ourrosbag_dora_node PRIVATE ourrosbag_core "${DORA_NODE_API_LIB}" Threads::Threads)
    if(UNIX AND NOT APPLE)
        target_link_libraries(ourrosbag_dora_node PRIVATE dl rt)
    endif()
    target_compile_options(ourrosbag_dora_node PRIVATE -Wall -Wextra)
    message(STATUS "ourrosbag: building ourrosbag_dora_node against ${DORA_ROOT}")
else()
    message(STATUS "ourrosbag: Dora C SDK not found at ${DORA_ROOT}; skipping ourrosbag_dora_node (CLI + tests enabled)")
endif()

enable_testing()
add_executable(ourrosbag_tests tests/test_ourrosbag.cpp)
target_link_libraries(ourrosbag_tests PRIVATE ourrosbag_core)
target_compile_options(ourrosbag_tests PRIVATE -Wall -Wextra)
add_test(NAME ourrosbag_unit_tests COMMAND ourrosbag_tests)

if(UNIX)
    add_test(NAME no_ros_ourrosbag
        COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2)' ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src")
endif()
