project(go2_twist_dora)
# Unitree Go2 chassis node (docs/CHASSIS_CONTRACT.md). Go2Core holds the contract logic and talks to the robot only
# through SportLink (the tests fake it); RosSportLink is rclcpp (ROS Humble, rmw_cyclonedds_cpp) in the node process.
# go2_core_lib and its tests need no ROS. The node is built only when rclcpp and the Unitree message packages
# (unitree_api, unitree_go) are found; otherwise it is skipped with a message and the rest of the tree still builds.
add_library(go2_core_lib STATIC src/go2_core.cpp)
set_target_properties(go2_core_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(go2_core_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)

# Where ROS and the Unitree messages are. The build shell has no ROS environment (~/dora-lab/env.sh removes it), so
# this module names them itself; the ENV changes below are undone at the end of this file.
set(GO2_ROS_PREFIX /opt/ros/humble CACHE PATH "ROS 2 Humble prefix (rclcpp, rmw_cyclonedds_cpp)")
set(GO2_WS_INSTALL /home/demo/Public/go2_project/go2_ws/install CACHE PATH
    "colcon install dir with unitree_api and unitree_go (the Go2's message packages)")
set(_go2_saved_pythonpath "$ENV{PYTHONPATH}")
set(_go2_saved_ament "$ENV{AMENT_PREFIX_PATH}")
list(APPEND CMAKE_PREFIX_PATH ${GO2_ROS_PREFIX} ${GO2_WS_INSTALL}/unitree_api ${GO2_WS_INSTALL}/unitree_go)
set(Python3_EXECUTABLE /usr/bin/python3)   # ament's CMake runs Python: the system 3.10 that has ament_package
set(PYTHON_EXECUTABLE /usr/bin/python3)
set(ENV{PYTHONPATH} "${GO2_ROS_PREFIX}/lib/python3.10/site-packages:${GO2_ROS_PREFIX}/local/lib/python3.10/dist-packages")
set(ENV{AMENT_PREFIX_PATH} "${GO2_ROS_PREFIX}:${GO2_WS_INSTALL}/unitree_api:${GO2_WS_INSTALL}/unitree_go")
find_package(rclcpp QUIET)
find_package(unitree_api QUIET)
find_package(unitree_go QUIET)
set(_go2_api_ts ${GO2_WS_INSTALL}/unitree_api/lib/libunitree_api__rosidl_typesupport_introspection_cpp.so)
set(_go2_go_ts ${GO2_WS_INSTALL}/unitree_go/lib/libunitree_go__rosidl_typesupport_introspection_cpp.so)
if(rclcpp_FOUND AND unitree_api_FOUND AND unitree_go_FOUND AND EXISTS ${_go2_api_ts} AND EXISTS ${_go2_go_ts})
  add_executable(go2_twist_dora_node src/go2_twist_dora_node.cpp src/ros_sport_link.cpp)
  set_target_properties(go2_twist_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_include_directories(go2_twist_dora_node PRIVATE ${DORA_INCLUDE_DIR})
  # a relative cyclonedds_config (the conformance double's test XML) is taken from this repository
  target_compile_definitions(go2_twist_dora_node PRIVATE GO2_TWIST_REPO_DIR="${CMAKE_SOURCE_DIR}")
  target_link_libraries(go2_twist_dora_node go2_core_lib rclcpp::rclcpp
      ${unitree_api_TARGETS} ${unitree_go_TARGETS} nlohmann_json::nlohmann_json ${DORA_NODE_API_LIB}
      Threads::Threads dl rt)
  # rmw_cyclonedds_cpp dlopens the message type support by library name; a node started by dora has no ROS
  # LD_LIBRARY_PATH, so link both libraries in (their RUNPATH comes along) and the dlopen finds them loaded.
  target_link_libraries(go2_twist_dora_node -Wl,--no-as-needed ${_go2_api_ts} ${_go2_go_ts} -Wl,--as-needed)
  message(STATUS "go2_twist_dora: node with rclcpp ${rclcpp_VERSION} (${GO2_ROS_PREFIX}) and ${GO2_WS_INSTALL}")
else()
  message(STATUS "go2_twist_dora: rclcpp / unitree_api / unitree_go not found under ${GO2_ROS_PREFIX} and "
                 "${GO2_WS_INSTALL}: go2_twist_dora_node skipped (set GO2_ROS_PREFIX / GO2_WS_INSTALL)")
endif()
set(ENV{PYTHONPATH} "${_go2_saved_pythonpath}")
set(ENV{AMENT_PREFIX_PATH} "${_go2_saved_ament}")

enable_testing()
add_test(NAME no_ros_in_go2_core
    COMMAND sh -c "! grep -nE '#include *[<\"](rclcpp|unitree_|ros/)' ${CMAKE_CURRENT_SOURCE_DIR}/src/go2_core.h ${CMAKE_CURRENT_SOURCE_DIR}/src/go2_core.cpp ${CMAKE_CURRENT_SOURCE_DIR}/src/sport_link.h")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_go2_twist_dora test/test_go2_core.cpp)
  set_target_properties(test_go2_twist_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_go2_twist_dora go2_core_lib nlohmann_json::nlohmann_json GTest::gtest_main)
  gtest_discover_tests(test_go2_twist_dora)
endif()
