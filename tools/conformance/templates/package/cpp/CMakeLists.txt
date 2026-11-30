# @PACKAGE@: the C++ chassis adapter @DRIVER@ for Dora Nav (scaffolded by Dora Nav tools/conformance/new_kit.py
# --package --lang cpp). Builds outside the Dora Nav tree:
#   cmake -S . -B build -DDORA_ROOT=<dora C node API 1.1.0: lib/libdora_node_api_c.a, include/node_api.h>
#   cmake --build build -j4 && (cd build && ctest)
# The node is build/@DRIVER@_node (robots/_drivers/@DRIVER@.yaml node.path, relative to this package).
# Dependencies: the dora C node API (the version Dora Nav uses, dora 1.1.0), nlohmann-json, a C++17 compiler. Dora Nav
# itself is not needed: third_party/dora_nav/chassis_contract.hpp is a copy of Dora Nav's contracts/cpp helper header;
# -DDORA_NAV_ROOT=<a Dora Nav checkout> uses that checkout's header instead (to pick up a newer one).
cmake_minimum_required(VERSION 3.16)
project(@CMAKE_PROJECT@ CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(DORA_ROOT "" CACHE PATH "dora C node API (lib/libdora_node_api_c.a + include/node_api.h), dora 1.1.0")
set(DORA_NAV_ROOT "" CACHE PATH "optional: a Dora Nav checkout whose contracts/cpp/include is used instead of third_party/")
if(NOT EXISTS "${DORA_ROOT}/lib/libdora_node_api_c.a" OR NOT EXISTS "${DORA_ROOT}/include/node_api.h")
  message(FATAL_ERROR "dora C node API not found: give -DDORA_ROOT=<dir> with lib/libdora_node_api_c.a and "
                      "include/node_api.h (Dora Nav docs/INSTALL_*.md, dora 1.1.0)")
endif()
if(DORA_NAV_ROOT)
  set(CONTRACT_INCLUDE "${DORA_NAV_ROOT}/contracts/cpp/include")
  if(NOT EXISTS "${CONTRACT_INCLUDE}/dora_nav/chassis_contract.hpp")
    message(FATAL_ERROR "DORA_NAV_ROOT=${DORA_NAV_ROOT}: no contracts/cpp/include/dora_nav/chassis_contract.hpp")
  endif()
else()
  set(CONTRACT_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/third_party")
endif()
message(STATUS "chassis contract header: ${CONTRACT_INCLUDE}/dora_nav/chassis_contract.hpp")

find_package(nlohmann_json 3 REQUIRED)
find_package(Threads REQUIRED)

# The contract logic (no dora, no hardware): unit-tested.
add_library(@DRIVER@_core STATIC src/@DRIVER@_core.cpp)
target_include_directories(@DRIVER@_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src ${CONTRACT_INCLUDE})
target_link_libraries(@DRIVER@_core PUBLIC nlohmann_json::nlohmann_json)

# The dora node: the core + the hardware link.
add_executable(@DRIVER@_node src/@DRIVER@_node.cpp src/@DRIVER@_link.cpp)
target_include_directories(@DRIVER@_node PRIVATE ${DORA_ROOT}/include)
target_link_libraries(@DRIVER@_node @DRIVER@_core ${DORA_ROOT}/lib/libdora_node_api_c.a Threads::Threads dl rt m)

enable_testing()
add_executable(test_@DRIVER@_core tests/test_@DRIVER@_core.cpp)
target_link_libraries(test_@DRIVER@_core @DRIVER@_core)
add_test(NAME @DRIVER@_core COMMAND test_@DRIVER@_core)
add_test(NAME no_ros_in_@DRIVER@
         COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2)' ${CMAKE_CURRENT_SOURCE_DIR}/src")
