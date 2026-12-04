# super_lio_dora: Dora node around a vendored copy of the Super-LIO core (GPLv3, see LICENSE / PROVENANCE.md).
project(super_lio_dora)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(glog REQUIRED)
find_package(TBB REQUIRED)
find_package(OpenMP REQUIRED)

# --- the vendored core, built without ROS (same language level / flags as upstream super_lio) ---
file(GLOB SUPER_LIO_CORE_SRC CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/core/basic/src/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/core/super_lio/src/lio/*.cpp)
add_library(super_lio_core STATIC ${SUPER_LIO_CORE_SRC})
set_target_properties(super_lio_core PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON POSITION_INDEPENDENT_CODE ON)
target_compile_options(super_lio_core PRIVATE -O3 -pthread -fexceptions)
target_compile_definitions(super_lio_core PUBLIC ROOT="${CMAKE_CURRENT_SOURCE_DIR}/")
target_include_directories(super_lio_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/core/basic/include
    ${CMAKE_CURRENT_SOURCE_DIR}/core/super_lio/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../contracts/cpp/include
    ${PCL_INCLUDE_DIRS})
target_link_libraries(super_lio_core PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} glog::glog TBB::tbb OpenMP::OpenMP_CXX pthread)

# --- checks ---
enable_testing()
add_test(NAME no_ros_in_super_lio_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|pcl_conversions|livox_ros_driver2)' ${CMAKE_CURRENT_SOURCE_DIR}/core ${CMAKE_CURRENT_SOURCE_DIR}/src")
add_test(NAME super_lio_provenance COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/check_provenance.sh)
# apps/super_lio.yml runs the Livox driver (modules/drivers/livox_driver): its paths resolve only where the drivers are
# built, so a core-only build (BUILD_DRIVER=OFF, R6) does not register this check
if(BUILD_DRIVER)
  add_test(NAME super_lio_app_paths COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/check_app_paths.sh)
endif()

# --- node-side code (wire formats, data wrapper, params) and unit tests ---
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)
file(GLOB SUPER_LIO_DORA_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
list(FILTER SUPER_LIO_DORA_SRC EXCLUDE REGEX "super_lio_dora_node\\.cpp$")
add_library(super_lio_dora_lib STATIC ${SUPER_LIO_DORA_SRC})
set_target_properties(super_lio_dora_lib PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
target_link_libraries(super_lio_dora_lib PUBLIC super_lio_core nlohmann_json::nlohmann_json yaml-cpp)

# unit tests only where GoogleTest is installed (libgtest-dev); the node builds without it
find_package(GTest)
if(GTest_FOUND)
  file(GLOB SUPER_LIO_DORA_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/test_*.cpp)
  add_executable(test_super_lio_dora ${SUPER_LIO_DORA_TESTS})
  set_target_properties(test_super_lio_dora PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_super_lio_dora super_lio_dora_lib GTest::gtest_main)
  target_compile_definitions(test_super_lio_dora PRIVATE SUPER_LIO_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  include(GoogleTest)
  gtest_discover_tests(test_super_lio_dora)
else()
  message(STATUS "super_lio_dora: GoogleTest not found, unit tests skipped (apt install libgtest-dev)")
endif()

# --- the dora node ---
find_package(Threads REQUIRED)
add_executable(super_lio_dora_node src/super_lio_dora_node.cpp)
set_target_properties(super_lio_dora_node PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED ON)
target_include_directories(super_lio_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_link_libraries(super_lio_dora_node super_lio_dora_lib ${DORA_NODE_API_LIB} Threads::Threads dl rt)
