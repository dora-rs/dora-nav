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
    ${PCL_INCLUDE_DIRS})
target_link_libraries(super_lio_core PUBLIC Eigen3::Eigen ${PCL_LIBRARIES} glog::glog TBB::tbb OpenMP::OpenMP_CXX pthread)

# --- checks ---
enable_testing()
add_test(NAME no_ros_in_super_lio_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|pcl_conversions|livox_ros_driver2)' ${CMAKE_CURRENT_SOURCE_DIR}/core ${CMAKE_CURRENT_SOURCE_DIR}/src")
add_test(NAME super_lio_provenance COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/check_provenance.sh)
