project(goal_resume_dora)
# Plan 7 M4: goal resume. ResumeLogic is superlio_nav/goal_resume.py (Apache-2.0) ported line by line with its pytest
# cases; ResumeNodeCore is the Dora node side: every goal enters here and is forwarded, user goals are resumable.
add_library(goal_resume_lib STATIC src/resume_logic.cpp src/resume_node_core.cpp)
set_target_properties(goal_resume_lib PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(goal_resume_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
add_executable(goal_resume_dora_node src/goal_resume_node.cpp)
set_target_properties(goal_resume_dora_node PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_include_directories(goal_resume_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_compile_definitions(goal_resume_dora_node PRIVATE GOAL_RESUME_DORA_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(goal_resume_dora_node goal_resume_lib nlohmann_json::nlohmann_json ${DORA_NODE_API_LIB} Threads::Threads dl rt)

enable_testing()
add_test(NAME no_ros_in_goal_resume_dora
    COMMAND sh -c "! grep -rnE '#include *[<\"](rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2|mcl_3dl_msgs)' ${CMAKE_CURRENT_SOURCE_DIR}/src")

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_goal_resume_dora test/test_resume_logic.cpp test/test_resume_node_core.cpp)
  set_target_properties(test_goal_resume_dora PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
  target_link_libraries(test_goal_resume_dora goal_resume_lib GTest::gtest_main)
  gtest_discover_tests(test_goal_resume_dora)
endif()
