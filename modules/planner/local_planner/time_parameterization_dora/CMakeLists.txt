add_library(time_parameterization_lib STATIC src/profile.cpp src/message.cpp)
target_include_directories(time_parameterization_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(time_parameterization_lib PUBLIC nlohmann_json::nlohmann_json)

add_executable(time_parameterization_dora_node src/node.cpp)
target_include_directories(time_parameterization_dora_node PRIVATE ${DORA_INCLUDE_DIR})
target_link_libraries(time_parameterization_dora_node PRIVATE time_parameterization_lib
    ${DORA_NODE_API_LIB} Threads::Threads dl rt)
set_target_properties(time_parameterization_lib time_parameterization_dora_node PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)

find_package(GTest)
if(GTest_FOUND)
  include(GoogleTest)
  add_executable(test_time_parameterization_dora test/test_timing.cpp)
  set_target_properties(test_time_parameterization_dora PROPERTIES
      CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
  target_compile_definitions(test_time_parameterization_dora PRIVATE
      TIMING_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/example.json")
  target_link_libraries(test_time_parameterization_dora PRIVATE time_parameterization_lib GTest::gtest_main)
  gtest_discover_tests(test_time_parameterization_dora)
endif()
