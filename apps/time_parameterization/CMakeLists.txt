add_executable(time_parameterization_demo demo.cpp)
target_include_directories(time_parameterization_demo PRIVATE ${DORA_INCLUDE_DIR}
    ${CMAKE_SOURCE_DIR}/modules/planner/local_planner/time_parameterization_dora/src)
target_link_libraries(time_parameterization_demo PRIVATE sim2d_lib nlohmann_json::nlohmann_json
    ${DORA_NODE_API_LIB} Threads::Threads dl rt)
set_target_properties(time_parameterization_demo PROPERTIES
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
