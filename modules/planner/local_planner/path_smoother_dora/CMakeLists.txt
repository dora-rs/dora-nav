add_library(path_smoother_lib STATIC src/config.cpp src/geometry.cpp src/message.cpp)
target_include_directories(path_smoother_lib PUBLIC src)
target_link_libraries(path_smoother_lib PUBLIC nav_costmap nlohmann_json::nlohmann_json)

add_executable(path_smoother_dora_node src/node.cpp)
target_link_libraries(path_smoother_dora_node PRIVATE path_smoother_lib)

add_executable(path_smoothing_demo ${CMAKE_SOURCE_DIR}/apps/path_smoothing/demo.cpp)
target_link_libraries(path_smoothing_demo PRIVATE nlohmann_json::nlohmann_json)
foreach(node path_smoother_dora_node path_smoothing_demo)
    target_include_directories(${node} PRIVATE ${DORA_INCLUDE_DIR} src)
    target_link_libraries(${node} PRIVATE ${DORA_NODE_API_LIB} Threads::Threads dl rt)
endforeach()
set_target_properties(path_smoother_lib path_smoother_dora_node path_smoothing_demo
    PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF)
