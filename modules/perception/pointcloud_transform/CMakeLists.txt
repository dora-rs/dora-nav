if(NOT TARGET Eigen3::Eigen)
    find_package(Eigen3 REQUIRED)
endif()

add_executable(pointcloud_transform_node src/pointcloud_transform_node.cpp)

target_include_directories(pointcloud_transform_node PRIVATE ${DORA_INCLUDE_DIR})

target_link_libraries(pointcloud_transform_node PRIVATE
    Eigen3::Eigen
    nlohmann_json::nlohmann_json
    ${DORA_NODE_API_LIB}
    Threads::Threads
    ${CMAKE_DL_LIBS}
)
