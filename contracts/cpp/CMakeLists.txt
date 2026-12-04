# contracts/cpp: the chassis contract's C++ helper header (header-only, include/dora_nav/chassis_contract.hpp). Robot
# packages copy it (tools/conformance/new_kit.py --package --lang cpp) or point -DDORA_NAV_ROOT here; this only tests it.
find_package(nlohmann_json REQUIRED)
add_library(dora_nav_chassis_contract INTERFACE)
target_include_directories(dora_nav_chassis_contract INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(dora_nav_chassis_contract INTERFACE nlohmann_json::nlohmann_json)
add_library(dora_nav_source INTERFACE)
target_include_directories(dora_nav_source INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(dora_nav_source INTERFACE nlohmann_json::nlohmann_json)
target_compile_features(dora_nav_source INTERFACE cxx_std_17)

enable_testing()
add_executable(test_chassis_contract_hpp test/test_chassis_contract_hpp.cpp)
set_target_properties(test_chassis_contract_hpp PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_link_libraries(test_chassis_contract_hpp dora_nav_chassis_contract)
add_test(NAME chassis_contract_hpp COMMAND test_chassis_contract_hpp)
