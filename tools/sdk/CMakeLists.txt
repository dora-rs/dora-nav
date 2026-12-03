# Explicit SDK contract test targets; never part of a normal robot deployment.
add_executable(execution_chain_probe execution_chain_probe.cpp)
target_link_libraries(execution_chain_probe cmd_gate_lib astar_planner_lib pure_pursuit_lib nlohmann_json::nlohmann_json)
set_target_properties(execution_chain_probe PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
