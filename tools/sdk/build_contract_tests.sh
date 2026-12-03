#!/usr/bin/env bash
set -euo pipefail
SDK_NAV_ROOT=$(cd "$(dirname "$0")/../.." && pwd)
: "${DORA_ROOT:?Set DORA_ROOT to the verified matching C SDK prefix}"
SDK_NAV_BUILD="$SDK_NAV_ROOT/build-sdk-contract"
[[ -f "$DORA_ROOT/include/node_api.h" && -f "$DORA_ROOT/lib/libdora_node_api_c.a" ]] || { echo 'Dora C SDK headers/library missing' >&2; exit 1; }
SDK_NAV_MACHINE=$(uname -m)
case "$SDK_NAV_MACHINE" in aarch64) SDK_NAV_EXPECTED='AArch64';; x86_64) SDK_NAV_EXPECTED='Advanced Micro Devices X86-64';; *) echo 'Validate this host architecture before building' >&2; exit 1;; esac
SDK_NAV_ARCHES=$(readelf -h "$DORA_ROOT/lib/libdora_node_api_c.a" 2>/dev/null | sed -n 's/^ *Machine: *//p' | sort -u)
[[ "$SDK_NAV_ARCHES" == "$SDK_NAV_EXPECTED" ]] || { echo 'Dora C SDK architecture mismatch' >&2; exit 1; }
mkdir -p "$SDK_NAV_BUILD/preflight-source"
cat > "$SDK_NAV_BUILD/preflight-source/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 3.10)
project(SdkNavDependencies CXX)
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)
find_package(nlohmann_json REQUIRED)
EOF
cmake -S "$SDK_NAV_BUILD/preflight-source" -B "$SDK_NAV_BUILD/preflight"
cmake -S "$SDK_NAV_ROOT" -B "$SDK_NAV_BUILD" -DDORA_ROOT="$DORA_ROOT" \
 -DBUILD_DRIVER=OFF -DBUILD_CHASSIS=OFF -DBUILD_LOCALIZATION=OFF -DBUILD_ODOMETRY=OFF \
 -DBUILD_MAPPING=OFF -DBUILD_GOAL_PUBLISHER=OFF -DBUILD_PERCEPTION=OFF -DBUILD_VISUALIZATION=OFF \
 -DBUILD_SDK_CONTRACT_PROBES=ON -DBUILD_SIM2D=OFF -DBUILD_GLOBAL_PLANNER=ON -DBUILD_LOCAL_PLANNER=ON -DBUILD_SAFETY=ON
cmake --build "$SDK_NAV_BUILD" -j "${SDK_NAV_JOBS:-4}" --target \
 execution_chain_probe test_astar_planner_dora test_hybrid_astar_dora test_pure_pursuit_dora test_cmd_gate_dora test_goal_resume_dora \
 astar_planner_dora_node hybrid_astar_dora_node pure_pursuit_dora_node cmd_gate_dora_node goal_resume_dora_node
for SDK_NAV_TEST in \
 modules/planner/global_planner/astar_planner_dora/test_astar_planner_dora \
 modules/planner/global_planner/hybrid_astar_dora/test_hybrid_astar_dora \
 modules/planner/local_planner/pure_pursuit_dora/test_pure_pursuit_dora \
 modules/safety/cmd_gate_dora/test_cmd_gate_dora \
 modules/interface/goal_resume_dora/test_goal_resume_dora; do
 "$SDK_NAV_BUILD/$SDK_NAV_TEST"
done
