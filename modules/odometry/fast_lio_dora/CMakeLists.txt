cmake_minimum_required(VERSION 3.16)

# Also usable standalone for mapping-only installations without PCL/HDL.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(fast_lio_dora LANGUAGES NONE)
    enable_testing()
    get_filename_component(_nav_root "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
    set(DORA_ROOT "${_nav_root}/third_party/dora" CACHE PATH "Dora C node API 1.1.0 directory")
endif()

get_filename_component(DORA_ROOT "${DORA_ROOT}" ABSOLUTE)
if(NOT EXISTS "${DORA_ROOT}/include/node_api.h" OR
   NOT EXISTS "${DORA_ROOT}/lib/libdora_node_api_c.a")
    message(FATAL_ERROR "Dora C node API 1.1.0 is required: set DORA_ROOT to a directory containing include/node_api.h and lib/libdora_node_api_c.a")
endif()

find_program(CARGO_EXECUTABLE cargo)
if(NOT CARGO_EXECUTABLE OR NOT EXISTS "${CARGO_EXECUTABLE}")
    message(FATAL_ERROR "FAST-LIO requires Cargo and Rust >= 1.87; existing nodes do not require BUILD_FAST_LIO")
endif()
if(CMAKE_CROSSCOMPILING)
    message(FATAL_ERROR "FAST-LIO currently builds natively; run this build on the target Linux host")
endif()

set(_manifest "${CMAKE_CURRENT_SOURCE_DIR}/Cargo.toml")
set(_cargo_target "${CMAKE_CURRENT_BINARY_DIR}/cargo")
set(_node "${CMAKE_CURRENT_BINARY_DIR}/fast_lio_dora_node")
if(APPLE)
    set(_api "${CMAKE_CURRENT_BINARY_DIR}/libfast_lio_dora_api.dylib")
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set(_api "${CMAKE_CURRENT_BINARY_DIR}/libfast_lio_dora_api.so")
else()
    message(FATAL_ERROR "FAST-LIO's Dora API facade currently supports Linux and macOS")
endif()
file(GLOB_RECURSE _rust_sources CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.rs"
    "${CMAKE_CURRENT_SOURCE_DIR}/core/fast-lio/src/*.rs")

# Cargo owns incremental compilation. Running this target also repairs a
# deleted API sidecar with Make, which does not re-run a missing BYPRODUCT.
add_custom_target(fast_lio_dora ALL
    BYPRODUCTS "${_node}" "${_api}"
    COMMAND "${CMAKE_COMMAND}" -E env "DORA_ROOT=${DORA_ROOT}" "CARGO_TARGET_DIR=${_cargo_target}"
        "FAST_LIO_RUNTIME_LIB_DIR=${CMAKE_CURRENT_BINARY_DIR}"
        "${CARGO_EXECUTABLE}" build --manifest-path "${_manifest}" --locked --release --features dora-node
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
        "${_cargo_target}/release/fast_lio_dora_node" "${_node}"
    DEPENDS ${_rust_sources} "${_manifest}" "${CMAKE_CURRENT_SOURCE_DIR}/Cargo.lock"
        "${CMAKE_CURRENT_SOURCE_DIR}/build.rs"
        "${DORA_ROOT}/include/node_api.h" "${DORA_ROOT}/lib/libdora_node_api_c.a"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Building optional FAST-LIO Dora node (Rust)"
    VERBATIM)

add_test(NAME fast_lio_rust_tests
    COMMAND "${CMAKE_COMMAND}" -E env "CARGO_TARGET_DIR=${_cargo_target}"
        "${CARGO_EXECUTABLE}" test --manifest-path "${_manifest}" --locked --workspace)
