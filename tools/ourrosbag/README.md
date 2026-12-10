# ourrosbag (C++17)

Zero-ROS C++17 ROSbag v2 (`.bag`) and v3 (`metadata.yaml` + `.mcap` / `.db3`) reader, decoder, and real-time playback node for **DORA-NAV**.

Emits native `dora-nav` wire payloads ([`contracts/sensor_formats.md`](../../contracts/sensor_formats.md)):
- **`pointcloud`** (`cloud.XYZI/v1`, `cloud.XYZITRR/v1` FLIO v1, or `cloud.MID360/v1`)
- **`imu`** (`imu/v1`, `IMU_JSON` 1.0)
- **`odometry`**, **`gps`**, **`image`** (JSON)

## Architecture

```
tools/ourrosbag/
├── CMakeLists.txt
├── configs/default.yml
├── dataflow.yml
├── include/ourrosbag/
│   ├── bag_reader.hpp       # ROS1 .bag v2.0 & ROS2 .mcap/.db3 reader + metadata.yaml parser
│   ├── binary_reader.hpp    # Bounds-checked ROS1 & CDR little-endian binary cursor
│   ├── config.hpp           # YAML config loader
│   ├── msg_decoder.hpp      # ROS1 & ROS2 CDR decoders (PointCloud2, Imu, Image, Odometry, NavSatFix)
│   ├── player.hpp           # Thread-safe real-time playback (speed, loop, time-range, pause/resume)
│   ├── recorder.hpp         # Offline session recorder (.bin / .jsonl + session.json)
│   ├── stats.hpp            # Per-type throughput & decode latency tracker
│   ├── types.hpp            # Message structs & wire enums
│   └── wire_serializer.hpp  # XYZI / XYZITRR (FLIO) / MID360 / IMU_JSON encoders
├── src/
│   ├── cli_main.cpp         # Standalone CLI (ourrosbag_cli)
│   ├── dora_node_main.cpp   # Dora C API node (ourrosbag_dora_node, built when Dora C SDK is present)
│   └── ...
└── tests/
    └── test_ourrosbag.cpp   # Self-contained C++17 unit + binary round-trip tests
```

## Build & Test

```bash
cd tools/ourrosbag
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j
ctest --output-on-failure
```

- `ourrosbag_cli` and `ourrosbag_tests` build with **only a C++17 compiler** (no ROS, no Python runtime).
- `ourrosbag_dora_node` builds automatically when `../../third_party/dora/lib/libdora_node_api_c.a` (or `-DDORA_ROOT=<dir>`) is present.
- `.db3` SQLite3 bags are enabled automatically when `SQLite3` dev libraries are installed (`libsqlite3-dev`).

## Usage

```bash
# Discover topics in a ROS1 .bag or ROS2 directory
./build/ourrosbag_cli --bag path/to/recording.bag --discover

# Dry-run playback outputting XYZI or MID360 wire packets
./build/ourrosbag_cli --config configs/default.yml --format mid360

# Record serialized packets offline
./build/ourrosbag_cli --config configs/default.yml --record output/session

# Run inside Dora (when ourrosbag_dora_node is built)
dora run dataflow.yml
```

Interactive controls during CLI playback: `p` toggles pause/resume, `q` or `Ctrl+C` stops cleanly.
