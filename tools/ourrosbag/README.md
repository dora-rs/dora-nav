# `ourrosbag` (C++17)

A zero-ROS, streaming **C++17** ROSbag v2 (`.bag`) and v3 (`metadata.yaml` + `.mcap` / `.db3`) reader, binary decoder, offline recorder, and native **Dora** playback node for **DORA-NAV**.

`ourrosbag` lets you replay real ROS 1 and ROS 2 robotics datasets directly into DORA-NAV pipelines (`super_lio_dora`, `hdl_localization_dora`, `cloud_to_scan`, `rerun_lidar`) **without installing ROS (`rclcpp`, `rospy`, or `/opt/ros`)** and **without Python runtime overhead**.

---

## Table of Contents

1. [Key Capabilities](#key-capabilities)
2. [Supported Input Formats & Compression](#supported-input-formats--compression)
3. [Supported ROS Messages & Output Wire Contracts](#supported-ros-messages--output-wire-contracts)
4. [Building from Source](#building-from-source)
5. [CLI Usage Guide (`ourrosbag_cli`)](#cli-usage-guide-ourrosbag_cli)
6. [Dora Node & Dataflow Usage (`ourrosbag_dora_node`)](#dora-node--dataflow-usage-ourrosbag_dora_node)
7. [YAML Configuration Reference](#yaml-configuration-reference)
8. [Environment Variables](#environment-variables)
9. [Offline Recording Format & Session Inspection](#offline-recording-format--session-inspection)
10. [Architecture in Depth](#architecture-in-depth)
11. [Testing & Verification](#testing--verification)
12. [Troubleshooting](#troubleshooting)

---

## Key Capabilities

| Feature | Implementation |
|---|---|
| **Zero-ROS binary parsing** | Custom C++17 parsers for ROS 1 `.bag` v2.0, ROS 2 `.mcap` v0, and optional `.db3` (SQLite3). No `/opt/ros`, `rosbags`, or Python runtime required. |
| **Streaming `O(1 chunk)` memory I/O** | Reads records sequentially via 64-bit `std::ifstream` (`uint64_t` / `std::streamoff`), keeping peak RAM proportional to a single chunk even on bags `> 2 GB`. |
| **`O(1)` topic discovery (`--discover`)** | Jumps directly to `BAG_HEADER.index_pos` (ROS 1) or MCAP `Footer` at `EOF - 37` (`summary_start`) without reading message payloads. |
| **Zero-copy PointCloud fast path** | Direct `FLOAT32` little-endian `std::memcpy` serialization from `PointCloud2::data` straight into `XYZI`, `XYZITRR`, or `MID360` wire buffers without allocating an intermediate `CloudPoint` vector. |
| **Contract-native outputs** | Emits exact binary/JSON formats defined in [`contracts/sensor_formats.md`](../../contracts/sensor_formats.md) and [`docs/SENSOR_CONTRACT.md`](../../docs/SENSOR_CONTRACT.md) (`XYZI`, `XYZITRR`/`FLIO`, `MID360`, `IMU_JSON`, `scan.sensor/v1`). |
| **Monotonic timestamp shifting** | `timestamp_mode: shifted` (default) preserves exact inter-message `dt` while advancing monotonically across `loop: true` restarts and pause/resume cycles. |
| **Optional compression codecs** | Auto-detects `BZip2`, `Zstd`, `LZ4 Frame`, and `SQLite3` at CMake configure time while remaining pure-STL buildable when absent. |

---

## Supported Input Formats & Compression

| Bag Format | Version | Auto-Detection Rule | Uncompressed | Optional Codecs |
|---|---|---|---|---|
| **ROS 1 `.bag`** | v2.0 (`#ROSBAG V2.0\n`) | Regular file with `.bag` extension | Native (zero deps) | `bz2` (`BZip2`), `lz4` (`LZ4 Frame`) |
| **ROS 2 MCAP** | v0 (`\x89MCAP0\r\n`) | Directory containing `metadata.yaml` + `.mcap` | Native (zero deps) | `zstd` (`Zstd`), `lz4` (`LZ4 Frame`) |
| **ROS 2 SQLite3** | `.db3` | Directory containing `metadata.yaml` + `.db3` | `SQLite3` (`libsqlite3-dev`) | — |

> **Note:** Both ROS 1 `.bag` (`"lz4"`) and ROS 2 `.mcap` (`"lz4"`) use **LZ4 Frame** (`<lz4frame.h>` / `LZ4F_decompress`), not raw block LZ4.

---

## Supported ROS Messages & Output Wire Contracts

Topic types are normalized across ROS 1 (`pkg/Type`) and ROS 2 (`pkg/msg/Type`) before dispatching:

| ROS Message Type | Dora Output Port | Wire Format / Spec | Notes |
|---|---|---|---|
| `sensor_msgs/PointCloud2` | `pointcloud` | `XYZI`, `XYZITRR` (`FLIO` v1), or `MID360` | Configurable via `output.pointcloud_format` / `POINT_CLOUD_FORMAT` / `--format` |
| `sensor_msgs/Imu` | `imu` | `IMU_JSON` 1.0 (`imu/v1`) | Accel scaled by `imu_accel_unit` (`g` converts `m/s^2 -> g` by `1/9.80665`) |
| `sensor_msgs/LaserScan` | `scan` | `scan.sensor/v1` binary | 40-byte header + `N * f32` ranges |
| `nav_msgs/Odometry` | `odometry` | JSON | `header` + `pose.{position,orientation}` + `twist.{linear,angular}` |
| `sensor_msgs/NavSatFix` | `gps` | JSON | `header` + `status` + `service` + `latitude`, `longitude`, `altitude` |
| `sensor_msgs/Image` | `image` | JSON metadata | `header` + `width`, `height`, `encoding`, `step`, `data_size` |
| _Any other type_ | `unknown` | JSON summary (CLI/recorder only) | Filtered out before `dora_send_output()` and does **not** advance `seq_` |

### Exact Binary Wire Layouts

All multi-byte integers and floats are **little-endian**.

#### 1. `XYZI` (`cloud.XYZI/v1`) — `12 + 16 * N` bytes
| Offset | Type | Field |
|---|---|---|
| `0` | `f64` | Frame timestamp (seconds) |
| `8` | `u32` | Point count `N` |
| `12 + 16*i` | `4 x f32` | `x`, `y`, `z`, `intensity` |

#### 2. `XYZITRR` (`cloud.XYZITRR/v1`, `FLIO` v1) — `40 + 24 * N` bytes
| Offset | Type | Value / Field |
|---|---|---|
| `0..3` | `char[4]` | `"FLIO"` |
| `4..7` | `4 x u8` | `1, 0, 1, 0x03` |
| `8..9` | `u16` | Header length (`40`) |
| `10..11` | `u16` | Point stride (`24`) |
| `12..15` | `u32` | Emitted sequence `seq` |
| `16..23` | `f64` | Frame timestamp (seconds) |
| `24..27` | `u32` | Point count `N` |
| `28..31` | `u32` | Payload byte length (`24 * N`) |
| `32..39` | `u8[8]` | `3, 0, 0, 0, 0, 0, 0, 0` |
| `40 + 24*i` | `5 x f32, u16, u16` | `x, y, z, intensity, relative_time_s, ring, reserved(0)` |

#### 3. `MID360` (`cloud.MID360/v1`) — `20 + 24 * N` bytes
| Offset | Type | Field |
|---|---|---|
| `0..3` | `u32` | Emitted sequence `seq` |
| `4..7` | `u8[4]` | Padding (`0`) |
| `8..15` | `f64` | Frame timestamp (seconds) |
| `16` | `u8` | `lidar_id` |
| `17..19` | `u8[3]` | Padding (`0`) |
| `20 + 24*i` | `4 x f32, u32, u8, u8, u8[2]` | `x, y, z, intensity, offset_ns, tag, line, pad(0)` |

#### 4. `scan.sensor/v1` (`LaserScan`) — `40 + 4 * N` bytes
| Offset | Type | Field |
|---|---|---|
| `0..7` | `f64` | `stamp` (seconds) |
| `8..15` | `f64` | `scan_time` (seconds) |
| `16..19` | `f32` | `angle_min` (rad) |
| `20..23` | `f32` | `angle_increment` (rad) |
| `24..27` | `f32` | `time_increment` (seconds) |
| `28..31` | `f32` | `range_min` (m) |
| `32..35` | `f32` | `range_max` (m) |
| `36..39` | `u32` | Ray count `N` |
| `40 + 4*i` | `f32` | `ranges[i]` (m) |

#### 5. `IMU_JSON` 1.0 (`imu/v1`)
```json
{
  "header": {"timestamp": 1700000000.123456, "seq": 42, "frame_id": "imu_link"},
  "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 1.0},
  "angular_velocity": {"x": 0.01, "y": -0.02, "z": 0.0},
  "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
}
```

---

## Building from Source

`tools/ourrosbag` is a standalone CMake project (built separately from the root `CMakeLists.txt`, matching `tools/map_trans` and `tools/pgm_editor`).

### Dependencies

- **Required:** CMake `>= 3.10`, a **C++17** compiler (`g++`, `clang++`, or MinGW-w64), and POSIX/Windows threads.
- **Optional (auto-detected at configure time):**
  - **SQLite3** (`.db3` bags): `libsqlite3-dev`
  - **BZip2** (`.bag` `bz2` chunks): `libbz2-dev`
  - **Zstd** (`.mcap` `zstd` chunks): `libzstd-dev`
  - **LZ4 Frame** (`.bag`/`.mcap` `lz4` chunks): `liblz4-dev`
  - **Dora C SDK** (`ourrosbag_dora_node` target): `../../third_party/dora/lib/libdora_node_api_c.a` and `../../third_party/dora/include/node_api.h` (or pass `-DDORA_ROOT=/path/to/dora`)

#### Ubuntu / Jetson Orin / Xavier (with optional codecs)
```bash
sudo apt-get update
sudo apt-get install -y cmake g++ libsqlite3-dev libbz2-dev libzstd-dev liblz4-dev

cd tools/ourrosbag
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j"$(nproc)"
ctest --output-on-failure
```

#### Custom Dora SDK Prefix
```bash
cmake -S tools/ourrosbag -B tools/ourrosbag/build \
  -DCMAKE_BUILD_TYPE=Release \
  -DDORA_ROOT=/path/to/dora-c-sdk
cmake --build tools/ourrosbag/build -j
```

#### Windows (MinGW-w64)
`CMakeLists.txt` automatically appends the compiler toolchain prefix (e.g., `C:/msys64/mingw64`) to `CMAKE_PREFIX_PATH` so MSYS2 `SQLite3`, `BZip2`, `Zstd`, and `LZ4` headers/libraries are discovered automatically:
```powershell
cmake -S tools/ourrosbag -B tools/ourrosbag/build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build tools/ourrosbag/build -j
ctest --test-dir tools/ourrosbag/build --output-on-failure
```

### Build Targets Produced

| Target | Always Built? | Purpose |
|---|---|---|
| `ourrosbag_core` | Yes | Static C++17 library (readers, decoders, serializers, player, recorder, stats) |
| `ourrosbag_cli` | Yes | Standalone CLI (`--discover`, dry-run playback, `--record`, benchmarking) |
| `ourrosbag_tests` | Yes | Unit & binary round-trip tests (ROS 1 `.bag`, MCAP, CDR, codecs, player, recorder) |
| `ourrosbag_dora_mock_tests` | Yes | Dora lifecycle & control-event tests compiled against [`tests/mock_dora/node_api.h`](tests/mock_dora/node_api.h) |
| `ourrosbag_dora_node` | When `DORA_ROOT` exists | Production Dora C API node binary |

---

## CLI Usage Guide (`ourrosbag_cli`)

```text
Usage: ourrosbag_cli [options]
  --config <path>              YAML config file (default: configs/default.yml or $OURROSBAG_CONFIG)
  --bag <path>                 Override bag_path from config
  --format <fmt>               PointCloud wire format: xyzi | xyzitrr | mid360
  --timestamp-mode <mode>      Timestamp mode: shifted | bag | realtime (default: shifted)
  --no-sleep                   Play as fast as possible without wall-clock pacing
  --discover                   List topics and message types in the bag and exit
  --record [dir]               Save serialized wire packets to output directory
  --quiet                      Suppress per-message stdout printing
  --help                       Show this help
```

### Common Workflows

1. **Discover topics instantaneously (`O(1)` index/summary scan):**
   ```bash
   ./build/ourrosbag_cli --bag /data/warehouse.bag --discover
   # Works identically for ROS 2 directories containing metadata.yaml:
   ./build/ourrosbag_cli --bag /data/ros2_mcap_session --discover
   ```

2. **Real-time paced dry-run playback (interactive):**
   ```bash
   ./build/ourrosbag_cli --config configs/default.yml
   ```
   While paced playback is running (without `--no-sleep`):
   - Press **`p`** to toggle pause/resume (wall-clock pause offset is compensated so resumed playback does not burst-fire).
   - Press **`q`** or **`Ctrl+C`** (`SIGINT`) to stop cleanly and print the `StatsTracker` summary.

3. **Maximum-speed offline benchmark (`--no-sleep --quiet`):**
   ```bash
   ./build/ourrosbag_cli --bag /data/warehouse.bag --format mid360 --no-sleep --quiet
   ```
   Prints throughput (`msg/sec`), elapsed time, total MB processed, and per-type average decode latency (`us`).

4. **Record serialized wire packets offline:**
   ```bash
   ./build/ourrosbag_cli --config configs/default.yml --no-sleep --record output/my_session
   ```
   If `--record` is passed without a directory argument, it defaults to `output/session`.

---

## Dora Node & Dataflow Usage (`ourrosbag_dora_node`)

`ourrosbag_dora_node` reads `argv[1]` (default `configs/default.yml`, or `OURROSBAG_CONFIG`) and emits sensor payloads directly onto Dora outputs.

### 1. Standalone Dataflow (`dataflow.yml`)
See [`dataflow.yml`](dataflow.yml):
```yaml
nodes:
  - id: rosbag_player
    path: build/ourrosbag_dora_node
    args: configs/default.yml
    outputs:
      - pointcloud
      - imu
      - scan
      - odometry
      - gps
      - image
```

### 2. Replaying into Rerun LiDAR Viewer
See [`examples/lidar_viz.yml`](examples/lidar_viz.yml):
```bash
# After building both DORA-NAV (root build/) and tools/ourrosbag/build:
OURROSBAG_BAG_PATH=/path/to/recording.bag dora run tools/ourrosbag/examples/lidar_viz.yml
```

### 3. Replaying into Super-LIO + HDL Localization
See [`examples/localization_replay.yml`](examples/localization_replay.yml):
```bash
OURROSBAG_BAG_PATH=/path/to/ros2_bag_dir dora run tools/ourrosbag/examples/localization_replay.yml
```
> **Why `OURROSBAG_TIMESTAMP_MODE=shifted` matters here:** `super_lio_dora` treats backward IMU timestamp jumps (such as when a bag loops back to its start timestamp) as a clock fault and exits with code `3`. `shifted` (the default) advances timestamps monotonically across `loop: true` restarts while keeping exact inter-sample `dt`.

### 4. Runtime Pause / Resume / Stop via Dora `control` Input
By default (`loop: false` and `OURROSBAG_CONTROL` unset), `ourrosbag_dora_node` runs on the main thread and exits cleanly at EOF so downstream Dora nodes receive `InputClosed`.

To control playback dynamically from another Dora node, set `OURROSBAG_CONTROL=1` (or `loop: true`) and wire a `control` input sending UTF-8 command strings:
- `"pause"` — pauses playback without burst-firing on resume
- `"resume"` — resumes playback
- `"toggle"` — toggles pause/resume
- `"stop"` — stops playback and exits cleanly

---

## YAML Configuration Reference

Default config: [`configs/default.yml`](configs/default.yml)

```yaml
bag_path: "data/sample.bag"
topics:
  - /livox/lidar
  - /livox/imu
  - /odom
playback:
  speed: 1.0
  loop: false
  start_time: 0.0
  end_time: null
  timestamp_mode: shifted
output:
  pointcloud_format: xyzi
  imu_accel_unit: g
  lidar_id: 0
  prefix: rosbag
```

| Key | Type | Default | Description |
|---|---|---|---|
| `bag_path` | string | `""` | Path to a ROS 1 `.bag` file or a ROS 2 bag directory containing `metadata.yaml` |
| `topics` | list | `[]` | Topic allowlist (`[]` = stream all topics in the bag) |
| `playback.speed` | float | `1.0` | Playback speed multiplier (`2.0` = 2x faster than real time) |
| `playback.loop` | bool | `false` | Restart from the beginning when EOF is reached |
| `playback.start_time` | float | `0.0` | Skip bag messages with `bag_timestamp_ns * 1e-9 < start_time` (seconds) |
| `playback.end_time` | float / null | `null` | Stop playback once `bag_timestamp_ns * 1e-9 > end_time` (`null` = play to EOF) |
| `playback.timestamp_mode` | string | `"shifted"` | `"shifted"` (monotonic across loops, preserves `dt`), `"bag"` (raw header/bag stamp), or `"realtime"` (host wall clock at emit) |
| `output.pointcloud_format` | string | `"xyzi"` | `"xyzi"`, `"xyzitrr"` (`flio`), or `"mid360"` (alias `output.format` also accepted) |
| `output.imu_accel_unit` | string | `"g"` | `"g"` converts ROS `m/s^2` by `1 / 9.80665` (for `super_lio_dora`/`hdl_localization_dora`); `"mps2"` keeps `1.0` |
| `output.imu_accel_scale` | float | `1/9.80665` | Explicit numeric multiplier override for `linear_acceleration` |
| `output.lidar_id` | uint8 | `0` | `lidar_id` byte embedded in `MID360` 20-byte headers |
| `output.prefix` | string | `"rosbag"` | Reserved config metadata field |

---

## Environment Variables

Used primarily by `ourrosbag_dora_node` (and `OURROSBAG_CONFIG` by `ourrosbag_cli`) to override YAML settings per dataflow without editing config files:

| Variable | Consumed By | Overrides |
|---|---|---|
| `OURROSBAG_CONFIG` | `cli` & `dora_node` | Config YAML path when `--config` / `argv[1]` is not passed |
| `OURROSBAG_BAG_PATH` | `dora_node` | `bag_path` |
| `POINT_CLOUD_FORMAT` | `dora_node` | `output.pointcloud_format` (`XYZI`, `XYZITRR`, `MID360`) |
| `OURROSBAG_TIMESTAMP_MODE` | `dora_node` | `playback.timestamp_mode` (`shifted`, `bag`, `realtime`) |
| `OURROSBAG_CONTROL` | `dora_node` | `"1"` or `"true"` enables the `control` input event listener thread |

---

## Offline Recording Format & Session Inspection

When `--record [dir]` is passed to `ourrosbag_cli`, [`Recorder`](src/recorder.cpp) creates one file per emitted output port plus a `session.json` manifest:

```text
output/session/
├── session.json        # {"total_messages": ..., "outputs": {"pointcloud": ..., "imu": ...}}
├── pointcloud.bin      # Binary framed records
├── scan.bin            # Binary framed records (if LaserScan present)
├── imu.jsonl           # Newline-delimited IMU_JSON
├── odometry.jsonl      # Newline-delimited Odometry JSON
└── gps.jsonl           # Newline-delimited NavSatFix JSON
```

### `.bin` Record Framing
Every binary output (`pointcloud.bin`, `scan.bin`) uses a simple length-prefixed framing sequence:
```text
[u64 timestamp_ns (bag timestamp)][u32 payload_len][payload_len bytes (exact wire format)]
```
This makes Python/NumPy parity checks trivial without Arrow/Parquet runtime dependencies.

---

## Architecture in Depth

### End-to-End Dataflow

```mermaid
flowchart LR
    Bag["(.bag / .mcap / .db3)"] -->|"64-bit ifstream / SQLite3"| Reader["BagReader"]
    Reader -->|"O(1) BAG_HEADER / MCAP Footer"| Discover["availableTopics()"]
    Reader -->|"reusable RawMessage + chunk scratch"| Player["Player (pacing, pause/resume, TimestampMode)"]
    Player -->|"BinaryReader (ROS1 / CDR)"| Decoder["MessageDecoder + StatsTracker"]
    Decoder -->|"FLOAT32 LE fast path / big-endian fallback"| Wire["WireSerializer (XYZI, XYZITRR, MID360, scan, IMU_JSON)"]
    Wire -->|"ourrosbag_dora_node"| Dora["dora_send_output()"]
    Wire -->|"ourrosbag_cli --record"| Rec["Recorder (.bin / .jsonl / session.json)"]
```

### Component Breakdown

1. **`include/ourrosbag/types.hpp`**
   Defines `BagVersion`, `PointCloudWireFormat`, `TimestampMode`, `RawMessage`, strongly-typed decoded message structs (`PointCloud2Msg`, `ImuMsg`, `ImageMsg`, `LaserScanMsg`, `OdometryMsg`, `NavSatFixMsg`, `UnknownMsg`), `DecodedPayload` (`std::variant`), and `ParsedMessage`.

2. **`include/ourrosbag/binary_reader.hpp`**
   Zero-allocation, bounds-checked cursor over a byte buffer. Provides little-endian POD readers (`readU8`..`readF64`), ROS 1 length-prefixed strings (`readRos1String`), and CDR-aligned strings (`readCdrString(origin)` + `alignFrom(origin, alignment)`).

3. **`include/ourrosbag/bag_reader.hpp` & `src/bag_reader.cpp`**
   - **Version Detection & Validation:** Checks `.bag` extension vs directory + `metadata.yaml` containing `rosbag2_bagfile_information`.
   - **Streaming ROS 1 Reader (`readRos1BagStreaming`):**
     - Verifies `#ROSBAG V2.0\n` (13 bytes).
     - In `--discover` mode, reads `BAG_HEADER` (`0x03`) `index_pos`; if non-zero, seeks directly to `index_pos` to read tail `CONNECTION` (`0x07`) records in `O(1)` without scanning chunks.
     - In playback mode, builds `filter_set` directly from `config.topics` (no redundant topic pre-scan), streams chunks into a reusable `data_buf`, optionally decompresses `bz2` (`BZ2_bzBuffToBuffDecompress`) or `lz4` (`LZ4F_decompress`), and invokes callbacks reusing a single `RawMessage`.
   - **Streaming MCAP Reader (`readMcapStreaming`):**
     - Verifies leading/trailing 8-byte `\x89MCAP0\r\n` magic.
     - In `--discover` mode, seeks to `EOF - 37` (`9B` record header + `20B` Footer payload + `8B` trailing magic), validates `op == 0x02 && len == 20`, and seeks directly to `summary_start` to read `Schema` (`0x03`) and `Channel` (`0x04`) records.
     - In playback mode, skips filtered-out unchunked `Message` (`0x05`) payloads via `seekg`, and decompresses `zstd` (`ZSTD_decompress`) or `lz4` (`LZ4F_decompress`) `Chunk` (`0x06`) records using `decomp_buf`.
   - **SQLite3 Reader (`readSqlite3File`):** Queries `SELECT t.name, t.type, m.timestamp, m.data ... ORDER BY m.timestamp ASC` when `OURROSBAG_HAVE_SQLITE3` is defined.

4. **`include/ourrosbag/msg_decoder.hpp` & `src/msg_decoder.cpp`**
   - Normalizes `pkg/Type` -> `pkg/msg/Type`.
   - Dispatches ROS 1 vs little-endian CDR (`0x00, 0x01` / `0x00, 0x03` encapsulation) decoders for all 6 message types.
   - `extractCloudPoints()` serves as the full-generality fallback supporting all 8 ROS `PointField` datatypes (`INT8`..`FLOAT64`) and `is_bigendian == true` byte swapping (`bswap16`/`bswap32`/`bswap64`).
   - Measures per-message decode latency via `std::chrono::steady_clock` into `StatsTracker` using `raw.payload.size()` (`O(1)`).

5. **`include/ourrosbag/wire_serializer.hpp` & `src/wire_serializer.cpp`**
   - `inspectFastLayout()` checks whether `PointCloud2Msg` is little-endian with `FLOAT32` `x`/`y`/`z` (and optional `FLOAT32` `intensity`, `FLOAT32`/`INT32`/`UINT32` `time`/`offset_time`, `UINT8`/`UINT16`/`UINT32` `ring`/`line`, `UINT8` `tag`). When matched, `serializePointCloudXyziInto()`, `serializePointCloudXyzitrrInto()`, and `serializePointCloudMid360Into()` write directly from `PointCloud2Msg::data` into the destination `std::vector<uint8_t>` — bypassing `std::vector<CloudPoint>` completely.
   - `serializeInto()` reuses the caller's `WirePacket::bytes` buffer and increments `seq_` **only** for known, emitted message types.

6. **`include/ourrosbag/player.hpp` & `src/player.cpp`**
   - Synchronizes bag elapsed time to `std::chrono::steady_clock` divided by `speed_`, waiting with `std::condition_variable::wait_for` so `stop()` wakes immediately.
   - Tracks `pause_total_sec_` across `pause()` / `resume()` so paused duration is subtracted from `wall_elapsed`.
   - Computes `ParsedMessage::output_timestamp_sec`:
     - **`SHIFTED`**: `anchor_epoch_sec + loop_span_sec + bag_elapsed`, where `loop_span_sec` accumulates `last_bag_elapsed + last_positive_dt` after each loop pass. This keeps inter-message `dt` exact even with `--no-sleep` or `speed != 1.0`, while staying strictly monotonic across loops.
     - **`BAG`**: preserves the raw message header stamp (or bag `timestamp_ns`).
     - **`REALTIME`**: stamps current `std::chrono::system_clock::now()`.

7. **`include/ourrosbag/dora_runner.hpp` & `src/dora_node_main.cpp`**
   - Header-only Dora C API runner accepting any `node_api.h` implementation (real Dora C SDK or mock test harness).
   - Single-pass mode (`!loop && !enable_control`) executes directly on the main thread and exits cleanly at EOF; looped/control mode runs playback in a single writer thread (lock-free `dora_send_output`) while the main thread handles `DoraEventType_Stop` and `control` inputs.

---

## Testing & Verification

### Automated Test Suites
Run all CTest suites from `tools/ourrosbag/build`:
```bash
ctest --test-dir tools/ourrosbag/build --output-on-failure
```

| Test Target | Source | Coverage |
|---|---|---|
| `ourrosbag_unit_tests` | [`tests/test_ourrosbag.cpp`](tests/test_ourrosbag.cpp) | Config YAML parsing, validation errors, multi-chunk indexed ROS 1 `.bag` + `O(1)` discovery, `UnknownMsg` `seq_` check, `XYZI`/`XYZITRR`/`MID360` fast-path vs fallback, big-endian `PointCloud2` swap, `LaserScan` (`scan.sensor/v1`) layout, MCAP chunk + `Footer` (`EOF - 37`) summary + CDR decoding, optional `Zstd`/`BZip2` compressed chunks, `SHIFTED` monotonic loop timestamps, pause/resume, and `Recorder` output |
| `ourrosbag_dora_mock_tests` | [`tests/test_dora_runner.cpp`](tests/test_dora_runner.cpp) | `runDoraPlayback()` compiled against [`tests/mock_dora/node_api.h`](tests/mock_dora/node_api.h), testing single-pass EOF exit, filtering `unknown` topics, and `control` (`pause` -> `resume` -> `DoraEventType_Stop`) |
| `no_ros_ourrosbag` (Unix) | [`CMakeLists.txt`](CMakeLists.txt) | Verifies zero `#include <rclcpp|ros/|sensor_msgs|nav_msgs|geometry_msgs|tf2>` across `include/` and `src/` |

### Repository Boundary Check
From the repository root:
```bash
python3 tools/conformance/core_boundary.py names
```

---

## Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `ourrosbag: Dora C SDK not found ... skipping ourrosbag_dora_node` | `third_party/dora/lib/libdora_node_api_c.a` is not present | Pass `-DDORA_ROOT=/path/to/dora-sdk` to `cmake`, or run `ourrosbag_cli` standalone |
| `Compressed 'zstd'/'bz2'/'lz4' chunk encountered, but ourrosbag was built without ...` | Codec dev package was not installed during CMake configure | Install `libzstd-dev` / `libbz2-dev` / `liblz4-dev`, delete `build/CMakeCache.txt`, and reconfigure |
| `SQLite3 (.db3) support was not enabled at CMake configure time` | `libsqlite3-dev` was missing during CMake configure | Install `libsqlite3-dev` and reconfigure CMake |
| `super_lio_dora` exits with code `3` when looping a bag | `timestamp_mode` was set to `bag` while `loop: true` | Keep `playback.timestamp_mode: shifted` (the default) |
| Wrong IMU gravity scale in `hdl_localization` / `super_lio` | Bag IMU acceleration is already in `g` instead of standard ROS `m/s^2` | Set `output.imu_accel_unit: mps2` (passes values through with scale `1.0`) |
