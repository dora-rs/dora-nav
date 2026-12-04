# Nav observation provenance (`nav-source/1`)

This opt-in observation format is independent of task authorization. It does not
authorize hardware use. Existing JSON ports retain their types; execution cloud
uses a separate `cloud.execution/v1` port. Never send its envelope to a raw reader.

## Wire objects

All u64 values are canonical decimal strings (no sign, whitespace or leading zero,
except `"0"`). Booleans are JSON booleans. Unknown fields and duplicate object keys
are rejected. Metadata is at most 64 KiB, nesting at most 32, dependencies at most 32.
Identity strings use the existing execution identifier alphabet and 128-byte limit;
reason is a diagnostic string up to 256 bytes.

`SourceTime` has `clock_domain`, `value_ns`, `uncertainty_ns`; its inclusive interval
is value ± uncertainty, with checked arithmetic. Valid times, including dependencies,
are in the local boot's CLOCK_MONOTONIC nanoseconds. `clock_domain == boot_id`, exactly.
Only leaf producers perform verified clock conversion. Receipt time is not a sample.
An unknown mapping or sample-delay bound makes the observation invalid.

`Basis` fields are `schema` (`nav-source/1`), `source_id`, `source_instance`,
`generation`, `seq`, `boot_id`, `simulated`, `valid`, `reason`, `config_revision`,
`reset_ref`, `source_timestamp`, `dependencies`. Time may be null only when invalid.
The envelope contains every dependency interval, even old map corrections.

Each dependency has `role`, `source_id`, `source_instance`, `generation`, `first_seq`,
`last_seq`, `source_timestamp`, `first_timestamp`, `last_timestamp`, `max_gap_ns`,
`complete`. It describes actual consumed observations, including integration boundaries.
`complete` asserts coverage; consecutive sequence numbers alone do not prove bounded
sample intervals. `max_gap_ns` is the maximum of next.upper − previous.lower for actual
adjacent samples. A single sample has gap zero. Contiguous summaries can merge only
with the same source/instance/generation/role and a verified cross-group connection.
Overlaps require more evidence than these summaries contain and are not auto-merged.
Derived outputs retain leaf summaries and their roles, not a substitute publication rate.

`ResetRef` has `source_id`, `source_instance`, `seq`. Sensors/LIO may have null reset;
map-derived execution outputs require the canonical navcmd reset. Sequence ordering
is only meaningful within one bound instance; generation never resets its sequence.

## Validity and state

Policies explicitly bind producer identities to instances and require fixed roles,
each with max_age_ns/max_gap_ns. They bind boot, simulation mode and, where applicable,
canonical reset. Deadline is the minimum dependency lower bound + role max age.
Arithmetic overflow, missing roles, bad coverage or unknown identities fail closed.
`valid_at` additionally requires the whole observation upper bound ≤ now and
now < deadline; historical arrival uses its saved completion interval, not query time.
Consumer global age limits remain additional bounds.

New invalid states advance high-water sequence. Old valid packets cannot restore them.
Conflicting reuse and an unexpected instance poison a tracker until explicit rebinding;
there is no automatic trust of a new instance. Historical dependency reuse is not a new
producer-stream observation and never updates its high-water mark. Consumers invalidate
their usable cache on parse errors as well as tracker rejection. Rebinding itself must
be explicitly authorized by the consuming context; it is not inferred from a packet.

## Binary cloud

Bytes 0–7 are ASCII `DNAVSRC1`, bytes 8–11 a little-endian u32 metadata length.
Exactly that many UTF-8 JSON bytes follow, then the entire original raw cloud.
Metadata has exactly `{raw_format, frame, basis}`. Allowed raw formats are MID360,
XYZITRR and XYZI. Raw format/length validation remains mandatory. The decoder owns
both metadata and payload after input is freed. Caller supplies a raw payload cap.

Registry `clock: none` means the legacy generic stamp reader cannot decode this
envelope; it does not waive boot-bound timestamp validation. SOURCE_CLOUD is registered
in sensor_formats only, not in the algorithms' raw POINT_FORMATS set.

## Existing JSON and IMU outputs

Execution-mode JSON adds optional `basis`, `source_id`, `source_timestamp`, `valid`,
`simulated`; the last four equal the basis fields. Legacy header timestamps keep their
original algorithm meaning. map_base also has frame=map and x/y/yaw computed from the
same finite normalized nested pose. Trust retains timestamp/status/reason/lio; status
NORMAL alone does not imply source validity. Default legacy ports remain usable.

WIT's separate `sensor.execution_imu/v1` uses the P1 measured IMU fields, including
measured three-axis rad/s, frame, validity and the same observation identity/time as
the ordinary IMU output. It does not trigger a second acquisition.

Canonical vectors: `test_vectors/source_basis_v1.json`, pinned by its `.sha256`.
Both C++17 and C++20 run the same numerical/schema tests. Physical mapping and timing
values are intentionally absent; simulation evidence does not establish hardware bounds.

### Derived producer configuration and LIO consumption

`NAV_SOURCE_CONFIG` on a derived node uses `{source_id, config_revision, frame,
simulated, policy, tick_timeout_ns}`. `policy` contains explicit `bindings`
(source ID to process instance) and `roles` (`max_age_ns`, `max_gap_ns`, decimal
u64 strings). It does not learn an instance from an arbitrary arriving message.
The process obtains its own fresh instance and boot ID from the kernel. Binding
orchestration for a deployed graph is outside P2. Leaf drivers retain the separate
clock-mapping configuration described above; a consumer cannot convert clocks.

Super-LIO's opt-in input is `pointcloud_execution` plus `imu` JSON with `basis`.
Raw `pointcloud` is not a fallback in this mode. `odom` and `odom_imu` retain their
JSON ports and add the common basis mirrors; `cloud_body_execution` wraps the
same raw XYZI bytes and immutable update basis as `odom`. Raw `cloud_body` stays
available when `CLOUD_BODY=1`. Prediction uses a distinct producer ID suffix
`.prediction`, so its high-rate sequence does not create gaps in odometry.

The wrapper stores data and provenance in the same queue element. A following
IMU after scan end gates readiness but is not included as a consumed measurement.
Prediction retains the last accepted update and every subsequently integrated
IMU, including the previous integration boundary. Invalid or missing inputs do
not become valid merely because the next IMU arrives. The private core boundary
is not guessed: initialization or an ambiguous failed prediction invalidates
execution evidence until an observable update boundary can establish it. Core
files are unchanged. These checks certify data lineage, not estimation accuracy.
