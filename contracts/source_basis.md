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

### HDL and localization reset ordering

Source-enabled navcmd serializes manual requests and automatic proposals into a
single `reset_ref` stream. Request references contain a bound producer, process
instance and decimal sequence. Manual requests go through the operator endpoint;
automatic proposals use `localization_reset_request`, including the solve's
`base_reset_ref`. Unbound producers, stale bases, changed retry content and
previously unseen older sequences are rejected. Bounded deduplication does not
evict accepted requests to make room: exhaustion rejects new requests. Identical
retries return the recorded reference without rebroadcast. The initialpose is a
control event, never a sampling-time certificate.

HDL captures each packet's basis and reset generation before queuing it. The
latest-pending-scan queue owns its contents and counts discarded scans. The
worker carries the bases of the IMU samples actually passed to prediction;
missing IMU, non-CORRECTED status, nonfinite/invalid pose, or a nonzero unproven
scan offset yields invalid execution evidence. Config and map are immutable
within a process; restarting them changes the instance binding.

Only the main thread accesses the Dora context. Workers enqueue owned results;
a main-thread input/tick drains them and checks the generation again. Reset
fences an in-flight NDT result immediately, before the worker rebuilds the
estimator. The execution graph must connect ticks and set a positive health
bound. Legacy graphs without ticks drain on their next input; the final result
may therefore wait for another event. Stop discards pending results, joins the
worker and then frees the context. No buffered success is sent after stop.

loc_refine retains the canonical reference at solve start and includes it in
its proposal. A subsequent reset discards an old solve; the node never replaces
the solve's reference with whatever happens to be current when publishing.

### Fuser and trust roles

Fuser preserves the current odometry, the accepted map correction, and both
odometry endpoints used for an interpolated alignment. It prefixes leaf roles
with `odom.`, `correction.` or `alignment.`. Identity, measurement intervals,
sequence ranges and internal gap bounds remain the original leaves' values.
The transform output has producer suffix `.transform` and its own sequence;
map-base output keeps the configured producer ID. A pending correction owns its
original basis; a reset clears pending corrections and the old transform.

Trust prefixes the input branches `odom.`, `cloud.`, `correction.` and
`transform.` so each dependency can have its own configured age/gap bound.
Policies list the exact branch-qualified roles; no derived publication frequency
can replace a leaf's interval. Separate dependency segments also have their
connecting interval checked against the same role's gap limit. The private
Gateway policy block uses independent pose/localization policies, because the
two messages have different required dependency branches.

In execution mode malformed input clears usable state; a recoverable strictly
typed producer identity/sequence is still recorded even when geometry/time is
bad. A raw cloud cannot renew the execution cloud input. Trust uses local
monotonic ticks for evidence expiry; if every input and tick stops, downstream
consumers must enforce the preserved deadlines themselves. Repeating an identical
trust basis does not advance its sequence; a validity transition does.

Trust's robot-relative transform jump check also retains the basis of the
historical odometry sample actually selected at that transform's timestamp,
under `robot_at_transform.*`. It cannot substitute the newest odometry for
this older input. No matching sample means execution-invalid trust, while the
legacy diagnostic path retains its existing behavior.

### Controller and gateway consumers

`pure_pursuit` source mode uses `ExecutionPoseCache` with the same explicit policy
and canonical `initialpose.reset_ref`. Each scoped tick takes one owned verified
pose and one local monotonic decision time. Invalid geometry, frame, mirrors,
reset, boot, mode, sequence or dependency age clears usable input. An unusable
pose aborts the scoped goal with zero velocity; it cannot emit SUCCEEDED without
a result. Successful `goal_status` carries `result` and private
`arrival={execution,basis,completed_at}` from that same decision. Legacy unscoped
control is unchanged; this does not add P3 planner/driver fences.

The navcmd journal atomically records arrival with the accepted goal's exact
execution context. Only source-enabled dispatch/lookup responses wrap the
original snapshot as `{source_protocol:"nav-source/1",snapshot,arrival}`. Cancel
retains the original snapshot. `read_state.reset_ref` is navcmd's current canonical
reference. A new backend process never inherits the old in-memory journal.

Gateway profile `source_validation` is optional and has exactly
`{protocol:"nav-source/1",policy:{pose:{bindings,roles},localization:{bindings,roles}}}`.
Describe must match the selected protocol in either direction. Both policy sets
use branch-qualified roles from their respective producers. Their age deadlines
and the existing global cap all apply. `read_verified_state` returns an owned
immutable state/deadline pair; coordinator passes its minimum deadline to the
existing supervisor and rechecks after I/O and before dispatch. Verified read
failure never falls back to an unverified read.

Historical lookup validates the saved basis over the completion interval, not
against current localization/reset or query age. Provider does not cache dispatch
records: persisted goal/epoch/deadline correlation remains coordinator's job.
The Python private adapter validates the pinned common vectors; public Rust SDK
models and task wire formats are unchanged.
