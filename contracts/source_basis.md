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

### Native offline acceptance

Run `tools/sdk/build_source_tests.sh --task all` with `DORA_SDK_ROOT` pointing to
the SDK worktree and `DORA_SDK_PYTHON` to its Python 3.11 gateway environment.
`SOURCE_CLEAN_BUILD=1` removes object outputs only in this checkout's dedicated
`build-source-provenance` tree before rebuilding. No command launches a Dora graph,
opens a sensor, or changes a deployment. The existing opt-in SDK Dora runtime test
is explicitly excluded, not counted as passing.

The C++ pipeline connects the real WIT/RoboSense serializers and source wrappers,
Super-LIO DataWrapper/ESKF consumption boundary, HDL provenance publishing helper,
PoseFuser, TrustNodeCore and ExecutionPoseCache. Estimator output geometry is
synthetic and labelled; no NDT accuracy claim is made. The native outputs then
pass through the real Python ExecutionJournal and NavProvider. Eight cases cover
healthy state, frozen IMU/correction, internal gaps, silent inputs/ticks, old reset,
wrong mode and integer timestamps above 2^53. The fake chassis is only a labelled
availability fixture; it is not physical stop evidence.

`tests/source_provenance/execution_wiring.yaml` describes the offline harness's
ports and virtual ticks. `virtual.tick` is a local harness primitive, not a new
production registry type. The legacy catalog retains raw cloud ports; the harness
also retains a raw cloud edge for loc_refine. Production source configuration and
wiring remain P3 work.

Generated `artifacts/sensor_to_state.json` and `manifest.json` pin the current run
ID, generation start time, both repository HEADs and SHA256 of artifact/canonical
vectors. The SDK integration test requires all paths and the matching run ID;
missing input, stale generation or changed bytes fail, never skip. Artifacts are
build outputs, not checked-in golden answers. Expected accept/reject behavior lives
in the tests. The pinned SDK vector copy must match Nav byte-for-byte.

| Output / registry type | Actual dependencies and invalidation |
| --- | --- |
| WIT `imu` / `imu/v1`; `imu_execution` / `sensor.execution_imu/v1` | Same acquisition and identity; unknown sample delay, wall-clock step, nonfinite sensor values invalidate both. |
| RoboSense `pointcloud_execution` / `cloud.execution/v1` | Owned scan range and capture identity; unknown domain/mapping/range invalidates. PCAP remains simulated. |
| Livox Mid-360 `pointcloud_execution` / `cloud.execution/v1`; `imu` / `imu/v1`; `imu_execution` / `sensor.execution_imu/v1` | Two sources of one bound node (see below). Host CLOCK_MONOTONIC packet-receipt span, widened by the sample delay bound and mapping uncertainty; only a verified `mono` identity mapping is admitted. Unknown delay/mapping or nonfinite values invalidate; data received before activation is dropped. A step in the legacy algorithm clock invalidates that stream until a graph restart (see below). |
| LIO `odom`, `odom_imu` / `odom.lio/v1`; `cloud_body_execution` / `cloud.execution/v1` | Actual selected scan, consumed IMU and prior integration boundary; prediction retains the last update and subsequent consumed IMU. Missing/private-unproven boundary or gaps invalidate. Prediction has a separate source ID. |
| HDL `pose` / `pose.map_base/v1` | That work item's raw scan and consumed IMU, canonical reset and generation; non-CORRECTED, old reset, missing IMU, unproven offset or unavailable tick invalidates/drops. |
| Fuser `map_base` / `pose.map_base/v1`; `map_odom` / `pose.map_odom/v1` | Current `odom.*`, stored `correction.*` and matched `alignment.*` endpoints. Transform uses the latter two and a `.transform` source ID. Correction age is never refreshed by new odometry. |
| Trust `status` / `loc.trust/v1` | `odom.*`, `cloud.*`, `correction.*`, `transform.*`, and selected historical `robot_at_transform.*`; missing/unhealthy/stale input or tick invalidates. |
| Controller `goal_status` / existing goal status JSON | Successful result and private arrival retain the one verified pose basis and decision time; unusable source aborts the scoped goal. |

Every valid basis above uses the same local boot-monotonic domain. Every output
producer has a process instance and increasing sequence; a reset changes generation
without resetting sequence. Invalid status advances sequence without inventing a
fresh measurement time. The execution wiring table is an offline contract fixture,
not a claim that a real robot has supplied the required instance bindings or clocks.

### Final-review ingress and recovery rules

Derived configuration additionally accepts `input_frames: {port: frame_id}`.
Source-enabled LIO requires `imu` and `pointcloud_execution`; HDL requires the
cloud port and, when IMU prediction is enabled, `imu`. These are input/extrinsic
bindings, separate from the producer's output `frame`. Missing bindings refuse
startup. RoboSense envelopes use the capture configuration's frame.

Both estimators compare the four JSON mirrors with the nested basis, check
IMU frame and finite numeric vectors, and check cloud format/frame before
numerical admission. A rejected measurement never enters the filter. Per-port
trackers include invalid and recoverably malformed high sequences; a conflicting
instance poisons that port until explicit context/binding recovery. Invalid
input discards queued work and withdraws usable derived evidence. HDL also
advances its work generation so outstanding results cannot publish as current.

An odometry generation change clears the fuser's history, pending corrections
and alignment even if timestamps and sequence remain continuous. Trust clears
its corresponding history and health state. Failed HDL outcomes remain misses
in the configured match window; malformed correction input invalidates that
window, and a new correction generation cannot inherit its old success ratio.

The source-enabled navcmd journal keeps per-port high-water state using its
explicit startup bindings. Duplicate keys are rejected before decoding, and
old/contradictory observations cannot restore a withdrawn cache, including after
provider recreation. Chassis and legacy `/1` behavior remain separate. The
fixture retains `native_read_state` for inspection while `read_state` records
what the real journal actually exposes after admission.

Gap summaries with multiple observations must cover the conservative span
`last.upper - first.lower`: use an overflow-safe ceiling divided by the number
of adjacent steps, also bounded below by either endpoint's uncertainty width.
The shared C++/Python vectors include both impossible and boundary-valid cases.

### A lidar with a built-in IMU

One node may produce both the cloud and the IMU (the Livox Mid-360): an execution profile then binds it as both
`bindings.lidar` and `bindings.imu`. Its driver declares `pointcloud_execution` and `imu_execution` and is given once
(`drivers.imu` absent or the same description). Its single source template lists exactly two source IDs, the lidar's
(primary, the config's `source_id`) and then the IMU's. The driver stamps each stream with its own ID, sequence and
coverage, under the node's one process instance. `yaw_motion` names the IMU's ID, never the lidar's. Two separate nodes
(RoboSense plus WIT) are unchanged. `SourceBootstrap::source_ids()` gives a node its manifest entry, in order.

A lidar driver that declares both `pointcloud_execution` and `imu_execution` always sends both streams, so it is bound
as both the lidar and the IMU: never beside a separate IMU (its IMU unconsumed) or as the IMU alone (its cloud would
carry the IMU node's first ID). Both streams use the node's one source config: its `sample_delay_bound_ns` must cover
the lidar's packets and the IMU's samples, and its `frame` must be the driver's own (`livox_frame`). The driver checks
the IDs, the frame and that the config parses before the binding handshake, so it never reports itself activated with
a binding it cannot serve. At render, the chassis driver's `imu.frame` and the `input_frames` of `super_lio` and `hdl`
for `imu` and `pointcloud_execution` must equal the frames of the bound IMU and lidar nodes (a port without an input
frame is left to the node's startup check).

The legacy timestamps the estimators compute with (`imu` `header.timestamp`, the cloud's point times) are host
realtime without PTP, or the lidar's PTP/GPS clock: never a basis time, but LIO and HDL integrate across them. The
driver therefore tracks, per stream, how far that clock stands from receipt. With PTP the algorithm time is the sample
time, received up to `sample_delay_bound_ns` (D) later, so the allowed spread is D plus `clock_step_bound_ns` (S),
within one observation and against the stream's last steady one (slow drift is followed). An observation beyond it is
invalid with reason `algorithm_clock_step`; so is the first observation back on the reference after one (it may be a
stepped sample whose lateness cancels the step). One alone (a late delivery, a preemption between the callback's two
clock reads) invalidates only itself and the next. A second in a row at the same offset (within D + S of the first) is
a step (an NTP step, a switch into or out of PTP), and every later observation of that stream is invalid until a
graph restart. A burst after a receive stall is late by about a sample period less per sample, so its samples do not
agree and the stream recovers, but only while D + S stays below the sample period (5 ms for the 200 Hz IMU) and the
backlog drains faster than that margin per sample. D bounds the normal delivery delay: samples later than it are
invalid, and a stall that the margin cannot tell from a step latches. The window is symmetric because the driver
does not know which clock a packet carries; after a sound reference, and while delivery stays within D, a step above
2D + S is always caught, and a smaller one may pass (about twice the delay uncertainty the basis already carries). A
stream's first observation is its reference and is published valid; if it was itself off, the stream latches at
start. The reference follows slow change, so it does not grow with time across a long silence (a PTP lidar drifting
from the host across a reconnect latches), and a delivery delay that grows by less than D + S per observation is not
seen as late.
