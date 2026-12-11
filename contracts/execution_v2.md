# Private execution /2 contract

> **Experimental / 实验性：** `nav-exec/2` (this contract, `execution_v2.schema.json` and its test vectors) is a working draft used by an early ARP (Agentic Robot Protocol) prototype. It may change without notice and is not a published ARP specification.
>
> `nav-exec/2`（本契约、`execution_v2.schema.json` 及其测试向量）是 ARP（智能体机器人协议）早期原型所用的工作草案，可能随时变更，不是已发布的 ARP 规范。

This optional contract is independent of the public `robot-exec/1` SDK and the paused AIEP work. Codec availability is **not** driver capability advertisement or hardware validation. Existing `/1` ports remain available only under their explicitly selected legacy profiles. No fallback from `/2` is permitted.

The exact structural schema is [execution_v2.schema.json](execution_v2.schema.json). It uses a deliberately small internal validator vocabulary (`fields`, `optional`, `ref`, `one_of`, `enum`, `map`, scalar `type`, and field comparisons); it is not advertised as JSON Schema. Generated C++ and Python package copies are checked by `tools/sdk/sync_execution_v2.py --check` with explicit `--sdk-root` / `--hunter-root`. The normative vectors and SHA are in `contracts/test_vectors/execution_v2.json{,.sha256}`. Never import code from a neighboring checkout at runtime.

## Encoding and responsibilities

- UTF-8 JSON, at most 65507 bytes and depth 64. Reject duplicate fields at any level, malformed UTF-8, non-finite numbers and unknown fields in typed objects.
- Every u64 is a canonical decimal string (`0` or a nonzero digit followed by digits); range is 0..18446744073709551615. Epochs, live sequence/fence counters and absolute deadlines are positive. Exhaustion must reject new positive actions, never wrap or evict safety identities.
- Version literal `v:2` is an integer, not bool/float. Simulation is a mandatory boolean on execution envelopes, separate from Binding. `source.binding/v1` carries mode/configuration through its pinned manifest, checked by the participant against its own configuration.
- SourceTime uses local boot_id as clock_domain, value/uncertainty in monotonic nanoseconds, with both interval bounds representable. Boot or instance mismatches cannot be relabeled.
- `parse_message(kind, bytes)` owns the decoded value; Python returns an immutable Message whose `.value` is a fresh copy. `encode_message` revalidates even manually constructed values. `parse_binding` validates structure only.
- Codec validation does not authorize movement or prove freshness. Consumers additionally validate current binding, profile mode, per-role sources, permissions, hard deadlines and command age, and keep operation/counter high-water state. Same operation ID with different payloads is **individually valid wire** but a state-machine conflict. The paired vectors explicitly cover that distinction.
- Field names follow the later design §17: `kind`, `sequence`, `cmd_seq`. Earlier §15's `action`/`health_seq`/`command_seq` are conceptual names, not alternate accepted wire keys.

## Core records

`Binding` has exactly robot_id/resource/boot_id/backend_instance/gate_instance/driver_instance/graph_id, each an ASCII identifier of 1..128 characters (`[A-Za-z0-9_.:-]`). Envelopes nest it under `binding`.

`FenceRequest` nests binding and carries simulated, operation_id, control_epoch and kind. A retire additionally requires task_id/backend_goal_id; revoke requires stop_revision. The alternatives are exclusive. `FenceAck` contains the original request, fence_seq/applied_fence_seq (must match), ack_at_ns and the scope-matching public receipt. A retire receipt must match its backend_goal_id and cannot be substituted with a revoke receipt. Receipt wire u64 remains a decimal string; SDK conversion goes through the public Rust codec.

`FenceContext` adds first gateway receipt_ns and receipt_boot_id around an ack. receipt is no earlier than ack and shares the binding's boot. Retrying an operation never changes its original ack or the first durably recorded receipt. A crash before receipt commit may produce a later first recorded receipt, conservatively requiring later observations.

`RearmAttempt` contains binding/mode, attempt_id, expected_epoch/new_epoch, stop_revision, reason and absolute D_driver/D_gate/D_relay/D_provider, strictly increasing in that order. Consumers additionally enforce configured positive hop margins and live request ownership. No retry resets these deadlines; query cannot arm.

`HealthPulse` contains binding/mode, sequence, issued_at_ns, valid_until_ns with issued < expiry. It proves only bounded control-chain liveness. It never renews task authority, clears a latch or arms a driver.

## Driver messages

`DriverCommand` uses v:2 and kind:

- health: Binding/mode and the HealthPulse fields.
- idle_zero: Binding/mode only; no lease or health refresh.
- motion: Binding/mode, control_epoch/task_id/backend_goal_id/fence_seq/cmd_seq, issued_at_ns, valid_until_ns, hard_deadline_ns, gate_lease_ns, vx/wz. **gate_lease_ns is an absolute lease endpoint**, not a duration. Wire checks expiry <= both endpoints; the driver independently enforces its configured max command age, current authority/health and vehicle limits.
- retire/revoke: Binding/mode, original FenceRequest and fence_seq. Outer scope/kind/mode must equal the nested request. Apply queue/target fencing before acknowledging, retain idempotent results, never treat an ack as physical stop.
- stop_unbound: operation_id and robot_id/resource/boot_id/driver_instance/mode; no positive authority. Stop/clear authorization and rotate discovery nonce; duplicate IDs replay their original result.

`DriverArm` uses v:2 and kind discover/bind_disarmed/prepare_arm. Discover is scoped to the unbound driver and has operation_id/valid_until_ns. Bind adds complete Binding, bind_nonce and finite expiry; nonce consumption never requests CAN mode. Prepare contains a complete RearmAttempt plus current fence_seq. Outer binding/mode equal the attempt. Only the navcmd arm path may send positive messages.

`DriverFeedback` is the new canonical private wire form, not the legacy diagnostic state object: v:2, kind:feedback, binding/mode, source_id/sample_seq/valid/reason, armed/fault_clear/local_reset_ready, source_timestamp, speeds, measurement_error, per-role sources and authorization. The external adapter maps P1 snapshots into this owned form without changing their times. Per-role scalar values retain P1 decoding; state-machine validation checks exact role meaning, high water, intervals and continuity. Missing/unbound feedback uses discovery/invalid diagnostics and cannot masquerade as a complete Binding. Authorization armed mirrors state; applied_fence_seq/last_fence identify the actual software fence. No inferred kinematic yaw is a measured yaw source.

StopEnvelope's public evidence and per-role interval summary are completed with the stop-window implementation; raw NavReply JSON is not an accepted stop proof. The gateway must validate the typed private envelope before decoding public evidence.

## Source binding and private RPC

`SourceBinding` has protocol source.binding/v1, graph_id, boot_id, manifest_sha256 and challenge_id. Kind-specific fields:

| kind | fields |
|---|---|
| challenge | deadline_ns |
| hello | node_id/source_instance |
| install | roster (source_id→process instance), roster_sha256 |
| installed / activated | node_id/source_instance, roster_sha256 |
| activate | roster_sha256 |
| abort | reason |

Fixed graph ports authenticate the participant identity within the trusted host graph. The challenge prevents replay, not malicious host access. Same transaction/content retries are idempotent; changed identity/configuration aborts. Gate requires activate; navcmd waits for every activated ack before positive control. A later source restart requires a new complete execution graph, never first-data rebinding.

`NavRequest` has v:"nav-exec/2", id/token/op/params. `NavReply` has v/id/ok/value and optional error. Since nav_api 1.5 a `describe` value may carry `api_capabilities`, the navigation interface's `capabilities` object (docs/NAV_API.md "能力"). It is additive and optional, never part of the execution capability set, and not an authority input. params/value are strict JSON but **untrusted until the operation-specific decoder validates them**. Transport IDs are not persistent fence/attempt IDs. Internal prepare is not final success.

`FenceSuperseded` identifies binding/mode, requested_operation_id, current_operation_id/current_fence_seq and ack_pending. It is control status, not a stop proof. Gateway durably deduplicates the transition, latches the resource, invalidates pending rearm, advances stop_revision once and reserves a fresh resource revoke. Repeated notifications do not move barriers. New evidence must follow the replacement fence.

## Production source bootstrap configuration

Opt-in `NAV_SOURCE_BINDING` names a strict JSON file `{manifest,node_id}`; `NAV_SOURCE_CONFIG` remains the per-node leaf/derived template. The manifest contains `v:1`, simulated, timeout_ns, nodes and edges. Each nodes entry has reply_port, source_ids (primary first, then aliases), frame, config_revision and SHA256 of canonical template JSON. No source instance is written into a template. Derived policy.bindings maps **only the configured dependency source IDs to null**; activation fills those values from the verified roster, plus the node's own aliases. The full roster does not authorize unrelated peers. The renderer owns the exact transitive dependency list.

The C++ bootstrap pump creates the Dora context first, discards every pre-activation data event and services only source_control until activation. New instance, contradictory control or abort makes `next_source_event` end the loop, so producer workers stop through their existing shutdown paths. Tick edges and a local startup deadline bound waiting when navcmd never starts. The source-only static configurations used by P2 tests remain available without NAV_SOURCE_BINDING; production /2 rendering always requires the bootstrap descriptor.

Driver fence application reports `DriverFenceApplied {request,fence_seq,
applied_fence_seq}`. It deliberately has no `ack_at_ns` or public receipt: only
the gate can attest when it observed that matching driver application and form
`FenceAck`. `Authorization.last_fence` carries this driver-only record.

Startup replies are typed `DriverDiscovery` and `DriverBound`; a bind acknowledgement
must echo the operation, nonce, complete binding and mode, and reports disarmed.
The gate accepts it only alongside the still-live matching bind request supplied
by the navcmd relay. A boolean "driver ready" is not an acknowledgement.

`StopEnvelope` contains the complete `FenceContext`, three `StopRole` summaries
(system, linear_motion, yaw_motion), and unchanged public `StopEvidence`. Codec
validation checks shape/mirrors; provider validation must also enforce interval,
identity, per-role age/gap, threshold and barrier semantics. Driver/gate
acknowledgements attest software fencing, never physical standstill by themselves.

An attempt-specific `state` query completes immediately, including while pending.
Its private value is `{attempt_id, recorded, current, pending}`. `recorded` is the
attempt's historical outcome (or pending state); `current` is the gate's current
state. A historical successful arm is never evidence that the current gate is
still armed. A query never resends a positive driver request.
