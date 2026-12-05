# hunter_dora: AgileX Hunter SE chassis node (driver `hunter_v2`)

A Dora chassis node for the AgileX Hunter SE (front-wheel Ackermann) over SocketCAN, keeping
`docs/CHASSIS_CONTRACT.md` (Ackermann section). Python, run by dora with the venv python; no build step.
Driver description: `robots/_drivers/hunter_v2.yaml`; robot profile: `robots/hunter_se`.

| Path | What |
|---|---|
| `src/agilex_v2.py` | AgileX CAN protocol V2 codec (the frames the node uses), big-endian as ugv_sdk `src/protocol_v2` |
| `src/hunter_driver.py` | `HunterCore` (logic only, unit-tested) and the Dora node (`main`) |
| `config/hunter_v2_default.json` | the driver's defaults; tools/profile merges the profile in |
| `double/fake_hunter_base.py` | the conformance double (vcan0 only) |
| `double/tests/`, `test/` | unit tests: `python3 -m pytest -q modules/chassis/hunter_dora` (from the repo root) |
| `tools/hunter_bench.py` | wheels-off bench without Dora (`listen` sends nothing; `run` drives the base) |

## The base, as measured on the car (2026-11-28, Xavier, candleLight gs_usb `can0`, 500 kbit/s)

- Protocol **V2** (not agx_sdk's V1). The base sends 0x211 (system state), 0x221 (motion), 0x251-0x253 (motor
  speed: 0x251 the steering motor, 0x252 / 0x253 the rear wheels, opposite signs) and 0x311 at 50 Hz, 0x261-0x263 at
  10 Hz, 0x361 / 0x362 at 2 Hz; no 0x241. The node sends 0x421 (control mode: 1 CAN command, 0 standby) and 0x111
  (motion) every 20 ms while armed.
- 0x111 bytes 0-1: linear velocity, mm/s; bytes 6-7: **steering angle of the inner front wheel**, 0.001 rad, + left.
  0x221 reports the same quantities. Evidence: at an inner angle of 0.282 rad the car drove R ~2.17 m
  (= 0.55 / tan(0.282) + 0.52 / 2 = 2.16), and full lock 0.312 gives 1.96 m (the spec's 1.9 m). So the node turns the
  centre (bicycle) angle the planner means into `inner = atan(tan c / (1 - T tan|c| / 2L))`, capped at
  `max_inner_steer` 0.30; the profile's `max_steering_angle` is the centre angle for that cap (0.26359, R 2.04 m; 0.2636 would be inner 0.3000092, over the cap).
  Wheelbase L 0.55 m, front track T 0.52 m (user).
- 0x211 `control_mode`: 0 standby, 1 CAN command, **2 while the remote control has taken over** (ugv_sdk names 2
  UART and 3 RC; the node treats 2 and 3 as remote control: arm refused `rc_mode`, armed -> `rc_override`). The
  `state` output carries the raw `control_mode` and the vehicle-neutral `rc` (docs/CHASSIS_CONTRACT.md, output
  `state`): true for 2 or 3, false otherwise, left out before the base's first 0x211 (`control_mode` -1). Studio shows
  "RC" from `rc`, not from the code.
  `vehicle_state` 1 = e-stop pressed.
- After 0x421#01 the base reports control_mode 1 within 20 ms. Without fresh 0x111 the node sends zeros after
  `cmd_timeout_s` 0.5 s; the wheels stop ~0.3 s later.
- At 0.05-0.1 m/s the rear motors run unevenly (feedback jumps 10-100 mm/s around the right mean); starting from
  rest takes ~0.5 s.

## Behaviour

As `tools/conformance/selftest/minimal_ackermann_driver.py` (the Ackermann reference) and the Tracer node: boots
disarmed; arm refused when stopping, e-stopped, no base frame within `base_silent_s`, remote control, e-stop or fault
on the base, or battery below `min_battery_v`; armed it disarms itself on `base_silent`, `rc_override`, `base_fault`
and `base_not_in_can_mode`; every stop is zeros for `stop_hold_s`, then 0x421#00 standby. `|v| < 1e-6` -> v 0,
steer 0 (no turning in place); reverse capped at `max_reverse`.
