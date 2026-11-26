# Phase 2 handoff: the Go2 kit on opt5

> **Status (2026-11-26): this handoff is partly superseded.** Read `2026-11-26-phase2-go2-progress.md` first: it has
> the current state and where to continue. §3, §4 and §6 below were replaced by the phase-2 design and plan (option C;
> dora main not needed); §7 (rules) still applies. The Go2 kit is done and merged into `feature/go2-kit` (`93fe3b7`):
> Go2 L0–L2 passed 3 times in a row on opt5, Tracer L2 and `selftest` 17/17 still green, one human change. The drafts
> in item 6 below are now the kit (`robots/go2_mid360/`, `robots/_drivers/go2_twist.yaml`,
> `modules/chassis/go2_twist_dora/`). L4 (the real Go2 moving) has not been run.

Date: 2026-11-26. From: the Orin session (Tracer Mini). To: the new Claude session on opt5, which owns phase 2 from here on.

Read this file first. Then read:
1. `docs/superpowers/plans/2026-11-25-robot-kit-conformance-progress.md` (phase 1 results; the "第二期之前要做的" section)
2. `docs/superpowers/specs/2026-11-25-robot-kit-conformance-design.md` (§10 is phase 2)
3. `docs/ROBOT_KIT.md` (the generation guide for AI; the phase-2 generating agent receives only this file)
4. `docs/CHASSIS_CONTRACT.md` (including the 腿式机器人 section)
5. `tools/conformance/README.md`
6. `robots/go2_mid360/robot.yaml`, `robots/_drivers/go2_twist.yaml` (the Go2 drafts)
7. `~/Public/go2_project/dddmr-nav-opt5-go2-v1.md` (the existing ROS2 setup of the Go2 on opt5)

## 1. Background and goal

The overall goal is to decouple DORA_NAV and DoRobot Studio from the robot hardware as far as possible.

Phase 1 is done, with the Tracer Mini as the reference kit:
- A robot profile plus the chassis contract plus black-box conformance tests: L0 static, L1 chassis contract, L2 full stack in simulation, L4 checklist on the real robot.
- The Tracer reached L4. The selftest is 17/17: every one of the bad drivers B1–B12 is caught.

Decoupling only counts as proven once a second, different robot runs on the same code. That robot is the Go2. Phase 2 does this:
- An AI agent that gets **only** `docs/ROBOT_KIT.md`, this repository and the Go2 material generates the Go2 kit:
  - profile;
  - driver;
  - double;
  - model;
  - `kit.yaml`.
- The kit passes L0–L2 on the double and in simulation.
- The selftest stays all green.
- A separate review agent checks the kit.
- Record how many manual fixes were needed, and why. Those notes feed the next revision of `ROBOT_KIT.md`.

After that comes generalising the bringup scripts. Today only `apps/tracer/` exists; this work is needed before the Go2 can run L4. Then L4 on the Go2.

## 2. Already decided (by the user)

- **The Go2 talks to the compute board through the ROS2 on its motion board.** Decided 2026-11-26, option B. The ROS2 on the Go2 motion board is part of the hardware release, so treat that ROS2 interface as the hardware link, the way the Tracer uses CAN. The Dora driver on the compute board talks to it through **dora's ROS2 bridge**. The user said the latest dora repo has fixed the ros2-bridge problems.
- **Only opt5 connects to the Go2,** so phase 2 is done on opt5. The Orin stays on the Tracer Mini: it is the reference kit, runs dora 1.1.0, and must not be changed.
- **opt5 may use dora main.** This is what the upgrade question settled. Since v1.1.0, main has more than 30 ros2-bridge fixes, including:
  - CycloneDDS interop (ros2-client 0.12.1);
  - honouring the DDS domain;
  - `DORA_ROS2_DDS_INTERFACES`, which restricts the DDS participant to the given interfaces;
  - YAML bridge improvements;
  - QoS / RMW mismatch diagnostics.

  Main's Cargo version is still 1.1.0. The Orin has a clone at `~/nvme/dora-lab/src/dora`, where `origin/main` = `a6045e2` (2026-11-25). Read `docs/ros2-bridge.md` in that tree; the YAML bridge is the `ros2:` key.

## 3. My proposed shape (not yet the approved design; confirm it with the user)

- **Driver `go2_twist`:** one Python Dora node that holds the contract logic:
  - arm / estop / command timeout;
  - zero speed before exiting;
  - `state` at least every 0.2 s;
  - arm checks and refusal reasons.

  It talks ROS2 through the dora ROS2 bridge, either `Ros2Context` in the same node or a YAML bridge node:
  - publish `/cmd_vel` (`geometry_msgs/Twist`);
  - subscribe `/odom`;
  - subscribe the Go2 state topic, used to detect remote takeover and faults.

  The profile generator only supports one node block per driver today. If the YAML bridge needs a second node, the generator has to grow multi-node driver blocks first. That is a shared-code change: settle it with the user before the AI generates anything.
- **Double:** a fake Go2 written in rclpy (ROS Humble on opt5, system python3.10):
  - subscribes `/cmd_vel` and turns it into motion events;
  - publishes `/odom` and a fake state topic;
  - simulates `base_silent` / `rc_override` / `base_fault`, plus `no_feedback` in `not_ready`;
  - runs on a test domain (e.g. `ROS_DOMAIN_ID=77`, plain DDS without security) on `lo` only. Set `DORA_ROS2_DDS_INTERFACES=lo` for the driver.
  - `bind.params` overrides the real `dds_domain: 0`. The guard checks this; see "the hardware link" rules in `ROBOT_KIT.md` §3b.
- **Safety hole:** DDDMR's `go2_twist_bridge` has no command-timeout watchdog, and the Go2 keeps executing the last request. So our driver must actively send zero speed on disarm, estop and timeout. Ideally the robot side also gets its own timeout.

## 4. Open questions (ask the user or find out)

1. **What exactly does the motion board's ROS2 offer?**
   - Does the hardware release already provide `/cmd_vel` in and `/odom` out?
   - Or does it only offer Unitree's sport API topics (`/api/sport/request` with API 1008 move and 1002 stop; `/lf/sportmodestate`)?

   In the second case, decide whether to keep DDDMR's `go2_twist_bridge` / `sportstate_to_odom`, or have the driver publish `unitree_api/Request` directly. The message packages are in `~/Public/go2_project/go2_ws/install/unitree_{api,go}`; put them on `AMENT_PREFIX_PATH`.
2. **Remote takeover and faults:** which topic and field show them (C7 `rc_override`, `base_fault`)? If they can't be detected, the exception needs `approved_by` from the user; the AI can only propose it.
3. **`chassis.params.cyclonedds_config`** (still TODO): the path of the secure DDS configuration (certificates) on opt5, plus domain 0 and the network interface.
4. **`astar_planner.replan_period_s: 1.0`.** Otherwise `path_timeout_s` 2.5 ends every goal; noted in phase 1.
5. **Go2 model:** the official DAE (BSD-3) converted to STL or GLB, ≤ 4 MiB.
6. **`max_angular`** is the Tracer's value; measure it on the Go2.
7. **What counts as passing:** "zero changes to shared code", or are agreed infrastructure changes allowed (dora main, multi-node driver blocks)? Agree with the user before the AI generates the kit.

## 5. State of opt5 (checked 2026-11-26)

- **System:** Ubuntu 22.04.5, aarch64, 8 cores, 15 GB, glibc 2.35 (same as the Orin).
- **Network:** the wired ports are both down right now, so the Go2 is not connected. Wi-Fi is 192.168.1.209.
- **DORA_NAV:**
  - `~/nvme/DORA_NAV`, branch `feature/viz-costmap` @ `ef8ebe9`, built: 28 binaries in `build/`. This is the copy the other session prepared; see `~/dora-lab/README_opt5.md`.
  - `feature/go2-kit` was created from the latest `feature/robot-kit` in this sync. Phase 2 commits go **only** on `feature/go2-kit` on opt5. The Orin no longer commits to this line.
  - The worktree is listed in §8 of this file.
- **`~/dora-lab`** mirrors the Orin: env.sh, the venv with dora 1.1.0, deps/install/dora. dora main is **not built yet**.
- **Studio binaries:**
  - The bridge is at `~/nvme/dora-lab/opt/nav-bridge/dorobot-nav-bridge`.
  - This sync copied the L2 binaries from the Orin: `~/nvme/dora-lab/tmp/nav-bridge-target/release/{dorobot-nav-bridge,examples/dviz_probe,examples/dviz_cmd}`. This is the `STUDIO_BRIDGE_DIR` default.
- **Go2 material:** `~/Public/go2_project/`, containing DDDMR, go2_ws (which has `unitree_api` and `unitree_go`), and the deployment docs.
- **Studio (user, 2026-11-26):**
  - The **Studio GUI stays on epyc** (`ssh demo@epyc`; the dviz clone is at `~/Public/dorobot-studio-dviz`, branch `feat/dviz-robot-profile` @ `03d0c37`). It is on the same LAN as the Go2/opt5.
  - For live use, epyc's Studio connects to the bridge on opt5 at `tcp/<opt5 LAN address>:7450`.
  - The bridge serves the model by sha from the profile (`robot_id: go2`), so Studio needs no Go2-specific code.
  - The `dviz_probe` / `dviz_cmd` copied to opt5 are only for local L2 (7452).
  - **epyc rules:** take a root screenshot first to see the current state. While the user is present, **never drive the mouse or keyboard** (xdotool). Launching Studio and taking screenshots are fine.
- **Map:** `~/nvme/tracer_slam/maps/garage_20261121`. But `sites/garage_20261121/site.yaml` writes `/home/nvidia/...` paths, so L2 on opt5 needs **a site for opt5**, e.g. `sites/garage_20261121_opt5/` with the paths changed. Don't touch the Orin's site.
- **Service:** `superlio-loc.service` (user unit, profile `tracer_opi`) is running. The user says to leave it alone, and to ask first before stopping it to run the Dora stack.
- **No `vcan0` yet.** L1 needs sudo once, to create it with the three commands in `tools/conformance/README.md`. Ask the user how to get sudo on opt5. **Never print any password file.**

## 5a. Small fixes for opt5 to do first

The pre-phase-2 fixes (P1–P8, commits `ccccfef`…`12dee9f`, including selftest B12) have passed review. The reviewer left these Minor items; fold them in on opt5 before calibrating:

1. **`GEN_REF` boundary.** `chassis_suite.py:51` still misses `gen` followed by a space, `:` or `,` (e.g. `"../gen --x"`, `"../gen:/opt"`). Change it to `(?<![A-Za-z0-9_.-])gen(?![A-Za-z0-9_.-])`. This keeps every case in the existing tests and catches those three as well.
2. **P5 signal handling.** `stop_signals.ignored()` drops a signal instead of deferring it. There is also a window in `__enter__`: if a signal arrives while `before` is being read, SIG_IGN is captured as the "original" handler, and the rest of that run can only be stopped with SIGKILL. Fix: record the signal instead of ignoring it, and raise KeyboardInterrupt in `__exit__` when no exception is already in flight. Reviewer probe: `scratchpad/rev2/probe_enter.py` (on the Orin).
3. **`README.md:48`** still says "清理照样做完" with no caveat. Add the "a few bytecodes" note that the `run.py` docstring already has.
4. **The "Exit 2" list in `live.py:27-34`** is missing two cases: a non-EnvError internal error after arm, estop or release was sent; and the same for goal after `_due` has been cleared.
5. **`ROBOT_KIT.md`:** add one line saying the guard compares numbers as well. With `real_link` containing `dds_domain: 0`, any bare `0` in a node's env or args (e.g. `RUST_BACKTRACE: 0`) is refused. This affects the Go2 directly.
6. **`_check_golden(repo, golden)` ignores `golden`** (`static_checks.py:146`) and always runs the Tracer golden. This must be fixed before a second robot gets `tests/golden/<robot>/`.
7. (Optional) **`docs/CHASSIS_CONTRACT.md:15`:** state the rule "never move forward on a reverse command" (C3 already checks it).

## 6. Suggested order of the first steps

1. **Calibrate (Tracer kit).** On opt5, run L0, then L1 (with `vcan0`), then L2 (with the opt5 site), then `run.py selftest`. This checks that the suite's timing margins also hold on the RK3588. If the 3 consecutive runs are not stable, investigate before touching the Go2.
2. **Build dora main** in its own directory with its own venv. Don't overwrite `~/dora-lab/.venv`. Write a ROS2 smoke test:
   - from a Dora node, publish `geometry_msgs/Twist` on domain 77 over `lo`;
   - receive it with `ros2 topic echo`;
   - send the other way as well.

   Also confirm whether the main daemon accepts the C++ nodes built against 1.1.0 (sim2d, astar, rpp, cmd_gate, goal_resume). If it doesn't, rebuild DORA_NAV against main into a separate build directory.
3. Use the brainstorming / writing-plans process to write the **phase-2 design** and **plan** with the user, settling the open questions in §4.
4. Run the AI agent that generates the kit, then L0–L2, the review, and the record of manual fixes.
5. **Generalise the bringup scripts,** then **L4 on the Go2**. Every step that moves the robot needs the user to say go.

## 7. Rules (carried over from the Orin and adapted for opt5)

- **Motion:**
  - The robot moves only after the user explicitly says "go" for that move.
  - Keep moves short and slow, do a preflight check first, and finish with zero speed or a disarm.
  - For a legged robot, estop means **stop walking and stand still**, not cutting the motors.
- **Ask first:** before connecting to or switching modes on the Go2, before stopping `superlio-loc`, and before changing system configuration.
- **Never print credentials:** `~/go2.txt`, password files, certificate private keys.
- **Commits:**
  - Identity: `git -c user.name=bobd988 -c user.email=dingxinmin.bob@gmail.com commit`, with the trailer `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
  - Commits, merges and pushes need the user's agreement. Commits to the feature branch while doing approved work are fine.
  - Don't push.
- **Docs language:** answer the user in zh-CN. Docs are in Chinese, same style as `docs/`.
- **Process hygiene:** never use `pgrep -f` / `pkill -f` with a pattern that also matches your own command line.
- **Conformance runs:** test dataflow names start with `conf-`. Use ports 7452 / 19997 / 19995. Never use 7450 / 9998, which are for the real robot.
- **Two sessions:** do not commit to the same branch from two sessions at once. That happened on the Orin on 2026-11-25.

## 8. Code sync (this handoff)

- The Orin's `feature/robot-kit` head (see the git log), plus this file, reached opt5 as a git bundle at `~/nvme/dora-lab/tmp/robot_kit_20261126.bundle`.
- `feature/robot-kit` on opt5 was updated to that head.
- `feature/go2-kit` was created from it.
- The worktree is at `~/nvme/dora-lab/tmp/DORA_NAV-go2`. Work there; `~/nvme/DORA_NAV` stays as it is (ef8ebe9, built).
