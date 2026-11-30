// Tests of the @DRIVER@ contract logic (no dora, no hardware, no gtest): scaffolded by Dora Nav
// tools/conformance/new_kit.py. Add tests for the link's encoding and decoding next to these. The full contract is
// checked by Dora Nav's conformance L1 against the double (tools/conformance/run.py check --level 1).
#include <cmath>
#include <cstdio>

#include "@DRIVER@_core.h"

using namespace @NS@;

static int failures = 0;
#define CHECK(cond)                                                          \
  do {                                                                       \
    if (!(cond)) {                                                           \
      std::fprintf(stderr, "%s:%d: CHECK(%s)\n", __FILE__, __LINE__, #cond); \
      ++failures;                                                            \
    }                                                                        \
  } while (0)

static Params params() {
  nlohmann::json j{{"port", "vcan0"}, {"max_v", 0.3}, {"min_battery_v", 22.0}};
  if (kAckermann) {
    j["max_reverse"] = 0.2;
    j["wheelbase"] = 0.6;
    j["max_steering_angle"] = 0.3;
  } else {
    j["max_w"] = 0.6;
  }
  return paramsFromJson(j);
}

static void hear(Core& c, double t, double battery = 26.0) {
  auto& b = c.base();
  b.heard_t = t;
  b.control_mode = 1;
  b.command_mode = true;
  b.rc = false;
  b.fault = 0;
  b.battery_v = battery;
}

int main() {
  {  // boots disarmed; arm refused without a base report; state at once
    Core c(params());
    std::optional<nlohmann::json> st;
    CHECK(c.tick(0.0, &st).empty());
    CHECK(st && (*st)["armed"] == false && (*st)["reason"] == "boot" && !st->contains("rc"));
    CHECK(c.onArm(0.0, true).empty() && c.reason() == "arm_refused:no_base_state");
  }
  {  // arm, command, timeout, disarm -> zeros then standby
    Core c(params());
    hear(c, 0.0);
    auto outs = c.onArm(0.01, true);
    CHECK(c.mode() == "armed" && outs.size() == 1 && outs[0].kind == Out::kMode && outs[0].command);
    c.onCmdVel(0.02, 0.2, 0.1);
    hear(c, 0.02);
    outs = c.tick(0.04, nullptr);
    CHECK(outs.size() == 1 && outs[0].kind == Out::kMotion && outs[0].enable && std::fabs(outs[0].v - 0.2) < 1e-9);
    hear(c, 0.6);
    outs = c.tick(0.6, nullptr);                         // cmd_vel 0.58 s old: zero
    CHECK(outs.size() == 1 && outs[0].v == 0.0 && outs[0].x == 0.0);
    c.onArm(0.6, false);
    CHECK(c.mode() == "stopping" && c.reason() == "disarm");
    outs = c.tick(0.62, nullptr);
    CHECK(outs.size() == 1 && outs[0].kind == Out::kMotion && !outs[0].enable && outs[0].v == 0.0);
    outs = c.tick(1.11, nullptr);                        // stop_hold_s 0.5 over: standby
    CHECK(outs.size() == 1 && outs[0].kind == Out::kMode && !outs[0].command && c.mode() == "disarmed");
    CHECK(c.tick(1.2, nullptr).empty());                 // silence
  }
  {  // speed caps
    Core c(params());
    const Out o = c.convert(5.0, 0.0);
    CHECK(std::fabs(o.v - 0.3) < 1e-9);
    const Out r = c.convert(-5.0, 0.0);
    CHECK(kAckermann ? std::fabs(r.v + 0.2) < 1e-9 : r.v == 0.0);
    if (kAckermann) {
      CHECK(std::fabs(c.convert(0.2, 9.0).x - 0.3) < 1e-9);     // steer capped
      const Out z = c.convert(0.0, 0.2);                        // no turning in place
      CHECK(z.v == 0.0 && z.x == 0.0);
    }
  }
  {  // estop: stops, refuses arm while on; a release keeps it disarmed
    Core c(params());
    hear(c, 0.0);
    c.onArm(0.0, true);
    c.onEstop(0.1, true);
    CHECK(c.mode() == "stopping" && c.reason() == "estop");
    c.onEstop(0.2, false);
    hear(c, 0.7);
    c.tick(0.7, nullptr);
    CHECK(c.mode() == "disarmed");
    c.onEstop(0.8, true);
    CHECK(c.onArm(0.8, true).empty() && c.reason() == "arm_refused:estop");
  }
  {  // base-side events: rc, fault, silent; refusals for rc, fault, low battery
    Core c(params());
    hear(c, 0.0);
    c.onArm(0.0, true);
    c.base().rc = true;
    c.tick(0.02, nullptr);
    CHECK(c.mode() == "stopping" && c.reason() == "rc_override");
    Core d(params());
    hear(d, 0.0);
    d.onArm(0.0, true);
    d.tick(1.5, nullptr);
    CHECK(d.mode() == "stopping" && d.reason() == "base_silent");
    Core e(params());
    hear(e, 0.0);
    e.base().rc = true;
    CHECK(e.onArm(0.0, true).empty() && e.reason() == "arm_refused:rc_mode");
    hear(e, 0.0);
    e.base().fault = 3;
    CHECK(e.onArm(0.0, true).empty() && e.reason() == "arm_refused:base_fault");
    hear(e, 0.0, 20.0);
    CHECK(e.onArm(0.0, true).empty() && e.reason() == "arm_refused:low_battery");
  }
  {  // upstream lost and shutdown
    Core c(params());
    hear(c, 0.0);
    c.onArm(0.0, true);
    c.onUpstreamLost(0.1);
    CHECK(c.mode() == "stopping" && c.reason() == "upstream_lost");
    Core d(params());
    hear(d, 0.0);
    d.onArm(0.0, true);
    CHECK(d.onStop(0.1) && d.reason() == "shutdown");
    CHECK(d.finalOuts(0.2).size() == 4 && d.mode() == "disarmed");
    Core e(params());
    CHECK(!e.onStop(0.0) && e.finalOuts(0.0).empty());   // disarmed: nothing to stop
  }
  {  // state cadence: every change at once, else every 0.2 s; rc once the base tells
    Core c(params());
    std::optional<nlohmann::json> st;
    c.tick(0.0, &st);
    st.reset();
    c.tick(0.1, &st);
    CHECK(!st);
    c.tick(0.21, &st);
    CHECK(st.has_value());
    st.reset();
    hear(c, 0.22);
    c.tick(0.22, &st);
    CHECK(st && (*st)["rc"] == false && (*st)["battery_v"] == 26.0 && (*st)["error_code"] == 0);
  }
  {  // a config out of the contract's bounds is refused
    bool threw = false;
    try {
      paramsFromJson({{"port", "x"}, {"max_v", 0.3}, {"max_reverse", 0.2}, {"wheelbase", 0.6},
                      {"max_steering_angle", 0.3}, {"max_w", 0.6}, {"cmd_timeout_s", 0.8}});
    } catch (const std::exception&) {
      threw = true;
    }
    CHECK(threw);
  }
  if (failures) std::fprintf(stderr, "%d failure(s)\n", failures);
  else std::printf("@DRIVER@_core: all checks passed\n");
  return failures ? 1 : 0;
}
