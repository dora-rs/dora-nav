// Tests of contracts/cpp/include/dora_nav/chassis_contract.hpp (no gtest: robot packages copy the header and run the
// same kind of plain test without extra dependencies).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "dora_nav/chassis_contract.hpp"

using namespace dora_nav::chassis;

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::fprintf(stderr, "%s:%d: CHECK(%s)\n", __FILE__, __LINE__, #cond); \
      ++failures;                                                      \
    }                                                                  \
  } while (0)

static std::optional<Twist> cmd(const char* s) { return parseCmdVel(s, std::strlen(s)); }
static std::optional<bool> arm(const char* s) { return parseArm(s, std::strlen(s)); }
static bool estop(const char* s, bool* ok = nullptr) { return parseEstop(s, std::strlen(s), ok); }
static bool near(double a, double b) { return std::fabs(a - b) < 1e-9; }

int main() {
  CHECK(kContractMajor == 1 && kContractMinor == 3);   // contracts/versions.yaml chassis_contract

  auto c = cmd(R"({"linear":{"x":0.2,"y":0,"z":0},"angular":{"x":0,"y":0,"z":-0.5}})");
  CHECK(c && near(c->v, 0.2) && near(c->w, -0.5));
  c = cmd(R"({"linear":{"x":0.1}})");                     // missing fields are 0
  CHECK(c && near(c->v, 0.1) && near(c->w, 0.0));
  c = cmd("{}");
  CHECK(c && c->v == 0.0 && c->w == 0.0);
  CHECK(!cmd(R"({"linear":{"x":"fast"}})"));             // not a number: ignored
  CHECK(!cmd(R"({"linear":5})"));
  CHECK(!cmd("[1,2]") && !cmd("not json") && !parseCmdVel(nullptr, 0));

  CHECK(arm(R"({"arm":true})") == std::optional<bool>(true));
  CHECK(arm(R"({"arm":false})") == std::optional<bool>(false));
  CHECK(!arm(R"({"arm":1})") && !arm("{}") && !arm("x") && !parseArm(nullptr, 0));

  bool ok = true;
  CHECK(estop(R"({"estop":false})", &ok) == false && ok);
  CHECK(estop(R"({"estop":true})", &ok) == true && ok);
  for (const char* bad : {"", "x", "[]", "{}", R"({"estop":0})", R"({"estop":"false"})"}) {
    ok = true;
    CHECK(estop(bad, &ok) == true && !ok);               // a malformed e-stop is an e-stop
  }
  CHECK(parseEstop(nullptr, 0) == true);

  // Ackermann: wheelbase 0.6, max steer 0.3, max_v 0.3, max_reverse 0.2
  auto a = ackermannCommand(0.2, 0.1, 0.6, 0.3, 0.3, 0.2);
  CHECK(near(a.v, 0.2) && near(a.steer, std::atan(0.6 * 0.1 / 0.2)));
  a = ackermannCommand(0.2, 5.0, 0.6, 0.3, 0.3, 0.2);    // steer capped (C3.steer_capped)
  CHECK(near(a.steer, 0.3));
  a = ackermannCommand(-0.2, 0.1, 0.6, 0.3, 0.3, 0.2);   // reversing keeps the curvature w / v
  CHECK(near(a.v, -0.2) && near(a.steer, std::atan(0.6 * 0.1 / -0.2)));
  a = ackermannCommand(-1.0, 0.0, 0.6, 0.3, 0.3, 0.2);   // reverse cap (C3.cmd_capped_neg)
  CHECK(near(a.v, -0.2));
  a = ackermannCommand(1.0, 0.0, 0.6, 0.3, 0.3, 0.0);
  CHECK(near(a.v, 0.3));
  a = ackermannCommand(0.0, 0.2, 0.6, 0.3, 0.3, 0.2);    // no turning in place (C3.no_turn_in_place)
  CHECK(a.v == 0.0 && a.steer == 0.0);
  a = ackermannCommand(-0.5, 0.1, 0.6, 0.3, 0.3, 0.0);   // max_reverse 0: never forwards
  CHECK(a.v == 0.0);
  a = ackermannCommand(NAN, 0.1, 0.6, 0.3, 0.3, 0.2);
  CHECK(a.v == 0.0 && a.steer == 0.0);

  auto d = differentialCommand(0.5, -2.0, 0.2, 0.6);
  CHECK(near(d.v, 0.2) && near(d.w, -0.6));
  d = differentialCommand(-0.5, 0.1, 0.2, 0.6);           // no reverse: v 0, never forwards
  CHECK(d.v == 0.0 && near(d.w, 0.1));
  d = differentialCommand(-0.5, 0.1, 0.2, 0.6, 0.2);
  CHECK(near(d.v, -0.2));

  StateThrottle th;
  CHECK(th.due("disarmed|boot", 0.0));
  CHECK(!th.due("disarmed|boot", 0.1));
  CHECK(th.due("armed|armed", 0.12));                      // a change: at once
  CHECK(!th.due("armed|armed", 0.3));
  CHECK(th.due("armed|armed", 0.32));                      // every 0.2 s

  auto s = stateMessage(false, "boot", 12.5);
  CHECK(s["armed"] == false && s["reason"] == "boot" && s["timestamp"] == 12.5 && !s.contains("rc"));
  s = stateMessage(true, "armed", 1.0, false);
  CHECK(s["rc"] == false);

  if (failures) std::fprintf(stderr, "%d failure(s)\n", failures);
  else std::printf("chassis_contract.hpp: all checks passed\n");
  return failures ? 1 : 0;
}
