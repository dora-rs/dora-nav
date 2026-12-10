// execution_v2.hpp compiled as C++20: C++20 targets include it (super_lio_dora_node), and nlohmann_json 3.11 (Ubuntu
// 24.04) changes its comparison operators under C++20, so `std::string != json` stops compiling there. Plain test, no
// gtest, like test_chassis_contract_hpp.cpp.
#include <cstdio>
#include <stdexcept>
#include <string>

#include "dora_nav/execution_v2.hpp"

using dora_nav::execution_v2::Json;
using dora_nav::execution_v2::semantic;

static_assert(__cplusplus >= 202002L, "this test must be compiled as C++20");

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      std::fprintf(stderr, "%s:%d: CHECK(%s)\n", __FILE__, __LINE__, #cond); \
      ++failures;                                                      \
    }                                                                  \
  } while (0)

// "" when semantic() accepts v, else the invalid_argument message ("other: ..." for any other exception).
static std::string rejection(const char* kind, const Json& v) {
  try {
    semantic(kind, v);
    return "";
  } catch (const std::invalid_argument& e) {
    return e.what();
  } catch (const std::exception& e) {
    return std::string("other: ") + e.what();
  }
}

static Json retire_ack(const Json& request_goal, const Json& receipt_goal) {
  return {{"request", {{"kind", "retire"}, {"backend_goal_id", request_goal}}},
          {"receipt", {{"retired", true}, {"backend_goal_id", receipt_goal}}}};
}

int main() {
  CHECK(rejection("FenceAck", retire_ack("goal-1", "goal-1")) == "");
  CHECK(rejection("FenceAck", retire_ack("goal-1", "goal-2")) == "retire receipt");
  CHECK(rejection("FenceAck", retire_ack(7, "7")) == "retire receipt");  // a non-string request id never matches

  Json no_receipt_id = retire_ack("goal-1", "goal-1");
  no_receipt_id["receipt"].erase("backend_goal_id");
  CHECK(rejection("FenceAck", no_receipt_id) == "retire receipt");

  Json not_retired = retire_ack("goal-1", "goal-1");
  not_retired["receipt"]["retired"] = false;
  CHECK(rejection("FenceAck", not_retired) == "retire receipt");

  CHECK(rejection("FenceContext", Json{{"ack", retire_ack("goal-1", "goal-2")}}) == "retire receipt");

  if (failures) std::fprintf(stderr, "%d failure(s)\n", failures);
  else std::printf("execution_v2.hpp (C++20): all checks passed\n");
  return failures ? 1 : 0;
}
