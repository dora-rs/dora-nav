// The estop input (docs/CHASSIS_CONTRACT.md, inputs): {"estop": bool}. A message that is not exactly that counts as an
// e-stop: a broken e-stop must stop the robot, never be dropped.
#pragma once

#include <cstddef>

#include <nlohmann/json.hpp>

namespace tracer_dora {

// {"estop": <bool>} -> that bool. Empty, not JSON, not an object, no "estop" key or a non-boolean value -> true, and
// *well_formed (if given) is set to false.
inline bool estopFromMessage(const char* data, std::size_t len, bool* well_formed = nullptr) {
  bool ok = false, on = true;
  if (data != nullptr && len > 0) {
    const nlohmann::json j = nlohmann::json::parse(data, data + len, nullptr, /*allow_exceptions=*/false);
    if (!j.is_discarded() && j.is_object()) {
      const auto it = j.find("estop");
      if (it != j.end() && it->is_boolean()) { ok = true; on = it->get<bool>(); }
    }
  }
  if (well_formed != nullptr) *well_formed = ok;
  return on;
}

}  // namespace tracer_dora
