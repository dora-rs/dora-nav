// The chassis state message (docs/CHASSIS_CONTRACT.md, output state) from one TracerCore tick.
//   {"timestamp","mode","armed","estop","reason","control_mode","vehicle_state","error_code","battery_v"[,"rc"]}
// rc (contract v1, optional, vehicle-neutral): true while the remote control has taken over (control_mode 3). Left
// out while the base has not reported a control mode yet (control_mode -1): the node cannot tell.
#pragma once

#include <nlohmann/json.hpp>

#include "tracer_core.h"

namespace tracer_dora {

inline nlohmann::json stateMessage(const TracerCore::Tick& k, double wall_t) {
  nlohmann::json j{{"timestamp", wall_t}, {"mode", k.mode}, {"armed", k.armed}, {"estop", k.estop}, {"reason", k.reason},
                   {"control_mode", k.base.control_mode}, {"vehicle_state", k.base.vehicle_state},
                   {"error_code", k.base.error_code}, {"battery_v", k.base.battery_v}};
  if (k.base.control_mode >= 0) j["rc"] = rcTakeover(k.base);
  return j;
}

}  // namespace tracer_dora
