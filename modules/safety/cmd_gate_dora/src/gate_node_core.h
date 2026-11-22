// GateNodeCore -- what only the Dora gate node adds around GateLogic (Plan 7 design §4.5): the gate starts disarmed and
// outputs zero until an explicit arm; the e-stop also disarms (after its release the gate stays "disarmed" until armed
// again, and an arm while the e-stop is held is ignored); the goal cancel is a message (no service to wait for). tick()
// runs on the node's timer, so a status that stops arriving still times out (M3 final review I4).
#pragma once

#include <string>

#include "gate_logic.h"

namespace cmd_gate_dora {

class GateNodeCore {
 public:
  explicit GateNodeCore(GateParams p = {});
  void on_cmd(double t, double vx, double wz);
  void on_status(double t, int code);
  void on_estop(double t, bool on);
  void on_arm(double t, bool arm);
  struct Tick { Twist cmd; std::string reason; bool armed = false, estop = false, cancel = false; };
  Tick tick(double t);

 private:
  GateLogic logic_;
  bool armed_ = false, estop_ = false;
};

}  // namespace cmd_gate_dora
