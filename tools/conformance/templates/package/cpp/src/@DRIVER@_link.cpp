// @DRIVER@_link: TODO -- the base's protocol. Scaffolded by Dora Nav tools/conformance/new_kit.py; until this file is
// written, open() fails and the node exits 2 (robots/_drivers/@DRIVER@.yaml stays implemented: false).
//
// What to write (from the vendor's protocol document, never guessed):
//   open   connect to `port` (a SocketCAN interface, a serial device, a socket, ...), non-blocking;
//   poll   decode every frame the base sent: set base.heard_t = t on each; base.control_mode (its raw mode code),
//          base.command_mode (the base takes motion commands now), base.rc (true while the remote control has taken
//          over; leave nullopt if the base cannot tell), base.fault (0 = none), base.battery_v (if reported);
//   send   Out::kMotion -> the base's motion command: v (m/s) and x (@X_MEANING@), converted to the base's units and
//          angle definition here; enable false is a stop frame of the stop sequence. Out::kMode -> command mode (true)
//          or standby (false);
//   close  release the connection.
// Reference: the demo package's link on the made-up ref_ackermann test protocol (Dora Nav docs/INTEGRATION.md
// section 9) and Dora Nav's modules/chassis/tracer_dora_node (AgileX CAN).
#include "@DRIVER@_link.h"

namespace @NS@ {

bool Link::open(const std::string& port, std::string* err) {
  (void)port;
  if (err != nullptr) *err = "TODO: implement the hardware link in src/@DRIVER@_link.cpp (no protocol yet)";
  return false;
}

void Link::poll(BaseStatus& base, double t) {
  (void)base;
  (void)t;
}

bool Link::send(const Out& out) {
  (void)out;
  return false;
}

void Link::close() { fd_ = -1; }

}  // namespace @NS@
