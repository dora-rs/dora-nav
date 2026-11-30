// @DRIVER@_link -- the hardware link of the @DRIVER@ adapter: the only part that knows the base's protocol. The core
// (@DRIVER@_core.h) decides; the link opens the connection, decodes what the base reports into BaseStatus and encodes
// the core's Outs. Keep it free of contract decisions (no arming, no timeouts here) and of test-only behaviour.
#pragma once

#include <string>

#include "@DRIVER@_core.h"

namespace @NS@ {

class Link {
 public:
  Link() = default;
  Link(const Link&) = delete;
  Link& operator=(const Link&) = delete;
  ~Link() { close(); }

  // Open the connection named by the config's port (chassis.params.port; the conformance kit binds it to the
  // double's, e.g. vcan0). false with *err on failure: the node exits 2.
  bool open(const std::string& port, std::string* err);
  // Non-blocking: read everything the base sent since the last call and update base (heard_t = t on every frame).
  void poll(BaseStatus& base, double t);
  // Send one Out (motion or mode); false if it could not be sent (the node counts and logs it).
  bool send(const Out& out);
  void close();

 private:
  int fd_ = -1;
};

}  // namespace @NS@
