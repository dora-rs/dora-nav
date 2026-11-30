"""The hardware link of the @DRIVER@ adapter: TODO -- the base's protocol. Scaffolded by Dora Nav
tools/conformance/new_kit.py --package; until it is written, open() raises and the node exits 2
(robots/_drivers/@DRIVER@.yaml stays implemented: false).

The only part that knows the base's protocol. The core (core.py) decides; the link opens the connection, decodes what
the base reports into BaseStatus and encodes the core's Outs. Keep contract decisions (arming, timeouts) out of it,
and test-only behaviour too. What to write (from the vendor's protocol document, never guessed):
  open   connect to `port` (a SocketCAN interface, a serial device, a socket, ...), non-blocking;
  poll   decode every frame the base sent: base.heard_t = t on each; base.control_mode (its raw mode code),
         base.command_mode (the base takes motion commands now), base.rc (True while the remote control has taken
         over; leave None if the base cannot tell), base.fault (0 = none), base.battery_v (if reported);
  send   Out kind "motion" -> the base's motion command: v (m/s) and x (@X_MEANING@), converted to the base's units and
         angle definition here; enable False is a stop frame of the stop sequence. Kind "mode" -> command mode
         (command True) or standby;
  close  release the connection.
Reference: Dora Nav's tools/conformance/selftest/minimal_ackermann_driver.py (a made-up CAN test protocol) and the
hunter-se-dora-node package's client/ (AgileX CAN V2)."""


class Link:
    def open(self, port):
        """Connect to port (chassis.params.port; the conformance kit binds it to the double's, e.g. vcan0). OSError or
        ValueError on failure: the node exits 2."""
        raise ValueError("TODO: implement the hardware link in @PYPKG@/link.py (no protocol yet)")

    def poll(self, base, t):
        """Non-blocking: read everything the base sent since the last call and update base."""

    def send(self, out):
        """Send one Out; False if it could not be sent."""
        return False

    def close(self):
        pass
