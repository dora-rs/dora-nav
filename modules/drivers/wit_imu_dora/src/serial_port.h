// A raw 8N1 serial port (termios) with read timeouts; used by wit::Poller.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace wit {

bool baudSupported(int baud);

class SerialPort {
 public:
  ~SerialPort();
  bool open(const std::string& path, int baud);   // false (and closed) on any error
  void close();
  bool isOpen() const { return fd_ >= 0; }
  void flushInput();
  bool writeAll(const std::vector<uint8_t>& bytes);   // false on an error (the device is gone)
  // Reads until `want` bytes arrived or `timeout_ms` passed; false on an error or hang-up (the device is gone).
  bool readUpTo(size_t want, int timeout_ms, std::vector<uint8_t>& out);

 private:
  int fd_ = -1;
};

}  // namespace wit
