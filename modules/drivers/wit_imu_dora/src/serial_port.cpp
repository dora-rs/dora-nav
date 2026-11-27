#include "serial_port.h"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>

namespace wit {

namespace {
speed_t speedOf(int baud) {
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    default: return B0;
  }
}
}  // namespace

bool baudSupported(int baud) { return speedOf(baud) != B0; }

SerialPort::~SerialPort() { close(); }

bool SerialPort::open(const std::string& path, int baud) {
  close();
  if (!baudSupported(baud)) return false;
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) return false;
  termios t{};
  if (tcgetattr(fd_, &t) != 0) { close(); return false; }
  cfmakeraw(&t);
  t.c_cflag |= (CLOCAL | CREAD);
  t.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
  t.c_cflag |= CS8;
  t.c_cc[VMIN] = 0;
  t.c_cc[VTIME] = 0;
  cfsetispeed(&t, speedOf(baud));
  cfsetospeed(&t, speedOf(baud));
  if (tcsetattr(fd_, TCSANOW, &t) != 0) { close(); return false; }
  flushInput();
  return true;
}

void SerialPort::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

void SerialPort::flushInput() {
  if (fd_ >= 0) tcflush(fd_, TCIFLUSH);
}

bool SerialPort::writeAll(const std::vector<uint8_t>& bytes) {
  size_t done = 0;
  while (done < bytes.size()) {
    const ssize_t n = ::write(fd_, bytes.data() + done, bytes.size() - done);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) { pollfd p{fd_, POLLOUT, 0}; ::poll(&p, 1, 5); continue; }
      return false;
    }
    done += static_cast<size_t>(n);
  }
  return true;
}

bool SerialPort::readUpTo(size_t want, int timeout_ms, std::vector<uint8_t>& out) {
  out.clear();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (out.size() < want) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
    if (left <= 0) return true;
    pollfd p{fd_, POLLIN, 0};
    const int r = ::poll(&p, 1, static_cast<int>(left));
    if (r < 0) { if (errno == EINTR) continue; return false; }
    if (r == 0) return true;
    if (p.revents & (POLLERR | POLLNVAL)) return false;
    if (p.revents & POLLIN) {
      uint8_t buf[64];
      const ssize_t n = ::read(fd_, buf, sizeof buf < want - out.size() ? sizeof buf : want - out.size());
      if (n < 0) { if (errno == EAGAIN || errno == EINTR) continue; return false; }
      if (n == 0) return false;             // hang-up
      out.insert(out.end(), buf, buf + n);
    } else if (p.revents & POLLHUP) {
      return false;
    }
  }
  return true;
}

}  // namespace wit
