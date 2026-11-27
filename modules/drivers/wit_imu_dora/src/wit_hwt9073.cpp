#include "wit_hwt9073.h"

#include <cmath>
#include <stdexcept>

#include "serial_port.h"

namespace wit {

ImuSample fromRegisters(const std::vector<int16_t>& regs, double t) {
  if (regs.size() < kRegisterCount) throw std::invalid_argument("wit::fromRegisters: expected 6 registers");
  ImuSample s;
  s.t = t;
  for (int i = 0; i < 3; ++i) {
    s.acc[i] = regs[i] / 32768.0 * kAccFullScaleG;
    s.gyr[i] = regs[3 + i] / 32768.0 * kGyroFullScaleDps * M_PI / 180.0;
  }
  return s;
}

std::string imuToJson(const ImuSample& s, uint64_t seq, const std::string& frame_id) {
  nlohmann::json j;
  j["header"] = {{"timestamp", s.t}, {"seq", seq}, {"frame_id", frame_id}};
  j["linear_acceleration"] = {{"x", s.acc[0]}, {"y", s.acc[1]}, {"z", s.acc[2]}};
  j["angular_velocity"] = {{"x", s.gyr[0]}, {"y", s.gyr[1]}, {"z", s.gyr[2]}};
  return j.dump();
}

Config loadConfig(const nlohmann::json& j) {
  Config c;
  if (!j.contains("port") || !j["port"].is_string() || j["port"].get<std::string>().empty())
    throw std::runtime_error("port: missing (the robot profile's sensors.imu.params.port)");
  c.port = j["port"].get<std::string>();
  c.baud = j.value("baud", c.baud);
  c.slave_id = j.value("slave_id", c.slave_id);
  c.timeout_ms = j.value("timeout_ms", c.timeout_ms);
  c.frame_id = j.value("frame_id", c.frame_id);
  if (!baudSupported(c.baud)) throw std::runtime_error("baud: unsupported rate " + std::to_string(c.baud));
  if (c.slave_id < 1 || c.slave_id > 247) throw std::runtime_error("slave_id: expected 1..247");
  if (c.timeout_ms < 1) throw std::runtime_error("timeout_ms: expected >= 1");
  return c;
}

}  // namespace wit
