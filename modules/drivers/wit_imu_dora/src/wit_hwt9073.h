// WitMotion HWT9073-485: register scaling, the node's IMU JSON and its config. Register map: WIT standard Modbus
// (AX AY AZ GX GY GZ at 0x34..0x39); see this module's README for the source and its check against the manual.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace wit {

constexpr uint16_t kFirstRegister = 0x34;   // AX
constexpr uint16_t kRegisterCount = 6;      // AX AY AZ GX GY GZ
constexpr double kAccFullScaleG = 16.0;     // raw / 32768 * 16 g
constexpr double kGyroFullScaleDps = 2000.0;  // raw / 32768 * 2000 deg/s

struct ImuSample {
  double t = 0;          // host CLOCK_REALTIME, s
  double acc[3] = {};    // g
  double gyr[3] = {};    // rad/s
};

ImuSample fromRegisters(const std::vector<int16_t>& regs, double t);

// {"header":{"timestamp","seq","frame_id"},"linear_acceleration":{x,y,z} (g),"angular_velocity":{x,y,z} (rad/s)}
std::string imuToJson(const ImuSample& s, uint64_t seq, const std::string& frame_id);

struct Config {
  std::string port;          // required (the profile's sensors.imu.params.port)
  int baud = 115200;
  int slave_id = 0x50;
  int timeout_ms = 8;
  std::string frame_id = "imu";
};

// Throws std::runtime_error on a missing / null port or an unsupported baud rate.
Config loadConfig(const nlohmann::json& j);

}  // namespace wit
