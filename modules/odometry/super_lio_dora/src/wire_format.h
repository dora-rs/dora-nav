// super_lio_dora wire formats (DORA_NAV conventions):
//   in : MID360 point cloud  [u32 seq][4 pad][f64 stamp s][u8 lidar_id][3 pad] + N x 24 bytes
//        (f32 x, y, z, intensity; u32 offset ns from stamp; u8 tag; u8 line; 2 pad)
//        IMU JSON            {"header":{"timestamp"}, "linear_acceleration":{x,y,z} (g), "angular_velocity":{x,y,z}}
//   out: Odometry JSON       {"header":{timestamp,seq,frame_id,child_frame_id}, "pose":{position,orientation},
//                             "twist":{linear,angular}}
//        XYZI point cloud    [f64 stamp][u32 N][N x f32 (x, y, z, intensity)]
#ifndef SUPER_LIO_DORA_WIRE_FORMAT_H_
#define SUPER_LIO_DORA_WIRE_FORMAT_H_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "basic/alias.h"
#include "common/ds.h"

namespace super_lio_dora {

struct Mid360Point {
  float x, y, z, intensity;
  uint32_t offset_ns;
  uint8_t tag, line;
};

// False when the buffer is shorter than the 20-byte header or not header + N * 24 bytes.
bool parseMid360(const char* data, size_t len, double& stamp, std::vector<Mid360Point>& pts);

// Mirrors Super-LIO ROSWrapper::livoxHandler: frames with < 10 points are rejected; every filter_rate-th point
// (from index 0) is kept if its tag is 0x10/0x00 (tag & 0x30) and blind2 < d^2 < maxrange2; point time is
// offset_ns * 1e-9; start_time = stamp, end_time = stamp + time of the last kept point.
bool toLidarData(double stamp, const std::vector<Mid360Point>& pts, int filter_rate, double blind2,
                 double maxrange2, LI2Sup::LidarData& out);

// IMU acceleration is passed through untouched (Mid-360: g); false on malformed JSON / missing fields.
bool parseImuJson(const char* data, size_t len, LI2Sup::IMUData& out);

std::string odomToJson(double stamp, uint32_t seq, const Eigen::Vector3d& p, const Eigen::Quaterniond& q,
                       const Eigen::Vector3d& v_lin, const Eigen::Vector3d& v_ang, const char* frame_id,
                       const char* child_frame_id);

std::vector<char> cloudToXyzi(double stamp, const BASIC::CloudPtr& pc);

}  // namespace super_lio_dora

#endif  // SUPER_LIO_DORA_WIRE_FORMAT_H_
