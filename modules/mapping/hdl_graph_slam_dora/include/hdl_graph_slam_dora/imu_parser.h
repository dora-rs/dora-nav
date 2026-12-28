#pragma once
#include <Eigen/Geometry>
#include <boost/optional.hpp>
#include <nlohmann/json.hpp>
#include <deque>

namespace hdl_graph_slam_dora {
struct ImuData {
    double timestamp;
    Eigen::Vector3d linear_acceleration;
    Eigen::Vector3d angular_velocity;
    boost::optional<Eigen::Quaterniond> orientation;
};

class ImuBuffer {
public:
    double offset = 0;
    double scale = 9.80665;
    size_t received = 0, rejected = 0;
    const char *last_input = "none";

    void push(const char *data, size_t len);
    const ImuData *nearest(double stamp) const;

private:
    std::deque<ImuData> samples_;
};
} // namespace hdl_graph_slam_dora
