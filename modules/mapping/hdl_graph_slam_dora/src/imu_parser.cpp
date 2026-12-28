#include "hdl_graph_slam_dora/imu_parser.h"
#include <algorithm>
#include <cmath>

namespace hdl_graph_slam_dora {
namespace {
double number(const nlohmann::json &j, const char *key) {
    const auto &value = j.at(key);
    if (!value.is_number()) throw std::invalid_argument("expected number");
    return value.get<double>();
}

Eigen::Vector3d xyz(const nlohmann::json &j) { return {number(j, "x"), number(j, "y"), number(j, "z")}; }
} // namespace

void ImuBuffer::push(const char *data, size_t len) {
    ++received;
    ++rejected;
    last_input = "invalid_imu";
    if (!data || !len || len > 65536) return;
    try {
        const auto j = nlohmann::json::parse(data, data + len);
        ImuData sample;
        double raw = number(j.contains("timestamp") ? j : j.at("header"), "timestamp");
        sample.timestamp = raw + offset;
        if (raw <= 0 || !std::isfinite(sample.timestamp) || sample.timestamp <= 0) return;
        if (!samples_.empty() && sample.timestamp <= samples_.back().timestamp) {
            last_input = "imu_out_of_order";
            return;
        }
        sample.angular_velocity = xyz(j.at("angular_velocity"));
        sample.linear_acceleration = xyz(j.at("linear_acceleration")) * scale;
        if (!sample.angular_velocity.allFinite() || !sample.linear_acceleration.allFinite() ||
            !std::isfinite(sample.linear_acceleration.norm()))
            return;
        if (j.contains("orientation")) {
            last_input = "invalid_orientation";
            const auto &q = j.at("orientation");
            Eigen::Quaterniond rotation(number(q, "w"), number(q, "x"), number(q, "y"), number(q, "z"));
            if (!(rotation.norm() >= 0.99 && rotation.norm() <= 1.01)) return;
            sample.orientation = rotation.normalized();
        }
        samples_.push_back(sample);
        while (samples_.size() > 2048 || sample.timestamp - samples_.front().timestamp > 2.0)
            samples_.pop_front();
        last_input = "ok";
        --rejected;
    } catch (const nlohmann::json::exception &) {
    } catch (const std::invalid_argument &) {
    }
}

const ImuData *ImuBuffer::nearest(double stamp) const {
    auto it = std::lower_bound(samples_.begin(), samples_.end(), stamp,
                               [](const ImuData &s, double t) { return s.timestamp < t; });
    if (it != samples_.begin() &&
        (it == samples_.end() || stamp - std::prev(it)->timestamp <= it->timestamp - stamp))
        --it;
    return it != samples_.end() && std::abs(it->timestamp - stamp) < 0.2 ? &*it : nullptr;
}
} // namespace hdl_graph_slam_dora
