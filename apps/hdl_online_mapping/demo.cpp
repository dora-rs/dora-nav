#include "hdl_graph_slam_dora/binary_serialization.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <nlohmann/json.hpp>
#include <random>
#include <set>
#include <string_view>

extern "C" {
#include "node_api.h"
}

namespace {
using namespace hdl_graph_slam_dora;
using Json = nlohmann::json;
constexpr int frames = 31;

void send(void *context, std::string_view port, const char *data, size_t size) {
    if (dora_send_output(context, port.data(), port.size(), data, size))
        throw std::runtime_error("send failed on " + std::string(port));
}

void scan(void *context, int index) {
    const double stamp = 10 + index * 0.1;
    const double yaw = index * 0.006;
    const double x = index * 0.1;
    // Coincident, level IMU. Only orientation and inertial readings go over imu.
    Json imu = {{"header", {{"timestamp", stamp}}},
                {"angular_velocity", {{"x", 0}, {"y", 0}, {"z", 0.06}}},
                {"linear_acceleration", {{"x", 0}, {"y", 0}, {"z", 9.80665}}},
                {"orientation", {{"w", std::cos(yaw / 2)}, {"x", 0}, {"y", 0}, {"z", std::sin(yaw / 2)}}}};
    const auto bytes = imu.dump();
    send(context, "imu", bytes.data(), bytes.size());

    // Regenerate the same asymmetric field of landmarks. Crop to range,
    // then express the visible points in the moving sensor frame.
    std::mt19937 rng(20);
    std::uniform_real_distribution<double> unit(0, 1);
    Cloud local;
    for (int i = 0; i < 7500; ++i) {
        const double dx = 14 * unit(rng) - 5 - x;
        const double dy = 9 * unit(rng) - 4;
        const double dz = 4 * unit(rng) - 1;
        if (dx * dx + dy * dy + dz * dz > 25) continue;
        pcl::PointXYZI point;
        point.x = std::cos(yaw) * dx + std::sin(yaw) * dy;
        point.y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
        point.z = dz;
        point.intensity = i % 255;
        local.push_back(point);
    }
    const auto packet = serializeCloud(local, stamp);
    send(context, "pointcloud", packet.data(), packet.size());
}

bool run(void *context) {
    int sent = 0, statuses = 0, poses = 0;
    std::set<double> snapshots;
    Json status;
    while (true) {
        std::unique_ptr<void, decltype(&free_dora_event)> event(dora_next_event(context), free_dora_event);
        if (!event || read_dora_event_type(event.get()) == DoraEventType_Stop) return false;
        if (read_dora_event_type(event.get()) != DoraEventType_Input) continue;
        char *id, *data;
        size_t id_len, len;
        read_dora_input_id(event.get(), &id, &id_len);
        const std::string_view port(id, id_len);
        if (port == "tick") {
            if (sent < frames && statuses == sent && poses == sent) scan(context, sent++);
            continue;
        }
        read_dora_input_data(event.get(), &data, &len);
        if (port == "map") {
            double stamp = 0;
            const char *error;
            const auto map = parsePointCloudBinary(data, len, stamp, 2000000, error);
            if (!map) throw std::runtime_error(error);
            snapshots.insert(stamp);
            const auto bounds = std::minmax_element(map->begin(), map->end(),
                                                    [](const auto &a, const auto &b) { return a.x < b.x; });
            std::cout << "snapshot t=" << stamp << " points=" << map->size() << " x=[" << bounds.first->x
                      << "," << bounds.second->x << "]" << std::endl;
        } else if (port == "pose") {
            const auto pose = Json::parse(data, data + len);
            ++poses;
            std::cout << "position " << pose.at("pose").at("position") << std::endl;
        } else if (port == "status") {
            status = Json::parse(data, data + len);
            ++statuses;
            std::cout << "frame=" << statuses << " " << status << std::endl;
            if (!status.at("pose_valid").get<bool>()) return false;
        }
        if (statuses == frames && poses == frames && snapshots.size() >= 2 &&
            status.at("map").at("version") == snapshots.size() &&
            snapshots.count(status.at("map").at("timestamp").get<double>())) {
            return status.at("map_quality") == "good" && status.at("imu").at("optimized_edges") > 0;
        }
    }
}
} // namespace

int main() {
    try {
        std::unique_ptr<void, decltype(&free_dora_context)> context(init_dora_context_from_env(),
                                                                    free_dora_context);
        return context && run(context.get()) ? 0 : 1;
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
