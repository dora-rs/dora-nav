extern "C" {
#include "node_api.h"
}

#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

namespace {

const std::string kPointCloudTopic = "pointcloud";
constexpr size_t kHeaderSize = sizeof(double) + sizeof(uint32_t);
constexpr size_t kPointSize = 4 * sizeof(float);
constexpr size_t kPendingLimit = 8;

struct TransformConfig {
    std::string target_frame;
    Eigen::Matrix4f lidar_to_base;
};

struct StampedCloud {
    double timestamp;
    std::vector<char> data;
};

struct StampedPose {
    double timestamp;
    Eigen::Matrix4f base_to_map;
};

Eigen::Vector3f readXYZ(const nlohmann::json& values) {
    return Eigen::Vector3f(values.at("x").get<float>(),
                           values.at("y").get<float>(),
                           values.at("z").get<float>());
}

bool loadConfig(const std::string& path, TransformConfig& config) {
    std::ifstream file(path);
    if (!file) {
        std::cerr << "[pointcloud_transform] Cannot open configuration " << path << std::endl;
        return false;
    }

    try {
        nlohmann::json json_config;
        file >> json_config;
        config.target_frame = json_config.at("target_frame").get<std::string>();
        if (config.target_frame != "base_link" && config.target_frame != "map") {
            std::cerr << "[pointcloud_transform] target_frame must be base_link or map" << std::endl;
            return false;
        }

        const nlohmann::json& extrinsic = json_config.at("lidar_to_base_link");
        const Eigen::Vector3f translation = readXYZ(extrinsic);
        const float roll = extrinsic.at("roll").get<float>();
        const float pitch = extrinsic.at("pitch").get<float>();
        const float yaw = extrinsic.at("yaw").get<float>();
        if (!translation.allFinite() || !std::isfinite(roll) ||
            !std::isfinite(pitch) || !std::isfinite(yaw)) {
            std::cerr << "[pointcloud_transform] Non-finite lidar_to_base_link extrinsic" << std::endl;
            return false;
        }

        const Eigen::AngleAxisf roll_angle(roll, Eigen::Vector3f::UnitX());
        const Eigen::AngleAxisf pitch_angle(pitch, Eigen::Vector3f::UnitY());
        const Eigen::AngleAxisf yaw_angle(yaw, Eigen::Vector3f::UnitZ());
        config.lidar_to_base = Eigen::Matrix4f::Identity();
        config.lidar_to_base.block<3, 1>(0, 3) = translation;
        config.lidar_to_base.block<3, 3>(0, 0) =
            (yaw_angle * pitch_angle * roll_angle).toRotationMatrix();
        return true;
    } catch (const std::exception& e) {
        std::cerr << "[pointcloud_transform] Invalid configuration: " << e.what() << std::endl;
        return false;
    }
}

bool parsePose(const char* data, size_t data_len, StampedPose& result) {
    if (!data || data_len == 0) {
        std::cerr << "[pointcloud_transform] Empty pose" << std::endl;
        return false;
    }

    try {
        const nlohmann::json message = nlohmann::json::parse(std::string(data, data_len));
        const nlohmann::json& header = message.at("header");
        if (header.at("frame_id") != "map") {
            std::cerr << "[pointcloud_transform] Expected pose.header.frame_id to be map" << std::endl;
            return false;
        }

        result.timestamp = header.at("timestamp").get<double>();
        const nlohmann::json& pose = message.at("pose");
        const Eigen::Vector3f position = readXYZ(pose.at("position"));
        const nlohmann::json& orientation = pose.at("orientation");
        Eigen::Quaternionf rotation(orientation.at("w").get<float>(),
                                    orientation.at("x").get<float>(),
                                    orientation.at("y").get<float>(),
                                    orientation.at("z").get<float>());
        const float norm = rotation.norm();
        if (!std::isfinite(result.timestamp) || !position.allFinite() ||
            !std::isfinite(norm) || norm <= 0.0f) {
            std::cerr << "[pointcloud_transform] Invalid pose timestamp, position or orientation" << std::endl;
            return false;
        }

        rotation.normalize();
        result.base_to_map = Eigen::Matrix4f::Identity();
        result.base_to_map.block<3, 1>(0, 3) = position;
        result.base_to_map.block<3, 3>(0, 0) = rotation.toRotationMatrix();
        return true;
    } catch (const std::exception& e) {
        std::cerr << "[pointcloud_transform] Invalid pose: " << e.what() << std::endl;
        return false;
    }
}

class PointCloudTransformNode {
public:
    PointCloudTransformNode(void* dora_context, const TransformConfig& config)
        : dora_context_(dora_context), config_(config) {}

    void run() {
        while (true) {
            void* event = dora_next_event(dora_context_);
            if (!event) {
                break;
            }

            DoraEventType event_type = read_dora_event_type(event);
            if (event_type == DoraEventType_Input) {
                char* data;
                size_t data_len;
                char* id;
                size_t id_len;
                read_dora_input_data(event, &data, &data_len);
                read_dora_input_id(event, &id, &id_len);

                std::string topic(id, id_len);
                if (topic == kPointCloudTopic) {
                    handlePointCloudInput(data, data_len);
                } else if (topic == "pose" && config_.target_frame == "map") {
                    handlePoseInput(data, data_len);
                }
            }

            free_dora_event(event);
            if (event_type == DoraEventType_Stop) {
                std::cout << "[pointcloud_transform] Received stop event" << std::endl;
                break;
            }
        }
    }

private:
    void handlePointCloudInput(const char* data, size_t data_len) {
        // 点云二进制格式与雷达驱动一致：帧时间戳、点数和 XYZI。
        if (!data || data_len < kHeaderSize) {
            std::cerr << "[pointcloud_transform] Missing point cloud header" << std::endl;
            return;
        }

        double timestamp;
        uint32_t point_count;
        std::memcpy(&timestamp, data, sizeof(timestamp));
        std::memcpy(&point_count, data + sizeof(timestamp), sizeof(point_count));
        const uint64_t expected_size = kHeaderSize + static_cast<uint64_t>(point_count) * kPointSize;
        if (data_len != expected_size || !std::isfinite(timestamp)) {
            std::cerr << "[pointcloud_transform] Invalid point cloud length or timestamp" << std::endl;
            return;
        }

        // Dora 输入缓冲区随事件释放，待匹配的点云需要保留自己的数据。
        std::vector<char> cloud(data, data + data_len);
        if (config_.target_frame == "base_link") {
            publishPointCloud(cloud, config_.lidar_to_base);
            return;
        }

        for (auto pose = pending_poses_.begin(); pose != pending_poses_.end(); ++pose) {
            if (pose->timestamp == timestamp) {
                const Eigen::Matrix4f lidar_to_map = pose->base_to_map * config_.lidar_to_base;
                publishPointCloud(cloud, lidar_to_map);
                pending_poses_.erase(pose);
                return;
            }
        }

        if (pending_clouds_.size() == kPendingLimit) {
            std::cerr << "[pointcloud_transform] Dropping oldest point cloud waiting for pose" << std::endl;
            pending_clouds_.pop_front();
        }
        pending_clouds_.push_back({timestamp, std::move(cloud)});
    }

    void handlePoseInput(const char* data, size_t data_len) {
        StampedPose pose;
        if (!parsePose(data, data_len, pose)) {
            return;
        }

        for (auto cloud = pending_clouds_.begin(); cloud != pending_clouds_.end(); ++cloud) {
            if (cloud->timestamp == pose.timestamp) {
                const Eigen::Matrix4f lidar_to_map = pose.base_to_map * config_.lidar_to_base;
                publishPointCloud(cloud->data, lidar_to_map);
                pending_clouds_.erase(cloud);
                return;
            }
        }

        if (pending_poses_.size() == kPendingLimit) {
            pending_poses_.pop_front();
        }
        pending_poses_.push_back(pose);
    }

    void publishPointCloud(std::vector<char>& cloud, const Eigen::Matrix4f& transform) {
        const Eigen::Matrix3f rotation = transform.block<3, 3>(0, 0);
        const Eigen::Vector3f translation = transform.block<3, 1>(0, 3);

        for (size_t offset = kHeaderSize; offset < cloud.size(); offset += kPointSize) {
            char* point_data = cloud.data() + offset;
            float xyz[3];
            std::memcpy(xyz, point_data, sizeof(xyz));

            const Eigen::Vector3f point(xyz[0], xyz[1], xyz[2]);
            if (!point.allFinite()) {
                continue;
            }

            const Eigen::Vector3f transformed = rotation * point + translation;
            std::memcpy(point_data, transformed.data(), sizeof(xyz));
        }

        int result = dora_send_output(dora_context_,
                                      kPointCloudTopic.c_str(), kPointCloudTopic.size(),
                                      cloud.data(), cloud.size());
        if (result != 0) {
            std::cerr << "[pointcloud_transform] Failed to publish point cloud" << std::endl;
        }
    }

    void* dora_context_;
    TransformConfig config_;
    std::deque<StampedCloud> pending_clouds_;
    std::deque<StampedPose> pending_poses_;
};

}  // namespace

int main(int argc, char** argv) {
    std::string config_path = "../modules/perception/pointcloud_transform/config/pointcloud_transform.json";
    if (argc > 1) {
        config_path = argv[1];
    }

    TransformConfig config;
    if (!loadConfig(config_path, config)) {
        return 1;
    }

    void* dora_context = init_dora_context_from_env();
    if (!dora_context) {
        std::cerr << "[pointcloud_transform] Failed to initialize Dora context" << std::endl;
        return 1;
    }

    std::cout << "[pointcloud_transform] target_frame=" << config.target_frame << std::endl;
    PointCloudTransformNode node(dora_context, config);
    node.run();

    free_dora_context(dora_context);
    return 0;
}
