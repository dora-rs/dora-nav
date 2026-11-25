#ifndef JSON_SERIALIZATION_H
#define JSON_SERIALIZATION_H

#include <string>
#include <vector>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <nlohmann/json.hpp>

namespace hdl_localization {

/**
 * @brief IMU data structure
 */
struct ImuData {
    double timestamp;
    Eigen::Vector3f acc;
    Eigen::Vector3f gyro;
};

/**
 * @brief JSON serialization utilities for converting between JSON and PCL/Eigen types
 */
class JsonSerializer {
public:
    /**
     * @brief Convert JSON point cloud to PCL PointCloud
     * @param json_data Input JSON data
     * @param timestamp Output timestamp extracted from header
     * @return PCL point cloud pointer
     */
    static pcl::PointCloud<pcl::PointXYZI>::Ptr
    jsonToPointCloud(const nlohmann::json& json_data, double& timestamp);

    /**
     * @brief Convert JSON IMU data to Eigen vectors
     * @param json_data Input JSON data
     * @param timestamp Output timestamp
     * @param acc Output linear acceleration
     * @param gyro Output angular velocity
     * @return true if successful, false otherwise
     */
    static bool jsonToImu(const nlohmann::json& json_data,
                          double& timestamp,
                          Eigen::Vector3f& acc,
                          Eigen::Vector3f& gyro,
                          double accel_scale = 9.80665);

    /**
     * @brief Convert pose matrix to JSON
     * @param pose 4x4 transformation matrix
     * @param timestamp Timestamp
     * @param seq Sequence number
     * @return JSON representation of pose
     */
    static nlohmann::json poseToJson(const Eigen::Matrix4f& pose,
                                      double timestamp,
                                      uint32_t seq);

    /**
     * @brief Pose JSON plus the scan-matching result of this frame
     * @param status CORRECTED / SKIP_FITNESS / NOT_CONVERGED / NONE (a non-CORRECTED pose is the UKF prediction only)
     * @param fitness NDT fitness score of this frame
     */
    static nlohmann::json poseToJson(const Eigen::Matrix4f& pose,
                                      double timestamp,
                                      uint32_t seq,
                                      const std::string& status,
                                      double fitness);

    /** @brief ... plus the UKF standard deviations: "std_xy" (m, max of x / y) and "std_yaw_deg" */
    static nlohmann::json poseToJson(const Eigen::Matrix4f& pose, double timestamp, uint32_t seq,
                                      const std::string& status, double fitness, double std_xy, double std_yaw_deg);

    /** @brief "initialpose" input: base_footprint pose in the map; header.timestamp and pose are required */
    static bool initialPoseFromJson(const nlohmann::json& j, double& timestamp, Eigen::Matrix4f& map_base);

    /** @brief lidar pose for a base pose: map_lidar = map_base * lidar_to_base^-1 */
    static Eigen::Matrix4f baseToLidarPose(const Eigen::Matrix4f& map_base, const Eigen::Matrix4f& lidar_to_base);

    /** @brief std of yaw = 2 atan2(qz, qw) from the (qw, qz) covariance block (first-order propagation, radians) */
    static double yawStdFromQuatCov(float qw, float qz, float Pww, float Pzz, float Pwz);

    /**
     * @brief Convert pose matrix to JSON with velocity
     * @param pose 4x4 transformation matrix
     * @param linear_vel Linear velocity
     * @param angular_vel Angular velocity
     * @param timestamp Timestamp
     * @param seq Sequence number
     * @return JSON representation of pose with twist
     */
    static nlohmann::json poseToJson(const Eigen::Matrix4f& pose,
                                      const Eigen::Vector3f& linear_vel,
                                      const Eigen::Vector3f& angular_vel,
                                      double timestamp,
                                      uint32_t seq);

    /**
     * @brief Convert PCL point cloud to JSON
     * @param cloud Input point cloud
     * @param timestamp Timestamp
     * @return JSON representation of point cloud
     */
    static nlohmann::json pointCloudToJson(const pcl::PointCloud<pcl::PointXYZI>::ConstPtr& cloud,
                                            double timestamp);
};

} // namespace hdl_localization

#endif // JSON_SERIALIZATION_H
