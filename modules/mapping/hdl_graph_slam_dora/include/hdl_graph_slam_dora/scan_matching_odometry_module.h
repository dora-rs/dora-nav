#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/registration.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>
#include <memory>
#include <boost/optional.hpp>

namespace g2o {
class VertexSE3;
}

namespace hdl_graph_slam_dora {

struct KeyFrame {
    using Ptr = std::shared_ptr<KeyFrame>;

    double timestamp;
    Eigen::Isometry3d odom_pose;  // immutable T_odom_sensor
    Eigen::Isometry3d pose;       // optimized T_map_sensor
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
    double accum_distance;
    g2o::VertexSE3* node = nullptr;  // g2o图节点指针

    // IMU 数据（可选）
    boost::optional<Eigen::Vector3d> acceleration;    // IMU 加速度
    boost::optional<Eigen::Quaterniond> orientation;  // IMU 姿态
};

struct FrameResult {
    KeyFrame::Ptr keyframe;
    const char* reason = "invalid_cloud";
    bool initialized = false;
    bool attempted = false;
    bool converged = false;
    bool accepted = false;
    bool reanchored = false;
    boost::optional<double> fitness;
};

class ScanMatchingOdometryModule {
public:
    ScanMatchingOdometryModule();
    void loadConfig(const YAML::Node& config);

    FrameResult processFrame(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
        double timestamp
    );

    int failures() const { return consecutive_failures_; }
    bool lost() const { return consecutive_failures_ >= max_consecutive_failures_; }
    Eigen::Isometry3d getCurrentPose() const { return current_pose_; }

private:
    // 配置参数
    double keyframe_delta_trans_;
    double keyframe_delta_angle_;
    double keyframe_delta_time_;
    std::string registration_method_;

    // 配准质量与失败自愈参数
    double max_fitness_score_;         // fitness超过此值判为配准失败(原硬编码1.0,现可配置)
    int max_consecutive_failures_;     // 连续失败达到此数则用最近采纳帧重锚定target

    // 状态:连续失败计数
    int consecutive_failures_;

    // 配准算法
    pcl::Registration<pcl::PointXYZI, pcl::PointXYZI>::Ptr registration_;

    // 状态
    pcl::PointCloud<pcl::PointXYZI>::Ptr last_accepted_cloud_;
    Eigen::Isometry3d current_pose_;
    Eigen::Isometry3d prev_keyframe_pose_;
    double prev_keyframe_time_;
    bool is_first_frame_;
    Eigen::Isometry3d last_delta_pose_;
    double accum_distance_;

    void initializeRegistration(const YAML::Node& config);
};

} // namespace hdl_graph_slam_dora
