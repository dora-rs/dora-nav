#include "hdl_graph_slam_dora/scan_matching_odometry_module.h"
#include <hdl_graph_slam/registrations.hpp>
#include <iostream>

namespace hdl_graph_slam_dora {

ScanMatchingOdometryModule::ScanMatchingOdometryModule()
    : keyframe_delta_trans_(1.0)
    , keyframe_delta_angle_(1.0)
    , keyframe_delta_time_(10000.0)
    , registration_method_("NDT_OMP")
    , max_fitness_score_(2.5)
    , max_consecutive_failures_(5)
    , consecutive_failures_(0)
    , last_accepted_cloud_(nullptr)
    , current_pose_(Eigen::Isometry3d::Identity())
    , prev_keyframe_pose_(Eigen::Isometry3d::Identity())
    , prev_keyframe_time_(0.0)
    , is_first_frame_(true)
    , last_delta_pose_(Eigen::Isometry3d::Identity())
    , accum_distance_(0.0)
{
}

void ScanMatchingOdometryModule::loadConfig(const YAML::Node& config) {
    keyframe_delta_trans_ = config["keyframe_delta_trans"].as<double>(1.0);
    keyframe_delta_angle_ = config["keyframe_delta_angle"].as<double>(1.0);
    keyframe_delta_time_ = config["keyframe_delta_time"].as<double>(10000.0);
    registration_method_ = config["registration_method"].as<std::string>("NDT_OMP");

    // 配准质量与失败自愈参数
    max_fitness_score_ = config["max_fitness_score"].as<double>(2.5);
    max_consecutive_failures_ = config["max_consecutive_failures"].as<int>(5);

    // 转换角度为弧度
    keyframe_delta_angle_ = keyframe_delta_angle_ * M_PI / 180.0;

    initializeRegistration(config);

    std::cout << "[ScanMatchingOdometry] Loaded config: method=" << registration_method_
              << ", trans_thresh=" << keyframe_delta_trans_
              << "m, angle_thresh=" << (keyframe_delta_angle_ * 180.0 / M_PI) << "deg"
              << ", max_fitness=" << max_fitness_score_
              << ", max_consec_fail=" << max_consecutive_failures_ << std::endl;
}

void ScanMatchingOdometryModule::initializeRegistration(const YAML::Node& config) {
    registration_ = hdl_graph_slam::select_registration_method(config);
    if (!registration_) {
        throw std::runtime_error("scan_matching_odometry.registration_method initialization failed");
    }
}

FrameResult ScanMatchingOdometryModule::processFrame(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, double timestamp) {
    FrameResult result;
    if (!cloud || cloud->empty()) return result;

    if (is_first_frame_) {
        result.initialized = true;
        result.reason = "origin";
        is_first_frame_ = false;
    } else {
        result.attempted = true;
        registration_->setInputSource(cloud);
        pcl::PointCloud<pcl::PointXYZI> aligned;
        registration_->align(aligned, last_delta_pose_.matrix().cast<float>());
        result.converged = registration_->hasConverged();
        Eigen::Isometry3d delta(registration_->getFinalTransformation().cast<double>());
        if (!result.converged) {
            result.reason = "not_converged";
        } else if (!delta.matrix().allFinite() || !delta.linear().isUnitary(1e-3)
                   || delta.linear().determinant() < 0) {
            result.reason = "invalid_transform";
        } else {
            const double score = registration_->getFitnessScore();
            if (!std::isfinite(score) || score == std::numeric_limits<double>::max()) {
                result.reason = "invalid_fitness";
            } else {
                result.fitness = score;
                result.accepted = score <= max_fitness_score_;
                result.reason = result.accepted ? "matched" : "fitness_exceeded";
            }
        }
        if (!result.accepted) {
            // Hold odometry. A rejected scan has no known map transform and must
            // never become a bridge into the graph, even after repeated failures.
            if (++consecutive_failures_ == max_consecutive_failures_) {
                registration_->setInputTarget(last_accepted_cloud_);
                prev_keyframe_pose_ = current_pose_;
                last_delta_pose_.setIdentity();
                result.reanchored = true;
            }
            return result;
        }

        consecutive_failures_ = 0;
        delta.linear() = Eigen::Quaterniond(delta.linear()).normalized().toRotationMatrix();
        Eigen::Isometry3d next = prev_keyframe_pose_ * delta;
        accum_distance_ += (next.translation() - current_pose_.translation()).norm();
        current_pose_ = next;
        last_delta_pose_ = delta;
        last_accepted_cloud_ = cloud;
        if (delta.translation().norm() <= keyframe_delta_trans_ &&
            Eigen::AngleAxisd(delta.linear()).angle() <= keyframe_delta_angle_ &&
            timestamp - prev_keyframe_time_ <= keyframe_delta_time_) {
            return result;
        }
        result.reason = "keyframe";
    }

    result.accepted = true;
    result.keyframe = std::make_shared<KeyFrame>();
    result.keyframe->timestamp = timestamp;
    result.keyframe->odom_pose = current_pose_;
    result.keyframe->cloud = cloud;
    result.keyframe->accum_distance = accum_distance_;
    last_accepted_cloud_ = cloud;
    registration_->setInputTarget(cloud);
    prev_keyframe_pose_ = current_pose_;
    prev_keyframe_time_ = timestamp;
    last_delta_pose_.setIdentity();
    return result;
}

} // namespace hdl_graph_slam_dora
