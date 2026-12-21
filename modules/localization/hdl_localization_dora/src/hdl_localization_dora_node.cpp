#include <dora_nav/source_dora.hpp>
#include <utility>
#include <atomic>
#include "execution_basis.hpp"
#include <dora_nav/source_ingress.hpp>
#include <hdl_localization/delivery.hpp>
#include <hdl_localization/pose_check.hpp>
#include <dora_nav/source_packet.hpp>
#include <optional>
#include <iostream>
#include <string>
#include <deque>
#include <queue>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <memory>
#include <chrono>
#include <limits>
#include <Eigen/Dense>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/ndt.h>
#include <pclomp/ndt_omp.h>

#include "json_serialization.h"
#include "binary_serialization.h"
#include "config_manager.h"
#include <hdl_localization/pose_estimator.hpp>

#include <dora_nav/dora_c_api.hpp>

using namespace hdl_localization;

/**
 * @brief Point cloud task for the NDT worker thread
 */
struct CloudTask {
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud;
    double timestamp;
    Frame frame;
    uint64_t generation=0;
    std::optional<hdl_execution::HdlWorkBasis> work;
};

/**
 * @brief HDL Localization Dora Node
 */
class HdlLocalizationDoraNode {
public:
    HdlLocalizationDoraNode(void* dora_context)
        : dora_context_(dora_context),
          config_(ConfigManager::getInstance()),
          imu_accel_scale_(config_.imuAccelerationScale()),  // main() validated imu.acceleration_unit already
          last_pointcloud_time_(0.0),
          pose_seq_(0),
          publish_status_(config_.shouldPublishStatus()),
          tracker_(config_.lockLossStreak()),
          scan_min_range_(0.0),
          scan_max_range_(0.0),
          initialized_(false),
          stop_worker_(false) {
    }

    ~HdlLocalizationDoraNode() {
        stopWorker();
        if (dora_context_) {
            free_dora_context(dora_context_);
        }
    }

    bool initialize() {
        std::cout << "=== HDL Localization Dora Node Initialization ===" << std::endl;

        source_bootstrap_=dora_nav::source::bootstrap_dora_from_env(dora_context_);
        source_context_=source_bootstrap_?std::optional(source_bootstrap_->take_context()):dora_nav::source::source_context_from_env();
        if(source_context_) {
            if(!source_context_->tick_timeout_ns)throw std::invalid_argument("HDL execution requires tick health");
            source_context_->input_frames.at("pointcloud_execution");
            if(config_.isImuEnabled())source_context_->input_frames.at("imu");
            source_inputs_=std::make_unique<dora_nav::source::SourceInputs>(source_context_->policy);
            source_state_=std::make_unique<hdl_execution::HdlBasisState>(*source_context_,config_.isImuEnabled());
        }
        // Load global map
        if (!loadGlobalMap()) {
            std::cerr << "Failed to load global map" << std::endl;
            return false;
        }

        // Setup registration (NDT)
        if (!setupRegistration()) {
            std::cerr << "Failed to setup registration" << std::endl;
            return false;
        }

        // Initialize pose estimator
        initializePoseEstimator();

        // Setup downsampling filter
        double downsample_resolution = config_.getScanMatchingDownsampleResolution();
        voxel_filter_.setLeafSize(downsample_resolution, downsample_resolution, downsample_resolution);

        // Range crop bounds (0 = disabled). Removing far/sparse and too-near points
        // lowers the NDT fitness floor and cuts per-frame cost.
        scan_min_range_ = config_.getScanMatchingMinRange();
        scan_max_range_ = config_.getScanMatchingMaxRange();
        scan_time_offset_ = config_.getScanMatchingTimeOffset();
        input_format_ = config_.getScanInputFormat();   // validated in main: XYZI, MID360 or XYZITRR
        std::cout << "Point cloud input format: " << input_format_ << std::endl;
        wait_for_initialpose_ = config_.waitForInitialPose();
        std::cout << "Wait for initialpose: " << (wait_for_initialpose_ ? "yes" : "no") << std::endl;
        std::cout << "Scan time offset: " << scan_time_offset_ << " s" << std::endl;
        std::cout << "Scan range crop: [" << scan_min_range_ << ", "
                  << (scan_max_range_ > 0.0 ? std::to_string(scan_max_range_) : std::string("inf"))
                  << "] m, downsample=" << downsample_resolution << "m" << std::endl;

        std::cout << "output.publish_status=" << publish_status_
                  << " ndt.lock_loss_streak=" << config_.lockLossStreak() << std::endl;
        // Start NDT worker thread
        stop_worker_ = false;
        worker_thread_ = std::thread(&HdlLocalizationDoraNode::workerLoop, this);
        std::cout << "NDT worker thread started" << std::endl;

        std::cout << "Initialization completed successfully" << std::endl;
        std::cout << "=== IMU fusion: " << (config_.isImuEnabled() ? "ENABLED" : "DISABLED")
                  << " | cool_time=" << config_.getCoolTimeDuration() << "s"
                  << " | invert_acc=" << config_.shouldInvertAcceleration()
                  << " | invert_gyro=" << config_.shouldInvertGyroscope() << " ===" << std::endl;
        initialized_ = true;
        return true;
    }

    void run() {
        if (!initialized_) {
            std::cerr << "Node not initialized" << std::endl;
            return;
        }

        std::cout << "Starting event loop..." << std::endl;

        while (true) {
            void* event = dora_nav::source::next_source_event(dora_context_,source_bootstrap_.get());
            if (!event) {
                std::cout << "Event stream closed" << std::endl;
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

                std::string topic_id(id, id_len);

                try {
                if (topic_id == "tick") {
                    if(source_state_)source_state_->tick(dora_nav::source::clock_ns(CLOCK_MONOTONIC));
                } else if ((!source_state_&&topic_id == "pointcloud")||(source_state_&&topic_id=="pointcloud_execution")) {
                    handlePointCloudInput(data, data_len);
                } else if (topic_id == "imu") {
                    handleImuInput(data, data_len);
                } else if (topic_id == "initialpose" || topic_id == "manual_initialpose") {
                    // manual_initialpose: a person's / fault-injection pose (nav_command); a dora input has one source,
                    // so it gets its own id next to loc_refine's initialpose (Plan 7 M5)
                    handleInitialPose(data, data_len);
                }
                } catch(const std::exception&) { if(source_inputs_)source_inputs_->reject(topic_id,{data,data_len});invalidateInput("malformed_input"); }
                drainResults();
            }
            else if (event_type == DoraEventType_Stop) {
                std::cout << "Received stop event" << std::endl;
                free_dora_event(event);
                break;
            }

            free_dora_event(event);
        }

        stopWorker();
        std::cout << "HDL_SUMMARY " << nlohmann::json({
            {"accepted", accepted_}, {"processed", tracker_.processed()}, {"input_rejected", rejected_},
            {"overwritten", overwritten_}, {"fenced", fenced_.load()}, {"overflow", output_queue_.dropped()},
            {"cancelled", output_queue_.cancelled() + cancelled_.load()}, {"send_errors", send_errors_}
        }).dump() << std::endl;
    }

private:
    bool loadGlobalMap() {
        std::string map_path = config_.getMapPath();
        std::cout << "Loading global map from: " << map_path << std::endl;

        globalmap_.reset(new pcl::PointCloud<pcl::PointXYZI>());
        if (pcl::io::loadPCDFile<pcl::PointXYZI>(map_path, *globalmap_) == -1) {
            std::cerr << "Failed to load map from: " << map_path << std::endl;
            return false;
        }

        if (globalmap_->empty()) {
            std::cerr << "map.pcd_file is empty" << std::endl;
            return false;
        }
        for (const auto& point : *globalmap_) {
            if (!point.getVector3fMap().allFinite()) {
                std::cerr << "map.pcd_file contains non-finite coordinates" << std::endl;
                return false;
            }
        }
        std::cout << "Loaded map with " << globalmap_->points.size() << " points" << std::endl;

        // Downsample map
        double map_downsample_resolution = config_.getMapDownsampleResolution();
        if (map_downsample_resolution > 0.0) {
            pcl::VoxelGrid<pcl::PointXYZI> voxel_filter;
            voxel_filter.setLeafSize(map_downsample_resolution, map_downsample_resolution, map_downsample_resolution);
            voxel_filter.setInputCloud(globalmap_);

            auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
            voxel_filter.filter(*filtered);

            std::cout << "Downsampled map: " << globalmap_->points.size()
                      << " -> " << filtered->points.size() << " points" << std::endl;
            if (filtered->empty()) return false;
            globalmap_ = filtered;
        }

        return true;
    }

    bool setupRegistration() {
        std::string ndt_method = config_.getNdtMethod();
        std::cout << "Setting up registration method: " << ndt_method << std::endl;

        if (ndt_method == "NDT_OMP") {
            auto ndt = std::make_shared<pclomp::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI>>();

            double resolution = config_.getNdtResolution();
            ndt->setResolution(resolution);
            ndt->setTransformationEpsilon(config_.getNdtTransformationEpsilon());
            ndt->setMaximumIterations(config_.getNdtMaxIterations());
            ndt->setNumThreads(config_.getNdtNumThreads());

            std::string neighbor_search_method = config_.getNdtNeighborSearchMethod();
            if (neighbor_search_method == "DIRECT7") {
                ndt->setNeighborhoodSearchMethod(pclomp::DIRECT7);
            } else if (neighbor_search_method == "DIRECT1") {
                ndt->setNeighborhoodSearchMethod(pclomp::DIRECT1);
            }

            ndt->setInputTarget(globalmap_);
            registration_ = ndt;

            std::cout << "NDT_OMP configured successfully:" << std::endl;
            std::cout << "  Resolution: " << resolution << std::endl;
            std::cout << "  Max iterations: " << config_.getNdtMaxIterations() << std::endl;
            std::cout << "  Transformation epsilon: " << config_.getNdtTransformationEpsilon() << std::endl;
            std::cout << "  Threads: " << config_.getNdtNumThreads() << std::endl;
            return true;
        } else {
            std::cerr << "Unsupported registration method: " << ndt_method << std::endl;
            return false;
        }
    }

    void initializePoseEstimator() {
        Eigen::Vector3f initial_pos = config_.getInitialPosition();
        Eigen::Quaternionf initial_quat = config_.getInitialOrientation();
        double cool_time = config_.getCoolTimeDuration();

        std::cout << "Initializing pose estimator at position: ["
                  << initial_pos.x() << ", " << initial_pos.y() << ", " << initial_pos.z() << "]" << std::endl;

        pose_estimator_.reset(new PoseEstimator(registration_, initial_pos, initial_quat, cool_time));
        pose_estimator_->enable_diagnostics(std::getenv("NAV_TEST_TRACE_PATH") != nullptr);   // test trace only
    }

    void handlePointCloudInput(const char* data, size_t len) {
        std::optional<dora_nav::source::OwnedCloudPacket> packet;
        std::optional<hdl_execution::HdlWorkBasis> work;
        if(source_state_) {
            packet=dora_nav::source::parse_cloud_source(std::string_view(data,len),input_format_,source_context_->input_frames.at("pointcloud_execution"));
            if(!admitSource("pointcloud_execution",packet->basis,std::string(data,len)))return;
            work=source_state_->capture(packet->basis);work->offset_proven=scan_time_offset_==0.0;
            data=packet->raw.data();len=packet->raw.size();
        }
        double timestamp = 0.0;
        auto cloud = input_format_ == "MID360"    ? mid360ToPointCloud(data, len, timestamp)
                     : input_format_ == "XYZITRR" ? xyzitrrToPointCloud(data, len, timestamp)
                                                  : binaryToPointCloud(data, len, timestamp);

        if (!cloud || cloud->empty()) {
            std::cerr << "Binary point cloud parse failed or cloud is empty" << std::endl;
            invalidateInput("invalid_cloud");return;
        }

        Frame frame;
        frame.stamp_ns = sampleNs(timestamp);
        if (work && work->cloud.source_timestamp) {
            const auto& stamp = *work->cloud.source_timestamp;
            if (!stamp.value_ns || stamp.value_ns > INT64_MAX) {
                invalidateInput("invalid_cloud_time");
                return;
            }
            frame.stamp_ns = static_cast<int64_t>(stamp.value_ns);
            frame.clock = stamp.clock_domain;
        }
        timestamp += scan_time_offset_;
        if (!sampleNs(timestamp)) {
            invalidateInput("invalid_cloud_time");
            return;
        }
        ++accepted_;

        // Enqueue for async NDT processing.
        // Keep only the latest frame pending: when the worker is still busy, older
        // frames are stale for localization, so drop them to minimize latency.
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            cloud_queue_.push({cloud, timestamp, frame, currentGeneration(),std::move(work)});
            overwritten_=cloud_queue_.dropped();
        }
        queue_cv_.notify_one();
    }

    /**
     * @brief NDT worker thread: dequeues cloud tasks and runs scan matching
     */
    void workerLoop() {
        while (true) {
            CloudTask task;
            {
                std::unique_lock<std::mutex> lock(queue_mutex_);
                queue_cv_.wait(lock, [this] {
                    return stop_worker_ || !cloud_queue_.empty();
                });
                if (stop_worker_) {
                    break;
                }
                task = std::move(cloud_queue_.front());
                cloud_queue_.pop();
            }
            if (task.generation != currentGeneration()) {
                ++fenced_;
                continue;
            }
            applyPendingInitialPose(task.timestamp, task.generation);
            hdl_execution::OwnedResult result;
            result.generation = task.generation;
            result.port = config_.getPoseTopic();
            result.algorithm_timestamp = task.timestamp;
            const auto start = std::chrono::steady_clock::now();
            if (wait_for_initialpose_ && !have_initialpose_) {
                task.frame.match.reason = "waiting_initialpose";
            } else if (!pose_estimator_->healthy()) {
                task.frame.match.reason = "non_finite_pose";
            } else {
                processPointCloud(task, result);
            }
            task.frame.processing_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            result.frame = task.frame;
            result.status = task.frame.match.name(true);
            if (task.work) {
                result.basis = source_state_->finish(*task.work, result.status, result.pose);
                if (!result.basis) {
                    ++fenced_;
                    continue;
                }
            }
            if (publish_status_) {
                if (!output_queue_.submit(std::move(result))) {
                    if (task.generation != currentGeneration()) ++fenced_;
                    else ++cancelled_;
                }
            } else {
                output_queue_.push(std::move(result));
            }
        }
        std::cout << "NDT worker thread exited" << std::endl;
    }

    /**
     * @brief Signal the worker thread to stop and wait for it to join
     */
    void stopWorker() {
        output_queue_.stop();
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            stop_worker_ = true;
            if (!cloud_queue_.empty()) { cloud_queue_.pop(); ++cancelled_; }
        }
        queue_cv_.notify_one();
        if (worker_thread_.joinable()) {
            worker_thread_.join();
        }
    }

    void handleImuInput(const char* data, size_t len) {
        try {
            std::string json_str(data, len);
            nlohmann::json json_data = source_state_?dora_nav::source::parse_json_strict(json_str):nlohmann::json::parse(json_str);
            std::optional<dora_nav::source::Basis> basis;
            if(source_state_){basis=dora_nav::source::parse_imu_source(json_data,source_context_->input_frames.at("imu"));if(!admitSource("imu",*basis,json_str))return;}

            ImuData imu;
            if (!JsonSerializer::jsonToImu(json_data, imu.timestamp, imu.acc, imu.gyro, imu_accel_scale_)) {
                invalidateInput("invalid_imu");return;
            }

            if (imu.timestamp <= 0.0 || !std::isfinite(imu.timestamp)) {
                std::cerr << "Invalid IMU timestamp: " << imu.timestamp << std::endl;
                invalidateInput("invalid_imu");return;
            }

            if (!imu.acc.allFinite()) {
                std::cerr << "Invalid IMU acceleration (contains NaN/Inf)" << std::endl;
                invalidateInput("invalid_imu");return;
            }

            if (!imu.gyro.allFinite()) {
                std::cerr << "Invalid IMU gyroscope (contains NaN/Inf)" << std::endl;
                invalidateInput("invalid_imu");return;
            }

            if (config_.shouldInvertAcceleration()) {
                imu.acc = -imu.acc;
            }
            if (config_.shouldInvertGyroscope()) {
                imu.gyro = -imu.gyro;
            }

            float acc_norm = imu.acc.norm();
            if (acc_norm < 5.0 || acc_norm > 15.0) {
                static int warning_count = 0;
                if (++warning_count % 100 == 0) {
                    std::cerr << "[WARNING] Abnormal IMU acceleration magnitude: "
                              << acc_norm << " m/s² (expected ~9.8)" << std::endl;
                }
            }

            // MID360: 点云与 IMU 均使用同一硬件时钟，无需时钟偏差补偿
            {
                std::lock_guard<std::mutex> lock(imu_mutex_);

                imu_buffer_.push_back({imu,basis});
                if (imu_buffer_.size() > 1000) {
                    imu_buffer_.pop_front();
                }
            }

        } catch (const std::exception& e) {
            if(source_inputs_)source_inputs_->reject("imu",std::string_view(data,len));
            invalidateInput("invalid_imu");
            std::cerr << "Error processing IMU: " << e.what() << std::endl;
        }
    }

    void processPointCloud(CloudTask& task, hdl_execution::OwnedResult& result) {
        const auto& cloud=task.cloud;const auto timestamp=task.timestamp;
        // Range crop: drop points too far (sparse in map → inflate fitness) or too near
        pcl::PointCloud<pcl::PointXYZI>::Ptr cropped;
        if (scan_max_range_ > 0.0 || scan_min_range_ > 0.0) {
            cropped = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
            cropped->points.reserve(cloud->points.size());
            const float min_sq = static_cast<float>(scan_min_range_ * scan_min_range_);
            const float max_sq = scan_max_range_ > 0.0
                                     ? static_cast<float>(scan_max_range_ * scan_max_range_)
                                     : std::numeric_limits<float>::max();
            for (const auto& pt : cloud->points) {
                float r2 = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
                if (r2 >= min_sq && r2 <= max_sq) {
                    cropped->points.push_back(pt);
                }
            }
            cropped->width = static_cast<uint32_t>(cropped->points.size());
            cropped->height = 1;
            cropped->is_dense = false;
        } else {
            cropped = cloud;
        }

        // Downsample
        auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        voxel_filter_.setInputCloud(cropped);
        voxel_filter_.filter(*filtered);

        if (filtered->empty()) {
            std::cerr << "Filtered cloud is empty (raw=" << cloud->size()
                      << ", cropped=" << cropped->size() << ")" << std::endl;
            task.frame.match.reason = "empty_filtered_cloud";
            return;
        }

        // Predict with IMU data
        if (config_.isImuEnabled()) {
            std::lock_guard<std::mutex> lock(imu_mutex_);

            if (!imu_buffer_.empty()) {
                double time_diff = timestamp - imu_buffer_.back().data.timestamp;
                if (std::abs(time_diff) > 0.5) {
                    std::cerr << "[WARNING] Large time difference between IMU and PointCloud: "
                              << time_diff << "s" << std::endl;
                }
            }

            int imu_count = 0;
            while (!imu_buffer_.empty() && imu_buffer_.front().data.timestamp <= timestamp) {
                const auto& sample = imu_buffer_.front();
                const auto& imu=sample.data;
                if (imu.timestamp > last_pointcloud_time_) {
                    pose_estimator_->predict(imu.timestamp, imu.acc, imu.gyro);
                    if (!pose_estimator_->healthy()) {
                        task.frame.match.reason = "non_finite_pose";
                        return;
                    }
                    imu_count++;
                    if(task.work) {
                        if(sample.basis)task.work->consumed_imu.push_back(*sample.basis);
                        else task.work->cloud.valid=false;
                    }
                }
                imu_buffer_.pop_front();
            }

            if (imu_count == 0 && last_pointcloud_time_ > 0) {
                std::cerr << "[WARN] No IMU data between point clouds! "
                          << "Check IMU topic connection and timestamp sync." << std::endl;
            }
        }

        // Predict to current timestamp
        pose_estimator_->predict(timestamp);

        auto aligned = pose_estimator_->correct(timestamp, filtered);
        auto& match = task.frame.match;
        match = pose_estimator_->match();
        if (std::getenv("NAV_TEST_TRACE_PATH")) {
            // P4B cusp large_std investigation (user decision 2026-12-05): the filter around this correction
            auto event = to_json(pose_estimator_->last_diagnostics());
            event["kind"] = "hdl_filter";event["scan_stamp"] = timestamp;event["generation"] = std::to_string(task.generation);
            event["status"] = match.name(true);event["fitness"] = pose_estimator_->last_fitness();
            dora_nav::runtime_test::runtime_trace(std::move(event), dora_nav::source::source_now());
        }

        auto base = checkedBase(pose_estimator_->healthy(), pose_estimator_->matrix(), lidarToBase());
        if (!base) {
            match.reason = "non_finite_pose";
            return;
        }
        if (match.reason == "non_finite_pose" || !aligned || aligned->empty()) return;

        result.pose = serializePose(*base, timestamp, match);
        if (config_.shouldPublishAlignedPoints())
            result.aligned = JsonSerializer::pointCloudToJson(aligned, timestamp).dump();
        last_pointcloud_time_ = timestamp;
    }

    // lidar -> base_link transform from the config (translation + roll/pitch/yaw)
    Eigen::Matrix4f lidarToBase() const {
        Eigen::Matrix4f lidar_to_base = Eigen::Matrix4f::Identity();
        const Eigen::Vector3f translation = config_.getLidarToBaseLinkTranslation();
        lidar_to_base(0, 3) = translation.x(); lidar_to_base(1, 3) = translation.y(); lidar_to_base(2, 3) = translation.z();
        const Eigen::Vector3f rotation = config_.getLidarToBaseLinkRotation();
        lidar_to_base.block<3, 3>(0, 0) = (Eigen::AngleAxisf(rotation.z(), Eigen::Vector3f::UnitZ()) *
                                           Eigen::AngleAxisf(rotation.y(), Eigen::Vector3f::UnitY()) *
                                           Eigen::AngleAxisf(rotation.x(), Eigen::Vector3f::UnitX())).toRotationMatrix();
        return lidar_to_base;
    }

    // "initialpose" input (base_footprint in the map, e.g. from loc_refine_dora): handed to the worker thread, which
    // rebuilds the pose estimator at the lidar pose before its next scan (no locking against scan matching)
    void handleInitialPose(const char* data, size_t len) {
        double t = 0.0; Eigen::Matrix4f map_base, lidar;
        try {
            const auto value=source_state_?dora_nav::source::parse_json_strict(std::string_view(data,len)):nlohmann::json::parse(data,data+len);
            if (!JsonSerializer::initialPoseFromJson(value, t, map_base)||(source_state_&&(!dora_nav::source::finite_pose(value)||value.at("header").at("frame_id")!="map"))) {
                std::cerr << "[HDL] bad initialpose JSON (" << len << " bytes), ignored" << std::endl;
                invalidateInput("bad_reset");return;
            }
            lidar = JsonSerializer::baseToLidarPose(map_base, lidarToBase());
            if (!sampleNs(t) || !validTransform(lidar) || value.at("header").value("frame_id", "map") != "map") {
                invalidateInput("bad_reset");
                return;
            }
            if(source_state_) {
                const auto ref=dora_nav::source::parse_reset_ref(value.at("reset_ref"));
                const auto before=source_state_->generation();
                const auto after=source_state_->beginReset(ref);
                if(after==before){if(value.dump()!=last_reset_json_)invalidateInput("conflicting_reset");return;}
            } else {
                if (last_reset_json_ == value.dump()) return;
                ++legacy_generation_;
            }
            last_reset_json_ = value.dump();
        } catch (const std::exception&) {
            std::cerr << "[HDL] initialpose is not JSON (" << len << " bytes), ignored" << std::endl;
            invalidateInput("bad_reset");return;
        }
        fenceGeneration();
        if (source_state_) sendInvalid(source_state_->resetNotice());
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            pending_initialpose_ = std::make_pair(t, lidar);
        }
        Frame reset;
        reset.stamp_ns = sampleNs(t);
        reset.clock = "reset_message";
        auto status = tracker_.record(reset, currentGeneration(), overwritten_, false, {}, true);
        if (publish_status_) send("status", status.dump());
    }

    // worker thread: apply a pending initial pose (rebuild the estimator, drop IMU from before it). `now` is the stamp of
    // the scan about to be matched: the message's own stamp may come from another clock (a bridge's wall clock) and is
    // only logged -- ROS hdl_localization ignores it too (final review M3 I3)
    void applyPendingInitialPose(double now, uint64_t generation) {
        std::optional<std::pair<double, Eigen::Matrix4f>> p;
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            if (generation == currentGeneration()) p.swap(pending_initialpose_);
        }
        if (!p) return;
        const Eigen::Vector3f pos = p->second.block<3, 1>(0, 3);
        const Eigen::Quaternionf quat(Eigen::Matrix3f(p->second.block<3, 3>(0, 0)));
        pose_estimator_.reset(new PoseEstimator(registration_, pos, quat.normalized(), config_.getCoolTimeDuration()));
        pose_estimator_->enable_diagnostics(std::getenv("NAV_TEST_TRACE_PATH") != nullptr);   // test trace only
        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            while (!imu_buffer_.empty() && imu_buffer_.front().data.timestamp < now) imu_buffer_.pop_front();
        }
        last_pointcloud_time_ = now;
        have_initialpose_ = true;
        std::cout << "[HDL] initial pose applied @" << std::fixed << p->first << ": lidar (" << pos.x() << ", " << pos.y()
                  << ", " << pos.z() << ")" << std::endl;
    }

    nlohmann::json serializePose(const Eigen::Matrix4f& base_link_pose, double timestamp, const Match& match) {
        // UKF standard deviations (state: pos 0-2, vel 3-5, quat w,x,y,z 6-9): position and yaw
        const Eigen::MatrixXf P = pose_estimator_->cov();
        const Eigen::Quaternionf q = pose_estimator_->quat();
        const double std_xy = std::sqrt(std::max(0.0f, std::max(P(0, 0), P(1, 1))));
        const double std_yaw_deg = JsonSerializer::yawStdFromQuatCov(q.w(), q.z(), P(6, 6), P(9, 9), P(6, 9)) * 180.0 / M_PI;
        return JsonSerializer::poseToJson(base_link_pose, timestamp, pose_seq_++, match.name(true),
                                          match.fitness, std_xy, std_yaw_deg);
    }

    uint64_t currentGeneration() const {return source_state_?source_state_->generation():legacy_generation_.load();}
    bool admitSource(const std::string& slot,const dora_nav::source::Basis& basis,const std::string& bytes) {
        const auto decision=source_inputs_->observe(slot,basis,bytes);
        if (decision == dora_nav::source::ObservationDecision::duplicate) { ++rejected_; return false; }
        if(decision!=dora_nav::source::ObservationDecision::accepted){invalidateInput("source_order");return false;}
        return true;
    }
    void fenceGeneration() {
        fenced_ += output_queue_.fence(currentGeneration());
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (!cloud_queue_.empty()) {
            ++fenced_;
            cloud_queue_.pop();
        }
    }

    void send(const std::string& port, const std::string& payload) {
        if (dora_send_output(dora_context_, port.data(), port.size(), payload.data(), payload.size()) != 0) {
            ++send_errors_;
            std::cerr << "Failed to publish " << port << std::endl;
        }
    }

    void sendInvalid(const dora_nav::source::Basis& basis) {
        nlohmann::json message = {{"status","INVALID"},{"frame","map"}};
        dora_nav::source::attach_basis(message, basis);
        send(config_.getPoseTopic(), message.dump());
    }

    void invalidateInput(const std::string& reason) {
        ++rejected_;
        if (source_state_) {
            auto basis = source_state_->invalidate(reason);
            fenceGeneration();
            sendInvalid(basis);
            std::lock_guard<std::mutex> lock(imu_mutex_);
            imu_buffer_.clear();
        }
    }

    void drainResults() {
        for (auto& result : output_queue_.drain()) {
            if (result.generation != currentGeneration()) {
                ++fenced_;
                continue;
            }
            if (result.basis && result.basis->valid &&
                !source_state_->publishable(*result.basis, dora_nav::source::clock_ns(CLOCK_MONOTONIC))) {
                result.basis->valid = false;
                result.basis->reason = "stale_or_no_tick";
            }
            const auto status = hdl_execution::deliver(result, tracker_, overwritten_, publish_status_,
                config_.getAlignedPointsTopic(), [this](const auto& port, const auto& bytes) { send(port, bytes); });
            if (status["state"] != previous_state_ || tracker_.processed() % 10 == 0)
                std::cout << "[HDL] " << status.dump() << std::endl;
            previous_state_ = status["state"].get<std::string>();
        }
    }

private:
    std::optional<dora_nav::source::SourceContext> source_context_;
    std::unique_ptr<hdl_execution::HdlBasisState> source_state_;
    hdl_execution::HdlOutputQueue output_queue_;
    std::unique_ptr<dora_nav::source::SourceInputs> source_inputs_;
    std::atomic<uint64_t> legacy_generation_{0};
    std::string last_reset_json_;
    // Dora context
    std::unique_ptr<dora_nav::source::SourceBootstrap> source_bootstrap_;
    void* dora_context_;

    // Configuration
    ConfigManager& config_;
    double imu_accel_scale_;  // imu.acceleration_unit -> m/s^2 factor

    // Core components
    std::unique_ptr<PoseEstimator> pose_estimator_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr globalmap_;

    // Registration (NDT)
    pcl::Registration<pcl::PointXYZI, pcl::PointXYZI>::Ptr registration_;

    // IMU data buffer
    struct ObservedImu {ImuData data;std::optional<dora_nav::source::Basis> basis;};
    std::deque<ObservedImu> imu_buffer_;
    std::mutex imu_mutex_;

    // NDT worker thread
    std::thread worker_thread_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    hdl_execution::LatestWorkQueue<CloudTask> cloud_queue_;
    bool stop_worker_;


    // State
    double last_pointcloud_time_;
    uint32_t pose_seq_;

    bool publish_status_;
    LocalizationStatus tracker_;
    std::string previous_state_;
    uint64_t accepted_ = 0, rejected_ = 0, overwritten_ = 0, send_errors_ = 0;
    std::atomic<uint64_t> fenced_{0}, cancelled_{0};

    // Scan range crop bounds in meters (0 = disabled)
    double scan_min_range_;
    double scan_max_range_;
    double scan_time_offset_ = 0.0;
    std::string input_format_ = "XYZI";   // scan_matching.input_format: XYZI, MID360 (livox) or XYZITRR (rslidar)
    bool wait_for_initialpose_ = false;
    bool have_initialpose_ = false;              // worker thread only
    std::optional<std::pair<double, Eigen::Matrix4f>> pending_initialpose_;   // guarded by queue_mutex_

    bool initialized_;

    // Downsampling filter
    pcl::VoxelGrid<pcl::PointXYZI> voxel_filter_;
};

int main(int argc, char** argv) {
    std::cout << "=== HDL Localization Dora Node ===" << std::endl;

    // Initialize Dora context
    void* dora_context = init_dora_context_from_env();
    if (!dora_context) {
        std::cerr << "Failed to initialize Dora context" << std::endl;
        return -1;
    }

    std::cout << "Dora context initialized" << std::endl;

    // Load configuration
    ConfigManager& config = ConfigManager::getInstance();
    std::string config_path = "../modules/localization/hdl_localization_dora/config/hdl_localization_config.json";

    // Check if config path is provided as argument
    if (argc > 1) {
        config_path = argv[1];
    }

    if (!config.loadFromFile(config_path)) {
        std::cerr << "Failed to load configuration from: " << config_path << std::endl;
        free_dora_context(dora_context);
        return -1;
    }

    try {
        config.shouldPublishStatus();
        config.lockLossStreak();
        config.getNdtMaxFitnessScore();
        if (!config.getInitialPosition().allFinite() || !validQuaternion(config.getInitialOrientation()))
            throw std::invalid_argument("initial_pose requires a finite position and nonzero quaternion");
        if (!std::isfinite(config.getScanMatchingTimeOffset()))
            throw std::invalid_argument("scan_matching.time_offset must be finite");
        config.imuAccelerationScale();
        config.getScanInputFormat();      // an unknown input_format is an error, not a silent XYZI
    } catch (const std::exception& e) {
        std::cerr << "Invalid configuration: " << e.what() << std::endl;
        free_dora_context(dora_context);
        return 2;
    }

    // Create and initialize node
    HdlLocalizationDoraNode node(dora_context);
    if (!node.initialize()) {
        std::cerr << "Failed to initialize node" << std::endl;
        return -1;
    }

    // Run event loop
    node.run();

    std::cout << "HDL Localization Dora Node finished successfully" << std::endl;
    return 0;
}
