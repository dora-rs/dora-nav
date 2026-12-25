#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <string_view>

extern "C" {
#include "node_api.h"
}

#include "hdl_graph_slam_dora/config_manager.h"
#include "hdl_graph_slam_dora/graph_slam_module.h"
#include "hdl_graph_slam_dora/imu_parser.h"
#include "hdl_graph_slam_dora/map_saver.h"
#include "hdl_graph_slam_dora/prefiltering_module.h"
#include "hdl_graph_slam_dora/scan_matching_odometry_module.h"

namespace {
using namespace hdl_graph_slam_dora;
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t interrupted = 0;

struct Snapshot {
    size_t version = 0;
    double stamp = 0;
    size_t points = 0;
    size_t keyframes = 0;
    double last_keyframe_stamp = 0;
};

class Mapper {
public:
    explicit Mapper(const ConfigManager &config) {
        const auto graph = config.getNode("graph_slam");
        const auto odom = config.getNode("scan_matching_odometry");
        const auto loop = config.getNode("loop_closure");
        const auto constraints = config.getNode("constraints");
        const auto online = config.getNode("online");
        if (online) {
            publish_pose_ = online["pose"].as<bool>(false);
            publish_status_ = online["status"].as<bool>(false);
            publish_map_ = online["map"].as<bool>(false);
            min_points_ = online["min_points"].as<int>(32);
            input_limit_ = online["max_input_points"].as<int>(1000000);
            point_limit_ = online["max_map_points"].as<int>(2000000);
            byte_limit_ = online["max_map_bytes"].as<int>(33554432);
        }
        // GICP computes a neighbourhood covariance for every point.
        for (const auto &reg : {odom, loop}) {
            if (reg &&
                reg["registration_method"].as<std::string>("FAST_GICP").find("GICP") != std::string::npos)
                min_points_ = std::max(min_points_, reg["reg_correspondence_randomness"].as<size_t>(20));
        }
        if (min_points_ > input_limit_)
            throw std::invalid_argument(
                "online.max_input_points must cover min_points and reg_correspondence_randomness");
        if (constraints && constraints["imu"]) {
            const auto imu = constraints["imu"];
            imu_.offset = imu["time_offset"].as<double>(0);
            if (imu["acceleration_unit"].as<std::string>("g") == "m/s^2") imu_.scale = 1;
        }
        interval_ = graph["map_cloud_update_interval"].as<double>(10);
        filter_.loadConfig(config.getNode("prefiltering"));
        odom_.loadConfig(odom);
        graph_.loadConfig(graph, loop, constraints);
        saver_.loadConfig(config.getNode("map_saving"));
    }

    bool run(void *context) {
        context_ = context;
        try {
            receive(context);
        } catch (const std::exception &error) {
            std::cerr << "Mapping stopped: " << error.what() << std::endl;
            failed_ = true;
        }
        graph_.optimize();
        std::cout << "clouds=" << seq_ << " keyframes=" << graph_.getKeyFrames().size()
                  << " final_optimization=" << graph_.optimization() << std::endl;
        return saver_.saveMap(graph_.getKeyFrames()) && !failed_ && graph_.optimization() != "failed";
    }

private:
    void receive(void *context) {
        while (!interrupted) {
            std::unique_ptr<void, decltype(&free_dora_event)> event(dora_next_event(context),
                                                                    free_dora_event);
            if (!event) break;
            const auto type = read_dora_event_type(event.get());
            if (type == DoraEventType_Stop) break;
            if (type == DoraEventType_Error) {
                failed_ = true;
                break;
            }
            // InputClosed applies to just one port. Drain the other until EOF.
            if (type != DoraEventType_Input) continue;
            char *id = nullptr, *data = nullptr;
            size_t id_len = 0, len = 0;
            read_dora_input_id(event.get(), &id, &id_len);
            read_dora_input_data(event.get(), &data, &len);
            const std::string_view port(id, id_len);
            if (port == "pointcloud")
                handleCloud(data, len);
            else if (port == "imu")
                imu_.push(data, len);
        }
    }

    bool send(std::string_view port, const char *data, size_t size) {
        if (dora_send_output(context_, port.data(), port.size(), data, size) == 0) return true;
        std::cerr << "Failed to send " << port << std::endl;
        failed_ = true;
        return false;
    }

    bool sendJson(std::string_view port, const Json &message) {
        const auto bytes = message.dump();
        return send(port, bytes.data(), bytes.size());
    }

    FrameResult track(const char *data, size_t len, double &stamp) {
        FrameResult result;
        auto cloud = parsePointCloudBinary(data, len, stamp, input_limit_, result.reason);
        if (!cloud) return result;
        if (stamp <= last_stamp_) {
            result.reason = "cloud_out_of_order";
            return result;
        }
        last_stamp_ = stamp;
        if (cloud->size() >= min_points_) cloud = filter_.process(cloud);
        if (!cloud || cloud->size() < min_points_) {
            result.reason = "too_few_points";
            return result;
        }
        return odom_.processFrame(cloud, stamp);
    }

    std::string associate(const ImuData *sample, const KeyFrame::Ptr &keyframe) {
        if (!sample) return imu_.received == imu_.rejected ? "imu_missing" : "imu_timeout";
        const bool acceleration = sample->linear_acceleration.norm() > 1e-6;
        if (keyframe) {
            if (acceleration) keyframe->acceleration = sample->linear_acceleration;
            keyframe->orientation = sample->orientation;
        }
        if (graph_.needsOrientation() && !sample->orientation) return "orientation_missing";
        if (graph_.needsAcceleration() && !acceleration) return "zero_acceleration";
        return "matched";
    }

    void updateMap(double stamp) {
        const auto &frames = graph_.getKeyFrames();
        // Every online solve runs inside addKeyFrame, hence count identifies
        // the graph revision. A throttled revision stays pending.
        if (!publish_map_ || frames.size() == snapshot_.keyframes ||
            (last_attempt_ && stamp - last_attempt_ < interval_))
            return;
        last_attempt_ = stamp;
        const size_t byte_points = (byte_limit_ - headerBytes) / pointBytes;
        auto cloud = saver_.build(frames, std::min(point_limit_, byte_points));
        if (!cloud) {
            map_error_ = point_limit_ <= byte_points ? "map_point_limit" : "map_byte_limit";
        } else if (cloud->empty()) {
            map_error_ = "empty_snapshot";
        } else {
            const auto bytes = serializeCloud(*cloud, stamp);
            if (send("map", bytes.data(), bytes.size())) {
                snapshot_ = {snapshot_.version + 1, stamp, cloud->size(), frames.size(),
                             frames.back()->timestamp};
                map_error_.clear();
                return;
            }
            map_error_ = "map_send_failed";
        }
        std::cerr << map_error_ << std::endl;
    }

    std::string quality(bool degraded, bool stale) const {
        if (graph_.getKeyFrames().empty()) return "empty";
        if (publish_map_ && !snapshot_.points) return "invalid";
        if (!map_error_.empty() || stale || graph_.optimization() == "failed" || degraded ||
            rejected_window_ != 0)
            return "degraded";
        if (!graph_.optimizations() || (publish_map_ && snapshot_.keyframes < 2)) return "building";
        return "good";
    }

    void handleCloud(const char *data, size_t len) {
        const auto start = Clock::now();
        ++seq_;
        double stamp = 0;
        const auto result = track(data, len, stamp);
        const bool valid_time = std::isnormal(stamp) && stamp > 0;
        const auto *sample = valid_time ? imu_.nearest(stamp) : nullptr;
        const auto imu_reason = associate(sample, result.keyframe);
        const bool imu_degraded =
            (graph_.needsAcceleration() || graph_.needsOrientation()) && imu_reason != "matched";
        const auto edges = graph_.imuEdges();
        if (result.keyframe) graph_.addKeyFrame(result.keyframe);
        rejected_window_ = ((rejected_window_ << 1) | !result.accepted) & 0xf;
        const bool degraded = imu_degraded || graph_.optimization() == "failed";
        const char *state = odom_.lost()         ? "lost"
                            : !result.accepted   ? "degraded"
                            : result.initialized ? "initializing"
                            : degraded           ? "degraded"
                                                 : "tracking";
        const std::string reason = result.accepted && imu_degraded ? imu_reason
                                   : result.accepted && graph_.optimization() == "failed"
                                       ? "optimization_failed"
                                       : result.reason;
        if (!publish_status_ && !result.accepted)
            std::cerr << "Rejected cloud " << seq_ << ": " << reason << std::endl;
        if (!publish_status_ && !publish_pose_ && !publish_map_) return;
        Json header = {{"frame_id", "map"},
                       {"source", "hdl_graph_slam"},
                       {"header_seq", seq_},
                       {"timestamp", valid_time ? Json(stamp) : Json(nullptr)}};
        bool pose_sent = false;
        if (result.accepted) {
            if (publish_pose_) {
                const Eigen::Isometry3d pose = graph_.mapFromOdom() * odom_.getCurrentPose();
                const auto p = pose.translation();
                const auto q = Eigen::Quaterniond(pose.linear()).normalized();
                Json body = {{"position", {{"x", p.x()}, {"y", p.y()}, {"z", p.z()}}},
                             {"orientation", {{"x", q.x()}, {"y", q.y()}, {"z", q.z()}, {"w", q.w()}}}};
                pose_sent = sendJson("pose", {{"schema_version", "hdl.mapping_pose/v1"},
                                              {"header", header},
                                              {"child_frame_id", "lidar"},
                                              {"pose", body},
                                              {"pose_valid", true},
                                              {"initializing", result.initialized}});
            }
            updateMap(stamp);
        }
        if (!publish_status_) return;
        const size_t count = graph_.getKeyFrames().size();
        const bool stale =
            publish_map_ && snapshot_.keyframes < count && last_stamp_ - snapshot_.stamp >= interval_;
        Json map = {{"enabled", publish_map_},
                    {"version", snapshot_.version},
                    {"timestamp", snapshot_.version ? Json(snapshot_.stamp) : Json(nullptr)},
                    {"last_keyframe_timestamp",
                     snapshot_.version ? Json(snapshot_.last_keyframe_stamp) : Json(nullptr)},
                    {"points", snapshot_.points},
                    {"keyframes", snapshot_.keyframes},
                    {"resolution_m", saver_.resolution()},
                    {"stale", stale},
                    {"error", map_error_}};
        Json imu = {{"received", imu_.received},
                    {"rejected", imu_.rejected},
                    {"last_input", imu_.last_input},
                    {"matched", sample != nullptr},
                    {"reason", imu_reason},
                    {"dt_s", sample ? Json(sample->timestamp - stamp) : Json(nullptr)},
                    {"orientation_valid", sample && bool(sample->orientation)},
                    {"orientation_enabled", graph_.needsOrientation()},
                    {"acceleration_enabled", graph_.needsAcceleration()},
                    {"edges_added", graph_.imuEdges() - edges},
                    {"edges", graph_.imuEdges()},
                    {"optimized_edges", graph_.optimizedImuEdges()}};
        sendJson("status", {{"schema_version", "hdl.mapping_status/v1"},
                            {"header", header},
                            {"tracking_state", state},
                            {"reason", reason},
                            {"pose_valid", result.accepted},
                            {"pose_sent", pose_sent},
                            {"match_attempted", result.attempted},
                            {"converged", result.converged},
                            {"accepted", result.accepted},
                            {"fitness", result.fitness ? Json(*result.fitness) : Json(nullptr)},
                            {"fallback", result.attempted && !result.accepted},
                            {"consecutive_failures", odom_.failures()},
                            {"reanchored", result.reanchored},
                            {"keyframe", bool(result.keyframe)},
                            {"keyframes", count},
                            {"imu", imu},
                            {"optimization", graph_.optimization()},
                            {"optimizations", graph_.optimizations()},
                            {"map_quality", quality(degraded, stale)},
                            {"map", map},
                            {"processing_ms",
                             std::chrono::duration<double, std::milli>(Clock::now() - start).count()}});
    }

    void *context_ = nullptr;
    bool failed_ = false, publish_pose_ = false, publish_status_ = false, publish_map_ = false;
    size_t seq_ = 0, min_points_ = 32, input_limit_ = 1000000;
    size_t point_limit_ = 2000000, byte_limit_ = 33554432;
    unsigned rejected_window_ = 0;
    double interval_, last_stamp_ = 0, last_attempt_ = 0;
    ImuBuffer imu_;
    PrefilteringModule filter_;
    ScanMatchingOdometryModule odom_;
    HdlGraphSlamModule graph_;
    MapSaver saver_;
    Snapshot snapshot_;
    std::string map_error_;
};
} // namespace

int main(int argc, char **argv) {
    std::signal(SIGINT, [](int) { interrupted = 1; });
    try {
        ConfigManager config;
        if (!config.loadFromFile(
                argc > 1 ? argv[1] : "../modules/mapping/hdl_graph_slam_dora/config/hdl_slam_config.yaml"))
            return 1;
        config.validate();
        Mapper mapper(config);
        std::unique_ptr<void, decltype(&free_dora_context)> context(init_dora_context_from_env(),
                                                                    free_dora_context);
        return context && mapper.run(context.get()) ? 0 : 1;
    } catch (const std::exception &e) {
        std::cerr << "HDL mapping: " << e.what() << std::endl;
        return 1;
    }
}
