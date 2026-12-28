#include "hdl_graph_slam_dora/config_manager.h"
#include <cmath>
#include <stdexcept>

namespace hdl_graph_slam_dora {
namespace {
struct Section {
    YAML::Node node;
    std::string name;

    void require(bool valid, const std::string &key, const std::string &range) const {
        if (!valid) throw std::invalid_argument(name + "." + key + " expected " + range);
    }
    void number(const std::string &key, double low, double high, bool integer = false) const {
        if (!node || !node[key]) return;
        double value = integer ? node[key].as<int>(-1) : node[key].as<double>(NAN);
        require(value >= low && value <= high, key,
                (integer ? "integer " : "") + std::string("[") + std::to_string(low) + ", " +
                    std::to_string(high) + "]");
    }
    void flag(const std::string &key) const {
        if (!node || !node[key]) return;
        bool value;
        require(YAML::convert<bool>::decode(node[key], value), key, "true or false");
    }
    void choice(const std::string &key, std::initializer_list<std::string> values) const {
        if (!node || !node[key]) return;
        std::string choices;
        for (const auto &value : values) {
            if (value == node[key].as<std::string>("")) return;
            choices += " " + value;
        }
        require(false, key, "one of" + choices);
    }
};
} // namespace

void ConfigManager::validate() const {
    if (!config_.IsMap()) throw std::invalid_argument("configuration must be a YAML mapping");
    for (auto name : {"prefiltering", "scan_matching_odometry", "graph_slam", "map_saving", "constraints",
                      "loop_closure", "online"}) {
        if (config_[name] && !config_[name].IsMap())
            throw std::invalid_argument(std::string(name) + " expected YAML mapping");
    }
    Section online{config_["online"], "online"};
    for (auto key : {"pose", "status", "map"})
        online.flag(key);
    online.number("max_input_points", 3, 10000000, true);
    online.number("min_points", 3, 10000000, true);
    online.number("max_map_points", 1, 10000000, true);
    online.number("max_map_bytes", 28, 1073741824, true);
    Section pre{config_["prefiltering"], "prefiltering"};
    pre.number("downsample_resolution", 0.001, 1000);
    pre.choice("downsample_method", {"NONE", "VOXELGRID", "APPROX_VOXELGRID"});
    pre.choice("outlier_removal_method", {"NONE", "RADIUS", "STATISTICAL"});
    pre.flag("use_distance_filter");
    pre.number("distance_near_thresh", 0, 1000000);
    pre.number("distance_far_thresh", 0.001, 1000000);
    pre.number("statistical_mean_k", 1, 10000, true);
    pre.number("statistical_stddev", 0.000001, 10000);
    pre.number("radius_radius", 0.001, 10000);
    pre.number("radius_min_neighbors", 1, 10000, true);
    if (pre.node)
        pre.require(pre.node["distance_near_thresh"].as<double>(1) <
                        pre.node["distance_far_thresh"].as<double>(100),
                    "distance_far_thresh", "> distance_near_thresh");
    Section odom{config_["scan_matching_odometry"], "scan_matching_odometry"};
    for (auto key : {"keyframe_delta_trans", "keyframe_delta_angle", "keyframe_delta_time"})
        odom.number(key, 0, 1e9);
    odom.number("max_consecutive_failures", 1, 1000000, true);
    odom.number("max_fitness_score", 0, 1e9);
    Section loop{config_["loop_closure"], "loop_closure"};
    loop.number("min_edge_interval", 1, 1000000, true);
    for (auto key : {"distance_thresh", "accum_distance_thresh", "fitness_score_thresh"})
        loop.number(key, 0, 1e9);
    for (const auto &reg : {odom, loop}) {
        reg.choice("registration_method",
                   {"ICP", "GICP", "FAST_GICP", "GICP_OMP", "FAST_VGICP", "NDT", "NDT_OMP"});
        reg.choice("reg_nn_search_method", {"KDTREE", "DIRECT1", "DIRECT7"});
        reg.flag("reg_use_reciprocal_correspondences");
        reg.number("reg_max_optimizer_iterations", 1, 100000, true);
        reg.number("reg_num_threads", 0, 256, true);
        reg.number("reg_maximum_iterations", 1, 100000, true);
        reg.number("reg_correspondence_randomness", 3, 10000, true);
        reg.number("reg_transformation_epsilon", 0.000001, 1000);
        reg.number("reg_max_correspondence_distance", 0.000001, 1000000);
        reg.number("reg_resolution", 0.001, 1000);
    }
    Section graph{config_["graph_slam"], "graph_slam"};
    graph.number("graph_update_interval", 0, 86400);
    graph.number("map_cloud_update_interval", 0.001, 86400);
    graph.number("g2o_solver_num_iterations", 1, 100000, true);
    graph.flag("fix_first_node");
    Section saving{config_["map_saving"], "map_saving"};
    saving.flag("auto_save_on_exit");
    saving.flag("export_keyframes");
    saving.number("map_cloud_resolution", 0, 1000);
    if (saving.node) {
        const double leaf = saving.node["map_cloud_resolution"].as<double>(0.05);
        saving.require(leaf == 0 || leaf >= 0.001, "map_cloud_resolution", "0 or [0.001,1000]");
    }
    if (saving.node && saving.node["destination"])
        saving.require(!saving.node["destination"].as<std::string>("").empty(), "destination",
                       "nonempty path");
    if (config_["constraints"] && config_["constraints"]["imu"]) {
        Section imu{config_["constraints"]["imu"], "constraints.imu"};
        if (!imu.node.IsMap()) throw std::invalid_argument("constraints.imu expected YAML mapping");
        imu.number("time_offset", -86400, 86400);
        imu.choice("acceleration_unit", {"g", "m/s^2"});
        for (auto key : {"acceleration", "orientation"}) {
            Section prior{imu.node[key], imu.name + "." + key};
            if (prior.node && !prior.node.IsMap())
                throw std::invalid_argument(prior.name + " expected YAML mapping");
            prior.flag("enabled");
            prior.number("stddev", 0.000001, 1000000);
            prior.number("robust_kernel_size", 0.000001, 1000000);
        }
    }
}
} // namespace hdl_graph_slam_dora
