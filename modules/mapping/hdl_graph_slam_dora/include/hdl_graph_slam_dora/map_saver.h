#pragma once
#include "hdl_graph_slam_dora/binary_serialization.h"
#include <yaml-cpp/yaml.h>
#include <memory>
#include <string>

namespace hdl_graph_slam_dora {
struct KeyFrame;
using KeyFrames = std::vector<std::shared_ptr<KeyFrame>>;

class MapSaver {
public:
    void loadConfig(const YAML::Node &config);
    Cloud::Ptr build(const KeyFrames &frames, size_t point_limit) const;
    bool saveMap(const KeyFrames &frames) const;
    double resolution() const { return resolution_; }

private:
    bool save_on_exit_;
    bool export_keyframes_ = false;
    std::string destination_;
    double resolution_;
};
} // namespace hdl_graph_slam_dora
