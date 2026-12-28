#include "hdl_graph_slam_dora/map_saver.h"
#include "hdl_graph_slam_dora/scan_matching_odometry_module.h"
#include <pcl/io/pcd_io.h>
#include <boost/functional/hash.hpp>
#include <array>
#include <unordered_map>

namespace hdl_graph_slam_dora {
void MapSaver::loadConfig(const YAML::Node &config) {
    save_on_exit_ = config["auto_save_on_exit"].as<bool>(true);
    destination_ = config["destination"].as<std::string>("../maps/hdl_slam_map.pcd");
    resolution_ = config["map_cloud_resolution"].as<double>(0.05);
}

Cloud::Ptr MapSaver::build(const KeyFrames &frames, size_t point_limit) const {
    // Stream through the current graph once. No second copy of the undownsampled
    // map, and no stale voxel contributions after historical poses move.
    using Cell = std::array<int64_t, 3>;
    struct Sum {
        double x = 0, y = 0, z = 0, intensity = 0;
        size_t n = 0;
    };
    std::unordered_map<Cell, Sum, boost::hash<Cell>> cells;
    auto output = pcl::make_shared<Cloud>();
    for (const auto &kf : frames) {
        for (const auto &point : *kf->cloud) {
            Eigen::Vector3d p = kf->pose * point.getVector3fMap().cast<double>();
            if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 1e12 || !std::isfinite(point.intensity))
                throw std::runtime_error("invalid_map_point");
            if (resolution_ == 0) {
                if (output->size() >= point_limit) return {};
                auto transformed = point;
                transformed.getVector3fMap() = p.cast<float>();
                output->push_back(transformed);
                continue;
            }
            Cell cell;
            for (int i = 0; i < 3; ++i)
                cell[i] = std::floor(p[i] / resolution_);
            auto &sum = cells[cell];
            if (cells.size() > point_limit) return {};
            sum.x += p.x();
            sum.y += p.y();
            sum.z += p.z();
            sum.intensity += point.intensity;
            ++sum.n;
        }
    }
    output->reserve(cells.size());
    for (const auto &entry : cells) {
        const auto &sum = entry.second;
        pcl::PointXYZI p;
        p.x = sum.x / sum.n;
        p.y = sum.y / sum.n;
        p.z = sum.z / sum.n;
        p.intensity = sum.intensity / sum.n;
        output->push_back(p);
    }
    return output;
}

bool MapSaver::saveMap(const KeyFrames &frames) const {
    if (!save_on_exit_) return true;
    auto cloud = build(frames, std::numeric_limits<uint32_t>::max());
    if (!cloud || cloud->empty()) {
        std::cerr << "No valid map to save\n";
        return false;
    }
    std::cout << "Saving " << cloud->size() << " points to " << destination_ << std::endl;
    return pcl::io::savePCDFileBinary(destination_, *cloud) == 0;
}
} // namespace hdl_graph_slam_dora
