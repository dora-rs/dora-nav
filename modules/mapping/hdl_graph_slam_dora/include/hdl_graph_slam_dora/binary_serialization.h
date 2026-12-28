#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <cmath>
#include <cstring>
#include <vector>

namespace hdl_graph_slam_dora {
using Cloud = pcl::PointCloud<pcl::PointXYZI>;
constexpr size_t headerBytes = 12;
constexpr size_t pointBytes = 16;
static_assert(sizeof(double) == 8 && sizeof(float) == 4 && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
              "cloud.XYZI/v1 requires little-endian f64/f32");

inline Cloud::Ptr parsePointCloudBinary(const char *data, size_t len, double &stamp, size_t limit,
                                        const char *&reason) {
    reason = "bad_length";
    if (!data || len < headerBytes) return {};
    if (!std::memcmp(data, "FLIO", 4) || !std::memcmp(data, "DNAVSRC1", 8)) {
        reason = "wrong_format";
        return {};
    }
    std::memcpy(&stamp, data, 8);
    uint32_t n;
    std::memcpy(&n, data + 8, 4);
    if (!std::isnormal(stamp) || stamp <= 0) {
        reason = "bad_timestamp";
        return {};
    }
    if (!n || n > limit) {
        reason = n ? "input_limit" : "empty_cloud";
        return {};
    }
    if ((len - headerBytes) % pointBytes || n != (len - headerBytes) / pointBytes) return {};
    auto cloud = pcl::make_shared<Cloud>();
    cloud->reserve(n);
    for (size_t i = 0; i < n; ++i) {
        float v[4];
        std::memcpy(v, data + headerBytes + i * pointBytes, pointBytes);
        // Keep even intermediate voxel indices and squared distances representable.
        for (float value : v) {
            if (!std::isfinite(value) || std::abs(value) > 1e6f) {
                reason = "invalid_point";
                return {};
            }
        }
        pcl::PointXYZI p;
        p.x = v[0];
        p.y = v[1];
        p.z = v[2];
        p.intensity = v[3];
        cloud->push_back(p);
    }
    return cloud;
}

inline std::vector<char> serializeCloud(const Cloud &cloud, double stamp) {
    uint32_t n = cloud.size();
    std::vector<char> bytes(headerBytes + n * pointBytes);
    std::memcpy(bytes.data(), &stamp, 8);
    std::memcpy(bytes.data() + 8, &n, 4);
    char *dest = bytes.data() + headerBytes;
    for (const auto &p : cloud) {
        const float v[] = {p.x, p.y, p.z, p.intensity};
        std::memcpy(dest, v, pointBytes);
        dest += pointBytes;
    }
    return bytes;
}
} // namespace hdl_graph_slam_dora
