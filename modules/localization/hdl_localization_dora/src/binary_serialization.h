#ifndef BINARY_SERIALIZATION_H
#define BINARY_SERIALIZATION_H

/**
 * @file binary_serialization.h
 * @brief Binary point cloud deserialization for fast IPC between livox_driver and hdl_localization.
 *
 * Wire format (little-endian, packed):
 *   [0..7]   double   timestamp      (seconds, same origin as JSON version)
 *   [8..11]  uint32_t num_points
 *   [12..]   N × 16 bytes per point:
 *              float32 x
 *              float32 y
 *              float32 z
 *              float32 intensity
 *
 * Total size = 12 + N * 16  bytes.
 */

#include <cstdint>
#include <cmath>
#include <cstring>
#include <memory>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace hdl_localization {

/**
 * @brief Deserialize a binary point cloud buffer produced by livox_driver.
 *
 * @param data      Pointer to raw byte buffer received from Dora.
 * @param len       Length of the buffer in bytes.
 * @param timestamp Output: timestamp extracted from the header (seconds).
 * @return Shared pointer to the parsed PCL cloud, or nullptr on error.
 */
inline pcl::PointCloud<pcl::PointXYZI>::Ptr
binaryToPointCloud(const char* data, size_t len, double& timestamp)
{
    // Minimum header size: 8 (timestamp) + 4 (count) = 12 bytes
    constexpr size_t HEADER_SIZE = sizeof(double) + sizeof(uint32_t);

    if (!data || len < HEADER_SIZE) {
        return nullptr;
    }

    // --- timestamp (8 bytes) ---
    std::memcpy(&timestamp, data, sizeof(double));
    const char* ptr = data + sizeof(double);

    // --- num_points (4 bytes) ---
    uint32_t num_points = 0;
    std::memcpy(&num_points, ptr, sizeof(uint32_t));
    ptr += sizeof(uint32_t);

    // Sanity check: remaining bytes must fit exactly N * 16
    constexpr size_t POINT_SIZE = 4 * sizeof(float); // x y z intensity
    if (len - HEADER_SIZE < static_cast<size_t>(num_points) * POINT_SIZE) {
        return nullptr;
    }

    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    cloud->points.resize(num_points);
    cloud->width    = num_points;
    cloud->height   = 1;
    cloud->is_dense = true;
    cloud->header.stamp = static_cast<uint64_t>(timestamp * 1e6); // µs for PCL

    for (uint32_t i = 0; i < num_points; ++i) {
        float vals[4];
        std::memcpy(vals, ptr, POINT_SIZE);
        ptr += POINT_SIZE;

        cloud->points[i].x         = vals[0];
        cloud->points[i].y         = vals[1];
        cloud->points[i].z         = vals[2];
        cloud->points[i].intensity = vals[3];
    }

    return cloud;
}

/**
 * @brief Deserialize the livox driver's MID360 format (Plan 7 M5: the live driver emits one format and super_lio_dora
 *        needs this one): u32 seq, 4 zero bytes, f64 stamp (s), u8 lidar_id, 3 zero bytes; then N x 24 bytes:
 *        f32 x, y, z, intensity, u32 offset_ns, u8 tag, u8 line, 2 zero bytes. The length must be 20 + 24N and the
 *        header padding zero.
 * @return the cloud (x, y, z, intensity), or nullptr on a malformed buffer.
 */
inline pcl::PointCloud<pcl::PointXYZI>::Ptr
mid360ToPointCloud(const char* data, size_t len, double& timestamp)
{
    constexpr size_t HEADER = 20, POINT = 24;
    if (!data || len < HEADER || (len - HEADER) % POINT != 0) return nullptr;
    for (size_t i : {4u, 5u, 6u, 7u, 17u, 18u, 19u})
        if (data[i] != 0) return nullptr;
    std::memcpy(&timestamp, data + 8, sizeof(double));
    if (!std::isfinite(timestamp) || timestamp < 0) return nullptr;  // the u64 stamp cast below needs a sane value
    const size_t n = (len - HEADER) / POINT;
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    cloud->points.reserve(n);
    cloud->header.stamp = static_cast<uint64_t>(timestamp * 1e6);
    const char* ptr = data + HEADER;
    for (size_t i = 0; i < n; ++i, ptr += POINT) {
        float v[4];
        std::memcpy(v, ptr, sizeof v);
        if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) continue;  // dropped: the cloud is dense
        pcl::PointXYZI p;
        p.x = v[0]; p.y = v[1]; p.z = v[2]; p.intensity = v[3];
        cloud->points.push_back(p);
    }
    cloud->width = static_cast<uint32_t>(cloud->points.size()); cloud->height = 1; cloud->is_dense = true;
    return cloud;
}

} // namespace hdl_localization

#endif // BINARY_SERIALIZATION_H
