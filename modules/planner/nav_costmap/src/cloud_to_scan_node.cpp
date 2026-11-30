// cloud_to_scan_dora_node (Plan 7 M4): point cloud -> 2D laser scan for the obstacle layer and the collision stop zone
// (pointcloud_to_laserscan semantics; Tracer values from superlio_bringup scan_tracer.yaml are the defaults).
//   argv[1]: optional JSON {"z_min","z_max","range_min","range_max","angle_min","angle_max","increment",
//            "self_filter":[[x,y]..]} (self_filter: the footprint grown by obstacles.self_filter_margin, rendered by
//            tools/profile only when the profile sets it; points inside are the robot's own body and are dropped)
//   input  : cloud  XYZI binary [f64 stamp][u32 n][n x (x, y, z, i) f32], in base_footprint (super_lio_dora cloud_body)
//   output : scan   LaserScan binary (laser_scan.h), same stamp
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

extern "C" {
#include "node_api.h"
}

#include "cloud_to_scan.h"

using namespace nav_costmap;

int main(int argc, char** argv) {
  ScanParams p;
  if (argc > 1) {
    std::ifstream f(argv[1]);
    nlohmann::json j;
    try { if (!f) throw std::runtime_error("missing"); f >> j; } catch (const std::exception&) {
      std::cerr << "[cloud_to_scan] cannot read parameters " << argv[1] << "\n";
      return 2;
    }
    p.z_min = j.value("z_min", p.z_min); p.z_max = j.value("z_max", p.z_max);
    p.range_min = j.value("range_min", p.range_min); p.range_max = j.value("range_max", p.range_max);
    p.angle_min = j.value("angle_min", p.angle_min); p.angle_max = j.value("angle_max", p.angle_max);
    p.increment = j.value("increment", p.increment);
    if (j.contains("self_filter")) {
      try {
        for (const auto& v : j["self_filter"]) p.self_filter.push_back({v.at(0).get<double>(), v.at(1).get<double>()});
      } catch (const std::exception& e) {
        std::cerr << "[cloud_to_scan] " << argv[1] << ": self_filter: " << e.what() << "\n";
        return 2;
      }
      if (p.self_filter.size() < 3) { std::cerr << "[cloud_to_scan] " << argv[1] << ": self_filter needs >= 3 vertices\n"; return 2; }
    }
  }
  std::cout << "[cloud_to_scan] z " << p.z_min << ".." << p.z_max << " m, range " << p.range_min << ".." << p.range_max
            << " m, angle " << p.angle_min << ".." << p.angle_max << " step " << p.increment
            << (p.self_filter.empty() ? std::string(", no self-filter")
                                      : ", self-filter polygon of " + std::to_string(p.self_filter.size()) + " vertices")
            << std::endl;
  void* ctx = init_dora_context_from_env();
  if (!ctx) { std::cerr << "[cloud_to_scan] no dora context\n"; return 1; }
  unsigned long bad = 0, n = 0;
  while (true) {
    void* ev = dora_next_event(ctx);
    if (!ev) break;
    const auto ty = read_dora_event_type(ev);
    if (ty == DoraEventType_Stop) { free_dora_event(ev); break; }
    if (ty != DoraEventType_Input) { free_dora_event(ev); continue; }
    char* data; size_t len; read_dora_input_data(ev, &data, &len);
    uint32_t k = 0; double t = 0;
    if (len >= 12) { std::memcpy(&t, data, 8); std::memcpy(&k, data + 8, 4); }
    if (len < 12 || len != 12 + static_cast<size_t>(k) * 16) {
      if (bad++ % 100 == 0) std::cerr << "[cloud_to_scan] bad XYZI message (" << len << " bytes)\n";
    } else {
      std::vector<float> xyzi(static_cast<size_t>(k) * 4);
      std::memcpy(xyzi.data(), data + 12, xyzi.size() * 4);
      const std::string out = serializeScan(cloudToScan(t, xyzi.data(), k, p));
      if (dora_send_output(ctx, "scan", 4, out.data(), out.size()) != 0) std::cerr << "[cloud_to_scan] send failed\n";
      if (++n % 100 == 1) std::cout << "[cloud_to_scan] scan #" << n << " from " << k << " points" << std::endl;
    }
    free_dora_event(ev);
  }
  free_dora_context(ctx);
  return 0;
}
