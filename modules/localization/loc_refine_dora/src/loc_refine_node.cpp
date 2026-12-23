#include <dora_nav/source_dora.hpp>
// loc_refine_dora_node (Plan 7 M3): automatic global relocalization as a dora node around LocRefineDriver.
//   argv[1]: ROS-format parameter file (default <module>/config/loc_refine_default.yaml, which has no map_pcd; the
//            robot's file is rendered by tools/profile, apps/<robot>/gen/loc_refine.yaml);
//            env MAP_PCD overrides map_pcd
//   inputs : cloud_body          XYZI, base_footprint, stamped like odom (super_lio_dora/cloud_body, CLOUD_BODY=1)
//            odom                Odometry JSON odom->base_footprint (super_lio_dora/odom); drives the ticks
//            trust               loc_trust_dora/status JSON ({"timestamp", "status"}; 0 = ok)
//            map_pose            pose JSON (hdl_localization_dora/pose; only CORRECTED or status-less poses)
//            manual_initialpose  pose JSON from a person / bridge: it wins, any solve in flight is discarded
//   outputs: initialpose         {"header":{"timestamp","frame_id":"map"},"pose":{...},"source":"loc_refine"}
//            state               {"timestamp","state","reason"} every 0.5 s of data time
//            result              one JSON line per solve (the ROS loc_refine/result keys)
//   exit 2: the map cannot be loaded
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <future>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <dora_nav/dora_c_api.hpp>

#include "driver.h"
#include "driver_config.h"
#include <dora_nav/source_derive.hpp>

using loc_refine_dora::LocRefineDriver;
using superlio_loc_refine::RelocSolver;

namespace {
void send(void* ctx, const char* id, const std::string& s) {
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0)
    std::cerr << "[loc_refine_dora] failed to send " << id << "\n";
}

bool parseXyzi(const char* d, size_t len, double& t, std::vector<Eigen::Vector3f>& pts) {
  if (len < 12) return false;
  uint32_t n;
  std::memcpy(&t, d, 8); std::memcpy(&n, d + 8, 4);
  if (len != 12 + static_cast<size_t>(n) * 16) return false;
  pts.resize(n);
  for (uint32_t i = 0; i < n; ++i) {
    float v[4];
    std::memcpy(v, d + 12 + i * 16, 16);
    pts[i] = Eigen::Vector3f(v[0], v[1], v[2]);
  }
  return true;
}

struct OdomMetadata {
  std::optional<std::string> session;
  std::optional<uint64_t> checksum;
};

// Legacy odometry uses one strict parse for both pose and session metadata.
// Map poses, manual poses and source-mode odometry retain their usual parser.
bool parsePose(std::string_view s, double& t, Eigen::Isometry3d& T, bool require_corrected = false,
               OdomMetadata* odom = nullptr) {
  try {
    const auto j = odom ? dora_nav::source::parse_json_strict(s) : nlohmann::json::parse(s);
    if (odom) {
      odom->session = dora_nav::OdomSession::parse(j);
      if (odom->session && j.contains("cloud_body_fnv1a64")) {
        const auto& hash = j.at("cloud_body_fnv1a64");
        if (!hash.is_number_unsigned()) return false;
        odom->checksum = hash.get<uint64_t>();
      }
    }
    if (require_corrected && j.contains("status") && j["status"] != "CORRECTED") return false;
    t = j.at("header").at("timestamp").get<double>();
    const auto& p = j.at("pose").at("position");
    const auto& o = j.at("pose").at("orientation");
    Eigen::Quaterniond q(o.at("w").get<double>(), o.at("x").get<double>(), o.at("y").get<double>(), o.at("z").get<double>());
    if (q.norm() < 1e-9) return false;
    T = Eigen::Isometry3d::Identity();
    T.linear() = q.normalized().toRotationMatrix();
    T.translation() = Eigen::Vector3d(p.at("x").get<double>(), p.at("y").get<double>(), p.at("z").get<double>());
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

double yawOf(const Eigen::Isometry3d& T) { return std::atan2(T.linear()(1, 0), T.linear()(0, 0)); }

std::string initialPoseJson(const loc_refine_dora::Publish& p) {
  nlohmann::json j;
  j["header"] = {{"timestamp", p.t}, {"frame_id", "map"}};
  j["pose"] = {{"position", {{"x", p.x}, {"y", p.y}, {"z", 0.0}}},
               {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", std::sin(p.yaw / 2)}, {"w", std::cos(p.yaw / 2)}}}};
  j["source"] = "loc_refine";
  if(p.odom_session)j["odom_session"]=*p.odom_session;
  return j.dump();
}
}  // namespace

int main(int argc, char** argv) {
  const std::string cfg_path = argc > 1 ? argv[1] : std::string(LOC_REFINE_DORA_DIR) + "/config/loc_refine_default.yaml";
  loc_refine_dora::DriverConfig cfg;
  if (!loc_refine_dora::loadDriverConfig(cfg_path, cfg)) {
    std::cerr << "[loc_refine_dora] cannot read parameters from " << cfg_path << "\n";
    return 2;
  }
  if (const char* m = std::getenv("MAP_PCD")) cfg.map_pcd = m;
  if (cfg.map_pcd.empty() || !std::ifstream(cfg.map_pcd).good()) {
    std::cerr << "[loc_refine_dora] cannot open map_pcd '" << cfg.map_pcd << "' (set map_pcd or MAP_PCD)\n";
    return 2;
  }
  std::cout << "[loc_refine_dora] parameters " << cfg_path << " | map " << cfg.map_pcd << " | min_inliers "
            << cfg.reloc.min_inliers << " min_overlap " << cfg.reloc.min_overlap << " alt_candidates "
            << cfg.reloc.alt_candidates << std::endl;

  // the map is loaded and preprocessed off the event loop so scans keep accumulating meanwhile (as the ROS node)
  auto solver_future = std::async(std::launch::async, [rp = cfg.reloc, path = cfg.map_pcd]() -> std::shared_ptr<RelocSolver> {
    const auto t0 = std::chrono::steady_clock::now();
    pcl::PointCloud<pcl::PointXYZ> cloud;
    if (pcl::io::loadPCDFile(path, cloud) != 0 || cloud.empty()) return nullptr;
    std::vector<Eigen::Vector3f> pts;
    pts.reserve(cloud.size());
    for (const auto& p : cloud) if (std::isfinite(p.x)) pts.emplace_back(p.x, p.y, p.z);
    auto s = std::make_shared<RelocSolver>(std::move(pts), rp);
    std::cout << "[loc_refine_dora] map " << path << ": " << cloud.size() << " points, solver ready in "
              << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s" << std::endl;
    return s;
  });

  void* ctx = init_dora_context_from_env();
  if (ctx == nullptr) { std::cerr << "[loc_refine_dora] failed to init dora context\n"; return 1; }
  auto source_bootstrap=dora_nav::source::bootstrap_dora_from_env(ctx);
  const auto source=source_bootstrap?std::optional(source_bootstrap->take_context()):dora_nav::source::source_context_from_env();
  std::optional<dora_nav::source::ResetRef> current_reset;
  uint64_t request_seq=0;
  LocRefineDriver driver(cfg, nullptr, true);
  bool solver_set = false;
  double last_state_t = -1e18;
  std::string last_state;
  size_t bad = 0;
  std::vector<Eigen::Vector3f> pts;
  int rc = 0;
  while (true) {
    void* event = dora_nav::source::next_source_event(ctx,source_bootstrap.get());
    if (event == nullptr) break;
    const auto type = read_dora_event_type(event);
    if (type == DoraEventType_Stop) { free_dora_event(event); break; }
    if (type == DoraEventType_Input) {
      char* id_ptr; size_t id_len; char* data; size_t len;
      read_dora_input_id(event, &id_ptr, &id_len);
      read_dora_input_data(event, &data, &len);
      const std::string id(id_ptr, id_len);
      if (!solver_set && solver_future.valid() &&
          solver_future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        auto s = solver_future.get();
        if (!s) {
          std::cerr << "[loc_refine_dora] cannot load map_pcd '" << cfg.map_pcd << "'\n";
          free_dora_event(event); rc = 2; break;
        }
        driver.setSolveFn([s](const std::vector<Eigen::Vector3f>& scan) { return s->solve(scan); });
        solver_set = true;
      }
      double t; Eigen::Isometry3d T;
      if (id == "cloud_body") {
        if (parseXyzi(data, len, t, pts)) {
          std::optional<uint64_t> checksum;
          if (!source) checksum = driver.cloudBodyChecksum(t, std::string_view(data, len));
          driver.onCloudBody(t, pts, checksum);
        } else if (bad++ % 100 == 0) std::cerr << "[loc_refine_dora] bad cloud_body (" << len << " bytes)\n";
      } else if (id == "odom") {
        OdomMetadata odom;
        if (parsePose(std::string_view(data, len), t, T, false, source ? nullptr : &odom)) {
          const auto generation = source ? loc_refine_dora::odomGeneration(std::string(data, len)) : std::nullopt;
          if (!driver.onOdom(t, T, generation, odom.session, odom.checksum)) {
            free_dora_event(event);
            continue;
          }
          if (const auto p = driver.tick(t)) {
            auto proposal=dora_nav::source::parse_json_strict(initialPoseJson(*p));
            if(source) {
              if(!p->base_reset_ref||request_seq==UINT64_MAX) {free_dora_event(event);continue;}
              proposal["request_ref"]=dora_nav::source::encode_reset_ref({source->output.source_id,source->output.source_instance,++request_seq});
              proposal["base_reset_ref"]=dora_nav::source::encode_reset_ref(*p->base_reset_ref);
            }
            send(ctx, "initialpose", proposal.dump());
            std::cout << "[loc_refine_dora] initial pose (" << p->x << ", " << p->y << ", " << p->yaw * 180 / M_PI
                      << " deg)" << std::endl;
          }
          for (const auto& r : driver.takeResults()) { send(ctx, "result", r); std::cout << "[loc_refine_dora] result " << r << std::endl; }
          const std::string st = to_string(driver.state()) + " " + driver.reason();
          if (t - last_state_t >= 0.5 || st != last_state) {
            nlohmann::json j = {{"timestamp", t}, {"state", to_string(driver.state())}, {"reason", driver.reason()}};
            if(!source&&driver.odomSession())j["odom_session"]=*driver.odomSession();
            send(ctx, "state", j.dump());
            if (st != last_state) std::cout << "[loc_refine_dora] state " << st << std::endl;
            last_state_t = t; last_state = st;
          }
        } else if (bad++ % 100 == 0) {
          std::cerr << "[loc_refine_dora] bad odom JSON, odom_session or cloud checksum\n";
        }
      } else if (id == "trust") {
        try {
          const auto j = nlohmann::json::parse(std::string(data, len));
          driver.onTrust(j.at("timestamp").get<double>(), j.at("status").get<int>() == 0,source?std::nullopt:dora_nav::OdomSession::parse(j));
        } catch (const std::exception&) {
          if (bad++ % 100 == 0) std::cerr << "[loc_refine_dora] bad trust JSON\n";
        }
      } else if (id == "map_pose") {
        if (parsePose(std::string(data, len), t, T, true)) driver.onMapPose(t, T.translation().x(), T.translation().y(), yawOf(T));
      } else if (id == "manual_initialpose"||id=="initialpose") {
        bool accepted=true;
        if(source) {
          try {
            auto value=dora_nav::source::parse_json_strict(std::string_view(data,len));
            if(!dora_nav::source::finite_pose(value)||value.at("header").at("frame_id")!="map")throw std::invalid_argument("reset pose");
            auto ref=dora_nav::source::parse_reset_ref(value.at("reset_ref"));
            auto binding=source->policy.bindings.find(ref.source_id);
            if(binding==source->policy.bindings.end()||binding->second!=ref.source_instance)throw std::invalid_argument("reset binding");
            if(current_reset&&(ref.source_id!=current_reset->source_id||ref.source_instance!=current_reset->source_instance||ref.seq<=current_reset->seq))accepted=false;
            if(accepted){current_reset=ref;driver.onExecutionReset(ref);}
          }catch(const std::exception&){accepted=false;driver.onExecutionReset({});}
        }
        if (accepted&&parsePose(std::string(data, len), t, T)) {
          std::cout << "[loc_refine_dora] manual initial pose -- it wins, any automatic solve is discarded" << std::endl;
          driver.onManualInitialPose(t);
        }
      }
    }
    free_dora_event(event);
  }
  std::cout << "[loc_refine_dora] stop | state " << to_string(driver.state()) << " (" << driver.reason()
            << "), clouds without odom " << driver.droppedClouds() << ", restarts " << driver.restarts() << std::endl;
  free_dora_context(ctx);
  return rc;
}
