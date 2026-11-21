// pose_fuser_node (Plan 7 M2): dora node around PoseFuser.
//   inputs : odom      Odometry JSON, odom -> base_footprint (super_lio_dora/odom)
//            map_pose  pose JSON, map -> base_footprint at a scan time (hdl_localization_dora/pose); a pose whose
//                      "status" is not CORRECTED (UKF prediction only) does not update map->odom
//   outputs: map_odom  map -> odom, each time it is recomputed
//            map_base  Odometry JSON, map -> base_footprint for every odom message (twist copied from odom,
//                      base frame), once a map pose has been matched
// map->odom is held when map poses stop; judging whether it is still trustworthy is loc_trust's job (Plan 7 M3).
#include <cstring>
#include <iostream>
#include <string>

extern "C" {
#include "node_api.h"
}

#include "pose_fuser.h"
#include "pose_json.h"

namespace {
void send(void* ctx, const char* id, const std::string& s) {
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0)
    std::cerr << "[pose_fuser] failed to send " << id << "\n";
}
}  // namespace

int main() {
  void* ctx = init_dora_context_from_env();
  if (ctx == nullptr) { std::cerr << "[pose_fuser] failed to init dora context\n"; return 1; }
  pose_fuser::PoseFuser fuser;
  uint32_t seq_mo = 0, seq_mb = 0;
  size_t bad = 0, uncorrected = 0, resets = 0, n_odom = 0, n_map = 0;
  while (true) {
    void* event = dora_next_event(ctx);
    if (event == nullptr) break;
    const auto type = read_dora_event_type(event);
    if (type == DoraEventType_Stop) { free_dora_event(event); break; }
    if (type == DoraEventType_Input) {
      char* id_ptr; size_t id_len; char* data; size_t len;
      read_dora_input_id(event, &id_ptr, &id_len);
      read_dora_input_data(event, &data, &len);
      const std::string id(id_ptr, id_len), msg(data, len);
      double t; Eigen::Isometry3d T;
      if (id == "odom") {
        Eigen::Vector3d lin, ang;
        if (!pose_fuser::parseOdom(msg, t, T, lin, ang)) {
          if (bad++ % 100 == 0) std::cerr << "[pose_fuser] bad odom JSON (" << len << " bytes), skipped\n";
        } else {
          ++n_odom;
          const auto out = fuser.onOdom(t, T);
          if (out.reset && resets++ % 10 == 0)
            std::cerr << "[pose_fuser] odom clock jumped back or odom restarted (gap > 0.5 s): map->odom cleared until "
                         "the next map pose\n";
          if (out.map_odom) send(ctx, "map_odom", pose_fuser::mapOdomToJson(t, seq_mo++, *out.map_odom));
          if (out.map_base) send(ctx, "map_base", pose_fuser::mapBaseToJson(t, seq_mb++, *out.map_base, lin, ang));
        }
      } else if (id == "map_pose") {
        bool corrected = true;
        if (!pose_fuser::parseMapPose(msg, t, T, corrected)) {
          if (bad++ % 100 == 0) std::cerr << "[pose_fuser] bad map pose JSON (" << len << " bytes), skipped\n";
        } else if (!corrected) {
          ++uncorrected;
        } else {
          ++n_map;
          const auto out = fuser.onMapPose(t, T);
          if (out.map_odom) send(ctx, "map_odom", pose_fuser::mapOdomToJson(t, seq_mo++, *out.map_odom));
        }
      }
    }
    free_dora_event(event);
  }
  std::cout << "[pose_fuser] stop | odom " << n_odom << ", map poses " << n_map << " (+" << uncorrected
            << " not CORRECTED, ignored), unmatched " << fuser.dropped() << ", bad JSON " << bad << ", clock resets "
            << resets << std::endl;
  free_dora_context(ctx);
  return 0;
}
