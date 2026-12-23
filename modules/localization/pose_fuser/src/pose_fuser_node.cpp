#include <dora_nav/source_dora.hpp>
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

#include <dora_nav/dora_c_api.hpp>

#include "pose_fuser.h"
#include "pose_json.h"

namespace {
void send(void* ctx, const char* id, const std::string& s) {
  const uint64_t at = dora_nav::source::clock_ns(CLOCK_MONOTONIC);  // publish witness (test traces only)
  if (dora_send_output(ctx, id, std::strlen(id), s.data(), s.size()) != 0)
    std::cerr << "[pose_fuser] failed to send " << id << "\n";
  else
    dora_nav::runtime_test::trace_send(id, s, at);
}
}  // namespace

int main() {
  void* ctx = init_dora_context_from_env();
  if (ctx == nullptr) { std::cerr << "[pose_fuser] failed to init dora context\n"; return 1; }
  pose_fuser::PoseFuser fuser;
  auto source_bootstrap=dora_nav::source::bootstrap_dora_from_env(ctx);
  const auto source=source_bootstrap?std::optional(source_bootstrap->take_context()):dora_nav::source::source_context_from_env();
  if(source)fuser.configureSource(*source);
  auto emit_invalid=[&](const std::string& reason,const std::string& slot="",std::string_view packet=""){
    if(!source)return;auto basis=slot.empty()?fuser.invalidateSource(reason):fuser.rejectSourcePacket(slot,packet);dora_nav::source::Json value={{"frame","map"}};
    dora_nav::source::attach_basis(value,basis);send(ctx,"map_base",value.dump());
  };
  uint32_t seq_mo = 0, seq_mb = 0;
  size_t bad = 0, uncorrected = 0, resets = 0, n_odom = 0, n_map = 0;
  while (true) {
    void* event = dora_nav::source::next_source_event(ctx,source_bootstrap.get());
    if (event == nullptr) break;
    const auto type = read_dora_event_type(event);
    if (type == DoraEventType_Stop) { free_dora_event(event); break; }
    if (type == DoraEventType_Input) {
      char* id_ptr; size_t id_len; char* data; size_t len;
      read_dora_input_id(event, &id_ptr, &id_len);
      read_dora_input_data(event, &data, &len);
      const std::string id(id_ptr, id_len), msg(data, len);
      double t; Eigen::Isometry3d T;
      try {
      std::optional<dora_nav::source::Basis> basis;
      if(source&&(id=="initialpose"||id=="manual_initialpose")) {
        auto value=dora_nav::source::parse_json_strict(msg);
        if(!dora_nav::source::finite_pose(value)||value.at("header").at("frame_id")!="map")throw std::invalid_argument("reset pose");
        if(fuser.onExecutionReset(dora_nav::source::parse_reset_ref(value.at("reset_ref"))))emit_invalid("localization_reset");
      } else if (id == "odom") {
        Eigen::Vector3d lin, ang;
        std::optional<std::string> session;
        bool valid;
        if (source) {
          const auto packet = dora_nav::source::parse_json_strict(msg);
          basis = pose_fuser::parseSourcePose(packet, "odom");
          valid = pose_fuser::readOdom(packet, t, T, lin, ang);
        } else {
          valid = pose_fuser::parseOdom(msg, t, T, lin, ang, &session, fuser.odomSession().has_value());
        }
        if (!valid) {
          emit_invalid("bad_odometry","odom",msg);
          if (bad++ % 100 == 0)
            std::cerr << "[pose_fuser] bad odom JSON or odom_session (" << len << " bytes), skipped\n";
        } else {
          auto out = fuser.onOdom(t, T, basis, session);
          ++n_odom;
          if(source)fuser.validateOutput(out,dora_nav::source::clock_ns(CLOCK_MONOTONIC));
          if (out.reset && resets++ % 10 == 0)
            std::cerr << "[pose_fuser] odom session changed, clock jumped back or odom gap exceeded the restart threshold: map->odom cleared until "
                         "the next map pose\n";
          if (out.map_odom) send(ctx,"map_odom",out.map_odom_basis?pose_fuser::mapOdomWithBasis(t,seq_mo++,*out.map_odom,*out.map_odom_basis).dump():pose_fuser::mapOdomToJson(t,seq_mo++,*out.map_odom,fuser.odomSession()));
          if (out.map_base) send(ctx,"map_base",out.map_base_basis?pose_fuser::mapBaseWithBasis(t,seq_mb++,*out.map_base,lin,ang,*out.map_base_basis).dump():pose_fuser::mapBaseToJson(t,seq_mb++,*out.map_base,lin,ang,fuser.odomSession()));
          else if(out.map_base_basis){dora_nav::source::Json v={{"frame","map"}};dora_nav::source::attach_basis(v,*out.map_base_basis);send(ctx,"map_base",v.dump());}
        }
      } else if (id == "map_pose") {
        std::string status="CORRECTED";
        if(source){auto value=dora_nav::source::parse_json_strict(msg);basis=pose_fuser::parseSourcePose(value,"map");status=value.at("status").get<std::string>();}
        bool corrected = true;
        if (!pose_fuser::parseMapPose(msg, t, T, corrected)) {
          emit_invalid("bad_correction","correction",msg);
          if (bad++ % 100 == 0) std::cerr << "[pose_fuser] bad map pose JSON (" << len << " bytes), skipped\n";
        } else if (!corrected) {
          ++uncorrected;emit_invalid("uncorrected_pose","correction",msg);
        } else {
          ++n_map;
          auto out = fuser.onMapPose(t,T,basis,status);
          if(source)fuser.validateOutput(out,dora_nav::source::clock_ns(CLOCK_MONOTONIC));
          if(out.map_base_basis){dora_nav::source::Json v={{"frame","map"}};dora_nav::source::attach_basis(v,*out.map_base_basis);send(ctx,"map_base",v.dump());}
          if (out.map_odom) send(ctx,"map_odom",out.map_odom_basis?pose_fuser::mapOdomWithBasis(t,seq_mo++,*out.map_odom,*out.map_odom_basis).dump():pose_fuser::mapOdomToJson(t,seq_mo++,*out.map_odom,fuser.odomSession()));
        }
      }
      }catch(const std::exception&){
        if(source){auto invalid=fuser.rejectSourcePacket(id=="map_pose"?"correction":id,msg);dora_nav::source::Json value={{"frame","map"}};dora_nav::source::attach_basis(value,invalid);send(ctx,"map_base",value.dump());}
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
