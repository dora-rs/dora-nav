#pragma once
#include <nlohmann/json.hpp>
using J=nlohmann::json;
inline J binding(){return {{"robot_id","r"},{"resource","base"},{"boot_id","boot"},{"backend_instance","nav"},{"gate_instance","gate"},{"driver_instance","driver"},{"graph_id","graph"}};}
inline J stamp(uint64_t t){return {{"clock_domain","boot"},{"value_ns",std::to_string(t)},{"uncertainty_ns","0"}};}
inline J request(std::string op="stop",uint64_t epoch=1){return {{"binding",binding()},{"simulated",true},{"kind","revoke"},{"operation_id",op},{"control_epoch",std::to_string(epoch)},{"stop_revision","0"}};}
inline J ack(uint64_t at=10){return {{"request",request()},{"fence_seq","1"},{"applied_fence_seq","1"},{"ack_at_ns",std::to_string(at)},{"receipt",{{"robot_id","r"},{"resource","base"},{"backend_instance","nav"},{"control_epoch","1"},{"revoked",true}}}};}
inline J fence_context(uint64_t at=12){return {{"ack",ack()},{"receipt_ns",std::to_string(at)},{"receipt_boot_id","boot"}};}
inline J window_policy(){J roles=J::object();for(auto r:{"system","linear_motion","yaw_motion"})roles[r]={{"source_id",r},{"source_instance",std::string(r)+"-instance"},{"max_age_ns","100"},{"max_gap_ns","30"},{"error_bound",0.}};return {{"simulated",true},{"feedback_source","chassis"},{"window_ns","10"},{"history_capacity",32},{"stop_linear",.01},{"stop_angular",.01},{"sources",roles}};}
inline J feedback(uint64_t seq,uint64_t t){
 J sources=J::object();for(auto r:{"system","linear_motion","yaw_motion"})sources[r]={{"source_id",r},{"source_instance",std::string(r)+"-instance"},{"seq",std::to_string(seq)},{"valid",true},{"source_timestamp",stamp(t)},{"values",J::object()}};
 sources["system"]["values"]={{"vehicle_state",0},{"control_mode",0},{"battery_v",24.},{"error_code",0}};
 sources["linear_motion"]["values"]={{"linear_m_s",0.}};sources["yaw_motion"]["values"]={{"yaw_rad_s",0.}};
 return {{"v",2},{"kind","feedback"},{"binding",binding()},{"simulated",true},{"source_id","chassis"},{"sample_seq",std::to_string(seq)},{"valid",true},{"reason","observed"},{"armed",false},{"fault_clear",true},{"local_reset_ready",true},{"source_timestamp",stamp(t)},{"linear_speed_m_s",0.},{"angular_speed_rad_s",0.},{"sources",sources},{"authorization",{{"state","disarmed"},{"control_epoch","1"},{"attempt_id",nullptr},{"gate_instance","gate"},{"applied_fence_seq","1"},{"last_fence",{{"request",request()},{"fence_seq","1"},{"applied_fence_seq","1"}}}}},{"measurement_error",{{"linear_m_s",0.},{"angular_rad_s",0.}}}};
}
