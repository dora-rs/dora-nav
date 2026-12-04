// stdin-only fixture bridge: real production codecs, PoseFuser and TrustNodeCore.
#include <iostream>
#include <cstring>
#include "pose_fuser.h"
#include "pose_json.h"
#include "trust_node_core.h"
#include "laser_scan.h"
#include <dora_nav/source_packet.hpp>
using namespace dora_nav::source;
std::string unhex(const std::string& s){if(s.size()%2)throw std::invalid_argument("hex");std::string out;for(size_t i=0;i<s.size();i+=2)out+=char(std::stoul(s.substr(i,2),nullptr,16));return out;}
SourceContext context(const std::string& name){
  SourceContext c;c.output.source_id=name;c.output.source_instance=name+"-i";c.output.boot_id="boot";c.output.simulated=true;c.output.config_revision="p4a-v1";
  c.policy.boot_id="boot";c.policy.simulated=true;c.tick_timeout_ns=500000000;
  for(auto s:{"imu","rslidar","super_lio","hdl","pose_fuser","loc_trust"})c.policy.bindings[s]=std::string(s)+"-i";
  c.policy.bindings["super_lio.cloud"]="super_lio-i";c.policy.bindings["pose_fuser.transform"]="pose_fuser-i";c.policy.bindings["navcmd"]="nav-i";
  auto add=[&](const std::string& prefix,uint64_t age){c.policy.roles[prefix+".imu"]={age,100000000};c.policy.roles[prefix+".lidar"]={age,300000000};};
  if(name=="pose_fuser"){add("odom",500000000);add("correction",1000000000);add("alignment",1000000000);}
  else{add("odom",500000000);add("cloud",600000000);add("correction",1000000000);add("transform.correction",1000000000);add("transform.alignment",1000000000);add("robot_at_transform",1000000000);}
  return c;
}
int main(){try{
  Json req;std::cin>>req;auto fc=context("pose_fuser"),tc=context("loc_trust");
  pose_fuser::PoseFuser f;f.configureSource(fc);loc_trust_dora::TrustParams tp;tp.max_std_xy=1.;tp.max_std_yaw_deg=10.;
  loc_trust_dora::LioParams lp;lp.require_scan=true;loc_trust_dora::TrustNodeCore trust(tp,lp,{});trust.configureSource(tc);
  auto reset=parse_reset_ref(req.at("reset").at("reset_ref"));f.onExecutionReset(reset);trust.onExecutionReset(reset);
  Json result={{"valid",false},{"rejected",0},{"status",2},{"first_normal_at_ns",nullptr}};uint64_t now=1000000000;Json last_pose;
  for(const auto& e:req.at("events")){
    now=e.at("at").get<uint64_t>();std::string port=e.at("port"),wire=unhex(e.at("wire"));
    pose_fuser::FuserOutput out;double t=0;Eigen::Isometry3d pose;Eigen::Vector3d lin,ang;
    try {
      if(port=="cloud_body_execution"){
        auto packet=unwrap_cloud(wire,64*1024*1024);if(packet.frame!="base_footprint")throw std::invalid_argument("cloud frame");
        std::memcpy(&t,packet.raw.data(),8);trust.onCloud(t,packet.basis);
      }else{
        auto j=parse_json_strict(wire);auto b=pose_fuser::parseSourcePose(j,port=="odom"?"odom":"map");
        bool ok=false;if(port=="odom")ok=pose_fuser::parseOdom(wire,t,pose,lin,ang);else{bool corrected;ok=pose_fuser::parseMapPose(wire,t,pose,corrected)&&corrected;}
        if(!ok)throw std::invalid_argument("pose geometry");
        loc_trust_dora::Pose2 p{pose.translation().x(),pose.translation().y(),std::atan2(pose(1,0),pose(0,0))};
        if(port=="odom"){out=f.onOdom(t,pose,b);trust.onOdom(t,p,b);}
        else{out=f.onMapPose(t,pose,b,j.at("status"));trust.onMapPose(t,j.at("status"),j.at("fitness").get<double>(),j.at("std_xy"),j.at("std_yaw_deg"),b);}
        f.validateOutput(out,now);
        if(out.map_odom&&out.map_odom_basis){const auto& m=*out.map_odom;trust.onMapOdom(t,{m.translation().x(),m.translation().y(),std::atan2(m(1,0),m(0,0))},*out.map_odom_basis);}
        if(out.map_base&&out.map_base_basis)last_pose=pose_fuser::mapBaseWithBasis(t,1,*out.map_base,lin,ang,*out.map_base_basis);
      }
    }catch(const std::exception&){result["rejected"]=result["rejected"].get<int>()+1;const std::string slot=port=="map_pose"?"correction":port=="cloud_body_execution"?"cloud":"odom";trust.rejectSourcePacket(slot,wire);if(slot!="cloud")f.rejectSourcePacket(slot,wire);}
    trust.onTick(now);auto status=trust.executionStatus(now,tc.policy);
    if(status.valid&&result["first_normal_at_ns"].is_null())result["first_normal_at_ns"]=now;
  }
  if(req.contains("reset_after")){reset=parse_reset_ref(req.at("reset_after").at("reset_ref"));trust.onExecutionReset(reset);f.onExecutionReset(reset);}
  if(req.value("replay_correction",false)){
    for(auto it=req.at("events").rbegin();it!=req.at("events").rend();++it)if(it->at("port")=="map_pose"){
      auto wire=unhex(it->at("wire"));auto j=parse_json_strict(wire);double t;Eigen::Isometry3d pose;bool corrected;
      if(pose_fuser::parseMapPose(wire,t,pose,corrected)){
        auto b=pose_fuser::parseSourcePose(j,"map");auto out=f.onMapPose(t,pose,b,"CORRECTED");
        trust.onMapPose(t,"CORRECTED",.01,.4,4.,b);
        result["replayed_correction_valid"]=out.map_odom_basis&&out.map_odom_basis->valid;
      }break;
    }
  }
  now+=req.value("expire_ns",uint64_t(0));trust.onTick(now);auto b=trust.executionStatus(now,tc.policy);auto status=trust.poll(0);
  result["valid"]=b.valid;result["basis"]=encode_basis(b);result["status"]=status?status->status:2;result["pose"]=last_pose;
  if(req.contains("cloud")){auto packet=unwrap_cloud(unhex(req.at("cloud")),64*1024*1024);double t;std::memcpy(&t,packet.raw.data(),8);result["cloud_stamp"]=t;result["cloud_points"]=read_u32(packet.raw,8);}
  if(req.contains("scan")){auto raw=unhex(req.at("scan"));nav_costmap::LaserScan scan;if(!nav_costmap::parseScan(reinterpret_cast<const uint8_t*>(raw.data()),raw.size(),scan))throw std::invalid_argument("scan");result["scan_points"]=scan.ranges.size();}
  std::cout<<result.dump()<<std::endl;return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}}
