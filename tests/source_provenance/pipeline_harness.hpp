#pragma once
// An in-process connection of real wrappers. Geometry is deliberately synthetic:
// this proves lineage and refusal, not NDT or inertial estimation accuracy.
#include "data_wrapper.h"
#include "wire_format.h"
#include "execution_source.h"
#include "execution_source.hpp"
#include "point_cloud_format.hpp"
#include "execution_basis.hpp"
#include "pose_fuser.h"
#include "pose_json.h"
#include "trust_node_core.h"
#include "execution_pose.h"
namespace pipeline {
using namespace dora_nav::source;
inline SourceConfig config(std::string id,uint64_t base=0){SourceConfig c;c.source_id=id;c.source_instance=id+"-instance";c.boot_id="pipeline-boot";c.config_revision="offline";c.frame=id=="imu"?"imu":"base_footprint";c.simulated=true;c.sample_delay_bound_ns=0;c.clock_step_bound_ns=1;c.mapping={"host-realtime",c.boot_id,int64_t(base),0,0,UINT64_MAX,true};return c;}
inline SourcePolicy policy(std::initializer_list<std::string> prefixes){SourcePolicy p;p.boot_id="pipeline-boot";p.simulated=true;for(auto s:{"imu","lidar","lio","hdl","fuser","trust","navcmd"})p.bindings[s]=std::string(s)+"-instance";p.bindings["fuser.transform"]="fuser-instance";for(auto& prefix:prefixes)for(auto role:{"imu","scan"})p.roles[prefix+role]={500000000,15000000};return p;}
inline SourceContext context(std::string id,SourcePolicy policy){SourceContext c;c.output=config(id);c.policy=std::move(policy);c.tick_timeout_ns=200000000;return c;}
inline ResetRef reset(uint64_t n=1){return {"navcmd","navcmd-instance",n};}
inline Json policy_json(const SourcePolicy& p){Json roles=Json::object();for(auto& [name,r]:p.roles)roles[name]={{"max_age_ns",std::to_string(r.max_age_ns)},{"max_gap_ns",std::to_string(r.max_gap_ns)}};return {{"bindings",p.bindings},{"roles",roles}};}
struct Result {uint64_t now;Json pose,trust,status,goal;SourcePolicy pose_policy,trust_policy;ResetRef current_reset;};
inline Result run(const std::string& scenario) {
  const uint64_t base=scenario=="LargeTimestamp"?9007199254740993ULL:0;
  auto leaf_policy=policy({""});auto fpolicy=policy({"odom.","correction.","alignment."});
  auto tpolicy=policy({"odom.","cloud.","correction.","transform.correction.","transform.alignment.","robot_at_transform."});
  LI2Sup::DataWrapper lio;lio.configureSource(config("lio"),leaf_policy);
  LI2Sup::ESKF::Ptr filter(new LI2Sup::ESKF());filter->init_=true;lio.setESKF(filter);
  LI2Sup::g_odom_robo=BASIC::SE3(BASIC::M3(BASIC::M3::Identity()),BASIC::V3(BASIC::V3::Zero()));
  hdl_execution::HdlBasisState hdl(context("hdl",leaf_policy),true);hdl.beginReset(reset());
  pose_fuser::PoseFuser fuser;fuser.configureSource(context("fuser",fpolicy));fuser.onExecutionReset(reset());
  loc_trust_dora::LioParams lp;lp.require_scan=true;
  loc_trust_dora::TrustNodeCore trust({1.,10.},lp,{});trust.configureSource(context("trust",tpolicy));trust.onExecutionReset(reset());
  pure_pursuit::ExecutionPoseCache cache(fpolicy);cache.onExecutionReset(reset());
  Json odom,pose,trust_json;std::optional<Basis> cloud_basis;std::vector<char> body;
  // The published NavState below is explicitly synthetic; the ESKF is exercised
  // only to establish its real consumed integration boundary, never to assert accuracy.
  lio.on_odom_source=[&](double t,const Eigen::Vector3d& p,const Eigen::Quaterniond& q,const Eigen::Vector3d& v,const Basis& b){odom=super_lio_dora::odomWithBasis(t,uint32_t(b.seq),p,q,v,Eigen::Vector3d::Zero(),"odom","base_footprint",b);};
  lio.on_cloud_body_source=[&](const BASIC::CloudPtr& pc,double t,const Basis& b){auto raw=super_lio_dora::cloudToXyzi(t,pc);body=wrap_cloud("XYZI","base_footprint",b,{raw.data(),raw.size()});cloud_basis=b;};
  uint64_t imu_sequence=0,imu_index=99,now=0;Basis latest_imu;auto identity=Eigen::Isometry3d::Identity();
  LI2Sup::MeasureGroup group; // Core reuses this while waiting for the next IMU.
  for(uint64_t frame=0;frame<35;++frame) {
    const double start=1.+double(frame)*.1;const double end=start+.09;
    auto lidar_config=config("lidar",base);if(scenario=="WrongMode"&&frame>=25)lidar_config.simulated=false;
    struct Point{float x=1,y=0,z=0,intensity=1;double timestamp;uint16_t ring=0;};std::vector<Point> points;
    for(int i=0;i<10;++i){Point p;p.timestamp=start+i*.01;points.push_back(p);}
    rslidar_dora::CaptureIdentity capture{lidar_config,frame+1,base+uint64_t(end*1e9),1,false,true,""};
    auto scan=rslidar_dora::makeCloudBasis(capture,rslidar_dora::scanTimeRange(points),lidar_config);
    auto raw=rslidar_dora::serializeXyzitrr(frame+1,start,points);auto packet=wrap_cloud("XYZITRR","base_footprint",scan,{raw.data(),raw.size()});
    auto decoded=unwrap_cloud({packet.data(),packet.size()},1024*1024);
    double stamp;std::vector<super_lio_dora::XyzitrrPoint> decoded_points;LI2Sup::LidarData data;
    if(!super_lio_dora::parseXyzitrr(decoded.raw.data(),decoded.raw.size(),stamp,decoded_points)||!super_lio_dora::xyzitrrToLidarData(stamp,decoded_points,1,0,100,data))throw std::runtime_error("pipeline raw decode");
    lio.push_lidar(data,decoded.basis);
    std::vector<Basis> hdl_imu;
    while(imu_index<110+frame*10) {
      ++imu_index;
      if(scenario=="FrozenImu"&&frame>=25)continue;
      if(scenario=="InternalGapPropagation"&&frame==34&&imu_index==445)continue;
      ++imu_sequence;const uint64_t ns=base+imu_index*10000000ULL;
      wit::ImuSample sample;sample.t=double(imu_index)*.01;sample.acc[2]=1.;
      auto ic=config("imu",base);wit::PollTiming timing{ns,ns,ns,"offline",ns};
      auto message=wit::imuWithBasis(sample,timing,ic,imu_sequence);auto text=message.dump();LI2Sup::IMUData imu;
      if(!super_lio_dora::parseImuJson(text.data(),text.size(),imu))throw std::runtime_error("pipeline imu decode");
      latest_imu=parse_basis(message.at("basis"));lio.push_imu(imu,latest_imu);hdl_imu.push_back(latest_imu);
    }
    now=base+(111+frame*10)*10000000ULL;
    if(lio.sync_measure(group)) {
      filter->SetObsTime(group.lidar.end_time);for(auto& imu:group.imu)filter->Predict(imu);
      LI2Sup::NavState synthetic(group.lidar.end_time);lio.pub_odom(synthetic);
      BASIC::CloudPtr cloud(new BASIC::PointCloudType());BASIC::PointType pt;pt.x=1;pt.y=0;pt.z=0;pt.intensity=1;cloud->push_back(pt);lio.pub_cloud_world(cloud,group.lidar.end_time);
      auto b=parse_basis(odom.at("basis"));auto out=fuser.onOdom(group.lidar.end_time,identity,b);
      trust.onOdom(group.lidar.end_time,{0,0,0},b);
      if(!body.empty()){auto cloud=unwrap_cloud({body.data(),body.size()},1024*1024);double t;std::memcpy(&t,cloud.raw.data(),8);trust.onCloud(t,cloud.basis);}
      if(out.map_base_basis){fuser.validateOutput(out,now);pose=pose_fuser::mapBaseWithBasis(group.lidar.end_time,uint32_t(frame+1),identity,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),*out.map_base_basis);}
    }
    if(!(scenario=="FrozenCorrection"&&frame>=25)) {
      auto work=hdl.capture(decoded.basis);work.consumed_imu=hdl_imu;
      if(work.consumed_imu.empty()&&latest_imu.valid)work.consumed_imu={latest_imu};
      auto geometry=Json::parse(pose_fuser::mapOdomToJson(data.end_time,uint32_t(frame+1),identity));
      auto corrected=hdl.finish(work,"CORRECTED",geometry);
      if(corrected){hdl.tick(now);if(!hdl.publishable(*corrected,now))corrected->valid=false;
        auto out=fuser.onMapPose(data.end_time,identity,*corrected,"CORRECTED");
        trust.onMapPose(data.end_time,"CORRECTED",.01,.4,4.,*corrected);
        if(out.map_odom_basis)trust.onMapOdom(data.end_time,{0,0,0},*out.map_odom_basis);
      }
    }
    trust.onTick(now);auto b=trust.executionStatus(now,tpolicy);auto diagnostic=trust.poll(0);
    trust_json={{"timestamp",diagnostic?diagnostic->t:0.},{"status",diagnostic?diagnostic->status:2},{"reason",diagnostic?diagnostic->reason:"uninitialized"},{"lio",{{"status",diagnostic?diagnostic->lio_status:2},{"reason",diagnostic?diagnostic->lio_reason:"uninitialized"}}}};attach_basis(trust_json,b);
    if(!pose.is_null())cache.observe(pose,now);
  }
  auto ref=reset();
  if(scenario=="OldResetResult") {ref=reset(2);hdl.beginReset(ref);fuser.onExecutionReset(ref);trust.onExecutionReset(ref);cache.onExecutionReset(ref);attach_basis(trust_json,trust.executionStatus(now,tpolicy));}
  if(scenario=="AllInputsAndTicksStop")now+=1000000000ULL;
  Json execution={{"robot_id","r1"},{"resource","base"},{"task_id","pipeline-task"},{"backend_goal_id","pipeline-goal"},{"backend_instance","pipeline-nav"},{"control_epoch","2"},{"boot_id","pipeline-boot"},{"hard_deadline_ns",std::to_string(now+1000000000ULL)},{"limits",{{"linear_speed_m_s",.2},{"angular_speed_rad_s",.3}}}};
  Json goal={{"id","pipeline-goal"},{"source","sdk"},{"frame","map"},{"x",0.},{"y",0.},{"execution",execution}};
  pure_pursuit::ControllerParams params;params.use_collision_detection=false;params.scan_timeout_s=0;
  pure_pursuit::RppController ctl(params);ctl.setGoal(0,"pipeline-goal",0,0,std::nullopt,execution);ctl.setPath(0,"pipeline-goal",{{0,0},{0,0}},false,"",{},-1,execution);
  auto output=pure_pursuit::updateScoped(ctl,cache,0,now);if(output.events.empty())throw std::runtime_error("pipeline controller event");auto event=output.events.back();
  Json status={{"id",event.id},{"state",event.state},{"reason",event.reason},{"execution",event.execution}};
  if(!event.result.is_null())status["result"]=event.result;if(!event.arrival.is_null())status["arrival"]=event.arrival;
  return {now,pose,trust_json,status,goal,fpolicy,tpolicy,ref};
}
inline Json wire(const std::string& name,const Result& r) {
  Json profile={{"robot_id","r1"},{"resource","base"},{"simulation",true},{"definition_version","pipeline-1"},
    {"endpoint",{{"host","127.0.0.1"},{"port",12001},{"timeout_s",.2},{"token_env","OFFLINE_UNUSED"}}},
    {"versions",{{"schema","robot-exec/1"},{"nav_api","nav-exec/1"},{"nav","offline"},{"core","offline"},{"package","offline"}}},
    {"frames",{"map"}},{"limits",{{"linear_speed_m_s",.5},{"angular_speed_rad_s",.8}}},
    {"sources",{{"pose","fuser"},{"localization","trust"},{"chassis","fixture-chassis"},{"clock","local_boot_monotonic"}}},
    {"max_state_age_ns",1000000000ULL},{"source_validation",{{"protocol","nav-source/1"},{"policy",{{"pose",policy_json(r.pose_policy)},{"localization",policy_json(r.trust_policy)}}}}}};
  Json gate={{"robot_id","r1"},{"resource","base"},{"boot_id","pipeline-boot"},{"backend_instance","pipeline-nav"},{"control_epoch","2"},{"armed",true},{"reason","awaiting_lease"}};
  Json chassis={{"source_id","fixture-chassis"},{"source_timestamp",encode_time({r.now,0,"pipeline-boot"})},{"valid",true},{"simulated",true},{"fault_clear",true}};
  auto source=[&](Json v){return Json{{"value",v},{"received_at_ns",std::to_string(r.now)}};};
  Json description=gate;description["source_protocol"]="nav-source/1";description["operations"]={"dispatch","lookup","cancel","read_state","renew","retire","revoke","rearm","state","evidence"};
  return {{"name",name},{"now_ns",std::to_string(r.now)},{"boot_id","pipeline-boot"},{"profile",profile},{"describe",description},
    {"read_state",{{"gate",gate},{"reset_ref",encode_reset_ref(r.current_reset)},{"sources",{{"pose",source(r.pose)},{"localization",source(r.trust)},{"chassis",source(chassis)}}}}},
    {"goal",r.goal},{"goal_status",r.status}};
}
}
