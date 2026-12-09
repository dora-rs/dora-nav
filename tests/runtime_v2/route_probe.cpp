// Pure planner/controller/plant qualification. Never creates a Dora context.
// planner_kind "grid" (a differential robot, graph.py TRACER_MINI): the production grid A* (astar_planner_dora), which
// has no direction changes and no replan input; otherwise the hybrid A* of an Ackermann robot (P4A/P4B Hunter).
#include <fstream>
#include <iostream>
#include <cmath>
#include <memory>
#include <nlohmann/json.hpp>
#include "hybrid_planner.h"
#include "hybrid_core.h"
#include "global_planner.h"
#include "planner_core.h"
#include "rpp_controller.h"
using Json=nlohmann::json;
using nav_costmap::Pose2D;
nav_costmap::LaserScan rays(const Pose2D& p,double t){
  nav_costmap::LaserScan s;s.stamp=t;s.angle_min=-M_PI;s.angle_increment=2*M_PI/360;s.range_min=.01;s.range_max=10;
  for(int i=0;i<360;++i){double a=-M_PI+i*2*M_PI/360+p.yaw,c=std::cos(a),d=std::sin(a);double x=c>1e-12?(4.6-p.x)/c:c< -1e-12?-p.x/c:INFINITY;double y=d>1e-12?(3.2-p.y)/d:d< -1e-12?-p.y/d:INFINITY;s.ranges.push_back(std::min(x,y));}return s;
}
// P4B (fixture route_probe.scan == "occupancy_grid"): the same 360-ray scan marched through the real map grid in
// half-cell steps; only occupied cells (100) return, so unknown or off-map space reads as no return.
nav_costmap::LaserScan grid_rays(const nav_costmap::OccupancyGrid& g,const Pose2D& p,double t){
  nav_costmap::LaserScan s;s.stamp=t;s.angle_min=-M_PI;s.angle_increment=2*M_PI/360;s.range_min=.01;s.range_max=10;
  const double step=g.resolution/2;
  for(int i=0;i<360;++i){double a=-M_PI+i*2*M_PI/360+p.yaw,c=std::cos(a),d=std::sin(a),hit=INFINITY;
    for(double r=step;r<=s.range_max;r+=step){
      const int cx=int(std::floor((p.x+r*c-g.origin_x)/g.resolution)),cy=int(std::floor((p.y+r*d-g.origin_y)/g.resolution));
      if(cx<0||cy<0||cx>=g.width||cy>=g.height)continue;
      if(g.at(cx,cy)==100){hit=r;break;}
    }
    s.ranges.push_back(hit);}
  return s;
}
Json qualify(const Json& request){
  const auto& f=request.at("fixture");hybrid_astar::HybridConfig pc;astar_planner::PlannerConfig gc;pure_pursuit::ControllerParams cc;std::string error;
  const std::string kind=request.value("planner_kind",std::string("hybrid"));
  if(kind!="hybrid"&&kind!="grid")throw std::runtime_error("planner_kind");
  const bool grid_planner=kind=="grid";
  if(!(grid_planner?astar_planner::loadPlannerConfig(request.at("planner"),gc,error):hybrid_astar::loadHybridConfig(request.at("planner"),pc,error))||!pure_pursuit::loadControllerParams(request.at("controller"),cc,error))throw std::runtime_error(error);
  nav_costmap::OccupancyGrid grid;
  if(!nav_costmap::loadMapYaml(grid_planner?gc.map_yaml:pc.map_yaml,grid,error))throw std::runtime_error(error);
  const bool grid_scan=f.contains("route_probe")&&f.at("route_probe").value("scan",std::string("box"))=="occupancy_grid";
  // P4B: the plant's raised-cosine heading pulse (plant.py _pulse_yaw) replaces P4A's instant .04 rad jump.
  const bool pulse=f.contains("plant")&&f.at("plant").contains("heading_pulse");
  const double pulse_T=pulse?f.at("plant").at("heading_pulse").at("duration_ns").get<double>()*1e-9:0,pulse_delta=pulse?f.at("plant").at("heading_pulse").at("yaw_delta").get<double>():0;
  // The pulse may carry its own trigger distance: it needs time to build a yaw error before arrival.
  const double perturb_within=pulse?f.at("plant").at("heading_pulse").value("within_m",f.at("controller").at("perturb_at_xy").get<double>()):.10;
  auto pulse_yaw=[&](double tau){tau=std::min(std::max(tau,0.),pulse_T);return pulse_delta/pulse_T*(tau-pulse_T/(2*M_PI)*std::sin(2*M_PI*tau/pulse_T));};
  // sdk_goal (P4B): the controller holds an SDK execution, so arrival is also checked against the requested goal
  // (Nav 60de90cd), as at runtime; P4A fixtures leave it out and keep the unscoped goal.
  const bool sdk_goal=f.contains("route_probe")&&f.at("route_probe").value("sdk_goal",false);
  const Json sdk_execution={{"robot_id","probe"},{"resource","base"},{"task_id","probe-task"},{"backend_goal_id","qualification"},
    {"backend_instance","probe"},{"control_epoch","1"},{"boot_id","probe-boot"},{"hard_deadline_ns","1"},
    {"limits",{{"linear_speed_m_s",f.at("controller").at("linear_speed_m_s")},{"angular_speed_rad_s",f.at("geometry").at("max_angular")}}}};
  const Json execution=sdk_goal?sdk_execution:Json::object();
  Json report={{"planner",kind},{"minimum_turning_radius",grid_planner?0.:pc.minimum_turning_radius},{"routes",Json::object()},{"scan",grid_scan?"occupancy_grid":"box"},{"heading_pulse",pulse},{"sdk_goal",sdk_goal}};
  for(auto route=f.at("routes").begin();route!=f.at("routes").end();++route){
    const auto name=route.key();const auto goal=route.value();Pose2D robot{f.at("start")[0],f.at("start")[1],f.at("start")[2]},target{goal[0],goal[1],goal[2]};
    auto params=cc;params.yaw_goal_tolerance=name=="final_heading"?.02:.20;
    auto route_pc=pc;if(!grid_planner&&name=="final_heading")route_pc.goal_tolerance_yaw=f.at("controller").at("final_heading_planner_yaw_tolerance");
    pure_pursuit::RppController controller(params);
    std::unique_ptr<hybrid_astar::HybridPlanner> planner;std::unique_ptr<hybrid_astar::HybridCore> core;
    std::unique_ptr<astar_planner::GlobalPlanner> grid_global;std::unique_ptr<astar_planner::PlannerCore> grid_core;
    if(grid_planner){grid_global=std::make_unique<astar_planner::GlobalPlanner>(gc,grid);grid_core=std::make_unique<astar_planner::PlannerCore>(*grid_global,gc.replan_period_s);}
    else{planner=std::make_unique<hybrid_astar::HybridPlanner>(route_pc,grid);core=std::make_unique<hybrid_astar::HybridCore>(*planner,pc.replan_period_s,pc.resend_period_s);}
    auto on_pose=[&](double t,const Pose2D& p){if(grid_planner)grid_core->onPose(t,p);else core->onPose(t,p);};
    auto plan_tick=[&](double t){return grid_planner?grid_core->tick(t):core->tick(t);};
    Json row={{"succeeded",false},{"reason","budget_expired"},{"direction_changes",0},{"replans",Json::array()},{"perturbed",false},{"min_v",0.},{"max_v",0.}};
    double pulse_at=-1;
    on_pose(0,robot);
    if(grid_planner?!grid_core->onGoal(0,"qualification",target.x,target.y):!core->onGoal(0,"qualification",target.x,target.y,target.yaw))throw std::runtime_error("planner goal not admitted");
    if(!controller.setGoal(0,"qualification",target.x,target.y,target.yaw,execution))throw std::runtime_error("goal not admitted");
    bool first_path=true,done=false;double measured=0;const double dt=.02;
    for(int step=0;step<9000&&!done;++step){double t=step*dt;
      if(name=="final_heading"&&!row["perturbed"].get<bool>()&&std::hypot(robot.x-target.x,robot.y-target.y)<=perturb_within){
        if(pulse)pulse_at=t;else robot.yaw+=.04;
        row["perturbed"]=true;row["perturbed_at_s"]=t;}
      if(pulse_at>=0)robot.yaw=std::remainder(robot.yaw+pulse_yaw(t-pulse_at)-pulse_yaw(t-dt-pulse_at),2*M_PI);
      on_pose(t,robot);
      if(auto wire=plan_tick(t)){
        auto msg=Json::parse(*wire);std::vector<std::array<double,2>> points;std::vector<int> dirs;
        for(const auto& p:msg.at("poses")){points.push_back({p.at("x"),p.at("y")});dirs.push_back(p.value("dir",1));}
        if(first_path){for(size_t i=1;i<dirs.size();++i)if(dirs[i]!=dirs[i-1])row["direction_changes"]=row["direction_changes"].get<int>()+1;first_path=false;}
        controller.setPath(t,"qualification",points,msg.at("error"),msg.value("reason",std::string()),dirs,msg.value("replan_seq",-1),execution);
      }
      if(step%5==0)controller.onScan(t,grid_scan?grid_rays(grid,robot,t):rays(robot,t));
      auto out=controller.update(t,robot,measured,t);row["last_why"]=out.why;
      // The grid A* takes no replan request (the production Tracer graph wires none): it is only recorded.
      if(out.replan){row["replans"].push_back(out.replan->reason);if(!grid_planner)core->onReplan(t,out.replan->goal_id,out.replan->seq);}
      for(const auto& event:out.events)if(event.state=="SUCCEEDED"||event.state=="ABORTED"||event.state=="CANCELED"){row["succeeded"]=event.state=="SUCCEEDED";row["reason"]=event.reason;row["finished_s"]=t;done=true;if(grid_planner)grid_core->onGoalEnded(t,event.id);else core->onGoalEnded(t,event.id);}
      double scale=1,V=f.at("controller").at("linear_speed_m_s"),W=f.at("geometry").at("max_angular");if(out.v)scale=std::min(scale,V/std::abs(out.v));if(out.w)scale=std::min(scale,W/std::abs(out.w));double v=out.v*scale,w=out.w*scale;
      row["min_v"]=std::min(row["min_v"].get<double>(),v);row["max_v"]=std::max(row["max_v"].get<double>(),v);
      for(int i=0;i<2;++i){double delta=w*dt/2;if(std::abs(w)>1e-12){robot.x+=v/w*(std::sin(robot.yaw+delta)-std::sin(robot.yaw));robot.y-=v/w*(std::cos(robot.yaw+delta)-std::cos(robot.yaw));}else{robot.x+=v*dt/2*std::cos(robot.yaw);robot.y+=v*dt/2*std::sin(robot.yaw);}robot.yaw=std::remainder(robot.yaw+delta,2*M_PI);}measured=v;
    }
    row["final_pose"]={robot.x,robot.y,robot.yaw};report["routes"][name]=row;
  }
  return report;
}
#ifndef ROUTE_PROBE_NO_MAIN
int main(){try{Json request;std::cin>>request;std::cout<<qualify(request).dump()<<std::endl;return 0;}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}}
#endif
