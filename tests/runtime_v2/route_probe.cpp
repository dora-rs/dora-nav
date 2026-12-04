// Pure planner/controller/plant qualification. Never creates a Dora context.
#include <fstream>
#include <iostream>
#include <cmath>
#include <nlohmann/json.hpp>
#include "hybrid_planner.h"
#include "hybrid_core.h"
#include "rpp_controller.h"
using Json=nlohmann::json;
using nav_costmap::Pose2D;
nav_costmap::OccupancyGrid room(const Json& f){
  auto m=f.at("map");nav_costmap::OccupancyGrid g;g.resolution=m.at("resolution");g.origin_x=m.at("origin")[0];g.origin_y=m.at("origin")[1];g.width=std::lround(m.at("width").get<double>()/g.resolution);g.height=std::lround(m.at("height").get<double>()/g.resolution);g.data.assign(g.width*g.height,-1);
  for(int j=0;j<g.height;++j)for(int i=0;i<g.width;++i){double x=g.origin_x+(i+.5)*g.resolution,y=g.origin_y+(j+.5)*g.resolution;g.at(i,j)=0<x&&x<4.6&&0<y&&y<3.2?0:-.1<x&&x<4.7&&-.1<y&&y<3.3?100:-1;}return g;
}
nav_costmap::LaserScan rays(const Pose2D& p,double t){
  nav_costmap::LaserScan s;s.stamp=t;s.angle_min=-M_PI;s.angle_increment=2*M_PI/360;s.range_min=.01;s.range_max=10;
  for(int i=0;i<360;++i){double a=-M_PI+i*2*M_PI/360+p.yaw,c=std::cos(a),d=std::sin(a);double x=c>1e-12?(4.6-p.x)/c:c< -1e-12?-p.x/c:INFINITY;double y=d>1e-12?(3.2-p.y)/d:d< -1e-12?-p.y/d:INFINITY;s.ranges.push_back(std::min(x,y));}return s;
}
Json qualify(const Json& request){
  const auto& f=request.at("fixture");hybrid_astar::HybridConfig pc;pure_pursuit::ControllerParams cc;std::string error;
  if(!hybrid_astar::loadHybridConfig(request.at("planner"),pc,error)||!pure_pursuit::loadControllerParams(request.at("controller"),cc,error))throw std::runtime_error(error);
  Json report={{"minimum_turning_radius",pc.minimum_turning_radius},{"routes",Json::object()}};
  for(auto route=f.at("routes").begin();route!=f.at("routes").end();++route){
    const auto name=route.key();const auto goal=route.value();Pose2D robot{f.at("start")[0],f.at("start")[1],f.at("start")[2]},target{goal[0],goal[1],goal[2]};
    auto params=cc;params.yaw_goal_tolerance=name=="final_heading"?.02:.20;
    auto route_pc=pc;if(name=="final_heading")route_pc.goal_tolerance_yaw=f.at("controller").at("final_heading_planner_yaw_tolerance");
    pure_pursuit::RppController controller(params);hybrid_astar::HybridPlanner planner(route_pc,room(f));
    hybrid_astar::HybridCore core(planner,pc.replan_period_s,pc.resend_period_s);
    Json row={{"succeeded",false},{"reason","budget_expired"},{"direction_changes",0},{"replans",Json::array()},{"perturbed",false}};
    core.onPose(0,robot);core.onGoal(0,"qualification",target.x,target.y,target.yaw);controller.setGoal(0,"qualification",target.x,target.y,target.yaw);
    bool first_path=true,done=false;double measured=0;const double dt=.02;
    for(int step=0;step<9000&&!done;++step){double t=step*dt;
      if(name=="final_heading"&&!row["perturbed"].get<bool>()&&std::hypot(robot.x-target.x,robot.y-target.y)<=.10){robot.yaw+=.04;row["perturbed"]=true;row["perturbed_at_s"]=t;}
      core.onPose(t,robot);
      if(auto wire=core.tick(t)){
        auto msg=Json::parse(*wire);std::vector<std::array<double,2>> points;std::vector<int> dirs;
        for(const auto& p:msg.at("poses")){points.push_back({p.at("x"),p.at("y")});dirs.push_back(p.at("dir"));}
        if(first_path){for(size_t i=1;i<dirs.size();++i)if(dirs[i]!=dirs[i-1])row["direction_changes"]=row["direction_changes"].get<int>()+1;first_path=false;}
        controller.setPath(t,"qualification",points,msg.at("error"),msg.value("reason",std::string()),dirs,msg.value("replan_seq",-1));
      }
      if(step%5==0)controller.onScan(t,rays(robot,t));
      auto out=controller.update(t,robot,measured,t);row["last_why"]=out.why;
      if(out.replan){row["replans"].push_back(out.replan->reason);core.onReplan(t,out.replan->goal_id,out.replan->seq);}
      for(const auto& event:out.events)if(event.state=="SUCCEEDED"||event.state=="ABORTED"||event.state=="CANCELED"){row["succeeded"]=event.state=="SUCCEEDED";row["reason"]=event.reason;row["finished_s"]=t;done=true;core.onGoalEnded(t,event.id);}
      double scale=1,V=f.at("controller").at("linear_speed_m_s"),W=f.at("geometry").at("max_angular");if(out.v)scale=std::min(scale,V/std::abs(out.v));if(out.w)scale=std::min(scale,W/std::abs(out.w));double v=out.v*scale,w=out.w*scale;
      for(int i=0;i<2;++i){double delta=w*dt/2;if(std::abs(w)>1e-12){robot.x+=v/w*(std::sin(robot.yaw+delta)-std::sin(robot.yaw));robot.y-=v/w*(std::cos(robot.yaw+delta)-std::cos(robot.yaw));}else{robot.x+=v*dt/2*std::cos(robot.yaw);robot.y+=v*dt/2*std::sin(robot.yaw);}robot.yaw=std::remainder(robot.yaw+delta,2*M_PI);}measured=v;
    }
    row["final_pose"]={robot.x,robot.y,robot.yaw};report["routes"][name]=row;
  }
  return report;
}
#ifndef ROUTE_PROBE_NO_MAIN
int main(){try{Json request;std::cin>>request;std::cout<<qualify(request).dump()<<std::endl;return 0;}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}}
#endif
