// Test-only stdin/stdout process. Uses actual gate/planner/tracker cores and an
// in-memory map; does not initialize Dora, sockets, a chassis or a driver.
#include <iostream>
#include <nlohmann/json.hpp>
#include "gate_node_core.h"
#include "planner_core.h"
#include "rpp_controller.h"
using nlohmann::json;
int main() {
  nav_costmap::OccupancyGrid grid;
  grid.resolution=0.1;grid.origin_x=-5;grid.origin_y=-5;grid.width=100;grid.height=100;grid.data.assign(10000,0);
  astar_planner::PlannerConfig config;config.robot_radius=0.1;
  astar_planner::GlobalPlanner planner(config,grid);
  astar_planner::PlannerCore planning(planner,0.0);
  pure_pursuit::ControllerParams params;params.scan_timeout_s=0;params.use_collision_detection=false;
  pure_pursuit::RppController tracking(params);
  cmd_gate_dora::GateNodeCore gate;
  gate.on_arm(0.0,true);
  double time=0;
  for(std::string line;std::getline(std::cin,line);) {
    time+=0.01;
    auto message=json::parse(line);const auto event=message.at("event").get<std::string>();
    gate.on_status(time,0);
    bool planner_cancelled=false;std::string cancelled;
    if(event=="goal") {
      const auto& g=message.at("value");const auto id=g.at("id").get<std::string>();
      std::optional<double> yaw;if(g.contains("yaw"))yaw=g.at("yaw").get<double>();
      tracking.setGoal(time,id,g.at("x"),g.at("y"),yaw,g.at("execution"));
      planning.onGoal(time,id,g.at("x"),g.at("y"),g.at("execution"));
    } else if(event=="cancel_request") {
      const auto& c=message.at("value");gate.on_cancel_request(time,c.at("goal_id"),c.at("execution"));
    } else if(event=="tick") {
      auto tick=gate.tick(time);
      if(tick.cancel) {
        cancelled=tick.cancel_goal_id;
        tracking.cancel(time,tick.cancel_reason,tick.cancel_goal_id,tick.cancel_execution);
        planner_cancelled=planning.onCancel(time,tick.cancel_goal_id,tick.cancel_execution);
      }
    } else return 2;
    std::cout<<json{{"goal_id",tracking.goalId()},{"active",tracking.active()},
                   {"cancel_goal_id",cancelled},{"planner_cancelled",planner_cancelled}}.dump()<<std::endl;
  }
}
