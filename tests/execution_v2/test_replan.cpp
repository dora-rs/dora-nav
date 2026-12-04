#include <gtest/gtest.h>
#include "hybrid_core.h"
#include "hybrid_planner.h"
#include "gate_fixtures.hpp"
TEST(Replan, RetiredContextCannotRevive){
 hybrid_astar::HybridConfig cfg;cfg.minimum_turning_radius=1.;cfg.footprint={{{-.1,-.1}},{{.1,-.1}},{{.1,.1}},{{-.1,.1}}};nav_costmap::OccupancyGrid map;map.width=40;map.height=40;map.data.resize(1600,0);hybrid_astar::HybridPlanner planner(cfg,map);hybrid_astar::HybridCore core(planner,0);
 auto e=context();ASSERT_TRUE(core.onGoal(0,"goal",1,1,0.,e));
 EXPECT_FALSE(core.onReplan(1,"goal",1,e));
 ASSERT_TRUE(core.onCancel(2,"goal",e));EXPECT_FALSE(core.onReplan(3,"goal",2,e));
 EXPECT_FALSE(core.tick(4).has_value());EXPECT_FALSE(core.onGoal(5,"goal",1,1,0.,e));
}
TEST(Replan, ActiveGoalRejectsForeignEpochAndMissingContext){
 hybrid_astar::HybridConfig cfg;cfg.minimum_turning_radius=1.;cfg.footprint={{{-.1,-.1}},{{.1,-.1}},{{.1,.1}},{{-.1,.1}}};nav_costmap::OccupancyGrid map;map.width=80;map.height=80;map.data.resize(6400,0);hybrid_astar::HybridPlanner planner(cfg,map);hybrid_astar::HybridCore core(planner,0);
 auto e=context();core.onPose(0,{1,1,0});ASSERT_TRUE(core.onGoal(0,"goal",2,1,0.,e));ASSERT_TRUE(core.tick(0));
 auto foreign=e;foreign["control_epoch"]="3";EXPECT_FALSE(core.onReplan(1,"goal",1,foreign));EXPECT_FALSE(core.onReplan(1,"goal",1));EXPECT_TRUE(core.onReplan(1,"goal",1,e));
}
