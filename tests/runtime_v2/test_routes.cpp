#define ROUTE_PROBE_NO_MAIN
#include "route_probe.cpp"
#include <gtest/gtest.h>
const Json& report(){static Json value=[](){const char* path=std::getenv("P4A_ROUTE_REQUEST");if(!path)throw std::runtime_error("P4A_ROUTE_REQUEST required");std::ifstream in(path);Json j;in>>j;return qualify(j);}();return value;}
TEST(Routes,RealPlannerProducesCusp){const auto& r=report().at("routes").at("cusp");EXPECT_GE(r.at("direction_changes").get<int>(),1);}
TEST(Routes,RealControllerRequestsFinalHeading){const auto& r=report().at("routes").at("final_heading");EXPECT_TRUE(r.at("perturbed"));bool seen=false;for(const auto& value:r.at("replans"))seen|=value=="final_heading";EXPECT_TRUE(seen)<<r;}
TEST(Routes,AllFrozenRoutesFinish){for(const auto& r:report().at("routes"))EXPECT_TRUE(r.at("succeeded"))<<r;}
