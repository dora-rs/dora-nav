#include <gtest/gtest.h>
#include <fstream>
#include <dora_nav/execution_v2.hpp>
using namespace dora_nav::execution_v2;
TEST(Wire, StrictVectors) {
  std::ifstream input(EXECUTION_VECTORS); Json cases; input >> cases;
  ASSERT_GT(cases.size(),30u);
  for(const auto& c:cases) {
    SCOPED_TRACE(c.at("name").get<std::string>());
    if(c.at("valid").get<bool>()) {
      const auto v=parse_message(c.at("kind"),c.at("raw"));
      EXPECT_EQ(encode_message(c.at("kind"),v),c.at("canonical"));
    } else EXPECT_THROW(parse_message(c.at("kind"),c.at("raw")),std::exception);
  }
}
TEST(Wire, OwnedMessageAndBinding) {
  auto v=parse_message("Binding", R"({"robot_id":"r","resource":"base","boot_id":"b","backend_instance":"n","gate_instance":"g","driver_instance":"d","graph_id":"graph"})");
  auto copy=v;copy["robot_id"]="other";EXPECT_EQ(v["robot_id"],"r");
  EXPECT_THROW(parse_message("Binding",R"({"robot_id":"r","robot_id":"r"})"),std::exception);
}
TEST(Wire, EncodingRejectsNonFiniteInsteadOfNull) {
  Json v={{"v","nav-exec/2"},{"id","rpc"},{"ok",true},{"value",std::numeric_limits<double>::infinity()}};
  EXPECT_THROW(encode_message("NavReply",v),std::exception);
}
