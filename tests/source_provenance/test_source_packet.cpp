#include <gtest/gtest.h>
#include <dora_nav/source_packet.hpp>
#include "source_fixtures.hpp"
using namespace dora_nav::source;
static std::string cloud() { std::string s(28,'\0'); s[8]=1; return s; }
static std::string packet() { auto raw=cloud();auto v=wrap_cloud("XYZI","body",fixture::leaf(),raw);return {v.begin(),v.end()}; }
TEST(SourcePacket,TruncatedLength) {
  auto p=packet(); for(size_t n: {size_t(0),size_t(11),p.size()-1})
    EXPECT_THROW(unwrap_cloud(std::string_view(p.data(),n),1024),std::exception);
  p[8]=char(255);p[9]=char(255);p[10]=char(255);p[11]=char(127);
  EXPECT_THROW(unwrap_cloud(p,1024),std::exception);
}
TEST(SourcePacket,FormatMismatch) {
  EXPECT_THROW(wrap_cloud("MID360","body",fixture::leaf(),cloud()),std::exception);
  EXPECT_THROW(wrap_cloud("unknown","body",fixture::leaf(),cloud()),std::exception);
  EXPECT_THROW(unwrap_cloud(packet(),1),std::exception);
}
TEST(SourcePacket,UnknownField) {
  auto p=packet();uint32_t n=0; for(unsigned k=0;k<4;k++) n|=uint32_t(uint8_t(p[8+k]))<<(8*k);
  auto j=Json::parse(p.substr(12,n));j["unexpected"]=true;auto meta=j.dump();
  auto changed=p.substr(0,12); for(unsigned k=0;k<4;k++) changed[8+k]=char(meta.size()>>(8*k));
  changed+=meta+p.substr(12+n);EXPECT_THROW(unwrap_cloud(changed,1024),std::exception);
  EXPECT_THROW(parse_json_strict("{\"a\":1,\"a\":2}"),std::exception);
}
TEST(SourcePacket,OwnedAfterInputFree) {
  auto p=packet(); auto out=unwrap_cloud(p,1024); p.assign(p.size(),'X');
  EXPECT_EQ(out.raw,cloud()); EXPECT_EQ(out.basis.source_id,"imu"); EXPECT_EQ(out.frame,"body");
}
