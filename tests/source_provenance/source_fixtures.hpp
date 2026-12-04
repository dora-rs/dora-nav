#pragma once
#include <dora_nav/source_basis.hpp>
namespace fixture {
using namespace dora_nav::source;
inline SourceTime stamp(uint64_t n, uint64_t u=0) { return {n,u,"boot"}; }
inline Basis leaf(uint64_t seq=1,uint64_t n=100) {
  Basis b; b.source_id="imu"; b.source_instance="i1"; b.boot_id="boot";
  b.seq=seq; b.simulated=true; b.valid=true; b.config_revision="test";
  b.source_timestamp=stamp(n);
  b.dependencies={{"imu","imu","i1",0,seq,seq,stamp(n),stamp(n),stamp(n),0,true}};
  return b;
}
inline SourcePolicy policy() {
  SourcePolicy p; p.boot_id="boot"; p.simulated=true;
  p.bindings={{"imu","i1"},{"odom","o1"},{"hdl","h1"}};
  p.roles={{"imu",{100,40}}}; return p;
}
}
