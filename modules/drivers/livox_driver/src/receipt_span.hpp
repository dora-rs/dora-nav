#pragma once
// When the host received the packets of one observation (Livox /2 source): CLOCK_MONOTONIC nanoseconds of this boot,
// taken in the SDK callback before any queueing. SDK-independent; see execution_source.hpp.
#include <algorithm>
#include <cstdint>
#include <ctime>
namespace livox_dora {
struct ReceiptSpan {
  uint64_t first_ns=0,last_ns=0;bool known=false;
  void add(uint64_t t) {
    if(!known){first_ns=last_ns=t;known=true;return;}
    first_ns=std::min(first_ns,t);last_ns=std::max(last_ns,t);
  }
};
// Called in the SDK's callback, so it never throws: 0 when the clock fails, which SourceStreams drops as earlier than
// its activation.
inline uint64_t receipt_now_ns() noexcept {
  timespec t{};if(clock_gettime(CLOCK_MONOTONIC,&t)!=0||t.tv_sec<0)return 0;
  return uint64_t(t.tv_sec)*1000000000ULL+uint64_t(t.tv_nsec);
}
}
