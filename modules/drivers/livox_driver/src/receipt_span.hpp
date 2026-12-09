#pragma once
// The packets of one observation (Livox /2 source): when the host received them, CLOCK_MONOTONIC nanoseconds of this
// boot taken in the SDK callback before any queueing, and how far their algorithm timestamps (the legacy header and
// point times: host realtime, or the lidar's PTP/GPS clock) stood from that receipt. SDK-independent; see
// execution_source.hpp.
#include <algorithm>
#include <cstdint>
#include <ctime>
namespace livox_dora {
struct ReceiptSpan {
  uint64_t first_ns=0,last_ns=0;bool known=false;
  // algorithm time - receipt time over the packets (ns); offset_overflow: a difference outside int64
  int64_t offset_lo_ns=0,offset_hi_ns=0;bool offset_overflow=false;
  void add(uint64_t receipt_ns,uint64_t algorithm_ns) {
    const __int128 wide=static_cast<__int128>(algorithm_ns)-static_cast<__int128>(receipt_ns);
    if(wide<INT64_MIN||wide>INT64_MAX)offset_overflow=true;
    const auto offset=static_cast<int64_t>(std::clamp<__int128>(wide,INT64_MIN,INT64_MAX));
    if(!known) {first_ns=last_ns=receipt_ns;offset_lo_ns=offset_hi_ns=offset;known=true;return;}
    first_ns=std::min(first_ns,receipt_ns);last_ns=std::max(last_ns,receipt_ns);
    offset_lo_ns=std::min(offset_lo_ns,offset);offset_hi_ns=std::max(offset_hi_ns,offset);
  }
};
// Called in the SDK's callback, so it never throws: 0 when the clock fails, which SourceStreams drops as earlier than
// its activation.
inline uint64_t receipt_now_ns() noexcept {
  timespec t{};if(clock_gettime(CLOCK_MONOTONIC,&t)!=0||t.tv_sec<0)return 0;
  return uint64_t(t.tv_sec)*1000000000ULL+uint64_t(t.tv_nsec);
}
}
