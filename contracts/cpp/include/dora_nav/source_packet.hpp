#pragma once
#include "source_basis.hpp"
namespace dora_nav::source {
inline uint32_t read_u32(std::string_view s,size_t offset) {
  if(offset>s.size()||s.size()-offset<4)throw std::invalid_argument("cloud length");
  uint32_t n=0;for(unsigned i=0;i<4;++i)n|=uint32_t(uint8_t(s[offset+i]))<<(i*8);return n;
}
inline void validate_raw(const std::string& format,std::string_view raw) {
  bool ok=false;
  if(format=="XYZI")ok=raw.size()>=12&&uint64_t(read_u32(raw,8))*16==raw.size()-12;
  else if(format=="MID360")ok=raw.size()>=20&&(raw.size()-20)%24==0;
  else if(format=="XYZITRR")ok=raw.size()>=40&&raw.substr(0,4)=="FLIO"&&uint8_t(raw[4])==1&&
    uint8_t(raw[8])==40&&raw[9]==0&&uint8_t(raw[10])==24&&raw[11]==0&&
    uint64_t(read_u32(raw,24))*24==raw.size()-40&&read_u32(raw,28)==raw.size()-40;
  if(!ok)throw std::invalid_argument("cloud format/length mismatch");
}
struct OwnedCloudPacket {std::string raw_format,frame;Basis basis;std::string raw;};
inline std::vector<char> wrap_cloud(const std::string& format,const std::string& frame,const Basis& basis,std::string_view raw) {
  validate_raw(format,raw);id(frame);parse_basis(encode_basis(basis));
  auto meta=Json{{"raw_format",format},{"frame",frame},{"basis",encode_basis(basis)}}.dump();
  if(meta.size()>65536)throw std::invalid_argument("source metadata too large");
  std::vector<char> out{'D','N','A','V','S','R','C','1'};
  for(unsigned k=0;k<4;++k)out.push_back(char(meta.size()>>(8*k)));
  out.insert(out.end(),meta.begin(),meta.end());out.insert(out.end(),raw.begin(),raw.end());return out;
}
inline OwnedCloudPacket unwrap_cloud(std::string_view packet,size_t max_payload_bytes) {
  if(packet.size()<12||packet.substr(0,8)!="DNAVSRC1")throw std::invalid_argument("source cloud magic");
  const size_t n=read_u32(packet,8);
  if(n>65536||n>packet.size()-12||packet.size()-12-n>max_payload_bytes)throw std::invalid_argument("source cloud length");
  auto j=parse_json_strict(packet.substr(12,n));fields(j,{"raw_format","frame","basis"});
  OwnedCloudPacket out{id(j.at("raw_format")),id(j.at("frame")),parse_basis(j.at("basis")),std::string(packet.substr(12+n))};
  validate_raw(out.raw_format,out.raw);return out;
}
}
