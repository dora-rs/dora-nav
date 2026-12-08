#pragma once
// Explicit test diagnostics only. No environment variable -> no filesystem writes.
#include <nlohmann/json.hpp>
#include <unistd.h>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <cstdlib>
#include <cstdint>
namespace dora_nav::runtime_test {
class TraceSink {
 public:
  explicit TraceSink(size_t limit=16777216):limit_(limit){const char* p=std::getenv("NAV_TEST_TRACE_PATH");if(p&&*p)path_=p;}
  bool enabled()const{return !path_.empty();}
  bool write(const nlohmann::json& event){
    if(!enabled())return true;std::lock_guard<std::mutex> guard(mutex_);
    if(failed_)return false;
    try{
      auto line=event.dump()+"\n";std::filesystem::create_directories(std::filesystem::path(path_).parent_path());
      if(used_+line.size()>limit_)return fail("trace capacity exceeded");
      if(!stream_.is_open())stream_.open(path_,std::ios::out|std::ios::app);
      stream_<<line;stream_.flush();if(!stream_)return fail("trace write failed");used_+=line.size();return true;
    }catch(const std::exception&){return fail("trace exception");}
  }
 private:
  bool fail(const char* reason){failed_=true;try{std::ofstream(path_+".incomplete")<<reason<<"\n";}catch(...){}return false;}
  std::string path_;size_t limit_,used_=0;bool failed_=false;std::ofstream stream_;std::mutex mutex_;
};
inline void runtime_trace(nlohmann::json event,uint64_t now){
  static TraceSink sink;if(!sink.enabled())return;
  const char* node=std::getenv("NAV_TEST_NODE_ID");event["node"]=node?node:"unknown";event["at_ns"]=now;sink.write(event);
}
inline void trace_wire(const char* kind,const std::string& port,std::string_view wire,uint64_t now){
  if(!std::getenv("NAV_TEST_TRACE_PATH"))return;
  nlohmann::json out={{"kind",kind},{"port",port},{"bytes",wire.size()}};
  try{
    auto text=wire;if(wire.size()>=12&&wire.substr(0,8)=="DNAVSRC1"){
      uint32_t n=0;for(unsigned i=0;i<4;++i)n|=uint32_t(uint8_t(wire[8+i]))<<(i*8);
      if(n>65536||n>wire.size()-12)throw std::invalid_argument("trace cloud");text=wire.substr(12,n);
    }
    if(!text.empty()&&text.size()<=65536){auto j=nlohmann::json::parse(text);const auto& b=j.contains("basis")?j.at("basis"):j;
      for(auto k:{"source_id","source_instance","generation","seq","source_timestamp","valid","reason","reset_ref"})if(b.contains(k))out[k]=b.at(k);
      if(port=="path")out["message_wire"]=std::string(wire);
      for(auto k:{"kind","goal_id","state","execution","fence_seq","cmd_seq","reason","graph_id","manifest_sha256","roster_sha256"})if(j.contains(k))out[std::string("message_")+k]=j.at(k);
      // a localization correction's quality, as loc_trust judges it (P4B shakedown 4 cusp large_std)
      if(j.contains("std_xy"))for(auto k:{"status","fitness","std_xy","std_yaw_deg"})if(j.contains(k))out[std::string("message_")+k]=j.at(k);
    }
  }catch(const std::exception&){out["metadata_unparsed"]=true;}
  runtime_trace(std::move(out),now);
}
inline void trace_receive(const std::string& port,std::string_view wire,uint64_t now){trace_wire("receive",port,wire,now);}
// Producer publish witness (kind as the Python nodes'): call with the time taken just before a
// successful send. Pause-gap attribution checks it against the SIGSTOP/SIGCONT window.
inline void trace_send(const std::string& port,std::string_view wire,uint64_t now){trace_wire("source_send",port,wire,now);}
}
