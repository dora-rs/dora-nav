#pragma once
#include "runtime_trace.hpp"
#include <functional>
#include <thread>
#include <chrono>
namespace dora_nav::runtime_test {
class PauseHook {
 public:
  bool pause_once(const std::string& event_id,uint64_t now,bool simulated,std::function<void(uint64_t)> wait=[](uint64_t n){std::this_thread::sleep_for(std::chrono::nanoseconds(n));}){
#ifdef NAV_RUNTIME_TEST_HOOKS
    if(used_||!simulated||event_id!="tick")return false;
    const char* path=std::getenv("NAV_RUNTIME_FAULT_CONFIG");if(!path||!*path)return false;
    try{
      std::ifstream in(path);nlohmann::json cfg;in>>cfg;
      if(cfg.at("simulated")!=true||cfg.at("pause_ns")!=200000000||!cfg.at("trigger_path").is_string())return false;
      if(!std::filesystem::is_regular_file(cfg.at("trigger_path").get<std::string>()))return false;
      used_=true;runtime_trace({{"kind","consumer_pause"},{"pause_ns",200000000}},now);wait(200000000);return true;
    }catch(const std::exception&){runtime_trace({{"kind","invalid_fault_config"}},now);}
#endif
    return false;
  }
 private:bool used_=false;
};
inline bool pause_once(const std::string& id,uint64_t now,bool simulated){static PauseHook hook;return hook.pause_once(id,now,simulated);}
}
