#pragma once
#include "runtime_trace.hpp"
#include <functional>
#include <optional>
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
      // P4A pauses 200 ms; P4B 800 ms (design §19.7). Any length in (0, 2 s], the delayed-path hold budget.
      if(cfg.at("simulated")!=true||!cfg.at("pause_ns").is_number_unsigned()||!cfg.at("trigger_path").is_string())return false;
      const auto pause=cfg.at("pause_ns").get<uint64_t>();if(pause==0||pause>2000000000ULL)return false;
      if(!std::filesystem::is_regular_file(cfg.at("trigger_path").get<std::string>()))return false;
      used_=true;runtime_trace({{"kind","consumer_pause"},{"pause_ns",pause}},now);wait(pause);return true;
    }catch(const std::exception&){runtime_trace({{"kind","invalid_fault_config"}},now);}
#endif
    return false;
  }
 private:bool used_=false;
};
// Compiled into a separate test executable only; normal builds are transparent.
class DelayedPathHook {
 public:
  std::optional<std::string> step(std::optional<std::string> path,const nlohmann::json& reset,uint64_t now){
#ifdef NAV_RUNTIME_TEST_HOOKS
    if(done_)return path;
    const char* file=std::getenv("NAV_RUNTIME_PATH_FAULT_CONFIG");if(!file||!*file)return path;
    try{
      std::ifstream in(file);nlohmann::json cfg;in>>cfg;
      if(cfg.at("simulated")!=true||cfg.at("max_hold_ns")!=2000000000ULL)return path;
      if(!held_){
        if(!path||!std::filesystem::is_regular_file(cfg.at("trigger_path").get<std::string>()))return path;
        if(reset.is_null())throw std::invalid_argument("path reset evidence missing");
        held_=path;reset_=reset;held_at_=now;
        runtime_trace({{"kind","delayed_path_held"},{"wire",*held_},{"reset_ref",reset_}},now);
        return {};
      }
      if(now<held_at_||now-held_at_>=2000000000ULL){done_=true;held_.reset();runtime_trace({{"kind","trace_incomplete"},{"reason","delayed path budget expired"}},now);return {};}
      if(std::filesystem::is_regular_file(cfg.at("release_path").get<std::string>())){
        auto result=held_;held_.reset();done_=true;
        runtime_trace({{"kind","delayed_path_sent"},{"wire",*result},{"reset_ref",reset_},{"held_at_ns",held_at_}},now);return result;
      }
      return {};
    }catch(const std::exception&){done_=true;held_.reset();runtime_trace({{"kind","trace_incomplete"},{"reason","invalid delayed path configuration"}},now);return {};}
#else
    return path;
#endif
  }
 private:bool done_=false;uint64_t held_at_=0;std::optional<std::string> held_;nlohmann::json reset_;
};
inline bool pause_once(const std::string& id,uint64_t now,bool simulated){static PauseHook hook;return hook.pause_once(id,now,simulated);}
}
