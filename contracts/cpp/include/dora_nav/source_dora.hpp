#pragma once
#include "source_binding.hpp"
#include "runtime_trace.hpp"
#include <functional>
#include <memory>
#include <dora_nav/dora_c_api.hpp>
namespace dora_nav::source {
using SourceClock=std::function<uint64_t()>;
inline uint64_t source_now(){return clock_ns(CLOCK_MONOTONIC);}
inline bool handle_source_control(void*ctx,void*event,SourceBootstrap&binding,uint64_t now){
 if(read_dora_event_type(event)!=DoraEventType_Input)return false;
 char*id_ptr;size_t id_len;read_dora_input_id(event,&id_ptr,&id_len);
 if(std::string(id_ptr,id_len)!="source_control")return false;
 char*data;size_t size;read_dora_input_data(event,&data,&size);
 try {
  for(const auto&reply:binding.on_control(execution_v2::strict_loads(std::string(data,size)),now)){
   const auto bytes=reply.dump();if(dora_send_output(ctx,"source_reply",12,bytes.data(),bytes.size())!=0)binding.abort("source_reply_failed");
  }
 }catch(const std::exception&){binding.abort("invalid_source_control");}
 return true;
}
// This opt-in graph binds only required inputs. The installed C ABI has no
// accessor for InputClosed's input ID, so anonymous closure loses the binding.
inline void trace_source_event(void* event,uint64_t now){
 if(!std::getenv("NAV_TEST_TRACE_PATH")||read_dora_event_type(event)!=DoraEventType_Input)return;
 char* id;size_t id_len;char* data;size_t size;read_dora_input_id(event,&id,&id_len);read_dora_input_data(event,&data,&size);
 dora_nav::runtime_test::trace_receive(std::string(id,id_len),std::string_view(data,size),now);
}
inline bool source_terminal_event(DoraEventType type){return type!=DoraEventType_Input;}
inline void await_source_activation(void*ctx,SourceBootstrap&binding,uint64_t local_deadline,SourceClock now=source_now){
 while(!binding.ready()&&!binding.failed()){
  if(now()>=local_deadline){binding.abort("local_startup_timeout");break;}
  void*event=dora_next_event(ctx);
  if(!event){binding.abort("source_stream_ended");break;}
  if(source_terminal_event(read_dora_event_type(event))){free_dora_event(event);binding.abort("source_input_closed_or_stopped");break;}
  const auto t=now();trace_source_event(event,t);binding.tick(t);
  if(t>=local_deadline)binding.abort("local_startup_timeout");
  if(!binding.failed())handle_source_control(ctx,event,binding,t);
  // No pre-activation sample survives into a numerical estimator queue.
  free_dora_event(event);
 }
 if(!binding.ready())throw std::runtime_error("source startup failed; graph restart required");
}
inline void* next_source_event(void*ctx,SourceBootstrap*binding,SourceClock now=source_now){
 if(!binding)return dora_next_event(ctx);
 while(binding->ready()){
  auto*event=dora_next_event(ctx);
  if(!event){binding->abort("source_stream_ended");return nullptr;}
  if(source_terminal_event(read_dora_event_type(event))){free_dora_event(event);binding->abort("source_input_closed_or_stopped");return nullptr;}
  const auto t=now();trace_source_event(event,t);binding->tick(t);
  if(!binding->ready()){free_dora_event(event);return nullptr;}
  if(!handle_source_control(ctx,event,*binding,t))return event;
  free_dora_event(event);
 }
 return nullptr;
}
inline Json source_file(const char*path){
 if(!path||!*path)throw std::invalid_argument("source config path required");std::ifstream in(path);if(!in)throw std::invalid_argument("source config unreadable");return execution_v2::strict_loads(std::string((std::istreambuf_iterator<char>(in)),{}));
}
inline std::unique_ptr<SourceBootstrap> bootstrap_dora_from_env(void*ctx){
 const char*path=std::getenv("NAV_SOURCE_BINDING");if(!path||!*path)return {};
 const auto cfg=source_file(path);fields(cfg,{"manifest","node_id"});
 auto binding=std::make_unique<SourceBootstrap>(cfg.at("manifest"),id(cfg.at("node_id")),kernel_id("/proc/sys/kernel/random/uuid"),kernel_id("/proc/sys/kernel/random/boot_id"),source_file(std::getenv("NAV_SOURCE_CONFIG")));
 const auto start=source_now(),timeout=execution::uint64(cfg.at("manifest").at("timeout_ns"));if(start>UINT64_MAX-timeout)throw std::invalid_argument("startup deadline overflow");
 await_source_activation(ctx,*binding,start+timeout);return binding;
}
}
