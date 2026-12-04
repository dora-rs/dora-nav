#pragma once
#include "gate_logic.h"
#include "stop_window.h"
#include "dora_nav/source_context.hpp"
#include "dora_nav/source_ingress.hpp"
#include <map>
#include <set>
namespace cmd_gate_dora {
struct GateActions {
 std::vector<nlohmann::json> driver_commands,relay_replies,cancels;
 void append(GateActions other){for(auto pair:{std::make_pair(&driver_commands,&other.driver_commands),std::make_pair(&relay_replies,&other.relay_replies),std::make_pair(&cancels,&other.cancels)})pair.first->insert(pair.first->end(),pair.second->begin(),pair.second->end());}
};
class ExecutionGateV2 {
 public:
 using J=nlohmann::json;
 ExecutionGateV2(J config,std::string own_instance);
 GateActions on_control(const J&,uint64_t);
 GateActions on_feedback(const J&,uint64_t);
 GateActions on_localization(const J&,uint64_t);
 GateActions tick(uint64_t);
 GateActions cancel_target(const J&,uint64_t);
 GateActions filter(Twist,const J&,uint64_t);
 GateActions stop(const std::string&,uint64_t);
 J state()const;
 private:
 void advance(uint64_t);void latch(const std::string&,uint64_t);void unbound_stop();
 void apply_fence(const J&,const std::string&,uint64_t);
 void reply(const J&,bool,const std::string&,J value=nullptr,std::string error="");
 bool fresh_feedback(uint64_t)const;bool fresh_loc(uint64_t)const;
 bool scope(const J&)const;bool remember(const std::string&,const J&);
 J driver(std::string kind)const;GateActions take();
 J cfg_,binding_,feedback_,loc_,pending_,pending_rpc_,active_,current_fence_,current_ack_;
 dora_nav::source::SourcePolicy policy_;
 std::unique_ptr<dora_nav::source::SourceTracker> loc_tracker_;
 StopWindow window_;
 std::map<std::string,J> records_,fence_acks_,arm_results_;
 std::map<std::string,std::vector<J>> fence_waiters_;
 std::set<std::string>retired_;
 GateActions actions_;
 uint64_t epoch_=0,revision_=0,fence_seq_=0,health_seq_=0,health_until_=0,lease_seq_=0,lease_until_=0,cmd_seq_=0,last_now_=0,last_tick_=0;
 bool seen_time_=false,seen_tick_=false,bound_=false,armed_=false,fatal_=false;
 std::string reason_="startup",own_instance_;
};
}
