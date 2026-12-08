#include "execution_v2.h"
#include <cmath>
namespace cmd_gate_dora {
namespace {
using J=nlohmann::json;using dora_nav::execution::uint64;
J checked(const char*k,const J&j){return dora_nav::execution_v2::parse_message(k,dora_nav::execution_v2::encode_message(k,j));}
double number(const J&v){if(!v.is_number()||!std::isfinite(v.get<double>())||v.get<double>()<0)throw std::invalid_argument("limit");return v.get<double>();}
}
ExecutionGateV2::ExecutionGateV2(J cfg,std::string own):cfg_(std::move(cfg)),binding_(checked("Binding",cfg_.at("binding"))),window_(cfg_.at("window"),binding_),own_instance_(std::move(own)){
 if(binding_.at("gate_instance")!=own_instance_||!cfg_.at("simulated").is_boolean()||cfg_.at("simulated")!=cfg_.at("window").at("simulated"))throw std::invalid_argument("gate identity/mode");
 for(auto k:{"health_max_ttl_ns","lease_max_ttl_ns","command_max_age_ns","tick_timeout_ns","state_period_ns","margin_driver_gate_ns","margin_gate_relay_ns","margin_relay_provider_ns"})if(!uint64(cfg_.at(k)))throw std::invalid_argument("positive duration");
 if(uint64(cfg_.at("command_max_age_ns"))>uint64(cfg_.at("lease_max_ttl_ns"))||!cfg_.at("max_records").is_number_integer()||cfg_.at("max_records").get<int64_t>()<1)throw std::invalid_argument("gate bounds");
 for(auto k:{"max_linear","max_reverse","max_angular"})number(cfg_.at(k));
 policy_=dora_nav::source::parse_policy(cfg_.at("source_policy"),binding_.at("boot_id"),cfg_.at("simulated"));
 std::string source=cfg_.at("localization_source");loc_tracker_=std::make_unique<dora_nav::source::SourceTracker>(source,policy_.bindings.at(source));
}
GateActions ExecutionGateV2::take(){GateActions a=std::move(actions_);actions_={};return a;}
ExecutionGateV2::J ExecutionGateV2::driver(std::string kind)const{return {{"v",2},{"kind",kind},{"binding",binding_},{"simulated",cfg_.at("simulated")}};}
void ExecutionGateV2::reply(const J&r,bool ok,const std::string&phase,J value,std::string error){J out={{"id",r.at("id")},{"ok",ok},{"phase",phase},{"value",value},{"state",state()}};if(!error.empty())out["error"]=error;actions_.relay_replies.push_back(out);}
bool ExecutionGateV2::scope(const J&m)const{return m.at("binding")==binding_&&m.at("simulated")==cfg_.at("simulated");}
void ExecutionGateV2::unbound_stop(){armed_=false;bound_=false;active_=J();pending_=J();window_.invalidate();auto m=J{{"v",2},{"kind","stop_unbound"},{"operation_id",own_instance_.substr(0,80)+".unbound"},{"simulated",cfg_.at("simulated")}};for(auto k:{"robot_id","resource","boot_id","driver_instance"})m[k]=binding_.at(k);actions_.driver_commands.push_back(m);}
bool ExecutionGateV2::remember(const std::string&key,const J&m){auto it=records_.find(key);if(it!=records_.end()){if(it->second!=m){fatal_=true;unbound_stop();throw std::invalid_argument("operation conflict");}return false;}if(records_.size()>=cfg_.at("max_records").get<size_t>()){fatal_=true;unbound_stop();throw std::invalid_argument("operation capacity");}records_[key]=m;return true;}
void ExecutionGateV2::apply_fence(const J&r,const std::string&rpc,uint64_t now){
 if(fence_seq_==UINT64_MAX){fatal_=true;unbound_stop();return;}
 // Requests still waiting on the fence this one replaces get a final FENCE_SUPERSEDED, as a later resend of it would;
 // left unanswered, the provider times out on an unconfirmed fence (P4B shakedown 9 relocalization_reset).
 std::vector<J> superseded;const J replaced=current_fence_;
 if(!replaced.is_null()){auto it=fence_waiters_.find(replaced.at("operation_id").get<std::string>());if(it!=fence_waiters_.end()){superseded=std::move(it->second);fence_waiters_.erase(it);}}
 ++fence_seq_;current_fence_=r;current_ack_=J();window_.invalidate();
 if(!active_.empty()){actions_.cancels.push_back({{"goal_id",active_.at("backend_goal_id")},{"execution",active_},{"reason","execution_fence"}});active_=J();}lease_until_=0;lease_seq_=0;
 if(r.at("kind")=="revoke"){
  if(!pending_.is_null()){J failure={{"armed",false},{"attempt_id",pending_.at("attempt_id")},{"reason","aborted"}};arm_results_[pending_.at("attempt_id")]=failure;reply(pending_rpc_,false,"final",failure,"attempt_aborted");}
  pending_=J();armed_=false;epoch_=uint64(r.at("control_epoch"));revision_=uint64(r.at("stop_revision"));reason_="revoked";
 }else{retired_.insert(r.at("backend_goal_id").get<std::string>());reason_=armed_?"awaiting_lease":"revoked";}
 auto m=driver(r.at("kind"));m["request"]=r;m["fence_seq"]=std::to_string(fence_seq_);actions_.driver_commands.push_back(m);
 for(const auto&w:superseded)reply(w,false,"final",{{"binding",binding_},{"simulated",cfg_.at("simulated")},{"requested_operation_id",replaced.at("operation_id")},{"current_operation_id",r.at("operation_id")},{"current_fence_seq",std::to_string(fence_seq_)},{"ack_pending",true}},"FENCE_SUPERSEDED");
}
void ExecutionGateV2::latch(const std::string&why,uint64_t now){
 bool positive=armed_||!pending_.is_null()||!active_.empty();if(!positive&&reason_==why)return;
 if(!bound_||fatal_){reason_=why;unbound_stop();return;}
 auto r=J{{"binding",binding_},{"simulated",cfg_.at("simulated")},{"kind","revoke"},{"operation_id",own_instance_.substr(0,80)+".stop."+std::to_string(fence_seq_+1)},{"control_epoch",std::to_string(std::max(uint64_t(1),epoch_))},{"stop_revision",std::to_string(revision_)}};
 try{remember("fence:"+r.at("operation_id").get<std::string>(),r);apply_fence(r,"",now);}catch(const std::exception&){}
 reason_=why;
}
void ExecutionGateV2::advance(uint64_t now){
 if(fatal_)return;
 if(seen_time_&&now<last_now_){fatal_=true;reason_="clock_rollback";unbound_stop();return;}seen_time_=true;last_now_=now;
 if((armed_||!pending_.is_null())&&(!seen_tick_||now-last_tick_>uint64(cfg_.at("tick_timeout_ns"))))latch("tick_gap",now);
 if((armed_||!pending_.is_null())&&(now>=health_until_||!fresh_feedback(now)||!fresh_loc(now)))latch("authority_expired",now);
 if(!pending_.is_null()&&now>=uint64(pending_.at("D_gate")))latch("arm_timeout",now);
 if(!active_.empty()&&(now>=lease_until_||now>=uint64(active_.at("hard_deadline_ns"))))latch("lease_expired",now);
}
bool ExecutionGateV2::fresh_feedback(uint64_t now)const{
 try{if(feedback_.is_null()||feedback_.at("valid")!=true||feedback_.at("fault_clear")!=true)return false;
 for(auto r:{"system","linear_motion","yaw_motion"}){auto s=feedback_.at("sources").at(r);auto t=checked("SourceTime",s.at("source_timestamp"));auto p=cfg_.at("window").at("sources").at(r);auto v=uint64(t.at("value_ns")),u=uint64(t.at("uncertainty_ns"));if(s.at("valid")!=true||s.at("source_id")!=p.at("source_id")||s.at("source_instance")!=p.at("source_instance")||t.at("clock_domain")!=binding_.at("boot_id")||v+u>now||now-(v-u)>=uint64(p.at("max_age_ns")))return false;}return true;
 }catch(const std::exception&){return false;}
}
bool ExecutionGateV2::fresh_loc(uint64_t now)const{try{return !loc_.is_null()&&loc_tracker_->usable()&&dora_nav::source::valid_at(dora_nav::source::parse_mirrored_source(loc_),policy_,now);}catch(const std::exception&){return false;}}
GateActions ExecutionGateV2::on_localization(const J&m,uint64_t now){
 advance(now);
 try{
  // Negative observations also advance identity/generation/sequence state.
  auto b=dora_nav::source::parse_basis(m.at("basis"));
  auto result=loc_tracker_->observe(b,m.dump());
  if(result==dora_nav::source::ObservationDecision::invalidate||result==dora_nav::source::ObservationDecision::rejected||
     (result==dora_nav::source::ObservationDecision::duplicate&&loc_.is_null()))throw std::invalid_argument("localization sequence");
  dora_nav::source::parse_mirrored_source(m);
  if(m.at("status")!=0||!dora_nav::source::valid_at(b,policy_,now))throw std::invalid_argument("invalid localization");
  loc_=m;
 }catch(const std::exception&){loc_=J();if(armed_||!pending_.is_null())latch("localization_invalid",now);}
 return take();
}
GateActions ExecutionGateV2::on_feedback(const J&raw,uint64_t now){
 advance(now);
 try{
  auto m=checked("DriverFeedback",raw);if(!scope(m))throw std::invalid_argument("feedback binding/mode");
  // First process negative authority, then preserve trustworthy stop observations.
  if(m.at("valid")!=true||m.at("fault_clear")!=true){if(armed_||!pending_.is_null())latch("feedback_invalid",now);}
  window_.observe(m,now);feedback_=m;
  const auto&a=m.at("authorization");
  if(a.at("gate_instance")!=own_instance_)throw std::invalid_argument("driver gate instance");
  if(!current_fence_.is_null()&&current_ack_.is_null()&&!a.at("last_fence").is_null()){
   const auto&applied=a.at("last_fence");
   if(applied.at("request")==current_fence_&&uint64(applied.at("applied_fence_seq"))==fence_seq_&&uint64(a.at("applied_fence_seq"))==fence_seq_){
    if(a.at("control_epoch")!=current_fence_.at("control_epoch"))throw std::invalid_argument("fence acknowledgement epoch");
    if(current_fence_.at("kind")=="revoke"&&a.at("state")!="disarmed")throw std::invalid_argument("revoke still armed");
    J receipt={{"robot_id",binding_.at("robot_id")},{"resource",binding_.at("resource")},{"backend_instance",binding_.at("backend_instance")},{"control_epoch",current_fence_.at("control_epoch")}};
    if(current_fence_.at("kind")=="retire"){receipt["retired"]=true;receipt["backend_goal_id"]=current_fence_.at("backend_goal_id");}else receipt["revoked"]=true;
    current_ack_={{"request",current_fence_},{"fence_seq",std::to_string(fence_seq_)},{"applied_fence_seq",std::to_string(fence_seq_)},{"ack_at_ns",std::to_string(now)},{"receipt",receipt}};
    window_.fence(current_ack_);const std::string id=current_fence_.at("operation_id");fence_acks_[id]=current_ack_;
    for(const auto&r:fence_waiters_[id])reply(r,true,"final",current_ack_);fence_waiters_.erase(id);
   }
  }
  if(!pending_.is_null()&&a.at("state")=="armed"&&a.at("attempt_id")==pending_.at("attempt_id")&&a.at("control_epoch")==pending_.at("new_epoch")&&uint64(a.at("applied_fence_seq"))==fence_seq_&&now<uint64(pending_.at("D_gate"))&&fresh_feedback(now)&&fresh_loc(now)){
   armed_=true;reason_="awaiting_lease";auto attempt_id=pending_.at("attempt_id");pending_=J();J result=state();result["attempt_id"]=attempt_id;arm_results_[attempt_id]=result;reply(pending_rpc_,true,"final",result);
  }
  if(armed_&&(a.at("state")!="armed"||uint64(a.at("control_epoch"))!=epoch_||(current_ack_.is_null()?uint64(a.at("applied_fence_seq"))>fence_seq_:uint64(a.at("applied_fence_seq"))!=fence_seq_)))latch("driver_authority_lost",now);
 }catch(const std::exception&){feedback_=J();window_.invalidate();if(armed_||!pending_.is_null())latch("feedback_invalid",now);}
 return take();
}
GateActions ExecutionGateV2::on_control(const J&r,uint64_t now){
 advance(now);
 try{
  if(r.size()!=3||!dora_nav::execution::identifier(r.at("id")))throw std::invalid_argument("control shape");std::string op=r.at("op");const auto&p=r.at("params");
  if(op=="stop_unbound"){unbound_stop();reply(r,true,"final",state());return take();}
  if(fatal_)throw std::invalid_argument("restart_required");
  if(op=="bind"){
   auto request=checked("DriverArm",p.at("request")),ack=checked("DriverBound",p.at("ack"));
   if(p.size()!=2||request.at("kind")!="bind_disarmed"||!scope(request)||!scope(ack)||request.at("operation_id")!=ack.at("operation_id")||request.at("bind_nonce")!=ack.at("bind_nonce")||now>=uint64(request.at("valid_until_ns")))throw std::invalid_argument("binding ack");
   if(remember("bind:"+request.at("operation_id").get<std::string>(),p)&&bound_)throw std::invalid_argument("rebind requires restart");bound_=true;reply(r,true,"final",state());
  }else if(!bound_)throw std::invalid_argument("unbound");
  else if(op=="health"){
   auto h=checked("HealthPulse",p);if(!scope(h))throw std::invalid_argument("health scope");auto seq=uint64(h.at("sequence")),issued=uint64(h.at("issued_at_ns")),until=uint64(h.at("valid_until_ns"));if(seq>health_seq_){if(issued>now||now>=until||until-issued>uint64(cfg_.at("health_max_ttl_ns")))throw std::invalid_argument("health deadline");health_seq_=seq;health_until_=until;auto m=driver("health");for(auto k:{"sequence","issued_at_ns","valid_until_ns"})m[k]=h.at(k);actions_.driver_commands.push_back(m);}reply(r,true,"final");
  }else if(op=="revoke"||op=="retire"){
   auto f=checked("FenceRequest",p);if(!scope(f)||f.at("kind")!=op)throw std::invalid_argument("fence scope");const std::string id=f.at("operation_id");
   const bool fresh=remember("fence:"+id,f);
   if(fresh){auto epoch=uint64(f.at("control_epoch"));if(epoch<epoch_||(op=="retire"&&epoch!=epoch_)||(op=="revoke"&&uint64(f.at("stop_revision"))<revision_))throw std::invalid_argument("fence epoch");if(op=="retire"&&(retired_.count(f.at("backend_goal_id").get<std::string>())||
      (!active_.empty()&&(f.at("task_id")!=active_.at("task_id")||f.at("backend_goal_id")!=active_.at("backend_goal_id"))))){reply(r,false,"final",nullptr,"STALE_TARGET");return take();}
    apply_fence(f,r.at("id"),now);}
   if(f==current_fence_){if(!current_ack_.is_null())reply(r,true,"final",current_ack_);else{auto&wait=fence_waiters_[id];if(std::find(wait.begin(),wait.end(),r)==wait.end()){if(wait.size()>=cfg_.at("max_records").get<size_t>())throw std::invalid_argument("waiter capacity");wait.push_back(r);}
    if(!fresh){auto command=driver(op);command["request"]=f;command["fence_seq"]=std::to_string(fence_seq_);actions_.driver_commands.push_back(command);}reply(r,true,"pending");}}
   else reply(r,false,"final",{{"binding",binding_},{"simulated",cfg_.at("simulated")},{"requested_operation_id",id},{"current_operation_id",current_fence_.at("operation_id")},{"current_fence_seq",std::to_string(fence_seq_)},{"ack_pending",current_ack_.is_null()}},"FENCE_SUPERSEDED");
  }else if(op=="evidence"){
   auto context=checked("FenceContext",p);auto requested=context.at("ack").at("request");
   if(!scope(requested))throw std::invalid_argument("evidence binding");
   if(!current_fence_.is_null()&&requested!=current_fence_&&uint64(context.at("ack").at("fence_seq"))<fence_seq_)
    reply(r,false,"final",{{"binding",binding_},{"simulated",cfg_.at("simulated")},{"requested_operation_id",requested.at("operation_id")},{"current_operation_id",current_fence_.at("operation_id")},{"current_fence_seq",std::to_string(fence_seq_)},{"ack_pending",current_ack_.is_null()}},"FENCE_SUPERSEDED");
   else if(current_ack_.is_null())reply(r,false,"pending",nullptr,"STOP_PENDING");else {auto proof=window_.evidence(p,now);reply(r,proof.has_value(),proof?"final":"pending",proof?*proof:J(),proof?"":"STOP_PENDING");}
  }else if(op=="rearm"){
   if(p.size()!=2)throw std::invalid_argument("rearm shape");auto a=checked("RearmAttempt",p.at("attempt"));if(!scope(a))throw std::invalid_argument("attempt scope");std::string id=a.at("attempt_id");
   if(!remember("arm:"+id,p)){auto done=arm_results_.find(id);if(done!=arm_results_.end())reply(r,done->second.value("armed",false),"final",done->second);else if(!pending_.is_null()&&pending_==a)reply(r,true,"pending",state());else reply(r,false,"final",nullptr,"attempt_aborted");return take();}
   if(!seen_tick_||now-last_tick_>uint64(cfg_.at("tick_timeout_ns"))||armed_||!pending_.is_null()||uint64(a.at("expected_epoch"))!=epoch_||uint64(a.at("stop_revision"))!=revision_||now>=uint64(a.at("D_driver"))||now>=health_until_||!fresh_feedback(now)||feedback_.at("local_reset_ready")!=true||!fresh_loc(now)||current_ack_.is_null()||!window_.evidence(p.at("fence"),now))throw std::invalid_argument("rearm prerequisites");
   for(auto margin: {std::make_tuple("D_driver","D_gate","margin_driver_gate_ns"),std::make_tuple("D_gate","D_relay","margin_gate_relay_ns"),std::make_tuple("D_relay","D_provider","margin_relay_provider_ns")})if(uint64(a.at(std::get<1>(margin)))-uint64(a.at(std::get<0>(margin)))<uint64(cfg_.at(std::get<2>(margin))))throw std::invalid_argument("attempt margins");
   epoch_=uint64(a.at("new_epoch"));pending_=a;pending_rpc_=r;reason_="pending_driver_arm";auto arm=driver("prepare_arm");arm["attempt"]=a;arm["fence_seq"]=std::to_string(fence_seq_);reply(r,true,"prepare",arm);
  }else if(op=="renew"){
   if(!armed_||p.size()!=11)throw std::invalid_argument("lease authority");auto c=p;c.erase("sequence");c.erase("valid_until_ns");if(!dora_nav::execution::valid(c,c.at("backend_goal_id")))throw std::invalid_argument("lease context");for(auto k:{"robot_id","resource","backend_instance","boot_id"})if(c.at(k)!=binding_.at(k))throw std::invalid_argument("lease scope");
   auto until=uint64(p.at("valid_until_ns")),hard=uint64(c.at("hard_deadline_ns")),seq=uint64(p.at("sequence"));
   if(uint64(c.at("control_epoch"))!=epoch_||retired_.count(c.at("backend_goal_id").get<std::string>())||
      (!active_.empty()&&(c.at("task_id")!=active_.at("task_id")||c.at("backend_goal_id")!=active_.at("backend_goal_id")))){reply(r,false,"final",nullptr,"STALE_TARGET");return take();}
   if(!active_.empty()&&seq<=lease_seq_){reply(r,false,"final",nullptr,"STALE_RENEWAL");return take();}
   if(uint64(c.at("control_epoch"))!=epoch_||seq==0||until<=now||until>hard||until-now>uint64(cfg_.at("lease_max_ttl_ns"))||retired_.count(c.at("backend_goal_id"))||current_ack_.is_null()||number(c.at("limits").at("linear_speed_m_s"))>number(cfg_.at("max_linear"))||number(c.at("limits").at("angular_speed_rad_s"))>number(cfg_.at("max_angular")))throw std::invalid_argument("lease permit");
   if(!active_.empty()){auto old=active_,next=c;old.erase("limits");next.erase("limits");if(old!=next||number(c.at("limits").at("linear_speed_m_s"))>number(active_.at("limits").at("linear_speed_m_s"))||number(c.at("limits").at("angular_speed_rad_s"))>number(active_.at("limits").at("angular_speed_rad_s")))throw std::invalid_argument("lease conflict");}
   if(active_.empty()){
    J fence={{"ack",current_ack_},{"receipt_ns",current_ack_.at("ack_at_ns")},{"receipt_boot_id",binding_.at("boot_id")}};
    if(!window_.evidence(fence,now))throw std::invalid_argument("post-fence stop pending");
   }
   active_=c;lease_until_=until;lease_seq_=seq;reason_="lease";reply(r,true,"final",state());
  }else if(op=="state"){
   if(p.empty())reply(r,true,"final",state());else if(p.size()==1&&p.contains("attempt_id")){auto it=arm_results_.find(p.at("attempt_id"));if(it!=arm_results_.end())reply(r,true,"final",it->second);else if(!pending_.is_null()&&pending_.at("attempt_id")==p.at("attempt_id"))reply(r,true,"pending",state());else reply(r,false,"final",nullptr,"unknown");}else throw std::invalid_argument("state query");
  }else throw std::invalid_argument("unknown control");
 }catch(const std::exception&e){if(r.is_object()&&r.contains("id"))reply(r,false,"final",nullptr,e.what());if(armed_||!pending_.is_null())latch("control_invalid",now);}
 return take();
}
GateActions ExecutionGateV2::cancel_target(const J&payload,uint64_t now){
 advance(now);
 try{
  if(!bound_||fatal_)return take();
  auto context=payload.value("execution",active_);if(context.empty())return take();
  std::string goal=payload.value("goal_id",std::string());if(goal.empty())goal=context.at("backend_goal_id");
  if(!dora_nav::execution::valid(context,goal))throw std::invalid_argument("cancel context");
  for(auto k:{"robot_id","resource","backend_instance","boot_id"})if(context.at(k)!=binding_.at(k))throw std::invalid_argument("cancel scope");
  if(uint64(context.at("control_epoch"))!=epoch_)return take();
  // Already fenced (the coordinator's /2 retire, or an earlier cancel): no new gate-owned
  // fence, which would supersede the coordinator's; forward only the planner cleanup.
  if(retired_.count(goal)){actions_.cancels.push_back({{"goal_id",goal},{"execution",context},{"reason","user"}});return take();}
  if(!active_.empty()&&active_!=context)return take();
  const bool had_active=!active_.empty();
  auto request=J{{"binding",binding_},{"simulated",cfg_.at("simulated")},{"kind","retire"},{"operation_id",own_instance_.substr(0,80)+".cancel."+std::to_string(fence_seq_+1)},
   {"control_epoch",std::to_string(epoch_)},{"task_id",context.at("task_id")},{"backend_goal_id",goal}};
  remember("fence:"+request.at("operation_id").get<std::string>(),request);apply_fence(request,"",now);
  if(!had_active)actions_.cancels.push_back({{"goal_id",goal},{"execution",context},{"reason","user"}});
 }catch(const std::exception&){latch("invalid_cancel",now);}
 return take();
}
GateActions ExecutionGateV2::tick(uint64_t now){
 if(seen_tick_&&(now<last_tick_||now-last_tick_>uint64(cfg_.at("tick_timeout_ns"))))latch("tick_gap",now);
 seen_tick_=true;last_tick_=now;advance(now);return take();
}
GateActions ExecutionGateV2::filter(Twist cmd,const J&context,uint64_t now){
 advance(now);
 if(armed_&&!active_.empty()&&context==active_){
  if(!std::isfinite(cmd.vx)||!std::isfinite(cmd.vy)||!std::isfinite(cmd.wz)||cmd.vy!=0){latch("invalid_command",now);return take();}
  const auto linear=std::min(number(active_.at("limits").at("linear_speed_m_s")),
                             number(cfg_.at(cmd.vx<0?"max_reverse":"max_linear")));
  const auto angular=std::min(number(active_.at("limits").at("angular_speed_rad_s")),number(cfg_.at("max_angular")));
  double scale=1.;
  if(cmd.vx!=0)scale=std::min(scale,linear/std::abs(cmd.vx));
  if(cmd.wz!=0)scale=std::min(scale,angular/std::abs(cmd.wz));
  cmd.vx*=scale;cmd.wz*=scale;
  if(cmd_seq_==UINT64_MAX){latch("command_sequence_exhausted",now);return take();}
  auto m=driver("motion");for(auto k:{"control_epoch","task_id","backend_goal_id","hard_deadline_ns"})m[k]=active_.at(k);m["fence_seq"]=std::to_string(fence_seq_);m["cmd_seq"]=std::to_string(++cmd_seq_);m["issued_at_ns"]=std::to_string(now);auto age=uint64(cfg_.at("command_max_age_ns"));auto end=std::min({lease_until_,health_until_,now>UINT64_MAX-age?UINT64_MAX:now+age});m["valid_until_ns"]=std::to_string(end);m["gate_lease_ns"]=std::to_string(lease_until_);m["vx"]=cmd.vx;m["wz"]=cmd.wz;actions_.driver_commands.push_back(checked("DriverCommand",m));
 }else if(bound_)actions_.driver_commands.push_back(driver("idle_zero"));
 return take();
}
GateActions ExecutionGateV2::stop(const std::string&reason,uint64_t now){advance(now);latch(reason,now);return take();}
ExecutionGateV2::J ExecutionGateV2::state()const{return {{"binding",binding_},{"simulated",cfg_.at("simulated")},{"bound",bound_},{"armed",armed_},{"reason",reason_},{"control_epoch",std::to_string(epoch_)},{"fence_seq",std::to_string(fence_seq_)},{"attempt_id",pending_.is_null()?J():pending_.at("attempt_id")},{"restart_required",fatal_}};}
}
