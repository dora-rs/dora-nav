#include "plan_inbox.h"

#include <algorithm>
#include <cmath>
#include <dora_nav/astar_path.hpp>
#include <limits>
#include <stdexcept>

namespace pure_pursuit {
namespace {
using Json = nlohmann::json;
void check(bool ok) {
  if (!ok) throw std::invalid_argument("invalid planner result");
}
double scalar(const Json& j, const char* k) {
  const auto& n = j.at(k);
  check(n.is_number() && std::isfinite(n.get<double>()));
  return n.get<double>();
}
uint64_t index(const Json& j, const char* k) {
  check(j.at(k).is_number_unsigned());
  return j.at(k).get<uint64_t>();
}
}  // namespace

void PlanInbox::invalidate() {
  rejected_ = true;
  parts_.clear();
  speeds_.clear();
  points_.clear();
}

void PlanInbox::loseLocalization() {
  lost_ = loc_;
  healthy_ = false;
  invalidate();
}

// Called before replacing the controller's cached pose and receive time.
// Old or duplicate poses must not refresh the watchdog.
bool PlanInbox::acceptPose(const Json& header) {
  Key key{index(header, "generation"), index(header, "header_seq")};
  if ((pose_ && key <= *pose_) || (lost_ && key <= *lost_) || (loc_ && key < *loc_)) return false;
  pose_ = key;
  return true;
}

void PlanInbox::localization(double t, const Json& j) {
  const auto& h = j.at("header");
  check(j.at("schema") == "hdl.localization_status/v1" && h.at("frame_id") == "none");
  Key key{index(j, "generation"), index(h, "header_seq")};
  if (loc_ && key < *loc_) return;
  bool ok = j.at("state") == "converged" && h.at("validity") == "ok" && j.value("event", "cloud") == "cloud";
  if (key == loc_ && ok) return;  // replays cannot refresh the watchdog
  loc_ = key;
  if (!ok) return loseLocalization();
  healthy_ = true;
  loc_time_ = t;
}

void PlanInbox::decode(const Json& j, bool timed) {
  namespace astar = dora_nav::astar;
  if (!timed) {
    check(astar::path(j));
    for (const auto& p : j.at("poses")) points_.push_back({p.at("x"), p.at("y")});
    return;
  }
  check(j.at("version") == "time_parameterization.trajectory/v1" && astar::header(j, "map"));
  const auto& pts = j.at("points");
  check(pts.is_array() && pts.size() >= 3 && pts.size() <= 100000);
  const auto& limits = j.at("limits");
  const double vmax = scalar(limits, "v_max_mps");
  omega_ = scalar(limits, "w_max_rad_s");
  check(vmax > 0 && omega_ > 0);
  double prev = -1;
  for (const auto& p : pts) {
    double x = scalar(p, "x"), y = scalar(p, "y"), v = scalar(p, "v_mps"),
           time = scalar(p, "time_from_start_s");
    check(std::abs(x) <= 1e6 && std::abs(y) <= 1e6 && v >= 0 && v <= vmax && time > prev);
    if (points_.empty())
      check(time == 0 && v == 0);
    else {
      const auto& a = points_.back();
      double ds = std::hypot(x - a[0], y - a[1]);
      check(ds > 0 && std::abs(ds - (time - prev) * (v + speeds_.back()) * .5) <= 1e-8);
    }
    points_.push_back({x, y});
    speeds_.push_back(v);
    prev = time;
  }
  check(speeds_.back() == 0 && scalar(j, "duration_s") == prev);
}

// Pure Pursuit follows geometry, so use the profile at spatial progress,
// not wall-clock time. Use the first moving sample to leave a stopped endpoint.
double PlanInbox::speed(size_t i) const {
  if (speeds_.empty()) return std::numeric_limits<double>::infinity();
  return speeds_.at(std::clamp(i, size_t(1), speeds_.size() - 2));
}

void PlanInbox::receive(double t, const std::string& port, const Json& j, const ControllerParams& cfg) {
  namespace astar = dora_nav::astar;
  const bool timed = cfg.plan_input == "timed_v2";
  try {
    if (port == "loc_status") {
      if (cfg.require_loc_status) {
        if (healthy_ && t - loc_time_ >= cfg.pose_timeout_s) loseLocalization();
        localization(t, j);
      }
      return;
    }
    check(astar::identity(j));
    auto id = index(j, "plan_id"), rev = index(j, "revision");
    if (id < id_ || (id == id_ && rejected_)) return;
    if (id > id_) {
      invalidate();
      id_ = id;
      check(rev >= revision_);
      revision_ = rev;
      goal_ = j.at("goal_id");
      execution_ = j.value("execution", Json());
      since_ = t;
      rejected_ = false;
    }
    check(rev == revision_ && goal_ == j.at("goal_id") && execution_ == j.value("execution", Json()));
    auto [it, added] = parts_.emplace(port, j);
    if (!added) {
      check(it->second == j);
      return;
    }
    if (port == "plan_status") {
      check(j.at("schema") == "astar.plan_status/v1" && j.at("success") == true && astar::header(j, "none"));
      if (cfg.require_loc_status) {
        const auto& loc = j.at("localization");
        planned_at_ = {index(loc, "generation"), index(loc, "header_seq")};
      }
    } else if (port == (timed ? "trajectory" : "path")) {
      decode(j, timed);
    } else {
      check(timed && (port == "smooth_status" || port == "timing_status"));
      check(j.at("success") == true && index(j, "seq") == id &&
            j.at("version") ==
                (port == "smooth_status" ? "path_smoother.status/v1" : "time_parameterization.status/v1"));
    }
    const auto data = parts_.find(timed ? "trajectory" : "path");
    const auto status = parts_.find("plan_status");
    if (data != parts_.end() && status != parts_.end()) {
      // Both headers come from the same planner attempt. Only their frames differ.
      auto header = status->second.at("header");
      header["frame_id"] = "map";
      check(header == data->second.at("header"));
    }
  } catch (const std::exception&) {
    if (port == "loc_status") return loseLocalization();
    invalidate();
  }
}

bool PlanInbox::ready(double t, const ControllerParams& cfg, const std::string& goal, const Json& execution,
                      double x, double y) {
  if (rejected_ || !id_) return false;
  if (cfg.path_timeout_s > 0 && t - since_ >= cfg.path_timeout_s) invalidate();
  if (cfg.require_loc_status && healthy_ && t - loc_time_ >= cfg.pose_timeout_s) loseLocalization();
  const bool timed = cfg.plan_input == "timed_v2";
  if (parts_.size() != (timed ? 4 : 2) || goal_ != goal || execution_ != execution) return false;
  if (cfg.require_loc_status && (!healthy_ || pose_ != loc_ || (lost_ && planned_at_ <= *lost_) ||
                                 planned_at_ > *loc_ || planned_at_.first != loc_->first))
    return false;
  const auto& status = parts_.at("plan_status");
  if (points_.empty() || !status.contains("goal") || status["goal"] != Json::array({x, y}) ||
      !status.contains("actual_goal") || status["actual_goal"] != Json(points_.back()) ||
      !status.contains("actual_start") || status["actual_start"] != Json(points_.front()))
    return false;
  if (timed) return parts_.at("timing_status").value("output_points", Json()) == points_.size();
  return status.value("waypoints", Json()) == points_.size();
}
}  // namespace pure_pursuit
