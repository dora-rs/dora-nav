#include "planning_session.h"

#include <algorithm>
#include <iostream>
#include <limits>

namespace astar_planner {
namespace {
void require(bool ok, const char* msg) {
  if (!ok) throw std::invalid_argument(msg);
}
double number(const Json& j, const char* field) {
  auto& v = j.at(field);
  require(v.is_number() && std::abs(v.get<double>()) <= 2e6, field);
  return v.get<double>();
}
uint64_t indexOf(const Json& j, const char* field) {
  require(j.at(field).is_number_unsigned(), field);
  return j.at(field).get<uint64_t>();
}
void mapFrame(const Json& j) {
  require(j.value("frame", "map") == "map" && j.value("frame_id", "map") == "map" &&
              j.value("header", Json::object()).value("frame_id", "map") == "map",
          "not map frame");
}
Json execution(const Json& j) {
  if (!j.contains("execution")) return nullptr;
  const auto& e = j.at("execution");
  require(e.is_object() && !e.empty(), "execution");
  return e;
}
double distance(Point a, Point b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }
}  // namespace

bool PlanningSession::updateZones(const Json& j) {
  require(j.at("schema") == "astar.constraints/v1" && j.at("header").at("frame_id") == "map",
          "constraints schema/frame");
  mapFrame(j);
  indexOf(j.at("header"), "stamp_ns");
  indexOf(j.at("header"), "header_seq");
  auto revision = indexOf(j, "revision");
  if (revision <= revision_) return false;
  std::vector<Zone> zones;
  for (auto name : {"keepout", "cost_zones"}) {
    auto& list = j.at(name);
    require(list.is_array() && list.size() <= 64, "zone list");
    for (auto& item : list) {
      Zone z{number(item, "xmin"), number(item, "ymin"), number(item, "xmax"), number(item, "ymax"), -1};
      require(z.xmin < z.xmax && z.ymin < z.ymax, "rectangle");
      if (std::string(name) == "cost_zones") {
        z.penalty = number(item, "penalty");
        require(z.penalty >= 0, "penalty");
      }
      zones.push_back(z);
    }
  }
  bool changed = planner_.replaceZones(zones);
  revision_ = revision;
  return changed;
}

// Status and pose travel on different ports. A healthy status alone never
// authorizes projection, and a pose for a newer pair cannot satisfy an older one.
bool PlanningSession::match() {
  if (!status_key_ || !gate_.empty()) return false;
  auto it = pending_.find(*status_key_);
  if (it == pending_.end()) return false;
  current_ = std::move(it->second);
  pending_.erase(it);
  waiting_for_pose_ = false;
  pose_invalid_ = false;
  return true;
}

bool PlanningSession::updatePose(const char* data, size_t size) {
  const bool paired = planner_.config().require_loc_status;
  auto sample = poses_.read(data, size, paired);
  if (!sample) return false;
  if (!paired) {
    current_ = std::move(sample);
    pose_invalid_ = false;
    return true;
  }
  const auto key = *sample->key;
  if (status_key_ && (key < *status_key_ || (key == *status_key_ && !gate_.empty()))) return false;
  pending_.emplace(key, std::move(*sample));
  if (pending_.size() > 32) pending_.erase(pending_.begin());
  return match();
}

void PlanningSession::clearScans() {
  scans_.clear();
  scan_bytes_ = 0;
  scan_since_ = 0;
  scan_key_ = {};
}

void PlanningSession::loseScans() {
  clearScans();
  scan_missing_ = true;
}

void PlanningSession::invalidatePose() {
  pose_invalid_ = pose_invalid_ || current_ || core_.active() || !pending_.empty();
  current_.reset();
  pending_.clear();
  waiting_for_pose_ = false;
  ready_ = nullptr;
  if (!scans_.empty()) loseScans();
}

bool PlanningSession::updateStatus(const Json& j) {
  const auto& h = j.at("header");
  require(j.at("schema") == "hdl.localization_status/v1" && h.at("frame_id") == "none", "loc_status schema/frame");
  Key key{indexOf(j, "generation"), indexOf(h, "header_seq")};
  auto state = j.at("state").get<std::string>();
  std::string reason = "loc_invalid";
  if (j.value("event", "") == "reset" || state == "reset" || state == "relocalizing")
    reason = "loc_reset";
  else if (state == "lost")
    reason = "loc_lost";
  else if (state == "initializing")
    reason = "loc_initializing";
  else if (state == "converged" && h.value("validity", "") == "ok")
    reason.clear();
  if (status_key_ && (key < *status_key_ || (key == *status_key_ && (reason.empty() || !gate_.empty()))))
    return false;
  const bool reset = status_key_ && key.first > status_key_->first;
  status_key_ = key;
  gate_ = reason;
  waiting_for_pose_ = reason.empty();
  gate_header_ = Json::object();
  if (h.contains("stamp_ns") && h["stamp_ns"].is_number_unsigned()) gate_header_["stamp_ns"] = h["stamp_ns"];
  if (h.contains("clock_domain") && h["clock_domain"].is_string())
    gate_header_["clock_domain"] = h["clock_domain"];
  current_.reset();
  pending_.erase(pending_.begin(), pending_.lower_bound(key));
  if (!reason.empty()) {
    pending_.erase(key);
    if (!scans_.empty()) loseScans();
    return true;
  }
  bool matched = match();
  if (reset) return true;
  return matched;
}

void PlanningSession::scan(const char* data, size_t size, double t) {
  nav_costmap::LaserScan s;
  require(size > 28 && size <= 28 + 4 * 16384 &&
              nav_costmap::parseScan(reinterpret_cast<const uint8_t*>(data), size, s) && std::isfinite(s.stamp) &&
              std::isfinite(s.angle_min) && std::isfinite(s.angle_increment) && s.range_min >= 0 &&
              s.range_max > s.range_min && s.range_max <= 1e5 && !s.ranges.empty(),
          "scan header");
  const bool has_hit = std::any_of(s.ranges.begin(), s.ranges.end(),
                                   [&](float r) { return r >= s.range_min && r <= s.range_max; });
  const bool no_echo = std::all_of(s.ranges.begin(), s.ranges.end(),
                                   [](float r) { return r == std::numeric_limits<float>::infinity(); });
  require(has_hit || no_echo, "scan ranges");
  // No source generation on the wire. Associate only with the receiving
  // stream's unambiguous pair, never by comparing sensor and host stamps.
  // A newer pose can precede recovery status even while the old gate is closed.
  if (pending_.size() > 1 || (waiting_for_pose_ && !pending_.empty())) {
    loseScans();
    return;
  }
  if (!current_ && pending_.empty() && !waiting_for_pose_) {
    loseScans();
    return;
  }
  if (!scans_.empty() || !current_ || !pending_.empty()) {
    auto key = pending_.empty() ? *status_key_ : pending_.begin()->first;
    if (scans_.empty()) {
      scan_key_ = key;
      scan_since_ = t;
    }
    if (key != scan_key_ || scans_.size() >= 8 || scan_bytes_ + size > 262144) {
      loseScans();
      return;
    }
    scan_bytes_ += size;
  }
  scans_.push_back(std::move(s));
}

bool PlanningSession::applyScans() {
  if (!current_ || scans_.empty()) return false;
  if (scan_bytes_ && current_->key != scan_key_) return false;
  const auto& map = planner_.costmap();
  auto& p = current_->pose;
  // Bound the coordinates before worldToMap converts them to int. Use
  // exactly the same origin check as Costmap2D::updateObstacles.
  int mx, my;
  if (p.x < map.originX() || p.y < map.originY() || p.x >= map.originX() + map.width() * map.resolution() ||
      p.y >= map.originY() + map.height() * map.resolution() || !map.worldToMap(p.x, p.y, mx, my)) {
    loseScans();
    return false;
  }
  try {
    const auto before = map.costs();
    for (const auto& scan : scans_) {
      if (!current_->fresh()) {
        invalidatePose();  // Also discard this incomplete batch.
        return false;
      }
      planner_.onScan(p, scan);
    }
    const bool blocked = before != map.costs() && !planner_.safe(path_, access_);
    if (!current_->fresh()) {
      invalidatePose();
      return false;
    }
    clearScans();
    scan_missing_ = false;  // An unchanged map is still a completed observation.
    return blocked;
  } catch (const std::exception& e) {
    loseScans();
    std::cerr << "[astar_planner] scan projection failed: " << e.what() << "\n";
    return false;
  }
}

void Reply::fail(const std::string& reason) {
  path = nullptr;
  status.update({{"success", false},
                 {"reason", reason},
                 {"waypoints", 0},
                 {"key_count", 0},
                 {"length_m", 0.},
                 {"weighted_cost", 0.}});
  for (auto k : {"actual_start", "actual_goal", "access_index", "search_start", "start_offset_m", "goal_offset_m"})
    status.erase(k);
  status["header"]["reason"] = reason;
  status["header"]["validity"] = "invalid";
}

bool PlanningSession::confirmPath(Reply& reply) {
  if (current_ && current_->fresh()) return true;
  invalidatePose();
  awaiting_recovery_ = true;
  path_.clear();
  access_ = 0;
  last_error_ = "pose_invalid";
  reply.fail(last_error_);
  return false;
}

Reply PlanningSession::result(double t, const std::string& trigger, const std::string& reason) {
  Reply out;
  auto& status = out.status;
  auto goal = core_.goal();
  PlanResult r;
  bool attempted = false;
  if (reason.empty()) {
    if (current_ && current_->fresh()) {
      attempted = true;
      r = planner_.plan(current_->pose, goal[0], goal[1]);
    } else {
      invalidatePose();
      r.reason = "pose_invalid";
    }
  } else {
    r.reason = reason;
  }
  if (reason != "invalid_input") {
    awaiting_recovery_ = !attempted;
    last_error_ = r.reason;
    path_ = std::move(r.poses);
    access_ = r.access;
  }
  Json source = current_ ? current_->header : Json::object();
  if (!current_ && gate_header_.is_object() && reason.find("loc_") == 0) source = gate_header_;
  bool timed =
      source.contains("stamp_ns") && source.value("clock_domain", "") != "" && source.contains("validity");
  Json header = {{"header_seq", ++sequence_},
                 {"seq", sequence_},
                 {"timestamp", t},
                 {"source", "astar_planner"},
                 {"frame_id", "none"},
                 {"stamp_ns", source.value("stamp_ns", Json(nullptr))},
                 {"clock_domain", source.value("clock_domain", "unknown")},
                 {"validity", timed ? "ok" : "unknown"},
                 {"reason", timed ? "" : "missing_time_or_validity"}};
  status = {{"header", header},
            {"schema", "astar.plan_status/v1"},
            {"interface_version", 2},
            {"path_frame", "map"},
            {"plan_id", sequence_},
            {"revision", revision_},
            {"goal_id", core_.goalId()},
            {"trigger", trigger},
            {"success", r.ok},
            {"reason", r.reason},
            {"goal", goal},
            {"attempted", attempted}};
  if (!core_.execution().empty()) status["execution"] = core_.execution();
  if (current_ && planner_.config().require_loc_status && current_->key)
    status["localization"] = {{"generation", current_->key->first}, {"header_seq", current_->key->second}};
  if (current_) status["start"] = Point{current_->pose.x, current_->pose.y};
  if (!r.ok)
    out.fail(r.reason);
  else {
    double length = 0;
    Json poses = Json::array();
    for (size_t i = 0; i < path_.size(); i++) {
      auto p = path_[i];
      if (i) length += distance(path_[i - 1], p);
      poses.push_back({{"x", p[0]}, {"y", p[1]}});
    }
    status.update({{"length_m", length},
                   {"weighted_cost", r.cost},
                   {"waypoints", path_.size()},
                   {"key_count", r.keys.size()},
                   {"actual_start", path_.front()},
                   {"actual_goal", path_.back()},
                   {"search_start", path_[access_]},
                   {"access_index", access_},
                   {"start_offset_m", distance({current_->pose.x, current_->pose.y}, path_[access_])},
                   {"goal_offset_m", distance(goal, path_.back())}});
    header["frame_id"] = "map";
    out.path = {{"header", header},     {"schema", "path/v1"},    {"interface_version", 2},
                {"plan_id", sequence_}, {"revision", revision_},  {"goal_id", core_.goalId()},
                {"error", false},       {"key_waypoints", r.keys}};
    out.path["poses"] = std::move(poses);
    if (!core_.execution().empty()) out.path["execution"] = core_.execution();
  }
  status["plan_ms"] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin_).count();
  if (attempted) confirmPath(out);
  return out;
}

std::optional<Reply> PlanningSession::input(double t, const std::string& port, const char* data, size_t size) {
  begin_ = std::chrono::steady_clock::now();
  ready_ = nullptr;
  const auto& cfg = planner_.config();
  const bool goal = port == "goal";
  bool changed = false, paired = false, reset = false;
  std::string gid;
  // Housekeeping is event driven. Cancellation and replacement still take
  // precedence over publication of any failure detected here.
  if (scan_bytes_ && t - scan_since_ >= 1.) loseScans();
  if (current_ && !current_->fresh()) invalidatePose();
  try {
    if (port == "scan")
      scan(data, size, t);
    else if (port == "pose")
      paired = updatePose(data, size);
    else if (port == "initialpose" && poses_.runtime()) {
      if (poses_.reset(data, size)) {
        invalidatePose();
        if (cfg.require_loc_status) {
          gate_ = "loc_reset";
          gate_header_ = Json::object();
        }
      }
    } else if (port != "tick") {
      require(size > 0 && size <= 1048576, "payload size");
      auto j = dora_nav::source::parse_json_strict(std::string_view(data, size), 1048576);
      require(j.is_object(), "object");
      if (goal) {
        gid = j.contains("id") ? j.at("id").get<std::string>() : "g" + std::to_string(++generated_);
        require(!gid.empty() && gid.size() <= 256, "goal id");
        mapFrame(j);
        require(j.value("kind", "map") == "map", "goal kind");
        if (j.contains("yaw")) number(j, "yaw");
        auto e = execution(j);
        require(e.empty() || dora_nav::execution::valid(e, gid), "execution");
        if (!core_.onGoal(t, gid, number(j, "x"), number(j, "y"), e)) return {};
      } else if (port == "cancel") {
        core_.onCancel(t, j.value("goal_id", ""), execution(j));
      } else if (port == "goal_status") {
        auto st = j.at("state");
        if (st == "SUCCEEDED" || st == "ABORTED" || st == "CANCELED")
          core_.onGoalEnded(t, j.at("id").get<std::string>(), execution(j));
      } else if (port == "loc_status" && cfg.require_loc_status) {
        auto previous = status_key_;
        paired = updateStatus(j);
        reset = previous && status_key_ && previous->first != status_key_->first;
      } else if (port == "constraints")
        changed = updateZones(j);
    }
  } catch (const std::exception& e) {
    std::cerr << "[astar_planner] invalid " << port << ": " << e.what() << "\n";
    if (goal) {
      auto reply = result(t, port, "invalid_input");
      reply.status["goal_id"] = gid;
      reply.status.erase("execution");
      reply.status.erase("goal");
      return reply;
    }
    if (port == "scan") loseScans();
    if (port == "pose" || (port == "initialpose" && poses_.runtime())) invalidatePose();
    if (port == "loc_status" && cfg.require_loc_status) {
      invalidatePose();
      gate_ = "loc_invalid";
      gate_header_ = Json::object();
    }
  }
  if (current_ && !current_->fresh()) invalidatePose();
  if (scan_bytes_ && ((status_key_ && *status_key_ > scan_key_) ||
                      ((!current_ || current_->key != scan_key_) && !pending_.empty() && pending_.begin()->first > scan_key_)))
    loseScans();
  const bool blocked = applyScans();
  if (cfg.publish_pose_ready && paired && current_) ready_ = current_->header;
  if (!core_.active()) return {};
  std::string error;
  if (cfg.require_loc_status && !gate_.empty() && (gate_ != "loc_not_ready" || !pending_.empty()))
    error = gate_;
  else if (pose_invalid_)
    error = "pose_invalid";
  else if (scan_missing_)
    error = "scan_unavailable";
  else if (!current_)
    error = "no_pose";
  // A scan for the new pair fences planning until projection or explicit
  // loss. A healthy status can leave the session temporarily without a pose.
  const bool scan_waits_for_pose = waiting_for_pose_ && status_key_ && *status_key_ == scan_key_ &&
                                   pending_.empty();
  if (!scans_.empty() && (error.empty() || (error == "no_pose" && scan_waits_for_pose))) {
    if (goal) {
      path_.clear();
      access_ = 0;
      last_error_.clear();
    }
    if (goal || reset || (changed && cfg.replan_changes)) awaiting_recovery_ = true;
    return {};
  }
  if (goal) return result(t, port, error);
  if (!error.empty()) {
    if (last_error_ == error) return {};
    if (error == "no_pose" && !reset && !(changed && cfg.replan_changes)) return {};
    if (error == "loc_not_ready" && !paired) return {};
    return result(t, port, error);
  }
  if (!awaiting_recovery_ && !reset && !(cfg.replan_changes && (changed || blocked))) return {};
  return result(t, port, "");
}
}  // namespace astar_planner
