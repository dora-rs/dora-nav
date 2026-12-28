#pragma once
#include <chrono>
#include <map>

#include "planner_core.h"
#include "pose_guard.h"

namespace astar_planner {

struct Reply {
  Json status, path;
  void fail(const std::string& reason);
};

class PlanningSession {
 public:
  PlanningSession(GlobalPlanner& planner, PlannerCore& core)
      : PlanningSession(planner, core, PoseGuard(planner.config().pose_source)) {}
  PlanningSession(GlobalPlanner& planner, PlannerCore& core, PoseGuard poses)
      : planner_(planner), core_(core), poses_(std::move(poses)) {}
  // The node finishes a reply synchronously, before accepting another input.
  bool confirmPath(Reply& reply);
  const Json& readyHeader() const { return ready_; }
  std::optional<Reply> input(double t, const std::string& port, const char* data, size_t size);

 private:
  using Key = PoseKey;
  using Sample = PoseSample;
  void clearScans();
  void loseScans();
  bool applyScans();
  void invalidatePose();
  bool updateZones(const Json&);
  bool updatePose(const char*, size_t);
  bool updateStatus(const Json&);
  bool match();
  void scan(const char*, size_t, double);
  Reply result(double t, const std::string& trigger, const std::string& reason);
  GlobalPlanner& planner_;
  PlannerCore& core_;
  PoseGuard poses_;
  bool awaiting_recovery_ = false;
  bool pose_invalid_ = false, waiting_for_pose_ = false, scan_missing_ = false;
  std::vector<nav_costmap::LaserScan> scans_;
  Key scan_key_{};
  double scan_since_ = 0;
  size_t scan_bytes_ = 0, access_ = 0;
  std::map<Key, Sample> pending_;
  std::optional<Key> status_key_;
  std::optional<Sample> current_;
  Json ready_, gate_header_;
  std::string gate_ = "loc_not_ready", last_error_;
  std::vector<Point> path_;
  uint64_t revision_ = 0, sequence_ = 0, generated_ = 0;
  std::chrono::steady_clock::time_point begin_;
};
}  // namespace astar_planner
