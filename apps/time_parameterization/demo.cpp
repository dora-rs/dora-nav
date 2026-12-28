#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <nlohmann/json.hpp>

#include "channel.h"
#include "sim2d.h"

namespace {
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
constexpr double pi = 3.14159265358979323846;
constexpr double dt = 0.02;
double wrap(double a) { return std::remainder(a, 2 * pi); }

Json request(int index, double stamp) {
  Json poses = Json::array();
  auto add = [&](double x, double y) { poses.push_back({{"x", x}, {"y", y}}); };
  if (index == 0) {
    add(1, 2);
    add(9, 2);
  } else if (index == 1) {
    add(2, 2);
    add(5, 2);
    for (int i = 1; i < 80; ++i) {
      double a = pi * i / 160;
      add(5 + 2 * std::sin(a), 4 - 2 * std::cos(a));
    }
    add(7, 4);
    add(7, 8);
  } else {
    for (int i = 0; i < 240; ++i) {
      double u = i / 240.0;
      add(2 + 9 * u, 5 + 1.2 * std::sin(2 * pi * u));
    }
    add(11, 5);
  }
  return {{"header",
           {{"timestamp", stamp}, {"seq", index + 1}, {"frame_id", "map"}}},
          {"goal_id", std::string(1, 'A' + index)},
          {"error", false},
          {"poses", poses}};
}

void save(const std::string& name, std::string_view data) {
  std::ofstream output(name);
  output.exceptions(std::ios::badbit | std::ios::failbit);
  output << data << '\n';
  output.close();
}

struct Reference {
  double x, y, yaw, v, w;
};
struct Sample {
  double t, s, x, y, yaw, v, a;
};

class Track {
  std::vector<Sample> points;
  std::size_t i = 0;

 public:
  explicit Track(const Json& trajectory) {
    for (const auto& p : trajectory.at("points")) {
      Sample sample{
          p.at("time_from_start_s"), p.at("s_m"),   p.at("x"),     p.at("y"),
          p.at("yaw_rad"),           p.at("v_mps"), p.at("a_mps2")};
      if (!points.empty() &&
          (sample.t <= points.back().t || sample.s <= points.back().s))
        throw std::runtime_error("non-monotonic trajectory");
      points.push_back(sample);
    }
    if (points.size() < 3 || points.front().t != 0 || points.back().v != 0 ||
        trajectory.at("duration_s") != duration() || duration() > 120)
      throw std::runtime_error(
          "invalid trajectory or over 120 simulated seconds");
  }
  double duration() const { return points.back().t; }
  // Called in monotonic simulation time. Yaw and position share the arc
  // fraction.
  Reference at(double t) {
    while (i + 1 < points.size() && points[i + 1].t <= t) ++i;
    const auto& p = points[i];
    if (i + 1 == points.size()) return {p.x, p.y, p.yaw, 0, 0};
    const auto& q = points[i + 1];
    double tau = t - p.t, ds = q.s - p.s, v = p.v + p.a * tau;
    double f = (p.v + 0.5 * p.a * tau) * tau / ds, turn = wrap(q.yaw - p.yaw);
    return {p.x + (q.x - p.x) * f, p.y + (q.y - p.y) * f,
            wrap(p.yaw + turn * f), v, v * turn / ds};
  }
};

void follow(const std::string& id, const Json& trajectory, double offset) {
  Track track(trajectory);
  auto r = track.at(0);
  sim2d_dora::SimConfig cfg;
  cfg.start = {r.x - offset * std::sin(r.yaw), r.y + offset * std::cos(r.yaw),
               r.yaw};
  cfg.footprint = {{.25, .18}, {-.25, .18}, {-.25, -.18}, {.25, -.18}};
  cfg.cmd_timeout_s = .10;
  cfg.dt = dt;
  nav_costmap::OccupancyGrid map;
  std::string error;
  if (!nav_costmap::loadMapYaml("map.yaml", map, error))
    throw std::runtime_error(error);
  sim2d_dora::Sim2D sim(cfg, map);
  sim.step(0);
  std::ofstream log(id + "-steps.csv");
  log.exceptions(std::ios::failbit | std::ios::badbit);
  log << std::setprecision(17)
      << "t,rx,ry,ryaw,rv,rw,x,y,yaw,v,w,cmd_v,cmd_w,collisions\n";
  auto record = [&](double time, double v, double w) {
    auto p = sim.pose();
    log << time << ',' << r.x << ',' << r.y << ',' << r.yaw << ',' << r.v << ','
        << r.w << ',' << p.x << ',' << p.y << ',' << p.yaw << ',' << sim.v()
        << ',' << sim.w() << ',' << v << ',' << w << ',' << sim.collisions()
        << '\n';
  };
  record(0, 0, 0);
  const auto& limits = trajectory.at("limits");
  double vmax = std::min(1.5, limits.at("v_max_mps").get<double>());
  double wmax = std::min(2., limits.at("w_max_rad_s").get<double>());
  double t = 0, dist = 0, max_cross = 0;
  int stopped = 0;
  for (int step = 1; step * dt <= track.duration() + 5 && !sim.collisions();
       ++step) {
    const auto pose = sim.measuredPose();
    const double dx = r.x - pose.x, dy = r.y - pose.y;
    const double forward = dx * std::cos(pose.yaw) + dy * std::sin(pose.yaw);
    const double side = dy * std::cos(pose.yaw) - dx * std::sin(pose.yaw);
    const double heading = wrap(r.yaw - pose.yaw);
    double v = r.v * std::cos(heading) + 2 * forward;
    double w = r.w + 4 * heading + 5 * side;
    if (t >= track.duration()) {
      v = forward > .002 ? 2 * forward : 0;
      w = std::abs(heading) > .002 ? 4 * heading : 0;
    }
    v = std::clamp(std::clamp(v, 0., vmax), sim.v() - dt, sim.v() + dt);
    w = std::clamp(std::clamp(w, -wmax, wmax), sim.w() - 4 * dt,
                   sim.w() + 4 * dt);
    sim.setCmd(t, v, w);
    t = step * dt;
    sim.step(t);
    r = track.at(t);
    record(t, v, w);
    const auto p = sim.pose();
    max_cross = std::max(max_cross, std::abs((p.y - r.y) * std::cos(r.yaw) -
                                             (p.x - r.x) * std::sin(r.yaw)));
    dist = std::hypot(p.x - r.x, p.y - r.y);
    if (t >= track.duration() && dist <= .10 && sim.v() == 0 && sim.w() == 0)
      ++stopped;
    else
      stopped = 0;
    if (stopped >= 26) break;
  }
  log.close();
  bool ok = stopped >= 26 && !sim.collisions() && max_cross <= .20;
  save(id + "-result.json", Json{{"goal_id", id},
                                 {"success", ok},
                                 {"sim_time_s", t},
                                 {"end_error_m", dist},
                                 {"max_cross_track_m", max_cross},
                                 {"collisions", sim.collisions()},
                                 {"timeout", stopped < 26 && !sim.collisions()}}
                                .dump());
  if (!ok) throw std::runtime_error(id + " tracking failed");
}
}  // namespace

int main() try {
  Json offset;
  std::ifstream("offset.json") >> offset;
  const auto start = Clock::now();
  timing::Channel channel;
  for (int index = 0; index < 3; ++index) {
    Json path, status, trajectory;
    auto deadline = Clock::now() + std::chrono::seconds(10);
    const std::string id(1, 'A' + index);
    while (status.is_null() || trajectory.is_null()) {
      auto event = channel.next();
      if (!event || read_dora_event_type(event.get()) != DoraEventType_Input)
        throw std::runtime_error(id + " Dora error or premature close");
      if (Clock::now() > deadline)
        throw std::runtime_error(id + " reply timeout");
      auto key = channel.view(event, read_dora_input_id);
      if (key == "pulse") {
        if (path.is_null()) {
          path = request(
              index,
              std::chrono::duration<double>(Clock::now() - start).count());
          auto bytes = path.dump();
          save(id + "-path.json", bytes);
          channel.send("path", bytes);
        }
        continue;
      }
      const bool is_status = key == "status";
      if (!is_status && key != "trajectory")
        throw std::runtime_error("unknown input");
      auto bytes = channel.view(event, read_dora_input_data);
      Json& msg = is_status ? status : trajectory;
      if (!msg.is_null()) throw std::runtime_error(id + " duplicate reply");
      save(id + "-" + std::string(key) + ".json", bytes);
      msg = Json::parse(bytes.begin(), bytes.end());
      if (path.is_null() || msg.at("goal_id") != id ||
          msg.contains("execution") != path.contains("execution") ||
          (path.contains("execution") &&
           path.at("execution") != msg.at("execution")) ||
          (is_status ? msg.at("seq") != path.at("header").at("seq")
                     : msg.at("header") != path.at("header")) ||
          msg.at("version") != (is_status
                                    ? "time_parameterization.status/v1"
                                    : "time_parameterization.trajectory/v1"))
        throw std::runtime_error(id + " mismatched reply");
      if (is_status && msg.at("success") != true)
        throw std::runtime_error(id + " rejected: " + msg.at("reason").dump());
    }
    follow(id, trajectory, offset.get<double>());
  }
  return 0;
} catch (const std::exception& e) {
  std::cerr << "[time_parameterization_demo] " << e.what() << '\n';
  return 1;
}
