#include <algorithm>
#include <array>
#include <atomic>
#include <functional>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <iterator>
#include <mutex>
#include <string_view>
#include <thread>
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/clock.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/msgs/pose_v.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/transport/Node.hh>

namespace {
struct Waypoint {
  double elapsed;
  double x;
  double y;
  double z = 0.28;
};

// Gazebo world coordinates. Wait for Nav2, cross the doorway, then swing south
// of the east pillar before turning north into the open aisle.
constexpr std::array<Waypoint, 11> office_route{{
    {0.0, -2.60, -3.16},
    {6.0, -2.60, -3.16},
    {10.5, -2.10, -2.65},
    {17.5, -1.23, -0.45},
    {20.5, -0.50, -0.12},
    {28.0, 1.90, -0.12},
    {29.5, 1.90, -0.12},
    {35.5, 3.60, -1.32},
    {41.0, 5.25, -1.17},
    {45.5, 6.65, -0.46},
    {51.0, 6.75, 1.25},
}};

// Closed low-altitude loop: west loop around pillar_west and the practice
// low gate, then through the central doorway / east round gate, around
// pillar_east and back through the north tall gate and doorway.  The waypoints
// are 0.45 m samples of a smooth line/arc path (minimum turn radius about
// 1.1 m).  The target is a 1.5 m/s^2 multicopter with no obstacle avoidance,
// so the route time schedule slows it in the tight turns (about 0.93 m/s)
// and lets it run on the straights (about 1.45 m/s): with the default pace
// 1.10 the mean speed is about 1.27 m/s.  That keeps the target clear of
// walls, pillars, gate frames and the moving pedestrians; a constant-speed
// schedule made it swing wide into the north wall.  Vertical waypoints stay at
// 1.60 m, above the moving boxes and below the low gate beams.
constexpr double flight_time_scale = 1.65;
constexpr std::array<Waypoint, 80> flight_route{{
    {  0.00, -2.20, -0.30, 1.60},
    {  0.66, -2.64, -0.22, 1.60},
    {  1.35, -3.02,  0.02, 1.60},
    {  2.05, -3.29,  0.37, 1.60},
    {  2.75, -3.41,  0.80, 1.60},
    {  3.41, -3.42,  1.25, 1.60},
    {  4.04, -3.42,  1.70, 1.60},
    {  4.63, -3.42,  2.15, 1.60},
    {  5.24, -3.42,  2.60, 1.60},
    {  5.88, -3.38,  3.05, 1.60},
    {  6.57, -3.18,  3.45, 1.60},
    {  7.33, -2.84,  3.74, 1.60},
    {  8.16, -2.41,  3.87, 1.60},
    {  9.03, -1.97,  3.83, 1.60},
    {  9.89, -1.57,  3.62, 1.60},
    { 10.68, -1.29,  3.28, 1.60},
    { 11.41, -1.16,  2.85, 1.60},
    { 12.08, -1.16,  2.40, 1.60},
    { 12.72, -1.16,  1.95, 1.60},
    { 13.33, -1.16,  1.50, 1.60},
    { 13.95, -1.16,  1.05, 1.60},
    { 14.60, -1.05,  0.61, 1.60},
    { 15.28, -0.78,  0.25, 1.60},
    { 15.95, -0.40,  0.02, 1.60},
    { 16.62,  0.04, -0.06, 1.60},
    { 17.27,  0.48, -0.17, 1.60},
    { 17.93,  0.92, -0.24, 1.60},
    { 18.58,  1.32, -0.44, 1.60},
    { 19.26,  1.62, -0.77, 1.60},
    { 19.94,  1.78, -1.19, 1.60},
    { 20.64,  1.80, -1.64, 1.60},
    { 21.34,  1.80, -2.09, 1.60},
    { 22.03,  1.90, -2.53, 1.60},
    { 22.73,  2.13, -2.91, 1.60},
    { 23.47,  2.48, -3.20, 1.60},
    { 24.24,  2.89, -3.37, 1.60},
    { 25.02,  3.34, -3.39, 1.60},
    { 25.76,  3.77, -3.28, 1.60},
    { 26.44,  4.14, -3.02, 1.60},
    { 27.08,  4.44, -2.69, 1.60},
    { 27.70,  4.74, -2.35, 1.60},
    { 28.28,  5.04, -2.02, 1.60},
    { 28.84,  5.35, -1.69, 1.60},
    { 29.41,  5.65, -1.36, 1.60},
    { 29.97,  5.96, -1.04, 1.60},
    { 30.53,  6.28, -0.72, 1.60},
    { 31.10,  6.59, -0.39, 1.60},
    { 31.69,  6.86, -0.03, 1.60},
    { 32.30,  7.07,  0.37, 1.60},
    { 32.90,  7.17,  0.81, 1.60},
    { 33.51,  7.16,  1.25, 1.60},
    { 34.12,  7.06,  1.69, 1.60},
    { 34.71,  6.91,  2.12, 1.60},
    { 35.29,  6.71,  2.52, 1.60},
    { 35.85,  6.45,  2.89, 1.60},
    { 36.42,  6.13,  3.21, 1.60},
    { 36.99,  5.78,  3.49, 1.60},
    { 37.56,  5.39,  3.71, 1.60},
    { 38.14,  4.96,  3.84, 1.60},
    { 38.73,  4.51,  3.90, 1.60},
    { 39.33,  4.06,  3.89, 1.60},
    { 39.93,  3.62,  3.80, 1.60},
    { 40.54,  3.21,  3.62, 1.60},
    { 41.14,  2.85,  3.35, 1.60},
    { 41.74,  2.55,  3.02, 1.60},
    { 42.32,  2.30,  2.65, 1.60},
    { 42.90,  2.08,  2.26, 1.60},
    { 43.46,  1.85,  1.87, 1.60},
    { 44.04,  1.60,  1.51, 1.60},
    { 44.64,  1.52,  1.07, 1.60},
    { 45.28,  1.33,  0.66, 1.60},
    { 45.93,  1.03,  0.33, 1.60},
    { 46.59,  0.65,  0.09, 1.60},
    { 47.23,  0.22, -0.03, 1.60},
    { 47.85, -0.23, -0.07, 1.60},
    { 48.44, -0.67, -0.14, 1.60},
    { 49.02, -1.11, -0.24, 1.60},
    { 49.59, -1.56, -0.30, 1.60},
    { 50.19, -2.00, -0.31, 1.60},
    { 50.46, -2.20, -0.30, 1.60},
}};



// The extended route branches into the annex after rounding the east pillar,
// then rejoins the original route before the return through the central door.
constexpr std::array<Waypoint, 12> annex_leg{{
    {24.0, 7.45, 1.38, 1.12},
    {26.1, 8.85, 1.43, 1.08},
    {28.8, 10.25, 2.10, 0.94},
    {32.8, 12.48, 2.27, 1.23},
    {36.1, 14.68, 2.38, 1.17},
    {38.5, 15.53, 1.03, 0.91},
    {42.0, 15.52, -1.34, 1.19},
    {45.1, 13.85, -2.39, 1.09},
    {50.4, 10.53, -2.41, 0.88},
    {53.9, 9.46, -0.30, 1.23},
    {56.6, 9.36, 1.43, 1.05},
    {59.9, 7.37, 1.43, 1.16},
}};

constexpr auto extended_route = [] {
  constexpr std::size_t annex_start = 9;
  constexpr std::size_t loop_first = 2, loop_last = 10;
  constexpr auto loop_count = loop_last - loop_first + 1;
  constexpr double loop_start = annex_leg[loop_last].elapsed + 2.0;
  constexpr double repeat_time = loop_start - annex_leg[loop_first].elapsed;
  constexpr double extra_time = 37.3 + repeat_time;
  std::array<Waypoint, flight_route.size() + annex_leg.size() + loop_count> route{};
  for (std::size_t i = 0; i < annex_start; ++i) route[i] = flight_route[i];
  for (std::size_t i = 0; i <= loop_last; ++i) route[annex_start + i] = annex_leg[i];
  for (std::size_t i = loop_first; i <= loop_last; ++i) {
    auto point = annex_leg[i];
    point.elapsed += repeat_time;
    route[annex_start + loop_last + 1 + i - loop_first] = point;
  }
  auto exit = annex_leg.back();
  exit.elapsed += repeat_time;
  route[annex_start + annex_leg.size() + loop_count - 1] = exit;
  for (std::size_t i = annex_start; i < flight_route.size(); ++i) {
    route[i + annex_leg.size() + loop_count] = flight_route[i];
    route[i + annex_leg.size() + loop_count].elapsed += extra_time;
  }
  return route;
}();

double smoothstep(double fraction) {
  const double t = std::clamp(fraction, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

bool clear_of_gate(const Waypoint& point) {
  // Reserve room on both sides for the returning craft to turn around the
  // grounded target. The partition openings and the freestanding gates are offset.
  constexpr std::array<std::array<double, 2>, 8> openings{{
      {0.0, -0.05}, {0.98, -0.12}, {3.95, -3.18}, {-3.42, 2.00},
      {5.20, 3.65}, {8.0, 1.43}, {8.72, 1.43}, {12.15, 2.28},
  }};
  return std::none_of(openings.begin(), openings.end(), [&](const auto& opening) {
    return std::abs(point.x - opening[0]) < 1.65 && std::abs(point.y - opening[1]) < 1.45;
  });
}

template <std::size_t N>
Waypoint route_position(const std::array<Waypoint, N>& route, double elapsed, bool blend = false) {
  const auto next = std::upper_bound(
      route.begin(), route.end(), elapsed,
      [](double time, const Waypoint &point) { return time < point.elapsed; });
  if (next == route.end()) {
    return route.back();
  }
  const auto start = std::prev(next);
  const double duration = next->elapsed - start->elapsed;
  const double t = (elapsed - start->elapsed) / duration;
  const double eased = smoothstep(t);
  // A closed loop reuses the end point as the start point.  Blend its end
  // tangent with the first segment so the reference does not stop (and the
  // target does not overshoot) at the loop closure.
  const bool closed = N > 3
      && std::abs(route.front().x - route.back().x) < 1e-9
      && std::abs(route.front().y - route.back().y) < 1e-9;
  const auto slope = [&](const Waypoint& a, const Waypoint& b, double Waypoint::*axis) {
    return (b.*axis - a.*axis) / (b.elapsed - a.elapsed);
  };
  const auto rate_at = [&](std::size_t i, double Waypoint::*axis) {
    const double before = i == 0
        ? (closed ? slope(route[N - 2], route[N - 1], axis) : 0.0)
        : slope(route[i - 1], route[i], axis);
    const double after = i + 1 == N
        ? (closed ? slope(route[0], route[1], axis) : 0.0)
        : slope(route[i], route[i + 1], axis);
    return before * after > 0.0 ? 2.0 * before * after / (before + after) : 0.0;
  };
  const auto interpolate = [&](double Waypoint::*axis) {
    const double base = (*start).*axis + eased * ((*next).*axis - (*start).*axis);
    if (!blend) return base;
    const double outgoing = rate_at(static_cast<std::size_t>(start - route.begin()), axis);
    const double incoming = rate_at(static_cast<std::size_t>(next - route.begin()), axis);
    return base + duration * t * (1 - t) * ((1 - t) * outgoing - t * incoming);
  };
  return {elapsed, interpolate(&Waypoint::x), interpolate(&Waypoint::y), interpolate(&Waypoint::z)};
}
}  // namespace

volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }

int main(int argc, char **argv) {
  const std::string_view route = argc >= 2 ? argv[1] : "simple";
  const std::string_view target_kind = argc >= 3 ? argv[2] : "box";
  const std::string_view height_profile = argc >= 4 ? argv[3] : "level";
  const std::string_view motion_mode = argc >= 5 ? argv[4] : "continuous";
  char* scale_end = nullptr;
  const double pace = argc >= 6 ? std::strtod(argv[5], &scale_end) : 1.0;
  if (argc > 6 || (route != "office" && route != "extended" && route != "simple") ||
      (target_kind != "box" && target_kind != "drone") ||
      (height_profile != "level" && height_profile != "variable") ||
      (motion_mode != "continuous" && motion_mode != "mission") ||
      (scale_end && *scale_end != '\0') || !std::isfinite(pace) || pace < 0.5 || pace > 2.5) {
    std::cerr << "Usage: move_office_target [office|extended|simple] [box|drone] [level|variable] [continuous|mission] [speed-scale 0.5–2.5]\n";
    return 2;
  }
  const bool vary_altitude = target_kind == "drone" && height_profile == "variable";
  if (route == "extended" && !vary_altitude) {
    std::cerr << "The extended route requires the variable-height drone.\n";
    return 2;
  }
  const bool mission = motion_mode == "mission";
  using Clock = ignition::msgs::Clock;
  std::atomic<bool> motion_enabled{!mission};
  std::atomic<bool> landing_requested{false};
  std::atomic<double> sim_time{-1.0};
  ignition::transport::Node node;
  const std::function<void(const ignition::msgs::Boolean&)> control = [&](const ignition::msgs::Boolean& command) {
    if (command.data()) motion_enabled.store(true);
    else landing_requested.store(true);
  };
  if (mission && !node.Subscribe("/office_demo/target_motion", control)) return 1;
  auto truth = node.Advertise<ignition::msgs::Pose>("/office_demo/target_truth");
  auto landing_started = node.Advertise<ignition::msgs::Boolean>("/office_demo/target_landing_started");
  auto velocity_command = node.Advertise<ignition::msgs::Twist>("/office_moving_target/cmd_vel");
  struct TargetPose {
    double x = 0, y = 0, z = 0, yaw = 0;
    bool valid = false;
  };
  std::mutex pose_mutex;
  TargetPose actual;
  const std::function<void(const ignition::msgs::Pose_V &)> on_poses =
      [&](const ignition::msgs::Pose_V &msg) {
        std::lock_guard<std::mutex> lock(pose_mutex);
        for (int i = 0; i < msg.pose_size(); ++i) {
          const auto &p = msg.pose(i);
          if (p.name() != "office_moving_target") continue;
          const auto &pos = p.position();
          const auto &q = p.orientation();
          actual.x = pos.x();
          actual.y = pos.y();
          actual.z = pos.z();
          actual.yaw = std::atan2(2 * (q.w() * q.z() + q.x() * q.y()),
                                  1 - 2 * (q.y() * q.y() + q.z() * q.z()));
          actual.valid = true;
          break;
        }
      };
  if (!node.Subscribe("/world/indoor_office/dynamic_pose/info", on_poses)) return 1;
  const std::function<void(const Clock&)> read_clock = [&](const Clock &clock) {
    sim_time.store(clock.sim().sec() + 1e-9 * clock.sim().nsec());
  };
  if (!node.Subscribe("/clock", read_clock)) return 1;
  std::signal(SIGTERM, stop);
  std::signal(SIGINT, stop);
  double start = -1.0, previous = -1.0, motion_started = -1.0;
  double landing_clock = -1.0, approach_time = 0.0;
  constexpr double braking_time = 0.65;
  // The underside of the skids is 0.145 m below the target's origin.
  constexpr double touchdown_height = 0.146;
  const auto target_at = [&](double elapsed) {
    const double phase = elapsed * 0.76;
    if (route == "extended") {
      const double time = std::fmod(elapsed * flight_time_scale * pace, extended_route.back().elapsed);
      return route_position(extended_route, time, true);
    }
    const double flight_time = std::fmod(elapsed * flight_time_scale * pace, flight_route.back().elapsed);
    auto target = route == "office"
        ? (vary_altitude ? route_position(flight_route, flight_time, true) : route_position(office_route, elapsed))
        : Waypoint{elapsed, -2.60 + 0.25 * std::sin(phase), -3.16 + 0.48 * std::sin(phase * 0.66)};
    if (target_kind == "drone" && !vary_altitude) {
      target.z = 0.96 + 0.07 * std::sin(elapsed * 0.9);
    } else if (vary_altitude && route == "simple") {
      target.z = 0.96 + 0.16 * std::sin(elapsed * 0.55);
    }
    return target;
  };
  while (running) {
    const double now = sim_time.load();
    if (now >= 0.0 && now < previous) {
      start = now;
      previous = motion_started = -1.0;
      motion_enabled.store(!mission);
      landing_clock = -1.0;
      landing_requested.store(false);
    }
    if (now >= 0.0 && now - previous >= 0.065) {
      if (start < 0.0) start = now;
      previous = now;
      // Let the tracker take off and close in before the loop starts; without
      // this the target is 4-5 m ahead on the first corner and the tracker
      // cuts inside the pillar loop, losing line of sight.
      const double startup_delay = vary_altitude && route != "simple" ? 9.0 : 0.0;
      if (motion_started < 0.0 && motion_enabled.load() && now - start >= startup_delay) {
        motion_started = now;
      }
      // In mission mode the target waits for the tracker's first visual lock.
      const double elapsed = motion_started < 0.0 ? 0.0 : now - motion_started;
      auto target = target_at(elapsed);
      if (landing_requested.load()) {
        if (landing_clock < 0.0 && clear_of_gate(target) && clear_of_gate(target_at(elapsed + braking_time / 2))) {
          landing_clock = now;
          approach_time = elapsed;
        }
        if (landing_clock >= 0.0) {
          const double elapsed_landing = now - landing_clock;
          const double brake = std::min(1.0, elapsed_landing / braking_time);
          target = target_at(approach_time + braking_time * (brake - brake * brake / 2));
          target.z += (touchdown_height - target.z) * smoothstep((elapsed_landing - braking_time) / 3.0);
        }
      }
      double ax = 0, ay = 0, az = 0, ayaw = 0;
      bool have_pose = false;
      {
        std::lock_guard<std::mutex> lock(pose_mutex);
        have_pose = actual.valid;
        ax = actual.x;
        ay = actual.y;
        az = actual.z;
        ayaw = actual.yaw;
      }
      const double dt = 0.02;
      const double e0 = std::max(0.0, elapsed - dt);
      const auto before = target_at(e0);
      const auto after = target_at(std::max(0.0, elapsed) + dt);
      const double span = std::max(1e-3, (std::max(0.0, elapsed) + dt) - e0);
      const double ffx = (after.x - before.x) / span;
      const double ffy = (after.y - before.y) / span;
      const double ffz = (after.z - before.z) / span;
      ignition::msgs::Twist cmd;
      if (have_pose) {
        // The target is a 1.5 m/s^2 multicopter: a moderate position gain
        // keeps it close to the loop at the ~1.1 m radius turns without
        // overshooting the speed changes of the turn schedule.
        double vx = ffx + 2.0 * (target.x - ax);
        double vy = ffy + 2.0 * (target.y - ay);
        const double horizontal = std::hypot(vx, vy);
        if (horizontal > 2.6) {
          vx *= 2.6 / horizontal;
          vy *= 2.6 / horizontal;
        }
        double vz = std::clamp(ffz + 1.5 * (target.z - az), -1.3, 1.3);
        double yaw_goal = ayaw;
        if (std::hypot(ffx, ffy) > 0.10) yaw_goal = std::atan2(ffy, ffx);
        const double wz = std::clamp(2.2 * std::atan2(std::sin(yaw_goal - ayaw), std::cos(yaw_goal - ayaw)), -3.0, 3.0);
        const double c = std::cos(ayaw), s = std::sin(ayaw);
        cmd.mutable_linear()->set_x(c * vx + s * vy);
        cmd.mutable_linear()->set_y(-s * vx + c * vy);
        cmd.mutable_linear()->set_z(vz);
        cmd.mutable_angular()->set_z(wz);
      }
      velocity_command.Publish(cmd);
      if (have_pose) {
        ignition::msgs::Pose pose;
        pose.set_name("office_moving_target");
        pose.mutable_position()->set_x(ax);
        pose.mutable_position()->set_y(ay);
        pose.mutable_position()->set_z(az);
        pose.mutable_orientation()->set_w(std::cos(ayaw * 0.5));
        pose.mutable_orientation()->set_z(std::sin(ayaw * 0.5));
        auto *stamp = pose.mutable_header()->mutable_stamp();
        stamp->set_sec(static_cast<int64_t>(now));
        stamp->set_nsec(static_cast<int32_t>((now - std::floor(now)) * 1e9));
        auto *frame = pose.mutable_header()->add_data();
        frame->set_key("frame_id");
        frame->add_value("world");
        truth.Publish(pose);
      }
      if (mission && landing_clock >= 0.0) {
        ignition::msgs::Boolean notice;
        notice.set_data(true);
        landing_started.Publish(notice);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}
