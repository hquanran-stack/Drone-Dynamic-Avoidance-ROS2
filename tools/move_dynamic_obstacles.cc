// Closed-loop VelocityControl driver for the 5 dynamic obstacles in indoor_office_dynamic.sdf.
// Moves heavy non-static physics models via /<name>/cmd_vel so Gazebo Fortress integrates
// real 1 kHz DART collisions (no set_pose teleport tunneling or pass-through).
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <ignition/msgs/clock.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/msgs/pose_v.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/transport/Node.hh>

namespace {
struct Obstacle {
  const char* name;
  double x0, y0;
  double x1, y1;
  double z;
  double speed;
  double phase0;
  bool face_motion;
  double block_x, block_y;
};

constexpr std::array<Obstacle, 5> kObstacles{{
    {"dyn_box_west",    -4.80, -4.35, -4.80, -3.00, 0.480, 0.32, 0.63, false, -4.80, -3.50},
    {"dyn_ped_west",    -3.35, -4.25, -3.35, -2.05, 0.005, 0.38, 1.25, true,  -3.35, -3.50},
    {"dyn_box_doorway", -1.45, -1.60, -1.45,  1.50, 0.480, 0.30, 0.50, false, -1.45, -0.05},
    {"dyn_ped_east",     2.80, -1.35,  2.80,  1.85, 0.005, 0.42, 1.39, true,   2.80,  0.00},
    {"dyn_box_east",     6.45, -1.75,  6.45,  2.10, 0.480, 0.34, 0.56, false,  6.45,  0.40},
}};

struct CurPose {
  double x = 0, y = 0, z = 0;
  double roll = 0, pitch = 0, yaw = 0;
  bool valid = false;
};

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

double smoothstep(double u) {
  const double t = std::clamp(u, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

double smoothstep_deriv(double u) {
  const double t = std::clamp(u, 0.0, 1.0);
  return 6.0 * t * (1.0 - t);
}
}  // namespace

volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }

int main(int argc, char** argv) {
  const std::string_view mode = argc >= 2 ? argv[1] : "patrol";
  char* end = nullptr;
  const double speed_scale = argc >= 3 ? std::strtod(argv[2], &end) : 1.0;
  if (argc > 3 || (mode != "patrol" && mode != "block") ||
      (end && *end != '\0') || !std::isfinite(speed_scale) ||
      speed_scale < 0.0 || speed_scale > 3.0) {
    std::cerr << "Usage: move_dynamic_obstacles [patrol|block] [speed-scale 0.0-3.0]\n";
    return 2;
  }

  // One leg is 1, a complete round trip is 2. For controlled trials,
  // lock phase to simulation time zero regardless of driver startup latency.
  const char* phase_env = std::getenv("DYNAMIC_PHASE");
  const double phase = phase_env ? std::strtod(phase_env, &end) : 0.0;
  if (phase_env && (end == phase_env || *end != '\0' ||
                    !std::isfinite(phase) || phase < 0.0 || phase > 2.0)) {
    std::cerr << "DYNAMIC_PHASE must be in [0, 2] (one round trip)\n";
    return 2;
  }

  std::mutex pose_mtx;
  std::unordered_map<std::string, CurPose> cur_poses;
  std::atomic<double> sim_time{-1.0};

  ignition::transport::Node node;
  const std::function<void(const ignition::msgs::Clock&)> on_clock =
      [&](const ignition::msgs::Clock& clock) {
        sim_time.store(clock.sim().sec() + 1e-9 * clock.sim().nsec());
      };
  if (!node.Subscribe("/clock", on_clock)) return 1;

  const std::function<void(const ignition::msgs::Pose_V&)> on_poses =
      [&](const ignition::msgs::Pose_V& msg) {
        std::lock_guard<std::mutex> lock(pose_mtx);
        for (int i = 0; i < msg.pose_size(); ++i) {
          const auto& p = msg.pose(i);
          const auto& name = p.name();
          bool match = false;
          for (const auto& obs : kObstacles) {
            if (name == obs.name) { match = true; break; }
          }
          if (!match) continue;
          const auto& pos = p.position();
          const auto& q = p.orientation();
          CurPose cp;
          cp.x = pos.x();
          cp.y = pos.y();
          cp.z = pos.z();
          cp.roll = std::atan2(2 * (q.w() * q.x() + q.y() * q.z()),
                               1 - 2 * (q.x() * q.x() + q.y() * q.y()));
          const double sinp = std::clamp(2 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0);
          cp.pitch = std::asin(sinp);
          cp.yaw = std::atan2(2 * (q.w() * q.z() + q.x() * q.y()),
                              1 - 2 * (q.y() * q.y() + q.z() * q.z()));
          cp.valid = true;
          cur_poses[name] = cp;
        }
      };
  if (!node.Subscribe("/world/indoor_office/dynamic_pose/info", on_poses)) return 1;

  std::array<ignition::transport::Node::Publisher, kObstacles.size()> pubs;
  for (std::size_t i = 0; i < kObstacles.size(); ++i) {
    pubs[i] = node.Advertise<ignition::msgs::Twist>(
        std::string("/") + kObstacles[i].name + "/cmd_vel");
  }
  auto poses_out = node.Advertise<ignition::msgs::Pose_V>("/dynamic_obstacles/poses");

  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);

  double start = -1.0;
  double previous = -1.0;
  const bool block_mode = mode == "block";
  std::cout << "move_dynamic_obstacles (physics VelocityControl) started: mode=" << mode
            << ", speed_scale=" << speed_scale << ", count=" << kObstacles.size()
            << ", phase=" << phase << ", epoch=" << (phase_env ? "sim_zero" : "first_clock")
            << std::endl;

  while (running) {
    const double now = sim_time.load();
    if (now >= 0.0 && now < previous) {
      start = now;
      previous = -1.0;
    }
    if (now >= 0.0 && (previous < 0.0 || now - previous >= 0.04)) {
      if (start < 0.0) start = now;
      previous = now;
      const double elapsed = phase_env ? now : now - start;

      std::unordered_map<std::string, CurPose> snap;
      {
        std::lock_guard<std::mutex> lock(pose_mtx);
        snap = cur_poses;
      }

      ignition::msgs::Pose_V batch;
      auto* stamp = batch.mutable_header()->mutable_stamp();
      stamp->set_sec(static_cast<int64_t>(now));
      stamp->set_nsec(static_cast<int32_t>((now - std::floor(now)) * 1e9));
      auto* frame = batch.mutable_header()->add_data();
      frame->set_key("frame_id");
      frame->add_value("world");

      for (std::size_t i = 0; i < kObstacles.size(); ++i) {
        const auto& obs = kObstacles[i];
        double tx = obs.block_x, ty = obs.block_y, tz = obs.z;
        double fvx = 0.0, fvy = 0.0;
        double tyaw = obs.face_motion ? -1.5707963 : 0.0;

        if (!block_mode && speed_scale > 0.0) {
          const double dx = obs.x1 - obs.x0;
          const double dy = obs.y1 - obs.y0;
          const double dist = std::hypot(dx, dy);
          const double leg_time = dist / std::max(0.05, obs.speed * speed_scale);
          const double p = std::fmod(obs.phase0 + phase + elapsed / leg_time, 2.0);
          const bool forward = p < 1.0;
          const double u = forward ? p : (2.0 - p);
          const double s = smoothstep(u);
          const double dsdt = smoothstep_deriv(u) * (forward ? 1.0 : -1.0) / leg_time;
          tx = obs.x0 + s * dx;
          ty = obs.y0 + s * dy;
          fvx = dsdt * dx;
          fvy = dsdt * dy;
          if (obs.face_motion) {
            tyaw = std::atan2(forward ? dy : -dy, forward ? dx : -dx);
          }
        }

        double vx_w = fvx, vy_w = fvy, vz_w = 0.0;
        double wx = 0.0, wy = 0.0, wz = 0.0;
        double yaw = tyaw;

        const auto it = snap.find(obs.name);
        if (it != snap.end() && it->second.valid) {
          const auto& cp = it->second;
          yaw = cp.yaw;
          vx_w += 3.5 * (tx - cp.x);
          vy_w += 3.5 * (ty - cp.y);
          vz_w = 3.0 * (tz - cp.z);
          // Stabilize upright and align yaw
          wx = -4.0 * cp.roll;
          wy = -4.0 * cp.pitch;
          wz = std::clamp(3.0 * wrap(tyaw - cp.yaw), -2.5, 2.5);

          auto* out_p = batch.add_pose();
          out_p->set_name(obs.name);
          out_p->mutable_position()->set_x(cp.x);
          out_p->mutable_position()->set_y(cp.y);
          out_p->mutable_position()->set_z(cp.z);
          out_p->mutable_orientation()->set_w(std::cos(cp.yaw * 0.5));
          out_p->mutable_orientation()->set_z(std::sin(cp.yaw * 0.5));
        }

        // Clamp world linear velocity for smoothness
        vx_w = std::clamp(vx_w, -1.2, 1.2);
        vy_w = std::clamp(vy_w, -1.2, 1.2);
        vz_w = std::clamp(vz_w, -0.5, 0.5);

        // Rotate world linear velocity into the model's body frame (VelocityControl uses body frame)
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        ignition::msgs::Twist cmd;
        cmd.mutable_linear()->set_x(c * vx_w + s * vy_w);
        cmd.mutable_linear()->set_y(-s * vx_w + c * vy_w);
        cmd.mutable_linear()->set_z(vz_w);
        cmd.mutable_angular()->set_x(wx);
        cmd.mutable_angular()->set_y(wy);
        cmd.mutable_angular()->set_z(wz);
        pubs[i].Publish(cmd);
      }
      if (batch.pose_size() > 0) {
        poses_out.Publish(batch);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }

  // Send zero velocities on exit
  ignition::msgs::Twist zero;
  for (auto& pub : pubs) pub.Publish(zero);
  return 0;
}
