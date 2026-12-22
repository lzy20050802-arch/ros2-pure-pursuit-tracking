// Gazebo Harmonic: 10 physics iterations per control cycle, 30 Hz feedback.
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/twist.pb.h>

#include <chrono>
#include <condition_variable>
#include <fstream>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/transport/Node.hh>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>

#include "drive_lab/pursuit.hpp"

using namespace drive;
using namespace std::chrono_literals;
namespace sim = gz::sim;

struct Link {
  gz::transport::Node node;
  gz::transport::Node::Publisher odom =
      node.Advertise<gz::msgs::Odometry>("/odom");
  gz::transport::Node::Publisher truth =
      node.Advertise<gz::msgs::Odometry>("/ground_truth");
  std::mutex mutex;
  std::condition_variable received;
  Command response;
  bool ready = false;
  Pose previous;

  Link() { node.Subscribe("/cmd_vel", &Link::onCommand, this); }
  void onCommand(const gz::msgs::Twist& msg) {
    std::lock_guard<std::mutex> lock(mutex);
    response = {msg.linear().x(), msg.angular().z()};
    ready = true;
    received.notify_one();
  }
  static gz::msgs::Odometry message(Pose pose, double time, Command measured) {
    gz::msgs::Odometry out;
    auto stamp = out.mutable_header()->mutable_stamp();
    long long ns = std::llround(time * 1e9);
    stamp->set_sec(ns / 1000000000);
    stamp->set_nsec(ns % 1000000000);
    for (auto key : {"frame_id", "child_frame_id"}) {
      auto kv = out.mutable_header()->add_data();
      kv->set_key(key);
      kv->add_value(std::string(key) == "frame_id" ? "odom" : "base_link");
    }
    auto p = out.mutable_pose();
    p->mutable_position()->set_x(pose.p.x);
    p->mutable_position()->set_y(pose.p.y);
    p->mutable_orientation()->set_w(std::cos(pose.yaw / 2));
    p->mutable_orientation()->set_z(std::sin(pose.yaw / 2));
    out.mutable_twist()->mutable_linear()->set_x(measured.v);
    out.mutable_twist()->mutable_angular()->set_z(measured.w);
    return out;
  }
  bool exchange(Pose encoder, Pose world, double time, Command measured,
                bool first, Command& out) {
    // The first feedback sample may be re-sent while DDS discovery completes.
    // The ROS node caches its command for duplicate stamps.
    Command ground{};
    if (!first) {
      const auto d = rotate(world.p - previous.p, -previous.yaw);
      ground.v = d.x / dt;
      ground.w = std::remainder(world.yaw - previous.yaw, 2 * pi) / dt;
    }
    previous = world;
    std::unique_lock<std::mutex> lock(mutex);
    ready = false;
    int tries = first ? 40 : 1;
    for (int i = 0; i < tries; ++i) {
      truth.Publish(message(world, time, ground));
      odom.Publish(message(encoder, time, measured));
      if (received.wait_for(lock, first ? 500ms : 3000ms,
                            [&] { return ready; })) {
        out = response;
        return std::isfinite(out.v) && std::isfinite(out.w) &&
               std::abs(out.v) <= 1.001 && std::abs(out.w) <= 2.001;
      }
    }
    return false;
  }
};

int main(int argc, char** argv) try {
  if (argc < 3)
    throw std::invalid_argument("gz_trial WORLD.sdf OUTPUT.csv [--shape ...]");
  Settings cfg;
  bool use_ros = false, paced = false;
  for (int i = 3; i < argc; ++i) {
    const std::string key = argv[i];
    if (key == "--ros") {
      use_ros = true;
      continue;
    }
    if (key == "--paced") {
      paced = true;
      continue;
    }
    if (key == "--calibration") {
      cfg.calibration = true;
      continue;
    }
    if (++i >= argc) throw std::invalid_argument("missing argument for " + key);
    std::string val = argv[i];
    if (key == "--shape")
      cfg.shape = val;
    else if (key == "--method")
      cfg.method = val;
    else if (key == "--profile")
      cfg.profile = val;
    else if (key == "--speed")
      cfg.speed = std::stod(val);
    else if (key == "--offset")
      cfg.offset = std::stod(val);
    else if (key == "--lookahead")
      cfg.lookahead = std::stod(val);
    else
      throw std::invalid_argument("unknown option " + key);
  }
  Controller ctl(cfg);
  auto link = use_ros ? std::make_unique<Link>() : nullptr;
  std::ofstream out(argv[2]);
  if (!out) throw std::runtime_error("cannot open trace file");
  out << "t,x,y,yaw,ox,oy,oyaw,v,w,lookahead,gx,gy,s,cte,odom_cte,drift,goal_"
         "error,arrived\n"
      << std::setprecision(12);
  sim::TestFixture fixture(argv[1]);
  sim::Model model;
  sim::Joint left, right;
  Pose encoder;
  Command command;
  double last_l = 0, last_r = 0;
  int tick = 0, steps = 0, stopped = 0;
  bool failed = false;
  double worst_cmd_delta = 0;
  auto wall = std::chrono::steady_clock::now();
  fixture
      .OnConfigure([&](auto entity, auto, const auto& ecm, auto&) {
        model = sim::Model(sim::World(entity).ModelByName(ecm, "rover"));
        left = sim::Joint(model.JointByName(ecm, "left"));
        right = sim::Joint(model.JointByName(ecm, "right"));
      })
      .OnPreUpdate([&](const auto&, auto& ecm) {
        if (!steps) {
          left.EnablePositionCheck(ecm);
          right.EnablePositionCheck(ecm);
        }
        left.SetVelocity(ecm, {(command.v - command.w * track * .5) / radius});
        right.SetVelocity(ecm, {(command.v + command.w * track * .5) / radius});
      })
      .OnPostUpdate([&](const auto& info, const auto& ecm) {
        if (info.paused || failed || stopped >= 13) return;
        ++steps;
        if (steps < 100 || (steps - 100) % 10 != 0) return;
        auto l = left.Position(ecm), r = right.Position(ecm);
        if (!l || !r || l->empty() || r->empty()) {
          failed = true;
          return;
        }
        double dl = tick ? (l->front() - last_l) * radius : 0;
        double dr = tick ? (r->front() - last_r) * radius : 0;
        last_l = l->front();
        last_r = r->front();
        encoder = integrate(encoder, dl, dr);
        auto pose = sim::worldPose(model.Entity(), ecm);
        Pose truth{{pose.Pos().X(), pose.Pos().Y()}, pose.Rot().Yaw()};
        auto state = ctl.update(encoder);
        if (link) {
          Command measured{(dl + dr) / 2 / dt, (dr - dl) / track / dt};
          // Only the bridged ROS command reaches the wheels in this mode.
          if (!link->exchange(
                  encoder, truth,
                  std::chrono::duration<double>(info.simTime).count(), measured,
                  tick == 0, command)) {
            failed = true;
            command = {};
            return;
          }
          worst_cmd_delta =
              std::max({worst_cmd_delta, std::abs(command.v - state.cmd.v),
                        std::abs(command.w - state.cmd.w)});
        } else
          command = state.cmd;
        if (!tick) wall = std::chrono::steady_clock::now();
        if (paced)
          std::this_thread::sleep_until(
              wall + std::chrono::duration<double>(tick * dt));
        const auto score = project(ctl.path, truth.p);
        out << tick * dt << ',' << truth.p.x << ',' << truth.p.y << ','
            << truth.yaw << ',' << encoder.p.x << ',' << encoder.p.y << ','
            << encoder.yaw << ',' << command.v << ',' << command.w << ','
            << state.lookahead << ',' << state.goal.x << ',' << state.goal.y
            << ',' << state.progress << ',' << score.error << ','
            << project(ctl.path, encoder.p).error << ','
            << norm(encoder.p - truth.p) << ','
            << norm(ctl.path.back().p - truth.p) << ',' << state.arrived
            << '\n';
        if (state.arrived) ++stopped;
        ++tick;
      })
      .Finalize();
  if (model.Entity() == sim::kNullEntity)
    throw std::runtime_error("missing rover model");
  const int max_ticks = int(30 * (ctl.path.back().s / cfg.speed * 3 + 8));
  while (!failed && stopped < 13 && tick < max_ticks) {
    int prev = steps;
    if (!fixture.Server()->Run(true, 300, false) || prev == steps) {
      failed = true;
      break;
    }
  }
  out.close();
  if (!out || failed || worst_cmd_delta > 1e-6) {
    std::cerr << "Trial failed. Check wheel sensors, bridge and ROS settings. "
                 "max_cmd_delta="
              << worst_cmd_delta << "\n";
    return 2;
  }
  std::cout << "samples=" << tick << " arrived=" << (stopped >= 13)
            << " max_cmd_delta=" << worst_cmd_delta << std::endl;
  return stopped >= 13 ? 0 : 3;
} catch (const std::exception& e) {
  std::cerr << e.what() << std::endl;
  return 2;
}
