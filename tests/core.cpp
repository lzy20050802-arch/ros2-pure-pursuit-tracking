#include <iostream>

#include "drive_lab/pursuit.hpp"
using namespace drive;
void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
int main() {
  auto straight = integrate({}, .8, .8);
  check(std::abs(straight.p.x - .8) < 1e-10, "straight motion");
  auto turn = integrate({}, -track * pi / 4, track * pi / 4);
  check(std::abs(turn.yaw - pi / 2) < 1e-10 && norm(turn.p) < 1e-10,
        "in-place rotation");
  auto arc = integrate({}, (2 - track / 2) * pi / 2, (2 + track / 2) * pi / 2);
  check(norm(arc.p - Point{2, 2}) < 1e-10, "exact arc odometry");
  Settings cfg;
  cfg.shape = "line";
  cfg.offset = 0;
  cfg.method = "fixed";
  cfg.lookahead = .4;
  Controller ctl(cfg);
  check(std::abs(project(ctl.path, {1.234, .3}).error - .3) < 1e-10,
        "segment projection");
  auto out = ctl.update({{1.234, 0}, 0});
  check(std::abs(out.goal.x - 1.634) < 1e-9 && std::abs(out.cmd.w) < 1e-10,
        "interpolated target");
  check(ctl.update({{2, .1}, 0}).cmd.w < 0, "steering sign");
  check(ctl.update({{8, 0}, 0}).arrived, "goal");
  check(ctl.update({}).cmd.v == 0, "stop latch");
  int count = 0;
  for (auto shape : {"line", "arc", "sine"})
    for (auto method : {"fixed", "speed", "combined"})
      for (double speed : {.3, .5, .8})
        for (double offset : {0., .1, .2}) {
          cfg.shape = shape;
          cfg.method = method;
          cfg.speed = speed;
          cfg.offset = offset;
          Controller node(cfg);
          Pose p;
          bool stopped = false;
          for (int j = 0; j < 2000; ++j) {
            auto cmd = node.update(p);
            check(cmd.cmd.v >= 0 && cmd.cmd.v <= 1 && std::abs(cmd.cmd.w) <= 2,
                  "velocity limits");
            if (cmd.arrived) {
              stopped = true;
              break;
            }
            p = integrate(p, (cmd.cmd.v - .5 * track * cmd.cmd.w) * dt,
                          (cmd.cmd.v + .5 * track * cmd.cmd.w) * dt);
          }
          check(stopped, "kinematic rollout");
          ++count;
        }
  std::cout << "Geometry checks and " << count
            << " closed-loop kinematic runs passed.\n";
}
