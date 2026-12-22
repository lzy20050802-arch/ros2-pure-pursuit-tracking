#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace drive {
constexpr double pi = 3.141592653589793;
constexpr double radius = 0.08, track = 0.32, dt = 1.0 / 30.0;

struct Point {
  double x = 0, y = 0;
};
struct Pose {
  Point p;
  double yaw = 0;
};
struct Command {
  double v = 0, w = 0;
};
struct PathPoint {
  Point p;
  double s = 0, curvature = 0;
};
struct Projection {
  double s, error;
  size_t index;
};
using Path = std::vector<PathPoint>;

inline Point operator+(Point a, Point b) { return {a.x + b.x, a.y + b.y}; }
inline Point operator-(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
inline Point operator*(Point a, double k) { return {a.x * k, a.y * k}; }
inline double dot(Point a, Point b) { return a.x * b.x + a.y * b.y; }
inline double norm(Point p) { return std::hypot(p.x, p.y); }
inline Point rotate(Point p, double yaw) {
  double c = std::cos(yaw), s = std::sin(yaw);
  return {c * p.x - s * p.y, s * p.x + c * p.y};
}

struct Settings {
  std::string shape = "sine", method = "combined", profile = "constant";
  double speed = .5, offset = .1, lookahead = .2;
  bool calibration = false;
  void validate() const {
    if (shape != "line" && shape != "arc" && shape != "sine")
      throw std::invalid_argument("shape: line, arc or sine");
    if (method != "fixed" && method != "speed" && method != "combined")
      throw std::invalid_argument("method: fixed, speed or combined");
    if (profile != "constant" && profile != "variable")
      throw std::invalid_argument("profile: constant or variable");
    if (!(speed >= .1 && speed <= 1 && std::abs(offset) <= .5 &&
          lookahead >= .1 && lookahead <= 2))
      throw std::invalid_argument("invalid speed, offset or lookahead");
  }
};

inline Path reference(const Settings& c) {
  c.validate();
  const double length = c.calibration ? 7.2 : 8.0;
  const double R = c.calibration ? 1.7 : 2.0;
  const double A = c.calibration ? .68 : .8;
  const double k = 2 * pi / length;
  const int n = 800;
  Path path;
  for (int i = 0; i <= n; ++i) {
    double t = double(i) / n, x = length * t;
    Point p{x, 0};
    double curvature = 0;
    if (c.shape == "arc") {
      p = {R * std::sin(pi * t), R * (1 - std::cos(pi * t))};
      curvature = 1 / R;
    } else if (c.shape == "sine") {
      // Align the initial tangent with +x. Offset is a normal displacement.
      p = rotate({x, A * std::sin(k * x)}, -std::atan(A * k));
      double slope = A * k * std::cos(k * x);
      curvature =
          -A * k * k * std::sin(k * x) / std::pow(1 + slope * slope, 1.5);
    }
    p.y -= c.offset;
    double s = i ? path.back().s + norm(p - path.back().p) : 0.;
    path.push_back({p, s, curvature});
  }
  return path;
}

inline Projection project(const Path& path, Point p) {
  Projection best{0, 1e9, 0};
  double min_sq = 1e30;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    auto d = path[i + 1].p - path[i].p;
    double u = std::clamp(dot(p - path[i].p, d) / dot(d, d), 0., 1.);
    auto e = p - (path[i].p + d * u);
    double sq = dot(e, e);
    if (sq < min_sq) {
      min_sq = sq;
      best = {path[i].s + u * (path[i + 1].s - path[i].s), 0, i};
    }
  }
  best.error = std::sqrt(min_sq);
  return best;
}

inline Point target(const Path& path, Point p, size_t index, double L) {
  // First forward segment crossing the lookahead circle, including
  // interpolation.
  for (size_t i = index; i + 1 < path.size(); ++i) {
    auto a = path[i].p - p, b = path[i + 1].p - p;
    if (dot(b, b) < L * L) continue;
    auto d = b - a;
    double ad = dot(a, d), dd = dot(d, d);
    double disc = ad * ad - dd * (dot(a, a) - L * L);
    if (disc >= 0) {
      double u = (-ad + std::sqrt(disc)) / dd;
      if (u >= 0 && u <= 1) return path[i].p + d * u;
    }
    // Already outside the circle: recover toward the next point.
    return path[i + 1].p;
  }
  return path.back().p;
}

struct Output {
  Command cmd;
  Point goal;
  double progress, lookahead;
  bool arrived;
};

class Controller {
  Settings cfg;
  double speed = 0;
  bool done = false;

 public:
  const Path path;
  explicit Controller(const Settings& c) : cfg(c), path(reference(c)) {}
  Output update(Pose robot) {
    const auto near = project(path, robot.p);
    const double remain = path.back().s - near.s;
    const double dist = norm(path.back().p - robot.p);
    if (remain < .07 && dist <= .04) done = true;
    if (done) return {{}, path.back().p, near.s, 0, true};
    double cruise = cfg.speed;
    if (cfg.profile == "variable")
      cruise *= .65 + .35 * std::sin(4 * pi * near.s / path.back().s);
    double limit = std::min(cruise, std::sqrt(1.2 * std::max(0., dist - .02)));
    speed = std::clamp(limit, std::max(0., speed - .8 * dt), speed + .6 * dt);
    double L = cfg.lookahead;
    if (cfg.method != "fixed") {
      L = .16 + .55 * speed;
      if (cfg.method == "combined")
        L /= 1 + 1.5 * std::abs(path[near.index].curvature);
      L = std::clamp(L, .16, .9);
    }
    const auto goal = target(path, robot.p, near.index, L);
    const auto local = rotate(goal - robot.p, -robot.yaw);
    const double curvature = 2 * local.y / std::max(1e-10, dot(local, local));
    // Recover large offsets without saturating angular velocity.
    double v = std::min(speed, 2.0 / std::max(1e-9, std::abs(curvature)));
    double w = v * curvature;
    if (local.x < 0) {
      v = 0;
      w = std::copysign(1., local.y);
    }
    return {{v, std::clamp(w, -2., 2.)}, goal, near.s, L, false};
  }
};

inline Pose integrate(Pose pose, double dl, double dr) {
  const double angle = (dr - dl) / track;
  const double scale =
      std::abs(angle) < 1e-9 ? 1 : std::sin(angle / 2) / (angle / 2);
  pose.p = pose.p + rotate({.5 * (dl + dr) * scale, 0}, pose.yaw + angle / 2);
  pose.yaw += angle;
  return pose;
}
}  // namespace drive
