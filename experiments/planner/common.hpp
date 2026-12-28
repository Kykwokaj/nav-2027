// Shared by all arms: the map as the planner sees it, and small path helpers.
#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <vector>

#include "nav_planner/navigator.hpp"

using Vec = Eigen::Vector2d;
using Path = std::vector<Vec>;

struct Limits {
  double radius = 0.35, vmax = 1.5, acc = 5.0, brake = 2.0, latency = 0.2, slow = 1.0;
};
/// What a planner may believe about the chassis: a dead time, then a first-order lag.
struct Model {
  double dead = 0.05, tau = 0.08, gain = 1.0;
  double lead() const { return dead + tau; }
};

/// The clearance field that Navigator plans on, with bilinear interpolation for gradients.
struct Field {
  const nav_planner::Navigator* nav;
  double at(const Vec& p) const {
    const auto c = nav->info().cellAt(p);
    return nav->info().contains(c) ? nav->clearance(nav->info().index(c)) : 0.0;
  }
  double smooth(const Vec& p, Vec& g) const {
    const auto& i = nav->info();
    const Vec q = (p - i.origin) / i.resolution - Vec(0.5, 0.5);
    if (!(q.cwiseAbs().maxCoeff() < 1e6)) { g.setZero(); return 0; }  // a wild step of an optimiser
    const int x = std::floor(q.x()), y = std::floor(q.y());
    const auto v = [&](int a, int b) { return i.contains({a, b}) ? double(std::min(nav->clearance(i.index({a, b})), 3.f)) : 0.0; };
    const double fx = q.x() - x, fy = q.y() - y, a = v(x, y), b = v(x + 1, y), c = v(x, y + 1), d = v(x + 1, y + 1);
    g = Vec((b - a) * (1 - fy) + (d - c) * fy, (c - a) * (1 - fx) + (d - b) * fx) / i.resolution;
    return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy;
  }
  bool clear(const Path& p, double need) const {
    for (const auto& q : p) if (at(q) < need) return false;
    return true;
  }
};

inline Vec limited(const Vec& v, double n) { const double k = v.norm(); return k > n ? Vec(v * (n / k)) : v; }

/// Navigator::brake, the last check on every arm's command.
inline Vec guard(const Field& f, const Limits& L, const Vec& p, const Vec& v) {
  const double speed = v.norm();
  if (speed < 1e-6) return Vec::Zero();
  const double need = std::min(L.radius, std::max(f.at(p) - 0.025, 1e-3));
  const double want = speed * L.latency + speed * speed / (2 * L.brake);
  double free = want;
  for (double s = 0.025; s < want + 0.025; s += 0.025)
    if (f.at(p + v / speed * std::min(s, want)) < need) { free = s - 0.025; break; }
  if (free >= want) return v;
  return v / speed * (L.brake * (std::sqrt(L.latency * L.latency + 2 * free / L.brake) - L.latency));
}

inline Path resample(const Path& in, double step, double length) {
  Path out{in.front()};
  double left = step, total = 0;
  for (size_t i = 1; i < in.size() && total < length; ++i) {
    Vec a = in[i - 1];
    double d = (in[i] - a).norm();
    while (d >= left && total < length) {
      a += (in[i] - a) / d * left; d = (in[i] - a).norm(); out.push_back(a); total += left; left = step;
    }
    left -= d;
  }
  if (total < length && (out.back() - in.back()).norm() > 1e-6) out.push_back(in.back());
  if (out.size() < 2) out.push_back(in.back());
  return out;
}

struct Arc {
  Path p; std::vector<double> s;
  explicit Arc(Path q) : p(std::move(q)), s(p.size(), 0) { for (size_t i = 1; i < p.size(); ++i) s[i] = s[i - 1] + (p[i] - p[i - 1]).norm(); }
  double length() const { return s.back(); }
  size_t seg(double q) const { return std::clamp<size_t>(std::upper_bound(s.begin(), s.end(), q) - s.begin(), 1, s.size() - 1) - 1; }
  Vec at(double q) const { const size_t i = seg(q); const double d = s[i + 1] - s[i]; return d < 1e-9 ? p[i] : Vec(p[i] + (p[i + 1] - p[i]) * std::clamp((q - s[i]) / d, 0., 1.)); }
  Vec dir(double q) const { const size_t i = seg(q); return (p[i + 1] - p[i]).normalized(); }
  double project(const Vec& x, double most = 1.0) const {
    double best = 1e9, r = 0;
    for (size_t i = 0; i + 1 < p.size() && s[i] <= most; ++i) {
      const Vec d = p[i + 1] - p[i]; const double n = d.squaredNorm(), t = n < 1e-12 ? 0 : std::clamp((x - p[i]).dot(d) / n, 0., 1.);
      const double e = (x - p[i] - t * d).norm();
      if (e < best - 1e-9) { best = e; r = s[i] + t * std::sqrt(n); }
    }
    return r;
  }
};

/// Where the robot will be when a command sent now takes effect: replay the commands still on their way.
struct Predictor {
  std::deque<std::pair<double, Vec>> sent;  // time, velocity
  void add(double t, const Vec& u) { sent.emplace_back(t, u); while (sent.size() > 40) sent.pop_front(); }
  void run(const Model& m, double now, Vec& p, Vec& v) const {
    constexpr double h = 0.01;
    for (double t = now; t < now + m.dead - 1e-9; t += h) {
      Vec u = Vec::Zero();
      for (const auto& c : sent) if (c.first + m.dead <= t + 1e-9) u = c.second;
      v += (m.gain * u - v) * (1 - std::exp(-h / m.tau)); p += v * h;
    }
  }
};

struct Input { const Field& field; const Limits& lim; const Path& path; Vec p, v; double t; bool ends; };
struct Arm {
  int fallbacks = 0;
  virtual ~Arm() = default;
  virtual Vec command(const Input& in) = 0;  // map frame
  virtual void reset() {}
  virtual void sent(double, const Vec&) {}
};
/// Speed from which the robot still stops at the goal, as gently as the braking setting allows.
inline double goalSpeed(const Limits& L, double left) { return std::min(L.vmax, 0.15 + std::sqrt(2 * 0.75 * L.brake * std::max(left, 0.))); }
