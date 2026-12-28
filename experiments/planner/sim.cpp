// Closed-loop comparison without ROS. The planner's own Navigator makes the path in every arm.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <sstream>

#include "arms.hpp"
#include "minco.hpp"
#ifdef WITH_NMPC
#include "nmpc_arm.hpp"
#endif
namespace nav_planner { void setLookahead(double); }
using nav_planner::GridInfo;
using Clock = std::chrono::steady_clock;
static double ms(Clock::time_point a) { return std::chrono::duration<double, std::milli>(Clock::now() - a).count(); }

struct Disc { Vec p, v; double r, trigger; bool on = false; };
struct Scene {
  GridInfo info; std::vector<int8_t> occ; Vec start; std::vector<Vec> goals, starts; std::vector<Disc> discs;
  std::vector<std::vector<int8_t>> frames; std::vector<double> stamps, begins;  // recorded forbidden cells
};
static Scene load(const std::string& path) {
  Scene s; std::ifstream f(path); std::string line, key;
  if (!f) throw std::runtime_error("no scene " + path);
  while (std::getline(f, line)) {
    std::istringstream l(line); if (!(l >> key)) continue; Vec a, b;
    if (key == "map") { std::string file; l >> s.info.width >> s.info.height >> s.info.resolution >> s.info.origin.x() >> s.info.origin.y() >> file; s.occ.resize(s.info.size()); std::ifstream(file, std::ios::binary).read((char*)s.occ.data(), s.occ.size()); }
    else if (key == "start") l >> s.start.x() >> s.start.y();
    else if (key == "goal") { l >> a.x() >> a.y(); s.goals.push_back(a); double t; if (l >> b.x() >> b.y() >> t) { s.starts.push_back(b); s.begins.push_back(t); } }
    else if (key == "disc") { Disc d; std::string trig; l >> d.p.x() >> d.p.y() >> d.r >> d.v.x() >> d.v.y() >> trig; d.trigger = trig == "inf" ? 1e9 : std::stod(trig); s.discs.push_back(d); }
    else if (key == "frames") { int n; std::string file; l >> n >> file; std::ifstream b(file, std::ios::binary); s.stamps.resize(n); b.read((char*)s.stamps.data(), 8 * n); s.frames.assign(n, std::vector<int8_t>(s.info.size())); for (auto& q : s.frames) b.read((char*)q.data(), q.size()); }
  }
  return s;
}
/// Navigator forbids cells closer than the radius. Rebuild a clearance that forbids exactly the recorded cells.
static nav_planner::DistanceField recorded(const GridInfo& i, const std::vector<int8_t>& bad, double radius) {
  std::vector<int8_t> inverse(bad.size()); for (size_t k = 0; k < bad.size(); ++k) inverse[k] = bad[k] ? 0 : 100;
  auto out = nav_planner::distanceField(i, bad); const auto in = nav_planner::distanceField(i, inverse);
  for (size_t k = 0; k < bad.size(); ++k) out.distance[k] = bad[k] ? std::max(0., radius - 0.001 - in.distance[k]) : radius + std::min(out.distance[k], 5.f);
  return out;
}
struct Plant {  // sim: robot.py's chassis. fitted: from the recording
  double dead, tau, gain, acc; Vec p, v = Vec::Zero(); std::deque<std::pair<double, Vec>> q;
  void step(double t, double dt) {
    Vec u = Vec::Zero(); for (const auto& c : q) if (c.first + dead <= t + 1e-9) u = c.second;
    while (q.size() > 60) q.pop_front();
    const Vec want = tau > 0 ? Vec((gain * u - v) / tau) : Vec((gain * u - v) / dt);
    v += limited(want, acc) * dt; p += v * dt;
  }
};
static double pct(std::vector<double> v, double q) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); return v[std::min(v.size() - 1, size_t(q * v.size()))]; }

int main(int argc, char** argv) {
  std::map<std::string, std::string> o{{"arm", "tuned"}, {"plant", "sim"}, {"model", "match"}, {"seed", "0"}, {"speed", "1.5"}, {"trace", ""}, {"predict", "0"}, {"timeout", "40"}};
  for (int i = 2; i < argc; ++i) { const std::string a = argv[i]; const auto e = a.find('='); o[a.substr(0, e)] = a.substr(e + 1); }
  const auto num = [&](const char* k, double d) { return o.count(k) ? std::stod(o[k]) : d; };
  Scene sc = load(argv[1]); const std::string arm = o["arm"]; const bool rec = !sc.frames.empty();
  Limits L; L.vmax = num("speed", 1.5); L.acc = num("acc", 5.0); const double kPeriod = 0.05, kSub = 0.005, horizon = num("predict", 0);
  nav_planner::Params P; P.robot_radius = L.radius; P.max_speed = L.vmax; P.max_acceleration = L.acc; P.velocity = {num("kp", 0.8), num("ki", 0.5), arm == "original" ? 0.2 : 0.0};
  nav_planner::setLookahead(num("look", 0.3));
  P.slow_down_distance = arm == "original" ? 2.0 : 1.0; P.arrival_tolerance = arm == "original" ? 0.25 : 0.10;
  const Model sim{0.05, 0.03, 1.0}, fitted{0.02, 0.25, 0.92}; const bool fit = o["plant"] == "fitted";
  Model believed = o["model"] == "match" ? (fit ? fitted : sim) : (fit ? sim : fitted);
  std::unique_ptr<Arm> ctl;
  if (arm == "profile" || arm == "profile-raw") { auto a = std::make_unique<Profile>(); a->m = believed; a->smoothing = arm == "profile"; a->alat = num("alat", a->alat); a->pull = num("pull", a->pull); a->margin = num("margin", a->margin); ctl = std::move(a); }
  if (arm == "mpc") { auto a = std::make_unique<Mpc>(believed); a->qp = num("qp", a->qp); a->qv = num("qv", a->qv); a->rdu = num("rdu", a->rdu); a->margin = num("margin", a->margin); a->build(); ctl = std::move(a); }
  if (arm == "minco") { auto a = std::make_unique<Minco>(); a->m = believed; a->wt = num("wt", a->wt); a->margin = num("margin", a->margin); a->amax = num("amax", a->amax); a->piece = num("piece", a->piece); ctl = std::move(a); }
#ifdef WITH_NMPC
  if (arm == "nmpc") ctl = std::make_unique<TeamNmpc>(believed, L);
#endif
  if (!ctl && arm != "tuned" && arm != "original") { std::cerr << "unknown arm\n"; return 2; }
  std::mt19937 rng(std::stoi(o["seed"])); std::normal_distribution<double> N01; std::uniform_real_distribution<double> U01;
  Plant plant{fit ? .02 : .05, fit ? .25 : 0., fit ? .92 : 1., 3.0, sc.start};
  const auto truth = nav_planner::distanceField(sc.info, sc.occ);
  std::vector<int> edge; for (int i = 0; i < sc.info.size(); ++i) if (sc.occ[i] < 65 && truth.distance[i] < 0.03) edge.push_back(i);
  std::vector<int> noisy; std::ofstream trace; if (!o["trace"].empty()) trace.open(o["trace"]);
  double t = 0;
  for (size_t g = 0; g < sc.goals.size(); ++g) {
    nav_planner::Navigator nav(P); nav.setMap(sc.info, sc.occ); nav.setGoal(sc.goals[g]); if (ctl) ctl->reset();
    if (rec) { plant.p = sc.starts[g]; plant.v.setZero(); plant.q.clear(); }
    for (auto& d : sc.discs) if (g == 0) d.on = d.trigger > 1e8;
    const double begin = t; double least = 9, len = 0, moving = 0; int stops = 0, contact = 0, hits = 0, halted = 0, k = 0; bool moved = false, done = false, touching = false; std::vector<double> du, solve, plan, speeds, jerk; Vec last = Vec::Zero(), lv = plant.v, la = Vec::Zero(); size_t shown = 1e9;
    double jump = 0; int jumps = 0; Vec ahead0 = Vec::Zero(); bool had = false; const int fb0 = ctl ? ctl->fallbacks : 0; (void)jump;
    while (t - begin < num("timeout", 40)) {
      // What the live map shows.
      nav_planner::DistanceField live;
      if (rec) {
        const double at = sc.begins[g] + (t - begin); size_t f = std::upper_bound(sc.stamps.begin(), sc.stamps.end(), at) - sc.stamps.begin(); f = f ? f - 1 : 0;
        if (f != shown) { nav.setLive(recorded(sc.info, sc.frames[f], L.radius), Eigen::Isometry2d::Identity()); shown = f; }
      } else {
        GridInfo w; w.width = w.height = 240; w.resolution = 0.05; w.origin = sc.info.origin + 0.05 * ((plant.p - sc.info.origin) / 0.05 - Vec(120, 120)).array().floor().matrix();
        std::vector<int8_t> occ(w.size(), 0);
        if (k % 5 == 0) { noisy.clear(); for (int e : edge) if (U01(rng) < num("stray", 0.01)) noisy.push_back(e); }
        for (int e : noisy) { const auto c = w.cellAt(sc.info.center(sc.info.cell(e))); if (w.contains(c)) occ[w.index(c)] = 100; }
        for (const auto& d : sc.discs) if (d.on) for (double ah = 0; ah <= horizon + 1e-9; ah += 0.1) {
          const Vec q = d.p + d.v * ah; const auto lo = w.cellAt(q - Vec(d.r, d.r)), hi = w.cellAt(q + Vec(d.r, d.r));
          for (int y = lo.y; y <= hi.y; ++y) for (int x = lo.x; x <= hi.x; ++x) if (w.contains({x, y}) && (w.center({x, y}) - q).norm() <= d.r) occ[w.index({x, y})] = 100;
          if (d.v.norm() < 1e-9) break; }
        live = nav_planner::distanceField(w, occ); nav.setLive(live, Eigen::Isometry2d::Identity());
      }
      const Vec sp = plant.p + num("noise", 0.005) * Vec(N01(rng), N01(rng)), sv = plant.v + 0.02 * Vec(N01(rng), N01(rng));
      const auto c0 = Clock::now(); const auto r = nav.step(sp, sv, t); plan.push_back(ms(c0)); Vec u = r.velocity;
      if (r.status == nav_planner::Status::kArrived) { done = true; break; }
      const bool drives = r.status == nav_planner::Status::kDriving; halted += !drives;
      const Field field{&nav};
      if (ctl) {
        if (drives) { const Input in{field, L, r.path, sp, sv, t, (r.path.back() - sp).norm() < 3.0 && Arc(r.path).length() < 3.0}; const auto c1 = Clock::now(); u = ctl->command(in); u = guard(field, L, sp, u); solve.push_back(ms(c1)); if (!u.allFinite()) { u.setZero(); ++ctl->fallbacks; } ctl->sent(t, u); }
        else { ctl->reset(); u.setZero(); }
      }
      if (drives && r.path.size() > 2) { const Vec a = Arc(resample(r.path, 0.05, 0.7)).at(0.6); if (had && (a - ahead0).norm() > 0.15) ++jumps; ahead0 = a; had = true; }
      du.push_back((u - last).norm()); last = u; plant.q.emplace_back(t, u); ++k;
      for (int s = 0; s < int(kPeriod / kSub + .5); ++s) {
        const Vec before = plant.p; plant.step(t, kSub); t += kSub; len += (plant.p - before).norm();
        double c = rec ? field.at(plant.p) : truth.distance[sc.info.index(sc.info.cellAt(plant.p))];
        for (auto& d : sc.discs) { if (!d.on && (d.p - plant.p).norm() < d.trigger) d.on = true; if (d.on) { if (d.trigger < 1e8 || d.v.norm() > 0) d.p += d.v * kSub; c = std::min(c, (d.p - plant.p).norm() - d.r); } }
        c -= L.radius; least = std::min(least, c); const bool touch = c <= 0; contact += touch; if (touch && !touching) { hits += plant.v.norm() > 0.1; } touching = touch;
      }
      const Vec a = (plant.v - lv) / kPeriod; jerk.push_back((a - la).norm() / kPeriod); la = a; lv = plant.v; const double sp1 = plant.v.norm(); speeds.push_back(sp1);
      if (sp1 > 0.2) moved = true; if (moved && sp1 < 0.05) { ++stops; moved = false; }
      if (trace) trace << g << ' ' << t << ' ' << plant.p.x() << ' ' << plant.p.y() << ' ' << plant.v.x() << ' ' << plant.v.y() << ' ' << u.x() << ' ' << u.y() << ' ' << (rec ? field.at(plant.p) : 0) << '\n';
    }
    double rms = 0; for (double j : jerk) rms += j * j; rms = std::sqrt(rms / std::max<size_t>(1, jerk.size()));
    printf("{\"arm\":\"%s\",\"goal\":%zu,\"ok\":%d,\"time\":%.2f,\"clear\":%.3f,\"hits\":%d,\"contact_ms\":%d,\"len\":%.2f,\"stops\":%d,\"halted\":%d,\"du50\":%.1f,\"du95\":%.1f,\"jerk\":%.2f,\"jumps\":%d,\"steps\":%d,\"solve50\":%.3f,\"solve99\":%.3f,\"solvemax\":%.3f,\"plan50\":%.3f,\"plan99\":%.3f,\"fallbacks\":%d,\"vmax\":%.2f}\n", arm.c_str(), g, done, t - begin, least, hits, contact * 5, len, stops, halted, 1e3 * pct(du, .5), 1e3 * pct(du, .95), rms, jumps, k, pct(solve, .5), pct(solve, .99), pct(solve, 1), pct(plan, .5), pct(plan, .99), ctl ? ctl->fallbacks - fb0 : 0, pct(speeds, 1));
    if (!rec) for (int s = 0; s < 100; ++s) { plant.q.clear(); plant.step(t, kSub); }
    (void)moving;
  }
  if (auto* a = dynamic_cast<Minco*>(ctl.get())) fprintf(stderr, "minco solves %d, not safe or failed %d, iteration limit %d\n", a->solves, a->rejects, a->iterationsHit);
}
