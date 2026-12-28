#pragma once
#include "common.hpp"
#include "nav_omni_nmpc/nmpc.hpp"
/// The team's NMPC with its default weights, tracking the raw D*-Lite path. base_link is held at yaw 0.
struct TeamNmpc : Arm {
  nav::control::Nmpc nmpc; Predictor pred; Model m; Vec last = Vec::Zero(); bool live = false; nav::control::Input before = nav::control::Input::Zero();
  static nav::control::Settings settings(const Limits& L) { nav::control::Settings s; s.max_speed = L.vmax; s.max_acceleration = 3.0; return s; }
  TeamNmpc(const Model& model, const Limits& L) : nmpc(settings(L)), m(model) {}
  void reset() override { live = false; pred.sent.clear(); nmpc.reset(); before.setZero(); }
  void sent(double t, const Vec& u) override { pred.add(t, u); last = u; }
  Vec command(const Input& in) override {
    if (!live) { last = in.v; live = true; } Vec p = in.p, v = in.v; pred.run(m, in.t, p, v); v = limited(v, in.lim.vmax);
    const auto& s = nmpc.settings(); const Arc arc(resample(in.path, 0.05, 4.0)); const bool ends = in.ends || arc.length() < 4.0 - 1e-3; double q = arc.project(p);
    std::vector<nav::control::Reference> ref(s.horizon + 1);
    for (auto& r : ref) { const double w = ends ? goalSpeed(in.lim, arc.length() - q) : in.lim.vmax; const Vec x = arc.at(q), d = arc.dir(q) * (q >= arc.length() ? 0. : w); r.x = x.x(); r.y = x.y(); r.vx = d.x(); r.vy = d.y(); q = std::min(q + w * s.dt, arc.length()); }
    nav::control::State x; x << p.x(), p.y(), 0, v.x(), v.y(), 0; const auto r = nmpc.solve(x, ref, before);
    if (!r.accepted) { ++fallbacks; before.setZero(); return last + limited(-last, in.lim.brake * 0.05); }
    before = r.inputs[0]; return last + limited(limited(v + before.head<2>() * s.dt, in.lim.vmax) - last, in.lim.acc * 0.05);
  }
};
