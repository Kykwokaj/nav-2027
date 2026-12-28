#pragma once
#include "common.hpp"

/// D*-Lite path, smoothed; a speed for each point from curvature and braking; feedforward plus a pull to the path.
struct Profile : Arm {
  Model m; Predictor pred; double alat = 3.0, pull = 2.0, margin = 0.05; bool smoothing = true; Vec last = Vec::Zero(); bool live = false;
  static constexpr double kStep = 0.1, kAhead = 4.0;
  void reset() override { live = false; pred.sent.clear(); }
  void sent(double t, const Vec& u) override { pred.add(t, u); last = u; }
  static bool smoothPath(const Field& f, double need, Path& q) {
    const Path raw = q;
    for (int it = 0; it < 60; ++it)
      for (size_t i = 1; i + 1 < q.size(); ++i) {
        Vec d = 0.45 * (0.5 * (q[i - 1] + q[i + 1]) - q[i]) + 0.02 * (raw[i] - q[i]);
        Vec g; const double c = f.smooth(q[i], g);
        if (c < need && g.norm() > 1e-6) d += 0.5 * (need - c) * g.normalized();
        q[i] += d;
      }
    // Where the raw path had less room than the radius (leaving an obstacle), do not ask for more.
    for (size_t i = 0; i < q.size(); ++i) if (f.at(q[i]) < std::min(0.35, f.at(raw[i]))) { q = raw; return false; }
    return true;
  }
  Vec command(const Input& in) override {
    Path q = resample(in.path, kStep, kAhead);
    if (smoothing && !smoothPath(in.field, in.lim.radius + margin, q)) ++fallbacks;
    const Arc a(q); const int n = q.size();
    std::vector<double> v(n, in.lim.vmax);
    for (int i = 1; i + 1 < n; ++i) {
      const int w = std::min({3, i, n - 1 - i});
      const Vec d0 = q[i] - q[i - w], d1 = q[i + w] - q[i]; const double l = 0.5 * (d0.norm() + d1.norm());
      const double turn = std::abs(std::atan2(d0.x() * d1.y() - d0.y() * d1.x(), d0.dot(d1)));
      if (l > 1e-6 && turn > 1e-3) v[i] = std::min(v[i], std::sqrt(alat * l / turn));
    }
    if (a.length() < kAhead - 1e-3 || in.ends) v[n - 1] = 0.15;
    for (int i = n - 2; i >= 0; --i) v[i] = std::min(v[i], std::sqrt(v[i + 1] * v[i + 1] + 2 * 0.75 * in.lim.brake * (a.s[i + 1] - a.s[i])));
    Vec p = in.p, vel = in.v; pred.run(m, in.t, p, vel);
    const double s0 = a.project(p), s = std::min(s0 + std::max(0.1, vel.norm() * m.tau), a.length());
    const size_t i = a.seg(s); const double f = (s - a.s[i]) / std::max(1e-9, a.s[i + 1] - a.s[i]);
    const Vec want = limited(a.dir(s) * (v[i] + f * (v[i + 1] - v[i])) + pull * (a.at(s0) - p), in.lim.vmax);
    if (!live) { last = in.v; live = true; }
    return last + limited(want / m.gain - last, in.lim.acc * 0.05);
  }
};

/// Linear MPC on the raw D*-Lite path: 1 s ahead, lag model, soft clearance, solved with FISTA. No library.
struct Mpc : Arm {
  static constexpr int N = 20; static constexpr double dt = 0.05;
  using Mat = Eigen::Matrix<double, N, N>; using Seq = Eigen::Matrix<double, N, 2>;
  Model m; double qp = 6, qv = 1.0, rdu = 10.0, qo = 400, margin = 0.05;
  Predictor pred; Mat Sp, Sv, H, SpT; double a, L; Seq U; Vec last = Vec::Zero(); bool live = false, warm = false;
  explicit Mpc(const Model& model) : m(model) { build(); }
  void build() {
    a = 1 - std::exp(-dt / m.tau); Sp.setZero(); Sv.setZero();
    for (int j = 0; j < N; ++j) { double v = 0, p = 0; for (int k = j; k < N; ++k) { v += a * ((k == j ? m.gain : 0) - v); p += dt * v; Sv(k, j) = v; Sp(k, j) = p; } }
    Mat D = Mat::Identity(); for (int k = 1; k < N; ++k) D(k, k - 1) = -1;
    H = qp * Sp.transpose() * Sp + qv * Sv.transpose() * Sv + rdu * D.transpose() * D; SpT = Sp.transpose();
    const Mat worst = H + qo * SpT * Sp; L = Eigen::SelfAdjointEigenSolver<Mat>(worst).eigenvalues().maxCoeff();
  }
  void reset() override { live = warm = false; pred.sent.clear(); }
  void sent(double t, const Vec& u) override { pred.add(t, u); last = u; }
  Vec command(const Input& in) override {
    if (!live) { last = in.v; live = true; }
    Vec p = in.p, v = in.v; pred.run(m, in.t, p, v);
    const Arc arc(resample(in.path, 0.05, 3.0));
    Seq P0, V0, Pr, Vr; double s = arc.project(p); const bool ends = in.ends || arc.length() < 3.0 - 1e-3;
    Vec q = p, w = v;
    for (int k = 0; k < N; ++k) {
      w += a * (-w); q += dt * w; V0.row(k) = w; P0.row(k) = q;
      const double speed = ends ? goalSpeed(in.lim, arc.length() - s) : in.lim.vmax;
      s = std::min(s + speed * dt, arc.length()); Pr.row(k) = arc.at(s); Vr.row(k) = arc.dir(s) * (s >= arc.length() ? 0.0 : speed);
    }
    if (!warm) { for (int k = 0; k < N; ++k) U.row(k) = last; warm = true; } else { for (int k = 0; k + 1 < N; ++k) U.row(k) = U.row(k + 1).eval(); }
    Seq g0 = SpT * (qp * (P0 - Pr)) + Sv.transpose() * (qv * (V0 - Vr)); g0.row(0) -= rdu * last.transpose();
    for (int outer = 0; outer < 3; ++outer) {
      const Seq X = P0 + Sp * U; Seq G; Eigen::Matrix<double, N, 1> need;
      for (int k = 0; k < N; ++k) { Vec g; const double d = in.field.smooth(X.row(k), g); G.row(k) = limited(g, 1.0); need[k] = in.lim.radius + margin - d + G.row(k).dot(X.row(k)); }
      Seq Y = U, old = U; double th = 1;
      for (int it = 0; it < 60; ++it) {
        Seq grad = H * Y + g0; const Seq Z = P0 + Sp * Y; Seq o;
        for (int k = 0; k < N; ++k) o.row(k) = -qo * std::max(0., need[k] - G.row(k).dot(Z.row(k))) * G.row(k);
        grad += SpT * o; U = Y - grad / L;
        for (int k = 0; k < N; ++k) U.row(k) = limited(U.row(k), in.lim.vmax);
        const double t2 = 0.5 * (1 + std::sqrt(1 + 4 * th * th)); Y = U + (th - 1) / t2 * (U - old); old = U; th = t2;
      }
    }
    return last + limited(Vec(U.row(0)) - last, in.lim.acc * dt);
  }
};
