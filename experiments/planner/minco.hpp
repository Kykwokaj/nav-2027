#pragma once
#include "common.hpp"
#include "gcopter/lbfgs.hpp"
#include "gcopter/minco.hpp"

/// MINCO (GCOPTER's minimum-jerk class) over waypoints and times along the D*-Lite path, then feedforward plus a pull.
struct Minco : Arm {
  Model m; double wt = 20, wo = 4000, wd = 200, margin = 0.15, piece = 0.7, period = 0.2, pull = 2.0, amax = 2.5; Predictor pred;
  static constexpr double kAhead = 4.0; static constexpr int kSamples = 10;
  minco::MINCO_S3NU opt; Trajectory<5> traj; double born = -1; bool have = false, live = false; Vec last = Vec::Zero();
  int solves = 0, rejects = 0, iterationsHit = 0;
  const Input* now = nullptr; int n = 0;
  void reset() override { have = live = false; pred.sent.clear(); }
  void sent(double t, const Vec& u) override { pred.add(t, u); last = u; }
  static double cost(void* self, const Eigen::VectorXd& x, Eigen::VectorXd& g) { return static_cast<Minco*>(self)->eval(x, g); }
  double eval(const Eigen::VectorXd& x, Eigen::VectorXd& g) {
    Eigen::VectorXd T = x.head(n).array().exp(); Eigen::Matrix3Xd Q = Eigen::Matrix3Xd::Zero(3, n - 1);
    for (int i = 0; i < n - 1; ++i) Q.col(i).head<2>() = x.segment<2>(n + 2 * i);
    opt.setParameters(Q, T); double f; opt.getEnergy(f); Eigen::MatrixX3d gc; Eigen::VectorXd gt; opt.getEnergyPartialGradByCoeffs(gc); opt.getEnergyPartialGradByTimes(gt);
    f *= 0.05; gc *= 0.05; gt *= 0.05;
    const auto& C = opt.getCoeffs(); const double vm = now->lim.vmax, need = now->lim.radius + margin;
    for (int i = 0; i < n; ++i) for (int j = 0; j <= kSamples; ++j) {
      const double u = double(j) / kSamples, t = u * T[i], w = (j == 0 || j == kSamples ? .5 : 1.) / kSamples; Eigen::Matrix<double, 6, 1> b0, b1, b2, b3;
      const double t2 = t * t, t3 = t2 * t, t4 = t2 * t2;
      b0 << 1, t, t2, t3, t4, t4 * t; b1 << 0, 1, 2 * t, 3 * t2, 4 * t3, 5 * t4; b2 << 0, 0, 2, 6 * t, 12 * t2, 20 * t3; b3 << 0, 0, 0, 6, 24 * t, 60 * t2;
      const Eigen::Matrix<double, 6, 2> c = C.block<6, 2>(6 * i, 0); const Vec p = c.transpose() * b0, v = c.transpose() * b1, a = c.transpose() * b2, k = c.transpose() * b3;
      double e = 0; Vec dp = Vec::Zero(), dv = Vec::Zero(), da = Vec::Zero(), gd; const double h = need - now->field.smooth(p, gd);
      if (h > 0) { e += wo * h * h * h / 0.1; dp = -3 * wo * h * h / 0.1 * gd; }
      const double ev = v.squaredNorm() - vm * vm, ea = a.squaredNorm() - amax * amax;
      if (ev > 0) { e += wd * ev * ev; dv = 4 * wd * ev * v; }
      if (ea > 0) { e += wd * 0.2 * ea * ea; da = 0.8 * wd * ea * a; }
      if (e == 0) continue;
      f += e * w * T[i]; gc.block<6, 2>(6 * i, 0) += w * T[i] * (b0 * dp.transpose() + b1 * dv.transpose() + b2 * da.transpose());
      gt[i] += w * e + w * T[i] * u * (dp.dot(v) + dv.dot(a) + da.dot(k));
    }
    Eigen::Matrix3Xd gq; Eigen::VectorXd gT; opt.propogateGrad(gc, gt, gq, gT);
    f += wt * T.sum(); gT.array() += wt; g.head(n) = gT.array() * T.array(); for (int i = 0; i < n - 1; ++i) g.segment<2>(n + 2 * i) = gq.col(i).head<2>();
    return f;
  }
  bool safe(double from) const {
    if (!(traj.getTotalDuration() < 60)) return false;  // also catches NaN
    for (double t = from; t < traj.getTotalDuration(); t += 0.03) { const Vec p = traj.getPos(t).head<2>(); if (now->field.at(p) < now->lim.radius) return false; }
    return true;
  }
  bool plan(const Vec& p0, const Vec& v0, const Vec& a0, double t) {
    ++solves; Path q = resample(now->path, 0.05, kAhead); q.front() = p0; const Arc arc(q); if (arc.length() < 0.05) return false;
    n = std::max(2, int(std::round(arc.length() / piece))); const bool ends = now->ends || arc.length() < kAhead - 1e-3;
    Eigen::Matrix3d head = Eigen::Matrix3d::Zero(), tail = head; head.col(0).head<2>() = p0; head.col(1).head<2>() = v0; head.col(2).head<2>() = a0;
    tail.col(0).head<2>() = q.back(); if (!ends) tail.col(1).head<2>() = arc.dir(arc.length()) * now->lim.vmax * 0.8;
    opt.setConditions(head, tail, n); Eigen::VectorXd x(n + 2 * (n - 1));
    for (int i = 0; i < n; ++i) x[i] = std::log(arc.length() / n / (0.7 * now->lim.vmax) + ((i == 0 && v0.norm() < 0.3) || (ends && i == n - 1) ? 0.25 : 0));
    for (int i = 0; i < n - 1; ++i) x.segment<2>(n + 2 * i) = arc.at(arc.length() * (i + 1) / n);
    lbfgs::lbfgs_parameter_t par; par.mem_size = 16; par.past = 3; par.delta = 1e-4; par.g_epsilon = 1e-4; par.max_iterations = 100; double f;
    const int r = lbfgs::lbfgs_optimize(x, f, &Minco::cost, nullptr, nullptr, this, par);
    if (r == lbfgs::LBFGSERR_MAXIMUMITERATION) ++iterationsHit; else if (r < 0) { ++rejects; return false; }
    Eigen::VectorXd g(x.size()); eval(x, g); const auto before = traj; opt.getTrajectory(traj);
    if (!safe(0.0)) { traj = before; ++rejects; return false; }
    born = t; have = true; return true;
  }
  Vec command(const Input& in) override {
    now = &in; if (!live) { last = in.v; live = true; } Vec p = in.p, v = in.v; pred.run(m, in.t, p, v); const double t = in.t + m.dead;
    bool good = have && t - born < traj.getTotalDuration() && safe(t - born); Vec rp = p, rv = v, ra = Vec::Zero();
    if (good) { rp = traj.getPos(t - born).head<2>(); rv = traj.getVel(t - born).head<2>(); ra = traj.getAcc(t - born).head<2>(); }
    // Go on from the reference while the robot follows it, so that a new plan does not kink the old one.
    if (!good || t - born >= period) { const bool follow = good && (rp - p).norm() < 0.15; const bool ok = follow ? plan(rp, rv, ra, t) : plan(p, v, Vec::Zero(), t); if (!ok && !good) { have = false; ++fallbacks; return last + limited(-last, in.lim.brake * 0.05); } }
    const double u = std::min(t - born, traj.getTotalDuration() - 1e-6); const Vec want = traj.getVel(u).head<2>() + m.tau * traj.getAcc(u).head<2>() + pull * (Vec(traj.getPos(u).head<2>()) - p);
    return last + limited(limited(want / m.gain, in.lim.vmax) - last, in.lim.acc * 0.05);
  }
};
