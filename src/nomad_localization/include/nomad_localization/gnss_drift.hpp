// GNSS as a slow drift correction for VIO (2026-11-12 design):
//  * VIO owns the trajectory, z, roll and pitch. GNSS only estimates the
//    horizontal map correction (x, y, yaw) between the VIO local frame and ENU.
//  * Every GNSS fix is used at most once, as one (local antenna, ENU) pair, and
//    only after the vehicle moved; a stationary vehicle adds no pairs.
//  * The correction is a robust least-squares fit over a long distance window,
//    weighted by an adaptive, conservative per-fix sigma.
//  * The published pose follows the fitted correction at a rate proportional to
//    the distance driven (never while stationary).
// Pure header: no ROS, no I/O. Eigen only.
#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace nomad_localization {

constexpr double kGnssNaN = std::numeric_limits<double>::quiet_NaN();

// ---------------------------------------------------------------- weighting
struct GnssObservation {
  double t = 0;
  int solution = 0;                 // GnssQuality: 1 NO_FIX, 2 SINGLE, 3 DGNSS, 4 FLOAT, 5 FIXED, 0 unknown
  double reported_sigma_m = kGnssNaN;  // sqrt of the reported horizontal variance
  int satellites_used = -1;         // NAV-PVT numSV (-1 unknown)
  double pdop = kGnssNaN;
  bool has_signal = false;          // detailed NAV-SAT/NAV-DOP quality of the same epoch
  double hdop = kGnssNaN, cn0_top4 = kGnssNaN, cn0_median = kGnssNaN, pr_rms_m = kGnssNaN, correction_age_s = kGnssNaN;
  int used = -1, cn0_ge_35 = -1, constellations = -1, low_elevation = -1, high_elev_weak = -1;
};

struct WeightConfig {
  double floor_single = 3.0, floor_dgnss = 1.5, floor_float = 0.8, floor_fixed = 0.3, floor_unknown = 3.0;
  double receiver_scale = 1.5;      // receivers report optimistic accuracy
  double max_sigma = 10.0;          // larger -> fix not used
  int min_satellites = 5;
  int min_strong = 4;               // used satellites with C/N0 >= 35 dB-Hz
  double max_hdop = 4.0;
  double hdop_good = 1.2;
  double rtk_correction_max_age_s = 10.0;
  double transition_factor = 2.0, transition_hold_s = 5.0;
  double consistency_window_s = 8.0, consistency_tolerance_m = 1.0, consistency_reject_m = 6.0;
  double decay_tau_s = 30.0;        // sigma rises at once, falls with this time constant
  double stationary_min_s = 10.0;   // empirical jitter needs this much standstill
};

struct WeightResult {
  double sigma = kGnssNaN;          // final horizontal 1-sigma (m)
  bool usable = false;
  std::string reasons;              // factors that raised sigma or rejected the fix
};

class GnssWeighting {
 public:
  explicit GnssWeighting(WeightConfig c = {}) : c_(c) {}
  const WeightConfig &config() const { return c_; }

  // discrepancy_m: |GNSS displacement - VIO displacement| over consistency_window_s (NaN if unknown).
  // stationary_sigma_m: measured GNSS jitter while VIO is stationary (NaN if unknown).
  WeightResult evaluate(const GnssObservation &o, double discrepancy_m, double stationary_sigma_m) {
    WeightResult r;
    auto note = [&r](const std::string &s) { r.reasons += (r.reasons.empty() ? "" : ",") + s; };
    auto reject = [&](const std::string &s) { note("reject:" + s); r.usable = false; r.sigma = kGnssNaN; last_t_ = o.t; return r; };
    if (o.solution == 1) return reject("no_fix");

    // Solution type and RTK correction age.
    int solution = o.solution;
    if ((solution == 4 || solution == 5) && std::isfinite(o.correction_age_s) && o.correction_age_s > c_.rtk_correction_max_age_s) {
      solution = 3; note("old_correction");
    }
    double base = solution == 5 ? c_.floor_fixed : solution == 4 ? c_.floor_float : solution == 3 ? c_.floor_dgnss :
                  solution == 2 ? c_.floor_single : c_.floor_unknown;
    if (std::isfinite(o.reported_sigma_m) && o.reported_sigma_m > 0 && c_.receiver_scale * o.reported_sigma_m > base) {
      base = c_.receiver_scale * o.reported_sigma_m; note("receiver_acc");
    }
    if (std::isfinite(stationary_sigma_m) && stationary_sigma_m > base) { base = stationary_sigma_m; note("measured_jitter"); }

    double factor = 1.0;
    auto apply = [&](double f, const char *name) { if (f > 1.0 + 1e-9) { factor *= f; note(name); } };
    const int used = o.has_signal && o.used >= 0 ? o.used : o.satellites_used;
    if (used >= 0) {
      if (used < c_.min_satellites) return reject("satellites");
      apply(used >= 10 ? 1.0 : used >= 8 ? 1.15 : used >= 6 ? 1.3 : 1.5, "satellites");
    }
    if (o.has_signal) {
      if (o.cn0_ge_35 >= 0) {
        if (o.cn0_ge_35 < c_.min_strong) return reject("weak_signal");
        apply(o.cn0_ge_35 >= 8 ? 1.0 : o.cn0_ge_35 >= 6 ? 1.4 : 2.0, "few_strong");
      }
      if (std::isfinite(o.cn0_top4) && o.cn0_top4 < 40) apply(std::min(3.0, 1.0 + (40.0 - o.cn0_top4) / 10.0), "low_cn0");
      if (std::isfinite(o.cn0_median) && o.cn0_median < 28) apply(1.5, "low_cn0_median");
      if (std::isfinite(o.hdop)) {
        if (o.hdop > c_.max_hdop) return reject("hdop");
        apply(std::max(1.0, o.hdop / c_.hdop_good), "hdop");
      }
      if (o.used > 0 && o.low_elevation >= 0 && o.low_elevation > 0.4 * o.used) apply(1.3, "low_elevation");
      if (o.constellations >= 0 && o.constellations <= 2) apply(1.3, "few_constellations");
      if (o.high_elev_weak > 0) apply(std::min(2.0, 1.0 + 0.25 * o.high_elev_weak), "multipath_hint");
      if (std::isfinite(o.pr_rms_m)) apply(o.pr_rms_m > 10 ? 2.0 : o.pr_rms_m > 5 ? 1.5 : 1.0, "pr_residual");
    } else if (std::isfinite(o.pdop)) {
      if (o.pdop > 2.0 * c_.max_hdop) return reject("pdop");
      apply(std::max(1.0, o.pdop / (2.0 * c_.hdop_good)), "pdop");
    }
    // Solution / satellite-set transitions often come with jumps.
    // Unknown (0 / -1) is missing information, not a change.
    if ((solution > 0 && last_solution_ > 0 && solution != last_solution_) ||
        (used >= 0 && last_used_ >= 0 && std::abs(used - last_used_) >= 3))
      transition_until_ = o.t + c_.transition_hold_s;
    if (solution > 0) last_solution_ = solution;
    if (used >= 0) last_used_ = used;
    if (o.t < transition_until_) apply(c_.transition_factor, "transition");
    if (std::isfinite(discrepancy_m)) {
      if (discrepancy_m > c_.consistency_reject_m) return reject("vio_disagree");
      apply(std::min(4.0, std::max(1.0, discrepancy_m / c_.consistency_tolerance_m)), "vio_disagree");
    }
    double raw = base * factor;
    // Rise immediately, decay slowly.
    if (std::isfinite(sigma_) && last_t_ > 0 && o.t > last_t_) {
      const double a = std::exp(-(o.t - last_t_) / c_.decay_tau_s);
      const double held = a * sigma_ + (1 - a) * raw;
      if (held > raw) { raw = held; note("decaying"); }
    }
    sigma_ = raw; last_t_ = o.t;
    if (raw > c_.max_sigma) { r.sigma = raw; r.usable = false; note("reject:too_uncertain"); return r; }
    r.sigma = raw; r.usable = true;
    return r;
  }
  double current_sigma() const { return sigma_; }

 private:
  WeightConfig c_;
  double sigma_ = kGnssNaN, last_t_ = -1, transition_until_ = -1;
  int last_solution_ = -1, last_used_ = -1;
};

// ------------------------------------------------------------- drift fit
struct DriftConfig {
  double min_spacing_m = 0.5;       // VIO distance between pairs
  double min_interval_s = 1.0;
  double window_distance_m = 100.0; // fit over the last N metres driven
  double window_time_s = 300.0;
  int min_pairs = 6;
  double min_span_m = 3.0;          // horizontal extent needed to fit translation
  double yaw_min_span_m = 10.0;     // extent needed before yaw is even tried
  double yaw_max_sigma_rad = 0.07;  // yaw used only when its 1-sigma is below ~4 deg (single GNSS needs ~100 m)
  double decorrelation_m = 5.0;     // GNSS errors closer than this are not independent
  double huber_k = 2.0;             // in sigma units
  double max_normalized_rms = 3.0;  // fit rejected as inconsistent above this
  double max_follow_m = 5.0;        // once settled, larger corrections are reported, not followed
  // Application rate limits.
  double rate_per_m = 0.02;         // metres of correction per metre driven
  double rate_min_mps = 0.01;       // while moving
  double yaw_rate_per_m = 0.0035;   // rad per metre driven (~0.2 deg/m)
  double yaw_rate_min_rps = 0.0035; // ~0.2 deg/s while moving
  double moving_speed_mps = 0.05;
};

struct DriftPair { double t; Eigen::Vector2d local_xy; Eigen::Vector2d enu_xy; double sigma; double travelled; };

struct DriftFit {
  bool ok = false, yaw_fitted = false, consistent = false;
  double tx = 0, ty = 0, yaw = 0;
  double normalized_rms = kGnssNaN, span_m = 0, sigma_t_m = kGnssNaN, sigma_yaw_rad = kGnssNaN;
  int pairs = 0, inliers = 0;
  std::string reason;
};

class DriftCorrector {
 public:
  explicit DriftCorrector(DriftConfig c = {}) : c_(c) {}
  const DriftConfig &config() const { return c_; }

  // Returns true when the pair was stored (moved enough since the last one).
  bool add(double t, const Eigen::Vector2d &local_xy, const Eigen::Vector2d &enu_xy, double sigma, double travelled) {
    if (!(sigma > 0) || !local_xy.allFinite() || !enu_xy.allFinite()) return false;
    if (!pairs_.empty()) {
      const auto &b = pairs_.back();
      if (t - b.t < c_.min_interval_s || travelled - b.travelled < c_.min_spacing_m) return false;
    }
    pairs_.push_back({t, local_xy, enu_xy, sigma, travelled});
    while (!pairs_.empty() && (travelled - pairs_.front().travelled > c_.window_distance_m || t - pairs_.front().t > c_.window_time_s))
      pairs_.pop_front();
    return true;
  }
  void clear() { pairs_.clear(); }
  std::size_t size() const { return pairs_.size(); }

  // Robust fit of enu = R(yaw) * local + t. yaw stays at current_yaw until the
  // window is wide enough to observe it.
  DriftFit fit(double current_yaw, double current_tx, double current_ty) const {
    DriftFit f;
    f.pairs = static_cast<int>(pairs_.size());
    if (f.pairs < c_.min_pairs) { f.reason = "few_pairs"; return f; }
    Eigen::Vector2d lo = pairs_.front().local_xy, hi = lo;
    for (const auto &p : pairs_) { lo = lo.cwiseMin(p.local_xy); hi = hi.cwiseMax(p.local_xy); }
    f.span_m = (hi - lo).norm();
    if (f.span_m < c_.min_span_m) { f.reason = "small_span"; return f; }
    f.yaw_fitted = f.span_m >= c_.yaw_min_span_m;
    // Independent samples: GNSS errors are correlated over short distances.
    const double n_eff = std::max(1.0, std::min<double>(static_cast<double>(pairs_.size()), f.span_m / c_.decorrelation_m));
    const double inflate = std::sqrt(static_cast<double>(pairs_.size()) / n_eff);
    double yaw = current_yaw;
    Eigen::Vector2d t(current_tx, current_ty);
    std::vector<double> w(pairs_.size(), 1.0);
    Eigen::Matrix3d H_final = Eigen::Matrix3d::Zero();
    for (int pass = 0; pass < 2; ++pass) {
    yaw = current_yaw; t = Eigen::Vector2d(current_tx, current_ty);
    for (int iteration = 0; iteration < 8; ++iteration) {
      // Gauss-Newton on (tx, ty[, yaw]) with Huber weights.
      Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
      Eigen::Vector3d g = Eigen::Vector3d::Zero();
      const double c = std::cos(yaw), s = std::sin(yaw);
      for (std::size_t i = 0; i < pairs_.size(); ++i) {
        const auto &p = pairs_[i];
        const Eigen::Vector2d rl(c * p.local_xy.x() - s * p.local_xy.y(), s * p.local_xy.x() + c * p.local_xy.y());
        const Eigen::Vector2d r = rl + t - p.enu_xy;
        const double rn = r.norm() / p.sigma;
        w[i] = rn <= c_.huber_k ? 1.0 : c_.huber_k / rn;
        const double wi = w[i] / (p.sigma * p.sigma);
        Eigen::Matrix<double, 2, 3> J;
        J << 1, 0, -rl.y(), 0, 1, rl.x();
        H += wi * J.transpose() * J;
        g += wi * J.transpose() * r;
      }
      Eigen::Vector3d delta;
      if (f.yaw_fitted) delta = -H.ldlt().solve(g);
      else { delta.head<2>() = -H.topLeftCorner<2, 2>().ldlt().solve(g.head<2>()); delta.z() = 0; }
      if (!delta.allFinite()) { f.reason = "singular"; return f; }
      t += delta.head<2>(); yaw += delta.z();
      H_final = H;
      if (delta.head<2>().norm() < 1e-4 && std::abs(delta.z()) < 1e-6) break;
    }
    if (!f.yaw_fitted) break;
    const Eigen::Matrix3d cov = H_final.inverse();
    f.sigma_yaw_rad = std::sqrt(std::max(0.0, cov(2, 2))) * inflate;
    if (std::isfinite(f.sigma_yaw_rad) && f.sigma_yaw_rad <= c_.yaw_max_sigma_rad) break;
    f.yaw_fitted = false;  // yaw not observable enough yet: translation only, keep current yaw
    }
    double chi2 = 0, wsum = 0, info = 0;
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (std::size_t i = 0; i < pairs_.size(); ++i) {
      const auto &p = pairs_[i];
      const Eigen::Vector2d rl(c * p.local_xy.x() - s * p.local_xy.y(), s * p.local_xy.x() + c * p.local_xy.y());
      const double rn = (rl + t - p.enu_xy).norm() / p.sigma;
      if (rn <= c_.huber_k) ++f.inliers;
      chi2 += w[i] * rn * rn; wsum += w[i];
      info += w[i] / (p.sigma * p.sigma);
    }
    f.normalized_rms = std::sqrt(chi2 / std::max(1.0, 2.0 * wsum));
    f.sigma_t_m = info > 0 ? inflate / std::sqrt(info) : kGnssNaN;
    f.tx = t.x(); f.ty = t.y(); f.yaw = std::atan2(std::sin(yaw), std::cos(yaw));
    f.ok = std::isfinite(f.tx) && std::isfinite(f.ty) && std::isfinite(f.yaw);
    f.consistent = f.ok && f.normalized_rms <= c_.max_normalized_rms && f.inliers >= c_.min_pairs;
    f.reason = !f.ok ? "not_finite" : !f.consistent ? "inconsistent" : f.yaw_fitted ? "xy_yaw" : "xy";
    return f;
  }

 private:
  DriftConfig c_;
  std::deque<DriftPair> pairs_;
};

// Moves the map correction (tx, ty, yaw) toward a target. Yaw turns about the
// vehicle's current ENU position, so a yaw step never throws the vehicle sideways.
// local_xy: current vehicle (antenna) position in the VIO local frame.
struct MapXyYaw { double tx = 0, ty = 0, yaw = 0; };

inline Eigen::Vector2d apply_xy_yaw(const MapXyYaw &m, const Eigen::Vector2d &l) {
  const double c = std::cos(m.yaw), s = std::sin(m.yaw);
  return {c * l.x() - s * l.y() + m.tx, s * l.x() + c * l.y() + m.ty};
}

inline MapXyYaw limit_step(const MapXyYaw &current, const MapXyYaw &target, const Eigen::Vector2d &local_xy,
                           double distance_m, double dt_s, bool moving, const DriftConfig &c) {
  if (!moving || !(distance_m >= 0) || !(dt_s >= 0)) return current;
  const double max_xy = c.rate_per_m * distance_m + c.rate_min_mps * dt_s;
  const double max_yaw = c.yaw_rate_per_m * distance_m + c.yaw_rate_min_rps * dt_s;
  MapXyYaw out = current;
  const Eigen::Vector2d here = apply_xy_yaw(current, local_xy);
  const double dyaw = std::atan2(std::sin(target.yaw - current.yaw), std::cos(target.yaw - current.yaw));
  const double step_yaw = std::clamp(dyaw, -max_yaw, max_yaw);
  out.yaw = current.yaw + step_yaw;
  // Keep the vehicle where it is while rotating.
  const double c0 = std::cos(out.yaw), s0 = std::sin(out.yaw);
  const Eigen::Vector2d rotated(c0 * local_xy.x() - s0 * local_xy.y(), s0 * local_xy.x() + c0 * local_xy.y());
  out.tx = here.x() - rotated.x(); out.ty = here.y() - rotated.y();
  const Eigen::Vector2d error = apply_xy_yaw(target, local_xy) - apply_xy_yaw(out, local_xy);
  const double n = error.norm();
  const Eigen::Vector2d step = n > max_xy ? error * (max_xy / n) : error;
  out.tx += step.x(); out.ty += step.y();
  return out;
}

}  // namespace nomad_localization
