// Unit checks for adaptive GNSS weighting and the xy/yaw drift correction.
#include <nomad_localization/gnss_drift.hpp>

#include <cmath>
#include <cstdio>
#include <random>

using namespace nomad_localization;
static int failed = 0;
static void check(const char *name, bool ok, double value = kGnssNaN) {
  std::printf("%s %s", ok ? "PASS" : "FAIL", name);
  if (std::isfinite(value)) std::printf("  [%.3f]", value);
  std::printf("\n");
  if (!ok) ++failed;
}

static GnssObservation open_sky(double t) {
  GnssObservation o; o.t = t; o.solution = 2; o.reported_sigma_m = 1.2; o.satellites_used = 14; o.pdop = 1.2;
  o.has_signal = true; o.used = 14; o.hdop = 0.8; o.cn0_top4 = 46; o.cn0_median = 40; o.cn0_ge_35 = 11;
  o.constellations = 4; o.low_elevation = 2; o.high_elev_weak = 0; o.pr_rms_m = 1.5;
  return o;
}

int main() {
  // ---- weighting
  {
    GnssWeighting w;
    const auto r = w.evaluate(open_sky(1), kGnssNaN, kGnssNaN);
    check("W1 open sky single -> floor 3 m", r.usable && std::abs(r.sigma - 3.0) < 1e-9, r.sigma);
  }
  {
    GnssWeighting w;
    auto o = open_sky(1); o.used = 8; o.satellites_used = 8; o.cn0_ge_35 = 6; o.cn0_top4 = 37; o.cn0_median = 30; o.reported_sigma_m = 2.0;
    const auto r = w.evaluate(o, kGnssNaN, kGnssNaN);
    check("W2 near trees -> larger sigma", r.usable && r.sigma > 6.0 && r.sigma < 10.0, r.sigma);
  }
  {
    // 2026-10-29 inside the window: 12 satellites, HDOP 2.11, C/N0 median 13 dB-Hz (measured 9.2 m spread).
    GnssWeighting w;
    auto o = open_sky(1); o.solution = 3; o.used = 12; o.satellites_used = 12; o.hdop = 2.11; o.cn0_median = 13; o.cn0_top4 = 22; o.cn0_ge_35 = 0;
    check("W3 weak signal (10-29 indoor-window case) rejected", !w.evaluate(o, kGnssNaN, kGnssNaN).usable);
  }
  {
    // 2026-11-11 15:04 recording: single, 11 sats, PDOP 2.5, receiver hAcc 7.3 m, no detailed quality.
    GnssWeighting w;
    GnssObservation o; o.t = 1; o.solution = 2; o.reported_sigma_m = 7.3; o.satellites_used = 11; o.pdop = 2.5;
    const auto r = w.evaluate(o, kGnssNaN, kGnssNaN);
    check("W4 15:04 case (hAcc 7.3 m) -> not used", !r.usable && r.sigma > 10, r.sigma);
  }
  {
    GnssWeighting w;
    auto o = open_sky(1); o.solution = 5; o.reported_sigma_m = 0.02;
    const double fixed = w.evaluate(o, kGnssNaN, kGnssNaN).sigma;
    check("W5 RTK fixed floor 0.3 m", std::abs(fixed - 0.3) < 1e-9, fixed);
    auto old = o; old.t = 2; old.correction_age_s = 30;
    const auto r = w.evaluate(old, kGnssNaN, kGnssNaN);
    check("W6 old RTK correction -> treated as DGNSS + transition", r.usable && r.sigma >= 3.0 - 1e-9, r.sigma);
  }
  {
    GnssWeighting w;
    w.evaluate(open_sky(0), kGnssNaN, kGnssNaN);
    auto bad = open_sky(1); bad.used = 7; bad.satellites_used = 7;  // satellite set drops by 7 -> transition
    const double jump = w.evaluate(bad, kGnssNaN, kGnssNaN).sigma;
    check("W7 satellite-set change raises sigma at once", jump > 3.0 * 2.0 - 1e-9, jump);
    const double later = w.evaluate(open_sky(20), kGnssNaN, kGnssNaN).sigma;
    check("W8 recovers slowly (decay, not instant)", later > 3.0 + 0.5 && later < jump, later);
    const double much_later = w.evaluate(open_sky(200), kGnssNaN, kGnssNaN).sigma;
    check("W9 back to floor after long good period", std::abs(much_later - 3.0) < 0.05, much_later);
  }
  {
    GnssWeighting w;
    check("W10 disagreement with VIO 2.5 m -> x2.5", std::abs(w.evaluate(open_sky(1), 2.5, kGnssNaN).sigma - 7.5) < 1e-6);
    GnssWeighting w2;
    check("W11 disagreement with VIO 8 m -> rejected", !w2.evaluate(open_sky(1), 8.0, kGnssNaN).usable);
    GnssWeighting w3;
    check("W12 measured standstill jitter used when larger", std::abs(w3.evaluate(open_sky(1), kGnssNaN, 4.0).sigma - 4.0) < 1e-9);
  }

  // ---- drift correction
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0.0, 1.0);
  const MapXyYaw truth{12.0, -5.0, 0.15};  // true local->ENU correction
  {
    DriftCorrector d;
    int stored = 0;
    for (int k = 0; k < 120; ++k) stored += d.add(k, {0.0, 0.0}, {12 + 3 * noise(rng), -5 + 3 * noise(rng)}, 3.0, 0.0);
    check("D1 stationary vehicle adds no pairs after the first", stored == 1 && d.size() == 1);
  }
  {
    DriftCorrector d;
    double random_walk_x = 0, random_walk_y = 0;
    for (int k = 0; k < 160; ++k) {
      const double s = 0.75 * k;                       // 0.75 m per second along a gentle arc (120 m)
      const Eigen::Vector2d local(s, 0.002 * s * s);
      random_walk_x += 0.1 * noise(rng); random_walk_y += 0.1 * noise(rng);  // slowly wandering GNSS error
      const Eigen::Vector2d enu = apply_xy_yaw(truth, local) + Eigen::Vector2d(random_walk_x + 1.5 * noise(rng), random_walk_y + 1.5 * noise(rng));
      d.add(k, local, enu, 3.0, s);
    }
    const auto f = d.fit(0.0, 0.0, 0.0);
    const double pos_err = (apply_xy_yaw({f.tx, f.ty, f.yaw}, {119.25, 28.4}) - apply_xy_yaw(truth, {119.25, 28.4})).norm();
    check("D2 fit consistent with yaw over the 100 m window", f.consistent && f.yaw_fitted, f.sigma_yaw_rad * 180 / M_PI);
    check("D3 position at vehicle within 3 m of truth", pos_err < 3.0, pos_err);
    check("D4 yaw within 6 deg", std::abs(f.yaw - truth.yaw) < 6 * M_PI / 180, (f.yaw - truth.yaw) * 180 / M_PI);
  }
  {
    DriftCorrector d;
    for (int k = 0; k < 30; ++k) {
      const Eigen::Vector2d local(0.5 * k, 0);
      Eigen::Vector2d enu = apply_xy_yaw(truth, local);
      if (k == 15) enu += Eigen::Vector2d(40, -30);    // one wild fix
      d.add(k, local, enu, 3.0, 0.5 * k);
    }
    const auto f = d.fit(truth.yaw, 0.0, 0.0);  // yaw already known; translation must ignore the outlier
    const double err = (apply_xy_yaw({f.tx, f.ty, f.yaw}, {14.5, 0}) - apply_xy_yaw(truth, {14.5, 0})).norm();
    check("D5 single 50 m outlier barely moves the fit (Huber)", f.ok && err < 1.0, err);
  }
  {
    // 15 m straight with 2 m errors: yaw is NOT trusted yet (would be ~10 deg wrong).
    DriftCorrector d;
    for (int k = 0; k < 30; ++k) {
      const Eigen::Vector2d local(0.5 * k, 0);
      d.add(k, local, apply_xy_yaw(truth, local) + Eigen::Vector2d(2 * noise(rng), 2 * noise(rng)), 3.0, 0.5 * k);
    }
    const auto f = d.fit(0.0, 0.0, 0.0);
    check("D2b 15 m span: yaw too uncertain -> not fitted", f.ok && !f.yaw_fitted && f.yaw == 0.0, f.sigma_yaw_rad * 180 / M_PI);
  }
  {
    DriftCorrector d;
    for (int k = 0; k < 10; ++k) d.add(k, {0.5 * k, 0}, apply_xy_yaw(truth, {0.5 * k, 0}), 3.0, 0.5 * k);
    const auto f = d.fit(0.15, 0.0, 0.0);
    check("D6 short span: translation only, yaw kept", f.ok && !f.yaw_fitted && std::abs(f.yaw - 0.15) < 1e-12);
  }
  {
    const DriftConfig c;
    const MapXyYaw cur{0, 0, 0}, target{10, 0, 0.5};
    check("D7 stationary: no step", [&] { auto s = limit_step(cur, target, {5, 0}, 0.0, 0.1, false, c); return s.tx == 0 && s.yaw == 0; }());
    const auto s = limit_step(cur, target, {5, 0}, 1.0, 0.1, true, c);
    const Eigen::Vector2d before = apply_xy_yaw(cur, {5, 0}), after = apply_xy_yaw(s, {5, 0});
    check("D8 1 m driven: position moves <= 2 cm + 1 cm/s", (after - before).norm() <= 0.02 + 0.001 + 1e-9, (after - before).norm());
    check("D9 1 m driven: yaw step <= 0.2 deg/m + 0.2 deg/s", std::abs(s.yaw) <= 0.0035 + 0.00035 + 1e-12, s.yaw * 180 / M_PI);
    MapXyYaw yaw_only_target{0, 0, 0.5};
    const auto r = limit_step(cur, yaw_only_target, {50, 0}, 1.0, 0.1, true, c);
    check("D10 yaw turns about the vehicle (no sideways throw at 50 m)",
          (apply_xy_yaw(r, {50, 0}) - apply_xy_yaw(cur, {50, 0})).norm() < 0.03, (apply_xy_yaw(r, {50, 0}) - apply_xy_yaw(cur, {50, 0})).norm());
    MapXyYaw m = cur;
    for (int k = 0; k < 20000; ++k) m = limit_step(m, target, {5 + 0.05 * k, 0}, 0.05, 0.1, true, c);
    check("D11 converges after enough driving (1 km)", std::abs(m.yaw - 0.5) < 1e-6 &&
          (apply_xy_yaw(m, {1005, 0}) - apply_xy_yaw(target, {1005, 0})).norm() < 1e-3);
  }
  std::printf("RESULT %s %d failed\n", failed ? "FAIL" : "PASS", failed);
  return failed ? 1 : 0;
}
