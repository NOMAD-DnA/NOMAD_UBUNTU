#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <ceres/version.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nomad_interfaces/msg/gnss_quality.hpp>
#include <nomad_interfaces/msg/module_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <nomad_localization/heading_estimator.hpp>
#include <nomad_localization/localization_viewer.hpp>
#include <nomad_localization/public_output.hpp>
#include <nomad_localization/gnss_drift.hpp>
#include <nomad_gnss_msgs/msg/gnss_signal_quality.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using V3 = Eigen::Vector3d;
using Q = Eigen::Quaterniond;
using Odom = nav_msgs::msg::Odometry;
using Fix = sensor_msgs::msg::NavSatFix;
using Quality = nomad_interfaces::msg::GnssQuality;
using SignalQuality = nomad_gnss_msgs::msg::GnssSignalQuality;
using HeadingEstimator = nomad_localization::HeadingEstimator;
using HeadingConfig = nomad_localization::HeadingConfig;
using HeadingEstimate = nomad_localization::HeadingEstimate;
using ModuleStatus = nomad_interfaces::msg::ModuleStatus;
static constexpr double kPi = 3.14159265358979323846;
static double stamp(const builtin_interfaces::msg::Time &s) {
  return s.sec + s.nanosec * 1e-9;
}
static double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
using Pose = nomad_localization::ViewerPose;
static Pose compose(const Pose &a, const Pose &b) { return {a.p + a.q * b.p, (a.q * b.q).normalized()}; }
static Pose inverse(const Pose &a) { const Q q = a.q.conjugate(); return {-(q * a.p), q}; }
static double yaw(const Q &q) {
  return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                   1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}
static Q yaw_rotation(double angle) { return Q(Eigen::AngleAxisd(angle, V3::UnitZ())); }
static Pose read(const geometry_msgs::msg::Pose &m) {
  return {{m.position.x, m.position.y, m.position.z},
          {m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z}};
}
static bool finite_pose(const Pose &p) {
  const double norm = p.q.norm();
  return p.p.allFinite() && p.q.coeffs().allFinite() && std::isfinite(norm) && norm >= 0.9 && norm <= 1.1;
}
static geometry_msgs::msg::Pose message(const Pose &p) {
  geometry_msgs::msg::Pose m;
  m.position.x = p.p.x(); m.position.y = p.p.y(); m.position.z = p.p.z();
  m.orientation.w = p.q.w(); m.orientation.x = p.q.x();
  m.orientation.y = p.q.y(); m.orientation.z = p.q.z();
  return m;
}
struct GPS { double t; V3 p; V3 sigma; bool trusted; };
struct Frame {
  double t = 0.0;
  bool imu_link = false; double dyaw = 0.0;  // 2026-11-21: VIO-failure frame linked by IMU yaw + constant velocity (s = 0)
  // 2026-11-21 (windowxy_fail_preint): VINS midpoint preintegration alpha/beta/gamma from the previous frame (body frame b_{k-1})
  bool preint = false, has_v = false; std::array<double, 3> v{}; V3 pre_alpha = V3::Zero(), pre_beta = V3::Zero(); Q pre_gamma = Q::Identity(); double pre_dt = 0.0;
  Eigen::Matrix3d pre_Jaa = Eigen::Matrix3d::Zero(), pre_Jba = Eigen::Matrix3d::Zero(); V3 pre_bg0 = V3::Zero(), pre_ba0 = V3::Zero();  // d(alpha,beta)/d(b_a), bias used in integration
  Pose raw, local;
  std::array<double, 3> p{};
  std::array<double, 4> q{};
  Pose delta;
  double dt = 0.0;
  std::optional<GPS> gps;
};
static Pose estimate(const Frame &f) {
  return {{f.p[0], f.p[1], f.p[2]}, {f.q[0], f.q[1], f.q[2], f.q[3]}};
}
static void set(Frame &f, const Pose &p) {
  f.p = {p.p.x(), p.p.y(), p.p.z()};
  f.q = {p.q.w(), p.q.x(), p.q.y(), p.q.z()};
}
// Hamilton wxyz quaternions; each pose maps the reference IMU into its world.
struct Relative {
  Pose d; double sp, sr;
  template<typename T> bool operator()(const T *pa, const T *qa, const T *pb, const T *qb, T *r) const {
    T qi[4] = {qa[0], -qa[1], -qa[2], -qa[3]};
    T difference[3] = {pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]}, v[3], relative[4];
    ceres::QuaternionRotatePoint(qi, difference, v);
    ceres::QuaternionProduct(qi, qb, relative);
    T invd[4] = {T(d.q.w()), T(-d.q.x()), T(-d.q.y()), T(-d.q.z())}, error[4], aa[3];
    ceres::QuaternionProduct(invd, relative, error);
    ceres::QuaternionToAngleAxis(error, aa);
    for (int k = 0; k < 3; ++k) { r[k] = (v[k] - T(d.p[k])) / T(sp); r[k + 3] = aa[k] / T(sr); }
    return true;
  }
};
struct GPSCost {
  V3 p, lever, sigma;
  template<typename T> bool operator()(const T *x, const T *q, T *r) const {
    T l[3] = {T(lever.x()), T(lever.y()), T(lever.z())}, v[3];
    ceres::QuaternionRotatePoint(q, l, v);
    for (int k = 0; k < 3; ++k) r[k] = (x[k] + v[k] - T(p[k])) / T(sigma[k]);
    return true;
  }
};
// window_xy (2026-11-16): GNSS constrains horizontal position only; z stays with VIO.
struct GPSCostXY {
  V3 p, lever; double sigma;
  template<typename T> bool operator()(const T *x, const T *q, T *r) const {
    T l[3] = {T(lever.x()), T(lever.y()), T(lever.z())}, v[3];
    ceres::QuaternionRotatePoint(q, l, v);
    for (int k = 0; k < 2; ++k) r[k] = (x[k] + v[k] - T(p[k])) / T(sigma);
    return true;
  }
};
struct Prior {
  Pose p; double sp, sr;
  template<typename T> bool operator()(const T *x, const T *q, T *r) const {
    T qi[4] = {T(p.q.w()), T(-p.q.x()), T(-p.q.y()), T(-p.q.z())}, error[4], aa[3];
    ceres::QuaternionProduct(qi, q, error);
    ceres::QuaternionToAngleAxis(error, aa);
    for (int k = 0; k < 3; ++k) { r[k] = (x[k] - T(p.p[k])) / T(sp); r[k + 3] = aa[k] / T(sr); }
    return true;
  }
};
struct YawCost {
  double target, sigma;
  template<typename T> bool operator()(const T *q, T *r) const {
    using std::atan2; using std::sin; using std::cos;
    const T angle = atan2(T(2) * (q[0] * q[3] + q[1] * q[2]),
                         T(1) - T(2) * (q[2] * q[2] + q[3] * q[3]));
    r[0] = atan2(sin(angle - T(target)), cos(angle - T(target))) / T(sigma);
    return true;
  }
};

// 2026-11-20: optional flat-ground tie of each window frame height to a fixed reference (window_xy only).
struct ZCost {
  double z, sigma;
  template<typename T> bool operator()(const T *x, T *r) const { r[0] = (x[2] - T(z)) / T(sigma); return true; }  // z = per-frame target
};
// 2026-11-21: one GNSS cost for x, y (GNSS) and z (VIO height). Huber only on the xy part, z stays quadratic.
struct GPSCostXYZ {
  V3 p, lever; double sigma, z, z_sigma, robust;
  template<typename T> bool operator()(const T *x, const T *q, T *r) const {
    T l[3] = {T(lever.x()), T(lever.y()), T(lever.z())}, v[3];
    ceres::QuaternionRotatePoint(q, l, v);
    for (int k = 0; k < 2; ++k) r[k] = (x[k] + v[k] - T(p[k])) / T(sigma);
    const T s = r[0] * r[0] + r[1] * r[1], c = T(robust);
    if (s > c * c) { using std::sqrt; const T n = sqrt(s), f = sqrt(T(2) * c * n - c * c) / n; r[0] *= f; r[1] *= f; }
    r[2] = (x[2] - T(z)) / T(z_sigma);
    return true;
  }
};
// 2026-11-21 (s = 0 links): IMU yaw rotation between frames (world z), roll/pitch held.
struct ImuYawCost {
  double dyaw, sigma;
  template<typename T> bool operator()(const T *qa, const T *qb, T *r) const {
    using std::cos; using std::sin;
    T rz[4] = {T(cos(dyaw / 2)), T(0), T(0), T(sin(dyaw / 2))}, pred[4], inv[4], err[4];
    ceres::QuaternionProduct(rz, qa, pred);
    inv[0] = pred[0]; inv[1] = -pred[1]; inv[2] = -pred[2]; inv[3] = -pred[3];
    ceres::QuaternionProduct(inv, qb, err);
    T aa[3]; ceres::QuaternionToAngleAxis(err, aa);
    for (int k = 0; k < 3; ++k) r[k] = aa[k] / T(sigma);
    return true;
  }
};
// 2026-11-21: IMU preintegration residual (VINS form, bias fixed, world z up, a_world = R a - g):
//   r_alpha = R_a^T (p_b - p_a - v_a dt + 1/2 g dt^2) - alpha,  r_beta = R_a^T (v_b - v_a + g dt) - beta,
//   r_gamma = Log(gamma^-1 (x) q_a^-1 (x) q_b)
struct PreintCost {
  V3 alpha, beta; Q gamma; double dt, gravity, s_alpha, s_beta, s_gamma;
  template<typename T> bool operator()(const T *pa, const T *qa, const T *va, const T *pb, const T *qb, const T *vb, T *r) const {
    const T qai[4] = {qa[0], -qa[1], -qa[2], -qa[3]};
    const T d = T(dt), g = T(gravity);
    T dp[3] = {pb[0] - pa[0] - va[0] * d, pb[1] - pa[1] - va[1] * d, pb[2] - pa[2] - va[2] * d + T(0.5) * g * d * d};
    T dv[3] = {vb[0] - va[0], vb[1] - va[1], vb[2] - va[2] + g * d};
    T bp[3], bv[3];
    ceres::QuaternionRotatePoint(qai, dp, bp); ceres::QuaternionRotatePoint(qai, dv, bv);
    for (int k = 0; k < 3; ++k) { r[k] = (bp[k] - T(alpha[k])) / T(s_alpha); r[3 + k] = (bv[k] - T(beta[k])) / T(s_beta); }
    const T gi[4] = {T(gamma.w()), T(-gamma.x()), T(-gamma.y()), T(-gamma.z())};
    T rel[4], err[4], aa[3];
    ceres::QuaternionProduct(qai, qb, rel); ceres::QuaternionProduct(gi, rel, err);
    ceres::QuaternionToAngleAxis(err, aa);
    for (int k = 0; k < 3; ++k) r[6 + k] = aa[k] / T(s_gamma);
    return true;
  }
};
// Same residual with a window bias block b = (b_g, b_a): first-order bias correction of the preintegration (VINS style),
// alpha' = alpha + J_aa (b_a - b_a0), beta' = beta + J_ba (b_a - b_a0), gamma' = gamma (x) [1, -1/2 dt (b_g - b_g0)]; b_g effect on alpha/beta neglected.
struct PreintBiasCost {
  V3 alpha, beta; Q gamma; Eigen::Matrix3d Jaa, Jba; V3 bg0, ba0; double dt, gravity, s_alpha, s_beta, s_gamma;
  template<typename T> bool operator()(const T *pa, const T *qa, const T *va, const T *pb, const T *qb, const T *vb, const T *bias, T *r) const {
    const T qai[4] = {qa[0], -qa[1], -qa[2], -qa[3]};
    const T d = T(dt), g = T(gravity);
    T dp[3] = {pb[0] - pa[0] - va[0] * d, pb[1] - pa[1] - va[1] * d, pb[2] - pa[2] - va[2] * d + T(0.5) * g * d * d};
    T dv[3] = {vb[0] - va[0], vb[1] - va[1], vb[2] - va[2] + g * d};
    T bp[3], bv[3];
    ceres::QuaternionRotatePoint(qai, dp, bp); ceres::QuaternionRotatePoint(qai, dv, bv);
    const T dba[3] = {bias[3] - T(ba0[0]), bias[4] - T(ba0[1]), bias[5] - T(ba0[2])};
    for (int k = 0; k < 3; ++k) {
      T ac = T(alpha[k]), bc = T(beta[k]);
      for (int j = 0; j < 3; ++j) { ac += T(Jaa(k, j)) * dba[j]; bc += T(Jba(k, j)) * dba[j]; }
      r[k] = (bp[k] - ac) / T(s_alpha); r[3 + k] = (bv[k] - bc) / T(s_beta);
    }
    const T dq[4] = {T(1), T(-0.5) * d * (bias[0] - T(bg0[0])), T(-0.5) * d * (bias[1] - T(bg0[1])), T(-0.5) * d * (bias[2] - T(bg0[2]))};
    const T gq[4] = {T(gamma.w()), T(gamma.x()), T(gamma.y()), T(gamma.z())};
    T gc[4]; ceres::QuaternionProduct(gq, dq, gc);
    const T gi[4] = {gc[0], -gc[1], -gc[2], -gc[3]};
    T rel[4], err[4], aa[3];
    ceres::QuaternionProduct(qai, qb, rel); ceres::QuaternionProduct(gi, rel, err);
    ceres::QuaternionToAngleAxis(err, aa);
    for (int k = 0; k < 3; ++k) r[6 + k] = aa[k] / T(s_gamma);
    return true;
  }
};
// 2026-11-21 s = 0 GNSS deadband: |e| <= d costs nothing (GNSS noise ignored), beyond d the pull grows with (|e| - d)/sigma.
struct GPSDeadbandXY {
  V3 p, lever; double sigma, deadband;
  template<typename T> bool operator()(const T *x, const T *q, T *r) const {
    T l[3] = {T(lever.x()), T(lever.y()), T(lever.z())}, v[3];
    ceres::QuaternionRotatePoint(q, l, v);
    const T ex = x[0] + v[0] - T(p[0]), ey = x[1] + v[1] - T(p[1]);
    const T n2 = ex * ex + ey * ey, d = T(deadband);
    if (n2 <= d * d) { r[0] = ex * T(0); r[1] = ey * T(0); return true; }
    using std::sqrt; const T n = sqrt(n2), f = (n - d) / (n * T(sigma));
    r[0] = ex * f; r[1] = ey * f;
    return true;
  }
};
struct BiasPrior {
  V3 bg0, ba0; double sg, sa;
  template<typename T> bool operator()(const T *b, T *r) const {
    for (int k = 0; k < 3; ++k) { r[k] = (b[k] - T(bg0[k])) / T(sg); r[3 + k] = (b[3 + k] - T(ba0[k])) / T(sa); }
    return true;
  }
};
struct VelPrior {
  V3 v0; double sigma;
  template<typename T> bool operator()(const T *v, T *r) const { for (int k = 0; k < 3; ++k) r[k] = (v[k] - T(v0[k])) / T(sigma); return true; }
};
// Constant velocity: velocity of (b->c) equals velocity of (a->b); sigma = acceleration sigma * mean dt.
struct ConstVelCost {
  double dt1, dt2, sigma;
  template<typename T> bool operator()(const T *pa, const T *pb, const T *pc, T *r) const {
    for (int k = 0; k < 3; ++k) r[k] = ((pc[k] - pb[k]) / T(dt2) - (pb[k] - pa[k]) / T(dt1)) / T(sigma);
    return true;
  }
};
struct SolveParameters {
  V3 lever;
  double translation_sigma, rotation_sigma, robust_sigma, heading_sigma, time_limit;
  int max_iterations;
  std::optional<double> map_yaw;
  bool xy_only = false;
  std::optional<double> z_ref; double z_sigma = 0; bool z_follow_vio = false; double z_raw_ref = 0; bool xyz_cost = false; double fail_acc_sigma = 1.0;
  bool preint = false; double gravity = 9.80665, preint_acc_sigma = 0.2, fail_gnss_min_sigma = 0.0;
  bool bias_opt = false; V3 bg = V3::Zero(), ba = V3::Zero(); double bg_sigma = 0.01, ba_sigma = 0.2; double fail_gnss_deadband = 0.0;
};
struct WindowSolution {
  std::array<double, 6> bias{}; bool bias_solved = false;
  std::deque<Frame> frames;
  std::uint64_t generation = 0;
  std::uint32_t epoch = 0;
  double milliseconds = 0;
  bool valid = false;
};

// The worker receives immutable-by-ownership snapshots only. It does not access
// the ROS node, publishers, heading state, live sensor buffers, or parameters.
static WindowSolution optimize_window(WindowSolution result, const SolveParameters parameters) {
  auto &frames = result.frames;
  ceres::Problem problem;
  for (auto &frame : frames) {
    problem.AddParameterBlock(frame.p.data(), 3);
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
    problem.AddParameterBlock(frame.q.data(), 4, new ceres::QuaternionManifold());
#else
    problem.AddParameterBlock(frame.q.data(), 4, new ceres::QuaternionParameterization());
#endif
  }
  // s = 0 cost = start prior + IMU preintegration + GNSS xy only (no velocity prior, no height term on s = 0 frames)
  for (auto &frame : frames) if (parameters.preint && frame.has_v) problem.AddParameterBlock(frame.v.data(), 3);
  bool use_bias = false;
  if (parameters.preint && parameters.bias_opt) {
    for (std::size_t i = 1; i < frames.size(); ++i) use_bias = use_bias || (frames[i].imu_link && frames[i].preint);
    if (use_bias) {
      result.bias = {parameters.bg.x(), parameters.bg.y(), parameters.bg.z(), parameters.ba.x(), parameters.ba.y(), parameters.ba.z()};
      problem.AddParameterBlock(result.bias.data(), 6);
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<BiasPrior, 6, 6>(new BiasPrior{parameters.bg, parameters.ba, parameters.bg_sigma, parameters.ba_sigma}), nullptr, result.bias.data());
    }
  }
  // Approximate bounded boundary, not an exact marginalized posterior.
  problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Prior, 6, 3, 4>(
      new Prior{estimate(frames.front()), .2, .05}), nullptr, frames.front().p.data(), frames.front().q.data());
  for (std::size_t i = 0; i < frames.size(); ++i) {
    auto &frame = frames[i];
    if (i && frame.imu_link && parameters.preint && frame.preint && frame.has_v && frames[i - 1].has_v && frame.pre_dt > .05) {
      // s = 0 with preintegration: VIO residual off, IMU alpha/beta/gamma on
      auto &previous = frames[i - 1];
      const double dt = frame.pre_dt, sa = parameters.preint_acc_sigma;
      if (use_bias) problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PreintBiasCost, 9, 3, 4, 3, 3, 4, 3, 6>(new PreintBiasCost{frame.pre_alpha, frame.pre_beta, frame.pre_gamma,
          frame.pre_Jaa, frame.pre_Jba, frame.pre_bg0, frame.pre_ba0, dt, parameters.gravity, std::max(.005, .5 * sa * dt * dt), std::max(.01, sa * dt), parameters.rotation_sigma * std::sqrt(dt)}),
          new ceres::HuberLoss(parameters.robust_sigma), previous.p.data(), previous.q.data(), previous.v.data(), frame.p.data(), frame.q.data(), frame.v.data(), result.bias.data());
      else
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PreintCost, 9, 3, 4, 3, 3, 4, 3>(new PreintCost{frame.pre_alpha, frame.pre_beta, frame.pre_gamma, dt,
          parameters.gravity, std::max(.005, .5 * sa * dt * dt), std::max(.01, sa * dt), parameters.rotation_sigma * std::sqrt(dt)}),
          new ceres::HuberLoss(parameters.robust_sigma), previous.p.data(), previous.q.data(), previous.v.data(), frame.p.data(), frame.q.data(), frame.v.data());
    } else if (i && frame.imu_link) {  // s = 0: VIO residual off, IMU yaw + constant velocity on
      auto &previous = frames[i - 1];
      const double dt = std::max(.01, frame.dt);
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ImuYawCost, 3, 4, 4>(new ImuYawCost{frame.dyaw, parameters.rotation_sigma * std::sqrt(dt)}),
          new ceres::HuberLoss(parameters.robust_sigma), previous.q.data(), frame.q.data());
      if (i >= 2) {
        auto &before = frames[i - 2];
        const double dt1 = std::max(.01, previous.dt);
        problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ConstVelCost, 3, 3, 3, 3>(new ConstVelCost{dt1, dt,
            parameters.fail_acc_sigma * 0.5 * (dt1 + dt)}), nullptr, before.p.data(), previous.p.data(), frame.p.data());
      }
    } else if (i) {  // s = 1: VIO residual on, no IMU term
      auto &previous = frames[i - 1];
      const double dt = std::max(.01, frame.dt);
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Relative, 6, 3, 4, 3, 4>(new Relative{
          frame.delta, parameters.translation_sigma * std::sqrt(dt), parameters.rotation_sigma * std::sqrt(dt)}),
          new ceres::HuberLoss(parameters.robust_sigma), previous.p.data(), previous.q.data(), frame.p.data(), frame.q.data());
    }
    const bool s0 = parameters.preint && frame.imu_link;
    const bool z_on = !s0 && parameters.z_ref && parameters.z_sigma > 0;
    const double z_target = z_on ? *parameters.z_ref + (parameters.z_follow_vio ? frame.raw.p.z() - parameters.z_raw_ref : 0.0) : 0.0;
    if (frame.gps && parameters.xy_only && parameters.xyz_cost && z_on) {
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<GPSCostXYZ, 3, 3, 4>(new GPSCostXYZ{frame.gps->p, parameters.lever,
          frame.gps->sigma.head<2>().maxCoeff(), z_target, parameters.z_sigma, parameters.robust_sigma}), nullptr, frame.p.data(), frame.q.data());
    } else {
    if (frame.gps && parameters.xy_only && s0 && parameters.fail_gnss_deadband > 0) problem.AddResidualBlock(new ceres::AutoDiffCostFunction<GPSDeadbandXY, 2, 3, 4>(
        new GPSDeadbandXY{frame.gps->p, parameters.lever, std::max(parameters.fail_gnss_min_sigma, frame.gps->sigma.head<2>().maxCoeff()), parameters.fail_gnss_deadband}),
        nullptr, frame.p.data(), frame.q.data());
    else if (frame.gps && parameters.xy_only) problem.AddResidualBlock(new ceres::AutoDiffCostFunction<GPSCostXY, 2, 3, 4>(
        new GPSCostXY{frame.gps->p, parameters.lever, s0 ? std::max(parameters.fail_gnss_min_sigma, frame.gps->sigma.head<2>().maxCoeff()) : frame.gps->sigma.head<2>().maxCoeff()}),
        new ceres::HuberLoss(parameters.robust_sigma), frame.p.data(), frame.q.data());
    else if (frame.gps) problem.AddResidualBlock(new ceres::AutoDiffCostFunction<GPSCost, 3, 3, 4>(
        new GPSCost{frame.gps->p, parameters.lever, frame.gps->sigma}), new ceres::HuberLoss(parameters.robust_sigma),
        frame.p.data(), frame.q.data());
    if (z_on) problem.AddResidualBlock(new ceres::AutoDiffCostFunction<ZCost, 1, 3>(
        new ZCost{*parameters.z_ref + (parameters.z_follow_vio ? frame.raw.p.z() - parameters.z_raw_ref : 0.0), parameters.z_sigma}), nullptr, frame.p.data());
    }
    if (parameters.map_yaw && !frame.imu_link) problem.AddResidualBlock(new ceres::AutoDiffCostFunction<YawCost, 1, 4>(
        new YawCost{wrap(*parameters.map_yaw + yaw(frame.local.q)), parameters.heading_sigma}),
        new ceres::HuberLoss(parameters.robust_sigma), frame.q.data());
  }
  ceres::Solver::Options options;
  options.max_num_iterations = parameters.max_iterations;
  options.max_solver_time_in_seconds = parameters.time_limit; options.num_threads = 1;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
  const auto began = std::chrono::steady_clock::now();
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  result.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count();
  result.valid = summary.IsSolutionUsable();
  result.bias_solved = use_bias && result.valid;
  for (const auto &frame : frames) result.valid = result.valid && finite_pose(estimate(frame));
  return result;
}

class Fusion : public rclcpp::Node {
 public:
  Fusion() : Node("fusion") {
    frame_id_ = parameter<std::string>("frame_id", "fusion_map");
    local_id_ = parameter<std::string>("local_frame_id", "fusion_odom");
    raw_local_id_ = parameter<std::string>("raw_local_frame_id", "fusion_vio_odom");
    body_id_ = parameter<std::string>("body_frame_id", "oak_imu_frame");
    const std::vector<std::pair<std::string, double>> defaults = {
      {"publish_hz", 20}, {"window_s", 10}, {"keyframe_hz", 5}, {"solve_hz", 2},
      {"solver_time_s", .05}, {"vio_translation_sigma_per_sqrt_s", .08},
      {"vio_rotation_sigma_per_sqrt_s", .02}, {"gps_horizontal_sigma_m", .02},
      {"gps_vertical_sigma_m", .05}, {"gps_nonfixed_sigma_m", 1.5},
      {"gps_max_horizontal_sigma_m", 20}, {"robust_loss_sigma", 3},
      {"gps_max_speed_mps", 5}, {"gps_jump_margin_m", .5}, {"gps_max_age_s", 1},
      {"gps_reacquire_s", 2}, {"gps_reacquire_agreement_m", .5}, {"quality_max_age_s", .5},
      {"vio_max_speed_mps", 5}, {"vio_max_rotation_rate_rps", 3},
      {"vio_jump_margin_m", .15}, {"vio_stale_s", 2},
      {"restart_disagreement_m", 3}, {"restart_persistence_s", 3}, {"restart_cooldown_s", 15},
      {"alignment_min_span_m", 2}, {"alignment_max_rmse_m", .5},
      {"alignment_heading_sigma_rad", .15}, {"windowxy_sigma_floor_m", .5}, {"windowxy_mag_max_spread_deg", 3}, {"windowxy_mag_min_stationary_s", 1.0}, {"windowxy_unknown_sigma_m", 10}, {"windowxy_pair_max_sigma_m", 3}, {"windowxy_pair_spacing_m", .5}, {"windowxy_min_span_m", 5}, {"windowxy_max_yaw_sigma_deg", 3}, {"windowxy_max_nrms", 3}, {"windowxy_decorrelation_m", 5}, {"gnss_velocity_max_age_s", .5},
      {"heading_reset_vio_only_s", 1.0}, {"heading_reset_stationary_s", .5},
      {"heading_reset_max_speed_mps", .1}, {"heading_reset_max_rotation_rps", .15},
      {"vio_failure_window_s", 1.0}, {"vio_health_timeout_s", 1.0}, {"vio_recovery_hold_s", 1.0}
    };
    for (const auto &entry : defaults) {
      const double value = parameter<double>(entry.first, entry.second);
      if (!std::isfinite(value) || value <= 0.0) throw std::runtime_error("Positive finite parameter required: " + entry.first);
    }
    parameter<int>("max_iterations", 10);
    parameter<int>("max_restarts", 0);  // Compatibility only; no service client or restart action exists.
    parameter<int>("path_max_points", 2000);
    parameter<int>("windowxy_min_pairs", 10);
    parameter<int>("windowxy_mag_min_samples", 20);
    declare_parameter<double>("windowxy_mag_declination_deg", -8.5);  // Seoul ~ -8.5 (west); may be negative
    parameter<std::string>("windowxy_initial_yaw", "gnss");
    vio_guard_ = declare_parameter<bool>("vio_guard", false);
    guard_max_age_s_ = declare_parameter<double>("vio_guard_max_age_s", 1.5);  // replay: stamp latency up to 0.6 s + 0.45 s bursts
    guard_window_s_ = declare_parameter<double>("vio_guard_window_s", 2.);
    guard_ratio_ = declare_parameter<double>("vio_guard_imu_ratio", 3.);
    guard_margin_ = declare_parameter<double>("vio_guard_margin_mps", .5);
    guard_hold_s_ = declare_parameter<double>("vio_guard_hold_s", .5);
    guard_max_speed_ = declare_parameter<double>("vio_guard_max_speed_mps", 2.);  // gnss: GNSS/VIO pair fit | mag: ZED magnetometer while stationary | mag_gnss: mag prior, then pair fit refines yaw before fusing
    declare_parameter<double>("windowxy_mag_prior_sigma_deg", 8.0);
    gate_on_ = declare_parameter<bool>("gnss_gate", false);
    gate_w_ = declare_parameter<double>("gnss_gate_window_s", 10.);
    gate_thr_ = declare_parameter<double>("gnss_gate_max_mismatch_m", 2.);
    gate_clear_s_ = declare_parameter<double>("gnss_gate_clear_s", 3.);
    gate_max_h_ = declare_parameter<double>("gnss_gate_max_hacc_m", 8.);
    gate_gap_s_ = declare_parameter<double>("gnss_gate_gap_s", 3.);
    gate_ramp_s_ = declare_parameter<double>("gnss_gate_ramp_s", 30.);
    gate_long_w_ = declare_parameter<double>("gnss_gate_long_window_s", 0.0);  // >0: second, longer consistency window
    gate_long_thr_ = declare_parameter<double>("gnss_gate_long_max_mismatch_m", 4.0);
    gate_long_ratio_ = declare_parameter<double>("gnss_gate_long_mismatch_ratio", 0.0);  // >0: long threshold = max(long_max_mismatch, ratio * VIO travel)
    stale_keep_delta_ = declare_parameter<bool>("vio_stale_keep_delta", false);  // true: late-arriving continuous VIO keeps its delta (no re-anchor)
    declare_parameter<double>("vio_stale_keep_max_gap_s", 1.0);  // header gap allowed for that
    gate_long_after_gap_s_ = declare_parameter<double>("gnss_gate_long_suppress_after_gap_s", 0.0);  // >0: long window off for this long after a GNSS gap (re-acquisition)
    gate_long_length_only_ = declare_parameter<bool>("gnss_gate_long_length_only", false);  // true: long window compares travelled length only (yaw-error independent)
    gate_ratio_ = declare_parameter<double>("gnss_gate_mismatch_ratio", 0.0);  // >0: short threshold = clamp(ratio * VIO travel, min, max_mismatch)
    gate_min_thr_ = declare_parameter<double>("gnss_gate_min_mismatch_m", 1.5);  // 0 = rejoin at full pull
    hold_until_aligned_ = declare_parameter<bool>("windowxy_hold_output_until_aligned", true);
    require_rtk_fixed_ = declare_parameter<bool>("windowxy_require_rtk_fixed", false);
    yaw_hold_sigma_deg_ = declare_parameter<double>("windowxy_yaw_hold_sigma_deg", 0.0);  // >0: after alignment tie every frame's yaw to (reference + VIO yaw); whole-window sigma
    z_fix_sigma_m_ = declare_parameter<double>("windowxy_z_fix_sigma_m", 0.0);
    z_follow_vio_ = declare_parameter<bool>("windowxy_z_follow_vio", false);
    gps_xyz_cost_ = declare_parameter<bool>("windowxy_gps_xyz_cost", false);
    fail_opt_ = declare_parameter<bool>("windowxy_fail_optimize", false);  // VIO failure: keep window optimization with s = 0 links
    fail_acc_sigma_ = declare_parameter<double>("windowxy_fail_acc_sigma", 1.0);
    fail_preint_ = declare_parameter<bool>("windowxy_fail_preint", false);          // s = 0: VINS midpoint alpha/beta/gamma (needs bridge_gyro_topic with accel)
    preint_acc_sigma_ = declare_parameter<double>("windowxy_fail_preint_acc_sigma", 0.2);
    fail_preint_ = fail_preint_ && fail_opt_;
    fail_smooth_s_ = declare_parameter<double>("windowxy_fail_output_smooth_s", 0.0);
    fail_gate_ = declare_parameter<bool>("windowxy_fail_gate", false);
    bias_opt_ = declare_parameter<bool>("windowxy_fail_bias_opt", false);
    fail_deadband_ = declare_parameter<double>("windowxy_fail_gnss_deadband_m", 0.0);
    fail_out_cv_ = declare_parameter<bool>("windowxy_fail_output_cv", false);  // s = 0 output between solves: gyro + window-mean velocity  // s = 0: ignore GNSS xy differences below this, pull beyond (0 = off)            // s = 0: solve IMU biases in the window (prior = estimate at bridge start)
    bias_bg_sigma_ = declare_parameter<double>("windowxy_fail_bg_sigma", 0.01);
    bias_ba_sigma_ = declare_parameter<double>("windowxy_fail_ba_sigma", 0.2);  // s = 0: same GNSS gate, IMU-propagated motion as reference      // spread each s = 0 solve correction over this time (0 = jump)
    fail_gnss_min_sigma_ = declare_parameter<double>("windowxy_fail_gnss_min_sigma", 0.0);  // s = 0 frames: GNSS xy sigma floor (0 = same as s = 1)
    keep_pairs_on_solution_change_ = declare_parameter<bool>("windowxy_keep_pairs_on_solution_change", false);
    // 2026-11-20 simple mode: GNSS accuracy = GNSS/VIO displacement error over a window (no receiver hAcc, no other gates).
    rollback_s_ = declare_parameter<double>("windowxy_gap_rollback_s", 0.0);       // >0: when GNSS stops for gap_trigger_s, undo the map correction of the last rollback_s before the gap
    rollback_trigger_s_ = declare_parameter<double>("windowxy_gap_rollback_trigger_s", 10.0);
    long_clear_on_short_ = declare_parameter<bool>("gnss_gate_long_clear_on_short_block", false);  // a jump caught by the short window restarts the long-window history
    hacc_rise_ = declare_parameter<bool>("windowxy_hacc_rise_weight", false);      // weaken GNSS when hAcc rises above its recent (60 s) minimum
    simple_mode_ = declare_parameter<bool>("windowxy_simple_mode", false);
    simple_w_ = declare_parameter<double>("windowxy_simple_window_s", 10.0);       // comparison window
    simple_max_err_ = declare_parameter<double>("windowxy_simple_max_err_m", 2.0); // above: reject the fix
    simple_floor_ = declare_parameter<double>("windowxy_simple_floor_m", 0.5);     // sigma = max(floor, error)
    simple_outlier_k_ = declare_parameter<double>("windowxy_simple_outlier_k", 3.0); // alignment: drop pairs with residual > k * RMS (and > floor)  // true: do not restart alignment pairs when GNSS solution type changes  // true: z target = height at alignment + VIO raw height change since alignment (VIO z as-is)  // >0: after alignment tie every window frame z to the height at alignment (flat ground)
    yaw_hold_follow_s_ = declare_parameter<double>("windowxy_yaw_hold_follow_s", 120.0);  // reference follows the solved map yaw with this time constant
    sigma_cap_m_ = declare_parameter<double>("windowxy_sigma_cap_m", 0.0);  // >0: cap horizontal GNSS sigma used as weight
    min_solution_ = declare_parameter<int>("windowxy_min_solution_type", 0);  // >0: skip fixes whose GnssQuality solution_type is below (3 = DGNSS, 5 = RTK_FIXED)
    yaw_sigma_from_residual_ = declare_parameter<bool>("windowxy_yaw_sigma_from_residual", false);  // yaw sigma from fit residual, not receiver hAcc
    pair_reset_gap_s_ = declare_parameter<double>("windowxy_pair_reset_gap_s", 0.0);  // >0: GNSS position gap longer than this restarts alignment pairs
    still_max_move_ = declare_parameter<double>("gnss_gate_still_max_move_m", 1.0);  // <=0 disables
    still_w_ = declare_parameter<double>("gnss_gate_still_window_s", 10.);
    anchor_on_align_ = declare_parameter<bool>("windowxy_anchor_on_align", true);
    vio_failure_threshold_ = parameter<int>("vio_failure_threshold", 3);
    vio_health_required_ = parameter<bool>("vio_health_required", true);
    if (vio_failure_threshold_ < 1) throw std::runtime_error("vio_failure_threshold must be at least 1");
    if (parameter<bool>("auto_restart", false)) throw std::runtime_error("auto_restart is prohibited; modules are managed independently");
    parameter<bool>("clear_gps_on_failure", true);
    parameter<bool>("alignment_require_rtk_fixed", true);
    parameter<bool>("use_reported_gps_covariance", true);
    antenna_confirmed_ = parameter<bool>("antenna_offset_confirmed", false);
    if (get("window_s") * get("keyframe_hz") > 500 || integer("max_iterations") < 1 || integer("path_max_points") < 2)
      throw std::runtime_error("Invalid window or integer limit");
    const auto lever = parameter<std::vector<double>>("antenna_in_imu", {0, 0, 0});
    if (lever.size() != 3 || !finite_vector(lever)) throw std::runtime_error("antenna_in_imu must be three finite metres");
    lever_ = V3(lever[0], lever[1], lever[2]);
    configure_gnss_drift();
    datum_mode_ = parameter<std::string>("datum_mode", "first_fix");
    const auto datum = parameter<std::vector<double>>("datum", {});
    if (!datum.empty()) {
      if (datum.size() != 3 || !finite_vector(datum) || std::abs(datum[0]) > 90 || std::abs(datum[1]) > 180)
        throw std::runtime_error("datum must be [latitude_deg,longitude_deg,altitude_m]");
      initialize_datum(datum[0], datum[1], datum[2]);
      datum_mode_ = "explicit";
    } else if (datum_mode_ != "first_fix") throw std::runtime_error("Explicit datum_mode requires a three-value datum");
    configure_heading();
    configure_public_output();
    odom_pub_ = create_publisher<Odom>("/fusion/odometry", 20);
    global_pub_ = create_publisher<Odom>("/fusion/global_odometry", 20);
    local_pub_ = create_publisher<Odom>("/fusion/local_odometry", 20);
    raw_pub_ = create_publisher<Odom>("/fusion/raw_vio_aligned", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/fusion/path", 5);
    window_pub_ = create_publisher<nav_msgs::msg::Path>("/fusion/optimized_window", 5);
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/fusion/status", 20);
    auto sensor_qos = rclcpp::SensorDataQoS();
    vio_sub_ = create_subscription<Odom>(parameter<std::string>("vio_topic", "/basalt/odom"), sensor_qos,
        [this](Odom::ConstSharedPtr m) { on_vio(*m); });
    gps_sub_ = create_subscription<Fix>(parameter<std::string>("gps_topic", "/gps/fix"), sensor_qos,
        [this](Fix::ConstSharedPtr m) { on_gps(*m); });
    quality_sub_ = create_subscription<Quality>(parameter<std::string>("quality_topic", "/gps/quality"), sensor_qos,
        [this](Quality::ConstSharedPtr m) { on_quality(*m); });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(parameter<std::string>("imu_topic", "/zed/zed_node/imu/data_raw"), sensor_qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          const V3 gyro(m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z);
          const V3 acceleration(m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z);
          if (!heading_->addImu(stamp(m->header.stamp), gyro, acceleration, now().seconds())) ++rejected_imu_;
          magnetic_heading_->addImu(stamp(m->header.stamp), gyro, acceleration, now().seconds());
          if (window_xy_ && acceleration.allFinite()) wxy_acc_ = wxy_acc_.isZero() ? acceleration : V3(0.9 * wxy_acc_ + 0.1 * acceleration);
          if (vio_guard_) guard_imu(stamp(m->header.stamp), *m, gyro, acceleration);
        });
    // 2026-11-21: bridge / s = 0 yaw rate from the OAK IMU gyro (the IMU Basalt uses; body frame = fused pose frame).
    // ZED gyro world-z disagreed with VIO yaw by ~1.7x on vio13. Empty topic = old ZED path.
    bridge_gyro_topic_ = declare_parameter<std::string>("bridge_gyro_topic", "");
    if (!bridge_gyro_topic_.empty())
      bridge_gyro_sub_ = create_subscription<sensor_msgs::msg::Imu>(bridge_gyro_topic_, sensor_qos,
          [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { on_bridge_gyro(*m); });
    mag_sub_ = create_subscription<sensor_msgs::msg::MagneticField>(parameter<std::string>("mag_topic", "/zed/zed_node/imu/mag"), sensor_qos,
        [this](sensor_msgs::msg::MagneticField::ConstSharedPtr m) {
          mag_seen_ = true;
          if (!heading_->addMag(stamp(m->header.stamp), V3(m->magnetic_field.x, m->magnetic_field.y, m->magnetic_field.z), now().seconds())) ++rejected_mag_;
          magnetic_heading_->addMag(stamp(m->header.stamp),
              V3(m->magnetic_field.x, m->magnetic_field.y, m->magnetic_field.z), now().seconds());
          if (window_xy_) windowxy_mag(stamp(m->header.stamp), V3(m->magnetic_field.x, m->magnetic_field.y, m->magnetic_field.z));
        });
    signal_sub_ = create_subscription<SignalQuality>(parameter<std::string>("signal_quality_topic", "/gps/signal_quality"), sensor_qos,
        [this](SignalQuality::ConstSharedPtr m) {
          signals_.push_back(*m);
          while (signals_.size() > 8) signals_.pop_front();
          complete_pending_fixes(false);
        });
    const auto velocity_topic = parameter<std::string>("gnss_velocity_topic", "");
    if (!velocity_topic.empty()) velocity_sub_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
        velocity_topic, sensor_qos, [this](geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr m) { on_velocity(*m); });
    health_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(parameter<std::string>("vio_health_topic", "/basalt/health"),
        rclcpp::QoS(10).reliable(), [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) { on_vio_health(*m); });
    epoch_sub_ = create_subscription<std_msgs::msg::UInt32>("/fusion/vio_epoch", rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::UInt32::ConstSharedPtr m) { on_epoch(m->data); });
    heading_reset_service_ = create_service<std_srvs::srv::Trigger>("/fusion/reset_heading_from_magnetometer",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          reset_heading_from_magnetometer(*response);
        });
    publish_timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / get("publish_hz"))),
        [this]() { publish_tick(); });
    solve_timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / get("solve_hz"))),
        [this]() { solve(); });
    last_reason_ = "Waiting for independent sensor modules; no restart requests will be sent";
  }
  ~Fusion() override { if (pending_solve_.valid()) pending_solve_.wait(); }

 private:
  std::deque<Frame> frames_;
  std::deque<GPS> gps_;
  std::deque<GPS> align_gps_;
  struct WxyPair { Eigen::Vector2d l, g; double s; };
  std::deque<WxyPair> windowxy_pairs_;
  V3 wxy_acc_ = V3::Zero();                       // low-passed ZED accel (gravity) for magnetometer tilt compensation
  std::deque<std::pair<double, double>> wxy_mag_phi_;  // (stamp, north direction CCW from ZED x, rad) while stationary
  std::string windowxy_align_source_ = "none";
  bool wxy_mag_done_ = false;                      // mag_gnss: magnetometer prior taken (display only, GNSS not fused yet)
  double wxy_mag_psi_ = 0;                         // magnetometer L->ENU yaw (rad)
  int wxy_last_solution_ = -1, wxy_pair_resets_ = 0;
  double wxy_gnss_only_yaw_deg_ = std::numeric_limits<double>::quiet_NaN(), wxy_gnss_only_sigma_deg_ = std::numeric_limits<double>::quiet_NaN();
  std::string wxy_mag_prior_state_ = "-";
  // 2026-11-17 VIO guard (IMU 비교 발산 판정) + IMU/GNSS bridge while VIO failed.
  bool vio_guard_ = false;
  double guard_max_age_s_ = .5, guard_window_s_ = 2., guard_ratio_ = 3., guard_margin_ = .5, guard_hold_s_ = .5, guard_max_speed_ = 2.;
  std::deque<std::pair<double, V3>> guard_raw_, guard_vel_, guard_imu_;
  V3 guard_imu_cum_ = V3::Zero(); double guard_imu_t_ = -1, guard_g_ = 9.80665, guard_yaw_rate_ = 0, guard_yaw_rate_t_ = -1;
  double guard_cand_since_ = -1, guard_last_bad_ = -1, guard_last_dvv_ = 0, guard_last_dvi_ = 0, guard_last_speed_ = 0;
  std::string guard_reason_; std::uint64_t guard_events_ = 0;
  bool fail_preint_ = false; double preint_acc_sigma_ = 0.2, grav_ = 9.80665; V3 bg_ = V3::Zero(), ba_ = V3::Zero(); std::uint64_t bias_updates_ = 0, preint_samples_ = 0;
  double imu_last_t_ = -1; V3 imu_last_w_ = V3::Zero(), imu_last_a_ = V3::Zero(), imu_wsum_ = V3::Zero(); int imu_wn_ = 0;
  std::deque<std::pair<double, V3>> imu_acc_hist_, bias_p_hist_; std::deque<std::pair<double, Q>> bias_q_hist_;
  V3 pre_alpha_ = V3::Zero(), pre_beta_ = V3::Zero(); Q pre_gamma_ = Q::Identity(); double pre_dt_ = 0;
  Eigen::Matrix3d pre_Jaa_ = Eigen::Matrix3d::Zero(), pre_Jba_ = Eigen::Matrix3d::Zero(); V3 pre_bg0_ = V3::Zero(), pre_ba0_ = V3::Zero();
  V3 bias_prior_bg_ = V3::Zero(), bias_prior_ba_ = V3::Zero();
  double fail_deadband_ = 0.0; bool fail_out_cv_ = false;
  bool bias_opt_ = false; double bias_bg_sigma_ = 0.01, bias_ba_sigma_ = 0.2; std::uint64_t bias_solves_ = 0;
  bool fail_gate_ = false, gate_ref_imu_ = false; double fail_smooth_s_ = 0.0, fail_gnss_min_sigma_ = 0.0; V3 out_off_p_ = V3::Zero(); Q out_off_q_ = Q::Identity();
  std::string bridge_gyro_topic_; rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr bridge_gyro_sub_; std::uint64_t bridge_gyro_msgs_ = 0;
  struct GoodSample { double t; V3 p; Q q; };
  std::deque<GoodSample> guard_good_;
  // GNSS gate (2026-11-18): drop fixes whose W-s displacement disagrees with VIO; rejoin after a gap only once consistent.
  bool gate_on_ = false, gate_blocked_ = false; double gate_w_ = 10, gate_thr_ = 2, gate_clear_s_ = 3, gate_max_h_ = 8, gate_gap_s_ = 3;
  double gate_last_fix_t_ = -1, gate_clean_since_ = -1, gate_blocked_since_ = -1, gate_last_mismatch_ = std::numeric_limits<double>::quiet_NaN();
  std::uint64_t gate_rejected_ = 0, gate_blocks_ = 0; std::string gate_reason_ = "none";
  struct GateSample { double t; Eigen::Vector2d g, l; };
  // Rejoin ramp: on unblock the GNSS target starts at the current fused position and slides to the GNSS fix over gate_ramp_s_.
  double gate_ramp_s_ = 30., gate_unblock_t_ = -1; bool gate_ramp_pending_ = false; Eigen::Vector2d gate_ramp_off_ = Eigen::Vector2d::Zero();
  std::uint64_t gate_ramps_ = 0;
  // window_xy: no pose output before alignment; on magnetometer alignment the vehicle is placed at the current GNSS fix.
  // Stationary check: while VIO says the vehicle is still, GNSS (2 s mean vs 2 s mean, still_w_ apart) must not move more than still_max_move_.
  double still_max_move_ = 1.0, still_w_ = 10., still_last_move_ = std::numeric_limits<double>::quiet_NaN();
  bool require_rtk_fixed_ = false; long rtk_skipped_ = 0;
  int min_solution_ = 0; long sol_skipped_ = 0; double sigma_cap_m_ = 0.0;
  double z_fix_sigma_m_ = 0.0; std::optional<double> z_fix_ref_; bool z_follow_vio_ = false; bool gps_xyz_cost_ = false; std::uint64_t fail_frames_ = 0, fail_solves_ = 0; bool fail_opt_ = false; double fail_acc_sigma_ = 1.0, yaw_int_ = 0.0, yaw_int_t_ = -1.0, fail_frame_yaw_ = 0.0; bool keep_pairs_on_solution_change_ = false;
  double rollback_s_ = 0, rollback_trigger_s_ = 10, rollback_done_for_ = -1, wxy_hacc_factor_ = 1.0; bool long_clear_on_short_ = false, hacc_rise_ = false; int rollbacks_ = 0;
  std::deque<std::pair<double, Pose>> map_hist_; std::deque<std::pair<double, double>> hacc_hist_;
  bool simple_mode_ = false; double simple_w_ = 10, simple_max_err_ = 2, simple_floor_ = .5, simple_outlier_k_ = 3, simple_last_t_ = -1, simple_last_err_ = std::numeric_limits<double>::quiet_NaN();
  struct SimpleSample { double t; Eigen::Vector2d g, l; }; std::deque<SimpleSample> simple_hist_;
  int simple_rejected_ = 0, simple_noref_ = 0, simple_outliers_ = 0; double z_raw_ref_ = 0.0;
  double yaw_hold_sigma_deg_ = 0.0, yaw_hold_follow_s_ = 120.0, yaw_hold_last_t_ = -1.0; std::optional<double> yaw_hold_ref_;
  bool yaw_sigma_from_residual_ = false; double pair_reset_gap_s_ = 0.0, wxy_last_fix_t_ = -1.0; int wxy_gap_resets_ = 0;
  bool hold_until_aligned_ = true, anchor_on_align_ = true; double anchor_shift_m_ = std::numeric_limits<double>::quiet_NaN();
  std::deque<GateSample> gate_hist_, gate_long_hist_;
  double gate_ratio_ = 0.0, gate_min_thr_ = 1.5, gate_last_travel_ = 0.0, gate_eff_thr_ = std::numeric_limits<double>::quiet_NaN();
  double gate_long_ratio_ = 0.0, gate_long_travel_ = 0.0; bool gate_long_length_only_ = false;
  double gate_long_after_gap_s_ = 0.0, gate_last_gap_t_ = -1.0;
  bool stale_keep_delta_ = false; std::uint64_t late_vio_kept_ = 0;
  double gate_long_w_ = 0.0, gate_long_thr_ = 4.0, gate_long_mismatch_ = std::numeric_limits<double>::quiet_NaN();
  bool bridge_active_ = false; double bridge_t_ = -1, bridge_gps_t_ = -1, bridge_started_ = -1;
  V3 bridge_p_ = V3::Zero(), bridge_v_ = V3::Zero(); Q bridge_q_ = Q::Identity(); std::uint64_t bridge_gps_updates_ = 0, bridge_events_ = 0;
  double windowxy_mag_spread_deg_ = std::numeric_limits<double>::quiet_NaN();
  double windowxy_last_pair_travel_ = -1e9, windowxy_last_pair_t_ = -1e9, windowxy_last_sigma_ = std::numeric_limits<double>::quiet_NaN();
  double windowxy_sigma_yaw_deg_ = std::numeric_limits<double>::quiet_NaN(), windowxy_span_m_ = 0, windowxy_nrms_ = std::numeric_limits<double>::quiet_NaN();
  double windowxy_rmse_m_ = std::numeric_limits<double>::quiet_NaN(), windowxy_fit_yaw_deg_ = std::numeric_limits<double>::quiet_NaN(), windowxy_aligned_t_ = -1;  // window_xy: basic-checked fixes used only for VIO/GNSS alignment
  std::optional<double> windowxy_target_yaw_;  // window_xy: slow re-alignment target (map yaw)
  double windowxy_yaw_applied_deg_ = 0;
  std::deque<std::pair<Pose, GPS>> alignment_;
  // GNSS drift correction (gnss_fusion_mode: drift_correction).
  bool window_xy_ = false;  // window_xy: GNSS xy residual in Ceres after VIO-referenced alignment, adaptive sigma
  bool drift_mode_ = false, drift_settled_ = false, drift_following_ = false, gnss_position_fallback_ = true;
  nomad_localization::GnssWeighting weighting_;
  nomad_localization::DriftCorrector drift_;
  std::optional<nomad_localization::MapXyYaw> drift_target_;
  nomad_localization::DriftFit drift_last_fit_;
  nomad_localization::WeightResult drift_last_weight_;
  std::deque<SignalQuality> signals_;
  std::deque<std::pair<double, std::pair<Eigen::Vector2d, Eigen::Vector2d>>> drift_history_;  // t, (gnss, vio antenna) ENU xy
  std::deque<Eigen::Vector2d> stationary_gnss_;
  double drift_travelled_ = 0, drift_stationary_start_ = -1, drift_offset_m_ = 0, drift_innovation_gate_m_ = 5.0, drift_last_innovation_m_ = 0;
  std::uint64_t drift_pairs_added_ = 0, drift_rejected_fixes_ = 0, drift_blocked_fits_ = 0;
  rclcpp::Subscription<SignalQuality>::SharedPtr signal_sub_;
  struct PendingFix { GPS measurement; Fix message; double received; };
  std::deque<PendingFix> pending_fixes_;
  std::optional<GPS> last_gps_sample_;
  std::unique_ptr<HeadingEstimator> heading_;
  // Receives only real ZED IMU/MAG observations. Healthy VIO seeds must never
  // overwrite the independent magnetic observation used by a manual reset.
  std::unique_ptr<HeadingEstimator> magnetic_heading_;
  std::unique_ptr<nomad_localization::PublicOutputAdapter> public_adapter_;
  nomad_localization::PublicOutputConfig public_config_;
  Pose last_public_pose_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> public_tf_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> public_static_tf_;
  bool public_frame_contract_valid_ = false;
  HeadingConfig heading_config_;
  Quality quality_;
  double quality_t_ = -1, last_gps_input_ = -1, last_vio_ = -1, last_velocity_ = -1;
  double candidate_t_ = -1, reacquire_since_ = -1, last_alignment_ = -1;
  V3 candidate_ = V3::Zero(), lever_ = V3::Zero(), ecef_origin_ = V3::Zero(), velocity_ = V3::Zero();
  Eigen::Matrix3d enu_ = Eigen::Matrix3d::Identity();
  Pose local_, map_local_, output_from_global_, last_raw_, raw_local_;
  nomad_localization::FrozenVioFrame viewer_vio_frame_;
  Pose viewer_gnss_pose_;
  bool viewer_vio_needs_anchor_ = true, viewer_gnss_finite_ = false;
  double viewer_gnss_t_ = -1., vio_only_since_ = -1., stationary_since_ = -1.;
  bool datum_initialized_ = false, global_translation_initialized_ = false;
  bool have_position_ = false, have_raw_ = false, gps_available_ = false, gps_suspect_ = false;
  bool heading_initialized_ = false, motion_heading_valid_ = false, antenna_confirmed_ = false, mag_seen_ = false;
  bool provisional_heading_initialized_ = false;
  bool position_valid_ = false, orientation_valid_ = false, global_position_valid_ = false, global_heading_valid_ = false;
  std::optional<double> motion_map_yaw_;
  std::uint32_t external_epoch_ = 0, epoch_ = 0;
  std::uint64_t accepted_vio_ = 0, accepted_gps_ = 0, rejected_vio_ = 0, rejected_gps_ = 0, rejected_mag_ = 0, rejected_imu_ = 0;
  std::uint64_t solves_ = 0, cleared_gps_ = 0, reanchors_ = 0;
  std::uint64_t heading_reset_count_ = 0;
  std::string heading_reset_last_result_ = "NOT_REQUESTED";
  std::future<WindowSolution> pending_solve_;
  std::uint64_t generation_ = 0, observation_version_ = 0, last_submitted_version_ = 0, discarded_solves_ = 0;
  double disagreement_ = 0, solve_ms_ = 0;
  std::string frame_id_, local_id_, raw_local_id_, body_id_, datum_mode_, state_ = "WAITING", source_ = "NONE", last_reason_, heading_reason_;
  nav_msgs::msg::Path path_;
  rclcpp::Publisher<Odom>::SharedPtr odom_pub_, global_pub_, local_pub_, raw_pub_;
  rclcpp::Publisher<Odom>::SharedPtr public_odom_pub_;
  rclcpp::Publisher<ModuleStatus>::SharedPtr public_status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_, window_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::Subscription<Odom>::SharedPtr vio_sub_;
  rclcpp::Subscription<Fix>::SharedPtr gps_sub_;
  rclcpp::Subscription<Quality>::SharedPtr quality_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::MagneticField>::SharedPtr mag_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velocity_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr epoch_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr health_sub_;
  // VIO health (/basalt/health): failure counts are cumulative per VIO process.
  std::deque<std::pair<double, std::uint64_t>> vio_failure_history_;
  double last_vio_health_ = -1, vio_failed_since_ = -1, vio_failure_clear_since_ = -1;
  bool vio_output_finite_ = true, vio_failed_ = false, vio_health_required_ = true;
  int vio_failure_threshold_ = 3;
  std::uint64_t vio_failure_events_ = 0, vio_failures_total_ = 0;
  std::string vio_failure_reason_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr heading_reset_service_;
  rclcpp::TimerBase::SharedPtr publish_timer_, solve_timer_;
  template<typename T> T parameter(const std::string &name, T value) { return declare_parameter<T>(name, value); }
  double get(const std::string &name) const { return get_parameter(name).as_double(); }
  std::int64_t integer(const std::string &name) const { return get_parameter(name).as_int(); }
  static bool finite_vector(const std::vector<double> &values) {
    return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
  }
  static double age(double now_s, double measurement) { return measurement >= 0 ? now_s - measurement : -1.0; }
  static std::string flag(bool value) { return value ? "true" : "false"; }
  bool valid_time(double t, double max_age) const {
    const double elapsed = now().seconds() - t;
    return std::isfinite(t) && t > 0 && elapsed >= -0.3 && elapsed <= max_age;
  }
  bool vio_healthy(double t) const { return !vio_failed_ && have_raw_ && last_vio_ > 0 && t - last_vio_ >= -.3 && t - last_vio_ <= get("vio_stale_s"); }
  void on_vio_health(const diagnostic_msgs::msg::DiagnosticArray &m) {
    const double t = now().seconds();
    for (const auto &status : m.status) {
      if (status.name != "basalt_vio") continue;
      std::optional<std::uint64_t> failures;
      std::optional<bool> finite;
      for (const auto &kv : status.values) {
        try {
          if (kv.key == "numerical_failures_total") failures = std::stoull(kv.value);
          else if (kv.key == "last_output_finite") finite = kv.value == "true";
        } catch (const std::exception &) { return; }
      }
      if (!failures || !finite) return;
      // A restarted VIO process starts counting from zero again.
      if (!vio_failure_history_.empty() && *failures < vio_failure_history_.back().second) vio_failure_history_.clear();
      vio_failure_history_.emplace_back(t, *failures);
      while (vio_failure_history_.size() > 2 && t - vio_failure_history_[1].first >= get("vio_failure_window_s")) vio_failure_history_.pop_front();
      vio_failures_total_ = *failures;
      vio_output_finite_ = *finite;
      last_vio_health_ = t;
    }
  }
  // Returns a non-empty reason while VIO must be treated as failed.
  std::string vio_failure_condition(double t) const {
    if (vio_guard_ && accepted_vio_ > 0 && last_vio_ > 0 && t - last_vio_ > guard_max_age_s_)
      return "VIO guard: no VIO output for " + std::to_string(t - last_vio_) + " s";
    if (vio_guard_ && guard_last_bad_ >= 0 && t - guard_last_bad_ < 1.0) return "VIO guard: " + guard_reason_;
    if (vio_health_required_ && (last_vio_health_ < 0 || t - last_vio_health_ > get("vio_health_timeout_s")))
      return "VIO health report missing or stale";
    if (last_vio_health_ >= 0 && !vio_output_finite_) return "VIO estimate is non-finite";
    if (vio_failure_history_.size() >= 2) {
      const auto &first = vio_failure_history_.front();
      const auto &last = vio_failure_history_.back();
      if (last.second >= first.second && last.second - first.second >= static_cast<std::uint64_t>(vio_failure_threshold_))
        return "Basalt numerical failures " + std::to_string(last.second - first.second) + " within " +
            std::to_string(get("vio_failure_window_s")) + " s";
    }
    return {};
  }
  void update_vio_failure(double t) {
    // Before any VIO pose arrives there is nothing to fail; keep startup unchanged.
    if (accepted_vio_ == 0 && !vio_failed_) return;
    const auto reason = vio_failure_condition(t);
    if (!reason.empty()) {
      if (!vio_failed_) {
        vio_failed_ = true; vio_failed_since_ = t; ++vio_failure_events_;
        RCLCPP_ERROR(get_logger(), "[VIO_FAILED] %s; localization set to WAITING without GNSS substitution", reason.c_str());
      }
      vio_failure_reason_ = reason; vio_failure_clear_since_ = -1;
      return;
    }
    if (!vio_failed_) return;
    if (vio_failure_clear_since_ < 0) vio_failure_clear_since_ = t;
    if (t - vio_failure_clear_since_ >= get("vio_recovery_hold_s")) {
      vio_failed_ = false; vio_failure_clear_since_ = -1;
      RCLCPP_WARN(get_logger(), "[VIO_RECOVERED] failure condition clear for %.1f s; next VIO pose re-anchors", get("vio_recovery_hold_s"));
    }
  }
  bool gps_usable(double t) const {
    return gps_available_ && !gps_suspect_ && last_gps_sample_ &&
        t - last_gps_sample_->t >= -.3 && t - last_gps_sample_->t <= get("gps_max_age_s");
  }
  bool trusted(double t) const {
    return quality_t_ > 0 && std::abs(t - quality_t_) <= get("quality_max_age_s") &&
        (quality_.valid_fields & Quality::SOLUTION_VALID) && quality_.solution_type == Quality::RTK_FIXED;
  }
  bool quality_no_fix(double t) const {
    return quality_t_ > 0 && std::abs(t - quality_t_) <= get("quality_max_age_s") &&
        (quality_.valid_fields & Quality::SOLUTION_VALID) && quality_.solution_type == Quality::NO_FIX;
  }
  static V3 ecef(double latitude, double longitude, double altitude) {
    const double p = latitude * kPi / 180.0, l = longitude * kPi / 180.0;
    const double s = std::sin(p), c = std::cos(p);
    const double n = 6378137.0 / std::sqrt(1.0 - 6.69437999014e-3 * s * s);
    return {(n + altitude) * c * std::cos(l), (n + altitude) * c * std::sin(l),
            (n * (1.0 - 6.69437999014e-3) + altitude) * s};
  }
  void initialize_datum(double latitude, double longitude, double altitude) {
    ecef_origin_ = ecef(latitude, longitude, altitude);
    const double p = latitude * kPi / 180.0, l = longitude * kPi / 180.0;
    enu_ << -std::sin(l), std::cos(l), 0,
        -std::sin(p) * std::cos(l), -std::sin(p) * std::sin(l), std::cos(p),
        std::cos(p) * std::cos(l), std::cos(p) * std::sin(l), std::sin(p);
    datum_initialized_ = true;
  }
  void configure_heading() {
    auto rotation = parameter<std::vector<double>>("reference_from_zed_quaternion", {1, 0, 0, 0});
    auto hard = parameter<std::vector<double>>("mag_hard_iron_tesla", {0, 0, 0});
    auto soft = parameter<std::vector<double>>("mag_soft_iron", {1, 0, 0, 0, 1, 0, 0, 0, 1});
    auto bias = parameter<std::vector<double>>("gyro_bias_rad_s", {0, 0, 0});
    if (rotation.size() != 4 || hard.size() != 3 || soft.size() != 9 || bias.size() != 3 ||
        !finite_vector(rotation) || !finite_vector(hard) || !finite_vector(soft) || !finite_vector(bias))
      throw std::runtime_error("Invalid heading calibration vector");
    Q q(rotation[0], rotation[1], rotation[2], rotation[3]);
    if (q.norm() < .9 || q.norm() > 1.1) throw std::runtime_error("reference_from_zed_quaternion must be normalized wxyz");
    heading_config_.q_reference_sensor = q.normalized();
    heading_config_.hard_iron_tesla = V3(hard[0], hard[1], hard[2]);
    heading_config_.gyro_bias_rad_s = V3(bias[0], bias[1], bias[2]);
    for (int row = 0; row < 3; ++row) for (int col = 0; col < 3; ++col) heading_config_.soft_iron(row, col) = soft[3 * row + col];
    heading_config_.declination_rad = parameter<double>("magnetic_declination_rad", 0.0);
    heading_config_.calibration_confirmed = parameter<bool>("mag_calibration_confirmed", false);
    heading_config_.extrinsics_confirmed = parameter<bool>("zed_to_reference_rotation_confirmed", false);
    heading_config_.allow_uncalibrated = parameter<bool>("allow_uncalibrated_heading", false);
    heading_config_.max_input_age_s = parameter<double>("heading_max_input_age_s", 1.0);
    heading_config_.gyro_fresh_timeout_s = parameter<double>("gyro_fresh_timeout_s", .3);
    heading_config_.mag_fresh_timeout_s = parameter<double>("mag_fresh_timeout_s", 1.0);
    heading_config_.orientation_stale_timeout_s = parameter<double>("orientation_stale_timeout_s", 2.0);
    heading_config_.gyro_only_timeout_s = parameter<double>("gyro_only_timeout_s", 3.0);
    heading_config_.max_prediction_s = parameter<double>("heading_max_prediction_s", .1);
    if (!std::isfinite(heading_config_.declination_rad)) throw std::runtime_error("Non-finite magnetic declination");
    heading_ = std::make_unique<HeadingEstimator>(heading_config_);
    magnetic_heading_ = std::make_unique<HeadingEstimator>(heading_config_);
  }
  void configure_public_output() {
    const auto translation = parameter<std::vector<double>>("base_to_imu_translation_m", {0, 0, 0});
    const auto rotation = parameter<std::vector<double>>("base_to_imu_quaternion", {1, 0, 0, 0});
    if (translation.size() != 3 || rotation.size() != 4 || !finite_vector(translation) || !finite_vector(rotation))
      throw std::runtime_error("base_to_imu requires three finite metres and a finite wxyz quaternion");
    public_config_.t_base_imu = V3(translation[0], translation[1], translation[2]);
    public_config_.q_base_imu = Q(rotation[0], rotation[1], rotation[2], rotation[3]);
    public_config_.base_imu_transform_confirmed = parameter<bool>("base_to_imu_extrinsics_confirmed", false);
    public_adapter_ = std::make_unique<nomad_localization::PublicOutputAdapter>(public_config_);
    public_config_.q_base_imu.normalize();
    public_frame_contract_valid_ = body_id_ == nomad_localization::kReferenceFrameId &&
        !local_id_.empty() && local_id_ != nomad_localization::kPublicChildFrameId &&
        local_id_ != nomad_localization::kReferenceFrameId;
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    public_odom_pub_ = create_publisher<Odom>("/nomad/localization/odometry", qos);
    public_status_pub_ = create_publisher<ModuleStatus>("/nomad/localization/status", qos);
    public_tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    public_static_tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    if (!public_config_.base_imu_transform_confirmed || !public_frame_contract_valid_) return;
    // This node owns only its advertised odom/base/IMU chain. It never starts,
    // stops, or rewrites other TF authorities. Confirmed mounting is required
    // before publishing either static edge, including the internal-frame alias.
    geometry_msgs::msg::TransformStamped mounting;
    mounting.header.stamp.sec = 0; mounting.header.stamp.nanosec = 0;
    mounting.header.frame_id = nomad_localization::kPublicChildFrameId;
    mounting.child_frame_id = nomad_localization::kReferenceFrameId;
    mounting.transform.translation.x = public_config_.t_base_imu.x();
    mounting.transform.translation.y = public_config_.t_base_imu.y();
    mounting.transform.translation.z = public_config_.t_base_imu.z();
    mounting.transform.rotation.w = public_config_.q_base_imu.w();
    mounting.transform.rotation.x = public_config_.q_base_imu.x();
    mounting.transform.rotation.y = public_config_.q_base_imu.y();
    mounting.transform.rotation.z = public_config_.q_base_imu.z();
    std::vector<geometry_msgs::msg::TransformStamped> transforms{mounting};
    if (local_id_ != nomad_localization::kPublicFrameId) {
      geometry_msgs::msg::TransformStamped alias;
      alias.header.stamp.sec = 0; alias.header.stamp.nanosec = 0;
      alias.header.frame_id = nomad_localization::kPublicFrameId;
      alias.child_frame_id = local_id_;
      alias.transform.rotation.w = 1.0;
      transforms.push_back(alias);
    }
    public_static_tf_->sendTransform(transforms);
  }
  void on_quality(const Quality &m) {
    const double t = stamp(m.header.stamp);
    if (!valid_time(t, get("quality_max_age_s")) || t <= quality_t_) return;
    quality_ = m; quality_t_ = t;
    if (quality_no_fix(t)) gps_failure("Fresh GNSS quality explicitly reports NO_FIX");
    if (drift_mode_ || window_xy_) complete_pending_fixes(false);
  }
  std::optional<GPS> gps_at(double t) const { return gps_at_in(gps_, t); }
  std::optional<GPS> gps_at_in(const std::deque<GPS> &gps_, double t) const {
    if (gps_.empty()) return {};
    auto it = std::lower_bound(gps_.begin(), gps_.end(), t, [](const GPS &g, double value) { return g.t < value; });
    if (it == gps_.begin()) return std::abs(it->t - t) <= .15 ? std::optional<GPS>(*it) : std::nullopt;
    if (it == gps_.end()) return t - gps_.back().t <= .15 ? std::optional<GPS>(gps_.back()) : std::nullopt;
    const auto &a = *(it - 1), &b = *it;
    if (b.t - a.t > std::min(2.0, get("gps_max_age_s") * 2.0)) return {};
    const double weight = (t - a.t) / (b.t - a.t);
    return GPS{t, (1.0 - weight) * a.p + weight * b.p,
        a.sigma.cwiseMax(b.sigma), a.trusted && b.trusted};
  }
  void gps_failure(const std::string &reason, bool suspect = false) {
    gps_available_ = false;
    if (suspect) gps_suspect_ = true;
    last_reason_ = reason;
    if (get_parameter("clear_gps_on_failure").as_bool()) {
      bool removed = !gps_.empty() || motion_map_yaw_.has_value();
      gps_.clear();
      alignment_.clear();
      motion_map_yaw_.reset();  // This is also a GNSS-derived observation cache.
      for (auto &frame : frames_) { removed = removed || frame.gps.has_value(); frame.gps.reset(); }
      if (removed) { ++cleared_gps_; ++generation_; ++observation_version_; }
      // Keep optimized states and map->odom unchanged: removing a residual is
      // not a request to roll back a previously accepted pose correction.
    }
  }
  Pose global_pose() const { return compose(map_local_, local_); }
  void apply_map_transform(const Pose &transform) {
    ++generation_;
    const Pose correction = compose(transform, inverse(map_local_));
    for (auto &frame : frames_) set(frame, compose(correction, estimate(frame)));
    map_local_ = transform;
  }
  Pose viewer_base_pose(const Pose &reference) const {
    const auto output = public_adapter_->make(reference.p, reference.q, true, true);
    return {output.p_world_base, output.q_world_base};
  }
  void anchor_viewer_vio() {
    if (!have_raw_) return;
    viewer_vio_frame_.anchor(last_raw_, compose(output_from_global_, global_pose()));
    viewer_vio_needs_anchor_ = false;
  }
  void cache_viewer_gnss(const GPS &measurement) {
    // The fix is ENU at its original timestamp. Position is never replaced by
    // the fused translation. Only the antenna->IMU and IMU->base lever arms
    // need orientation; use the nearest existing keyframe when available.
    Pose attitude = global_pose();
    double attitude_age = std::abs(measurement.t - last_vio_);
    for (const auto &frame : frames_) {
      const double elapsed = std::abs(frame.t - measurement.t);
      if (elapsed < attitude_age) { attitude = estimate(frame); attitude_age = elapsed; }
    }
    if (!vio_healthy(now().seconds())) {
      const auto magnetic = magnetic_heading_->estimate(now().seconds());
      if (magnetic.valid && std::abs(magnetic.timestamp_s - measurement.t) < attitude_age) {
        attitude.q = magnetic.q_world_reference;
        attitude_age = std::abs(magnetic.timestamp_s - measurement.t);
      }
    }
    const bool orientation_required = lever_.norm() > 1e-9 || public_config_.t_base_imu.norm() > 1e-9;
    viewer_gnss_finite_ = !orientation_required || attitude_age <= .3;
    const Pose reference{measurement.p - attitude.q * lever_, attitude.q};
    viewer_gnss_pose_ = viewer_base_pose(compose(output_from_global_, reference));
    viewer_gnss_finite_ = viewer_gnss_finite_ && finite_pose(viewer_gnss_pose_);
    viewer_gnss_t_ = measurement.t;
  }
  void update_vio_only_duration(double t) {
    if (!vio_healthy(t) || gps_usable(t)) vio_only_since_ = -1.;
    else if (vio_only_since_ < 0.) vio_only_since_ = t;
  }
  nomad_localization::HeadingResetInputs heading_reset_inputs(double t) const {
    nomad_localization::HeadingResetInputs inputs;
    inputs.vio_healthy = vio_healthy(t) && t - last_vio_ >= -heading_config_.future_tolerance_s;
    inputs.gnss_usable = gps_usable(t);
    inputs.have_pose = have_position_ && have_raw_;
    inputs.frame_valid = public_frame_contract_valid_;
    inputs.vio_only_duration_s = vio_only_since_ < 0. ? -1. : t - vio_only_since_;
    // The final stationary sample must itself remain fresh; a paused VIO or
    // public zero/invalid twist can never manufacture a stationary hold.
    inputs.stationary_duration_s = stationary_since_ < 0. ? -1. : last_vio_ - stationary_since_;
    inputs.required_vio_only_s = get("heading_reset_vio_only_s");
    inputs.required_stationary_s = get("heading_reset_stationary_s");
    inputs.magnetic = magnetic_heading_->estimate(t);
    return inputs;
  }
  void reset_heading_from_magnetometer(std_srvs::srv::Trigger::Response &response) {
    const double t = now().seconds();
    const auto inputs = heading_reset_inputs(t);
    const auto blocked = nomad_localization::headingResetBlockReason(inputs);
    if (!blocked.empty()) {
      response.success = false;
      response.message = heading_reset_last_result_ = blocked;
      return;
    }
    const Pose desired = nomad_localization::yawResetReferencePose(
        global_pose(), HeadingEstimator::yaw_of(inputs.magnetic.q_world_reference),
        public_config_.t_base_imu, public_config_.q_base_imu);
    // Reuse the normal map correction path: its generation invalidation keeps
    // any already-running Ceres result from undoing this explicit user action.
    apply_map_transform(compose(desired, inverse(local_)));
    alignment_.clear(); motion_map_yaw_.reset(); motion_heading_valid_ = false; last_alignment_ = -1.;
    drift_.clear(); drift_target_.reset(); drift_settled_ = false; drift_following_ = false;
    heading_initialized_ = inputs.magnetic.global_heading_valid;
    provisional_heading_initialized_ = !heading_initialized_;
    // Preserve the actual observation timestamp/provenance. Calling seed at
    // last_vio_ again would be a duplicate timestamp, while stamping it "now"
    // would invent a fresh VIO measurement. The next genuine VIO pose resumes
    // the usual attitude-seed path without resetting the independent helper.
    heading_ = std::make_unique<HeadingEstimator>(*magnetic_heading_);
    anchor_viewer_vio();
    path_.poses.clear();
    ++heading_reset_count_;
    ++observation_version_;
    response.success = true;
    response.message = heading_reset_last_result_ = heading_initialized_ ?
        "MAG_HEADING_INITIALIZED_POSITION_PRESERVED" : "PROVISIONAL_MAG_HEADING_INITIALIZED_POSITION_PRESERVED";
    last_reason_ = response.message;
    RCLCPP_INFO(get_logger(), "Manual magnetic heading initialization accepted; public base position retained, viewer segment=%llu, calibration_confirmed=%s",
        static_cast<unsigned long long>(viewer_vio_frame_.epoch()), flag(heading_initialized_).c_str());
  }
  void initialize_global_translation(const GPS &measurement) {
    if (global_translation_initialized_) return;
    const Pose previous_output = compose(output_from_global_, global_pose());
    Pose transform = map_local_;
    const Q global_q = transform.q * local_.q;
    transform.p = measurement.p - global_q * lever_ - transform.q * local_.p;
    apply_map_transform(transform);
    // A late first fix changes the internal ENU embedding, not the already
    // established output origin. Freeze this anchor after first GNSS adoption;
    // subsequent GNSS/Ceres corrections then remain visible in primary output.
    output_from_global_ = compose(previous_output, inverse(global_pose()));
    global_translation_initialized_ = true;
    last_reason_ = "First GNSS anchored global translation; continuous local odometry retained";
  }
  void on_gps(const Fix &m) {
    const double t = stamp(m.header.stamp);
    if (!valid_time(t, get("gps_max_age_s")) || t <= last_gps_input_) {
      ++rejected_gps_;
      last_reason_ = "GNSS packet timestamp stale, future, duplicate or reversed; latest accepted fix retained";
      return;
    }
    last_gps_input_ = t;
    if (window_xy_) { windowxy_gps(m, t); return; }
    if (quality_no_fix(t)) {
      ++rejected_gps_; gps_failure("GNSS fix rejected because fresh quality reports NO_FIX"); return;
    }
    if (m.status.status < 0 || !std::isfinite(m.latitude) || !std::isfinite(m.longitude) ||
        !std::isfinite(m.altitude) || std::abs(m.latitude) > 90 || std::abs(m.longitude) > 180) {
      ++rejected_gps_; gps_failure("GNSS no fix or invalid coordinates"); return;
    }
    V3 sigma(get("gps_horizontal_sigma_m"), get("gps_horizontal_sigma_m"), get("gps_vertical_sigma_m"));
    if (get_parameter("use_reported_gps_covariance").as_bool() && m.position_covariance_type != Fix::COVARIANCE_TYPE_UNKNOWN) {
      for (double value : m.position_covariance) {
        if (!std::isfinite(value)) { ++rejected_gps_; gps_failure("GNSS covariance is non-finite"); return; }
      }
      for (int i = 0; i < 3; ++i) {
        const double variance = m.position_covariance[4 * i];
        if (variance < 0) { ++rejected_gps_; gps_failure("GNSS covariance diagonal is negative"); return; }
        sigma[i] = std::max(sigma[i], std::sqrt(variance));
      }
    }
    if (!trusted(t)) sigma = sigma.cwiseMax(V3::Constant(get("gps_nonfixed_sigma_m")));
    if (sigma.head<2>().maxCoeff() > get("gps_max_horizontal_sigma_m")) {
      ++rejected_gps_; gps_failure("GNSS uncertainty exceeds configured quality bound"); return;
    }
    if (!datum_initialized_) initialize_datum(m.latitude, m.longitude, m.altitude);
    const V3 p = enu_ * (ecef(m.latitude, m.longitude, m.altitude) - ecef_origin_);
    if (!p.allFinite()) { ++rejected_gps_; gps_failure("GNSS coordinate conversion is non-finite"); return; }
    bool jump = false;
    if (last_gps_sample_) {
      const double dt = t - last_gps_sample_->t;
      if (dt > 0 && dt <= get("gps_max_age_s") * 2.0)
        jump = (p - last_gps_sample_->p).head<2>().norm() >
            get("gps_max_speed_mps") * dt + get("gps_jump_margin_m") + 3.0 * sigma.head<2>().norm();
    }
    if (jump || gps_suspect_) {
      ++rejected_gps_;
      const double dt = t - candidate_t_;
      if (candidate_t_ < 0 || dt <= 0 || dt > get("gps_max_age_s") * 2.0 ||
          (p - candidate_).head<2>().norm() > get("gps_max_speed_mps") * dt + get("gps_jump_margin_m")) reacquire_since_ = t;
      candidate_ = p; candidate_t_ = t;
      gps_failure("GNSS jump: waiting for an independently continuous reacquisition interval", true);
      // The candidate stream is checked against itself, not against a possibly
      // failed VIO. Recovery therefore does not require agreement with dead VIO.
      if (reacquire_since_ < 0 || t - reacquire_since_ < get("gps_reacquire_s")) return;
      gps_suspect_ = false;
      reacquire_since_ = -1;
    }
    GPS measurement{t, p, sigma, trusted(t)};
    if (window_xy_) {
      if (!datum_initialized_) initialize_datum(m.latitude, m.longitude, m.altitude);
      align_gps_.push_back(measurement);
      while (align_gps_.size() > 600) align_gps_.pop_front();
      // Adaptive sigma needs the matching quality messages: evaluate the epoch once they arrive (or after 0.3 s).
      pending_fixes_.push_back({measurement, m, now().seconds()});
      while (pending_fixes_.size() > 4) pending_fixes_.pop_front();
      complete_pending_fixes(false);
      return;
    }
    accept_gps(measurement, m);
  }
  void accept_gps(GPS measurement, const Fix &m) {
    const double t = measurement.t;
    last_gps_sample_ = measurement; gps_available_ = true; ++accepted_gps_;
    ++observation_version_;
    gps_.push_back(measurement);
    while (gps_.size() > 200) gps_.pop_front();
    if (!have_position_) {
      local_.p.setZero();
      have_position_ = true;
      const auto orientation = heading_->estimate(now().seconds());
      if (orientation.valid) local_.q = map_local_.q.conjugate() * orientation.q_world_reference;
    }
    initialize_global_translation(measurement);
    if (!window_xy_ || heading_initialized_)
      for (auto &frame : frames_) { auto value = gps_at(frame.t); if (value) frame.gps = *value; }
    cache_viewer_gnss(measurement);
    if (drift_mode_) {
      // fix, quality and detailed quality arrive on separate topics in any order:
      // evaluate the epoch once its quality messages are here (or after 0.3 s).
      pending_fixes_.push_back({measurement, m, now().seconds()});
      while (pending_fixes_.size() > 4) pending_fixes_.pop_front();
      complete_pending_fixes(false);
    }
    update_vio_only_duration(now().seconds());
  }
  void on_velocity(const geometry_msgs::msg::TwistWithCovarianceStamped &m) {
    const double t = stamp(m.header.stamp);
    const V3 value(m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z);
    if (!valid_time(t, get("gnss_velocity_max_age_s")) || t <= last_velocity_ || !value.allFinite() ||
        value.norm() > get("gps_max_speed_mps")) return;
    // An explicitly configured velocity input must already be ENU in frame_id.
    if (m.header.frame_id != frame_id_) { last_reason_ = "GNSS velocity frame is not fusion_map; sample ignored"; return; }
    for (int i = 0; i < 3; ++i) if (!std::isfinite(m.twist.covariance[7 * i]) || m.twist.covariance[7 * i] < 0) return;
    last_velocity_ = t; velocity_ = value;
  }
  void on_epoch(std::uint32_t value) {
    if (value == external_epoch_) return;
    external_epoch_ = value; ++epoch_;
    guard_raw_.clear(); guard_vel_.clear(); guard_cand_since_ = -1;
    gate_hist_.clear();
    ++generation_;
    frames_.clear(); alignment_.clear(); have_raw_ = false;
    viewer_vio_needs_anchor_ = true;
    stationary_since_ = vio_only_since_ = -1.;
    motion_heading_valid_ = false; motion_map_yaw_.reset();
    last_vio_ = -1;
    last_reason_ = "External VIO epoch changed; next pose will attach to current local state";
  }
  void anchor_raw(const Pose &raw, bool restarting) {
    if (!have_position_) {
      local_.p.setZero(); have_position_ = true;
    }
    if (accepted_vio_ == 0) {
      // Gravity determines tilt; an arbitrary VIO startup yaw does not define
      // geographic heading. Before a real heading exists the output yaw is 0.
      const Q tilt = yaw_rotation(-yaw(raw.q)) * raw.q;
      const Q desired_global = (heading_initialized_ || provisional_heading_initialized_) ?
          yaw_rotation(yaw(global_pose().q)) * tilt : output_from_global_.q.conjugate() * tilt;
      local_.q = (map_local_.q.conjugate() * desired_global).normalized();
    }
    raw_local_ = compose(local_, inverse(raw));
    viewer_vio_needs_anchor_ = true;
    stationary_since_ = -1.;
    last_raw_ = raw; have_raw_ = true;
    frames_.clear(); alignment_.clear();
    motion_map_yaw_.reset(); motion_heading_valid_ = false; last_alignment_ = -1;
    ++generation_;
    if (restarting) { ++epoch_; ++reanchors_; last_reason_ = "VIO resumed or reset; new raw origin attached without a local pose jump"; }
  }
  void adopt_initial_heading(double t) {
    if (heading_initialized_ || !have_position_) return;
    const auto orientation = heading_->estimate(t);
    const bool trusted = orientation.global_heading_valid;
    const bool provisional = heading_config_.allow_uncalibrated && orientation.using_uncalibrated &&
        orientation.mag_fresh && orientation.anchor_source == nomad_localization::HeadingSource::MAGNETOMETER;
    if (!orientation.valid || (!trusted && !provisional) ||
        (provisional_heading_initialized_ && !trusted)) return;
    const Pose current = global_pose();
    Pose transform = map_local_;
    transform.q = yaw_rotation(wrap(yaw(orientation.q_world_reference) - yaw(current.q))) * transform.q;
    transform.p = current.p - transform.q * local_.p;
    apply_map_transform(transform);
    // A development heading supplies an initial direction, never proof of
    // calibration. Keep the trusted flag false so GNSS motion can still align
    // the frames later and VIO seeds cannot promote this to a trusted heading.
    heading_initialized_ = trusted;
    provisional_heading_initialized_ = !trusted;
    // A delayed first magnetic heading changes the initial comparison axes.
    // Begin a fresh displayed reference segment instead of splicing axes.
    viewer_vio_needs_anchor_ = true;
    last_reason_ = trusted ? "Global yaw initialized from accepted magnetometer heading" :
        "Provisional initial yaw from uncalibrated magnetometer; GNSS/VIO motion can refine it";
  }
  void configure_gnss_drift() {
    const auto mode = parameter<std::string>("gnss_fusion_mode", "window");
    if (mode != "window" && mode != "drift_correction" && mode != "window_xy")
      throw std::runtime_error("gnss_fusion_mode must be window, window_xy or drift_correction");
    drift_mode_ = mode == "drift_correction";
    window_xy_ = mode == "window_xy";
    // A VIO gap must not snap the published position to a raw GNSS fix in
    // drift mode (GNSS only nudges accumulated drift). Legacy window mode keeps
    // its previous GNSS_ONLY fallback unless configured otherwise.
    gnss_position_fallback_ = parameter<bool>("gnss_position_fallback", !drift_mode_ && !window_xy_);
    nomad_localization::WeightConfig w;
    w.floor_single = parameter<double>("gnss_sigma_floor_single_m", w.floor_single);
    w.floor_dgnss = parameter<double>("gnss_sigma_floor_dgnss_m", w.floor_dgnss);
    w.floor_float = parameter<double>("gnss_sigma_floor_float_m", w.floor_float);
    w.floor_fixed = parameter<double>("gnss_sigma_floor_fixed_m", w.floor_fixed);
    w.floor_unknown = parameter<double>("gnss_sigma_floor_unknown_m", w.floor_unknown);
    w.receiver_scale = parameter<double>("gnss_receiver_accuracy_scale", w.receiver_scale);
    w.max_sigma = parameter<double>("gnss_sigma_max_m", w.max_sigma);
    w.min_satellites = static_cast<int>(parameter<int>("gnss_min_satellites", w.min_satellites));
    w.min_strong = static_cast<int>(parameter<int>("gnss_min_strong_satellites", w.min_strong));
    w.max_hdop = parameter<double>("gnss_max_hdop", w.max_hdop);
    w.transition_hold_s = parameter<double>("gnss_transition_hold_s", w.transition_hold_s);
    w.consistency_window_s = parameter<double>("gnss_consistency_window_s", w.consistency_window_s);
    w.consistency_tolerance_m = parameter<double>("gnss_consistency_tolerance_m", w.consistency_tolerance_m);
    w.consistency_reject_m = parameter<double>("gnss_consistency_reject_m", w.consistency_reject_m);
    w.decay_tau_s = parameter<double>("gnss_sigma_decay_s", w.decay_tau_s);
    w.stationary_min_s = parameter<double>("gnss_stationary_min_s", w.stationary_min_s);
    nomad_localization::DriftConfig d;
    d.min_spacing_m = parameter<double>("drift_pair_spacing_m", d.min_spacing_m);
    d.window_distance_m = parameter<double>("drift_window_distance_m", d.window_distance_m);
    d.window_time_s = parameter<double>("drift_window_time_s", d.window_time_s);
    d.min_pairs = static_cast<int>(parameter<int>("drift_min_pairs", d.min_pairs));
    d.yaw_min_span_m = parameter<double>("drift_yaw_min_span_m", d.yaw_min_span_m);
    d.yaw_max_sigma_rad = parameter<double>("drift_yaw_max_sigma_rad", d.yaw_max_sigma_rad);
    d.decorrelation_m = parameter<double>("drift_decorrelation_m", d.decorrelation_m);
    d.max_follow_m = parameter<double>("drift_max_follow_m", d.max_follow_m);
    drift_innovation_gate_m_ = parameter<double>("drift_innovation_gate_m", 5.0);
    if (!std::isfinite(drift_innovation_gate_m_) || drift_innovation_gate_m_ <= 0) throw std::runtime_error("drift_innovation_gate_m must be positive");
    d.rate_per_m = parameter<double>("drift_rate_per_m", d.rate_per_m);
    d.rate_min_mps = parameter<double>("drift_rate_min_mps", d.rate_min_mps);
    d.yaw_rate_per_m = parameter<double>("drift_yaw_rate_rad_per_m", d.yaw_rate_per_m);
    d.yaw_rate_min_rps = parameter<double>("drift_yaw_rate_min_rps", d.yaw_rate_min_rps);
    for (double v : {w.floor_single, w.floor_dgnss, w.floor_float, w.floor_fixed, w.floor_unknown, w.receiver_scale, w.max_sigma,
                     w.max_hdop, w.decay_tau_s, d.min_spacing_m, d.window_distance_m, d.window_time_s, d.max_follow_m})
      if (!std::isfinite(v) || v <= 0) throw std::runtime_error("GNSS drift parameters must be positive and finite");
    if (d.rate_per_m < 0 || d.rate_per_m > 0.2 || d.yaw_rate_per_m < 0 || d.yaw_rate_per_m > 0.05)
      throw std::runtime_error("drift rate limits out of the conservative range");
    weighting_ = nomad_localization::GnssWeighting(w);
    drift_ = nomad_localization::DriftCorrector(d);
  }
  nomad_localization::MapXyYaw current_map_xy_yaw() const {
    return {map_local_.p.x(), map_local_.p.y(), yaw(map_local_.q)};
  }
  void set_map_xy_yaw(const nomad_localization::MapXyYaw &m) {
    Pose transform = map_local_;
    transform.q = (yaw_rotation(wrap(m.yaw - yaw(map_local_.q))) * map_local_.q).normalized();
    transform.p.x() = m.tx; transform.p.y() = m.ty;  // z stays VIO/initial anchor
    apply_map_transform(transform);
  }
  Eigen::Vector2d local_antenna_xy(const Pose &local) const { return (local.p + local.q * lever_).head<2>(); }
  std::optional<Pose> local_at(double t) const {
    const Frame *best = nullptr;
    for (const auto &frame : frames_) if (!best || std::abs(frame.t - t) < std::abs(best->t - t)) best = &frame;
    if (best && std::abs(best->t - t) <= .15) return best->local;
    if (last_vio_ > 0 && std::abs(t - last_vio_) <= .2) return local_;
    return std::nullopt;
  }
  void drift_on_gps(const GPS &measurement, const Fix &m) {
    const double t = measurement.t;
    nomad_localization::GnssObservation o;
    o.t = t;
    if (have_quality_for(t) && (quality_.valid_fields & Quality::SOLUTION_VALID)) {
      o.solution = quality_.solution_type;
      if (quality_.valid_fields & Quality::SATELLITES_VALID) o.satellites_used = quality_.satellites_used;
      if (quality_.valid_fields & Quality::PDOP_VALID) o.pdop = quality_.pdop;
    }
    if (m.position_covariance_type != Fix::COVARIANCE_TYPE_UNKNOWN && m.position_covariance[0] > 0 && m.position_covariance[4] > 0)
      o.reported_sigma_m = std::sqrt(std::max(m.position_covariance[0], m.position_covariance[4]));
    for (const auto &q : signals_) {
      if (std::abs(stamp(q.header.stamp) - t) > 1e-3) continue;
      o.correction_age_s = (q.valid_fields & SignalQuality::CORRECTION_AGE_VALID) ? q.correction_age_max_s : std::numeric_limits<double>::quiet_NaN();
      if (q.valid_fields & SignalQuality::DOP_VALID) o.hdop = q.hdop;
      if (q.valid_fields & SignalQuality::SATELLITES_VALID) {
        o.has_signal = true;
        o.used = static_cast<int>(std::count(q.sat_used.begin(), q.sat_used.end(), true));
        o.cn0_ge_35 = q.used_cn0_ge_35; o.cn0_top4 = q.used_cn0_mean_top4; o.cn0_median = q.used_cn0_median;
        o.constellations = q.constellations_used; o.low_elevation = q.used_low_elevation;
        o.high_elev_weak = q.used_high_elev_weak; o.pr_rms_m = q.used_pr_residual_rms_m;
      }
    }
    const auto local = local_at(t);
    const Eigen::Vector2d gnss = measurement.p.head<2>();
    double discrepancy = std::numeric_limits<double>::quiet_NaN(), stationary_sigma = std::numeric_limits<double>::quiet_NaN();
    if (local) {
      const Eigen::Vector2d vio = nomad_localization::apply_xy_yaw(current_map_xy_yaw(), local_antenna_xy(*local));
      const double window = weighting_.config().consistency_window_s;
      for (const auto &h : drift_history_) {
        if (t - h.first < window) break;
        if (t - h.first <= 2 * window) {
          // Before the GNSS yaw is settled the VIO frame is not ENU-aligned:
          // compare travelled distance only. Afterwards compare the vectors.
          const Eigen::Vector2d dg = gnss - h.second.first, dv = vio - h.second.second;
          discrepancy = drift_settled_ ? (dg - dv).norm() : std::abs(dg.norm() - dv.norm());
        }
      }
      drift_history_.push_back({t, {gnss, vio}});
      while (!drift_history_.empty() && t - drift_history_.front().first > 3 * window) drift_history_.pop_front();
    }
    // Measured standstill jitter (VIO says stationary long enough).
    if (stationary_since_ >= 0 && drift_stationary_start_ != stationary_since_) { drift_stationary_start_ = stationary_since_; stationary_gnss_.clear(); }
    if (stationary_since_ < 0) { drift_stationary_start_ = -1; stationary_gnss_.clear(); }
    else {
      stationary_gnss_.push_back(gnss);
      if (stationary_gnss_.size() > 600) stationary_gnss_.pop_front();
      if (last_vio_ - stationary_since_ >= weighting_.config().stationary_min_s && stationary_gnss_.size() >= 5) {
        Eigen::Vector2d mean = Eigen::Vector2d::Zero();
        for (const auto &g : stationary_gnss_) mean += g;
        mean /= static_cast<double>(stationary_gnss_.size());
        double sum = 0;
        for (const auto &g : stationary_gnss_) sum += (g - mean).squaredNorm();
        stationary_sigma = std::sqrt(sum / static_cast<double>(stationary_gnss_.size()) / 2.0);
      }
    }
    drift_last_weight_ = weighting_.evaluate(o, discrepancy, stationary_sigma);
    if (!drift_last_weight_.usable) { ++drift_rejected_fixes_; return; }
    if (!local || !vio_healthy(now().seconds())) return;
    // Once settled, a fix far from the VIO-predicted position is not used:
    // VIO is trusted, GNSS may only nudge the accumulated drift.
    drift_last_innovation_m_ = (gnss - nomad_localization::apply_xy_yaw(current_map_xy_yaw(), local_antenna_xy(*local))).norm();
    if (drift_settled_ && drift_last_innovation_m_ > drift_innovation_gate_m_) {
      ++drift_rejected_fixes_;
      drift_last_weight_.usable = false;
      drift_last_weight_.reasons += (drift_last_weight_.reasons.empty() ? "" : ",") + std::string("reject:innovation");
      return;
    }
    if (!drift_.add(t, local_antenna_xy(*local), gnss, drift_last_weight_.sigma, drift_travelled_)) return;
    ++drift_pairs_added_;
    const auto current = current_map_xy_yaw();
    drift_last_fit_ = drift_.fit(current.yaw, current.tx, current.ty);
    if (!drift_last_fit_.consistent) { drift_following_ = false; return; }
    const nomad_localization::MapXyYaw target{drift_last_fit_.tx, drift_last_fit_.ty, drift_last_fit_.yaw};
    if (!heading_initialized_ && drift_last_fit_.yaw_fitted) {
      // One-time geographic alignment from GNSS/VIO motion. The internal ENU
      // embedding takes the fitted correction at once, while the established
      // primary output (odom) is held still by re-anchoring output_from_global_,
      // exactly like the first GNSS translation. Later corrections are rate-limited.
      const Pose previous_output = compose(output_from_global_, global_pose());
      set_map_xy_yaw(target);
      output_from_global_ = compose(previous_output, inverse(global_pose()));
      heading_initialized_ = true; provisional_heading_initialized_ = false; motion_heading_valid_ = true;
      drift_settled_ = true; drift_target_ = target; drift_following_ = true;
      viewer_vio_needs_anchor_ = true;
      last_reason_ = "Global yaw initialized by GNSS/VIO drift fit";
      return;
    }
    const Eigen::Vector2d here = local_antenna_xy(local_);
    drift_offset_m_ = (nomad_localization::apply_xy_yaw(target, here) - nomad_localization::apply_xy_yaw(current, here)).norm();
    if (drift_settled_ && drift_offset_m_ > drift_.config().max_follow_m) {
      ++drift_blocked_fits_; drift_following_ = false;
      last_reason_ = "GNSS drift fit disagrees with VIO by more than drift_max_follow_m; correction held, GNSS inconsistent";
      return;
    }
    drift_target_ = target; drift_following_ = true;
    if (drift_last_fit_.yaw_fitted) drift_settled_ = true;
  }
  void windowxy_on_gps(GPS measurement, const Fix &m) {
    const double t = measurement.t;
    nomad_localization::GnssObservation o;
    o.t = t;
    if (have_quality_for(t) && (quality_.valid_fields & Quality::SOLUTION_VALID)) {
      o.solution = quality_.solution_type;
      if (quality_.valid_fields & Quality::SATELLITES_VALID) o.satellites_used = quality_.satellites_used;
      if (quality_.valid_fields & Quality::PDOP_VALID) o.pdop = quality_.pdop;
    }
    if (m.position_covariance_type != Fix::COVARIANCE_TYPE_UNKNOWN && m.position_covariance[0] > 0 && m.position_covariance[4] > 0)
      o.reported_sigma_m = std::sqrt(std::max(m.position_covariance[0], m.position_covariance[4]));
    for (const auto &q : signals_) {
      if (std::abs(stamp(q.header.stamp) - t) > 1e-3) continue;
      o.correction_age_s = (q.valid_fields & SignalQuality::CORRECTION_AGE_VALID) ? q.correction_age_max_s : std::numeric_limits<double>::quiet_NaN();
      if (q.valid_fields & SignalQuality::DOP_VALID) o.hdop = q.hdop;
      if (q.valid_fields & SignalQuality::SATELLITES_VALID) {
        o.has_signal = true;
        o.used = static_cast<int>(std::count(q.sat_used.begin(), q.sat_used.end(), true));
        o.cn0_ge_35 = q.used_cn0_ge_35; o.cn0_top4 = q.used_cn0_mean_top4; o.cn0_median = q.used_cn0_median;
        o.constellations = q.constellations_used; o.low_elevation = q.used_low_elevation;
        o.high_elev_weak = q.used_high_elev_weak; o.pr_rms_m = q.used_pr_residual_rms_m;
      }
    }
    // GNSS vs VIO consistency over the configured window: distance only before alignment, vectors after.
    const auto local = local_at(t);
    const Eigen::Vector2d gnss = measurement.p.head<2>();
    double discrepancy = std::numeric_limits<double>::quiet_NaN(), stationary_sigma = std::numeric_limits<double>::quiet_NaN();
    if (local) {
      const Pose g = compose(map_local_, *local);
      const Eigen::Vector2d vio = (g.p + g.q * lever_).head<2>();
      const double window = weighting_.config().consistency_window_s;
      for (const auto &h : drift_history_) {
        if (t - h.first < window) break;
        if (t - h.first <= 2 * window) {
          const Eigen::Vector2d dg = gnss - h.second.first, dv = vio - h.second.second;
          discrepancy = heading_initialized_ ? (dg - dv).norm() : std::abs(dg.norm() - dv.norm());
        }
      }
      drift_history_.push_back({t, {gnss, vio}});
      while (!drift_history_.empty() && t - drift_history_.front().first > 3 * window) drift_history_.pop_front();
    }
    if (stationary_since_ >= 0 && drift_stationary_start_ != stationary_since_) { drift_stationary_start_ = stationary_since_; stationary_gnss_.clear(); }
    if (stationary_since_ < 0) { drift_stationary_start_ = -1; stationary_gnss_.clear(); }
    else {
      stationary_gnss_.push_back(gnss);
      if (stationary_gnss_.size() > 600) stationary_gnss_.pop_front();
      if (last_vio_ - stationary_since_ >= weighting_.config().stationary_min_s && stationary_gnss_.size() >= 5) {
        Eigen::Vector2d mean = Eigen::Vector2d::Zero();
        for (const auto &g : stationary_gnss_) mean += g;
        mean /= static_cast<double>(stationary_gnss_.size());
        double sum = 0;
        for (const auto &g : stationary_gnss_) sum += (g - mean).squaredNorm();
        stationary_sigma = std::sqrt(sum / static_cast<double>(stationary_gnss_.size()) / 2.0);
      }
    }
    drift_last_weight_ = weighting_.evaluate(o, discrepancy, stationary_sigma);
    if (!drift_last_weight_.usable) { ++drift_rejected_fixes_; last_reason_ = "window_xy: GNSS fix rejected by adaptive quality weighting"; return; }
    measurement.sigma.x() = std::max(measurement.sigma.x(), drift_last_weight_.sigma);
    measurement.sigma.y() = std::max(measurement.sigma.y(), drift_last_weight_.sigma);
    accept_gps(measurement, m);
  }
  // GNSS gate: compare GNSS and VIO displacement over gate_w_. Off while VIO is judged failed (bridge has its own GNSS use).
  bool gate_pass(double t, const Eigen::Vector2d &g, double hacc) {
    const bool gap = gate_last_fix_t_ > 0 && t - gate_last_fix_t_ > gate_gap_s_;
    gate_last_fix_t_ = t;
    auto block = [&](const std::string &why) {
      if (!gate_blocked_) { gate_blocked_ = true; gate_blocked_since_ = t; ++gate_blocks_; }
      gate_unblock_t_ = -1; gate_ramp_pending_ = false;
      gate_clean_since_ = -1; gate_reason_ = why;
    };
    if (gap) { gate_last_gap_t_ = t; gate_hist_.clear(); gate_long_hist_.clear(); block("GNSS gap: rejoin only after VIO-consistent fixes"); }
    // 2026-11-21 windowxy_fail_gate: during IMU + GNSS (s = 0) keep the same gate, with the IMU-propagated map pose as the motion reference
    const bool imu_ref = fail_gate_ && fail_preint_ && bridge_active_;
    if (imu_ref != gate_ref_imu_) { gate_hist_.clear(); gate_long_hist_.clear(); gate_ref_imu_ = imu_ref; }
    if (!imu_ref && (vio_failed_ || bridge_active_)) { gate_hist_.clear(); gate_long_hist_.clear(); return true; }
    const double gate_psi = imu_ref ? 0.0 : yaw(map_local_.q);
    const auto local = imu_ref ? std::optional<Pose>(Pose{bridge_p_, bridge_q_}) : local_at(t);
    if (!local) return !gate_blocked_;
    const Eigen::Vector2d l = local_antenna_xy(*local);
    gate_last_mismatch_ = std::numeric_limits<double>::quiet_NaN(); gate_last_travel_ = 0.0;
    const GateSample *ref = nullptr;
    for (const auto &q : gate_hist_) { if (t - q.t >= gate_w_) ref = &q; else break; }
    if (ref && t - ref->t <= gate_w_ + 2.) {
      const Eigen::Vector2d dg = g - ref->g, dl = l - ref->l;
      if (heading_initialized_ || imu_ref) {
        gate_last_mismatch_ = (dg - Eigen::Rotation2Dd(gate_psi).toRotationMatrix() * dl).norm();
      } else gate_last_mismatch_ = std::abs(dg.norm() - dl.norm());
      gate_last_travel_ = dl.norm();
    }
    gate_hist_.push_back({t, g, l});
    while (!gate_hist_.empty() && t - gate_hist_.front().t > gate_w_ + 3.) gate_hist_.pop_front();
    still_last_move_ = std::numeric_limits<double>::quiet_NaN();
    if (still_max_move_ > 0) {  // 2 s means, still_w_ apart; "still" = VIO antenna moved < 0.3 m over the same span
      Eigen::Vector2d ga = Eigen::Vector2d::Zero(), gb = ga, la = ga, lb = ga; int na = 0, nb = 0;
      for (const auto &q : gate_hist_) {
        if (t - q.t <= 2.) { ga += q.g; la += q.l; ++na; }
        else if (t - q.t >= still_w_ && t - q.t <= still_w_ + 2.) { gb += q.g; lb += q.l; ++nb; }
      }
      if (na && nb && (la / na - lb / nb).norm() < 0.3) still_last_move_ = (ga / na - gb / nb).norm();
    }
    // Long window: slow GNSS creep (e.g. approaching a building) passes the short window but not this one.
    gate_long_mismatch_ = std::numeric_limits<double>::quiet_NaN();
    const bool long_suppressed = gate_long_after_gap_s_ > 0 && gate_last_gap_t_ >= 0 && t - gate_last_gap_t_ < gate_long_after_gap_s_;
    if (gate_long_w_ > 0 && !long_suppressed) {
      const GateSample *lref = nullptr;
      for (const auto &q : gate_long_hist_) { if (t - q.t >= gate_long_w_) lref = &q; else break; }
      if (lref && t - lref->t <= gate_long_w_ + 3.) {
        const Eigen::Vector2d dg = g - lref->g, dl = gate_hist_.back().l - lref->l;
        gate_long_travel_ = dl.norm();
        gate_long_mismatch_ = gate_long_length_only_ ? std::abs(dg.norm() - dl.norm()) : (heading_initialized_ || imu_ref) ? (dg - Eigen::Rotation2Dd(gate_psi).toRotationMatrix() * dl).norm()
                                                   : std::abs(dg.norm() - dl.norm());
      }
      gate_long_hist_.push_back(gate_hist_.back());
      while (!gate_long_hist_.empty() && t - gate_long_hist_.front().t > gate_long_w_ + 4.) gate_long_hist_.pop_front();
    }
    if (hacc > gate_max_h_) { block("hAcc above limit"); }
    else if (std::isfinite(gate_long_mismatch_) && gate_long_mismatch_ > std::max(gate_long_thr_, gate_long_ratio_ * gate_long_travel_))
      block("GNSS/VIO long-window drift");
    else if (std::isfinite(still_last_move_) && still_last_move_ > still_max_move_) block("GNSS moving while vehicle stationary");
    else if (std::isfinite(gate_last_mismatch_)) {
      // Adaptive: threshold grows with VIO travel in the window (slow -> tight, fast -> loose), capped by gnss_gate_max_mismatch_m.
      gate_eff_thr_ = gate_ratio_ > 0 ? std::min(gate_thr_, std::max(gate_min_thr_, gate_ratio_ * gate_last_travel_)) : gate_thr_;
      if (gate_last_mismatch_ > gate_eff_thr_) { block("GNSS/VIO displacement mismatch"); if (long_clear_on_short_) gate_long_hist_.clear(); }
      else {
        if (gate_clean_since_ < 0) gate_clean_since_ = t;
        if (gate_blocked_ && t - gate_clean_since_ >= gate_clear_s_) {
          gate_blocked_ = false; gate_reason_ = "none";
          if (gate_ramp_s_ > 0) { gate_unblock_t_ = t; gate_ramp_pending_ = true; }
        }
      }
    }
    if (gate_blocked_) { ++gate_rejected_; last_reason_ = "GNSS gate: " + gate_reason_; return false; }
    return true;
  }
  // Shift the fix toward the fused position by a fraction of the offset seen at unblock (1 -> 0 over gate_ramp_s_).
  void gate_ramp(double t, GPS &measurement) {
    if (gate_ramp_pending_) {
      gate_ramp_pending_ = false;
      const auto local = local_at(t);
      if (!local || !heading_initialized_) { gate_unblock_t_ = -1; return; }
      const Pose g = compose(map_local_, *local);
      gate_ramp_off_ = measurement.p.head<2>() - (g.p + g.q * lever_).head<2>();
      ++gate_ramps_;
    }
    const double a = 1.0 - (t - gate_unblock_t_) / gate_ramp_s_;
    if (a <= 0) { gate_unblock_t_ = -1; return; }
    measurement.p.head<2>() -= a * gate_ramp_off_;
  }
  // ---- window_xy (2026-11-16 v3): sigma = receiver hAcc only; quality flags never reject, only sigma.
  void windowxy_gps(const Fix &m, double t) {
    if (!std::isfinite(m.latitude) || !std::isfinite(m.longitude) || !std::isfinite(m.altitude) ||
        std::abs(m.latitude) > 90 || std::abs(m.longitude) > 180) {
      ++rejected_gps_; last_reason_ = "window_xy: GNSS packet has no position; skipped"; return;
    }
    double h = get("windowxy_unknown_sigma_m"), v = h * 2.0;
    if (m.position_covariance_type != Fix::COVARIANCE_TYPE_UNKNOWN && std::isfinite(m.position_covariance[0]) &&
        std::isfinite(m.position_covariance[4]) && m.position_covariance[0] > 0 && m.position_covariance[4] > 0) {
      h = std::sqrt(std::max(m.position_covariance[0], m.position_covariance[4]));
      if (std::isfinite(m.position_covariance[8]) && m.position_covariance[8] > 0) v = std::sqrt(m.position_covariance[8]);
    }
    const double raw_h = h;
    if (hacc_rise_ && std::isfinite(raw_h)) {
      hacc_hist_.push_back({t, raw_h}); while (!hacc_hist_.empty() && t - hacc_hist_.front().first > 60.0) hacc_hist_.pop_front();
      double mn = raw_h; for (const auto &q : hacc_hist_) mn = std::min(mn, q.second);
      wxy_hacc_factor_ = std::max(1.0, raw_h / std::max(mn, 0.01));
    } else wxy_hacc_factor_ = 1.0;
    h = std::max(h, get("windowxy_sigma_floor_m"));
    if (sigma_cap_m_ > 0) h = std::min(h, sigma_cap_m_);
    h *= wxy_hacc_factor_;  // weight cap: receiver hAcc can be far more pessimistic than the actual noise (gate still sees raw_h)
    v = std::max(v, h);
    if (pair_reset_gap_s_ > 0 && !heading_initialized_ && wxy_last_fix_t_ > 0 && t - wxy_last_fix_t_ > pair_reset_gap_s_ && !windowxy_pairs_.empty()) {
      windowxy_pairs_.clear(); ++wxy_pair_resets_; ++wxy_gap_resets_;
      last_reason_ = "window_xy: GNSS gap; alignment pairs restarted";
    }
    wxy_last_fix_t_ = t;
    if (min_solution_ > 0 && !(quality_t_ > 0 && std::abs(t - quality_t_) <= get("quality_max_age_s") &&
                               (quality_.valid_fields & Quality::SOLUTION_VALID) && static_cast<int>(quality_.solution_type) >= min_solution_)) {
      ++sol_skipped_; last_reason_ = "window_xy: solution type below minimum; skipped"; return;
    }
    if (require_rtk_fixed_ && !trusted(t)) {   // RTK mode: use RTK FIXED only (FLOAT/SINGLE/no quality skipped)
      ++rtk_skipped_; last_reason_ = "window_xy: not RTK FIXED; skipped"; return;
    }
    if (!datum_initialized_) initialize_datum(m.latitude, m.longitude, m.altitude);
    const V3 p = enu_ * (ecef(m.latitude, m.longitude, m.altitude) - ecef_origin_);
    if (!p.allFinite()) { ++rejected_gps_; return; }
    if (simple_mode_) {
      const auto local = local_at(t);
      if (!local) return;
      const Eigen::Vector2d l = local_antenna_xy(*local), gx = p.head<2>();
      if (simple_last_t_ > 0 && t - simple_last_t_ > 3.0) simple_hist_.clear();   // GNSS gap: start the comparison over
      simple_last_t_ = t;
      const SimpleSample *ref = nullptr;
      for (const auto &q : simple_hist_) { if (t - q.t >= simple_w_) ref = &q; else break; }
      double err = std::numeric_limits<double>::quiet_NaN();
      if (ref && t - ref->t <= simple_w_ + 2.0) {
        const Eigen::Vector2d dg = gx - ref->g, dl = l - ref->l;
        // after alignment: full vector (length and direction); before: length only (direction unknown)
        err = heading_initialized_ ? (dg - Eigen::Rotation2Dd(yaw(map_local_.q)).toRotationMatrix() * dl).norm() : std::abs(dg.norm() - dl.norm());
      }
      simple_hist_.push_back({t, gx, l});
      while (!simple_hist_.empty() && t - simple_hist_.front().t > simple_w_ + 3.0) simple_hist_.pop_front();
      simple_last_err_ = err;
      if (!std::isfinite(err)) { ++simple_noref_; last_reason_ = "simple: no GNSS/VIO reference yet"; return; }
      if (err > simple_max_err_) { ++simple_rejected_; last_reason_ = "simple: GNSS/VIO error above limit"; return; }
      const double sg = std::max(simple_floor_, err);
      GPS sm{t, p, V3(sg, sg, std::max(v, sg)), trusted(t)};
      gps_suspect_ = false; windowxy_last_sigma_ = sg;
      accept_gps(sm, m);
      windowxy_try_align(sm);
      return;
    }
    GPS measurement{t, p, V3(h, h, v), trusted(t)};
    if (gate_on_ && !gate_pass(t, p.head<2>(), raw_h)) return;
    if (gate_on_ && gate_unblock_t_ >= 0) gate_ramp(t, measurement);
    gps_suspect_ = false;
    windowxy_last_sigma_ = h;
    accept_gps(measurement, m);
    windowxy_try_align(measurement);
  }
  // Initial yaw from the ZED magnetometer (windowxy_initial_yaw: mag), taken while the vehicle is stationary.
  // Only the field direction is used (tilt-compensated with the ZED accelerometer); its magnitude is ignored.
  void windowxy_mag(double t, const V3 &b) {
    const std::string mode = get_parameter("windowxy_initial_yaw").as_string();
    if (heading_initialized_ || wxy_mag_done_ || (mode != "mag" && mode != "mag_gnss")) return;
    if (!b.allFinite() || b.norm() <= 0 || wxy_acc_.norm() < 5.0) return;
    const V3 up = wxy_acc_.normalized();
    V3 xh = V3::UnitX() - up.x() * up; if (xh.norm() < 1e-6) return; xh.normalize();
    const V3 yh = up.cross(xh);
    const V3 h = b - b.dot(up) * up;
    const double phi = std::atan2(h.dot(yh), h.dot(xh));  // magnetic north, CCW from the vehicle (ZED x) axis
    const bool still = stationary_since_ >= 0 && last_vio_ - stationary_since_ >= get("windowxy_mag_min_stationary_s");
    if (!still) { wxy_mag_phi_.clear(); return; }
    wxy_mag_phi_.push_back({t, phi});
    while (wxy_mag_phi_.size() > 200) wxy_mag_phi_.pop_front();
    if (static_cast<std::int64_t>(wxy_mag_phi_.size()) < integer("windowxy_mag_min_samples")) return;
    double cs = 0, sn = 0;
    for (const auto &q : wxy_mag_phi_) { cs += std::cos(q.second); sn += std::sin(q.second); }
    const double mean = std::atan2(sn, cs);
    double spread = 0;
    for (const auto &q : wxy_mag_phi_) spread = std::max(spread, std::abs(wrap(q.second - mean)));
    windowxy_mag_spread_deg_ = spread * 180.0 / kPi;
    if (windowxy_mag_spread_deg_ > get("windowxy_mag_max_spread_deg")) return;
    // Vehicle heading in ENU (x east, CCW) = magnetic-north azimuth (90 deg - declination) - phi.
    const double car_enu = kPi / 2 - get("windowxy_mag_declination_deg") * kPi / 180.0 - mean;
    const Pose g = global_pose();
    const V3 fwd = g.q * V3(-0.00453401, -0.02442952, -0.99969127);  // OAK camera forward in the IMU frame
    const double step = wrap(car_enu - std::atan2(fwd.y(), fwd.x()));
    const Pose previous_output = compose(output_from_global_, global_pose());
    Pose transform = map_local_;
    const Q r = yaw_rotation(step);
    transform.q = (r * map_local_.q).normalized();
    transform.p = r * (map_local_.p - g.p) + g.p;   // rotate about the vehicle: no position jump
    apply_map_transform(transform);
    output_from_global_ = compose(previous_output, inverse(global_pose()));
    if (mode == "mag_gnss") {  // keep as prior only: GNSS stays out of the optimisation until the pair fit agrees
      wxy_mag_done_ = true; wxy_mag_psi_ = yaw(map_local_.q); wxy_mag_prior_state_ = "taken";
      last_reason_ = "window_xy: magnetometer yaw prior taken (spread " + std::to_string(windowxy_mag_spread_deg_) + " deg); waiting for GNSS pair fit";
      return;
    }
    heading_initialized_ = true; provisional_heading_initialized_ = false;
    if (anchor_on_align_) anchor_to_latest_gnss(t);
    motion_map_yaw_ = yaw(map_local_.q); windowxy_aligned_t_ = t; windowxy_align_source_ = "mag";
    windowxy_fit_yaw_deg_ = *motion_map_yaw_ * 180.0 / kPi;
    for (auto &frame : frames_) { auto value = gps_at(frame.t); if (value) frame.gps = *value; }
    ++observation_version_;
    last_reason_ = "window_xy: initial yaw from magnetometer (stationary, spread " + std::to_string(windowxy_mag_spread_deg_) + " deg)";
  }
  // Shift the map translation so the antenna sits on the latest GNSS fix (taken at the vehicle's current position).
  void anchor_to_latest_gnss(double t) {
    if (!gps_available_ || !last_gps_sample_ || std::abs(t - last_gps_sample_->t) > 2.0) return;
    const auto local = local_at(last_gps_sample_->t);
    if (!local) return;
    const Pose g = compose(map_local_, *local);
    const Eigen::Vector2d d = last_gps_sample_->p.head<2>() - (g.p + g.q * lever_).head<2>();
    const Pose previous_output = compose(output_from_global_, global_pose());
    Pose transform = map_local_; transform.p.head<2>() += d;
    apply_map_transform(transform);
    output_from_global_ = compose(previous_output, inverse(global_pose()));
    anchor_shift_m_ = d.norm();
  }
  // Initial VIO-referenced alignment from good GNSS/VIO pairs (non-consecutive allowed).
  // Weighted 2D Procrustes; accepted once the yaw uncertainty is small enough.
  void windowxy_try_align(const GPS &g) {
    if (heading_initialized_) return;
    const auto local = local_at(g.t);
    if (!local) return;
    const double sg = g.sigma.head<2>().maxCoeff();
    if (quality_t_ > 0 && std::abs(quality_t_ - g.t) <= get("quality_max_age_s") && (quality_.valid_fields & Quality::SOLUTION_VALID)) {
      const int sol = static_cast<int>(quality_.solution_type);
      if (!keep_pairs_on_solution_change_ && wxy_last_solution_ >= 0 && sol != wxy_last_solution_ && !windowxy_pairs_.empty()) {
        windowxy_pairs_.clear(); ++wxy_pair_resets_;   // solution type changed (e.g. single -> RTK): position bias jumps, restart pairs
        last_reason_ = "window_xy: GNSS solution type changed; alignment pairs restarted";
      }
      wxy_last_solution_ = sol;
    }
    if (!simple_mode_ && sg > get("windowxy_pair_max_sigma_m")) return;
    if (drift_travelled_ - windowxy_last_pair_travel_ < get("windowxy_pair_spacing_m") || g.t - windowxy_last_pair_t_ < 1.0) return;
    windowxy_last_pair_travel_ = drift_travelled_; windowxy_last_pair_t_ = g.t;
    windowxy_pairs_.push_back({local_antenna_xy(*local), g.p.head<2>(), sg});
    while (windowxy_pairs_.size() > 400) windowxy_pairs_.pop_front();
    const std::size_t n = windowxy_pairs_.size();
    if (static_cast<std::int64_t>(n) < integer("windowxy_min_pairs")) return;
    double W = 0; Eigen::Vector2d cl = Eigen::Vector2d::Zero(), cg = Eigen::Vector2d::Zero();
    for (const auto &q : windowxy_pairs_) { const double w = 1.0 / (q.s * q.s); W += w; cl += w * q.l; cg += w * q.g; }
    cl /= W; cg /= W;
    double a = 0, b = 0, info = 0, span = 0;
    for (const auto &q : windowxy_pairs_) {
      const double w = 1.0 / (q.s * q.s);
      const Eigen::Vector2d dl = q.l - cl, dg = q.g - cg;
      a += w * (dl.x() * dg.x() + dl.y() * dg.y()); b += w * (dl.x() * dg.y() - dl.y() * dg.x());
      info += w * dl.squaredNorm();
      span = std::max(span, (q.l - windowxy_pairs_.front().l).norm());
    }
    if (std::hypot(a, b) < 1e-9 || info <= 0) return;
    double psi = std::atan2(b, a);
    Eigen::Matrix2d R2 = Eigen::Rotation2Dd(psi).toRotationMatrix();
    Eigen::Vector2d t2 = cg - R2 * cl;
    if (simple_mode_ && simple_outlier_k_ > 0) {   // drop pairs far off the fit; refit on the next fix
      double rr = 0; for (const auto &q : windowxy_pairs_) rr += (R2 * q.l + t2 - q.g).squaredNorm();
      const double lim = std::max(simple_floor_, simple_outlier_k_ * std::sqrt(rr / static_cast<double>(n)));
      const std::size_t before = windowxy_pairs_.size();
      windowxy_pairs_.erase(std::remove_if(windowxy_pairs_.begin(), windowxy_pairs_.end(), [&](const auto &q) { return (R2 * q.l + t2 - q.g).norm() > lim; }), windowxy_pairs_.end());
      if (windowxy_pairs_.size() != before) { simple_outliers_ += static_cast<int>(before - windowxy_pairs_.size()); last_reason_ = "simple: outlier alignment pairs removed"; return; }
    }
    double chi = 0, sq = 0;
    for (const auto &q : windowxy_pairs_) { const Eigen::Vector2d r = R2 * q.l + t2 - q.g; chi += r.squaredNorm() / (q.s * q.s); sq += r.squaredNorm(); }
    const double nrms = std::sqrt(chi / (2.0 * static_cast<double>(n)));
    const double n_eff = std::clamp(span / get("windowxy_decorrelation_m"), 1.0, static_cast<double>(n));
    double sigma_yaw = std::sqrt(1.0 / info) * std::sqrt(static_cast<double>(n) / n_eff) * std::max(1.0, nrms);
    if (yaw_sigma_from_residual_) {  // unweighted: residual RMS over the VIO spread of the pairs
      double s2 = 0, rr = 0;
      for (const auto &q : windowxy_pairs_) { s2 += (q.l - cl).squaredNorm(); rr += (R2 * q.l + t2 - q.g).squaredNorm(); }
      const double rms = std::max(std::sqrt(rr / static_cast<double>(n)), get("windowxy_sigma_floor_m"));
      if (s2 > 0) sigma_yaw = rms / std::sqrt(s2) * std::sqrt(static_cast<double>(n) / n_eff);
    }
    windowxy_sigma_yaw_deg_ = sigma_yaw * 180.0 / kPi; windowxy_span_m_ = span; windowxy_nrms_ = nrms;
    windowxy_rmse_m_ = std::sqrt(sq / static_cast<double>(n)); windowxy_fit_yaw_deg_ = psi * 180.0 / kPi;
    wxy_gnss_only_yaw_deg_ = windowxy_fit_yaw_deg_; wxy_gnss_only_sigma_deg_ = windowxy_sigma_yaw_deg_;
    if (wxy_mag_done_) {  // combine with the magnetometer prior (inverse-variance on the angle) when the two agree
      const double sgy = sigma_yaw, smy = get("windowxy_mag_prior_sigma_deg") * kPi / 180.0;
      const double d = wrap(wxy_mag_psi_ - psi);
      if (std::abs(d) <= 3.0 * std::hypot(sgy, smy)) {
        psi = wrap(psi + d * sgy * sgy / (sgy * sgy + smy * smy));
        windowxy_sigma_yaw_deg_ = 1.0 / std::sqrt(1.0 / (sgy * sgy) + 1.0 / (smy * smy)) * 180.0 / kPi;
        R2 = Eigen::Rotation2Dd(psi).toRotationMatrix(); t2 = cg - R2 * cl; windowxy_fit_yaw_deg_ = psi * 180.0 / kPi;
        wxy_mag_prior_state_ = "combined";
      } else {
        wxy_mag_prior_state_ = "rejected (mag-gnss " + std::to_string(d * 180.0 / kPi) + " deg)";
      }
    }
    if (span < get("windowxy_min_span_m") || windowxy_sigma_yaw_deg_ > get("windowxy_max_yaw_sigma_deg") || (!simple_mode_ && nrms > get("windowxy_max_nrms"))) return;
    // Accept: internal ENU embedding takes yaw/translation; published odometry keeps its VIO frame.
    const Pose previous_output = compose(output_from_global_, global_pose());
    apply_map_transform({V3(t2.x(), t2.y(), map_local_.p.z()), yaw_rotation(psi)});
    output_from_global_ = compose(previous_output, inverse(global_pose()));
    heading_initialized_ = true; provisional_heading_initialized_ = false; global_translation_initialized_ = true;
    motion_map_yaw_ = psi; windowxy_aligned_t_ = g.t; yaw_hold_ref_ = psi; yaw_hold_last_t_ = g.t; z_fix_ref_ = global_pose().p.z(); z_raw_ref_ = last_raw_.p.z(); windowxy_align_source_ = wxy_mag_prior_state_ == "combined" ? "mag+gnss" : "gnss";
    for (auto &frame : frames_) { auto value = gps_at(frame.t); if (value) frame.gps = *value; }
    ++observation_version_;
    last_reason_ = "window_xy: initial alignment accepted (pairs " + std::to_string(n) + ", yaw sigma " + std::to_string(windowxy_sigma_yaw_deg_) + " deg)";
  }
  bool have_quality_for(double t) const { return quality_t_ > 0 && std::abs(quality_t_ - t) <= 1e-3; }
  bool have_signal_for(double t) const {
    return std::any_of(signals_.begin(), signals_.end(), [t](const SignalQuality &q) { return std::abs(stamp(q.header.stamp) - t) <= 1e-3; });
  }
  void complete_pending_fixes(bool timed) {
    const double wall = now().seconds();
    while (!pending_fixes_.empty()) {
      const auto &front = pending_fixes_.front();
      const double t = front.measurement.t;
      const bool complete = have_quality_for(t) && have_signal_for(t);
      if (!complete && !(timed && wall - front.received >= 0.3)) return;
      const PendingFix item = front;
      pending_fixes_.pop_front();
      if (window_xy_) windowxy_on_gps(item.measurement, item.message);
      else drift_on_gps(item.measurement, item.message);
    }
  }
  void drift_on_vio(double moved_m, double dt_s) {
    drift_travelled_ += moved_m;
    if (!drift_target_ || !drift_following_) return;
    const bool moving = dt_s > 0 && moved_m / dt_s >= drift_.config().moving_speed_mps;
    const auto current = current_map_xy_yaw();
    const auto next = nomad_localization::limit_step(current, *drift_target_, local_antenna_xy(local_), moved_m, dt_s, moving, drift_.config());
    if (next.tx == current.tx && next.ty == current.ty && next.yaw == current.yaw) return;
    set_map_xy_yaw(next);
  }
  void collect_alignment(double t) {
    if (drift_mode_ || window_xy_) return;  // drift: inside drift fit; window_xy: windowxy_try_align()
    std::optional<GPS> gps;
    if (window_xy_) {
      const double wall = now().seconds();
      if (align_gps_.empty() || gps_suspect_ || wall - align_gps_.back().t > get("gps_max_age_s")) return;
      gps = gps_at_in(align_gps_, t);
    } else {
      if (!gps_usable(now().seconds())) return;
      gps = gps_at(t);
    }
    if (!gps || (get_parameter("alignment_require_rtk_fixed").as_bool() && !gps->trusted)) return;
    if (!alignment_.empty() && t - alignment_.back().second.t < 1.0 / get("keyframe_hz")) return;
    alignment_.push_back({local_, *gps});
    while (alignment_.size() > 150) alignment_.pop_front();
    if (alignment_.size() < 8 || (last_alignment_ >= 0 && t - last_alignment_ < 1.0 / get("solve_hz"))) return;
    V3 center_local = V3::Zero(), center_global = V3::Zero();
    for (const auto &entry : alignment_) { center_local += entry.first.p + entry.first.q * lever_; center_global += entry.second.p; }
    center_local /= static_cast<double>(alignment_.size()); center_global /= static_cast<double>(alignment_.size());
    double a = 0, b = 0, span = 0, local_span = 0;
    for (const auto &entry : alignment_) {
      const V3 local = entry.first.p + entry.first.q * lever_ - center_local;
      const V3 global = entry.second.p - center_global;
      a += local.x() * global.x() + local.y() * global.y();
      b += local.x() * global.y() - local.y() * global.x();
      span = std::max(span, (entry.second.p - alignment_.front().second.p).head<2>().norm());
      local_span = std::max(local_span, (entry.first.p - alignment_.front().first.p).head<2>().norm());
    }
    if (span < get("alignment_min_span_m") || local_span < get("alignment_min_span_m") || std::hypot(a, b) < 1e-9) return;
    const Q rotation = yaw_rotation(std::atan2(b, a));
    const V3 translation = center_global - rotation * center_local;
    double error = 0;
    for (const auto &entry : alignment_)
      error += (rotation * (entry.first.p + entry.first.q * lever_) + translation - entry.second.p).head<2>().squaredNorm();
    error = std::sqrt(error / static_cast<double>(alignment_.size()));
    if (!std::isfinite(error) || error > get("alignment_max_rmse_m")) { last_reason_ = "Motion heading observation rejected by GNSS/VIO fit RMSE"; return; }
    motion_map_yaw_ = yaw(rotation); motion_heading_valid_ = true; last_alignment_ = t;
    if (heading_initialized_ && window_xy_) {
      // Slow re-alignment: only from a long enough, consistent GNSS/VIO track.
      if (span >= get("windowxy_realign_min_span_m") && local_span >= get("windowxy_realign_min_span_m")) {
        windowxy_target_yaw_ = yaw(rotation);
        last_reason_ = "window_xy: re-alignment target updated from GNSS/VIO track";
      }
      return;
    }
    if (!heading_initialized_ && window_xy_) {
      // VIO-referenced alignment: the internal ENU embedding takes the fitted
      // yaw/translation, the published odometry keeps its VIO frame (re-anchored).
      const Pose previous_output = compose(output_from_global_, global_pose());
      apply_map_transform({translation, rotation});
      output_from_global_ = compose(previous_output, inverse(global_pose()));
      heading_initialized_ = true; provisional_heading_initialized_ = false;
      global_translation_initialized_ = true; windowxy_target_yaw_ = yaw(rotation);
      for (auto &frame : frames_) { auto value = gps_at(frame.t); if (value) frame.gps = *value; }
      ++observation_version_;
      last_reason_ = "window_xy: GNSS/VIO motion alignment done; GNSS xy residuals enter the Ceres window from now";
    } else if (!heading_initialized_) {
      apply_map_transform({translation, rotation}); heading_initialized_ = true;
      provisional_heading_initialized_ = false;
      last_reason_ = "Global yaw initialized by GNSS/VIO motion; output was already active before alignment";
    } else last_reason_ = "GNSS/VIO motion supplied a soft yaw observation for the Ceres window";
  }
  static V3 interp_hist(const std::deque<std::pair<double, V3>> &h, double t, bool &ok) {
    ok = false;
    if (h.size() < 2 || t < h.front().first || t > h.back().first) return V3::Zero();
    auto it = std::lower_bound(h.begin(), h.end(), t, [](const auto &a, double x) { return a.first < x; });
    if (it == h.begin()) { ok = true; return it->second; }
    const auto &b = *it, &a = *(it - 1);
    const double w = b.first > a.first ? (t - a.first) / (b.first - a.first) : 1.;
    ok = true; return a.second + w * (b.second - a.second);
  }
  void guard_imu(double t, const sensor_msgs::msg::Imu &m, const V3 &gyro, const V3 &acc) {
    const Q q(m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z);
    if (!acc.allFinite() || !gyro.allFinite() || std::abs(q.norm() - 1.) > .1) return;
    const Q qn = q.normalized();
    V3 aw = qn * acc;
    if (std::abs(aw.z() - guard_g_) < 1.) guard_g_ = .999 * guard_g_ + .001 * aw.z();
    aw.z() -= guard_g_;
    if (bridge_gyro_topic_.empty()) {
      guard_yaw_rate_ = (qn * gyro).z(); guard_yaw_rate_t_ = t;
      if (yaw_int_t_ > 0 && t > yaw_int_t_) yaw_int_ += guard_yaw_rate_ * std::min(t - yaw_int_t_, .1);
      if (yaw_int_t_ < 0 || t > yaw_int_t_) yaw_int_t_ = t;
    }
    if (guard_imu_t_ > 0 && t > guard_imu_t_) guard_imu_cum_ += aw * std::min(t - guard_imu_t_, .05);
    if (guard_imu_t_ < 0 || t > guard_imu_t_) { guard_imu_t_ = t; guard_imu_.emplace_back(t, guard_imu_cum_); }
    while (guard_imu_.size() > 2 && t - guard_imu_.front().first > guard_window_s_ + 3.) guard_imu_.pop_front();
  }
  // VINS midpoint method (3/10 meeting slide 6), bias b_g/b_a held from the last healthy VIO:
  //   gamma_{i+1} = gamma_i (x) [1, 1/4 (w_i + w_{i+1} - 2 b_g) dt]
  //   beta_{i+1}  = beta_i + 1/2 [R(gamma_i)(a_i - b_a) + R(gamma_{i+1})(a_{i+1} - b_a)] dt
  //   alpha_{i+1} = alpha_i + 1/2 (beta_i + beta_{i+1}) dt
  void pre_reset_jac() { pre_Jaa_.setZero(); pre_Jba_.setZero(); pre_bg0_ = bg_; pre_ba0_ = ba_; }
  void on_preint_imu(double t, const V3 &w, const V3 &a) {
    const double an = a.norm();
    if (an > 8.5 && an < 11.) grav_ += (an - grav_) * .0005;
    imu_acc_hist_.emplace_back(t, a);
    while (imu_acc_hist_.size() > 2 && t - imu_acc_hist_.front().first > 3.) imu_acc_hist_.pop_front();
    imu_wsum_ += w; ++imu_wn_;
    const double dt = t - imu_last_t_;
    if (imu_last_t_ > 0 && dt > 0 && dt <= .05 && an > 5. && an < 15. && imu_last_a_.norm() > 5.) {
      const V3 half = .25 * (imu_last_w_ + w - 2. * bg_) * dt;
      const Q dq = Q(1., half.x(), half.y(), half.z()).normalized();
      const Q g1 = (pre_gamma_ * dq).normalized();
      const V3 am = .5 * (pre_gamma_ * (imu_last_a_ - ba_) + g1 * (a - ba_));
      const V3 b1 = pre_beta_ + am * dt;
      const Eigen::Matrix3d dJ = -.5 * (pre_gamma_.toRotationMatrix() + g1.toRotationMatrix()) * dt, Jb1 = pre_Jba_ + dJ;
      pre_Jaa_ += .5 * (pre_Jba_ + Jb1) * dt; pre_Jba_ = Jb1;
      pre_alpha_ += .5 * (pre_beta_ + b1) * dt; pre_beta_ = b1; pre_gamma_ = g1; pre_dt_ += dt; ++preint_samples_;
      if (bridge_active_ && fail_opt_ && window_xy_) {
      // same midpoint step in the world frame for the output between solves
      const Q q1 = (bridge_q_ * dq).normalized();
      if (fail_out_cv_) {  // output between solves: gyro rotation + constant (window-mean) velocity, no accelerometer
        V3 v1 = (q1 * bridge_q_.conjugate()) * bridge_v_; v1.z() = 0;
        bridge_p_ += .5 * (bridge_v_ + v1) * dt; bridge_v_ = v1; bridge_q_ = q1;
      } else {
      const V3 aw = .5 * (bridge_q_ * (imu_last_a_ - ba_) + q1 * (a - ba_)) - V3(0, 0, grav_);
      const V3 v1 = bridge_v_ + aw * dt;
      bridge_p_ += .5 * (bridge_v_ + v1) * dt; bridge_v_ = v1; bridge_q_ = q1;
      }
      if (bridge_v_.norm() > guard_max_speed_) bridge_v_ *= guard_max_speed_ / bridge_v_.norm();
      }
    }
    if (dt > 0 || imu_last_t_ < 0) { imu_last_t_ = t; imu_last_w_ = w; imu_last_a_ = a; }
  }
  // Bias from healthy VIO (Basalt world is gravity aligned, z up): b_g = gyro - VIO body rate, b_a = acc - R^T(VIO accel + g); 30 s time constant.
  void preint_bias(double t, const Pose &raw) {
    if (!bias_q_hist_.empty() && t - bias_q_hist_.back().first > .25) { bias_p_hist_.clear(); bias_q_hist_.clear(); imu_wsum_.setZero(); imu_wn_ = 0; }
    if (!bias_q_hist_.empty()) {
      const double dt = t - bias_q_hist_.back().first;
      if (dt > 0 && dt <= .2 && imu_wn_ > 0) {
        const Eigen::AngleAxisd d(bias_q_hist_.back().second.conjugate() * raw.q);
        const V3 wv = d.axis() * d.angle() / dt;
        bg_ += (imu_wsum_ / imu_wn_ - wv - bg_) * std::min(1., dt / 30.);
      }
    }
    imu_wsum_.setZero(); imu_wn_ = 0;
    bias_p_hist_.emplace_back(t, raw.p); bias_q_hist_.emplace_back(t, raw.q);
    while (bias_p_hist_.size() > 2 && t - bias_p_hist_.front().first > 2.) bias_p_hist_.pop_front();
    while (bias_q_hist_.size() > 2 && t - bias_q_hist_.front().first > 2.) bias_q_hist_.pop_front();
    bool o0 = false, o1 = false, o2 = false;
    const V3 p0 = interp_hist(bias_p_hist_, t, o0), p1 = interp_hist(bias_p_hist_, t - .5, o1), p2 = interp_hist(bias_p_hist_, t - 1., o2);
    if (!o0 || !o1 || !o2) return;
    const V3 aw = ((p0 - p1) / .5 - (p1 - p2) / .5) / .5;  // world accel at t - 0.5
    V3 am = V3::Zero(); int n = 0;
    for (const auto &h : imu_acc_hist_) if (std::abs(h.first - (t - .5)) <= .05) { am += h.second; ++n; }
    if (!n) return;
    Q qm = bias_q_hist_.front().second;
    for (const auto &h : bias_q_hist_) if (h.first <= t - .5) qm = h.second;
    const double dt = bias_p_hist_.size() > 1 ? t - bias_p_hist_[bias_p_hist_.size() - 2].first : .1;
    if (dt <= 0 || dt > .25) return;
    ba_ += (am / n - qm.conjugate() * (aw + V3(0, 0, grav_)) - ba_) * std::min(1., std::max(0., dt) / 30.); ++bias_updates_;
  }
  // OAK gyro is in the Basalt body frame: world yaw rate = (fused orientation * gyro).z
  void on_bridge_gyro(const sensor_msgs::msg::Imu &m) {
    const V3 gyro(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
    if (!gyro.allFinite()) return;
    Q q;
    if (bridge_active_) q = bridge_q_;
    else if (!guard_good_.empty()) q = guard_good_.back().q;
    else return;
    const double t = stamp(m.header.stamp);
    guard_yaw_rate_ = (q.normalized() * gyro).z(); guard_yaw_rate_t_ = t; ++bridge_gyro_msgs_;
    const V3 acc(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
    if (fail_preint_ && acc.allFinite()) on_preint_imu(t, gyro, acc);
    if (yaw_int_t_ > 0 && t > yaw_int_t_) yaw_int_ += guard_yaw_rate_ * std::min(t - yaw_int_t_, .1);
    if (yaw_int_t_ < 0 || t > yaw_int_t_) yaw_int_t_ = t;
  }
  void guard_bad(double t, const std::string &reason) {
    if (guard_last_bad_ < 0 || t - guard_last_bad_ > 1.0) {
      ++guard_events_; RCLCPP_ERROR(get_logger(), "[VIO_GUARD] %s", reason.c_str());
    }
    guard_last_bad_ = t; guard_reason_ = reason;
  }
  void guard_vio(double t, const V3 &p) {
    if (!guard_raw_.empty() && t <= guard_raw_.back().first) return;
    guard_raw_.emplace_back(t, p);
    while (guard_raw_.size() > 2 && t - guard_raw_.front().first > 1.5) guard_raw_.pop_front();
    bool ok = false; const V3 old = interp_hist(guard_raw_, t - .5, ok);
    if (!ok) return;
    const V3 v = (p - old) / .5;
    guard_vel_.emplace_back(t, v);
    while (guard_vel_.size() > 2 && t - guard_vel_.front().first > guard_window_s_ + 1.) guard_vel_.pop_front();
    guard_last_speed_ = v.norm();
    if (guard_last_speed_ > guard_max_speed_) {
      guard_bad(t, "VIO speed " + std::to_string(guard_last_speed_) + " m/s > " + std::to_string(guard_max_speed_)); return;
    }
    bool okv = false, oki0 = false, oki1 = false;
    const V3 v0 = interp_hist(guard_vel_, t - guard_window_s_, okv);
    const V3 c1 = interp_hist(guard_imu_, t, oki1), c0 = interp_hist(guard_imu_, t - guard_window_s_, oki0);
    if (!okv || !oki0 || !oki1) return;
    guard_last_dvv_ = (v - v0).norm(); guard_last_dvi_ = (c1 - c0).norm();
    if (guard_last_dvv_ > guard_ratio_ * guard_last_dvi_ + guard_margin_) {
      if (guard_cand_since_ < 0) guard_cand_since_ = t;
      if (t - guard_cand_since_ >= guard_hold_s_)
        guard_bad(t, "VIO dv " + std::to_string(guard_last_dvv_) + " m/s > " + std::to_string(guard_ratio_) + " x IMU dv " +
            std::to_string(guard_last_dvi_) + " + " + std::to_string(guard_margin_));
    } else guard_cand_since_ = -1;
  }
  // s = 0 frame: added every keyframe period while VIO is failed; GNSS still attached, linked by IMU yaw + constant velocity.
  void bridge_frame(double t) {
    if (frames_.empty()) return;
    if (t - frames_.back().t < 1.0 / get("keyframe_hz")) return;
    Frame frame = frames_.back();
    frame.dt = t - frames_.back().t; frame.t = t; frame.imu_link = true;
    frame.preint = fail_preint_ && pre_dt_ > .05; frame.has_v = fail_preint_;
    frame.pre_alpha = pre_alpha_; frame.pre_beta = pre_beta_; frame.pre_gamma = pre_gamma_; frame.pre_dt = pre_dt_;
    frame.pre_Jaa = pre_Jaa_; frame.pre_Jba = pre_Jba_; frame.pre_bg0 = pre_bg0_; frame.pre_ba0 = pre_ba0_;
    frame.v = {bridge_v_.x(), bridge_v_.y(), bridge_v_.z()};
    pre_alpha_.setZero(); pre_beta_.setZero(); pre_gamma_ = Q::Identity(); pre_dt_ = 0; pre_reset_jac();
    frame.dyaw = wrap(yaw_int_ - fail_frame_yaw_); fail_frame_yaw_ = yaw_int_;
    frame.gps = (window_xy_ && !heading_initialized_) ? std::nullopt : gps_at(t);
    set(frame, Pose{bridge_p_, bridge_q_});
    frames_.push_back(frame); ++observation_version_; ++fail_frames_;
    while (frames_.size() > 2 && t - frames_.front().t > get("window_s")) frames_.pop_front();
  }
  void bridge_step(double t) {
    if (!bridge_active_) {
      if (!heading_initialized_ || !have_position_ || guard_good_.empty()) return;
      const auto &last = guard_good_.back();
      bridge_p_ = last.p; bridge_q_ = last.q; bridge_v_.setZero();
      for (const auto &g : guard_good_) if (last.t - g.t >= .9 && last.t - g.t <= 2.) { bridge_v_ = (last.p - g.p) / (last.t - g.t); }
      bridge_v_.z() = 0;
      if (bridge_v_.norm() > guard_max_speed_) bridge_v_ *= guard_max_speed_ / bridge_v_.norm();
      // advance from the last good VIO sample to now with constant velocity (bounded)
      bridge_p_ += bridge_v_ * std::clamp(t - last.t, 0., 3.);
      bridge_t_ = t; bridge_started_ = t; bridge_gps_t_ = last_gps_sample_ ? last_gps_sample_->t : -1;
      out_off_p_.setZero(); out_off_q_ = Q::Identity(); bias_prior_bg_ = bg_; bias_prior_ba_ = ba_;
      bridge_active_ = true; ++bridge_events_; bridge_gps_updates_ = 0; fail_frame_yaw_ = yaw_int_;
      // keep pre_*: it already integrates from the last VIO keyframe, so the first s = 0 link spans exactly that gap
      if (fail_preint_ && !frames_.empty()) { auto &b = frames_.back(); b.has_v = true; b.v = {bridge_v_.x(), bridge_v_.y(), bridge_v_.z()}; }
      RCLCPP_WARN(get_logger(), "[VIO_BRIDGE] start: IMU yaw + GNSS xy from last good VIO (%.1f s old, v %.2f m/s)", t - last.t, bridge_v_.norm());
    }
    if (fail_opt_ && window_xy_ && fail_preint_ && imu_last_t_ > 0 && t - imu_last_t_ < .2) {  // motion integrated per IMU sample in on_preint_imu
      const double dts = std::clamp(t - bridge_t_, 0., .2);
      bridge_t_ = t; bridge_frame(t);
      if (fail_smooth_s_ > 0) {
        const double k = std::exp(-dts / fail_smooth_s_);
        out_off_p_ *= k; out_off_q_ = Q::Identity().slerp(k, out_off_q_).normalized();
      } else { out_off_p_.setZero(); out_off_q_ = Q::Identity(); }
      local_ = compose(inverse(map_local_), Pose{bridge_p_ + out_off_p_, (out_off_q_ * bridge_q_).normalized()}); return;
    }
    const double dt = std::clamp(t - bridge_t_, 0., .2); bridge_t_ = t;
    const double rate = (guard_yaw_rate_t_ > 0 && std::abs(t - guard_yaw_rate_t_) < .5) ? guard_yaw_rate_ : 0.;
    const Q dq = yaw_rotation(rate * dt);
    bridge_q_ = (dq * bridge_q_).normalized(); bridge_v_ = dq * bridge_v_;
    bridge_p_ += bridge_v_ * dt;
    if (fail_opt_ && window_xy_) { bridge_frame(t); if (!gps_usable(t)) bridge_v_ *= std::exp(-dt / 3.); local_ = compose(inverse(map_local_), Pose{bridge_p_, bridge_q_}); return; }
    if (last_gps_sample_ && last_gps_sample_->t > bridge_gps_t_ + 1e-6 && gps_usable(t)) {
      const double dtg = bridge_gps_t_ > 0 ? std::clamp(last_gps_sample_->t - bridge_gps_t_, .2, 2.) : 1.;
      bridge_gps_t_ = last_gps_sample_->t;
      const double sigma = std::max(.5, last_gps_sample_->sigma.head<2>().maxCoeff());
      const double w = std::min(1., 1.5 / sigma);
      V3 e = last_gps_sample_->p - (bridge_p_ + bridge_q_ * lever_); e.z() = 0;
      bridge_p_ += .5 * w * e; bridge_v_ += .3 * w * e / dtg; bridge_v_.z() = 0;
      if (bridge_v_.norm() > guard_max_speed_) bridge_v_ *= guard_max_speed_ / bridge_v_.norm();
      ++bridge_gps_updates_;
    } else if (!gps_usable(t)) {
      bridge_v_ *= std::exp(-dt / 3.);
    }
    local_ = compose(inverse(map_local_), Pose{bridge_p_, bridge_q_});
  }
  void on_vio(const Odom &m) {
    const double t = stamp(m.header.stamp);
    Pose raw = read(m.pose.pose);
    if (!valid_time(t, get("vio_stale_s")) || t <= last_vio_ || !finite_pose(raw)) {
      ++rejected_vio_; last_reason_ = "VIO timestamp or pose invalid; no automatic process restart"; return;
    }
    raw.q.normalize();
    if (vio_guard_) guard_vio(t, raw.p);

    const bool healthy_before = vio_healthy(now().seconds());
    bool discontinuity = false;
    Pose delta;
    if (have_raw_) {
      delta = compose(inverse(last_raw_), raw);
      const double dt = t - last_vio_;
      discontinuity = delta.p.norm() > get("vio_max_speed_mps") * dt + get("vio_jump_margin_m") ||
          Eigen::AngleAxisd(delta.q).angle() > get("vio_max_rotation_rate_rps") * dt + .05;
      const bool stationary = healthy_before && !discontinuity && dt > 0. &&
          delta.p.norm() / dt <= get("heading_reset_max_speed_mps") &&
          Eigen::AngleAxisd(delta.q).angle() / dt <= get("heading_reset_max_rotation_rps");
      if (!stationary) stationary_since_ = -1.;
      else if (stationary_since_ < 0.) stationary_since_ = t;
    }
    const double drift_moved = (have_raw_ && healthy_before && !discontinuity) ? delta.p.norm() : 0.0;
    const double drift_dt = have_raw_ ? t - last_vio_ : 0.0;
    // A late (stale-by-arrival) but continuous VIO sample is not a reset: keep its delta instead of re-anchoring,
    // otherwise the rotation of that step is dropped (fast turns raise Basalt latency above vio_stale_s).
    const bool late_but_continuous = stale_keep_delta_ && have_raw_ && !healthy_before && !discontinuity && !vio_failed_ &&
        t - last_vio_ <= get("vio_stale_keep_max_gap_s");
    if (late_but_continuous) { local_ = compose(local_, delta); ++late_vio_kept_; }
    else if (!have_raw_ || !healthy_before || discontinuity) {
      const bool restarting = have_raw_ || accepted_vio_ > 0;
      if (discontinuity) ++rejected_vio_;
      anchor_raw(raw, restarting);
    } else local_ = compose(local_, delta);
    if (fail_preint_ && !bridge_active_) {
      const bool bias_ok = healthy_before && !discontinuity && !vio_failed_ && guard_cand_since_ < 0 && (guard_last_bad_ < 0 || t - guard_last_bad_ > 3.);
      if (bias_ok) preint_bias(t, raw); else { bias_p_hist_.clear(); bias_q_hist_.clear(); imu_wsum_.setZero(); imu_wn_ = 0; }
    }
    if (vio_guard_ && healthy_before && !discontinuity && guard_cand_since_ < 0 && (guard_last_bad_ < 0 || t - guard_last_bad_ > 3.)) {
      const Pose g = global_pose(); guard_good_.push_back({t, g.p, g.q});
      while (guard_good_.size() > 2 && t - guard_good_.front().t > 5.) guard_good_.pop_front();
    }
    last_raw_ = raw; last_vio_ = t; ++accepted_vio_;
    if (drift_mode_ && drift_moved > 0) drift_on_vio(drift_moved, drift_dt);
    if (window_xy_ && drift_moved > 0) drift_travelled_ += drift_moved;
    adopt_initial_heading(now().seconds());
    collect_alignment(t);
    if (viewer_vio_needs_anchor_ || !viewer_vio_frame_.initialized()) anchor_viewer_vio();
    update_vio_only_duration(now().seconds());
    // Healthy VIO is the attitude source. The external gyro only receives an
    // attitude seed here; it is not fused a second time into healthy VIO.
    heading_->seed(t, global_pose().q, heading_initialized_ || motion_heading_valid_);
    const Pose global = global_pose();
    if (gps_usable(now().seconds())) disagreement_ = (global.p + global.q * lever_ - last_gps_sample_->p).head<2>().norm();
    if (!(fail_opt_ && bridge_active_) && (frames_.empty() || t - frames_.back().t >= 1.0 / get("keyframe_hz"))) {
      Frame frame;
      frame.t = t; frame.raw = raw; frame.local = local_; frame.gps = (window_xy_ && !heading_initialized_) ? std::nullopt : gps_at(t);
      frame.dt = frames_.empty() ? .2 : t - frames_.back().t;
      frame.delta = frames_.empty() ? Pose{} : compose(inverse(frames_.back().raw), raw);
      set(frame, global); frames_.push_back(frame);
      pre_alpha_.setZero(); pre_beta_.setZero(); pre_gamma_ = Q::Identity(); pre_dt_ = 0; pre_reset_jac();  // preintegration restarts at each keyframe
      ++observation_version_;
      while (frames_.size() > 2 && t - frames_.front().t > get("window_s")) frames_.pop_front();
    }
    Odom aligned = m;
    aligned.header.frame_id = local_id_; aligned.child_frame_id = body_id_;
    aligned.pose.pose = message(compose(output_from_global_, compose(map_local_, compose(raw_local_, raw))));
    raw_pub_->publish(aligned);
  }
  void update_fallback(double t, const HeadingEstimate &heading, bool use_heading) {
    Pose global = global_pose();
    if (use_heading) global.q = heading.q_world_reference.normalized();
    // Empty velocity topic means hold the latest measured GNSS position. An
    // optional ENU velocity is used only while both it and the fix remain fresh.
    if (gnss_position_fallback_ && gps_usable(t)) {
      V3 antenna = last_gps_sample_->p;
      if (last_velocity_ > 0 && t - last_velocity_ >= 0 && t - last_velocity_ <= get("gnss_velocity_max_age_s"))
        antenna += velocity_ * std::max(0.0, t - last_gps_sample_->t);
      global.p = antenna - global.q * lever_;
      have_position_ = true;
    }
    local_ = compose(inverse(map_local_), global);
  }
  void publish_tick() {
    const double t = now().seconds();
    if (drift_mode_ || window_xy_) complete_pending_fixes(true);
    if (gps_available_ && !gps_usable(t)) gps_failure("GNSS stream expired; window GPS residuals/cache removed without pose rollback");
    collect_solve_result(t);
    update_vio_failure(t);
    const bool vio = vio_healthy(t), gps = gps_usable(t) && !vio_failed_ && (vio || gnss_position_fallback_);
    update_vio_only_duration(t);
    adopt_initial_heading(t);
    const auto heading = heading_->estimate(t);
    const bool heading_input_fresh =
        (heading.source == nomad_localization::HeadingSource::GYRO && heading.gyro_fresh) ||
        (heading.source == nomad_localization::HeadingSource::MAGNETOMETER && heading.mag_fresh);
    const bool fallback_heading_valid = heading.valid && heading_input_fresh &&
        (heading_config_.extrinsics_confirmed || heading_config_.allow_uncalibrated);
    if (!vio) update_fallback(t, heading, fallback_heading_valid);
    position_valid_ = vio || gps;
    orientation_valid_ = vio || fallback_heading_valid;
    global_position_valid_ = position_valid_ && datum_initialized_ && global_translation_initialized_;
    global_heading_valid_ = vio ? (heading_initialized_ || motion_heading_valid_) :
        (fallback_heading_valid && heading.global_heading_valid);
    source_ = vio ? (gps ? "VIO+GNSS" : "VIO") :
        (gps ? (fallback_heading_valid ? "GNSS+IMU/MAG" : "GNSS") : (fallback_heading_valid ? "IMU/MAG" : "NONE"));
    if (vio_failed_) { position_valid_ = false; orientation_valid_ = false; global_position_valid_ = false; global_heading_valid_ = false; }
    if (vio_guard_ && window_xy_ && vio_failed_) bridge_step(t); else if (bridge_active_) {
      bridge_active_ = false; RCLCPP_WARN(get_logger(), "[VIO_BRIDGE] end after %.1f s; VIO re-attached at bridged pose", t - bridge_started_);
    }
    if (bridge_active_) {
      position_valid_ = true; orientation_valid_ = true; global_heading_valid_ = true;
      global_position_valid_ = datum_initialized_ && global_translation_initialized_;
      source_ = gps_usable(t) ? "IMU+GNSS(bridge)" : "IMU(bridge)";
    }
    state_ = vio_failed_ ? (vio_failure_clear_since_ >= 0 ? "VIO_RECOVERING" : "VIO_FAILED") : vio ? (gps ? "FUSED" : "VIO_ONLY") :
        (gps ? (fallback_heading_valid ? "GNSS_HEADING" : "GNSS_ONLY") : (have_position_ ? "NO_POSITION" : "WAITING"));
    if (!vio && !fallback_heading_valid) heading_reason_ = "No fresh external gyro/MAG attitude; last orientation held and invalid";
    else if (provisional_heading_initialized_ && !heading_initialized_)
      heading_reason_ = "Provisional initial MAG direction; calibration unconfirmed, GNSS/VIO motion can refine it";
    else if (!heading_initialized_ && !mag_seen_) heading_reason_ = "MAG absent; temporary yaw is not a global heading";
    else if (!heading_initialized_ && mag_seen_ && !heading_config_.allow_uncalibrated &&
        (!heading_config_.calibration_confirmed || !heading_config_.extrinsics_confirmed))
      heading_reason_ = "MAG received but calibration/extrinsics unconfirmed; global yaw remains provisional";
    else heading_reason_ = heading.last_rejection;
    publish_pose(t);
    publish_status(t, heading);
  }
  void publish_pose(double t) {
    if (window_xy_ && hold_until_aligned_ && !heading_initialized_) return;  // heading unknown: do not draw a provisional path
    const Pose global = global_pose();
    const Pose primary = compose(output_from_global_, global);
    Odom output;
    output.header.stamp = rclcpp::Time(static_cast<std::int64_t>(t * 1e9));
    output.header.frame_id = local_id_; output.child_frame_id = body_id_; output.pose.pose = message(primary);
    for (int i = 0; i < 6; ++i) {
      const bool valid = i < 3 ? position_valid_ : orientation_valid_;
      output.pose.covariance[7 * i] = valid ? 1.0 : 1e6;
      output.twist.covariance[7 * i] = 1e6;
    }
    odom_pub_->publish(output);
    publish_public_output(output, primary);
    output.header.frame_id = frame_id_; output.pose.pose = message(global); global_pub_->publish(output);
    output.header.frame_id = raw_local_id_; output.pose.pose = message(local_); local_pub_->publish(output);
    if (position_valid_ && (path_.poses.empty() || t - stamp(path_.poses.back().header.stamp) >= .19)) {
      geometry_msgs::msg::PoseStamped point;
      point.header.frame_id = local_id_; point.header.stamp = output.header.stamp; point.pose = message(primary);
      path_.poses.push_back(point);
      if (path_.poses.size() > static_cast<std::size_t>(integer("path_max_points"))) path_.poses.erase(path_.poses.begin());
    }
    path_.header.frame_id = local_id_; path_.header.stamp = output.header.stamp; path_pub_->publish(path_);
  }
  void publish_public_output(const Odom &imu_output, const Pose &primary) {
    nomad_localization::PoseCovariance imu_covariance;
    for (int row = 0; row < 6; ++row) for (int col = 0; col < 6; ++col)
      imu_covariance(row, col) = imu_output.pose.covariance[6 * row + col];
    const auto common = public_adapter_->make(primary.p, primary.q,
        position_valid_ && public_frame_contract_valid_, orientation_valid_ && public_frame_contract_valid_, imu_covariance);
    Odom output;
    output.header.stamp = imu_output.header.stamp;
    output.header.frame_id = nomad_localization::kPublicFrameId;
    output.child_frame_id = nomad_localization::kPublicChildFrameId;
    if (common.pose_finite) last_public_pose_ = {common.p_world_base, common.q_world_base};
    output.pose.pose = message(last_public_pose_);
    for (int row = 0; row < 6; ++row) for (int col = 0; col < 6; ++col) {
      output.pose.covariance[6 * row + col] = common.pose_covariance(row, col);
      output.twist.covariance[6 * row + col] = common.twist_covariance(row, col);
    }
    // No base velocity is estimated in this adapter. A zero numeric twist
    // with the helper's large covariance is explicitly marked invalid below.
    public_odom_pub_->publish(output);
    ModuleStatus status;
    status.header = output.header;
    status.state = !common.pose_finite ? ModuleStatus::FAULT : (common.ready ? ModuleStatus::READY : ModuleStatus::WAITING);
    status.valid_for.sec = 0; status.valid_for.nanosec = 300000000U;
    status.detail = "mode=" + state_ + ";position_valid=" + flag(position_valid_) +
        ";orientation_valid=" + flag(orientation_valid_) +
        ";base_to_imu_extrinsics_confirmed=" + flag(common.base_imu_transform_confirmed) +
        ";reference_frame_valid=" + flag(public_frame_contract_valid_) +
        ";global_heading_valid=" + flag(global_heading_valid_) +
        ";twist_valid=false;covariance=conservative_placeholder_not_calibrated_posterior";
    public_status_pub_->publish(status);
    if (common.ready) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = output.header;
      transform.child_frame_id = output.child_frame_id;
      transform.transform.translation.x = common.p_world_base.x();
      transform.transform.translation.y = common.p_world_base.y();
      transform.transform.translation.z = common.p_world_base.z();
      transform.transform.rotation = output.pose.pose.orientation;
      public_tf_->sendTransform(transform);
    }
  }
  void publish_status(double t, const HeadingEstimate &heading) {
    diagnostic_msgs::msg::DiagnosticArray output;
    output.header.stamp = rclcpp::Time(static_cast<std::int64_t>(std::max(0.0, t) * 1e9));
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "fusion"; status.hardware_id = "external_vio_gnss"; status.message = state_;
    status.level = position_valid_ && orientation_valid_ ? 0 : 1;
    auto add = [&](const std::string &key, const std::string &value) {
      diagnostic_msgs::msg::KeyValue item; item.key = key; item.value = value; status.values.push_back(item);
    };
    add("mode", state_); add("source", source_); add("reason", last_reason_);
    add("heading_reason", heading_reason_);
    add("output_frame", local_id_); add("output_coordinates", "fixed_local_anchor_fused_pose_metres");
    add("position_valid", flag(position_valid_)); add("orientation_valid", flag(orientation_valid_));
    add("global_position_valid", flag(global_position_valid_)); add("global_heading_valid", flag(global_heading_valid_));
    add("heading_provisional", flag(!global_heading_valid_ && orientation_valid_ &&
        (provisional_heading_initialized_ || heading.using_uncalibrated)));
    add("datum_initialized", flag(datum_initialized_)); add("datum_mode", datum_mode_);
    add("epoch", std::to_string(epoch_)); add("vio_epoch", std::to_string(external_epoch_));
    add("vio_failed", flag(vio_failed_)); add("vio_failure_reason", vio_failure_reason_);
    add("vio_failure_events", std::to_string(vio_failure_events_)); add("vio_numerical_failures_total", std::to_string(vio_failures_total_));
    add("vio_health_age_s", std::to_string(age(t, last_vio_health_)));
    add("reanchors", std::to_string(reanchors_)); add("late_vio_kept", std::to_string(late_vio_kept_)); add("restarts", "0"); add("auto_restart", "false");
    add("vio_age_s", std::to_string(age(t, last_vio_)));
    add("gnss_age_s", std::to_string(last_gps_sample_ ? age(t, last_gps_sample_->t) : -1));
    add("gyro_age_s", std::to_string(heading.gyro_age_s)); add("mag_age_s", std::to_string(heading.mag_age_s));
    add("heading_age_s", std::to_string(heading.heading_age_s));
    add("heading_source", nomad_localization::headingSourceName(heading.source));
    add("heading_using_uncalibrated", flag(heading.using_uncalibrated ||
        (provisional_heading_initialized_ && !heading_initialized_)));
    add("mag_last_rejection", heading.last_rejection);
    add("mag_calibration_confirmed", flag(heading.calibration_confirmed));
    add("zed_to_reference_rotation_confirmed", flag(heading.extrinsics_confirmed));
    add("antenna_offset_confirmed", flag(antenna_confirmed_));
    add("calibration_confirmed", flag(heading.calibration_confirmed && heading.extrinsics_confirmed && antenna_confirmed_));
    add("gps_accepted", std::to_string(accepted_gps_)); add("vio_accepted", std::to_string(accepted_vio_));
    add("rejected_gps", std::to_string(rejected_gps_)); add("rejected_vio", std::to_string(rejected_vio_));
    add("rejected_mag", std::to_string(rejected_mag_)); add("rejected_imu", std::to_string(rejected_imu_)); add("bridge_gyro_msgs", std::to_string(bridge_gyro_msgs_));
    add("cleared_gps", std::to_string(cleared_gps_)); add("solves", std::to_string(solves_));
    add("discarded_solves", std::to_string(discarded_solves_));
    add("solve_ms", std::to_string(solve_ms_)); add("raw_vio_gps_disagreement_m", std::to_string(disagreement_));
    add("gnss_healthy", flag(gps_usable(t) && trusted(t)));
    add("gnss_fusion_mode", drift_mode_ ? "drift_correction" : window_xy_ ? "window_xy" : "window");
    if (window_xy_) {
      add("gnss_sigma_m", std::to_string(windowxy_last_sigma_));
      add("windowxy_aligned", flag(heading_initialized_));
      int with_gps = 0; for (const auto &frame : frames_) with_gps += frame.gps.has_value();
      add("windowxy_frames_with_gnss", std::to_string(with_gps));
      add("windowxy_pairs", std::to_string(windowxy_pairs_.size()));
      add("windowxy_fit_yaw_deg", std::to_string(windowxy_fit_yaw_deg_));
      add("windowxy_fit_sigma_yaw_deg", std::to_string(windowxy_sigma_yaw_deg_));
      add("windowxy_fit_span_m", std::to_string(windowxy_span_m_));
      add("windowxy_fit_nrms", std::to_string(windowxy_nrms_));
      add("windowxy_fit_rmse_m", std::to_string(windowxy_rmse_m_));
      add("windowxy_aligned_t", std::to_string(windowxy_aligned_t_));
      if (motion_map_yaw_) add("windowxy_alignment_yaw_deg", std::to_string(*motion_map_yaw_ * 180.0 / kPi));
      // Field viewer (relay forwards viewer_* first): latest GNSS in the published output frame and in ENU.
      if (last_gps_sample_) {
        const V3 g = last_gps_sample_->p;
        const V3 o = output_from_global_.q * g + output_from_global_.p;
        add("viewer_wxy_gnss_t", std::to_string(last_gps_sample_->t));
        add("viewer_wxy_gnss_out_x", std::to_string(o.x())); add("viewer_wxy_gnss_out_y", std::to_string(o.y()));
        add("viewer_wxy_gnss_enu_x", std::to_string(g.x())); add("viewer_wxy_gnss_enu_y", std::to_string(g.y()));
        add("viewer_wxy_gnss_sigma_m", std::to_string(last_gps_sample_->sigma.x()));
      }
      add("viewer_wxy_aligned", flag(heading_initialized_));
      add("viewer_wxy_pairs", std::to_string(windowxy_pairs_.size()));
      add("viewer_wxy_fit_sigma_yaw_deg", std::to_string(windowxy_sigma_yaw_deg_));
      add("viewer_wxy_fit_span_m", std::to_string(windowxy_span_m_));
      add("viewer_wxy_fit_yaw_deg", std::to_string(windowxy_fit_yaw_deg_));
      add("viewer_wxy_aligned_t", std::to_string(windowxy_aligned_t_));
      add("viewer_wxy_align_source", windowxy_align_source_);
      add("viewer_wxy_initial_yaw_mode", get_parameter("windowxy_initial_yaw").as_string());
      add("viewer_wxy_mag_spread_deg", std::to_string(windowxy_mag_spread_deg_));
      add("viewer_wxy_mag_prior", wxy_mag_prior_state_);
      add("viewer_wxy_mag_yaw_deg", wxy_mag_done_ ? std::to_string(wxy_mag_psi_ * 180.0 / kPi) : "nan");
      add("viewer_wxy_gnss_only_yaw_deg", std::to_string(wxy_gnss_only_yaw_deg_));
      add("viewer_wxy_gnss_only_sigma_deg", std::to_string(wxy_gnss_only_sigma_deg_));
      add("viewer_wxy_pair_resets", std::to_string(wxy_pair_resets_));
      add("gnss_gate", flag(gate_on_)); add("gnss_gate_blocked", flag(gate_blocked_)); add("gnss_gate_reason", gate_reason_);
      add("gnss_gate_rejected", std::to_string(gate_rejected_)); add("gnss_gate_blocks", std::to_string(gate_blocks_));
      add("gnss_gate_mismatch_m", std::to_string(gate_last_mismatch_));
      add("gnss_gate_blocked_for_s", std::to_string(gate_blocked_ ? last_vio_ - gate_blocked_since_ : 0.));
      add("gnss_gate_still_move_m", std::to_string(still_last_move_));
      add("gnss_gate_long_mismatch_m", std::to_string(gate_long_mismatch_));
      add("gnss_gate_eff_threshold_m", std::to_string(gate_eff_thr_)); add("gnss_gate_travel_m", std::to_string(gate_last_travel_));
      add("windowxy_anchor_shift_m", std::to_string(anchor_shift_m_)); add("windowxy_output_held", flag(window_xy_ && hold_until_aligned_ && !heading_initialized_));
      add("windowxy_yaw_sigma_from_residual", flag(yaw_sigma_from_residual_)); add("windowxy_gap_resets", std::to_string(wxy_gap_resets_));
      add("windowxy_sigma_cap_m", std::to_string(sigma_cap_m_));
      add("windowxy_yaw_hold_sigma_deg", std::to_string(yaw_hold_sigma_deg_));
      add("windowxy_gap_rollbacks", std::to_string(rollbacks_)); add("windowxy_hacc_factor", std::to_string(wxy_hacc_factor_));
      add("windowxy_simple_mode", flag(simple_mode_)); add("windowxy_simple_err_m", std::to_string(simple_last_err_));
      add("windowxy_simple_rejected", std::to_string(simple_rejected_)); add("windowxy_simple_noref", std::to_string(simple_noref_)); add("windowxy_simple_outliers", std::to_string(simple_outliers_));
      add("windowxy_z_fix_ref_m", z_fix_ref_ ? std::to_string(*z_fix_ref_) : std::string("none"));
      add("windowxy_yaw_hold_ref_deg", yaw_hold_ref_ ? std::to_string(*yaw_hold_ref_ * 180.0 / kPi) : std::string("nan"));
      add("windowxy_map_yaw_deg", std::to_string(yaw(map_local_.q) * 180.0 / kPi));
      add("windowxy_min_solution_type", std::to_string(min_solution_)); add("windowxy_solution_skipped", std::to_string(sol_skipped_));
      add("windowxy_require_rtk_fixed", flag(require_rtk_fixed_)); add("windowxy_rtk_skipped", std::to_string(rtk_skipped_));
      add("gnss_gate_ramps", std::to_string(gate_ramps_)); add("gnss_gate_ramp_offset_m", std::to_string(gate_ramp_off_.norm()));
      add("gnss_gate_ramp_left_s", std::to_string(gate_unblock_t_ >= 0 ? std::max(0., gate_ramp_s_ - (last_vio_ - gate_unblock_t_)) : 0.));
      add("vio_guard", flag(vio_guard_)); add("vio_guard_reason", guard_reason_); add("vio_guard_events", std::to_string(guard_events_));
      add("vio_guard_dv_vio", std::to_string(guard_last_dvv_)); add("vio_guard_dv_imu", std::to_string(guard_last_dvi_));
      add("vio_guard_speed", std::to_string(guard_last_speed_));
      add("bridge_active", flag(bridge_active_)); add("bridge_events", std::to_string(bridge_events_));
      add("fail_opt_frames", std::to_string(fail_frames_));
      add("preint_bg", std::to_string(bg_.x()) + "," + std::to_string(bg_.y()) + "," + std::to_string(bg_.z()));
      add("preint_ba", std::to_string(ba_.x()) + "," + std::to_string(ba_.y()) + "," + std::to_string(ba_.z()));
      add("preint_gravity", std::to_string(grav_)); add("bias_solves", std::to_string(bias_solves_)); add("preint_samples", std::to_string(preint_samples_)); add("preint_bias_updates", std::to_string(bias_updates_)); add("fail_opt_solves", std::to_string(fail_solves_));
      add("bridge_gnss_updates", std::to_string(bridge_gps_updates_)); add("bridge_speed", std::to_string(bridge_v_.head<2>().norm()));
    }
    add("gnss_position_fallback", flag(gnss_position_fallback_));
    if (drift_mode_) {
      add("gnss_sigma_m", std::to_string(drift_last_weight_.sigma));
      add("gnss_fix_used", flag(drift_last_weight_.usable));
      add("gnss_weight_reasons", drift_last_weight_.reasons);
      add("gnss_rejected_fixes", std::to_string(drift_rejected_fixes_));
      add("drift_pairs", std::to_string(drift_.size())); add("drift_pairs_added", std::to_string(drift_pairs_added_));
      add("drift_fit", drift_last_fit_.reason); add("drift_fit_span_m", std::to_string(drift_last_fit_.span_m));
      add("drift_fit_normalized_rms", std::to_string(drift_last_fit_.normalized_rms));
      add("drift_fit_sigma_yaw_deg", std::to_string(drift_last_fit_.sigma_yaw_rad * 180.0 / kPi));
      add("drift_following", flag(drift_following_)); add("drift_settled", flag(drift_settled_));
      add("drift_target_offset_m", std::to_string(drift_offset_m_)); add("drift_blocked_fits", std::to_string(drift_blocked_fits_));
      add("drift_travelled_m", std::to_string(drift_travelled_));
      add("gnss_innovation_m", std::to_string(drift_last_innovation_m_));
      if (drift_target_) {
        add("drift_target_tx", std::to_string(drift_target_->tx)); add("drift_target_ty", std::to_string(drift_target_->ty));
        add("drift_target_yaw", std::to_string(drift_target_->yaw));
      }
    }
    const auto reset_inputs = heading_reset_inputs(t);
    const std::string reset_blocked = nomad_localization::headingResetBlockReason(reset_inputs);
    add("heading_reset_available", flag(reset_blocked.empty()));
    add("heading_reset_reason", reset_blocked.empty() ? "READY" : reset_blocked);
    add("heading_reset_count", std::to_string(heading_reset_count_));
    add("heading_reset_last_result", heading_reset_last_result_);
    add("heading_reset_service", "/fusion/reset_heading_from_magnetometer");
    add("heading_reset_vio_only_s", std::to_string(reset_inputs.vio_only_duration_s));
    add("heading_reset_stationary_s", std::to_string(reset_inputs.stationary_duration_s));
    add("heading_reset_required_vio_only_s", std::to_string(reset_inputs.required_vio_only_s));
    add("heading_reset_required_stationary_s", std::to_string(reset_inputs.required_stationary_s));
    add("heading_reset_max_speed_mps", std::to_string(get("heading_reset_max_speed_mps")));
    add("heading_reset_max_rotation_rps", std::to_string(get("heading_reset_max_rotation_rps")));
    add("heading_reset_mag_age_s", std::to_string(reset_inputs.magnetic.mag_age_s));
    add("viewer_frame", nomad_localization::kPublicFrameId);
    add("viewer_child_frame", nomad_localization::kPublicChildFrameId);
    add("viewer_epoch", std::to_string(viewer_vio_frame_.epoch()));
    add("viewer_vio_alignment", "frozen_first_local_output_per_segment_no_gnss_optimization");
    auto viewer_point = [&](const std::string &name, bool valid, double sample_t, const Pose &pose) {
      add("viewer_" + name + "_valid", flag(valid));
      add("viewer_" + name + "_t", std::to_string(sample_t));
      add("viewer_" + name + "_x", std::to_string(pose.p.x()));
      add("viewer_" + name + "_y", std::to_string(pose.p.y()));
      add("viewer_" + name + "_z", std::to_string(pose.p.z()));
    };
    Pose viewer_vio;
    const bool viewer_vio_valid = vio_healthy(t) && viewer_vio_frame_.initialized() && !viewer_vio_needs_anchor_;
    if (viewer_vio_frame_.initialized()) viewer_vio = viewer_base_pose(viewer_vio_frame_.transform(last_raw_));
    viewer_point("vio", viewer_vio_valid && finite_pose(viewer_vio), last_vio_, viewer_vio);
    viewer_point("gnss", gps_usable(t) && viewer_gnss_finite_, viewer_gnss_t_, viewer_gnss_pose_);
    add("viewer_gnss_reference", "accepted_fix_enu_minus_antenna_lever_then_local_base_transform");
    add("covariance", "conservative_placeholder_not_calibrated_posterior");
    output.status.push_back(status); status_pub_->publish(output);
  }
  void solve() {
    if (drift_mode_) return;  // GNSS does not enter the Ceres window in drift mode
    const double t = now().seconds();
    if (window_xy_ && rollback_s_ > 0 && heading_initialized_ && last_gps_sample_ && !pending_solve_.valid()) {
      const double tg = last_gps_sample_->t;
      if (t - tg > rollback_trigger_s_ && rollback_done_for_ != tg) {
        rollback_done_for_ = tg;
        const std::pair<double, Pose> *target = nullptr;
        for (const auto &h : map_hist_) { if (h.first <= tg - rollback_s_) target = &h; else break; }
        if (target) {
          apply_map_transform(target->second);
          for (auto &frame : frames_) frame.gps.reset();
          while (!gps_.empty() && gps_.back().t > tg - rollback_s_) gps_.pop_back();
          ++rollbacks_; ++observation_version_;
          last_reason_ = "window_xy: GNSS gap; map correction of the last " + std::to_string(rollback_s_) + " s before the gap undone";
        }
      }
    }
    const bool fail_solve = fail_opt_ && bridge_active_;
    if (pending_solve_.valid() || (!vio_healthy(t) && !fail_solve) || frames_.size() < 2) return;
    if (gps_available_ && !gps_usable(t)) gps_failure("GNSS expired before solve; old residuals removed");
    if (observation_version_ == last_submitted_version_) return;
    bool have_observation = !window_xy_ && motion_map_yaw_.has_value();
    for (const auto &frame : frames_) have_observation = have_observation || frame.gps.has_value();
    if (!have_observation) return;
    WindowSolution snapshot;
    snapshot.frames = frames_; snapshot.generation = generation_; snapshot.epoch = epoch_;
    SolveParameters parameters{lever_, get("vio_translation_sigma_per_sqrt_s"),
        get("vio_rotation_sigma_per_sqrt_s"), get("robust_loss_sigma"), get("alignment_heading_sigma_rad"),
        get("solver_time_s"), static_cast<int>(integer("max_iterations")),
        window_xy_ ? std::nullopt : motion_map_yaw_, window_xy_};
    if (window_xy_ && heading_initialized_ && z_fix_sigma_m_ > 0 && z_fix_ref_) { parameters.z_ref = z_fix_ref_; parameters.z_sigma = z_fix_sigma_m_; parameters.z_follow_vio = z_follow_vio_; parameters.z_raw_ref = z_raw_ref_; parameters.xyz_cost = gps_xyz_cost_; }
    parameters.fail_acc_sigma = fail_acc_sigma_;
    parameters.preint = fail_preint_ && fail_solve; parameters.gravity = grav_; parameters.preint_acc_sigma = preint_acc_sigma_; parameters.fail_gnss_min_sigma = fail_gnss_min_sigma_;
    parameters.fail_gnss_deadband = fail_deadband_; parameters.bias_opt = bias_opt_ && fail_solve; parameters.bg = bias_prior_bg_; parameters.ba = bias_prior_ba_; parameters.bg_sigma = bias_bg_sigma_; parameters.ba_sigma = bias_ba_sigma_;
    if (window_xy_ && heading_initialized_ && yaw_hold_sigma_deg_ > 0 && yaw_hold_ref_) {
      parameters.map_yaw = *yaw_hold_ref_;
      parameters.heading_sigma = yaw_hold_sigma_deg_ * kPi / 180.0 * std::sqrt(static_cast<double>(snapshot.frames.size()));
    }
    try {
      pending_solve_ = std::async(std::launch::async, optimize_window, std::move(snapshot), parameters);
      last_submitted_version_ = observation_version_;
    } catch (const std::exception &error) {
      last_reason_ = std::string("Cannot start Ceres snapshot worker: ") + error.what();
    }
  }
  void collect_solve_result(double t) {
    if (!pending_solve_.valid() || pending_solve_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    WindowSolution result;
    try { result = pending_solve_.get(); }
    catch (const std::exception &error) {
      ++discarded_solves_;
      last_reason_ = std::string("Ceres snapshot worker failed: ") + error.what();
      return;
    }
    if (result.generation != generation_ || result.epoch != epoch_ || (!vio_healthy(t) && !(fail_opt_ && bridge_active_))) {
      ++discarded_solves_;
      return;
    }
    solve_ms_ = result.milliseconds;
    if (!result.valid || result.frames.empty()) {
      last_reason_ = "Ceres failure; previous global correction retained";
      return;
    }
    const auto &latest = result.frames.back();
    if (fail_opt_ && bridge_active_) {
      // s = 0 result: take the solved latest pose/velocity as the bridge state; the VIO->map correction M is left as is.
      std::optional<Pose> old_latest; V3 old_v = V3::Zero();
      for (const auto &f : frames_) if (f.t == latest.t) { old_latest = estimate(f); old_v = V3(f.v[0], f.v[1], f.v[2]); }
      for (auto &frame : frames_) {
        auto found = std::lower_bound(result.frames.begin(), result.frames.end(), frame.t,
            [](const Frame &candidate, double value) { return candidate.t < value; });
        if (found != result.frames.end() && found->t == frame.t) { set(frame, estimate(*found)); if (found->has_v) frame.v = found->v; }
      }
      const Pose lp = estimate(latest);
      V3 v = V3::Zero();
      if (result.frames.size() >= 2) {
        const auto &prev = result.frames[result.frames.size() - 2];
        if (latest.t - prev.t > 1e-3) v = (lp.p - estimate(prev).p) / (latest.t - prev.t);
      }
      if (fail_preint_ && latest.has_v) v = V3(latest.v[0], latest.v[1], latest.v[2]);
      v.z() = 0; if (v.norm() > guard_max_speed_) v *= guard_max_speed_ / v.norm();
      const double ahead = std::clamp(t - latest.t, 0., .5);
      if (result.bias_solved) { bg_ = V3(result.bias[0], result.bias[1], result.bias[2]); ba_ = V3(result.bias[3], result.bias[4], result.bias[5]); ++bias_solves_; }
      const V3 prev_bp = bridge_p_; const Q prev_bq = bridge_q_;
      if (fail_preint_ && old_latest && latest.has_v) {
        // move the IMU-propagated bridge state by the solver's correction of the latest frame
        const Q dq = (lp.q * old_latest->q.conjugate()).normalized();
        bridge_p_ = lp.p + dq * (bridge_p_ - old_latest->p);
        bridge_q_ = (dq * bridge_q_).normalized();
        bridge_v_ = V3(latest.v[0], latest.v[1], latest.v[2]) + dq * (bridge_v_ - old_v);
        if (fail_out_cv_) {  // mean velocity over the last >= 1 s of solved frames
          const Frame *ref = &result.frames.front();
          for (const auto &f : result.frames) if (latest.t - f.t >= 1.0) ref = &f;
          if (latest.t - ref->t > 0.3) { bridge_v_ = (lp.p - estimate(*ref).p) / (latest.t - ref->t); bridge_v_.z() = 0; }
        }
        if (bridge_v_.norm() > guard_max_speed_) bridge_v_ *= guard_max_speed_ / bridge_v_.norm();
      } else { bridge_p_ = lp.p + v * ahead; bridge_q_ = lp.q; bridge_v_ = v; }
      if (fail_smooth_s_ > 0) {  // keep the output continuous; the offset decays in bridge_step
        out_off_p_ += prev_bp - bridge_p_;
        out_off_q_ = ((prev_bq * bridge_q_.conjugate()).normalized() * out_off_q_).normalized();
      }
      ++fail_solves_;
      return;
    }
    const Pose corrected_map = compose(estimate(latest), inverse(latest.local));
    const Pose live_correction = compose(corrected_map, inverse(map_local_));
    // Keep newer live keyframes and GPS associations. Their initial estimates
    // must follow the map correction while matched states use the solved poses.
    for (auto &frame : frames_) {
      auto found = std::lower_bound(result.frames.begin(), result.frames.end(), frame.t,
          [](const Frame &candidate, double value) { return candidate.t < value; });
      if (found != result.frames.end() && found->t == frame.t) set(frame, estimate(*found));
      else set(frame, compose(live_correction, estimate(frame)));
    }
    const Q heading_correction = (corrected_map.q * map_local_.q.conjugate()).normalized();
    // This transports the retained attitude into the corrected world. It is
    // not a fresh observation, so the helper preserves measurement ages/sigma.
    heading_->applyWorldRotation(heading_correction);
    map_local_ = corrected_map;
    map_hist_.push_back({t, map_local_}); while (!map_hist_.empty() && t - map_hist_.front().first > 400.0) map_hist_.pop_front();
    if (yaw_hold_ref_ && yaw_hold_follow_s_ > 0) {
      const double dt = yaw_hold_last_t_ >= 0 ? std::max(0.0, t - yaw_hold_last_t_) : 0.0;
      yaw_hold_ref_ = wrap(*yaw_hold_ref_ + wrap(yaw(map_local_.q) - *yaw_hold_ref_) * std::min(1.0, dt / yaw_hold_follow_s_));
    }
    yaw_hold_last_t_ = t;
    ++solves_;
    nav_msgs::msg::Path updated;
    updated.header.frame_id = frame_id_; updated.header.stamp = now();
    for (const auto &frame : result.frames) {
      geometry_msgs::msg::PoseStamped point; point.header = updated.header;
      point.header.stamp = rclcpp::Time(static_cast<std::int64_t>(frame.t * 1e9)); point.pose = message(estimate(frame));
      updated.poses.push_back(point);
    }
    window_pub_->publish(updated);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try { rclcpp::spin(std::make_shared<Fusion>()); }
  catch (const std::exception &error) { std::cerr << error.what() << '\n'; rclcpp::shutdown(); return 1; }
  rclcpp::shutdown(); return 0;
}
