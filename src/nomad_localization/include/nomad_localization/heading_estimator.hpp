#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace nomad_localization {

// q_world_reference rotates reference-frame vectors into ENU (x east, y north,
// z up). Input acceleration is specific force: a stationary level sensor reads
// (0,0,+g). Magnetic field is in Tesla; angular velocity is in rad/s.
struct HeadingConfig {
  Eigen::Quaterniond q_reference_sensor = Eigen::Quaterniond::Identity();
  Eigen::Vector3d hard_iron_tesla = Eigen::Vector3d::Zero();
  Eigen::Matrix3d soft_iron = Eigen::Matrix3d::Identity();
  Eigen::Vector3d gyro_bias_rad_s = Eigen::Vector3d::Zero();
  // Positive east magnetic declination. ENU yaw = magnetic yaw - declination.
  double declination_rad = 0.0;
  bool calibration_confirmed = false;
  bool extrinsics_confirmed = false;
  bool allow_uncalibrated = false;
  double gravity_m_s2 = 9.80665;
  double accel_norm_tolerance_m_s2 = 1.5;
  double accel_correction_gain = 0.02;
  double mag_min_tesla = 10e-6;
  double mag_max_tesla = 100e-6;
  double mag_min_horizontal_fraction = 0.1;
  double mag_norm_jump_fraction = 0.35;
  double mag_innovation_gate_rad = 1.0471975511965976;
  double mag_correction_gain = 0.2;
  double max_input_age_s = 0.5;
  double future_tolerance_s = 0.02;
  double max_imu_dt_s = 0.1;
  double mag_orientation_tolerance_s = 0.1;
  double gyro_fresh_timeout_s = 0.25;
  double mag_fresh_timeout_s = 1.0;
  double orientation_stale_timeout_s = 0.5;
  double gyro_only_timeout_s = 5.0;
  double mag_sigma_rad = 0.08726646259971647;
  double seed_sigma_rad = 0.08726646259971647;
  // Conservative yaw uncertainty growth during gyro propagation, not a fitted
  // sensor noise model and not an estimated gyro bias.
  double gyro_drift_rad_per_s = 0.03490658503988659;
  double max_heading_sigma_rad = 0.5235987755982988;
  bool extrapolate = true;
  double max_prediction_s = 0.1;
};

enum class HeadingSource { NONE, VIO_SEED, MAGNETOMETER, GYRO };

inline const char* headingSourceName(HeadingSource source) {
  switch (source) {
    case HeadingSource::VIO_SEED: return "vio_seed";
    case HeadingSource::MAGNETOMETER: return "magnetometer";
    case HeadingSource::GYRO: return "gyro";
    default: return "none";
  }
}

struct HeadingEstimate {
  Eigen::Quaterniond q_world_reference = Eigen::Quaterniond::Identity();
  HeadingSource source = HeadingSource::NONE;
  // The latest absolute/seed attitude anchor. Gyro propagation changes source,
  // but retains this provenance so a Ceres correction cannot rotate a physical
  // ENU magnetic heading as though it were an old VIO attitude seed.
  HeadingSource anchor_source = HeadingSource::NONE;
  double timestamp_s = 0.0;
  bool valid = false;
  bool global_heading_valid = false;
  bool gyro_fresh = false;
  bool mag_fresh = false;
  double gyro_age_s = std::numeric_limits<double>::infinity();
  double mag_age_s = std::numeric_limits<double>::infinity();
  double heading_age_s = std::numeric_limits<double>::infinity();
  double yaw_sigma_rad = std::numeric_limits<double>::infinity();
  bool calibration_confirmed = false;
  bool extrinsics_confirmed = false;
  bool using_uncalibrated = false;
  bool acceleration_used = false;
  bool predicted = false;
  std::uint64_t rejected_imu = 0;
  std::uint64_t rejected_mag = 0;
  std::string last_rejection;
};

class HeadingEstimator {
 public:
  explicit HeadingEstimator(const HeadingConfig& config = HeadingConfig()) { configure(config); }

  // Reconfiguration resets the estimator. Calibration values are supplied by
  // the caller; this helper never estimates hard/soft iron or sensor extrinsics.
  void configure(const HeadingConfig& config) {
    validate_config(config);
    config_ = config;
    config_.q_reference_sensor.normalize();
    q_ = Eigen::Quaterniond::Identity();
    last_gyro_ref_.setZero();
    state_stamp_ = last_imu_seen_ = last_mag_seen_ = last_gyro_stamp_ = 0.0;
    last_mag_stamp_ = last_seed_stamp_ = heading_stamp_ = 0.0;
    last_mag_norm_ = 0.0;
    sigma_at_heading_ = std::numeric_limits<double>::infinity();
    initialized_ = have_heading_ = have_north_reference_ = absolute_trusted_ = gap_invalidated_ = false;
    tilt_valid_ = false;
    heading_from_uncalibrated_ = acceleration_used_ = false;
    source_ = HeadingSource::NONE;
    anchor_source_ = HeadingSource::NONE;
    rejected_imu_ = rejected_mag_ = 0;
    last_rejection_.clear();
  }

  // A healthy VIO pose replaces the attitude state. Sensor receive timestamps
  // and quality observations survive this operation. Subsequent raw IMU only
  // propagates *after* this pose; it is not fused into the VIO algorithm itself.
  bool seed(double stamp_s, const Eigen::Quaterniond& q_world_reference,
            bool global_heading_valid) {
    if (!valid_stamp(stamp_s) || !finite_quaternion(q_world_reference) ||
        stamp_s <= last_seed_stamp_) {
      last_rejection_ = "invalid_or_backward_seed";
      return false;
    }
    q_ = q_world_reference.normalized();
    state_stamp_ = heading_stamp_ = last_seed_stamp_ = stamp_s;
    initialized_ = have_heading_ = tilt_valid_ = true;
    have_north_reference_ = global_heading_valid;
    absolute_trusted_ = global_heading_valid;
    heading_from_uncalibrated_ = false;
    gap_invalidated_ = false;
    sigma_at_heading_ = config_.seed_sigma_rad;
    source_ = HeadingSource::VIO_SEED;
    anchor_source_ = HeadingSource::VIO_SEED;
    return true;
  }

  // Correct retained attitude whose latest anchor was a VIO pose seed. A later
  // magnetic update anchors it independently to physical ENU north; neither it
  // nor subsequent gyro propagation from that magnetic anchor should receive
  // the VIO map correction again. A skipped/non-applicable correction returns
  // false. No timestamps, provenance, uncertainty, or calibration are reset.
  bool applyWorldRotation(const Eigen::Quaterniond& correction) {
    if (!initialized_ || anchor_source_ != HeadingSource::VIO_SEED ||
        !finite_quaternion(correction)) return false;
    q_ = (correction.normalized() * q_).normalized();
    return true;
  }

  bool addImu(double stamp_s, const Eigen::Vector3d& gyro_sensor_rad_s,
              const Eigen::Vector3d& accel_sensor_m_s2, double receive_now_s) {
    if (!input_time_ok(stamp_s, receive_now_s, last_imu_seen_) ||
        !gyro_sensor_rad_s.allFinite() || !accel_sensor_m_s2.allFinite()) {
      return reject_imu("invalid_imu_or_timestamp");
    }
    const Eigen::Vector3d gyro_ref = config_.q_reference_sensor * (gyro_sensor_rad_s - config_.gyro_bias_rad_s);
    const Eigen::Vector3d accel_ref = config_.q_reference_sensor * accel_sensor_m_s2;
    if (!gyro_ref.allFinite() || !accel_ref.allFinite() || !std::isfinite(gyro_ref.norm()) ||
        !std::isfinite(accel_ref.norm())) return reject_imu("imu_numeric_overflow");
    last_imu_seen_ = stamp_s;
    last_gyro_stamp_ = stamp_s;
    last_gyro_ref_ = gyro_ref;
    acceleration_used_ = false;
    // Unconfirmed sensor/reference axes must not silently propagate a trusted
    // VIO attitude. Freshness remains visible even when propagation is disabled.
    if (!config_.extrinsics_confirmed && !config_.allow_uncalibrated) return true;
    const double accel_norm = accel_ref.norm();
    const bool gravity_usable = accel_norm > 1e-9 &&
        std::abs(accel_norm - config_.gravity_m_s2) <= config_.accel_norm_tolerance_m_s2;
    if (!initialized_) {
      if (!gravity_usable) return reject_imu("initial_gravity_unavailable");
      q_ = Eigen::Quaterniond::FromTwoVectors(accel_ref / accel_norm, Eigen::Vector3d::UnitZ());
      // Gravity alone cannot establish yaw.
      q_ = (yaw_rotation(-yaw_of(q_)) * q_).normalized();
      state_stamp_ = stamp_s;
      initialized_ = true;
      tilt_valid_ = true;
      acceleration_used_ = true;
      return true;
    }
    // A late but otherwise fresh IMU packet can be older than a new VIO seed.
    // Keep its receive state, but never move the attitude backwards in time.
    if (stamp_s <= state_stamp_) return true;
    const double dt = stamp_s - state_stamp_;
    if (dt > config_.max_imu_dt_s) {
      state_stamp_ = stamp_s;  // Resynchronize; do not integrate the missing gap.
      gap_invalidated_ = true;
      tilt_valid_ = gravity_usable;
      if (gravity_usable) {
        const double previous_yaw = yaw_of(q_);
        q_ = Eigen::Quaterniond::FromTwoVectors(accel_ref / accel_norm, Eigen::Vector3d::UnitZ());
        q_ = (yaw_rotation(wrap_angle(previous_yaw - yaw_of(q_))) * q_).normalized();
        acceleration_used_ = true;
      }
      return reject_imu("imu_gap_exceeds_limit");
    }
    q_ = (q_ * gyro_increment(last_gyro_ref_, dt)).normalized();
    state_stamp_ = stamp_s;
    source_ = have_heading_ ? HeadingSource::GYRO : HeadingSource::NONE;
    if (gravity_usable) {
      const double yaw_before = yaw_of(q_);
      const Eigen::Vector3d up_world = q_ * (accel_ref / accel_norm);
      const auto full_correction = Eigen::Quaterniond::FromTwoVectors(up_world, Eigen::Vector3d::UnitZ());
      const auto correction = Eigen::Quaterniond::Identity().slerp(config_.accel_correction_gain,
                                                                 full_correction);
      q_ = (correction * q_).normalized();
      // A gravity observation supplies tilt, never an artificial north heading.
      q_ = (yaw_rotation(wrap_angle(yaw_before - yaw_of(q_))) * q_).normalized();
      acceleration_used_ = true;
      tilt_valid_ = true;
    }
    return true;
  }

  bool addMag(double stamp_s, const Eigen::Vector3d& mag_sensor_tesla, double receive_now_s) {
    if (!input_time_ok(stamp_s, receive_now_s, last_mag_seen_) || !mag_sensor_tesla.allFinite()) {
      return reject_mag("invalid_mag_or_timestamp");
    }
    last_mag_seen_ = stamp_s;
    const Eigen::Vector3d corrected_sensor = config_.soft_iron * (mag_sensor_tesla - config_.hard_iron_tesla);
    const Eigen::Vector3d mag_ref = config_.q_reference_sensor * corrected_sensor;
    const double norm = mag_ref.norm();
    if (!std::isfinite(norm) || norm < config_.mag_min_tesla || norm > config_.mag_max_tesla) {
      return reject_mag("mag_field_norm");
    }
    if (last_mag_norm_ > 0.0 && std::abs(norm - last_mag_norm_) / last_mag_norm_ >
                                  config_.mag_norm_jump_fraction) {
      return reject_mag("mag_field_norm_jump");
    }
    // A good field packet can be fresh even when calibration or tilt is not yet
    // sufficient to make its heading usable. Do not conflate those two states.
    const bool confirmed = config_.calibration_confirmed && config_.extrinsics_confirmed;
    if (!confirmed && !config_.allow_uncalibrated) {
      last_mag_stamp_ = stamp_s;
      return reject_mag("mag_calibration_or_extrinsics_unconfirmed");
    }
    if (!initialized_ || !tilt_valid_ || std::abs(stamp_s - state_stamp_) > config_.mag_orientation_tolerance_s) {
      last_mag_stamp_ = stamp_s;
      return reject_mag("mag_tilt_orientation_unavailable");
    }

    // Evaluate the magnetic observation at its capture time. The newest gyro
    // gives a bounded short interpolation/extrapolation, not a new arrival-time
    // stamp. Applying only a world-z correction then preserves current tilt.
    Eigen::Quaterniond q_at_mag = q_;
    const double mag_dt = stamp_s - state_stamp_;
    if (std::abs(mag_dt) > 1e-12 && last_gyro_stamp_ > 0.0 &&
        std::abs(stamp_s - last_gyro_stamp_) <= config_.gyro_fresh_timeout_s) {
      q_at_mag = (q_ * gyro_increment(last_gyro_ref_, mag_dt)).normalized();
    }
    const double predicted_yaw = yaw_of(q_at_mag);
    const Eigen::Quaterniond tilt = yaw_rotation(-predicted_yaw) * q_at_mag;
    const Eigen::Vector3d level_field = tilt * mag_ref;
    if (level_field.head<2>().norm() / norm < config_.mag_min_horizontal_fraction) {
      return reject_mag("mag_horizontal_field_too_small");
    }
    constexpr double kHalfPi = 1.5707963267948966;
    const double measured_yaw = wrap_angle(kHalfPi - config_.declination_rad -
                                           std::atan2(level_field.y(), level_field.x()));
    const double innovation = wrap_angle(measured_yaw - predicted_yaw);
    // A local-only VIO seed has no north reference; the first good magnetic
    // observation may initialize an arbitrary yaw offset without a false gate.
    const bool initial_north = !have_heading_ || !have_north_reference_;
    if (!initial_north && std::abs(innovation) > config_.mag_innovation_gate_rad) {
      return reject_mag("mag_heading_innovation");
    }
    const double gain = initial_north ? 1.0 : config_.mag_correction_gain;
    if (mag_dt > 0.0) q_ = q_at_mag;
    q_ = (yaw_rotation(gain * innovation) * q_).normalized();
    // A magnetic update updates yaw at this timestamp; tilt is held over only
    // the already bounded alignment interval when no newer IMU exists.
    state_stamp_ = std::max(state_stamp_, stamp_s);
    heading_stamp_ = stamp_s;
    sigma_at_heading_ = std::max(config_.mag_sigma_rad, std::abs((1.0 - gain) * innovation));
    last_mag_norm_ = norm;
    last_mag_stamp_ = stamp_s;
    have_heading_ = true;
    have_north_reference_ = true;
    absolute_trusted_ = confirmed;
    heading_from_uncalibrated_ = !confirmed;
    gap_invalidated_ = false;
    source_ = HeadingSource::MAGNETOMETER;
    anchor_source_ = HeadingSource::MAGNETOMETER;
    return true;
  }

  HeadingEstimate estimate(double now_s) const {
    HeadingEstimate result;
    result.q_world_reference = q_;
    result.source = source_;
    result.anchor_source = anchor_source_;
    result.timestamp_s = state_stamp_;
    result.calibration_confirmed = config_.calibration_confirmed;
    result.extrinsics_confirmed = config_.extrinsics_confirmed;
    result.using_uncalibrated = heading_from_uncalibrated_ && config_.allow_uncalibrated;
    result.acceleration_used = acceleration_used_;
    result.rejected_imu = rejected_imu_;
    result.rejected_mag = rejected_mag_;
    result.last_rejection = last_rejection_;
    if (!valid_stamp(now_s)) return result;
    result.gyro_age_s = age(now_s, last_gyro_stamp_);
    result.mag_age_s = age(now_s, last_mag_stamp_);
    result.heading_age_s = age(now_s, heading_stamp_);
    result.gyro_fresh = result.gyro_age_s <= config_.gyro_fresh_timeout_s;
    result.mag_fresh = result.mag_age_s <= config_.mag_fresh_timeout_s;
    if (std::isfinite(sigma_at_heading_) && std::isfinite(result.heading_age_s)) {
      result.yaw_sigma_rad = sigma_at_heading_ + config_.gyro_drift_rad_per_s * result.heading_age_s;
    }
    const double state_age = age(now_s, state_stamp_);
    result.valid = have_heading_ && initialized_ && !gap_invalidated_ &&
        finite_quaternion(q_) && state_age <= config_.orientation_stale_timeout_s &&
        result.heading_age_s <= config_.gyro_only_timeout_s &&
        result.yaw_sigma_rad <= config_.max_heading_sigma_rad &&
        (!heading_from_uncalibrated_ || config_.allow_uncalibrated);
    result.global_heading_valid = result.valid && absolute_trusted_;
    if (result.valid && config_.extrapolate && result.gyro_fresh &&
        (config_.extrinsics_confirmed || config_.allow_uncalibrated) &&
        state_age > 0.0 && state_age <= config_.max_prediction_s) {
      result.q_world_reference = (q_ * gyro_increment(last_gyro_ref_, state_age)).normalized();
      result.timestamp_s = now_s;
      result.predicted = true;
      result.source = HeadingSource::GYRO;
    }
    return result;
  }

  static double wrap_angle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
  static double yaw_of(const Eigen::Quaterniond& q) {
    const Eigen::Vector3d forward = q * Eigen::Vector3d::UnitX();
    return std::atan2(forward.y(), forward.x());
  }

 private:
  static bool valid_stamp(double value) { return std::isfinite(value) && value > 0.0; }
  static bool finite_quaternion(const Eigen::Quaterniond& q) {
    return q.coeffs().allFinite() && std::isfinite(q.norm()) && q.norm() > 1e-12;
  }
  static Eigen::Quaterniond yaw_rotation(double angle) {
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
  }
  static Eigen::Quaterniond gyro_increment(const Eigen::Vector3d& omega, double dt) {
    const Eigen::Vector3d rotation = omega * dt;
    const double angle = rotation.norm();
    if (angle < 1e-12) return Eigen::Quaterniond::Identity();
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotation / angle));
  }
  double age(double now, double stamp) const {
    if (stamp <= 0.0 || now + config_.future_tolerance_s < stamp) {
      return std::numeric_limits<double>::infinity();
    }
    return std::max(0.0, now - stamp);
  }
  bool input_time_ok(double stamp, double now, double previous) const {
    return valid_stamp(stamp) && valid_stamp(now) && stamp > previous &&
           now - stamp <= config_.max_input_age_s && stamp - now <= config_.future_tolerance_s;
  }
  bool reject_imu(const char* reason) { ++rejected_imu_; last_rejection_ = reason; return false; }
  bool reject_mag(const char* reason) { ++rejected_mag_; last_rejection_ = reason; return false; }

  static void validate_config(const HeadingConfig& c) {
    const double positive[] = {c.gravity_m_s2, c.accel_norm_tolerance_m_s2, c.mag_min_tesla,
        c.mag_max_tesla, c.mag_min_horizontal_fraction, c.mag_norm_jump_fraction,
        c.mag_innovation_gate_rad, c.max_input_age_s, c.max_imu_dt_s,
        c.mag_orientation_tolerance_s, c.gyro_fresh_timeout_s, c.mag_fresh_timeout_s,
        c.orientation_stale_timeout_s, c.gyro_only_timeout_s, c.mag_sigma_rad,
        c.seed_sigma_rad, c.max_heading_sigma_rad, c.max_prediction_s};
    for (double value : positive) {
      if (!std::isfinite(value) || value <= 0.0) throw std::invalid_argument("Invalid positive heading parameter");
    }
    if (!finite_quaternion(c.q_reference_sensor) || !c.hard_iron_tesla.allFinite() ||
        !c.soft_iron.allFinite() || !c.gyro_bias_rad_s.allFinite() ||
        !std::isfinite(c.soft_iron.determinant()) ||
        std::abs(c.soft_iron.determinant()) < 1e-12 || !std::isfinite(c.declination_rad) ||
        !std::isfinite(c.future_tolerance_s) || c.future_tolerance_s < 0.0 ||
        !std::isfinite(c.gyro_drift_rad_per_s) || c.gyro_drift_rad_per_s < 0.0 ||
        !std::isfinite(c.accel_correction_gain) || c.accel_correction_gain < 0.0 ||
        c.accel_correction_gain > 1.0 || !std::isfinite(c.mag_correction_gain) ||
        c.mag_correction_gain <= 0.0 || c.mag_correction_gain > 1.0 ||
        c.mag_min_tesla >= c.mag_max_tesla || c.mag_min_horizontal_fraction > 1.0) {
      throw std::invalid_argument("Invalid heading calibration or gain");
    }
  }

  HeadingConfig config_;
  Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d last_gyro_ref_ = Eigen::Vector3d::Zero();
  double state_stamp_ = 0.0, last_imu_seen_ = 0.0, last_mag_seen_ = 0.0;
  double last_gyro_stamp_ = 0.0, last_mag_stamp_ = 0.0, last_seed_stamp_ = 0.0;
  double heading_stamp_ = 0.0, last_mag_norm_ = 0.0;
  double sigma_at_heading_ = std::numeric_limits<double>::infinity();
  bool initialized_ = false, have_heading_ = false, have_north_reference_ = false;
  bool absolute_trusted_ = false, tilt_valid_ = false;
  bool gap_invalidated_ = false, heading_from_uncalibrated_ = false, acceleration_used_ = false;
  HeadingSource source_ = HeadingSource::NONE;
  HeadingSource anchor_source_ = HeadingSource::NONE;
  std::uint64_t rejected_imu_ = 0, rejected_mag_ = 0;
  std::string last_rejection_;
};

}  // namespace nomad_localization
