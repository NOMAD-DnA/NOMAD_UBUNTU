#include "nomad_localization/heading_estimator.hpp"

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {
using nomad_localization::HeadingConfig;
using nomad_localization::HeadingEstimate;
using nomad_localization::HeadingEstimator;
using nomad_localization::HeadingSource;
using Eigen::Quaterniond;
using Eigen::Vector3d;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
const Vector3d kZero = Vector3d::Zero();
const Vector3d kGravity(0.0, 0.0, 9.80665);
const Vector3d kNorthField(0.0, 50e-6, -10e-6);

void require(bool condition, const char* expression, int line) {
  if (!condition) {
    std::ostringstream message;
    message << "line " << line << ": " << expression;
    throw std::runtime_error(message.str());
  }
}
#define CHECK(expression) require(static_cast<bool>(expression), #expression, __LINE__)

void near(double actual, double expected, double tolerance = 1e-8) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
    std::ostringstream message;
    message << "actual " << actual << ", expected " << expected << " +/- " << tolerance;
    throw std::runtime_error(message.str());
  }
}
void angle_near(double actual, double expected, double tolerance = 1e-8) {
  near(HeadingEstimator::wrap_angle(actual - expected), 0.0, tolerance);
}
Quaterniond attitude(double yaw, double pitch = 0.0, double roll = 0.0) {
  return Quaterniond(Eigen::AngleAxisd(yaw, Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(pitch, Vector3d::UnitY()) *
                     Eigen::AngleAxisd(roll, Vector3d::UnitX()));
}
HeadingConfig confirmed_config() {
  HeadingConfig config;
  config.calibration_confirmed = config.extrinsics_confirmed = true;
  config.extrapolate = false;
  config.mag_correction_gain = 1.0;
  return config;
}
void initialize(HeadingEstimator& estimator, double time, const Quaterniond& q) {
  CHECK(estimator.addImu(time, kZero, q.conjugate() * kGravity, time));
  CHECK(estimator.addMag(time, q.conjugate() * kNorthField, time));
}

void north_and_ninety_degrees() {
  for (double yaw : {0.0, kPi / 2.0, -kPi / 2.0, kPi}) {
    HeadingEstimator estimator(confirmed_config());
    initialize(estimator, 100.0, attitude(yaw));
    const auto estimate = estimator.estimate(100.0);
    CHECK(estimate.valid && estimate.global_heading_valid);
    CHECK(estimate.mag_fresh && estimate.gyro_fresh);
    CHECK(estimate.source == HeadingSource::MAGNETOMETER);
    angle_near(HeadingEstimator::yaw_of(estimate.q_world_reference), yaw);
  }
}

void gravity_does_not_invent_north() {
  HeadingEstimator estimator(confirmed_config());
  CHECK(estimator.addImu(100.0, kZero, kGravity, 100.0));
  const auto estimate = estimator.estimate(100.0);
  CHECK(!estimate.valid && !estimate.global_heading_valid);
  CHECK(estimate.gyro_fresh && !estimate.mag_fresh);
  CHECK(estimate.acceleration_used);
  CHECK(std::isinf(estimate.yaw_sigma_rad));
}

void tilted_magnetic_field() {
  for (double pitch : {-40.0 * kDeg, 25.0 * kDeg}) {
    for (double roll : {-30.0 * kDeg, 35.0 * kDeg}) {
      HeadingEstimator estimator(confirmed_config());
      const auto expected = attitude(60.0 * kDeg, pitch, roll);
      initialize(estimator, 100.0, expected);
      const auto estimate = estimator.estimate(100.0);
      CHECK(estimate.global_heading_valid);
      near(estimate.q_world_reference.angularDistance(expected), 0.0);
    }
  }
}

void supplied_extrinsics_and_calibration() {
  auto config = confirmed_config();
  config.q_reference_sensor = attitude(90.0 * kDeg, 10.0 * kDeg, -5.0 * kDeg);
  config.hard_iron_tesla = Vector3d(5e-6, -3e-6, 2e-6);
  config.soft_iron = (Vector3d(1.2, 0.8, 1.1)).asDiagonal();
  config.gyro_bias_rad_s = Vector3d(0.01, -0.02, 0.03);
  HeadingEstimator estimator(config);
  const auto q = attitude(45.0 * kDeg);
  const auto sensor_accel = config.q_reference_sensor.conjugate() * kGravity;
  const Vector3d sensor_gyro_bias = config.gyro_bias_rad_s;
  const Vector3d calibrated_mag_sensor = config.q_reference_sensor.conjugate() *
                                          (q.conjugate() * kNorthField);
  const Vector3d sensor_mag = config.soft_iron.inverse() * calibrated_mag_sensor + config.hard_iron_tesla;
  CHECK(estimator.addImu(100.0, sensor_gyro_bias, sensor_accel, 100.0));
  CHECK(estimator.addMag(100.0, sensor_mag, 100.0));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.0).q_world_reference), 45.0 * kDeg);
  const Vector3d sensor_gyro = config.q_reference_sensor.conjugate() * Vector3d(0, 0, 60.0 * kDeg) +
                               config.gyro_bias_rad_s;
  for (int i = 1; i <= 10; ++i) {
    const double t = 100.0 + i * 0.05;
    CHECK(estimator.addImu(t, sensor_gyro, sensor_accel, t));
  }
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.5).q_world_reference), 75.0 * kDeg);
}

void magnetic_declination_sign() {
  auto config = confirmed_config();
  config.declination_rad = 10.0 * kDeg;  // East declination.
  HeadingEstimator estimator(config);
  CHECK(estimator.addImu(100.0, kZero, kGravity, 100.0));
  const Vector3d east_declination_field(50e-6 * std::sin(config.declination_rad),
                                      50e-6 * std::cos(config.declination_rad), -10e-6);
  CHECK(estimator.addMag(100.0, east_declination_field, 100.0));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.0).q_world_reference), 0.0);
}

void wrap_359_to_one() {
  auto config = confirmed_config();
  config.mag_correction_gain = 0.5;
  config.mag_innovation_gate_rad = 10.0 * kDeg;
  HeadingEstimator estimator(config);
  initialize(estimator, 100.0, attitude(359.0 * kDeg));
  CHECK(estimator.addImu(100.01, kZero, kGravity, 100.01));
  CHECK(estimator.addMag(100.01, attitude(1.0 * kDeg).conjugate() * kNorthField, 100.01));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.01).q_world_reference), 0.0);
}

void acceleration_is_not_always_gravity() {
  auto config = confirmed_config();
  config.accel_correction_gain = 1.0;
  HeadingEstimator estimator(config);
  CHECK(estimator.seed(100.0, attitude(0.3), true));
  CHECK(estimator.addImu(100.01, kZero, Vector3d(20.0, 0.0, 9.80665), 100.01));
  const auto estimate = estimator.estimate(100.01);
  CHECK(!estimate.acceleration_used);
  near(estimate.q_world_reference.angularDistance(attitude(0.3)), 0.0);
  CHECK(estimator.addImu(100.02, kZero, attitude(0.3, 0.2, -0.1).conjugate() * kGravity, 100.02));
  const auto tilted = estimator.estimate(100.02);
  CHECK(tilted.acceleration_used);
  near(tilted.q_world_reference.angularDistance(attitude(0.3, 0.2, -0.1)), 0.0);
}

void magnetic_spikes_are_rejected() {
  HeadingEstimator estimator(confirmed_config());
  initialize(estimator, 100.0, attitude(0.0));
  CHECK(!estimator.addMag(100.01, Vector3d(0.0, 500e-6, 0.0), 100.01));
  CHECK(!estimator.addMag(100.02, Vector3d(0.0, 90e-6, -10e-6), 100.02));
  CHECK(!estimator.addMag(100.03, attitude(kPi / 2.0).conjugate() * kNorthField, 100.03));
  const auto estimate = estimator.estimate(100.03);
  CHECK(estimate.rejected_mag == 3);
  near(estimate.heading_age_s, 0.03);
  near(estimate.mag_age_s, 0.03);
  angle_near(HeadingEstimator::yaw_of(estimate.q_world_reference), 0.0);
  CHECK(estimate.last_rejection == "mag_heading_innovation");
}

void invalid_timestamps_and_values() {
  HeadingEstimator estimator(confirmed_config());
  initialize(estimator, 100.0, attitude(0.0));
  CHECK(!estimator.addImu(0.0, kZero, kGravity, 100.0));
  CHECK(!estimator.addImu(100.0, kZero, kGravity, 100.0));
  CHECK(!estimator.addImu(99.99, kZero, kGravity, 100.0));
  CHECK(!estimator.addImu(100.2, kZero, kGravity, 100.0));
  CHECK(!estimator.addImu(100.01, kZero, kGravity, 101.0));
  Vector3d bad_gyro = kZero;
  bad_gyro.x() = std::numeric_limits<double>::quiet_NaN();
  CHECK(!estimator.addImu(100.01, bad_gyro, kGravity, 100.01));
  CHECK(estimator.addImu(100.01, kZero, kGravity, 100.01));
  CHECK(!estimator.addMag(0.0, kNorthField, 100.01));
  CHECK(!estimator.addMag(100.0, kNorthField, 100.01));
  CHECK(!estimator.addMag(99.0, kNorthField, 100.01));
  CHECK(!estimator.addMag(100.2, kNorthField, 100.01));
  CHECK(!estimator.addMag(100.02, kNorthField, 101.0));
  CHECK(!estimator.addMag(100.02, bad_gyro, 100.02));
  CHECK(!estimator.estimate(0.0).valid);
  CHECK(!estimator.estimate(std::numeric_limits<double>::quiet_NaN()).valid);
  CHECK(!estimator.estimate(99.0).valid);
  CHECK(estimator.estimate(100.01).valid);
}

void excessive_gap_does_not_get_integrated() {
  HeadingEstimator estimator(confirmed_config());
  CHECK(estimator.seed(100.0, attitude(0.0), true));
  CHECK(!estimator.addImu(100.3, Vector3d(0, 0, 10.0), kGravity, 100.3));
  const auto missing = estimator.estimate(100.3);
  CHECK(!missing.valid && !missing.global_heading_valid);
  angle_near(HeadingEstimator::yaw_of(missing.q_world_reference), 0.0);
  CHECK(estimator.addMag(100.3, kNorthField, 100.3));
  CHECK(estimator.estimate(100.3).global_heading_valid);
}

void stale_absolute_heading_and_uncertainty() {
  auto config = confirmed_config();
  config.gyro_only_timeout_s = 0.5;
  HeadingEstimator estimator(config);
  initialize(estimator, 100.0, attitude(0.0));
  for (int i = 1; i <= 12; ++i) {
    const double t = 100.0 + i * 0.05;
    CHECK(estimator.addImu(t, kZero, kGravity, t));
  }
  const auto expired = estimator.estimate(100.6);
  CHECK(expired.gyro_fresh && !expired.valid && !expired.global_heading_valid);
  near(expired.heading_age_s, 0.6);

  config.gyro_only_timeout_s = 5.0;
  config.gyro_drift_rad_per_s = 0.5;
  config.max_heading_sigma_rad = 0.2;
  HeadingEstimator uncertain(config);
  initialize(uncertain, 100.0, attitude(0.0));
  for (int i = 1; i <= 6; ++i) {
    const double t = 100.0 + i * 0.05;
    CHECK(uncertain.addImu(t, kZero, kGravity, t));
  }
  CHECK(!uncertain.estimate(100.3).valid);
  CHECK(uncertain.estimate(100.3).yaw_sigma_rad > config.max_heading_sigma_rad);
  CHECK(!uncertain.estimate(101.0).gyro_fresh);
  CHECK(!uncertain.estimate(102.0).mag_fresh);
}

void seed_preserves_receive_state_and_only_propagates_new_interval() {
  HeadingEstimator estimator(confirmed_config());
  initialize(estimator, 100.0, attitude(0.0));
  CHECK(estimator.seed(100.05, attitude(0.4), true));
  const auto seeded = estimator.estimate(100.05);
  near(seeded.gyro_age_s, 0.05);
  near(seeded.mag_age_s, 0.05);
  CHECK(seeded.source == HeadingSource::VIO_SEED);
  CHECK(estimator.addImu(100.06, Vector3d(0.0, 0.0, 1.0), kGravity, 100.06));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.06).q_world_reference), 0.41);
  CHECK(!estimator.seed(100.05, attitude(2.0), true));
  CHECK(!estimator.seed(99.0, attitude(2.0), true));
  CHECK(estimator.addImu(100.08, Vector3d(0.0, 0.0, 1.0), kGravity, 100.08));
  // A newer VIO result may arrive behind the newest gyro due to processing
  // latency. Its own timestamp is still newer than the preceding VIO result.
  CHECK(estimator.seed(100.07, attitude(0.5), true));
  CHECK(estimator.addImu(100.09, Vector3d(0.0, 0.0, 1.0), kGravity, 100.09));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.09).q_world_reference), 0.52);
}

void unconfirmed_calibration_is_never_trusted() {
  HeadingConfig config;
  config.extrapolate = false;
  HeadingEstimator blocked(config);
  CHECK(blocked.addImu(100.0, kZero, kGravity, 100.0));
  CHECK(!blocked.addMag(100.0, kNorthField, 100.0));
  const auto unavailable = blocked.estimate(100.0);
  CHECK(unavailable.gyro_fresh && unavailable.mag_fresh);
  CHECK(!unavailable.valid && !unavailable.global_heading_valid);
  config.allow_uncalibrated = true;
  HeadingEstimator development(config);
  initialize(development, 100.0, attitude(0.7));
  const auto numeric_only = development.estimate(100.0);
  CHECK(numeric_only.valid && numeric_only.using_uncalibrated);
  CHECK(!numeric_only.global_heading_valid);
  CHECK(!numeric_only.calibration_confirmed && !numeric_only.extrinsics_confirmed);
  // A supplied globally aligned VIO seed is an independent trusted source;
  // missing magnetic calibration must not erase that caller-provided status.
  CHECK(blocked.seed(100.05, attitude(0.4), true));
  CHECK(blocked.estimate(100.05).global_heading_valid);
}

void bounded_prediction_without_mutating_state() {
  auto config = confirmed_config();
  config.extrapolate = true;
  HeadingEstimator estimator(config);
  CHECK(estimator.seed(100.0, attitude(0.0), true));
  CHECK(estimator.addImu(100.01, Vector3d(0.0, 0.0, 1.0), kGravity, 100.01));
  const auto predicted = estimator.estimate(100.06);
  CHECK(predicted.predicted && predicted.source == HeadingSource::GYRO);
  near(predicted.timestamp_s, 100.06);
  angle_near(HeadingEstimator::yaw_of(predicted.q_world_reference), 0.06);
  const auto original = estimator.estimate(100.01);
  angle_near(HeadingEstimator::yaw_of(original.q_world_reference), 0.01);
  near(original.timestamp_s, 100.01);
  const auto outside_prediction = estimator.estimate(100.15);
  CHECK(!outside_prediction.predicted);
  near(outside_prediction.timestamp_s, 100.01);
}

void full_three_dimensional_gyro_propagation() {
  auto config = confirmed_config();
  const auto initial = attitude(0.4, -0.2, 0.1);
  HeadingEstimator estimator(config);
  CHECK(estimator.seed(100.0, initial, true));
  const Vector3d omega(0.4, -0.2, 0.3);
  for (int i = 1; i <= 10; ++i) {
    const double t = 100.0 + i * 0.01;
    CHECK(estimator.addImu(t, omega, Vector3d(100.0, 0.0, 0.0), t));
  }
  const Quaterniond expected = initial * Quaterniond(Eigen::AngleAxisd(omega.norm() * 0.1, omega.normalized()));
  near(estimator.estimate(100.1).q_world_reference.angularDistance(expected), 0.0);
}

void vertical_field_and_bad_config() {
  HeadingEstimator estimator(confirmed_config());
  CHECK(estimator.addImu(100.0, kZero, kGravity, 100.0));
  CHECK(!estimator.addMag(100.0, Vector3d(0, 0, 50e-6), 100.0));
  CHECK(!estimator.estimate(100.0).valid);
  auto config = confirmed_config();
  config.soft_iron.setZero();
  bool threw = false;
  try { HeadingEstimator invalid(config); } catch (const std::invalid_argument&) { threw = true; }
  CHECK(threw);
  config = confirmed_config();
  config.q_reference_sensor.coeffs().setZero();
  threw = false;
  try { HeadingEstimator invalid(config); } catch (const std::invalid_argument&) { threw = true; }
  CHECK(threw);
  Quaterniond invalid;
  invalid.coeffs().setConstant(std::numeric_limits<double>::max());
  CHECK(!estimator.seed(100.01, invalid, true));
}

void local_seed_can_later_initialize_north() {
  HeadingEstimator estimator(confirmed_config());
  CHECK(estimator.seed(100.0, attitude(0.0), false));
  CHECK(estimator.addImu(100.01, kZero, kGravity, 100.01));
  CHECK(estimator.addMag(100.01, attitude(kPi / 2).conjugate() * kNorthField, 100.01));
  const auto estimate = estimator.estimate(100.01);
  CHECK(estimate.global_heading_valid);
  angle_near(HeadingEstimator::yaw_of(estimate.q_world_reference), kPi / 2);
}

void world_rotation_preserves_observation_state() {
  HeadingEstimator estimator(confirmed_config());
  CHECK(!estimator.applyWorldRotation(attitude(0.3)));
  initialize(estimator, 100.0, attitude(0.2));
  CHECK(estimator.seed(100.01, attitude(0.2), true));
  CHECK(estimator.addImu(100.05, Vector3d(0.0, 0.0, 0.5), kGravity, 100.05));
  const auto before = estimator.estimate(100.08);
  Quaterniond correction = attitude(0.3, 0.02, -0.01);
  correction.coeffs() *= 2.0;  // The public API normalizes valid input.
  CHECK(estimator.applyWorldRotation(correction));
  const auto after = estimator.estimate(100.08);
  near(after.q_world_reference.angularDistance(correction.normalized() * before.q_world_reference), 0.0);
  CHECK(after.valid == before.valid && after.global_heading_valid == before.global_heading_valid);
  CHECK(after.gyro_fresh == before.gyro_fresh && after.mag_fresh == before.mag_fresh);
  CHECK(after.source == before.source && after.predicted == before.predicted);
  CHECK(after.anchor_source == HeadingSource::VIO_SEED && after.anchor_source == before.anchor_source);
  near(after.timestamp_s, before.timestamp_s);
  near(after.gyro_age_s, before.gyro_age_s);
  near(after.mag_age_s, before.mag_age_s);
  near(after.heading_age_s, before.heading_age_s);
  near(after.yaw_sigma_rad, before.yaw_sigma_rad);
  CHECK(after.rejected_imu == before.rejected_imu && after.rejected_mag == before.rejected_mag);
  CHECK(estimator.applyWorldRotation(correction));
  const auto twice = estimator.estimate(100.08);
  near(twice.q_world_reference.angularDistance(correction.normalized() * correction.normalized() *
                                              before.q_world_reference), 0.0);
  near(twice.timestamp_s, before.timestamp_s);
  near(twice.heading_age_s, before.heading_age_s);
  Quaterniond invalid;
  invalid.coeffs().setZero();
  CHECK(!estimator.applyWorldRotation(invalid));
  invalid = Quaterniond::Identity();
  invalid.x() = std::numeric_limits<double>::quiet_NaN();
  CHECK(!estimator.applyWorldRotation(invalid));
  near(estimator.estimate(100.08).q_world_reference.angularDistance(twice.q_world_reference), 0.0);
  // Rotation does not keep an otherwise expired attitude valid.
  CHECK(estimator.applyWorldRotation(attitude(0.1)));
  CHECK(!estimator.estimate(106.0).valid);
}

void world_rotation_does_not_reframe_magnetic_north() {
  HeadingEstimator estimator(confirmed_config());
  initialize(estimator, 100.0, attitude(0.0));
  CHECK(!estimator.applyWorldRotation(attitude(20.0 * kDeg)));
  CHECK(estimator.estimate(100.0).anchor_source == HeadingSource::MAGNETOMETER);
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.0).q_world_reference), 0.0);
  // Gyro propagation from a magnetic anchor must retain the same protection.
  CHECK(estimator.addImu(100.01, Vector3d(0.0, 0.0, 1.0), kGravity, 100.01));
  const auto propagated = estimator.estimate(100.01);
  CHECK(propagated.source == HeadingSource::GYRO);
  CHECK(propagated.anchor_source == HeadingSource::MAGNETOMETER);
  CHECK(!estimator.applyWorldRotation(attitude(20.0 * kDeg)));
  near(estimator.estimate(100.01).q_world_reference.angularDistance(propagated.q_world_reference), 0.0);
  near(estimator.estimate(100.01).heading_age_s, propagated.heading_age_s);
  near(estimator.estimate(100.01).yaw_sigma_rad, propagated.yaw_sigma_rad);
  // The following observation still refers to physical ENU north.
  CHECK(estimator.addMag(100.01, kNorthField, 100.01));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.01).q_world_reference), 0.0);
}

void delayed_ceres_correction_after_magnetic_update() {
  HeadingEstimator estimator(confirmed_config());
  CHECK(estimator.seed(100.0, attitude(10.0 * kDeg), true));
  CHECK(estimator.addImu(100.01, kZero, kGravity, 100.01));
  // While a Ceres job using the old VIO seed is pending, MAG independently
  // establishes zero ENU yaw. Applying that job's -10 deg correction again
  // would corrupt the correct compass result immediately before VIO loss.
  CHECK(estimator.addMag(100.01, kNorthField, 100.01));
  const auto magnetic = estimator.estimate(100.01);
  CHECK(magnetic.anchor_source == HeadingSource::MAGNETOMETER);
  CHECK(!estimator.applyWorldRotation(attitude(-10.0 * kDeg)));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.01).q_world_reference), 0.0);
  CHECK(estimator.addImu(100.02, Vector3d(0.0, 0.0, 1.0), kGravity, 100.02));
  CHECK(!estimator.applyWorldRotation(attitude(-10.0 * kDeg)));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.02).q_world_reference), 0.01);
  // A genuinely newer VIO seed explicitly hands provenance back to VIO.
  CHECK(estimator.seed(100.03, attitude(10.0 * kDeg), true));
  CHECK(estimator.applyWorldRotation(attitude(-10.0 * kDeg)));
  angle_near(HeadingEstimator::yaw_of(estimator.estimate(100.03).q_world_reference), 0.0);
}
}  // namespace

int main() {
  const std::vector<std::pair<const char*, std::function<void()>>> tests = {
      {"north_and_ninety_degrees", north_and_ninety_degrees},
      {"gravity_does_not_invent_north", gravity_does_not_invent_north},
      {"tilted_magnetic_field", tilted_magnetic_field},
      {"supplied_extrinsics_and_calibration", supplied_extrinsics_and_calibration},
      {"magnetic_declination_sign", magnetic_declination_sign},
      {"wrap_359_to_one", wrap_359_to_one},
      {"acceleration_is_not_always_gravity", acceleration_is_not_always_gravity},
      {"magnetic_spikes_are_rejected", magnetic_spikes_are_rejected},
      {"invalid_timestamps_and_values", invalid_timestamps_and_values},
      {"excessive_gap_does_not_get_integrated", excessive_gap_does_not_get_integrated},
      {"stale_absolute_heading_and_uncertainty", stale_absolute_heading_and_uncertainty},
      {"seed_preserves_receive_state", seed_preserves_receive_state_and_only_propagates_new_interval},
      {"unconfirmed_calibration_is_never_trusted", unconfirmed_calibration_is_never_trusted},
      {"bounded_prediction_without_mutating_state", bounded_prediction_without_mutating_state},
      {"full_three_dimensional_gyro_propagation", full_three_dimensional_gyro_propagation},
      {"vertical_field_and_bad_config", vertical_field_and_bad_config},
      {"local_seed_can_later_initialize_north", local_seed_can_later_initialize_north},
      {"world_rotation_preserves_observation_state", world_rotation_preserves_observation_state},
      {"world_rotation_does_not_reframe_magnetic_north", world_rotation_does_not_reframe_magnetic_north},
      {"delayed_ceres_correction_after_magnetic_update", delayed_ceres_correction_after_magnetic_update},
  };
  unsigned failures = 0;
  for (const auto& test : tests) {
    try { test.second(); std::cout << "PASS " << test.first << '\n'; }
    catch (const std::exception& error) {
      ++failures;
      std::cerr << "FAIL " << test.first << ": " << error.what() << '\n';
    }
  }
  std::cout << tests.size() - failures << "/" << tests.size() << " tests passed\n";
  return failures == 0 ? 0 : 1;
}
