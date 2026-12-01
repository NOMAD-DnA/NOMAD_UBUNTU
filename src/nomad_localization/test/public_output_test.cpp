#include "nomad_localization/public_output.hpp"

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using Eigen::Quaterniond;
using Eigen::Vector3d;
using nomad_localization::PoseCovariance;
using nomad_localization::PublicOutput;
using nomad_localization::PublicOutputAdapter;
using nomad_localization::PublicOutputConfig;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

void require(bool condition, const char* expression, int line) {
  if (!condition) {
    std::ostringstream message;
    message << "line " << line << ": " << expression;
    throw std::runtime_error(message.str());
  }
}
#define CHECK(expression) require(static_cast<bool>(expression), #expression, __LINE__)

void near(double actual, double expected, double tolerance = 1e-9) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
    std::ostringstream message;
    message << "actual " << actual << ", expected " << expected << " +/- " << tolerance;
    throw std::runtime_error(message.str());
  }
}
Quaterniond attitude(double yaw, double pitch = 0.0, double roll = 0.0) {
  return Quaterniond(Eigen::AngleAxisd(yaw, Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(pitch, Vector3d::UnitY()) *
                     Eigen::AngleAxisd(roll, Vector3d::UnitX()));
}
void invalid_covariance(const PublicOutput& output) {
  CHECK(output.pose_covariance.allFinite());
  near((output.pose_covariance - 1e6 * PoseCovariance::Identity()).norm(), 0.0);
  near((output.twist_covariance - 1e6 * PoseCovariance::Identity()).norm(), 0.0);
  CHECK(!output.twist_valid);
}
PublicOutputConfig nonzero_transform() {
  PublicOutputConfig config;
  config.t_base_imu = Vector3d(0.23, -0.11, 0.42);
  config.q_base_imu = attitude(35.0 * kDeg, 10.0 * kDeg, -15.0 * kDeg);
  config.base_imu_transform_confirmed = true;
  return config;
}

void defaults_are_not_physical_calibration() {
  PublicOutputAdapter adapter;
  const Vector3d p(2.0, -3.0, 4.0);
  const auto q = attitude(0.5, -0.2, 0.1);
  const auto output = adapter.make(p, q, true, true);
  CHECK(output.pose_finite && !output.ready);
  CHECK(!output.base_imu_transform_confirmed);
  near((output.p_world_base - p).norm(), 0.0);
  near(output.q_world_base.angularDistance(q), 0.0);
  invalid_covariance(output);
}

void confirmed_identity_and_canonical_frames() {
  PublicOutputConfig config;
  config.base_imu_transform_confirmed = true;
  PublicOutputAdapter adapter(config);
  const auto output = adapter.make(Vector3d(5, 6, 7), attitude(0.3), true, true);
  CHECK(output.ready && output.pose_finite && output.input_covariance_valid);
  near((output.pose_covariance - PoseCovariance::Identity()).norm(), 0.0);
  near((output.twist_covariance - 1e6 * PoseCovariance::Identity()).norm(), 0.0);
  CHECK(!output.twist_valid);
  CHECK(std::string(nomad_localization::kPublicFrameId) == "odom");
  CHECK(std::string(nomad_localization::kPublicChildFrameId) == "base_link");
  CHECK(std::string(nomad_localization::kReferenceFrameId) == "oak_imu_frame");
}

void full_six_dimensional_inverse_and_receiver_recovery() {
  const auto config = nonzero_transform();
  PublicOutputAdapter adapter(config);
  const Vector3d p_world_imu(12.3, -4.5, 0.8);
  const auto q_world_imu = attitude(70.0 * kDeg, -20.0 * kDeg, 30.0 * kDeg);
  const auto output = adapter.make(p_world_imu, q_world_imu, true, true);
  CHECK(output.ready);
  const auto expected_q = q_world_imu * config.q_base_imu.conjugate();
  near(output.q_world_base.angularDistance(expected_q), 0.0);
  near((output.p_world_base - (p_world_imu - expected_q * config.t_base_imu)).norm(), 0.0);
  // Existing receiver composing odom->base_link with base_link->oak_imu_frame
  // must recover the original IMU pose, including every rotation/lever axis.
  const Vector3d recovered_p = output.p_world_base + output.q_world_base * config.t_base_imu;
  const Quaterniond recovered_q = output.q_world_base * config.q_base_imu;
  near((recovered_p - p_world_imu).norm(), 0.0);
  near(recovered_q.angularDistance(q_world_imu), 0.0);
}

void validity_changes_do_not_change_world_coordinates() {
  const auto config = nonzero_transform();
  PublicOutputAdapter adapter(config);
  const Vector3d p(7.0, -8.0, 1.5);
  const auto q = attitude(1.2, 0.1, -0.2);
  const auto normal = adapter.make(p, q, true, true);
  for (bool position_valid : {false, true}) {
    for (bool orientation_valid : {false, true}) {
      const auto output = adapter.make(p, q, position_valid, orientation_valid);
      CHECK(output.pose_finite);
      CHECK(output.ready == (position_valid && orientation_valid));
      near((output.p_world_base - normal.p_world_base).norm(), 0.0);
      near(output.q_world_base.angularDistance(normal.q_world_base), 0.0);
      if (!output.ready) invalid_covariance(output);
    }
  }
  auto provisional = config;
  provisional.base_imu_transform_confirmed = false;
  const auto unconfirmed = PublicOutputAdapter(provisional).make(p, q, true, true);
  CHECK(!unconfirmed.ready);
  near((unconfirmed.p_world_base - normal.p_world_base).norm(), 0.0);
  invalid_covariance(unconfirmed);
}

void covariance_matches_numeric_world_axis_jacobian() {
  PublicOutputAdapter adapter(nonzero_transform());
  const Vector3d p(1.0, 2.0, 3.0);
  const auto q = attitude(0.7, -0.4, 0.3);
  PoseCovariance a = PoseCovariance::Identity();
  a(0, 3) = 0.2; a(1, 4) = -0.3; a(2, 5) = 0.1; a(3, 4) = 0.15;
  const PoseCovariance covariance = a * a.transpose();
  const auto baseline = adapter.make(p, q, true, true, covariance);
  CHECK(baseline.ready);
  PoseCovariance numerical_jacobian;
  constexpr double epsilon = 1e-6;
  for (int column = 0; column < 6; ++column) {
    Vector3d displacement = Vector3d::Zero();
    Quaterniond perturbed_q = q;
    if (column < 3) displacement[column] = epsilon;
    else {
      const auto axis = Vector3d::Unit(column - 3);
      perturbed_q = Quaterniond(Eigen::AngleAxisd(epsilon, axis)) * q;
    }
    const auto perturbed = adapter.make(p + displacement, perturbed_q, true, true, covariance);
    numerical_jacobian.block<3, 1>(0, column) = (perturbed.p_world_base - baseline.p_world_base) / epsilon;
    const Eigen::AngleAxisd delta(perturbed.q_world_base * baseline.q_world_base.conjugate());
    numerical_jacobian.block<3, 1>(3, column) = delta.axis() * delta.angle() / epsilon;
  }
  const PoseCovariance expected = numerical_jacobian * covariance * numerical_jacobian.transpose();
  near((baseline.pose_covariance - expected).norm(), 0.0, 2e-6);
  near((baseline.pose_covariance - baseline.pose_covariance.transpose()).norm(), 0.0);
}

void invalid_covariance_cannot_be_ready() {
  PublicOutputAdapter adapter(nonzero_transform());
  const auto check_invalid = [&](const PoseCovariance& covariance) {
    const auto output = adapter.make(Vector3d(1, 2, 3), attitude(0.5), true, true, covariance);
    CHECK(output.pose_finite && !output.input_covariance_valid && !output.ready);
    invalid_covariance(output);
  };
  PoseCovariance covariance = PoseCovariance::Identity();
  covariance(0, 0) = std::numeric_limits<double>::quiet_NaN();
  check_invalid(covariance);
  covariance.setIdentity(); covariance(1, 1) = -1.0;
  check_invalid(covariance);
  covariance.setIdentity(); covariance(0, 1) = 0.5;
  check_invalid(covariance);
  // Positive diagonal alone is insufficient: this matrix has a negative eigenvalue.
  covariance.setIdentity(); covariance(0, 1) = covariance(1, 0) = 2.0;
  check_invalid(covariance);
}

void invalid_pose_is_explicit_and_finite() {
  PublicOutputAdapter adapter(nonzero_transform());
  auto output = adapter.make(Vector3d(std::numeric_limits<double>::quiet_NaN(), 0, 0),
                             Quaterniond::Identity(), true, true);
  CHECK(!output.pose_finite && !output.ready);
  CHECK(output.p_world_base.allFinite() && output.q_world_base.coeffs().allFinite());
  invalid_covariance(output);
  Quaterniond q = Quaterniond::Identity();
  q.coeffs().setZero();
  output = adapter.make(Vector3d::Zero(), q, true, true);
  CHECK(!output.pose_finite && !output.ready);
  invalid_covariance(output);
  q = Quaterniond::Identity(); q.coeffs() *= 2.0;
  CHECK(!adapter.make(Vector3d::Zero(), q, true, true).pose_finite);
  q = Quaterniond::Identity(); q.x() = std::numeric_limits<double>::infinity();
  CHECK(!adapter.make(Vector3d::Zero(), q, true, true).pose_finite);
}

void invalid_configuration_is_rejected_without_mutation() {
  const auto valid = nonzero_transform();
  PublicOutputAdapter adapter(valid);
  const auto before = adapter.make(Vector3d(1, 2, 3), attitude(0.5), true, true);
  for (int which = 0; which < 4; ++which) {
    auto invalid = valid;
    if (which == 0) invalid.t_base_imu.x() = std::numeric_limits<double>::quiet_NaN();
    if (which == 1) invalid.q_base_imu.coeffs().setZero();
    if (which == 2) invalid.q_base_imu.coeffs() *= 2.0;
    if (which == 3) invalid.t_base_imu.setConstant(std::numeric_limits<double>::max());
    bool threw = false;
    try { adapter.configure(invalid); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
    const auto after = adapter.make(Vector3d(1, 2, 3), attitude(0.5), true, true);
    CHECK(after.ready);
    near((after.p_world_base - before.p_world_base).norm(), 0.0);
    near(after.q_world_base.angularDistance(before.q_world_base), 0.0);
  }
}
}  // namespace

int main() {
  const std::vector<std::pair<const char*, std::function<void()>>> tests = {
      {"defaults_are_not_physical_calibration", defaults_are_not_physical_calibration},
      {"confirmed_identity_and_canonical_frames", confirmed_identity_and_canonical_frames},
      {"full_6d_inverse_and_receiver_recovery", full_six_dimensional_inverse_and_receiver_recovery},
      {"validity_changes_keep_fixed_world_coordinates", validity_changes_do_not_change_world_coordinates},
      {"covariance_matches_numeric_world_axis_jacobian", covariance_matches_numeric_world_axis_jacobian},
      {"invalid_covariance_cannot_be_ready", invalid_covariance_cannot_be_ready},
      {"invalid_pose_is_explicit_and_finite", invalid_pose_is_explicit_and_finite},
      {"invalid_configuration_is_rejected_without_mutation", invalid_configuration_is_rejected_without_mutation},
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
