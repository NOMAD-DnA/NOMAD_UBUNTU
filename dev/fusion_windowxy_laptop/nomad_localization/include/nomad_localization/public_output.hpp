#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace nomad_localization {

inline constexpr const char* kPublicFrameId = "odom";
inline constexpr const char* kPublicChildFrameId = "base_link";
inline constexpr const char* kReferenceFrameId = "oak_imu_frame";
inline constexpr double kInvalidPublicVariance = 1e6;
using PoseCovariance = Eigen::Matrix<double, 6, 6>;

struct PublicOutputConfig {
  // T_base_imu maps IMU-frame coordinates into base_link. Translation is the
  // IMU origin expressed in base_link, in metres. Quaternion is Hamilton wxyz.
  Eigen::Vector3d t_base_imu = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_base_imu = Eigen::Quaterniond::Identity();
  // Identity defaults are placeholders, never evidence of physical calibration.
  bool base_imu_transform_confirmed = false;
};

struct PublicOutput {
  Eigen::Vector3d p_world_base = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_world_base = Eigen::Quaterniond::Identity();
  PoseCovariance pose_covariance = kInvalidPublicVariance * PoseCovariance::Identity();
  PoseCovariance twist_covariance = kInvalidPublicVariance * PoseCovariance::Identity();
  bool pose_finite = false;
  bool input_covariance_valid = false;
  bool ready = false;
  bool twist_valid = false;  // This adapter does not calculate velocity.
  bool base_imu_transform_confirmed = false;
};

class PublicOutputAdapter {
 public:
  explicit PublicOutputAdapter(const PublicOutputConfig& config = PublicOutputConfig()) {
    configure(config);
  }

  void configure(const PublicOutputConfig& config) {
    if (!config.t_base_imu.allFinite() || !std::isfinite(config.t_base_imu.norm()) ||
        !unit_quaternion(config.q_base_imu)) {
      throw std::invalid_argument("T_base_imu requires finite metres and a unit wxyz quaternion");
    }
    config_ = config;
    config_.q_base_imu.normalize();
    q_imu_base_ = config_.q_base_imu.conjugate();
    t_imu_base_ = -(q_imu_base_ * config_.t_base_imu);
  }

  // Input world coordinates are already the fusion node's fixed local output
  // coordinates. No datum, mode-dependent alignment, new origin, or yaw reset
  // is introduced here: T_world_base = T_world_imu * inverse(T_base_imu).
  // A finite held pose is transformed even when source validity is false.
  // If pose_finite is false, the caller must not publish this default pose as
  // a new measurement. The result still contains explicit invalid covariances.
  PublicOutput make(const Eigen::Vector3d& p_world_imu,
                    const Eigen::Quaterniond& q_world_imu,
                    bool position_valid, bool orientation_valid,
                    const PoseCovariance& imu_covariance = PoseCovariance::Identity()) const {
    PublicOutput result;
    result.base_imu_transform_confirmed = config_.base_imu_transform_confirmed;
    if (!p_world_imu.allFinite() || !unit_quaternion(q_world_imu)) return result;
    const auto q = q_world_imu.normalized();
    const Eigen::Vector3d world_lever = q * t_imu_base_;
    result.p_world_base = p_world_imu + world_lever;
    result.q_world_base = (q * q_imu_base_).normalized();
    result.pose_finite = result.p_world_base.allFinite() && unit_quaternion(result.q_world_base);
    if (!result.pose_finite) {
      result.p_world_base.setZero();
      result.q_world_base.setIdentity();
      return result;
    }

    result.input_covariance_valid = covariance_valid(imu_covariance);
    result.ready = position_valid && orientation_valid && config_.base_imu_transform_confirmed &&
                   result.input_covariance_valid;
    if (!result.ready) return result;

    // ROS pose covariance uses world-frame fixed-axis rotational errors. For
    // p_base = p_imu + R_world_imu * t_imu_base, dp_base = dp_imu -
    // [world_lever]x * dtheta_world. A constant body-frame rotation leaves the
    // world-axis attitude perturbation unchanged. This is a lever-arm Jacobian,
    // not an assertion that the caller's covariance is a calibrated posterior.
    PoseCovariance jacobian = PoseCovariance::Identity();
    jacobian.topRightCorner<3, 3>() = -skew(world_lever);
    const PoseCovariance covariance = jacobian * imu_covariance * jacobian.transpose();
    if (!covariance.allFinite()) {
      result.ready = false;
      result.input_covariance_valid = false;
      return result;
    }
    result.pose_covariance = 0.5 * covariance + 0.5 * covariance.transpose();
    return result;
  }

 private:
  static bool unit_quaternion(const Eigen::Quaterniond& q) {
    return q.coeffs().allFinite() && std::isfinite(q.norm()) && std::abs(q.norm() - 1.0) <= 1e-3;
  }
  static Eigen::Matrix3d skew(const Eigen::Vector3d& vector) {
    Eigen::Matrix3d matrix;
    matrix << 0.0, -vector.z(), vector.y(),
              vector.z(), 0.0, -vector.x(),
              -vector.y(), vector.x(), 0.0;
    return matrix;
  }
  static bool covariance_valid(const PoseCovariance& covariance) {
    if (!covariance.allFinite()) return false;
    if (covariance.diagonal().minCoeff() < 0.0) return false;
    const double scale = std::max(1.0, covariance.cwiseAbs().maxCoeff());
    if ((covariance - covariance.transpose()).cwiseAbs().maxCoeff() > 1e-9 * scale) return false;
    const PoseCovariance symmetric = 0.5 * covariance + 0.5 * covariance.transpose();
    const Eigen::SelfAdjointEigenSolver<PoseCovariance> solver(symmetric, Eigen::EigenvaluesOnly);
    return solver.info() == Eigen::Success && solver.eigenvalues().allFinite() &&
           solver.eigenvalues().minCoeff() >= -1e-9 * scale;
  }

  PublicOutputConfig config_;
  Eigen::Quaterniond q_imu_base_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d t_imu_base_ = Eigen::Vector3d::Zero();
};

}  // namespace nomad_localization
