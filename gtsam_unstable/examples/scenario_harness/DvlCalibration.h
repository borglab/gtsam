/// @file DvlCalibration.h
/// Local identifiability of a bottom-track DVL mount given body twists.
#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <Eigen/SVD>
#include <limits>
#include <stdexcept>

namespace imu_scenarios {

/// Fit body_T_dvl from synchronized, independently known IMU-frame motion.
/// The DVL reports bottom-relative velocity in sensor axes, in m/s.
class DvlCalibrationFactor
    : public gtsam::NoiseModelFactorT<gtsam::Vector3, gtsam::Pose3> {
  using Base = gtsam::NoiseModelFactorT<gtsam::Vector3, gtsam::Pose3>;
  gtsam::Vector3 velocity_, omega_, measured_;

 public:
  using Base::evaluateError;

  /// Body velocity at the IMU origin (m/s) and angular rate (rad/s).
  DvlCalibrationFactor(gtsam::Key key, const gtsam::Vector3& velocity,
                       const gtsam::Vector3& omega,
                       const gtsam::Vector3& measured,
                       const gtsam::SharedNoiseModel& model)
      : Base(model, key),
        velocity_(velocity),
        omega_(omega),
        measured_(measured) {}

  /// Pose3 uses right perturbations, so both Jacobian blocks use sensor axes.
  gtsam::Vector3 evaluateError(const gtsam::Pose3& mount,
                               gtsam::OptionalMatrixType H) const override {
    const auto& rotation = mount.rotation();
    const gtsam::Vector3 predicted =
        rotation.unrotate(velocity_ + omega_.cross(mount.translation()));
    if (H) {
      H->resize(3, 6);
      H->leftCols<3>() = gtsam::skewSymmetric(predicted);
      H->rightCols<3>() = gtsam::skewSymmetric(rotation.unrotate(omega_));
    }
    return predicted - measured_;
  }
};

/// Local diagnostics for a whitened, single-mount graph without priors.
struct MountExcitation {
  Eigen::Index rotationRank;
  Eigen::Index translationRank;
  gtsam::Vector3 strengths;    ///< Singular values in inverse metres.
  gtsam::Vector3 weakestAxis;  ///< In DVL axes, arbitrary sign if unique.
};

/// Remove translation effects that a change of mounting angle can mimic.
/// Project the whitened Jacobian directly to avoid squaring its condition
/// number. Rank is numerical only, not an application accuracy threshold.
inline MountExcitation mountExcitation(const gtsam::Matrix& jacobian) {
  using gtsam::Matrix;
  using gtsam::Vector3;
  if (jacobian.cols() != 6 || jacobian.rows() < 3 || !jacobian.allFinite()) {
    throw std::invalid_argument("Expected a finite, stacked DVL pose Jacobian");
  }
  const Eigen::JacobiSVD<Matrix> rotation(jacobian.leftCols<3>(),
                                          Eigen::ComputeThinU);
  const auto basis = rotation.matrixU().leftCols(rotation.rank());
  const auto translation = jacobian.rightCols<3>();
  const Matrix projected =
      translation - basis * (basis.transpose() * translation);
  const Eigen::JacobiSVD<Matrix> svd(projected, Eigen::ComputeFullV);
  // Scale against the original block even if projection removed all signal.
  const double tolerance = std::numeric_limits<double>::epsilon() *
                           static_cast<double>(jacobian.rows()) *
                           translation.norm();
  const Vector3 strengths = svd.singularValues();
  return {rotation.rank(), (strengths.array() > tolerance).count(), strengths,
          svd.matrixV().col(2)};
}

}  // namespace imu_scenarios
