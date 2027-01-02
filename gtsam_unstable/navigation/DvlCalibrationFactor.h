/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/// @file DvlCalibrationFactor.h
/// Bottom-track DVL extrinsic calibration from known body motion.
#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam_unstable/dllexport.h>

namespace gtsam {

/// Fit body_T_dvl from synchronized, independently known body twists.
/// The measurement is bottom-relative sensor velocity in DVL axes (m/s).
/// The noise model describes the three velocity residuals in those axes.
class GTSAM_UNSTABLE_EXPORT DvlCalibrationFactor
    : public NoiseModelFactorT<Vector3, Pose3> {
  using Base = NoiseModelFactorT<Vector3, Pose3>;
  Vector3 velocity_, omega_, measured_;

 public:
  using Base::evaluateError;

  /// Supply velocity at the body origin (m/s) and angular rate (rad/s),
  /// both expressed in body axes.
  DvlCalibrationFactor(Key key, const Vector3& velocity, const Vector3& omega,
                       const Vector3& measured, const SharedNoiseModel& model);

  /// Predicted minus measured velocity, with optional 3-by-6 pose Jacobian.
  Vector3 evaluateError(const Pose3& mount,
                        OptionalJacobian<3, 6> H) const override;
};

}  // namespace gtsam
