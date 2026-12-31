/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file ProjectionFactorRollingShutter.cpp
 * @brief Basic projection factor for rolling shutter cameras
 * @author Yotam Stern
 */

#include <gtsam_unstable/slam/ProjectionFactorRollingShutter.h>

namespace gtsam {

Vector2 ProjectionFactorRollingShutter::evaluateError(
    const Pose3& pose_a, const Pose3& pose_b, const Point3& point,
    OptionalMatrixType H1, OptionalMatrixType H2,
    OptionalMatrixType H3) const {
  try {
    Matrix6 DposeA, DposeB, Dsensor;
    const Pose3 pose = interpolate<Pose3>(
        pose_a, pose_b, alpha_, H1 ? &DposeA : nullptr, H2 ? &DposeB : nullptr);
    const bool needPose = H1 || H2;
    const Pose3 sensor =
        body_P_sensor_
            ? pose.compose(*body_P_sensor_, needPose ? &Dsensor : nullptr)
            : pose;
    const PinholeCamera<Cal3_S2> camera(sensor, *K_);
    Matrix26 Dproject;
    const Point2 error =
        camera.project(point, needPose ? &Dproject : nullptr, H3, {}) -
        measured_;
    if (needPose && body_P_sensor_) Dproject = Dproject * Dsensor;
    if (H1) *H1 = Dproject * DposeA;
    if (H2) *H2 = Dproject * DposeB;
    return error;
  } catch (CheiralityException& e) {
    if (H1) *H1 = Matrix::Zero(2, 6);
    if (H2) *H2 = Matrix::Zero(2, 6);
    if (H3) *H3 = Matrix::Zero(2, 3);
    if (verboseCheirality_)
      std::cout << e.what() << ": Landmark "
                << DefaultKeyFormatter(this->key<3>()) << " moved behind camera "
                << DefaultKeyFormatter(this->key<1>()) << std::endl;
    if (throwCheirality_) throw CheiralityException(this->key<3>());
  }
  return Vector2::Constant(2.0 * K_->fx());
}

}  // namespace gtsam
