/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <gtsam/navigation/VelocityAtFrame.h>

namespace gtsam {

Vector3 VelocityAtFrame(
    const Pose3& pose, const Vector3& velocity, const Vector3& angularVelocity,
    const Pose3& body_P_frame, OptionalJacobian<3, 6> H_pose,
    OptionalJacobian<3, 3> H_velocity, OptionalJacobian<3, 6> H_body_P_frame) {
  const Matrix3 bRn = pose.rotation().transpose();
  const Matrix3 fRb = body_P_frame.rotation().transpose();
  const Vector3 bodyVelocity = bRn * velocity;
  const Vector3 frameVelocity =
      fRb * (bodyVelocity + angularVelocity.cross(body_P_frame.translation()));

  // For nRb * Exp(phi), nRb^T * velocity changes by [nRb^T * velocity]x phi.
  // The translation of the body does not enter.
  if (H_pose) *H_pose << fRb * skewSymmetric(bodyVelocity), Z_3x3;
  if (H_velocity) *H_velocity = fRb * bRn;
  // Both blocks perturb the frame pose along the axes of the frame.
  if (H_body_P_frame) {
    *H_body_P_frame << skewSymmetric(frameVelocity),
        skewSymmetric(fRb * angularVelocity);
  }
  return frameVelocity;
}

}  // namespace gtsam
