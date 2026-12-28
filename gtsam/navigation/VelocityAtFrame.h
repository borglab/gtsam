/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file VelocityAtFrame.h
 * @brief Rigid-body velocity expressed in an attached frame.
 */
#pragma once

#include <gtsam/geometry/Pose3.h>

namespace gtsam {

/**
 * Velocity of the origin of a rigidly attached frame, expressed in its axes:
 *   bRf^T * (nRb^T * velocity + angularVelocity x b_t_f).
 *
 * @param pose Body pose nTb in the navigation frame.
 * @param velocity Navigation-frame velocity of the body origin [m/s].
 * @param angularVelocity Body-frame angular velocity [rad/s].
 * @param body_P_frame Pose (bRf, b_t_f) of the attached frame in the body.
 * @param H_pose Jacobian with respect to the body pose.
 * @param H_velocity Jacobian with respect to the navigation-frame velocity.
 * @param H_body_P_frame Jacobian with respect to the attached frame pose.
 *
 * Both pose Jacobians use right perturbations; the body translation block
 * is zero.
 * @ingroup navigation
 */
GTSAM_EXPORT Vector3 VelocityAtFrame(
    const Pose3& pose, const Vector3& velocity, const Vector3& angularVelocity,
    const Pose3& body_P_frame, OptionalJacobian<3, 6> H_pose = {},
    OptionalJacobian<3, 3> H_velocity = {},
    OptionalJacobian<3, 6> H_body_P_frame = {});

}  // namespace gtsam
