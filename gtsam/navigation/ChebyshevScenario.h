/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/navigation/Scenario.h>

namespace gtsam {

/**
 * A single Chebyshev interpolant for the entire trajectory. Its samples are
 * poses at Chebyshev points of the second kind, in increasing time order.
 * Position and rotation vectors relative to the initial attitude are
 * interpolated separately. Keep rotations within pi radians of the initial
 * attitude to avoid crossing the logarithm's branch cut.
 *
 * Velocity, acceleration and angular velocity are analytical derivatives.
 * Queries outside the interval return the nearest endpoint's values, as in
 * DiscreteScenario.
 */
class GTSAM_EXPORT ChebyshevScenario : public Scenario {
 public:
  /// Supply at least two poses at Chebyshev2::Points(poses.size(), start, end).
  ChebyshevScenario(double start, double end, const Pose3Vector& poses);

  /// Body pose in the navigation frame.
  Pose3 pose(double t) const override;

  /// Angular velocity in the body frame, in radians per second.
  Vector3 omega_b(double t) const override;

  /// First derivative of position in the navigation frame.
  Vector3 velocity_n(double t) const override;

  /// Second derivative of position in the navigation frame.
  Vector3 acceleration_n(double t) const override;

  /// Duration of the trajectory in seconds.
  double duration() const;

 private:
  using Samples = Eigen::Matrix<double, 3, Eigen::Dynamic>;
  double start_, end_;
  Pose3 origin_;
  Samples positions_, velocities_, accelerations_;
  Samples rotations_, rotationRates_;

  Vector weights(double t) const;
};

}  // namespace gtsam
