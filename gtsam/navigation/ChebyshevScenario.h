/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    ChebyshevScenario.h
 * @brief   Chebyshev interpolation of timestamped navigation states on Gal(3).
 * @author  Frank Dellaert
 */

#pragma once

#include <gtsam/navigation/Scenario.h>

#include <map>
#include <vector>

namespace gtsam {

/// Navigation state observations indexed by timestamp in seconds.
using NavStateSequence = std::map<double, NavState>;

/**
 * Interpolate timestamped navigation states in Gal(3) coordinates relative to
 * the first sample. The fit uses one Chebyshev node per sample. Sample times
 * need not be Chebyshev nodes, but poorly spaced times can make the fit
 * ill-conditioned. The caller must avoid crossing the rotation logarithm's
 * branch cut relative to the initial attitude.
 *
 * Velocity is the interpolated state velocity. Acceleration is its analytical
 * derivative. The fit does not enforce agreement between velocity and the
 * derivative of position. Queries outside the interval use the nearest
 * endpoint's state and rates.
 */
class GTSAM_EXPORT ChebyshevScenario : public Scenario {
 public:
  /**
   * Fit a trajectory over the interval from the earliest to the latest key.
   *
   * @param samples At least two finite NavState values keyed by distinct,
   *     finite timestamps in seconds. The keys may be irregularly spaced.
   *     Express position and velocity in a common navigation frame. Each
   *     attitude must differ from the earliest by less than pi radians.
   * @throws std::invalid_argument If there are fewer than two samples, a
   *     state, timestamp, or duration is nonfinite, or the sample times
   *     yield a rank-deficient fit.
   */
  explicit ChebyshevScenario(const NavStateSequence& samples);

  /**
   * Fit a trajectory using the time stored in each Gal3 state.
   *
   * @param samples At least two finite Gal3 states in strictly increasing
   *     order of Gal3::time() in seconds. The times may be irregularly
   *     spaced. Express position and velocity in a common navigation frame.
   *     Each rotation must differ from the first by less than pi radians.
   * @throws std::invalid_argument If there are fewer than two samples, a
   *     state or duration is nonfinite, times fail to increase strictly,
   *     or the sample times yield a rank-deficient fit.
   */
  explicit ChebyshevScenario(const std::vector<Gal3>& samples);

  /// Body pose in the navigation frame.
  Pose3 pose(double t) const override;

  /// Angular velocity in the body frame, in radians per second.
  Vector3 omega_b(double t) const override;

  /// Interpolated velocity in the navigation frame.
  Vector3 velocity_n(double t) const override;

  /// Time derivative of velocity in the navigation frame.
  Vector3 acceleration_n(double t) const override;

  /// Duration of the trajectory in seconds.
  double duration() const;

 private:
  Gal3 origin_;
  double end_;
  Matrix parameters_;
  Eigen::Matrix<double, 9, Eigen::Dynamic> derivatives_;

  Gal3 evaluate(double t, Vector10* bodyRate = nullptr) const;
};

}  // namespace gtsam
