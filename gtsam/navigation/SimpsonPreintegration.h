/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file SimpsonPreintegration.h
 * @brief Higher-order Galilean IMU integration with coning and sculling.
 * @author Scott Baker
 */

#pragma once

#include <gtsam/navigation/AHRSFactor.h>
#include <gtsam/navigation/GalileanImuFactor.h>

namespace gtsam {

/**
 * Integrate uniformly spaced point samples over each sampling interval.
 * Simpson quadrature with interpolated midpoints and a leading Lie bracket
 * approximates the logarithm of each Gal(3) increment. The midpoint uses
 * cubic interpolation internally and a quadratic on the boundary intervals.
 * The result can be passed directly to GalileanImuFactor or GalileanImuFactor2.
 * Inherited single-sample updates still use the held-input Galilean rule.
 *
 * Sample noise is independent with covariance equal to the continuous-time
 * density divided by the sampling period. Overlapping samples in this batch
 * contribute once with their full derivative. Two batches sharing an endpoint
 * are correlated and should not be treated as independent observations.
 */
class GTSAM_EXPORT SimpsonPreintegration final
    : public PreintegratedImuMeasurementsG {
 public:
  /**
   * Preintegrate N samples spanning (N-1) sampling periods.
   * @param params IMU noise and optional sensor pose, as in
   * GalileanPreintegration.
   * @param measuredAccs 3 x N sensor-frame specific forces in m/s^2.
   * @param measuredOmegas 3 x N sensor-frame angular rates in rad/s.
   * @param samplePeriod Uniform spacing of point samples in seconds.
   * @param biasHat Sensor-frame accelerometer and gyro bias linearization
   * point.
   * @throws std::invalid_argument for null parameters, unequal or invalid
   * shapes, nonfinite samples, nonpositive or nonfinite spacing, or N < 3.
   */
  SimpsonPreintegration(const std::shared_ptr<PreintegrationParams>& params,
                        ConstMatrixView measuredAccs,
                        ConstMatrixView measuredOmegas, double samplePeriod,
                        const imuBias::ConstantBias& biasHat = {});

  /// Extract the rotation, gyro bias derivative and covariance for AHRSFactor.
  PreintegratedAhrsMeasurements ahrs() const;
};

}  // namespace gtsam
