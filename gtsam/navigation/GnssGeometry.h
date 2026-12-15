/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssGeometry.h
 * Predictions for GNSS observations in Earth-centered, Earth-fixed coordinates.
 *
 * Constructors take known quantities. Each call evaluates one prediction and
 * optionally its derivatives with respect to the estimated state. Positions
 * are in meters, velocities in m/s, clock biases in seconds and ambiguities
 * in cycles. The geometric range includes the first-order Sagnac correction.
 */
#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/OptionalJacobian.h>
#include <gtsam/dllexport.h>
#include <gtsam/geometry/Point3.h>

namespace gtsam::gnss {

/**
 * Pseudorange from one satellite to a receiver with unknown position and clock.
 *
 * For satellite position @f$s@f$ and receiver position @f$p@f$, the corrected
 * range is @f$\rho(s,p)=\|s-p\|+\omega_e(s_x p_y-s_y p_x)/c@f$.
 * The code prediction adds the receiver and satellite clock contribution
 * @f$c(dt_r-dt_s)@f$. Atmospheric delays are excluded.
 * @ingroup navigation
 */
class GTSAM_EXPORT Pseudorange {
 public:
  /// Fix the satellite position in ECEF and satellite clock bias in seconds.
  Pseudorange(const Point3& satellitePosition, double satelliteClockBias);

  /// Predict the pseudorange in meters at the receiver antenna.
  double operator()(const Point3& position, double clockBias,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {}) const;

 private:
  Point3 satellitePosition_;
  double satelliteClockBias_;
};

/**
 * Carrier phase from one satellite, expressed as a range in meters.
 *
 * The prediction is @f$P+\lambda N@f$, where @f$P@f$ is the Pseudorange
 * prediction and @f$N@f$ is the ambiguity in cycles. One additional cycle
 * increases the prediction by one wavelength.
 * @ingroup navigation
 */
class GTSAM_EXPORT CarrierPhase {
 public:
  /// Fix the satellite position, clock bias and positive wavelength in m/cycle.
  CarrierPhase(const Point3& satellitePosition, double satelliteClockBias,
               double wavelength);

  /// Predict phase in meters with the ambiguity in cycles.
  double operator()(const Point3& position, double clockBias, double ambiguity,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const;

 private:
  Pseudorange pseudorange_;
  double wavelength_;
};

/**
 * Doppler prediction expressed as range rate in m/s.
 *
 * At a known receiver position, the derivative of the corrected geometric
 * range is affine in receiver velocity. The line of sight and Earth-rotation
 * terms are fixed at construction. Two receiver clock biases supply the drift
 * @f$(dt_k-dt_{k-1})/\Delta t@f$. Compare the prediction to a Doppler shift
 * @f$f_D@f$ in hertz by converting the observation to @f$-\lambda f_D@f$.
 * @ingroup navigation
 */
class GTSAM_EXPORT Doppler {
 public:
  /**
   * Fix the satellite position and velocity, satellite clock drift in s/s,
   * receiver position and positive interval between clock epochs in seconds.
   */
  Doppler(const Point3& satellitePosition, const Vector3& satelliteVelocity,
          double satelliteClockDrift, const Point3& receiverPosition,
          double dt);

  /// Predict range rate in m/s from velocity and successive clock biases.
  double operator()(const Vector3& velocity, double previousClockBias,
                    double currentClockBias,
                    OptionalJacobian<1, 3> Hvelocity = {},
                    OptionalJacobian<1, 1> Hprevious = {},
                    OptionalJacobian<1, 1> Hcurrent = {}) const;

 private:
  Matrix13 velocityGradient_;
  double satelliteRate_;
  double dt_;
};

/**
 * Rover-minus-base pseudorange for one satellite and a fixed base station.
 *
 * Each receiver uses the satellite position at its own observation time.
 * The prediction is @f$\rho(s_r,p_r)-\rho(s_b,p_b)+c\Delta dt@f$, where
 * @f$\Delta dt@f$ is the rover clock bias minus the base clock bias.
 * The base range is constant and the common satellite clock term cancels.
 * @ingroup navigation
 */
class GTSAM_EXPORT DifferentialPseudorange {
 public:
  /// Fix the two satellite positions and the base antenna position in ECEF.
  DifferentialPseudorange(const Point3& satelliteAtRover,
                          const Point3& satelliteAtBase,
                          const Point3& basePosition);

  /// Predict the code difference in meters at the rover position.
  double operator()(const Point3& position, double differentialClockBias,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {}) const;

 private:
  Point3 satelliteAtRover_;
  double baseRange_;
};

/**
 * Rover-minus-base carrier phase for one satellite on a common frequency.
 *
 * The prediction is @f$\Delta P+\lambda\Delta N@f$. The signed ambiguity
 * difference @f$\Delta N@f$ is in cycles and follows the same subtraction
 * order as the clock difference and DifferentialPseudorange.
 * @ingroup navigation
 */
class GTSAM_EXPORT DifferentialCarrierPhase {
 public:
  /// Fix the satellite and base geometry and positive wavelength in m/cycle.
  DifferentialCarrierPhase(const Point3& satelliteAtRover,
                           const Point3& satelliteAtBase,
                           const Point3& basePosition, double wavelength);

  /// Predict the phase difference in meters with the ambiguity in cycles.
  double operator()(const Point3& position, double differentialClockBias,
                    double ambiguity, OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const;

 private:
  DifferentialPseudorange pseudorange_;
  double wavelength_;
};

}  // namespace gtsam::gnss
