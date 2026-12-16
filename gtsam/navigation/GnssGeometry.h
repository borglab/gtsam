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
#include <gtsam/geometry/Point3.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace gtsam::gnss {

/// Speed of light in a vacuum (m/s).
inline constexpr double C_LIGHT = 299792458.0;

/// WGS-84 Earth rotation rate (rad/s).
inline constexpr double OMGE = 7.2921151467e-5;

/**
 * Geometric distance with Sagnac correction.
 *
 * Computes the Euclidean distance between a satellite and a receiver in ECEF,
 * plus the first-order Sagnac correction for the rotating Earth.  When the
 * satellite and receiver positions coincide (within machine epsilon) the unit
 * vector is set to zero and the optional Jacobian is set to zero, which avoids
 * NaNs from dividing by zero.
 *
 * @param[in]  sat   Satellite ECEF position (m).
 * @param[in]  rcv   Receiver ECEF position (m).
 * @param[out] H_rcv Optional Jacobian of the returned range w.r.t. rcv (1x3).
 *                   Includes the contribution from the Sagnac term.
 * @param[out] direction Optional unit vector from receiver to satellite.
 * @return     Geometric range with Sagnac correction (m).
 */
inline double geometricRange(const Point3& sat, const Point3& rcv,
                             OptionalJacobian<1, 3> H_rcv = {},
                             Point3* direction = nullptr) {
  const Point3 dr = sat - rcv;
  const double r = dr.norm();
  const double sagnac =
      OMGE * (sat.x() * rcv.y() - sat.y() * rcv.x()) / C_LIGHT;
  if (r < std::numeric_limits<double>::epsilon()) {
    if (direction) *direction = Point3::Zero();
    if (H_rcv) H_rcv->setZero();
    return sagnac;
  }
  if (!direction && !H_rcv) return r + sagnac;
  const Point3 e = dr / r;
  if (direction) *direction = e;
  if (H_rcv) {
    // The range gradient is -e plus the Sagnac correction.
    (*H_rcv)(0, 0) = -e.x() - OMGE * sat.y() / C_LIGHT;
    (*H_rcv)(0, 1) = -e.y() + OMGE * sat.x() / C_LIGHT;
    (*H_rcv)(0, 2) = -e.z();
  }
  return r + sagnac;
}

/// Validate the signal wavelength in meters per cycle.
inline double checkedWavelength(double wavelength) {
  if (!(wavelength > 0.0) || !std::isfinite(wavelength)) {
    throw std::invalid_argument("GNSS wavelength must be finite and positive");
  }
  return wavelength;
}

/**
 * Pseudorange from one satellite to a receiver with unknown position and clock.
 *
 * For satellite position @f$s@f$ and receiver position @f$p@f$, the corrected
 * range is @f$\rho(s,p)=\|s-p\|+\omega_e(s_x p_y-s_y p_x)/c@f$.
 * The code prediction adds the receiver and satellite clock contribution
 * @f$c(dt_r-dt_s)@f$. Atmospheric delays are excluded.
 * @ingroup navigation
 */
struct Pseudorange {
  Point3 satellitePosition = Point3::Zero();  ///< Satellite ECEF position (m).
  double satelliteClockBias = 0.0;            ///< Satellite clock bias (s).

  /// Initialize empty geometry for factor deserialization.
  Pseudorange() = default;

  /// Fix the satellite position in ECEF and satellite clock bias in seconds.
  Pseudorange(const Point3& satellitePosition, double satelliteClockBias)
      : satellitePosition(satellitePosition),
        satelliteClockBias(satelliteClockBias) {}

  /// Predict the pseudorange in meters at the receiver antenna.
  double operator()(const Point3& position, double clockBias,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {}) const {
    if (Hclock) (*Hclock)(0, 0) = C_LIGHT;
    return geometricRange(satellitePosition, position, Hposition) +
           C_LIGHT * (clockBias - satelliteClockBias);
  }
};

/**
 * Carrier phase from one satellite, expressed as a range in meters.
 *
 * The prediction is @f$P+\lambda N@f$, where @f$P@f$ is the Pseudorange
 * prediction and @f$N@f$ is the ambiguity in cycles. One additional cycle
 * increases the prediction by one wavelength.
 * @ingroup navigation
 */
struct CarrierPhase {
  Pseudorange pseudorange;  ///< Code prediction.
  double wavelength = 1.0;  ///< Wavelength in meters per cycle.

  /// Initialize empty geometry for factor deserialization.
  CarrierPhase() = default;

  /// Fix the satellite position, clock bias and positive wavelength in m/cycle.
  CarrierPhase(const Point3& satellitePosition, double satelliteClockBias,
               double wavelength)
      : pseudorange(satellitePosition, satelliteClockBias),
        wavelength(checkedWavelength(wavelength)) {}

  /// Predict phase in meters with the ambiguity in cycles.
  double operator()(const Point3& position, double clockBias, double ambiguity,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    if (Hambiguity) (*Hambiguity)(0, 0) = wavelength;
    return pseudorange(position, clockBias, Hposition, Hclock) +
           wavelength * ambiguity;
  }
};

/**
 * Doppler prediction expressed as range rate in m/s.
 *
 * At a known receiver position, the derivative of the corrected geometric
 * range is affine in receiver velocity. The line of sight and Earth-rotation
 * terms are fixed at construction. The receiver clock drift is in seconds
 * per second. Compare the prediction to a Doppler shift @f$f_D@f$ in hertz
 * by converting the observation to @f$-\lambda f_D@f$.
 * @ingroup navigation
 */
struct Doppler {
  Vector3 velocityGradient{0, 0, 0};  ///< ECEF derivative including Sagnac.
  double satelliteRate = 0.0;  ///< Satellite motion and clock term (m/s).

  /// Reuse the fixed range-rate coefficients of a prepared observation.
  Doppler(const Vector3& velocityGradient, double satelliteRate)
      : velocityGradient(velocityGradient), satelliteRate(satelliteRate) {}

  /**
   * Fix the satellite position and velocity, satellite clock drift in s/s,
   * and receiver position. Optionally return the unit line of sight.
   */
  Doppler(const Point3& satellitePosition, const Vector3& satelliteVelocity,
          double satelliteClockDrift, const Point3& receiverPosition,
          Point3* direction = nullptr) {
    // The receiver position derivative of range is its velocity coefficient.
    Matrix13 gradient;
    Point3 los;
    geometricRange(satellitePosition, receiverPosition, gradient, &los);
    if (direction) *direction = los;
    velocityGradient = gradient.transpose();
    // Earth-rotation (Sagnac) rate term:
    //   (OMGE/c) * (v_s.x*r_r.y + r_s.x*v_r.y - v_s.y*r_r.x - r_s.y*v_r.x)
    // The receiver terms are already in velocityGradient.
    const double sagnacRate =
        (OMGE / C_LIGHT) * (satelliteVelocity.x() * receiverPosition.y() -
                            satelliteVelocity.y() * receiverPosition.x());
    satelliteRate =
        los.dot(satelliteVelocity) + sagnacRate - C_LIGHT * satelliteClockDrift;
  }

  /// Predict range rate in m/s from velocity and receiver clock drift in s/s.
  double operator()(const Vector3& velocity, double clockDrift,
                    OptionalJacobian<1, 3> Hvelocity = {},
                    OptionalJacobian<1, 1> Hdrift = {}) const {
    if (Hvelocity) *Hvelocity = velocityGradient.transpose();
    if (Hdrift) (*Hdrift)(0, 0) = C_LIGHT;
    return satelliteRate + C_LIGHT * clockDrift +
           velocityGradient.dot(velocity);
  }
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
struct DifferentialPseudorange {
  Point3 satelliteAtRover{0, 0, 0};  ///< Satellite at rover epoch (ECEF, m).
  double baseRange = 0.0;            ///< Corrected base range in meters.

  /// Initialize empty geometry for batch deserialization.
  DifferentialPseudorange() = default;

  /// Fix the two satellite positions and the base antenna position in ECEF.
  DifferentialPseudorange(const Point3& satelliteAtRover,
                          const Point3& satelliteAtBase,
                          const Point3& basePosition)
      : satelliteAtRover(satelliteAtRover),
        baseRange(geometricRange(satelliteAtBase, basePosition)) {}

  /// Predict the code difference in meters at the rover position.
  double operator()(const Point3& position, double differentialClockBias,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {}) const {
    if (Hclock) (*Hclock)(0, 0) = C_LIGHT;
    const double roverRange =
        geometricRange(satelliteAtRover, position, Hposition);
    return (roverRange - baseRange) + C_LIGHT * differentialClockBias;
  }
};

/**
 * Rover-minus-base carrier phase for one satellite on a common frequency.
 *
 * The prediction is @f$\Delta P+\lambda\Delta N@f$. The signed ambiguity
 * difference @f$\Delta N@f$ is in cycles and follows the same subtraction
 * order as the clock difference and DifferentialPseudorange.
 * @ingroup navigation
 */
struct DifferentialCarrierPhase {
  DifferentialPseudorange pseudorange;  ///< Code prediction.
  double wavelength;                    ///< Wavelength in meters per cycle.

  /// Fix the satellite and base geometry and positive wavelength in m/cycle.
  DifferentialCarrierPhase(const Point3& satelliteAtRover,
                           const Point3& satelliteAtBase,
                           const Point3& basePosition, double wavelength)
      : pseudorange(satelliteAtRover, satelliteAtBase, basePosition),
        wavelength(checkedWavelength(wavelength)) {}

  /// Predict the phase difference in meters with the ambiguity in cycles.
  double operator()(const Point3& position, double differentialClockBias,
                    double ambiguity, OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    if (Hambiguity) (*Hambiguity)(0, 0) = wavelength;
    return pseudorange(position, differentialClockBias, Hposition, Hclock) +
           wavelength * ambiguity;
  }
};

}  // namespace gtsam::gnss
