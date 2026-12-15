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
#include <gtsam/base/Testable.h>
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
 * Sagnac-corrected range and clock offset for one satellite.
 *
 * The satellite position and clock bias are fixed for an observation. Given
 * the ECEF antenna position @f$p@f$ and receiver clock bias @f$dt_r@f$, the
 * predicted range in meters is
 * @f[
 *   g(p,dt_r) = \rho(p) + c(dt_r - dt_s).
 * @f]
 * Both clocks are in seconds. geometricRange() supplies the range
 * @f$\rho@f$ and its derivative with respect to the antenna position.
 */
struct SatelliteRange {
  Point3 position = Point3::Zero();  ///< Satellite ECEF position in meters.
  double clockBias = 0.0;            ///< Satellite clock bias in seconds.

  /**
   * Return the Sagnac-corrected distance to the ECEF receiver in meters.
   * Optionally compute its receiver Jacobian and the unit vector from
   * receiver to satellite. At coincident positions both outputs are zero.
   */
  double geometricRange(const Point3& rcv, OptionalJacobian<1, 3> H_rcv = {},
                        Point3* direction = nullptr) const {
    const Point3 dr = position - rcv;
    const double r = dr.norm();
    const double sagnac =
        OMGE * (position.x() * rcv.y() - position.y() * rcv.x()) / C_LIGHT;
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
      (*H_rcv)(0, 0) = -e.x() - OMGE * position.y() / C_LIGHT;
      (*H_rcv)(0, 1) = -e.y() + OMGE * position.x() / C_LIGHT;
      (*H_rcv)(0, 2) = -e.z();
    }
    return r + sagnac;
  }

  /// Predict the range including the receiver and satellite clocks.
  double operator()(const Point3& antenna, double receiverClock,
                    OptionalJacobian<1, 3> H = {},
                    OptionalJacobian<1, 1> Hclock = {}) const {
    if (Hclock) (*Hclock)(0, 0) = C_LIGHT;
    return geometricRange(antenna, H) + C_LIGHT * (receiverClock - clockBias);
  }

  /// Compare the fixed satellite data for two observations.
  bool equals(const SatelliteRange& other, double tol) const {
    return traits<Point3>::Equals(position, other.position, tol) &&
           traits<double>::Equals(clockBias, other.clockBias, tol);
  }
};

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
 * @param[out] e     Unit vector from receiver to satellite.
 * @param[out] H_rcv Optional Jacobian of the returned range w.r.t. rcv (1x3).
 *                   Includes the contribution from the Sagnac term.
 * @return     Geometric range with Sagnac correction (m).
 */
inline double geodist(const Point3& sat, const Point3& rcv, Point3& e,
                      OptionalJacobian<1, 3> H_rcv = {}) {
  return SatelliteRange{sat}.geometricRange(rcv, H_rcv, &e);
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
class Pseudorange {
 public:
  /// Fix the satellite position in ECEF and satellite clock bias in seconds.
  Pseudorange(const Point3& satellitePosition, double satelliteClockBias)
      : satellite_{satellitePosition, satelliteClockBias} {}

  /// Predict the pseudorange in meters at the receiver antenna.
  double operator()(const Point3& position, double clockBias,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {}) const {
    return satellite_(position, clockBias, Hposition, Hclock);
  }

 private:
  SatelliteRange satellite_;
};

/**
 * Carrier phase from one satellite, expressed as a range in meters.
 *
 * The prediction is @f$P+\lambda N@f$, where @f$P@f$ is the Pseudorange
 * prediction and @f$N@f$ is the ambiguity in cycles. One additional cycle
 * increases the prediction by one wavelength.
 * @ingroup navigation
 */
class CarrierPhase {
 public:
  /// Fix the satellite position, clock bias and positive wavelength in m/cycle.
  CarrierPhase(const Point3& satellitePosition, double satelliteClockBias,
               double wavelength)
      : pseudorange_(satellitePosition, satelliteClockBias),
        wavelength_(checkedWavelength(wavelength)) {}

  /// Predict phase in meters with the ambiguity in cycles.
  double operator()(const Point3& position, double clockBias, double ambiguity,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    if (Hambiguity) (*Hambiguity)(0, 0) = wavelength_;
    return pseudorange_(position, clockBias, Hposition, Hclock) +
           wavelength_ * ambiguity;
  }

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
class Doppler {
 public:
  /**
   * Fix the satellite position and velocity, satellite clock drift in s/s,
   * receiver position and positive interval between clock epochs in seconds.
   */
  Doppler(const Point3& satellitePosition, const Vector3& satelliteVelocity,
          double satelliteClockDrift, const Point3& receiverPosition, double dt)
      : dt_(dt) {
    if (!(dt > 0.0) || !std::isfinite(dt)) {
      throw std::invalid_argument(
          "Doppler interval must be finite and positive");
    }

    // The receiver position derivative of range is its velocity coefficient.
    Point3 direction;
    geodist(satellitePosition, receiverPosition, direction, velocityGradient_);
    // Differentiate the satellite side of the same Sagnac correction.
    const double sagnacRate =
        (OMGE / C_LIGHT) * (satelliteVelocity.x() * receiverPosition.y() -
                            satelliteVelocity.y() * receiverPosition.x());
    satelliteRate_ = direction.dot(satelliteVelocity) + sagnacRate -
                     C_LIGHT * satelliteClockDrift;
  }

  /// Predict range rate in m/s from velocity and successive clock biases.
  double operator()(const Vector3& velocity, double previousClockBias,
                    double currentClockBias,
                    OptionalJacobian<1, 3> Hvelocity = {},
                    OptionalJacobian<1, 1> Hprevious = {},
                    OptionalJacobian<1, 1> Hcurrent = {}) const {
    if (Hvelocity) *Hvelocity = velocityGradient_;
    if (Hprevious) (*Hprevious)(0, 0) = -C_LIGHT / dt_;
    if (Hcurrent) (*Hcurrent)(0, 0) = C_LIGHT / dt_;
    const double drift = (currentClockBias - previousClockBias) / dt_;
    return satelliteRate_ + velocityGradient_.dot(velocity) + C_LIGHT * drift;
  }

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
class DifferentialPseudorange {
 public:
  /// Fix the two satellite positions and the base antenna position in ECEF.
  DifferentialPseudorange(const Point3& satelliteAtRover,
                          const Point3& satelliteAtBase,
                          const Point3& basePosition)
      : satelliteAtRover_(satelliteAtRover),
        baseRange_(
            SatelliteRange{satelliteAtBase}.geometricRange(basePosition)) {}

  /// Predict the code difference in meters at the rover position.
  double operator()(const Point3& position, double differentialClockBias,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {}) const {
    if (Hclock) (*Hclock)(0, 0) = C_LIGHT;
    const double roverRange =
        SatelliteRange{satelliteAtRover_}.geometricRange(position, Hposition);
    return (roverRange - baseRange_) + C_LIGHT * differentialClockBias;
  }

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
class DifferentialCarrierPhase {
 public:
  /// Fix the satellite and base geometry and positive wavelength in m/cycle.
  DifferentialCarrierPhase(const Point3& satelliteAtRover,
                           const Point3& satelliteAtBase,
                           const Point3& basePosition, double wavelength)
      : pseudorange_(satelliteAtRover, satelliteAtBase, basePosition),
        wavelength_(checkedWavelength(wavelength)) {}

  /// Predict the phase difference in meters with the ambiguity in cycles.
  double operator()(const Point3& position, double differentialClockBias,
                    double ambiguity, OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    if (Hambiguity) (*Hambiguity)(0, 0) = wavelength_;
    return pseudorange_(position, differentialClockBias, Hposition, Hclock) +
           wavelength_ * ambiguity;
  }

 private:
  DifferentialPseudorange pseudorange_;
  double wavelength_;
};

}  // namespace gtsam::gnss
