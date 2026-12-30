/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssModels.h
 * Predictions for GNSS observations in Earth-centered, Earth-fixed coordinates.
 *
 * Constructors take known quantities. Each call evaluates one prediction and
 * optionally its derivatives with respect to the estimated state. Positions
 * are in meters, velocities in m/s, clock biases in seconds and ambiguities
 * in cycles. Each model's constructor fixes its satellite and receiver data.
 * The geometric range includes the first-order Sagnac correction.
 */
#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/MatrixSerialization.h>
#include <gtsam/base/OptionalJacobian.h>
#include <gtsam/config.h>
#include <gtsam/geometry/Point3.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/nvp.hpp>
#endif

#include <Eigen/Geometry>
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

/**
 * Rate of change of geometricRange() in m/s, per second of reception time.
 *
 * The transmitter moves while the signal travels, which divides the rate by one
 * plus the transmitter's part of the range rate over c. RangeRate leaves this
 * out. It changes the rate by up to 2.4 mm/s for a GPS satellite and by about
 * 15 cm/s for a satellite at a height of 550 km. Coincident positions have a
 * zero rate and zero Jacobians.
 *
 * @param[in]  sat Satellite ECEF position at transmission (m).
 * @param[in]  satVelocity Satellite ECEF velocity at transmission (m/s).
 * @param[in]  rcv Receiver ECEF position at reception (m).
 * @param[in]  rcvVelocity Receiver ECEF velocity at reception (m/s).
 * @param[out] H_rcv Optional 1x3 Jacobian w.r.t. rcv.
 * @param[out] H_rcvVelocity Optional 1x3 Jacobian w.r.t. rcvVelocity.
 * @param[out] H_sat Optional 1x3 Jacobian w.r.t. sat.
 * @param[out] H_satVelocity Optional 1x3 Jacobian w.r.t. satVelocity.
 */
inline double geometricRangeRate(const Point3& sat, const Vector3& satVelocity,
                                 const Point3& rcv, const Vector3& rcvVelocity,
                                 OptionalJacobian<1, 3> H_rcv = {},
                                 OptionalJacobian<1, 3> H_rcvVelocity = {},
                                 OptionalJacobian<1, 3> H_sat = {},
                                 OptionalJacobian<1, 3> H_satVelocity = {}) {
  // Range gradients w.r.t. receiver and satellite.
  Matrix13 Dr;
  Point3 e;
  geometricRange(sat, rcv, Dr, &e);
  const bool coincident = e.isZero(0.0);
  const double sagnac = coincident ? 0.0 : OMGE / C_LIGHT;
  const Matrix13 Ds(e.x() + sagnac * rcv.y(), e.y() - sagnac * rcv.x(), e.z());

  const double satelliteRate = Ds.dot(satVelocity);
  const double scale = 1.0 / (1.0 + satelliteRate / C_LIGHT);
  const double rate = scale * (satelliteRate + Dr.dot(rcvVelocity));
  const double satelliteScale = scale * (1.0 - rate / C_LIGHT);

  if (H_rcvVelocity) *H_rcvVelocity = scale * Dr;
  if (H_satVelocity) *H_satVelocity = satelliteScale * Ds;
  if (H_rcv || H_sat) {
    // The line of sight turns with the velocity across it.
    Vector3 turning = Vector3::Zero();
    if (!coincident) {
      const Vector3 v = satelliteScale * satVelocity - scale * rcvVelocity;
      turning = (v - e * e.dot(v)) / (sat - rcv).norm();
    }
    if (H_rcv) {
      *H_rcv = -turning.transpose();
      (*H_rcv)(0, 0) -= sagnac * satelliteScale * satVelocity.y();
      (*H_rcv)(0, 1) += sagnac * satelliteScale * satVelocity.x();
    }
    if (H_sat) {
      *H_sat = turning.transpose();
      (*H_sat)(0, 0) += sagnac * scale * rcvVelocity.y();
      (*H_sat)(0, 1) -= sagnac * scale * rcvVelocity.x();
    }
  }
  return rate;
}

/// Validate the signal wavelength in meters per cycle.
inline double checkedWavelength(double wavelength) {
  if (!(wavelength > 0.0) || !std::isfinite(wavelength)) {
    throw std::invalid_argument("GNSS wavelength must be finite and positive");
  }
  return wavelength;
}

/// Code-division multiple access signals share a frequency across satellites.
enum class CdmaSignal {
  GpsL1,
  GpsL2,
  GpsL5,
  GalileoE1,
  GalileoE5a,
  GalileoE5b,
  GalileoE5,  ///< Combined E5a and E5b.
  GalileoE6,
  BeidouB1I,
  BeidouB1C,
  BeidouB2a,
  BeidouB2b,  ///< Also for B2I.
  BeidouB3I,
  QzssL1,
  QzssL2,
  QzssL5
};

/// Frequency-division multiple access signals require a satellite channel.
enum class FdmaSignal { GlonassG1, GlonassG2 };

/// Return the carrier frequency of a CDMA signal in Hz.
constexpr double frequency(CdmaSignal signal) {
  switch (signal) {
    case CdmaSignal::GpsL1:
    case CdmaSignal::GalileoE1:
    case CdmaSignal::BeidouB1C:
    case CdmaSignal::QzssL1:
      return 1575.42e6;
    case CdmaSignal::GpsL2:
    case CdmaSignal::QzssL2:
      return 1227.60e6;
    case CdmaSignal::GpsL5:
    case CdmaSignal::GalileoE5a:
    case CdmaSignal::BeidouB2a:
    case CdmaSignal::QzssL5:
      return 1176.45e6;
    case CdmaSignal::GalileoE5b:
    case CdmaSignal::BeidouB2b:
      return 1207.14e6;
    case CdmaSignal::GalileoE5:
      return 1191.795e6;
    case CdmaSignal::GalileoE6:
      return 1278.75e6;
    case CdmaSignal::BeidouB1I:
      return 1561.098e6;
    case CdmaSignal::BeidouB3I:
      return 1268.52e6;
  }
  throw std::invalid_argument("Unknown GNSS CDMA signal");
}

/**
 * Return the GLONASS carrier frequency in Hz for a signed channel.
 *
 * @param signal GLONASS G1 or G2.
 * @param channel Signed frequency channel from -7 to 6, distinct from the
 * satellite slot number. Some receivers report the channel plus 7 or 8.
 * For older satellites using higher channels, pass the wavelength directly.
 * @throws std::invalid_argument for an invalid signal or channel.
 */
inline double frequency(FdmaSignal signal, int channel) {
  if (channel < -7 || channel > 6) {
    throw std::invalid_argument("GLONASS channel must be between -7 and 6");
  }
  switch (signal) {
    case FdmaSignal::GlonassG1:
      return 1602.0e6 + 562.5e3 * channel;
    case FdmaSignal::GlonassG2:
      return 1246.0e6 + 437.5e3 * channel;
  }
  throw std::invalid_argument("Unknown GNSS FDMA signal");
}

namespace detail {

/// Fixed satellite geometry and clock shared by range and phase predictions.
struct ClockedRange {
  Point3 satellitePosition = Point3::Zero();
  double satelliteClockBias = 0.0;

  ClockedRange() = default;
  ClockedRange(const Point3& position, double clockBias)
      : satellitePosition(position), satelliteClockBias(clockBias) {}

  double operator()(const Point3& position, double clockBias,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {}) const {
    if (Hclock) (*Hclock)(0, 0) = C_LIGHT;
    return geometricRange(satellitePosition, position, Hposition) +
           C_LIGHT * (clockBias - satelliteClockBias);
  }

  bool equals(const ClockedRange& other, double tol = 1e-9) const {
    return traits<Point3>::Equals(satellitePosition, other.satellitePosition,
                                  tol) &&
           traits<double>::Equals(satelliteClockBias, other.satelliteClockBias,
                                  tol);
  }
};

/// Atmospheric prediction and derivatives, with an observable-specific iono
/// sign.
inline double atmosphericDelay(double wet, double iono, double wetMapping,
                               double signedIonoCoefficient,
                               OptionalJacobian<1, 1> Hwet,
                               OptionalJacobian<1, 1> Hiono) {
  if (Hwet) (*Hwet)(0, 0) = wetMapping;
  if (Hiono) (*Hiono)(0, 0) = signedIonoCoefficient;
  return wetMapping * wet + signedIonoCoefficient * iono;
}

}  // namespace detail

/// Pseudorange from one satellite to a receiver, in meters.
struct Pseudorange : public detail::ClockedRange {
  Pseudorange() = default;
  Pseudorange(const Point3& satellitePosition, double satelliteClockBias = 0.0)
      : ClockedRange(satellitePosition, satelliteClockBias) {}

  using ClockedRange::operator();
};

/// Carrier phase in meters, with an ambiguity in cycles.
struct CarrierPhase {
  detail::ClockedRange range;
  double wavelength = 1.0;

  CarrierPhase() = default;

  /**
   * Construct a carrier phase model with a known wavelength.
   *
   * @param wavelength Finite, positive wavelength in meters per cycle.
   * @param satellitePosition Satellite position (ECEF, m).
   * @param satelliteClockBias Satellite clock bias (s).
   * @throws std::invalid_argument for a nonpositive or nonfinite wavelength.
   */
  CarrierPhase(double wavelength, const Point3& satellitePosition,
               double satelliteClockBias = 0.0)
      : range(satellitePosition, satelliteClockBias),
        wavelength(checkedWavelength(wavelength)) {}

  /**
   * Construct a phase model for a CDMA signal.
   *
   * @param signal Carrier signal, for example `CdmaSignal::GpsL1`.
   * @param satellitePosition Satellite position (ECEF, m).
   * @param satelliteClockBias Satellite clock bias (s).
   * @throws std::invalid_argument for an unknown signal.
   */
  CarrierPhase(CdmaSignal signal, const Point3& satellitePosition,
               double satelliteClockBias = 0.0)
      : CarrierPhase(C_LIGHT / frequency(signal), satellitePosition,
                     satelliteClockBias) {}

  /**
   * Construct a phase model for a GLONASS frequency channel.
   *
   * @param signal GLONASS G1 or G2.
   * @param channel Signed frequency channel from -7 to 6, distinct from the
   * satellite slot number.
   * @param satellitePosition Satellite position (ECEF, m).
   * @param satelliteClockBias Satellite clock bias (s).
   * @throws std::invalid_argument for an invalid signal or channel.
   */
  CarrierPhase(FdmaSignal signal, int channel, const Point3& satellitePosition,
               double satelliteClockBias = 0.0)
      : CarrierPhase(C_LIGHT / frequency(signal, channel), satellitePosition,
                     satelliteClockBias) {}

  /**
   * Construct a carrier phase model for a CDMA signal, for example
   * WithGpsL1 in Python and MATLAB.
   *
   * @param satellitePosition Satellite position (ECEF, m).
   * @param satelliteClockBias Satellite clock bias (s), defaulting to zero.
   */
  template <CdmaSignal S>
  static CarrierPhase With(const Point3& satellitePosition,
                           double satelliteClockBias = 0.0) {
    return {S, satellitePosition, satelliteClockBias};
  }

  /**
   * Construct a carrier phase model for a GLONASS FDMA signal, for example
   * WithGlonassG1 in Python and MATLAB.
   *
   * @param channel Signed frequency channel from -7 to 6, distinct from the
   * satellite slot number.
   * @param satellitePosition Satellite position (ECEF, m).
   * @param satelliteClockBias Satellite clock bias (s), defaulting to zero.
   * @throws std::invalid_argument if the channel is outside [-7, 6].
   */
  template <FdmaSignal S>
  static CarrierPhase With(int channel, const Point3& satellitePosition,
                           double satelliteClockBias = 0.0) {
    return {S, channel, satellitePosition, satelliteClockBias};
  }

  double operator()(const Point3& position, double clockBias, double ambiguity,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    if (Hambiguity) (*Hambiguity)(0, 0) = wavelength;
    return range(position, clockBias, Hposition, Hclock) +
           wavelength * ambiguity;
  }

  bool equals(const CarrierPhase& other, double tol = 1e-9) const {
    return range.equals(other.range, tol) &&
           traits<double>::Equals(wavelength, other.wavelength, tol);
  }
};

/// Pseudorange with zenith wet and slant ionospheric delays in meters.
struct AtmosphericPseudorange {
  Pseudorange model;
  double tropoMapping = 1.0;
  double ionoCoefficient = 1.0;

  AtmosphericPseudorange() = default;
  /// Extend a pseudorange model with atmospheric delays.
  explicit AtmosphericPseudorange(const Pseudorange& model,
                                  double tropoMapping = 1.0,
                                  double ionoCoefficient = 1.0)
      : model(model),
        tropoMapping(tropoMapping),
        ionoCoefficient(ionoCoefficient) {}

  double operator()(const Point3& position, double clock, double wet,
                    double iono, OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hwet = {},
                    OptionalJacobian<1, 1> Hiono = {}) const {
    const double delay = detail::atmosphericDelay(wet, iono, tropoMapping,
                                                  ionoCoefficient, Hwet, Hiono);
    return model(position, clock, Hposition, Hclock) + delay;
  }

  bool equals(const AtmosphericPseudorange& other, double tol = 1e-9) const {
    return model.equals(other.model, tol) &&
           traits<double>::Equals(tropoMapping, other.tropoMapping, tol) &&
           traits<double>::Equals(ionoCoefficient, other.ionoCoefficient, tol);
  }
};

/// Carrier phase with atmospheric delays and an ambiguity in cycles.
struct AtmosphericCarrierPhase {
  CarrierPhase model;
  double tropoMapping = 1.0;
  double ionoCoefficient = 1.0;

  AtmosphericCarrierPhase() = default;
  /// Extend a carrier-phase model with atmospheric delays.
  explicit AtmosphericCarrierPhase(const CarrierPhase& model,
                                   double tropoMapping = 1.0,
                                   double ionoCoefficient = 1.0)
      : model(model),
        tropoMapping(tropoMapping),
        ionoCoefficient(ionoCoefficient) {}

  double operator()(const Point3& position, double clock, double wet,
                    double iono, double cycles,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hwet = {},
                    OptionalJacobian<1, 1> Hiono = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    const double delay = detail::atmosphericDelay(
        wet, iono, tropoMapping, -ionoCoefficient, Hwet, Hiono);
    return model(position, clock, cycles, Hposition, Hclock, Hambiguity) +
           delay;
  }

  bool equals(const AtmosphericCarrierPhase& other, double tol = 1e-9) const {
    return model.equals(other.model, tol) &&
           traits<double>::Equals(tropoMapping, other.tropoMapping, tol) &&
           traits<double>::Equals(ionoCoefficient, other.ionoCoefficient, tol);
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
 * @ingroup gnss
 */
struct RangeRate {
  Vector3 velocityGradient{0, 0, 0};  ///< ECEF velocity gradient with Sagnac.
  double satelliteRate = 0.0;  ///< Satellite motion and clock term (m/s).

  Point3 lineOfSight = Point3::Zero();  ///< ECEF direction for Doppler factors.

  RangeRate() = default;

  /**
   * Fix the satellite position and velocity, receiver position, and satellite
   * clock drift in s/s. Cache the ECEF unit line of sight.
   */
  RangeRate(const Point3& satellitePosition, const Vector3& satelliteVelocity,
            const Point3& receiverPosition, double satelliteClockDrift = 0.0) {
    // The receiver position derivative of range is its velocity coefficient.
    Matrix13 gradient;
    geometricRange(satellitePosition, receiverPosition, gradient, &lineOfSight);
    velocityGradient = gradient.transpose();
    // Earth-rotation (Sagnac) rate term:
    //   (OMGE/c) * (v_s.x*r_r.y + r_s.x*v_r.y - v_s.y*r_r.x - r_s.y*v_r.x)
    // The receiver terms are already in velocityGradient.
    const double sagnacRate =
        (OMGE / C_LIGHT) * (satelliteVelocity.x() * receiverPosition.y() -
                            satelliteVelocity.y() * receiverPosition.x());
    satelliteRate = lineOfSight.dot(satelliteVelocity) + sagnacRate -
                    C_LIGHT * satelliteClockDrift;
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

  bool equals(const RangeRate& other, double tol = 1e-9) const {
    return traits<Vector3>::Equals(velocityGradient, other.velocityGradient,
                                   tol) &&
           traits<double>::Equals(satelliteRate, other.satelliteRate, tol) &&
           traits<Point3>::Equals(lineOfSight, other.lineOfSight, tol);
  }
};

/**
 * Range rate in m/s to a transmitter, such as a satellite in low Earth orbit or
 * a transmitter on the ground.
 *
 * RangeRate fixes the receiver position, which suits GNSS satellites because
 * their range rate hardly depends on it. This model depends on the position and
 * uses geometricRangeRate(), so it can also locate the receiver. Use
 * withOrbitCorrections() if the orbit of a satellite is only known roughly.
 *
 * Products of a clock drift and the range rate are neglected. They reach 7 mm/s
 * for one part per million at 7 km/s.
 * @ingroup gnss
 */
struct TransmitterRangeRate {
  Point3 position = Point3::Zero();    ///< ECEF position at transmission (m).
  Vector3 velocity = Vector3::Zero();  ///< ECEF velocity (m/s).
  double clockDrift = 0.0;             ///< Known clock drift (s/s).

  /// Derivatives of the ECEF position and velocity w.r.t. the orbit
  /// corrections. They are zero without withOrbitCorrections().
  Matrix6 partials = Z_6x6;

  TransmitterRangeRate() = default;

  /**
   * Fix the state of a transmitter at the time of transmission.
   *
   * @param position Position (ECEF, m).
   * @param velocity Velocity (ECEF, m/s), zero on the ground.
   * @param clockDrift Known clock drift (s/s).
   * @throws std::invalid_argument if a value is not finite, as for a satellite
   *     whose orbit could not be computed.
   */
  explicit TransmitterRangeRate(const Point3& position,
                                const Vector3& velocity = Vector3::Zero(),
                                double clockDrift = 0.0)
      : position(position), velocity(velocity), clockDrift(clockDrift) {
    if (!position.allFinite() || !velocity.allFinite() ||
        !std::isfinite(clockDrift))
      throw std::invalid_argument("The transmitter state must be finite");
  }

  /**
   * Return this satellite with corrections to its nearly circular orbit, such
   * as one that was predicted from a two-line element set (TLE).
   *
   * The six corrections are in meters and stay the same during a pass, but not
   * from one pass to the next. While the satellite turns by the angle u around
   * the Earth, they move it by
   *
   * - l - 3/2 a u - 2 e1 sin(u) + 2 e2 cos(u) along the track,
   * - a + e1 cos(u) + e2 sin(u) away from the Earth, and
   * - i1 cos(u) + i2 sin(u) across the track, to the left of the velocity.
   *
   * Their order is (l, a, e1, e2, i1, i2). They correct the position along the
   * track, the semi-major axis, the eccentricity (2) and the orbital plane (2).
   * The motion solves the Clohessy-Wiltshire equations. The corrections enter
   * linearly, so 10 km along the track cause an error of about 7 m.
   *
   * @param elapsed Time in s since u was zero. All observations that share the
   *     corrections need the same start, such as the first observation.
   * @throws std::invalid_argument if elapsed is not finite, or if the state is
   *     not that of a nearly circular orbit, for example because it is in km.
   */
  TransmitterRangeRate withOrbitCorrections(double elapsed) const {
    const Vector3 earth(0.0, 0.0, OMGE);
    const Vector3 momentum = position.cross(velocity + earth.cross(position));
    constexpr double gravity = 3.986004418e14;  // Of the Earth (m^3/s^2).
    // This ratio is one for a circular orbit.
    const double ratio = momentum.squaredNorm() / (gravity * position.norm());
    if (!std::isfinite(elapsed) || !(std::abs(ratio - 1.0) < 0.1)) {
      throw std::invalid_argument(
          "Orbit corrections need a finite time and a nearly circular orbit");
    }
    const double rate = momentum.norm() / position.squaredNorm();
    const double u = rate * elapsed, c = std::cos(u), s = std::sin(u);
    Matrix3 axes;  // Directions of the radius, the track and the momentum.
    axes.col(0) = position.normalized();
    axes.col(2) = momentum.normalized();
    axes.col(1) = axes.col(2).cross(axes.col(0));

    // Offsets along these axes, and their derivatives w.r.t. the angle u.
    const Matrix36 offsets{{0.0, 1.0, c, s, 0.0, 0.0},
                           {1.0, -1.5 * u, -2.0 * s, 2.0 * c, 0.0, 0.0},
                           {0.0, 0.0, 0.0, 0.0, c, s}};
    const Matrix36 derivatives{{0.0, 0.0, -s, c, 0.0, 0.0},
                               {0.0, -1.5, -2.0 * c, -2.0 * s, 0.0, 0.0},
                               {0.0, 0.0, 0.0, 0.0, -s, c}};
    // The axes turn with the orbit, seen from the rotating Earth.
    const Matrix3 turning = skewSymmetric(rate * axes.col(2) - earth);
    TransmitterRangeRate result = *this;
    result.partials << axes * offsets,
        turning * axes * offsets + rate * axes * derivatives;
    return result;
  }

  /**
   * Predict the range rate in m/s.
   *
   * @param receiver Receiver position at reception (ECEF, m).
   * @param receiverVelocity Receiver velocity (ECEF, m/s).
   * @param receiverDrift Receiver clock drift (s/s).
   */
  double operator()(const Point3& receiver, const Vector3& receiverVelocity,
                    double receiverDrift, OptionalJacobian<1, 3> Hreceiver = {},
                    OptionalJacobian<1, 3> HreceiverVelocity = {},
                    OptionalJacobian<1, 1> HreceiverDrift = {}) const {
    if (HreceiverDrift) (*HreceiverDrift)(0, 0) = C_LIGHT;
    return geometricRangeRate(position, velocity, receiver, receiverVelocity,
                              Hreceiver, HreceiverVelocity) +
           C_LIGHT * (receiverDrift - clockDrift);
  }

  /**
   * Predict the range rate in m/s for an unknown clock and a rough orbit.
   *
   * @param receiver Receiver position at reception (ECEF, m).
   * @param receiverVelocity Receiver velocity (ECEF, m/s).
   * @param receiverDrift Receiver clock drift (s/s).
   * @param transmitterDrift Unknown part of the transmitter clock drift (s/s),
   *     which adds to clockDrift.
   * @param orbitCorrections Corrections from withOrbitCorrections() (m).
   */
  double operator()(const Point3& receiver, const Vector3& receiverVelocity,
                    double receiverDrift, double transmitterDrift,
                    const Vector6& orbitCorrections,
                    OptionalJacobian<1, 3> Hreceiver = {},
                    OptionalJacobian<1, 3> HreceiverVelocity = {},
                    OptionalJacobian<1, 1> HreceiverDrift = {},
                    OptionalJacobian<1, 1> HtransmitterDrift = {},
                    OptionalJacobian<1, 6> HorbitCorrections = {}) const {
    const Vector6 change = partials * orbitCorrections;
    Matrix16 Hstate;
    OptionalJacobian<1, 6> D(HorbitCorrections ? &Hstate : nullptr);
    const double rate = geometricRangeRate(
        position + change.head<3>(), velocity + change.tail<3>(), receiver,
        receiverVelocity, Hreceiver, HreceiverVelocity, D.cols<3>(0),
        D.cols<3>(3));
    if (HreceiverDrift) (*HreceiverDrift)(0, 0) = C_LIGHT;
    if (HtransmitterDrift) (*HtransmitterDrift)(0, 0) = -C_LIGHT;
    if (HorbitCorrections) *HorbitCorrections = Hstate * partials;
    return rate + C_LIGHT * (receiverDrift - clockDrift - transmitterDrift);
  }

  bool equals(const TransmitterRangeRate& other, double tol = 1e-9) const {
    return traits<Point3>::Equals(position, other.position, tol) &&
           traits<Vector3>::Equals(velocity, other.velocity, tol) &&
           traits<double>::Equals(clockDrift, other.clockDrift, tol) &&
           equal_with_abs_tol(partials, other.partials, tol);
  }
};

namespace detail {

/// Fixed rover satellite position and cached base-side geometric range.
struct DifferencedRange {
  Point3 satelliteAtRover = Point3::Zero();
  double baseRange = 0.0;

  DifferencedRange() = default;
  DifferencedRange(const Point3& basePosition, const Point3& satelliteAtBase,
                   const Point3& satelliteAtRover)
      : satelliteAtRover(satelliteAtRover),
        baseRange(geometricRange(satelliteAtBase, basePosition)) {}

  double operator()(const Point3& roverPosition,
                    OptionalJacobian<1, 3> Hposition = {}) const {
    return geometricRange(satelliteAtRover, roverPosition, Hposition) -
           baseRange;
  }

  bool equals(const DifferencedRange& other, double tol = 1e-9) const {
    return traits<Point3>::Equals(satelliteAtRover, other.satelliteAtRover,
                                  tol) &&
           traits<double>::Equals(baseRange, other.baseRange, tol);
  }
};

}  // namespace detail

/// Rover-minus-base pseudorange with the receiver clock difference excluded.
struct DifferencedPseudorange : public detail::DifferencedRange {
  DifferencedPseudorange() = default;
  /// Fix the base position and satellite positions at base and rover times.
  DifferencedPseudorange(const Point3& basePosition,
                         const Point3& satelliteAtBase,
                         const Point3& satelliteAtRover)
      : DifferencedRange(basePosition, satelliteAtBase, satelliteAtRover) {}

  using DifferencedRange::operator();
};

/// Rover-minus-base phase in meters with an ambiguity in cycles.
struct DifferencedCarrierPhase {
  detail::DifferencedRange range;
  double wavelength = 1.0;

  DifferencedCarrierPhase() = default;

  /**
   * Construct a rover-minus-base phase model with a known wavelength.
   *
   * @param wavelength Finite, positive wavelength in meters per cycle.
   * @param basePosition Base antenna position (ECEF, m).
   * @param satelliteAtBase Satellite position for the base (ECEF, m).
   * @param satelliteAtRover Satellite position for the rover (ECEF, m).
   * @throws std::invalid_argument for a nonpositive or nonfinite wavelength.
   */
  DifferencedCarrierPhase(double wavelength, const Point3& basePosition,
                          const Point3& satelliteAtBase,
                          const Point3& satelliteAtRover)
      : range(basePosition, satelliteAtBase, satelliteAtRover),
        wavelength(checkedWavelength(wavelength)) {}

  /**
   * Construct a rover-minus-base phase model for a CDMA signal.
   *
   * @param signal Carrier signal, for example `CdmaSignal::GpsL1`.
   * @param basePosition Base antenna position (ECEF, m).
   * @param satelliteAtBase Satellite position for the base (ECEF, m).
   * @param satelliteAtRover Satellite position for the rover (ECEF, m).
   * @throws std::invalid_argument for an unknown signal.
   */
  DifferencedCarrierPhase(CdmaSignal signal, const Point3& basePosition,
                          const Point3& satelliteAtBase,
                          const Point3& satelliteAtRover)
      : DifferencedCarrierPhase(C_LIGHT / frequency(signal), basePosition,
                                satelliteAtBase, satelliteAtRover) {}

  /**
   * Construct a rover-minus-base phase model for a GLONASS frequency channel.
   *
   * @param signal GLONASS G1 or G2.
   * @param channel Signed frequency channel from -7 to 6, distinct from the
   * satellite slot number.
   * @param basePosition Base antenna position (ECEF, m).
   * @param satelliteAtBase Satellite position for the base (ECEF, m).
   * @param satelliteAtRover Satellite position for the rover (ECEF, m).
   * @throws std::invalid_argument for an invalid signal or channel.
   */
  DifferencedCarrierPhase(FdmaSignal signal, int channel,
                          const Point3& basePosition,
                          const Point3& satelliteAtBase,
                          const Point3& satelliteAtRover)
      : DifferencedCarrierPhase(C_LIGHT / frequency(signal, channel),
                                basePosition, satelliteAtBase,
                                satelliteAtRover) {}

  /**
   * Construct a rover-minus-base phase model for a CDMA signal, for example
   * WithGpsL1 in Python and MATLAB.
   *
   * @param basePosition Base antenna position (ECEF, m).
   * @param satelliteAtBase Satellite position for the base (ECEF, m).
   * @param satelliteAtRover Satellite position for the rover (ECEF, m).
   */
  template <CdmaSignal S>
  static DifferencedCarrierPhase With(const Point3& basePosition,
                                      const Point3& satelliteAtBase,
                                      const Point3& satelliteAtRover) {
    return {S, basePosition, satelliteAtBase, satelliteAtRover};
  }

  /**
   * Construct a rover-minus-base phase model for a GLONASS FDMA signal, for
   * example WithGlonassG1 in Python and MATLAB.
   *
   * @param channel Signed frequency channel from -7 to 6, distinct from the
   * satellite slot number.
   * @param basePosition Base antenna position (ECEF, m).
   * @param satelliteAtBase Satellite position for the base (ECEF, m).
   * @param satelliteAtRover Satellite position for the rover (ECEF, m).
   * @throws std::invalid_argument if the channel is outside [-7, 6].
   */
  template <FdmaSignal S>
  static DifferencedCarrierPhase With(int channel, const Point3& basePosition,
                                      const Point3& satelliteAtBase,
                                      const Point3& satelliteAtRover) {
    return {S, channel, basePosition, satelliteAtBase, satelliteAtRover};
  }

  double operator()(const Point3& position, double cycles,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    if (Hambiguity) (*Hambiguity)(0, 0) = wavelength;
    return range(position, Hposition) + wavelength * cycles;
  }

  bool equals(const DifferencedCarrierPhase& other, double tol = 1e-9) const {
    return range.equals(other.range, tol) &&
           traits<double>::Equals(wavelength, other.wavelength, tol);
  }
};

#if GTSAM_ENABLE_BOOST_SERIALIZATION
namespace detail {
template <class Archive>
void serialize(Archive& ar, ClockedRange& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("satellitePosition", model.satellitePosition);
  ar& make_nvp("satelliteClockBias", model.satelliteClockBias);
}

template <class Archive>
void serialize(Archive& ar, DifferencedRange& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("satelliteAtRover", model.satelliteAtRover);
  ar& make_nvp("baseRange", model.baseRange);
}

template <class Archive, class Model>
void serializeAtmospheric(Archive& ar, Model& model) {
  using boost::serialization::make_nvp;
  ar& make_nvp("model", model.model);
  ar& make_nvp("tropoMapping", model.tropoMapping);
  ar& make_nvp("ionoCoefficient", model.ionoCoefficient);
}
}  // namespace detail

/// Serialize the fixed data of a pseudorange prediction.
template <class Archive>
void serialize(Archive& ar, Pseudorange& model, unsigned int version) {
  detail::serialize(ar, static_cast<detail::ClockedRange&>(model), version);
}

/// Store satellite geometry and the phase ambiguity scale.
template <class Archive>
void serialize(Archive& ar, CarrierPhase& model, unsigned int) {
  ar& boost::serialization::make_nvp("pseudorange", model.range);
  ar& boost::serialization::make_nvp("wavelength", model.wavelength);
  if constexpr (Archive::is_loading::value) checkedWavelength(model.wavelength);
}

template <class Archive>
void serialize(Archive& ar, AtmosphericPseudorange& model, unsigned int) {
  detail::serializeAtmospheric(ar, model);
}

template <class Archive>
void serialize(Archive& ar, AtmosphericCarrierPhase& model, unsigned int) {
  detail::serializeAtmospheric(ar, model);
}

template <class Archive>
void serialize(Archive& ar, DifferencedPseudorange& model,
               unsigned int version) {
  detail::serialize(ar, static_cast<detail::DifferencedRange&>(model), version);
}

template <class Archive>
void serialize(Archive& ar, DifferencedCarrierPhase& model, unsigned int) {
  ar& boost::serialization::make_nvp("range", model.range);
  ar& boost::serialization::make_nvp("wavelength", model.wavelength);
  if constexpr (Archive::is_loading::value) checkedWavelength(model.wavelength);
}

/// Store the affine rate coefficients and ECEF line of sight.
template <class Archive>
void serialize(Archive& ar, RangeRate& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("velocityGradient", model.velocityGradient);
  ar& make_nvp("satelliteRate", model.satelliteRate);
  ar& make_nvp("lineOfSight", model.lineOfSight);
}

/// Store the transmitter state and the derivatives of its orbit corrections.
template <class Archive>
void serialize(Archive& ar, TransmitterRangeRate& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("position", model.position);
  ar& make_nvp("velocity", model.velocity);
  ar& make_nvp("clockDrift", model.clockDrift);
  ar& make_nvp("partials", model.partials);
}

#endif

}  // namespace gtsam::gnss
