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
#include <gtsam/base/OptionalJacobian.h>
#include <gtsam/config.h>
#include <gtsam/geometry/Point3.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/nvp.hpp>
#endif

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
 * Validate a GLONASS frequency channel.
 *
 * @param channel Signed channel number. It is not the slot number in the
 * satellite's ID, and some receivers report the channel plus 7 or 8. Satellites
 * launched until 2005 also used higher channels. For their data, pass the
 * wavelength instead.
 * @throws std::invalid_argument if the channel is outside -7 to 6.
 */
inline int checkedGlonassChannel(int channel) {
  if (channel < -7 || channel > 6) {
    throw std::invalid_argument("GLONASS channel must be between -7 and 6");
  }
  return channel;
}

/// Carrier frequencies (Hz).
namespace frequency {

inline constexpr double GpsL1 = 1575.42e6;
inline constexpr double GpsL2 = 1227.60e6;
inline constexpr double GpsL5 = 1176.45e6;
inline constexpr double GalileoE1 = 1575.42e6;
inline constexpr double GalileoE5a = 1176.45e6;
inline constexpr double GalileoE5b = 1207.14e6;
inline constexpr double GalileoE5 = 1191.795e6;  ///< Combined E5a and E5b.
inline constexpr double GalileoE6 = 1278.75e6;
inline constexpr double BeidouB1I = 1561.098e6;
inline constexpr double BeidouB1C = 1575.42e6;
inline constexpr double BeidouB2a = 1176.45e6;
inline constexpr double BeidouB2b = 1207.14e6;  ///< Also for B2I.
inline constexpr double BeidouB3I = 1268.52e6;
inline constexpr double QzssL1 = 1575.42e6;
inline constexpr double QzssL2 = 1227.60e6;
inline constexpr double QzssL5 = 1176.45e6;

/// GLONASS G1 frequency on a signed channel, from -7 to 6.
inline double glonassG1(int channel) {
  return 1602.0e6 + 562.5e3 * checkedGlonassChannel(channel);
}

/// GLONASS G2 frequency on a signed channel, from -7 to 6.
inline double glonassG2(int channel) {
  return 1246.0e6 + 437.5e3 * checkedGlonassChannel(channel);
}

}  // namespace frequency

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

  /// Fix satellite geometry, clock bias in seconds and wavelength in m/cycle.
  CarrierPhase(double wavelength, const Point3& satellitePosition,
               double satelliteClockBias = 0.0)
      : range(satellitePosition, satelliteClockBias),
        wavelength(checkedWavelength(wavelength)) {}

  /// @name Named constructors, which supply the wavelength of the signal.
  /// @{

  /// GPS L1 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase GpsL1(const Point3& satellitePosition,
                            double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::GpsL1, satellitePosition, satelliteClockBias};
  }

  /// GPS L2 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase GpsL2(const Point3& satellitePosition,
                            double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::GpsL2, satellitePosition, satelliteClockBias};
  }

  /// GPS L5 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase GpsL5(const Point3& satellitePosition,
                            double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::GpsL5, satellitePosition, satelliteClockBias};
  }

  /// Galileo E1 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase GalileoE1(const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::GalileoE1, satellitePosition,
            satelliteClockBias};
  }

  /// Galileo E5a phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase GalileoE5a(const Point3& satellitePosition,
                                 double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::GalileoE5a, satellitePosition,
            satelliteClockBias};
  }

  /// Galileo E5b phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase GalileoE5b(const Point3& satellitePosition,
                                 double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::GalileoE5b, satellitePosition,
            satelliteClockBias};
  }

  /// Galileo combined E5 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase GalileoE5(const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::GalileoE5, satellitePosition,
            satelliteClockBias};
  }

  /// Galileo E6 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase GalileoE6(const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::GalileoE6, satellitePosition,
            satelliteClockBias};
  }

  /// BeiDou B1I phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase BeidouB1I(const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::BeidouB1I, satellitePosition,
            satelliteClockBias};
  }

  /// BeiDou B1C phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase BeidouB1C(const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::BeidouB1C, satellitePosition,
            satelliteClockBias};
  }

  /// BeiDou B2a phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase BeidouB2a(const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::BeidouB2a, satellitePosition,
            satelliteClockBias};
  }

  /// BeiDou B2b or B2I phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase BeidouB2b(const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::BeidouB2b, satellitePosition,
            satelliteClockBias};
  }

  /// BeiDou B3I phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase BeidouB3I(const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::BeidouB3I, satellitePosition,
            satelliteClockBias};
  }

  /// QZSS L1 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase QzssL1(const Point3& satellitePosition,
                             double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::QzssL1, satellitePosition, satelliteClockBias};
  }

  /// QZSS L2 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase QzssL2(const Point3& satellitePosition,
                             double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::QzssL2, satellitePosition, satelliteClockBias};
  }

  /// QZSS L5 phase. Position in ECEF meters, clock bias in seconds.
  static CarrierPhase QzssL5(const Point3& satellitePosition,
                             double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::QzssL5, satellitePosition, satelliteClockBias};
  }

  /**
   * GLONASS G1 phase.
   *
   * @param channel Signed frequency channel from -7 to 6, not the slot number
   * in the satellite's ID. Some receivers report it plus 7 or 8.
   * @param satellitePosition Satellite ECEF position (m).
   * @param satelliteClockBias Satellite clock bias (s).
   * @throws std::invalid_argument if the channel is outside that range.
   */
  static CarrierPhase GlonassG1(int channel, const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::glonassG1(channel), satellitePosition,
            satelliteClockBias};
  }

  /// GLONASS G2 phase, with the same arguments as GlonassG1.
  static CarrierPhase GlonassG2(int channel, const Point3& satellitePosition,
                                double satelliteClockBias = 0.0) {
    return {C_LIGHT / frequency::glonassG2(channel), satellitePosition,
            satelliteClockBias};
  }

  /// @}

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
 * @ingroup navigation
 */
struct RangeRate {
  Vector3 velocityGradient{0, 0, 0};  ///< Input-frame gradient with Sagnac.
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

/// Range-rate difference between satellites (reference minus target).
struct InterSatRangeRate {
  Vector3 velocityGradient = Vector3::Zero();
  double satelliteRate = 0.0;

  InterSatRangeRate() = default;

  /// Difference rates evaluated at the same nominal receiver position.
  InterSatRangeRate(const RangeRate& reference, const RangeRate& target)
      : velocityGradient(reference.velocityGradient - target.velocityGradient),
        satelliteRate(reference.satelliteRate - target.satelliteRate) {}

  double operator()(const Vector3& velocity,
                    OptionalJacobian<1, 3> Hvelocity = {}) const {
    if (Hvelocity) *Hvelocity = velocityGradient.transpose();
    return satelliteRate + velocityGradient.dot(velocity);
  }

  bool equals(const InterSatRangeRate& other, double tol = 1e-9) const {
    return traits<Vector3>::Equals(velocityGradient, other.velocityGradient,
                                   tol) &&
           traits<double>::Equals(satelliteRate, other.satelliteRate, tol);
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
  /// Fix the signal wavelength, base position and satellite positions.
  DifferencedCarrierPhase(double wavelength, const Point3& basePosition,
                          const Point3& satelliteAtBase,
                          const Point3& satelliteAtRover)
      : range(basePosition, satelliteAtBase, satelliteAtRover),
        wavelength(checkedWavelength(wavelength)) {}

  /// @name Named constructors, which supply the wavelength of the signal.
  /// @{

  /// Rover-minus-base GPS L1 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase GpsL1(const Point3& basePosition,
                                       const Point3& satelliteAtBase,
                                       const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::GpsL1, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base GPS L2 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase GpsL2(const Point3& basePosition,
                                       const Point3& satelliteAtBase,
                                       const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::GpsL2, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base GPS L5 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase GpsL5(const Point3& basePosition,
                                       const Point3& satelliteAtBase,
                                       const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::GpsL5, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base Galileo E1 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase GalileoE1(const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::GalileoE1, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base Galileo E5a phase. Positions in ECEF meters.
  static DifferencedCarrierPhase GalileoE5a(const Point3& basePosition,
                                            const Point3& satelliteAtBase,
                                            const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::GalileoE5a, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base Galileo E5b phase. Positions in ECEF meters.
  static DifferencedCarrierPhase GalileoE5b(const Point3& basePosition,
                                            const Point3& satelliteAtBase,
                                            const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::GalileoE5b, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base Galileo combined E5 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase GalileoE5(const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::GalileoE5, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base Galileo E6 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase GalileoE6(const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::GalileoE6, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base BeiDou B1I phase. Positions in ECEF meters.
  static DifferencedCarrierPhase BeidouB1I(const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::BeidouB1I, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base BeiDou B1C phase. Positions in ECEF meters.
  static DifferencedCarrierPhase BeidouB1C(const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::BeidouB1C, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base BeiDou B2a phase. Positions in ECEF meters.
  static DifferencedCarrierPhase BeidouB2a(const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::BeidouB2a, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base BeiDou B2b or B2I phase. Positions in ECEF meters.
  static DifferencedCarrierPhase BeidouB2b(const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::BeidouB2b, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base BeiDou B3I phase. Positions in ECEF meters.
  static DifferencedCarrierPhase BeidouB3I(const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::BeidouB3I, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base QZSS L1 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase QzssL1(const Point3& basePosition,
                                        const Point3& satelliteAtBase,
                                        const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::QzssL1, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base QZSS L2 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase QzssL2(const Point3& basePosition,
                                        const Point3& satelliteAtBase,
                                        const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::QzssL2, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /// Rover-minus-base QZSS L5 phase. Positions in ECEF meters.
  static DifferencedCarrierPhase QzssL5(const Point3& basePosition,
                                        const Point3& satelliteAtBase,
                                        const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::QzssL5, basePosition, satelliteAtBase,
            satelliteAtRover};
  }

  /**
   * Rover-minus-base GLONASS G1 phase.
   *
   * @param channel Signed frequency channel from -7 to 6, not the slot number
   * in the satellite's ID. Some receivers report it plus 7 or 8.
   * @param basePosition Base antenna ECEF position (m).
   * @param satelliteAtBase Satellite ECEF position for the base (m).
   * @param satelliteAtRover Satellite ECEF position for the rover (m).
   * @throws std::invalid_argument if the channel is outside that range.
   */
  static DifferencedCarrierPhase GlonassG1(int channel,
                                           const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::glonassG1(channel), basePosition,
            satelliteAtBase, satelliteAtRover};
  }

  /// Rover-minus-base GLONASS G2 phase, with the same arguments as GlonassG1.
  static DifferencedCarrierPhase GlonassG2(int channel,
                                           const Point3& basePosition,
                                           const Point3& satelliteAtBase,
                                           const Point3& satelliteAtRover) {
    return {C_LIGHT / frequency::glonassG2(channel), basePosition,
            satelliteAtBase, satelliteAtRover};
  }

  /// @}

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

/// Store only the two differenced range-rate coefficients.
template <class Archive>
void serialize(Archive& ar, InterSatRangeRate& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("velocityGradient", model.velocityGradient);
  ar& make_nvp("satelliteRate", model.satelliteRate);
}
#endif

}  // namespace gtsam::gnss
