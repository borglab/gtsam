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
#include <tuple>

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
  using Variables = std::tuple<double>;

  Pseudorange() = default;
  Pseudorange(const Point3& satellitePosition, double satelliteClockBias = 0.0)
      : ClockedRange(satellitePosition, satelliteClockBias) {}

  using ClockedRange::operator();
};

/// Carrier phase in meters, with an ambiguity in cycles.
struct CarrierPhase {
  using Variables = std::tuple<double, double>;
  detail::ClockedRange range;
  double wavelength = 1.0;

  CarrierPhase() = default;

  /// Fix satellite geometry, clock bias in seconds and wavelength in m/cycle.
  CarrierPhase(double wavelength, const Point3& satellitePosition,
               double satelliteClockBias = 0.0)
      : range(satellitePosition, satelliteClockBias),
        wavelength(checkedWavelength(wavelength)) {}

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
  using Variables = std::tuple<double, double, double>;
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
  using Variables = std::tuple<double, double, double, double>;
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
  using Variables = std::tuple<>;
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
  using Variables = std::tuple<>;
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
  using Variables = std::tuple<double>;
  detail::DifferencedRange range;
  double wavelength = 1.0;

  DifferencedCarrierPhase() = default;
  /// Fix the signal wavelength, base position and satellite positions.
  DifferencedCarrierPhase(double wavelength, const Point3& basePosition,
                          const Point3& satelliteAtBase,
                          const Point3& satelliteAtRover)
      : range(basePosition, satelliteAtBase, satelliteAtRover),
        wavelength(checkedWavelength(wavelength)) {}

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
