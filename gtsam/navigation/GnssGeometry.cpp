/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// GNSS code, carrier-phase and range-rate predictions.

#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssGeometry.h>

#include <cmath>
#include <stdexcept>

namespace gtsam::gnss {
namespace {

double checkedWavelength(double wavelength) {
  if (!(wavelength > 0.0) || !std::isfinite(wavelength)) {
    throw std::invalid_argument("GNSS wavelength must be finite and positive");
  }
  return wavelength;
}

}  // namespace

Pseudorange::Pseudorange(const Point3& satellitePosition,
                         double satelliteClockBias)
    : satellitePosition_(satellitePosition),
      satelliteClockBias_(satelliteClockBias) {}

double Pseudorange::operator()(const Point3& position, double clockBias,
                               OptionalJacobian<1, 3> Hposition,
                               OptionalJacobian<1, 1> Hclock) const {
  return SatelliteRange{satellitePosition_, satelliteClockBias_}(
      position, clockBias, Hposition, Hclock);
}

CarrierPhase::CarrierPhase(const Point3& satellitePosition,
                           double satelliteClockBias, double wavelength)
    : pseudorange_(satellitePosition, satelliteClockBias),
      wavelength_(checkedWavelength(wavelength)) {}

double CarrierPhase::operator()(const Point3& position, double clockBias,
                                double ambiguity,
                                OptionalJacobian<1, 3> Hposition,
                                OptionalJacobian<1, 1> Hclock,
                                OptionalJacobian<1, 1> Hambiguity) const {
  if (Hambiguity) (*Hambiguity)(0, 0) = wavelength_;
  return pseudorange_(position, clockBias, Hposition, Hclock) +
         wavelength_ * ambiguity;
}

Doppler::Doppler(const Point3& satellitePosition,
                 const Vector3& satelliteVelocity, double satelliteClockDrift,
                 const Point3& receiverPosition, double dt)
    : dt_(dt) {
  if (!(dt > 0.0) || !std::isfinite(dt)) {
    throw std::invalid_argument("Doppler interval must be finite and positive");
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

double Doppler::operator()(const Vector3& velocity, double previousClockBias,
                           double currentClockBias,
                           OptionalJacobian<1, 3> Hvelocity,
                           OptionalJacobian<1, 1> Hprevious,
                           OptionalJacobian<1, 1> Hcurrent) const {
  if (Hvelocity) *Hvelocity = velocityGradient_;
  if (Hprevious) (*Hprevious)(0, 0) = -C_LIGHT / dt_;
  if (Hcurrent) (*Hcurrent)(0, 0) = C_LIGHT / dt_;
  const double drift = (currentClockBias - previousClockBias) / dt_;
  return satelliteRate_ + velocityGradient_.dot(velocity) + C_LIGHT * drift;
}

DifferentialPseudorange::DifferentialPseudorange(const Point3& satelliteAtRover,
                                                 const Point3& satelliteAtBase,
                                                 const Point3& basePosition)
    : satelliteAtRover_(satelliteAtRover),
      baseRange_(SatelliteRange{satelliteAtBase}.geometricRange(basePosition)) {
}

double DifferentialPseudorange::operator()(
    const Point3& position, double differentialClockBias,
    OptionalJacobian<1, 3> Hposition, OptionalJacobian<1, 1> Hclock) const {
  if (Hclock) (*Hclock)(0, 0) = C_LIGHT;
  const double roverRange =
      SatelliteRange{satelliteAtRover_}.geometricRange(position, Hposition);
  return (roverRange - baseRange_) + C_LIGHT * differentialClockBias;
}

DifferentialCarrierPhase::DifferentialCarrierPhase(
    const Point3& satelliteAtRover, const Point3& satelliteAtBase,
    const Point3& basePosition, double wavelength)
    : pseudorange_(satelliteAtRover, satelliteAtBase, basePosition),
      wavelength_(checkedWavelength(wavelength)) {}

double DifferentialCarrierPhase::operator()(
    const Point3& position, double differentialClockBias, double ambiguity,
    OptionalJacobian<1, 3> Hposition, OptionalJacobian<1, 1> Hclock,
    OptionalJacobian<1, 1> Hambiguity) const {
  if (Hambiguity) (*Hambiguity)(0, 0) = wavelength_;
  return pseudorange_(position, differentialClockBias, Hposition, Hclock) +
         wavelength_ * ambiguity;
}

}  // namespace gtsam::gnss
