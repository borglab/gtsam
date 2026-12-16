/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssObservation.h
 * One scalar GNSS prediction paired with an observation in matching units.
 */
#pragma once

#include <gtsam/config.h>
#include <gtsam/navigation/GnssModifiers.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/nvp.hpp>
#endif

#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace gtsam::gnss {

/// Unweighted observation. The factor chooses the joint or per-row noise.
template <class Model>
struct Observation {
  Model model;
  double measured = 0.0;
  double sigma = 1.0;

  Observation() = default;

  /// Pair a prediction and a value in matching units. A fixed DD reference
  /// may have zero variance. All other observations require positive sigma.
  Observation(const Model& model, double measured, double sigma = 1.0)
      : model(model), measured(measured), sigma(sigma) {
    if (!std::isfinite(sigma) || sigma < 0.0 ||
        (sigma == 0.0 && !std::is_same_v<Model, SingleDifference>))
      throw std::invalid_argument("Invalid GNSS observation sigma");
  }

  /// Forward both state and derivative arguments, subtracting only the value.
  template <class... Args>
  double residual(Args&&... args) const {
    return model(std::forward<Args>(args)...) - measured;
  }
};

/// Convert Doppler in Hz to a range-rate observation in m/s.
inline Observation<RangeRate> doppler(double measuredDoppler, double wavelength,
                                      const Point3& satellitePosition,
                                      const Vector3& satelliteVelocity,
                                      const Point3& receiverPosition,
                                      double satelliteClockDrift = 0.0,
                                      double sigma = 1.0) {
  return {{satellitePosition, satelliteVelocity, satelliteClockDrift,
           receiverPosition},
          -checkedWavelength(wavelength) * measuredDoppler,
          sigma};
}

/// Subtract two satellite observations with a known standard deviation for
/// their difference, as supplied to the scalar Doppler factors.
inline Observation<BetweenSatellites<RangeRate>> betweenSatellites(
    const Observation<RangeRate>& target,
    const Observation<RangeRate>& reference, double sigma) {
  return {{target.model, reference.model},
          target.measured - reference.measured,
          sigma};
}

/// Propagate independent satellite uncertainties into the difference.
inline Observation<BetweenSatellites<RangeRate>> betweenSatellites(
    const Observation<RangeRate>& target,
    const Observation<RangeRate>& reference) {
  return betweenSatellites(target, reference,
                           std::hypot(target.sigma, reference.sigma));
}

#if GTSAM_ENABLE_BOOST_SERIALIZATION
/// Serialize the fixed data of a pseudorange prediction.
template <class Archive>
void serialize(Archive& ar, Pseudorange& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("satellitePosition", model.satellitePosition);
  ar& make_nvp("satelliteClockBias", model.satelliteClockBias);
}

/// Store the affine rate coefficients and the ECEF line of sight.
template <class Archive>
void serialize(Archive& ar, RangeRate& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("velocityGradient", model.velocityGradient);
  ar& make_nvp("satelliteRate", model.satelliteRate);
  ar& make_nvp("lineOfSight", model.lineOfSight);
}

/// Store the rate model and epoch interval.
template <class Archive>
void serialize(Archive& ar, ClockDifference<RangeRate>& model, unsigned int) {
  ar& boost::serialization::make_nvp("rangeRate", model.rangeRate);
  ar& boost::serialization::make_nvp("dt", model.dt);
}

/// Store the difference of the two satellite models.
template <class Archive>
void serialize(Archive& ar, BetweenSatellites<RangeRate>& model, unsigned int) {
  ar& boost::serialization::make_nvp("difference", model.difference);
}

/// Serialize the unweighted observation and its prediction model.
template <class Archive, class Model>
void serialize(Archive& ar, Observation<Model>& row, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("model", row.model);
  ar& make_nvp("measured", row.measured);
  ar& make_nvp("sigma", row.sigma);
}
#endif

}  // namespace gtsam::gnss
