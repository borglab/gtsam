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
#include <tuple>
#include <type_traits>
#include <utility>

namespace gtsam::gnss {

/// Unweighted observation. The factor chooses the joint or per-row noise.
template <class Model, class Inputs = typename Model::Parameters>
struct Observation;

/// Append the measurement and its standard deviation to the model inputs.
template <class Model, class... Inputs>
struct Observation<Model, std::tuple<Inputs...>> {
  Model model;
  double measured = 0.0;
  double sigma = 1.0;

  Observation() = default;

  /// Pair a prediction and a value in matching units. A fixed DD reference
  /// may have zero variance. All other observations require positive sigma.
  Observation(Inputs... inputs, double measured, double sigma = 1.0)
      : model(inputs...), measured(measured), sigma(checkedSigma(sigma)) {}

  /// Combine a prepared reference and a target with their measured difference.
  template <class M = Model,
            std::enable_if_t<std::is_same_v<M, InterSat<RangeRate>>, int> = 0>
  Observation(const RangeRate& reference, const Point3& targetPosition,
              const Vector3& targetVelocity, double targetClockDrift,
              const Point3& receiverPosition, double measured,
              double sigma = 1.0)
      : model(reference, targetPosition, targetVelocity, targetClockDrift,
              receiverPosition),
        measured(measured),
        sigma(checkedSigma(sigma)) {}

  /// Forward both state and derivative arguments, subtracting only the value.
  template <class... Args>
  double residual(Args&&... args) const {
    return model(std::forward<Args>(args)...) - measured;
  }

 private:
  static double checkedSigma(double sigma) {
    if (!std::isfinite(sigma) || sigma < 0.0 ||
        (sigma == 0.0 && !std::is_same_v<Model, SingleDifference>))
      throw std::invalid_argument("Invalid GNSS observation sigma");
    return sigma;
  }
};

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
void serialize(Archive& ar, InterSat<RangeRate>& model, unsigned int) {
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
