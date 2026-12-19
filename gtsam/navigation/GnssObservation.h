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
#include <gtsam/navigation/GnssModels.h>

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
      : model(model), measured(measured), sigma(checkedSigma(sigma)) {}

  /// Forward both state and derivative arguments, subtracting only the value.
  template <class... Args>
  double residual(Args&&... args) const {
    return model(std::forward<Args>(args)...) - measured;
  }

  /// Compare model parameters, measured value and standard deviation.
  bool equals(const Observation& other, double tol = 1e-9) const {
    return model.equals(other.model, tol) &&
           traits<double>::Equals(measured, other.measured, tol) &&
           traits<double>::Equals(sigma, other.sigma, tol);
  }

 private:
  static double checkedSigma(double sigma) {
    if (!std::isfinite(sigma) || sigma < 0.0 ||
        (sigma == 0.0 && !std::is_same_v<Model, DifferencedPseudorange> &&
         !std::is_same_v<Model, DifferencedCarrierPhase>))
      throw std::invalid_argument("Invalid GNSS observation sigma");
    return sigma;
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
