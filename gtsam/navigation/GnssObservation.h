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
#include <gtsam/dllexport.h>
#include <gtsam/navigation/GnssModels.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/nvp.hpp>
#endif

#include <string>
#include <utility>

namespace gtsam::gnss {

/// Unweighted observation. The factor chooses the joint or per-row noise.
template <class Model>
struct Observation {
  Model model;
  double measured = 0.0;
  double sigma = 1.0;

  /// Forward both state and derivative arguments, subtracting only the value.
  template <class... Args>
  double residual(Args&&... args) const {
    return model(std::forward<Args>(args)...) - measured;
  }
};

/// Public pseudorange observations also accept the flat receiver input format.
template <>
struct GTSAM_EXPORT Observation<Pseudorange> {
  Pseudorange model;
  double measured = 0.0;  ///< Pseudorange in meters.
  double sigma = 1.0;     ///< Standard deviation in meters.

  Observation() = default;

  /// Pair a satellite model with a pseudorange and its standard deviation.
  Observation(const Pseudorange& model, double measured, double sigma = 1.0);

  /// Construct from receiver data with satellite clock bias in seconds.
  Observation(double measured, const Point3& satellitePosition,
              double satelliteClockBias = 0.0, double sigma = 1.0)
      : Observation({satellitePosition, satelliteClockBias}, measured, sigma) {}

  /// Return the unweighted range residual with optional derivatives.
  template <class... Args>
  double residual(Args&&... args) const {
    return model(std::forward<Args>(args)...) - measured;
  }

  /// Print the observation in meters and satellite clock bias in seconds.
  void print(const std::string& s = "") const;

  /// Compare the model, measured value and uncertainty.
  bool equals(const Observation& other, double tol = 1e-9) const;
};

#if GTSAM_ENABLE_BOOST_SERIALIZATION
/// Serialize the fixed data of a pseudorange prediction.
template <class Archive>
void serialize(Archive& ar, Pseudorange& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("satellitePosition", model.satellitePosition);
  ar& make_nvp("satelliteClockBias", model.satelliteClockBias);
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
