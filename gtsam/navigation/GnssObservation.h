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

}  // namespace gtsam::gnss
