/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssBatchNoise.h
 * Scalar noise conversion and independent per-observation GNSS losses.
 *
 * Pseudorange and Doppler batches apply a loss to each row. A shared
 * reference in double-difference code instead requires a joint noise model.
 */
#pragma once

#include <gtsam/dllexport.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/linear/NoiseModel.h>

#include <cmath>
#include <vector>

namespace gtsam::gnss {

/**
 * Extract a 1-D standard deviation and optional M-estimator from a
 * SharedNoiseModel for single-measurement compatibility constructors.
 *
 * Accepts nullptr (sigma = 1.0, robust = nullptr), Diagonal/Isotropic/Unit
 * (1-D), Gaussian (1-D), or Robust wrapping one of the above.
 */
GTSAM_EXPORT void extractScalarNoiseModel(
    const SharedNoiseModel& model, double& sigma,
    noiseModel::mEstimator::Base::shared_ptr& robust);

/// Compare two optional M-estimator pointers for equality up to tolerance.
GTSAM_EXPORT bool robustEquals(
    const noiseModel::mEstimator::Base::shared_ptr& lhs,
    const noiseModel::mEstimator::Base::shared_ptr& rhs, double tol = 1e-9);

/// Compare two vectors of GNSS measurements element-wise up to tolerance.
template <typename Measurement>
bool measurementsEqual(const std::vector<Measurement>& lhs,
                       const std::vector<Measurement>& rhs, double tol = 1e-9) {
  if (lhs.size() != rhs.size()) return false;
  for (size_t i = 0; i < lhs.size(); ++i) {
    if (!lhs[i].equals(rhs[i], tol)) return false;
  }
  return true;
}

/// A one-row block uses its norm. Scalar estimators see the signed RHS.
inline double robustArgument(const noiseModel::mEstimator::Base& robust,
                             double rhs) {
  return robust.reweightScheme() == noiseModel::mEstimator::Base::Block
             ? std::abs(rhs)
             : rhs;
}

/// Accumulate independent satellite losses without allocating a residual
/// vector.
template <typename Measurement, typename Residual>
double batchedError(const std::vector<Measurement>& measurements,
                    const noiseModel::mEstimator::Base::shared_ptr& robust,
                    Residual residual) {
  // The loss and its reweighting scheme are shared by the whole batch.
  const auto sum = [&](auto loss) {
    double total = 0.0;
    for (const auto& measurement : measurements) {
      const double rhs = -residual(measurement) / measurement.sigma;
      total += loss(rhs);
    }
    return total;
  };
  if (!robust) return sum([](double rhs) { return 0.5 * rhs * rhs; });
  const bool block =
      robust->reweightScheme() == noiseModel::mEstimator::Base::Block;
  return sum(
      [&](double rhs) { return robust->loss(block ? std::abs(rhs) : rhs); });
}

/// Write one whitened right-hand side and return its Jacobian row scale.
inline double whitenRow(double residual, double sigma,
                        const noiseModel::mEstimator::Base::shared_ptr& robust,
                        double& b) {
  const double invSigma = 1.0 / sigma;
  const double rhs = -residual * invSigma;
  const double weight =
      robust ? robust->sqrtWeight(robustArgument(*robust, rhs)) : 1.0;
  b = weight * rhs;
  return weight * invSigma;
}

}  // namespace gtsam::gnss
