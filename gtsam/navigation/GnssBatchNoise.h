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
 * Independent batches apply a loss to each row. Double differences with a
 * shared reference use a joint noise model.
 */
#pragma once

#include <gtsam/dllexport.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/linear/NoiseModel.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <gtsam/base/MatrixSerialization.h>
#endif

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

/// Gaussian noise for differences with a common reference error.
class GTSAM_EXPORT SharedReferenceGaussian final : public noiseModel::Gaussian {
  struct Row {
    double sigma;
    double inverseInnovationSigma;
    double measurementWeight;
    double priorWeight;
  };

  double referenceSigma_ = 0.0;
  std::vector<Row> rows_;

  void initialize(const Vector& targetSigmas);
  Vector targetSigmas() const;
  void checkRows(Eigen::Index size) const;
  static double whitenRow(const Row& row, double value, double& mean);

  template <bool Unwhiten, class Derived>
  void transformInPlace(Eigen::MatrixBase<Derived>& values) const;

  double logDetR() const override;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Gaussian);
    ar& BOOST_SERIALIZATION_NVP(referenceSigma_);
    Vector sigmas;
    if constexpr (Archive::is_saving::value) sigmas = targetSigmas();
    ar& BOOST_SERIALIZATION_NVP(sigmas);
    if constexpr (Archive::is_loading::value) initialize(sigmas);
  }
#endif

 public:
  /// Construct an empty model for deserialization.
  SharedReferenceGaussian() : Gaussian(0) {}

  /// Construct the covariance from the reference and target standard
  /// deviations.
  SharedReferenceGaussian(double referenceSigma, const Vector& targetSigmas);

  void print(const std::string& name = "") const override;
  bool equals(const noiseModel::Base& expected,
              double tol = 1e-9) const override;
  Vector sigmas() const override;
  Matrix covariance() const override;
  Matrix R() const override;

  Vector whiten(const Vector& v) const override;
  void whitenInPlace(Vector& v) const override;
  void whitenInPlace(Eigen::Block<Vector>& v) const override;
  Matrix Whiten(const Matrix& H) const override;
  void WhitenInPlace(Matrix& H) const override;
  void WhitenInPlace(Eigen::Block<Matrix> H) const override;
  Vector unwhiten(const Vector& v) const override;
  void unwhitenInPlace(Vector& v) const override;
  void unwhitenInPlace(Eigen::Block<Vector>& v) const override;
  double squaredMahalanobisDistance(const Vector& v) const override;
};

/// Joint noise for differences sharing a reference measurement.
GTSAM_EXPORT SharedNoiseModel
sharedReferenceNoise(double refSigma, const Vector& targetSigmas,
                     const noiseModel::mEstimator::Base::shared_ptr& robust);

/// Robust noise that treats each scalar observation independently.
class GTSAM_EXPORT IndependentRobust final : public noiseModel::Robust {
  Vector rowWeights(const Vector& rhs) const;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Robust);
  }
#endif

 public:
  IndependentRobust() = default;
  IndependentRobust(const noiseModel::mEstimator::Base::shared_ptr& robust,
                    const SharedNoiseModel& noise)
      : Robust(robust, noise) {}

  bool equals(const noiseModel::Base& expected,
              double tol = 1e-9) const override;
  double loss(const Vector& residual) const override;
  Vector whiten(const Vector& residual) const override;
  void whitenInPlace(Vector& residual) const override;
  void WhitenSystem(Vector& b) const override;
  void WhitenSystem(std::vector<Matrix>& A, Vector& b) const override;
  void WhitenSystem(Matrix& A, Vector& b) const override;
  void WhitenSystem(Matrix& A1, Matrix& A2, Vector& b) const override;
  void WhitenSystem(Matrix& A1, Matrix& A2, Matrix& A3,
                    Vector& b) const override;
};

/// Noise for independent observations, including per-row robust weights.
GTSAM_EXPORT SharedNoiseModel
independentNoise(const Vector& sigmas,
                 const noiseModel::mEstimator::Base::shared_ptr& robust);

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

/// Remove a shared clock from whitened residuals or augmented Jacobians.
/// The right-hand projection must be evaluated before modifying the rows.
template <class Derived, class Clock>
void projectClock(Eigen::MatrixBase<Derived>& rows,
                  const Eigen::MatrixBase<Clock>& invSigmas) {
  if (invSigmas.size() == 0) return;
  const auto mean =
      ((invSigmas.transpose() * rows) / invSigmas.squaredNorm()).eval();
  rows.noalias() -= invSigmas * mean;
}

}  // namespace gtsam::gnss
