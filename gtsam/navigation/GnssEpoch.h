/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssEpoch.h
 * Internal GNSS epoch storage, sigma validation, and batch noise helpers.
 *
 * Independent batches apply a loss to each row. Double differences with a
 * shared reference use a joint noise model.
 */
#pragma once

#include <gtsam/config.h>
#include <gtsam/dllexport.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/GnssModels.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <gtsam/base/MatrixSerialization.h>

#include <boost/serialization/nvp.hpp>
#include <boost/serialization/vector.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gtsam::gnss {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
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
#endif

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
  friend GTSAM_EXPORT bool whitenAugmented(const noiseModel::Base& noise,
                                           Eigen::Block<Matrix> augmented);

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

/**
 * Robust noise that weights each satellite of a clock-eliminated epoch.
 *
 * Clock-eliminated rows mix satellites, so weighting the rows cannot isolate
 * one of them. The rows still determine every observation's residual r_i up to
 * the common clock b. This model minimizes the summed loss of (r_i - b) /
 * sigma_i over b, and eliminates the clock again with the weights found there.
 * The result matches an explicit clock that is local to the factor and has no
 * prior. An observation with zero weight adds no information.
 *
 * Projected rows may still contain the clock. Removing it beforehand adds
 * rounding errors, which leave a trace of every rejected observation.
 *
 * noise() is the Gaussian model of the same rows. Dimensions and unwhitened
 * errors therefore do not depend on the loss, and GNC can remove it.
 */
class GTSAM_EXPORT SharedClockRobust final : public noiseModel::Robust {
  struct Fit {
    Vector rows;     // Negated whitened residuals at the fitted clock.
    Vector weights;  // One M-estimator weight per observation.
  };
  class Elimination;

  Vector sigmas_;  // One per observation. A reference comes first.

  Fit fit(const Vector& rhs) const;
  Elimination elimination(const Vector& rhs) const;
  friend GTSAM_EXPORT bool whitenAugmented(const noiseModel::Base& noise,
                                           Eigen::Block<Matrix> augmented);

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Robust);
    ar& BOOST_SERIALIZATION_NVP(sigmas_);
  }
#endif

 public:
  SharedClockRobust() = default;

  /// Construct from the observation sigmas, which must be positive, and the
  /// Gaussian model of their clock-eliminated rows. That model has one row less
  /// for differences from the first observation than for projected residuals.
  SharedClockRobust(const noiseModel::mEstimator::Base::shared_ptr& robust,
                    const SharedNoiseModel& eliminated, const Vector& sigmas);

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

/// Whiten an augmented Jacobian [A | b] in place when supported.
GTSAM_EXPORT bool whitenAugmented(const noiseModel::Base& noise,
                                  Eigen::Block<Matrix> augmented);

/// A one-row block uses its norm. Scalar estimators see the signed RHS.
inline double robustArgument(const noiseModel::mEstimator::Base& robust,
                             double rhs) {
  return robust.reweightScheme() == noiseModel::mEstimator::Base::Block
             ? std::abs(rhs)
             : rhs;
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

/// Internal struct-of-arrays storage for one epoch of GNSS observations.
template <class Model>
class Epoch {
  using Robust = noiseModel::mEstimator::Base::shared_ptr;

  std::vector<Model> models_;
  std::vector<double> measured_;
  std::vector<double> sigmas_;
  Robust robust_;

 public:
  Epoch() = default;
  explicit Epoch(const Robust& robust) : robust_(robust) {}

  /// Validate a scalar observation standard deviation.
  static double checkedSigma(double sigma, bool allowZero = false) {
    if (!std::isfinite(sigma) || sigma < 0.0 || (sigma == 0.0 && !allowZero)) {
      throw std::invalid_argument(
          "GNSS batch sigma must be finite and positive");
    }
    return sigma;
  }

  size_t size() const { return models_.size(); }
  bool empty() const { return models_.empty(); }

  const std::vector<Model>& models() const { return models_; }
  const std::vector<double>& measured() const { return measured_; }
  const std::vector<double>& sigmas() const { return sigmas_; }

  const Model& model(size_t i) const { return models_.at(i); }
  double measured(size_t i) const { return measured_.at(i); }
  double sigma(size_t i) const { return sigmas_.at(i); }
  const Robust& robust() const { return robust_; }

  /// Reserve capacity for one additional row before mutating key slots.
  void reserveNext() {
    if (models_.size() == models_.capacity()) {
      const size_t next = std::max(size_t{1}, 2 * models_.size());
      models_.reserve(next);
      measured_.reserve(next);
      sigmas_.reserve(next);
    }
  }

  /// Append one validated observation row.
  void push(Model model, double measured, double sigma,
            bool allowZero = false) {
    checkedSigma(sigma, allowZero);
    reserveNext();
    models_.push_back(std::move(model));
    measured_.push_back(measured);
    sigmas_.push_back(sigma);
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  void setSigma(size_t i, double sigma) { sigmas_.at(i) = sigma; }
  void setRobust(Robust robust) { robust_ = std::move(robust); }
#endif

  /// Build the independent noise model for the stored observation sigmas.
  SharedNoiseModel independentNoiseModel() const {
    const Eigen::Map<const Vector> map(sigmas_.data(),
                                       static_cast<Eigen::Index>(sigmas_.size()));
    return independentNoise(map, robust_);
  }

  /// Build the independent noise model after appending one more sigma.
  SharedNoiseModel independentNoiseWith(double nextSigma) const {
    checkedSigma(nextSigma);
    Vector allSigmas(sigmas_.size() + 1);
    for (size_t i = 0; i < sigmas_.size(); ++i) allSigmas(i) = sigmas_[i];
    allSigmas(sigmas_.size()) = nextSigma;
    return independentNoise(allSigmas, robust_);
  }

  /// Build the clock-eliminated noise model after appending one more sigma.
  /// Scalar estimators weight each satellite. With a fixed reference, every
  /// difference already holds a single satellite, so its rows are weighted.
  SharedNoiseModel clockEliminatedNoiseWith(double nextSigma,
                                            bool ddMode) const {
    const double firstSigma = sigmas_.empty() ? nextSigma : sigmas_.front();
    if (robust_ && firstSigma > 0.0 &&
        robust_->reweightScheme() == noiseModel::mEstimator::Base::Scalar) {
      Vector all(sigmas_.size() + 1);
      std::copy(sigmas_.begin(), sigmas_.end(), all.data());
      all(all.size() - 1) = nextSigma;
      const SharedNoiseModel eliminated =
          ddMode ? sharedReferenceNoise(firstSigma, all.tail(all.size() - 1),
                                        nullptr)
                 : SharedNoiseModel(noiseModel::Unit::Create(all.size()));
      return std::make_shared<SharedClockRobust>(robust_, eliminated, all);
    }
    if (!ddMode) {
      auto unit = noiseModel::Unit::Create(sigmas_.size() + 1);
      return robust_ ? noiseModel::Robust::Create(robust_, unit)
                     : SharedNoiseModel(unit);
    }
    if (sigmas_.empty()) {
      return sharedReferenceNoise(nextSigma, Vector(0), robust_);
    }
    Vector targets(sigmas_.size());
    for (size_t i = 1; i < sigmas_.size(); ++i) {
      targets(i - 1) = sigmas_[i];
    }
    targets(targets.size() - 1) = nextSigma;
    return sharedReferenceNoise(sigmas_.front(), targets, robust_);
  }

  /// Print the stored observation count, measurements, sigmas and loss.
  void print() const {
    std::cout << "  observations: " << models_.size() << '\n';
    for (size_t i = 0; i < models_.size(); ++i) {
      std::cout << "  measured " << measured_[i] << ", sigma " << sigmas_[i]
                << '\n';
    }
    if (robust_) robust_->print("  robust: ");
  }

  /// Compare models, measurements, sigmas and optional M-estimator.
  bool equals(const Epoch& other, double tol = 1e-9) const {
    if (models_.size() != other.models_.size() ||
        !robustEquals(robust_, other.robust_, tol)) {
      return false;
    }
    for (size_t i = 0; i < models_.size(); ++i) {
      if (!models_[i].equals(other.models_[i], tol) ||
          !traits<double>::Equals(measured_[i], other.measured_[i], tol) ||
          !traits<double>::Equals(sigmas_[i], other.sigmas_[i], tol)) {
        return false;
      }
    }
    return true;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Serialize the epoch rows and optional M-estimator.
  template <class Archive>
  void serialize(Archive& ar, bool allowZeroFirst = false) {
    ar& BOOST_SERIALIZATION_NVP(models_);
    ar& BOOST_SERIALIZATION_NVP(measured_);
    ar& BOOST_SERIALIZATION_NVP(sigmas_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
    if constexpr (Archive::is_loading::value) {
      if (models_.size() != measured_.size() ||
          models_.size() != sigmas_.size()) {
        throw std::invalid_argument("Invalid GNSS epoch array lengths");
      }
      for (size_t i = 0; i < sigmas_.size(); ++i) {
        checkedSigma(sigmas_[i], allowZeroFirst && i == 0);
      }
    }
  }
#endif
};

}  // namespace gtsam::gnss
