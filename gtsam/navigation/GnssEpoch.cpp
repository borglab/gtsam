/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 *  @file   GnssEpoch.cpp
 *  @brief  Implementation of GNSS batch noise models and whitening helpers.
 */

#include "GnssEpoch.h"

#include <gtsam/base/Testable.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace gtsam {
namespace gnss {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//*****************************************************************************
void extractScalarNoiseModel(const SharedNoiseModel& model, double& sigma,
                             noiseModel::mEstimator::Base::shared_ptr& robust) {
  robust.reset();
  if (!model) {
    sigma = 1.0;
    return;
  }
  SharedNoiseModel inner = model;
  if (const auto robustModel =
          std::dynamic_pointer_cast<const noiseModel::Robust>(model)) {
    robust = robustModel->robust();
    inner = robustModel->noise();
  }
  if (const auto diag =
          std::dynamic_pointer_cast<const noiseModel::Diagonal>(inner)) {
    if (diag->dim() != 1) {
      throw std::invalid_argument(
          "GNSS scalar constructor requires a 1-D noise model");
    }
    sigma = diag->sigma(0);
    return;
  }
  if (const auto gauss =
          std::dynamic_pointer_cast<const noiseModel::Gaussian>(inner)) {
    if (gauss->dim() != 1) {
      throw std::invalid_argument(
          "GNSS scalar constructor requires a 1-D noise model");
    }
    const double r = std::abs(gauss->R()(0, 0));
    if (!(r > 0.0)) {
      throw std::invalid_argument(
          "GNSS scalar constructor requires a positive noise model precision");
    }
    sigma = 1.0 / r;
    return;
  }
  throw std::invalid_argument(
      "GNSS scalar constructor requires a 1-D Gaussian/Diagonal/Robust model");
}
#endif

//*****************************************************************************
bool robustEquals(const noiseModel::mEstimator::Base::shared_ptr& lhs,
                  const noiseModel::mEstimator::Base::shared_ptr& rhs,
                  double tol) {
  if (!lhs && !rhs) return true;
  if (!lhs || !rhs) return false;
  return lhs->reweightScheme() == rhs->reweightScheme() &&
         lhs->equals(*rhs, tol);
}

//*****************************************************************************
SharedReferenceGaussian::SharedReferenceGaussian(double referenceSigma,
                                                 const Vector& targetSigmas)
    : Gaussian(targetSigmas.size()), referenceSigma_(referenceSigma) {
  initialize(targetSigmas);
}

void SharedReferenceGaussian::initialize(const Vector& targetSigmas) {
  if (!std::isfinite(referenceSigma_) || referenceSigma_ < 0 ||
      !targetSigmas.allFinite() || (targetSigmas.array() <= 0).any()) {
    throw std::invalid_argument("Invalid shared reference or target sigma");
  }
  checkRows(targetSigmas.size());
  rows_.resize(dim());
  // Condition on the targets in reverse order. At each row, the current
  // reference estimate uses only subsequent rows. The standardized
  // innovation therefore has exactly the original upper-triangular whitening.
  double sharedSigma = referenceSigma_;
  for (Eigen::Index i = targetSigmas.size(); i-- > 0;) {
    const double sigma = targetSigmas(i);
    const double innovationSigma = std::hypot(sharedSigma, sigma);
    const double referenceFraction = sharedSigma / innovationSigma;
    const double targetFraction = sigma / innovationSigma;
    rows_[i] = {sigma, 1.0 / innovationSigma,
                referenceFraction * referenceFraction,
                targetFraction * targetFraction};
    sharedSigma *= targetFraction;
  }
}

Vector SharedReferenceGaussian::targetSigmas() const {
  Vector sigmas(dim());
  for (Eigen::Index i = 0; i < sigmas.size(); ++i) sigmas(i) = rows_[i].sigma;
  return sigmas;
}

void SharedReferenceGaussian::checkRows(Eigen::Index size) const {
  if (size != static_cast<Eigen::Index>(dim())) {
    throw std::invalid_argument("Shared-reference noise dimension mismatch");
  }
}

double SharedReferenceGaussian::whitenRow(const Row& row, double value,
                                          double& mean) {
  const double innovation = value - mean;
  mean = row.priorWeight * mean + row.measurementWeight * value;
  return innovation * row.inverseInnovationSigma;
}

template <bool Unwhiten, class Derived>
void SharedReferenceGaussian::transformInPlace(
    Eigen::MatrixBase<Derived>& values) const {
  checkRows(values.rows());
  for (Eigen::Index j = 0; j < values.cols(); ++j) {
    auto column = values.col(j);
    double mean = 0;
    for (Eigen::Index i = values.rows(); i-- > 0;) {
      const auto& row = rows_[i];
      if constexpr (Unwhiten) {
        const double value = mean + column(i) / row.inverseInnovationSigma;
        mean = row.priorWeight * mean + row.measurementWeight * value;
        column(i) = value;
      } else {
        column(i) = whitenRow(row, column(i), mean);
      }
    }
  }
}

Matrix SharedReferenceGaussian::R() const {
  Matrix matrix = Matrix::Identity(dim(), dim());
  WhitenInPlace(matrix);
  return matrix;
}

Matrix SharedReferenceGaussian::covariance() const {
  Matrix covariance =
      Matrix::Constant(dim(), dim(), referenceSigma_ * referenceSigma_);
  covariance.diagonal().array() += targetSigmas().array().square();
  return covariance;
}

Vector SharedReferenceGaussian::sigmas() const {
  Vector sigmas(dim());
  for (Eigen::Index i = 0; i < sigmas.size(); ++i)
    sigmas(i) = std::hypot(referenceSigma_, rows_[i].sigma);
  return sigmas;
}

void SharedReferenceGaussian::print(const std::string& name) const {
  std::cout << name << "Shared reference sigma: " << referenceSigma_ << '\n';
  gtsam::print(targetSigmas(), "Target sigmas: ");
}

bool SharedReferenceGaussian::equals(const noiseModel::Base& expected,
                                     double tol) const {
  const auto* other = dynamic_cast<const SharedReferenceGaussian*>(&expected);
  return other &&
         traits<double>::Equals(referenceSigma_, other->referenceSigma_, tol) &&
         std::equal(rows_.begin(), rows_.end(), other->rows_.begin(),
                    other->rows_.end(), [tol](const Row& a, const Row& b) {
                      return traits<double>::Equals(a.sigma, b.sigma, tol);
                    });
}

Vector SharedReferenceGaussian::whiten(const Vector& v) const {
  Vector result = v;
  whitenInPlace(result);
  return result;
}

void SharedReferenceGaussian::whitenInPlace(Vector& v) const {
  transformInPlace<false>(v);
}

void SharedReferenceGaussian::whitenInPlace(Eigen::Block<Vector>& v) const {
  transformInPlace<false>(v);
}

Matrix SharedReferenceGaussian::Whiten(const Matrix& H) const {
  Matrix result = H;
  WhitenInPlace(result);
  return result;
}

void SharedReferenceGaussian::WhitenInPlace(Matrix& H) const {
  transformInPlace<false>(H);
}

void SharedReferenceGaussian::WhitenInPlace(Eigen::Block<Matrix> H) const {
  transformInPlace<false>(H);
}

Vector SharedReferenceGaussian::unwhiten(const Vector& v) const {
  Vector result = v;
  unwhitenInPlace(result);
  return result;
}

void SharedReferenceGaussian::unwhitenInPlace(Vector& v) const {
  transformInPlace<true>(v);
}

void SharedReferenceGaussian::unwhitenInPlace(Eigen::Block<Vector>& v) const {
  transformInPlace<true>(v);
}

double SharedReferenceGaussian::squaredMahalanobisDistance(
    const Vector& v) const {
  checkRows(v.size());
  double mean = 0.0, squared = 0.0;
  for (Eigen::Index i = v.size(); i-- > 0;) {
    const double innovation = whitenRow(rows_[i], v(i), mean);
    squared += innovation * innovation;
  }
  return squared;
}

double SharedReferenceGaussian::logDetR() const {
  double sum = 0.0;
  for (const Row& row : rows_) sum += std::log(row.inverseInnovationSigma);
  return sum;
}

SharedNoiseModel sharedReferenceNoise(
    double refSigma, const Vector& sigmas,
    const noiseModel::mEstimator::Base::shared_ptr& robust) {
  if (!std::isfinite(refSigma) || refSigma < 0.0 ||
      !sigmas.allFinite() || (sigmas.array() <= 0.0).any()) {
    throw std::invalid_argument("Invalid shared reference or target sigma");
  }
  SharedNoiseModel noise;
  if (refSigma == 0.0 || sigmas.size() == 0) {
    noise = noiseModel::Diagonal::Sigmas(sigmas, false);
  } else {
    noise = std::make_shared<SharedReferenceGaussian>(refSigma, sigmas);
  }
  return robust ? noiseModel::Robust::Create(robust, noise) : noise;
}

Vector IndependentRobust::rowWeights(const Vector& rhs) const {
  return rhs.unaryExpr([&](double value) {
    return robust_->sqrtWeight(robustArgument(*robust_, value));
  });
}

bool IndependentRobust::equals(const noiseModel::Base& expected,
                               double tol) const {
  const auto* other = dynamic_cast<const IndependentRobust*>(&expected);
  return other && noise_->equals(*other->noise_, tol) &&
         robustEquals(robust_, other->robust_, tol);
}

double IndependentRobust::loss(const Vector& residual) const {
  const Vector rhs = -noise_->whiten(residual);
  double cost = 0.0;
  for (double value : rhs)
    cost += robust_->loss(robustArgument(*robust_, value));
  return cost;
}

Vector IndependentRobust::whiten(const Vector& residual) const {
  Vector rhs = -residual;
  WhitenSystem(rhs);
  return -rhs;
}

void IndependentRobust::whitenInPlace(Vector& residual) const {
  residual = whiten(residual);
}

void IndependentRobust::WhitenSystem(Vector& b) const {
  noise_->whitenInPlace(b);
  b.array() *= rowWeights(b).array();
}

void IndependentRobust::WhitenSystem(std::vector<Matrix>& A, Vector& b) const {
  noise_->WhitenSystem(A, b);
  const Vector weights = rowWeights(b);
  for (auto& block : A) block.array().colwise() *= weights.array();
  b.array() *= weights.array();
}

void IndependentRobust::WhitenSystem(Matrix& A, Vector& b) const {
  noise_->WhitenSystem(A, b);
  const Vector weights = rowWeights(b);
  A.array().colwise() *= weights.array();
  b.array() *= weights.array();
}

void IndependentRobust::WhitenSystem(Matrix& A1, Matrix& A2, Vector& b) const {
  noise_->WhitenSystem(A1, A2, b);
  const Vector weights = rowWeights(b);
  A1.array().colwise() *= weights.array();
  A2.array().colwise() *= weights.array();
  b.array() *= weights.array();
}

void IndependentRobust::WhitenSystem(Matrix& A1, Matrix& A2, Matrix& A3,
                                     Vector& b) const {
  noise_->WhitenSystem(A1, A2, A3, b);
  const Vector weights = rowWeights(b);
  A1.array().colwise() *= weights.array();
  A2.array().colwise() *= weights.array();
  A3.array().colwise() *= weights.array();
  b.array() *= weights.array();
}

//*****************************************************************************
// Whitens clock-eliminated rows with one robust weight per observation. An
// observation with zero weight adds exactly no information.
class SharedClockRobust::Elimination {
  bool differenced_;
  Vector scales_;  // One factor per row.
  Vector clock_;   // Whitened clock column, for projected rows.
  Vector gains_;   // Share of each target in the reference, for differences.

  template <class Rows>
  void eliminate(Rows& rows) const {
    if (!differenced_) {
      rows.array().colwise() *= scales_.array();
      if (clock_.squaredNorm() > 0.0) projectClock(rows, clock_);
      return;
    }
    // As in SharedReferenceGaussian, compare each target with the weighted mean
    // of the reference and all later targets.
    for (Eigen::Index j = 0; j < rows.cols(); ++j) {
      double mean = 0.0;
      for (Eigen::Index i = rows.rows(); i-- > 0;) {
        const double innovation = rows(i, j) - mean;
        mean += gains_(i) * innovation;
        rows(i, j) = scales_(i) * innovation;
      }
    }
  }

 public:
  Elimination(const Vector& sigmas, const Vector& weights, bool differenced)
      : differenced_(differenced) {
    if (!differenced) {
      scales_ = weights.cwiseSqrt();
      // A single satellite only determines the clock.
      if ((weights.array() > 0.0).count() < 2) scales_.setZero();
      clock_ = scales_.cwiseQuotient(sigmas);
      return;
    }
    // If the reference is rejected, the last remaining target takes its place:
    // its gain is one, and its own row vanishes.
    const Vector information = weights.cwiseQuotient(sigmas.cwiseAbs2());
    scales_.resize(sigmas.size() - 1);
    gains_.resize(sigmas.size() - 1);
    double reference = information(0);
    for (Eigen::Index i = scales_.size(); i-- > 0;) {
      const double total = reference + information(i + 1);
      gains_(i) = total > 0.0 ? information(i + 1) / total : 0.0;
      scales_(i) = std::sqrt(reference * gains_(i));
      reference = total;
    }
  }

  void operator()(Vector& rows) const { eliminate(rows); }
  void operator()(Matrix& rows) const { eliminate(rows); }
  void operator()(Eigen::Block<Matrix> rows) const { eliminate(rows); }
};

SharedClockRobust::SharedClockRobust(
    const noiseModel::mEstimator::Base::shared_ptr& robust,
    const SharedNoiseModel& eliminated, const Vector& sigmas)
    : Robust(robust, eliminated), sigmas_(sigmas) {
  const size_t n = sigmas.size();
  if (!sigmas.allFinite() || (sigmas.array() <= 0.0).any() ||
      (dim() != n && dim() + 1 != n)) {
    throw std::invalid_argument("Invalid shared-clock sigmas");
  }
}

SharedClockRobust::Fit SharedClockRobust::fit(const Vector& rhs) const {
  const Vector v = sigmas_.cwiseInverse();
  // Recover every observation up to the common clock. Projected rows are
  // already whitened. Differences are zero for the reference itself.
  Vector observed = Vector::Zero(v.size());
  if (rhs.size() == v.size()) {
    observed = rhs;
  } else {
    observed.tail(rhs.size()) = -rhs.cwiseProduct(v.tail(rhs.size()));
  }

  // A redescending loss can have a minimum near every outlier. Start at the
  // satellite whose clock gives the lowest loss, and at the first one in a tie.
  double start = 0.0, lowest = std::numeric_limits<double>::infinity();
  for (Eigen::Index i = 0; i < v.size(); ++i) {
    const double clock = observed(i) / v(i);
    double cost = 0.0;
    for (Eigen::Index j = 0; j < v.size() && cost < lowest; ++j) {
      const double value = observed(j) - v(j) * clock;
      cost += robust_->loss(robustArgument(*robust_, value));
    }
    if (cost < (1.0 - 1e-6) * lowest) {
      lowest = cost;
      start = clock;
    }
  }
  Vector rows = observed - v * start;

  // The start has a zero residual, where a weight written as phi(x) / x is
  // undefined.
  const auto weights = [&](const Vector& residuals) -> Vector {
    return residuals.unaryExpr([&](double value) {
      const double x = std::abs(value) < 1e-12 ? 1e-12 : value;
      return robust_->weight(robustArgument(*robust_, x));
    });
  };

  // Reweighted means usually converge within 10 to 20 steps.
  const double tolerance = 1e-10 / v.maxCoeff();
  double step = tolerance;
  for (int i = 0; i < 30 && std::abs(step) >= tolerance; ++i) {
    const Vector weighted = weights(rows).cwiseProduct(v);
    const double information = weighted.dot(v);
    step = information > 0.0 ? weighted.dot(rows) / information : 0.0;
    rows -= v * step;
  }

  // They stall when satellites pull almost equally hard in opposite directions,
  // and can cycle when the weight grows with the residual. Then follow the pull
  // until it turns around, at the latest beyond the last satellite, and bisect.
  // Only a converged clock gives the linearization the slope of the loss.
  if (std::abs(step) >= tolerance) {
    const auto pull = [&](double change) {
      const Vector moved = rows - v * change;
      return weights(moved).cwiseProduct(moved).dot(v);
    };
    const double direction = pull(0.0) > 0.0 ? 1.0 : -1.0;
    const auto pullsOn = [&](double distance) {
      return direction * pull(direction * distance) > 0.0;
    };
    double low = 0.0, high = std::abs(step);
    for (int i = 0; i < 100 && pullsOn(high); ++i) {
      low = high;
      high *= 2.0;
    }
    for (int i = 0; i < 100 && high - low > tolerance; ++i) {
      const double middle = 0.5 * (low + high);
      (pullsOn(middle) ? low : high) = middle;
    }
    rows -= v * (direction * high);
  }
  return {rows, weights(rows)};
}

SharedClockRobust::Elimination SharedClockRobust::elimination(
    const Vector& rhs) const {
  return Elimination(sigmas_, fit(rhs).weights, rhs.size() < sigmas_.size());
}

bool SharedClockRobust::equals(const noiseModel::Base& expected,
                               double tol) const {
  const auto* other = dynamic_cast<const SharedClockRobust*>(&expected);
  return other && noise_->equals(*other->noise_, tol) &&
         robustEquals(robust_, other->robust_, tol) &&
         equal_with_abs_tol(sigmas_, other->sigmas_, tol);
}

double SharedClockRobust::loss(const Vector& residual) const {
  double cost = 0.0;
  for (double value : fit(-residual).rows) {
    cost += robust_->loss(robustArgument(*robust_, value));
  }
  return cost;
}

Vector SharedClockRobust::whiten(const Vector& residual) const {
  Vector rhs = -residual;
  WhitenSystem(rhs);
  return -rhs;
}

void SharedClockRobust::whitenInPlace(Vector& residual) const {
  residual = whiten(residual);
}

void SharedClockRobust::WhitenSystem(Vector& b) const { elimination(b)(b); }

void SharedClockRobust::WhitenSystem(std::vector<Matrix>& A, Vector& b) const {
  const Elimination eliminate = elimination(b);
  for (auto& block : A) eliminate(block);
  eliminate(b);
}

void SharedClockRobust::WhitenSystem(Matrix& A, Vector& b) const {
  const Elimination eliminate = elimination(b);
  eliminate(A);
  eliminate(b);
}

void SharedClockRobust::WhitenSystem(Matrix& A1, Matrix& A2, Vector& b) const {
  const Elimination eliminate = elimination(b);
  eliminate(A1);
  eliminate(A2);
  eliminate(b);
}

void SharedClockRobust::WhitenSystem(Matrix& A1, Matrix& A2, Matrix& A3,
                                     Vector& b) const {
  const Elimination eliminate = elimination(b);
  eliminate(A1);
  eliminate(A2);
  eliminate(A3);
  eliminate(b);
}

//*****************************************************************************
SharedNoiseModel independentNoise(
    const Vector& sigmas,
    const noiseModel::mEstimator::Base::shared_ptr& robust) {
  auto gaussian = noiseModel::Diagonal::Sigmas(sigmas, false);
  return robust ? std::make_shared<IndependentRobust>(robust, gaussian)
                : SharedNoiseModel(gaussian);
}

bool whitenAugmented(const noiseModel::Base& noise,
                     Eigen::Block<Matrix> augmented) {
  if (const auto* gaussian = dynamic_cast<const noiseModel::Gaussian*>(&noise)) {
    gaussian->WhitenInPlace(augmented);
    return true;
  }
  if (const auto* shared = dynamic_cast<const SharedClockRobust*>(&noise)) {
    const Vector rhs = augmented.col(augmented.cols() - 1);
    shared->elimination(rhs)(augmented);
    return true;
  }
  const auto* robust = dynamic_cast<const noiseModel::Robust*>(&noise);
  if (!robust) return false;
  const auto* inner =
      dynamic_cast<const noiseModel::Gaussian*>(robust->noise().get());
  if (!inner || inner->isConstrained()) return false;
  inner->WhitenInPlace(augmented);
  const Vector rhs = augmented.col(augmented.cols() - 1);
  if (const auto* independent =
          dynamic_cast<const IndependentRobust*>(robust)) {
    augmented.array().colwise() *= independent->rowWeights(rhs).array();
    return true;
  }
  const auto& estimator = *robust->robust();
  if (estimator.reweightScheme() == noiseModel::mEstimator::Base::Block) {
    augmented *= estimator.sqrtWeight(rhs.norm());
  } else {
    augmented.array().colwise() *= estimator.sqrtWeight(rhs).array();
  }
  return true;
}

}  // namespace gnss
}  // namespace gtsam
