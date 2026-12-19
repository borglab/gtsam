/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   GnssCommon.cpp
 *  @brief  Implementation of shared GNSS utilities.
 *  @date   April 16, 2026
 **/

#include "GnssCommon.h"

#include <gtsam/base/Testable.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace gtsam {
namespace gnss {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//*****************************************************************************
double DoubleDifferenceData::model(const Point3& rcv,
                                   OptionalJacobian<1, 3> H_rcv) const {
  const DifferencedPseudorange reference{basePos, satRefBase, satRefRov};
  const DifferencedPseudorange target{basePos, satTargetBase, satTargetRov};
  Matrix13 Href, Htarget;
  const double refRange = reference(rcv, H_rcv ? &Href : nullptr);
  const double targetRange = target(rcv, H_rcv ? &Htarget : nullptr);
  if (H_rcv) *H_rcv = Href - Htarget;
  return refRange - targetRange;
}

//*****************************************************************************
bool DoubleDifferenceData::equals(const DoubleDifferenceData& other,
                                  double tol) const {
  return std::abs(rovRef - other.rovRef) < tol &&
         std::abs(baseRef - other.baseRef) < tol &&
         std::abs(rovTarget - other.rovTarget) < tol &&
         std::abs(baseTarget - other.baseTarget) < tol &&
         traits<Point3>::Equals(satRefRov, other.satRefRov, tol) &&
         traits<Point3>::Equals(satTargetRov, other.satTargetRov, tol) &&
         traits<Point3>::Equals(satRefBase, other.satRefBase, tol) &&
         traits<Point3>::Equals(satTargetBase, other.satTargetBase, tol) &&
         traits<Point3>::Equals(basePos, other.basePos, tol);
}

//*****************************************************************************
Point3 LeverArm::antennaPosition(const Pose3& pose, PoseFrame* frame) const {
  if (!frame) return (*this)(pose);
  frame->has_nav = ecef_T_nav.has_value();
  const Pose3 ecef_T_body = frame->has_nav
                                ? ecef_T_nav->compose(pose, {}, &frame->H_compose)
                                : pose;
  frame->ecef_R_body = ecef_T_body.rotation().matrix();
  return ecef_T_body.transformFrom(b);
}

//*****************************************************************************
Matrix16 LeverArm::antennaPoseJacobian(const Matrix13& H_antenna,
                                      const PoseFrame& frame) const {
  const Matrix13 H_body = H_antenna * frame.ecef_R_body;
  Matrix16 H;
  H << -H_body * skewSymmetric(b), H_body;
  if (frame.has_nav) H = H * frame.H_compose;
  return H;
}
#endif

//*****************************************************************************
void LeverArm::print() const {
  gtsam::print(Vector(b), "lever arm (body frame meters): ");
  if (ecef_T_nav) ecef_T_nav->print("ecef_T_nav: ");
  if (!leverVelocity.isZero(0.0))
    gtsam::print(Vector(leverVelocity), "lever velocity omega x b (m/s): ");
}

//*****************************************************************************
bool LeverArm::equals(const LeverArm& other, double tol) const {
  if (!traits<Point3>::Equals(b, other.b, tol)) return false;
  if (!traits<Vector3>::Equals(leverVelocity, other.leverVelocity, tol))
    return false;
  if (ecef_T_nav.has_value() != other.ecef_T_nav.has_value()) return false;
  if (ecef_T_nav && !ecef_T_nav->equals(*other.ecef_T_nav, tol)) return false;
  return true;
}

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
