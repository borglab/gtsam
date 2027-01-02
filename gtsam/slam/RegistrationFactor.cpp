/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// RegistrationFactor.cpp
// Weighted point registration and Gauss-Newton linearization.
// Author: inuex35

#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/RegistrationFactor.h>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace gtsam {
namespace {

// A rank-deficient projection can yield a slightly negative quadratic form.
double distanceFromSquared(double squared) {
  return std::sqrt(std::max(squared, 0.0));
}

RegistrationFactor::Correspondences checked(
    RegistrationFactor::Correspondences matches) {
  if (matches.empty()) {
    throw std::invalid_argument(
        "RegistrationFactor requires at least one match");
  }
  for (auto& match : matches) {
    Matrix3& W = match.information;
    if (!match.source.allFinite() || !match.target.allFinite() ||
        !W.allFinite()) {
      throw std::invalid_argument("RegistrationFactor requires finite matches");
    }
    if (W(1, 0) != W(0, 1) || W(2, 0) != W(0, 2) || W(2, 1) != W(1, 2)) {
      if (!W.isApprox(W.transpose(), 1e-12)) {
        throw std::invalid_argument(
            "RegistrationFactor requires symmetric information");
      }
      W = (0.5 * W + 0.5 * W.transpose()).eval();
    }
    // Sylvester's criterion certifies well-conditioned GICP weights using
    // three leading principal minors. Guard against cancellation and extreme
    // scales. Borderline cases still use Cholesky and the eigenvalue test.
    const double scale = W.cwiseAbs().maxCoeff();
    const double margin = 1e-12 * scale;
    const double determinantMargin = margin * scale * scale;
    if (std::isnormal(determinantMargin) && W(0, 0) > margin &&
        W.topLeftCorner<2, 2>().determinant() > margin * scale &&
        W.determinant() > determinantMargin)
      continue;
    if (Eigen::LLT<Matrix3>(W).info() == Eigen::Success) continue;
    Eigen::SelfAdjointEigenSolver<Matrix3> solver(W, Eigen::EigenvaluesOnly);
    if (solver.info() != Eigen::Success ||
        solver.eigenvalues().minCoeff() < -1e-12 * W.cwiseAbs().maxCoeff()) {
      throw std::invalid_argument(
          "RegistrationFactor requires positive semidefinite information");
    }
    if (solver.eigenvalues().minCoeff() < 0.0) {
      // Project tolerated roundoff onto the PSD cone instead of retaining
      // negative curvature. Do not add information along the nullspace.
      solver.compute(W);
      if (solver.info() != Eigen::Success) {
        throw std::invalid_argument(
            "RegistrationFactor requires positive semidefinite information");
      }
      W = solver.eigenvectors() *
          solver.eigenvalues().cwiseMax(0.0).asDiagonal() *
          solver.eigenvectors().transpose();
    }
  }
  return matches;
}

}  // namespace

RegistrationFactor::RegistrationFactor(Key targetKey, Key sourceKey,
                                       Correspondences matches, Kernel kernel)
    : NonlinearFactor(KeyVector{targetKey, sourceKey}),
      correspondences_(checked(std::move(matches))),
      kernel_(std::move(kernel)) {
  if (targetKey == sourceKey) {
    throw std::invalid_argument(
        "RegistrationFactor requires distinct pose keys");
  }
}

RegistrationFactor::RegistrationFactor(const Pose3& fixedTargetPose,
                                       Key sourceKey, Correspondences matches,
                                       Kernel kernel)
    : NonlinearFactor(KeyVector{sourceKey}),
      fixedTargetPose_(fixedTargetPose),
      correspondences_(checked(std::move(matches))),
      kernel_(std::move(kernel)) {}

Pose3 RegistrationFactor::relativePose(const Values& values,
                                       OptionalJacobian<6, 6> Htarget) const {
  const Pose3& source = values.at<Pose3>(back());
  if (size() == 1) return fixedTargetPose_.between(source);
  return values.at<Pose3>(front()).between(source, Htarget);
}

double RegistrationFactor::error(const Values& values) const {
  const Pose3 delta = relativePose(values);
  const Matrix3 R = delta.rotation().matrix();
  double cost = 0;
  for (const auto& match : correspondences_) {
    const Vector3 r = R * match.source + delta.translation() - match.target;
    const double squared = r.dot(match.information * r);
    cost += kernel_ ? kernel_->loss(distanceFromSquared(squared))
                    : 0.5 * squared;
  }
  return cost;
}

std::shared_ptr<GaussianFactor> RegistrationFactor::linearize(
    const Values& values) const {
  Matrix6 Htarget;
  const Pose3 delta = relativePose(values, Htarget);
  const Matrix3 R = delta.rotation().matrix();
  Matrix3 Grr = Matrix3::Zero(), Grt = Matrix3::Zero(), Gtt = Matrix3::Zero();
  Vector3 gr = Vector3::Zero(), gt = Vector3::Zero();
  double f = 0;
  for (const auto& match : correspondences_) {
    const Vector3 q = R * match.source;
    const Vector3 r = q + delta.translation() - match.target;
    Vector3 Wr = match.information * r;
    const double squared = r.dot(Wr);
    Matrix3 W = match.information;
    if (kernel_) {
      const double distance = distanceFromSquared(squared);
      const double weight = kernel_->weight(distance);
      W *= weight;
      Wr *= weight;
      // HessianFactor evaluates 0.5 * f at zero increment.
      f += 2.0 * kernel_->loss(distance);
    } else {
      f += squared;
    }
    // J = [-skew(q), I] diag(R, R). Accumulate the three distinct
    // blocks in target axes and apply the shared rotation once per batch.
    Matrix3 SW;
    SW.col(0) = q.cross(W.col(0));
    SW.col(1) = q.cross(W.col(1));
    SW.col(2) = q.cross(W.col(2));
    Grr.col(0) += q.y() * SW.col(2) - q.z() * SW.col(1);
    Grr.col(1) += q.z() * SW.col(0) - q.x() * SW.col(2);
    Grr.col(2) += q.x() * SW.col(1) - q.y() * SW.col(0);
    Grt += SW;
    Gtt += W;
    gr -= q.cross(Wr);
    gt -= Wr;
  }

  Matrix6 G;
  G.topLeftCorner<3, 3>() = R.transpose() * Grr * R;
  G.topRightCorner<3, 3>() = R.transpose() * Grt * R;
  G.bottomLeftCorner<3, 3>() = G.topRightCorner<3, 3>().transpose();
  G.bottomRightCorner<3, 3>() = R.transpose() * Gtt * R;
  Vector6 g;
  g << R.transpose() * gr, R.transpose() * gt;

  // With right perturbations, the source derivative of between is identity.
  if (size() == 1) return std::make_shared<HessianFactor>(back(), G, g, f);
  const Matrix6 cross = Htarget.transpose() * G;
  return std::make_shared<HessianFactor>(front(), back(), cross * Htarget,
                                         cross, Htarget.transpose() * g, G, g,
                                         f);
}

NonlinearFactor::shared_ptr RegistrationFactor::clone() const {
  return std::make_shared<RegistrationFactor>(*this);
}

bool RegistrationFactor::equals(const NonlinearFactor& other,
                                double tol) const {
  const auto* factor = dynamic_cast<const RegistrationFactor*>(&other);
  if (!factor || !NonlinearFactor::equals(other, tol) ||
      dim() != factor->dim() ||
      !fixedTargetPose_.equals(factor->fixedTargetPose_, tol))
    return false;
  if (kernel_ != factor->kernel_ &&
      (!kernel_ || !factor->kernel_ ||
       !kernel_->equals(*factor->kernel_, tol) ||
       !factor->kernel_->equals(*kernel_, tol)))
    return false;
  for (size_t i = 0; i < correspondences_.size(); ++i) {
    const auto& a = correspondences_[i];
    const auto& b = factor->correspondences_[i];
    if (!(a.source - b.source).isZero(tol) ||
        !(a.target - b.target).isZero(tol) ||
        !(a.information - b.information).isZero(tol))
      return false;
  }
  return true;
}

void RegistrationFactor::print(const std::string& s,
                               const KeyFormatter& formatter) const {
  printKeys(s + "RegistrationFactor", formatter);
  std::cout << "  matches: " << correspondences_.size() << '\n';
  if (kernel_) kernel_->print("  per-match kernel: ");
  if (size() == 1) fixedTargetPose_.print("  world_T_target");
}

}  // namespace gtsam
