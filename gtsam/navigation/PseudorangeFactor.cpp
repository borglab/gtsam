/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   PseudorangeFactor.cpp
 *  @author Sammy Guo
 *  @brief  Implementation file for GNSS Pseudorange factor
 *  @date   January 18, 2026
 **/

#include "PseudorangeFactor.h"


#include <stdexcept>
#include <utility>

namespace gtsam {

//***************************************************************************
// PseudorangeFactor
//***************************************************************************
PseudorangeFactor::PseudorangeFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    std::vector<gnss::Observation<gnss::Pseudorange>> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({receiverPositionKey, receiverClockBiasKey}, std::move(measurements),
           robust) {}

PseudorangeFactor::PseudorangeFactor(const Key receiverPositionKey,
                                     const Key receiverClockBiasKey,
                                     const double measuredPseudorange,
                                     const Point3& satellitePosition,
                                     const double satelliteClockBias,
                                     const SharedNoiseModel& model)
    : PseudorangeFactor(receiverPositionKey, receiverClockBiasKey) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  add({satellitePosition, satelliteClockBias, measuredPseudorange, sigma});
}

Vector PseudorangeFactor::evaluateError(
    const Point3& receiverPosition, const double& receiverClockBias,
    OptionalMatrixType HreceiverPos,
    OptionalMatrixType HreceiverClockBias) const {
  return evaluateRows(receiverPosition, receiverClockBias, HreceiverPos,
                      HreceiverClockBias);
}

//***************************************************************************
UndifferencedPseudorangeFactor::UndifferencedPseudorangeFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const double tropoWetMapping, const double ionoCoefficient,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model,
           {receiverPositionKey, receiverClockBiasKey, tropoZenithWetKey,
            slantIonoKey},
           {satellitePosition, satelliteClockBias, tropoWetMapping,
            ionoCoefficient, measuredPseudorange}) {}

//***************************************************************************
void UndifferencedPseudorangeFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(observation_.measured, "pseudorange (m): ");
  gtsam::print(Vector(observation_.model.model.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation_.model.model.satelliteClockBias,
               "sat clock bias (s): ");
  gtsam::print(tropoMapping(), "tropo wet mapping: ");
  gtsam::print(ionoCoefficient(), "iono coefficient: ");
}

//***************************************************************************
bool UndifferencedPseudorangeFactor::equals(const NonlinearFactor& expected,
                                         double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         gnss::sameObservation(observation_, e->observation_, tol);
}

//***************************************************************************
// PseudorangeFactorArm
//***************************************************************************
PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const gnss::LeverArm& arm,
    std::vector<gnss::Observation<gnss::Pseudorange>> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, receiverClockBiasKey}, std::move(measurements), robust,
           {arm}) {}

PseudorangeFactorArm::PseudorangeFactorArm(const Key poseKey,
                                           const Key receiverClockBiasKey,
                                           const double measuredPseudorange,
                                           const Point3& satellitePosition,
                                           const gnss::LeverArm& arm,
                                           const double satelliteClockBias,
                                           const SharedNoiseModel& model)
    : PseudorangeFactorArm(poseKey, receiverClockBiasKey, arm) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  add({satellitePosition, satelliteClockBias, measuredPseudorange, sigma});
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
PseudorangeFactorArm::PseudorangeFactorArm(const Key poseKey,
                                           const Key receiverClockBiasKey,
                                           const double measuredPseudorange,
                                           const Point3& satellitePosition,
                                           const Point3& leverArm,
                                           const double satelliteClockBias,
                                           const SharedNoiseModel& model)
    : PseudorangeFactorArm(poseKey, receiverClockBiasKey, measuredPseudorange,
                           satellitePosition, gnss::LeverArm(leverArm),
                           satelliteClockBias, model) {}

PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : PseudorangeFactorArm(
          poseKey, receiverClockBiasKey, measuredPseudorange, satellitePosition,
          gnss::LeverArm(leverArm, ecef_T_nav), satelliteClockBias, model) {}
#endif

//***************************************************************************
UndifferencedPseudorangeFactorArm::UndifferencedPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const gnss::LeverArm& arm, const double tropoWetMapping,
    const double ionoCoefficient, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model,
           {poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey},
           {satellitePosition, satelliteClockBias, tropoWetMapping,
            ionoCoefficient, measuredPseudorange},
           {arm}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
UndifferencedPseudorangeFactorArm::UndifferencedPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, const double tropoWetMapping,
    const double ionoCoefficient, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : UndifferencedPseudorangeFactorArm(
          poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey,
          measuredPseudorange, satellitePosition, gnss::LeverArm(leverArm),
          tropoWetMapping, ionoCoefficient, satelliteClockBias, model) {}

UndifferencedPseudorangeFactorArm::UndifferencedPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const double tropoWetMapping, const double ionoCoefficient,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : UndifferencedPseudorangeFactorArm(
          poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey,
          measuredPseudorange, satellitePosition,
          gnss::LeverArm(leverArm, ecef_T_nav), tropoWetMapping,
          ionoCoefficient, satelliteClockBias, model) {}
#endif

//***************************************************************************
void UndifferencedPseudorangeFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(observation_.measured, "pseudorange (m): ");
  gtsam::print(Vector(observation_.model.model.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation_.model.model.satelliteClockBias,
               "sat clock bias (s): ");
  gtsam::print(Vector(arm_.b), "lever arm (body frame meters): ");
  gtsam::print(tropoMapping(), "tropo wet mapping: ");
  gtsam::print(ionoCoefficient(), "iono coefficient: ");
  if (arm_.ecef_T_nav) {
    arm_.ecef_T_nav->print("ecef_T_nav: ");
  }
}

//***************************************************************************
bool UndifferencedPseudorangeFactorArm::equals(const NonlinearFactor& expected,
                                            double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && arm_.equals(e->arm_, tol) &&
         gnss::sameObservation(observation_, e->observation_, tol);
}

//***************************************************************************
Vector PseudorangeFactorArm::evaluateError(
    const Pose3& pose, const double& receiverClockBias,
    OptionalMatrixType H_pose, OptionalMatrixType HreceiverClockBias) const {
  return evaluateRows(pose, receiverClockBias, H_pose, HreceiverClockBias);
}

//***************************************************************************
DifferentialPseudorangeFactor::DifferentialPseudorangeFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key differentialCorrectionKey, const double measuredPseudorange,
    const Point3& satellitePosition, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model,
           {receiverPositionKey, receiverClockBiasKey,
            differentialCorrectionKey},
           {satellitePosition, satelliteClockBias, measuredPseudorange}) {}

//***************************************************************************
void DifferentialPseudorangeFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(observation_.measured, "pseudorange (m): ");
  gtsam::print(Vector(observation_.model.pseudorange.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation_.model.pseudorange.satelliteClockBias,
               "sat clock bias (s): ");
}

//***************************************************************************
bool DifferentialPseudorangeFactor::equals(const NonlinearFactor& expected,
                                           double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         gnss::sameObservation(observation_, e->observation_, tol);
}

//***************************************************************************
DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key differentialCorrectionKey, const double measuredPseudorange,
    const Point3& satellitePosition, const gnss::LeverArm& arm,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model, {poseKey, receiverClockBiasKey, differentialCorrectionKey},
           {satellitePosition, satelliteClockBias, measuredPseudorange},
           {arm}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key differentialCorrectionKey, const double measuredPseudorange,
    const Point3& satellitePosition, const Point3& leverArm,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : DifferentialPseudorangeFactorArm(
          poseKey, receiverClockBiasKey, differentialCorrectionKey,
          measuredPseudorange, satellitePosition, gnss::LeverArm(leverArm),
          satelliteClockBias, model) {}

DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key differentialCorrectionKey, const double measuredPseudorange,
    const Point3& satellitePosition, const Point3& leverArm,
    const Pose3& ecef_T_nav, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : DifferentialPseudorangeFactorArm(
          poseKey, receiverClockBiasKey, differentialCorrectionKey,
          measuredPseudorange, satellitePosition,
          gnss::LeverArm(leverArm, ecef_T_nav), satelliteClockBias, model) {}
#endif

//***************************************************************************
void DifferentialPseudorangeFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(observation_.measured, "pseudorange (m): ");
  gtsam::print(Vector(observation_.model.pseudorange.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation_.model.pseudorange.satelliteClockBias,
               "sat clock bias (s): ");
  gtsam::print(Vector(arm_.b), "lever arm (body frame meters): ");
  if (arm_.ecef_T_nav) {
    arm_.ecef_T_nav->print("ecef_T_nav: ");
  }
}

//***************************************************************************
bool DifferentialPseudorangeFactorArm::equals(
    const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         gnss::sameObservation(observation_, e->observation_, tol) &&
         arm_.equals(e->arm_, tol);
}

//***************************************************************************
// Joint noise for double-difference code
//***************************************************************************
namespace gnss {

SharedNoiseModel sharedReferenceNoise(
    double refSigma, const std::vector<Observation<SingleDifference>>& targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust) {
  const auto n = static_cast<Eigen::Index>(targets.size());
  Vector sigmas(n);
  for (Eigen::Index i = 0; i < n; ++i) sigmas(i) = targets[i].sigma;
  SharedNoiseModel model;
  if (refSigma == 0.0 || n == 0) {
    model = noiseModel::Diagonal::Sigmas(sigmas, false);
  } else {
    // Condition on subsequent rows to form an upper triangular whitener.
    // Given rows j > i, the common reference error has variance v and mean
    // v * sum(residual_j / sigma_j^2). Whiten the innovation in row i,
    // then update v. This avoids forming and inverting a dense covariance.
    Matrix R = Matrix::Zero(n, n);
    double sharedSigma = refSigma;
    for (Eigen::Index i = n - 1; i >= 0; --i) {
      R(i, i) = 1.0 / std::hypot(sharedSigma, sigmas(i));
      for (Eigen::Index j = i + 1; j < n; ++j) {
        const double ratio = sharedSigma / sigmas(j);
        R(i, j) = -R(i, i) * ratio * ratio;
      }
      sharedSigma = (sharedSigma * R(i, i)) * sigmas(i);
    }
    model = noiseModel::Gaussian::SqrtInformation(R, false);
  }
  return robust ? noiseModel::Robust::Create(robust, model) : model;
}

}  // namespace gnss

//***************************************************************************
DoubleDifferencePseudorangeFactor::DoubleDifferencePseudorangeFactor(
    Key positionKey, const gnss::Observation<gnss::SingleDifference>& reference,
    std::vector<gnss::Observation<gnss::SingleDifference>> targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(positionKey, reference, std::move(targets), robust) {}

DoubleDifferencePseudorangeFactor::DoubleDifferencePseudorangeFactor(
    const Key positionKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const SharedNoiseModel& model)
    : Base(model, positionKey,
           {satRefRov, satRefBase, basePos, prRovRef - prBaseRef, 0.0},
           {{satTargetRov, satTargetBase, basePos,
             prRovTarget - prBaseTarget}}) {}

//***************************************************************************
void DoubleDifferencePseudorangeFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ")
            << "DoubleDifferencePseudorangeFactor\n";
  Base::print("", keyFormatter);
}

//***************************************************************************
bool DoubleDifferencePseudorangeFactor::equals(const NonlinearFactor& expected,
                                               double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && sameCode(*e, tol);
}

//***************************************************************************
DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    Key poseKey, const gnss::LeverArm& arm,
    const gnss::Observation<gnss::SingleDifference>& reference,
    std::vector<gnss::Observation<gnss::SingleDifference>> targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(poseKey, reference, std::move(targets), robust, {arm}) {}

DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    const Key poseKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const gnss::LeverArm& arm,
    const SharedNoiseModel& model)
    : Base(model, poseKey,
           {satRefRov, satRefBase, basePos, prRovRef - prBaseRef, 0.0},
           {{satTargetRov, satTargetBase, basePos, prRovTarget - prBaseTarget}},
           {arm}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    const Key poseKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const Point3& leverArm,
    const SharedNoiseModel& model)
    : DoubleDifferencePseudorangeFactorArm(
          poseKey, prRovRef, prBaseRef, prRovTarget, prBaseTarget, satRefRov,
          satTargetRov, satRefBase, satTargetBase, basePos,
          gnss::LeverArm(leverArm), model) {}

DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    const Key poseKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const Point3& leverArm, const Pose3& ecef_T_nav,
    const SharedNoiseModel& model)
    : DoubleDifferencePseudorangeFactorArm(
          poseKey, prRovRef, prBaseRef, prRovTarget, prBaseTarget, satRefRov,
          satTargetRov, satRefBase, satTargetBase, basePos,
          gnss::LeverArm(leverArm, ecef_T_nav), model) {}
#endif

//***************************************************************************
void DoubleDifferencePseudorangeFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ")
            << "DoubleDifferencePseudorangeFactorArm\n";
  Base::print("", keyFormatter);
}

//***************************************************************************
bool DoubleDifferencePseudorangeFactorArm::equals(
    const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && sameCode(*e, tol) &&
         arm_.equals(e->arm_, tol);
}

}  // namespace gtsam
