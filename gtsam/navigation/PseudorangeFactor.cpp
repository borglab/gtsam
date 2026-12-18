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

#include <gtsam/base/MatrixConstants.h>
#include <gtsam/linear/JacobianFactor.h>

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
  add({{satellitePosition, satelliteClockBias}, measuredPseudorange, sigma});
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
    : Base(
          model,
          {receiverPositionKey, receiverClockBiasKey, tropoZenithWetKey,
           slantIonoKey},
          {gnss::AtmosphericPseudorange{{satellitePosition, satelliteClockBias},
                                        tropoWetMapping,
                                        ionoCoefficient},
           measuredPseudorange}) {}

//***************************************************************************
void UndifferencedPseudorangeFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  if (!isScalar()) {
    Base::print(s, keyFormatter);
    return;
  }
  Base::print(s, keyFormatter);
  gtsam::print(observation().measured, "pseudorange (m): ");
  gtsam::print(Vector(observation().model.model.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation().model.model.satelliteClockBias,
               "sat clock bias (s): ");
  gtsam::print(tropoMapping(), "tropo wet mapping: ");
  gtsam::print(ionoCoefficient(), "iono coefficient: ");
}

//***************************************************************************
bool UndifferencedPseudorangeFactor::equals(const NonlinearFactor& expected,
                                         double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e && Base::equals(*e, tol);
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
  add({{satellitePosition, satelliteClockBias}, measuredPseudorange, sigma});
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
    : Base(
          model,
          {poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey},
          {gnss::AtmosphericPseudorange{{satellitePosition, satelliteClockBias},
                                        tropoWetMapping,
                                        ionoCoefficient},
           measuredPseudorange},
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
  if (!isScalar()) {
    Base::print(s, keyFormatter);
    return;
  }
  Base::print(s, keyFormatter);
  gtsam::print(observation().measured, "pseudorange (m): ");
  gtsam::print(Vector(observation().model.model.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation().model.model.satelliteClockBias,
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
  return e && Base::equals(*e, tol);
}

//***************************************************************************
Vector PseudorangeFactorArm::evaluateError(
    const Pose3& pose, const double& receiverClockBias,
    OptionalMatrixType H_pose, OptionalMatrixType HreceiverClockBias) const {
  return evaluateRows(pose, receiverClockBias, H_pose, HreceiverClockBias);
}

//***************************************************************************
DoubleDifferencePseudorangeFactor::DoubleDifferencePseudorangeFactor(
    Key positionKey,
    const gnss::Observation<gnss::DifferencedPseudorange>& reference,
    std::vector<gnss::Observation<gnss::DifferencedPseudorange>> targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(positionKey, reference, std::move(targets), robust) {}

//***************************************************************************
DoubleDifferencePseudorangeFactor::DoubleDifferencePseudorangeFactor(
    const Key positionKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const SharedNoiseModel& model)
    : Base(model, positionKey,
           {{basePos, satRefBase, satRefRov}, prRovRef - prBaseRef, 0.0},
           {{{basePos, satTargetBase, satTargetRov},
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
  return e != nullptr && Base::equals(*e, tol);
}

//***************************************************************************
DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    Key poseKey, const gnss::LeverArm& arm,
    const gnss::Observation<gnss::DifferencedPseudorange>& reference,
    std::vector<gnss::Observation<gnss::DifferencedPseudorange>> targets,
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
           {{basePos, satRefBase, satRefRov}, prRovRef - prBaseRef, 0.0},
           {{{basePos, satTargetBase, satTargetRov},
             prRovTarget - prBaseTarget}},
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
  return e != nullptr && Base::equals(*e, tol) && arm_.equals(e->arm_, tol);
}

//***************************************************************************
// DifferentialPseudorangeFactor & DifferentialPseudorangeFactorArm
//***************************************************************************
template <bool Arm>
DifferentialPseudorangeFactorBase<Arm>::DifferentialPseudorangeFactorBase(
    Key receiverKey, Key receiverClockBiasKey, const Robust& robust,
    const gnss::ArmStorage<Arm>& arm)
    : Batch({receiverKey, receiverClockBiasKey}, robust, arm) {
  updateBatchNoise();
}

template <bool Arm>
DifferentialPseudorangeFactorBase<Arm>::DifferentialPseudorangeFactorBase(
    Key receiverKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
    double measuredPseudorange, const Point3& satellitePosition,
    double satelliteClockBias, const SharedNoiseModel& model,
    const gnss::ArmStorage<Arm>& arm)
    : Batch({receiverKey, receiverClockBiasKey}, nullptr, arm) {
  this->noiseModel_ = model;
  setScalar(differentialCorrectionKey, measuredPseudorange, satellitePosition,
            satelliteClockBias);
}

template <bool Arm>
void DifferentialPseudorangeFactorBase<Arm>::setScalar(
    Key correctionKey, double measuredPseudorange,
    const Point3& satellitePosition, double satelliteClockBias) {
  const auto& model = this->noiseModel_;
  if (model && model->dim() != 1)
    throw std::invalid_argument("Expected a scalar pseudorange noise model");
  double sigma = 1.0;
  const auto robust = std::dynamic_pointer_cast<noiseModel::Robust>(model);
  const auto inner = robust ? robust->noise() : model;
  this->robust_.reset();
  if (const auto gaussian =
          std::dynamic_pointer_cast<noiseModel::Gaussian>(inner);
      gaussian && !gaussian->isConstrained()) {
    gnss::extractScalarNoiseModel(model, sigma, this->robust_);
  }
  this->appendObservation(
      {correctionKey},
      {{satellitePosition, satelliteClockBias}, measuredPseudorange, sigma});
  scalar_ = true;
}

template <bool Arm>
void DifferentialPseudorangeFactorBase<Arm>::updateBatchNoise() {
  const size_t count = this->observations_.size();
  Vector sigmas(count);
  for (size_t i = 0; i < count; ++i) {
    sigmas(i) = this->observations_[i].sigma;
  }
  this->noiseModel_ = noiseModel::Diagonal::Sigmas(sigmas, false);
  if (this->robust_ && count == 1) {
    this->noiseModel_ =
        noiseModel::Robust::Create(this->robust_, this->noiseModel_);
  }
}

template <bool Arm>
void DifferentialPseudorangeFactorBase<Arm>::add(Key differentialCorrectionKey,
                                                 const Row& observation) {
  double sigma = 1.0;
  Robust robust;
  if (scalar_) {
    gnss::extractScalarNoiseModel(this->noiseModel_, sigma, robust);
    if (!(sigma > 0.0) || !std::isfinite(sigma))
      throw std::invalid_argument("Cannot batch a constrained pseudorange");
  }
  this->appendObservation({differentialCorrectionKey}, observation);
  if (scalar_) {
    this->observations_.front().sigma = sigma;
    this->robust_ = std::move(robust);
    scalar_ = false;
  }
  updateBatchNoise();
}

template <bool Arm>
Vector1 DifferentialPseudorangeFactorBase<Arm>::evaluateError(
    const State& receiver, const double& receiverClockBias,
    const double& differentialCorrection, OptionalMatrixType Hreceiver,
    OptionalMatrixType HreceiverClockBias,
    OptionalMatrixType HdifferentialCorrection) const {
  if (this->dim() != 1)
    throw std::logic_error("Differential pseudorange requires one observation");
  Matrix1 Hc, Hd;
  const double residual = this->evaluatePosition(
      receiver, Hreceiver, [&](const Point3& antenna, auto* Hposition) {
        return scalarResidual()(antenna, receiverClockBias,
                                differentialCorrection, Hposition,
                                HreceiverClockBias ? &Hc : nullptr,
                                HdifferentialCorrection ? &Hd : nullptr);
      });
  if (HreceiverClockBias) *HreceiverClockBias = Hc;
  if (HdifferentialCorrection) *HdifferentialCorrection = Hd;
  return Vector1(residual);
}

template <bool Arm>
Vector DifferentialPseudorangeFactorBase<Arm>::unwhitenedError(
    const Values& values, OptionalMatrixVecType H) const {
  if (scalar_) {
    if (H) H->resize(3);
    return Typed::unwhitenedError(values, H);
  }
  return this->batchUnwhitened(values, H);
}

template <bool Arm>
double DifferentialPseudorangeFactorBase<Arm>::error(
    const Values& values) const {
  return scalar_ ? this->template positionRowErrorWith<double, double>(
                       values, scalarResidual())
                 : Batch::error(values);
}

template <bool Arm>
GaussianFactor::shared_ptr DifferentialPseudorangeFactorBase<Arm>::linearize(
    const Values& values) const {
  return scalar_ ? this->template linearizePositionRowWith<double, double>(
                       values, scalarResidual())
                 : Batch::linearize(values);
}

template <bool Arm>
bool DifferentialPseudorangeFactorBase<Arm>::equals(
    const NonlinearFactor& expected, double tol) const {
  const auto* other =
      dynamic_cast<const DifferentialPseudorangeFactorBase*>(&expected);
  return other && scalar_ == other->scalar_ && Batch::equals(expected, tol);
}

template class GTSAM_EXPORT DifferentialPseudorangeFactorBase<false>;
template class GTSAM_EXPORT DifferentialPseudorangeFactorBase<true>;

DifferentialPseudorangeFactor::DifferentialPseudorangeFactor(
    Key receiverPositionKey, Key receiverClockBiasKey,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(receiverPositionKey, receiverClockBiasKey, robust) {}

DifferentialPseudorangeFactor::DifferentialPseudorangeFactor(
    Key receiverPositionKey, Key receiverClockBiasKey,
    Key differentialCorrectionKey, double measuredPseudorange,
    const Point3& satellitePosition, double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(receiverPositionKey, receiverClockBiasKey, differentialCorrectionKey,
           measuredPseudorange, satellitePosition, satelliteClockBias, model) {}

DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(poseKey, receiverClockBiasKey, robust, {arm}) {}

DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
    double measuredPseudorange, const Point3& satellitePosition,
    const gnss::LeverArm& arm, double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(poseKey, receiverClockBiasKey, differentialCorrectionKey,
           measuredPseudorange, satellitePosition, satelliteClockBias, model,
           {arm}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
    double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, double satelliteClockBias,
    const SharedNoiseModel& model)
    : DifferentialPseudorangeFactorArm(
          poseKey, receiverClockBiasKey, differentialCorrectionKey,
          measuredPseudorange, satellitePosition, gnss::LeverArm(leverArm),
          satelliteClockBias, model) {}

DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
    double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav, double satelliteClockBias,
    const SharedNoiseModel& model)
    : DifferentialPseudorangeFactorArm(
          poseKey, receiverClockBiasKey, differentialCorrectionKey,
          measuredPseudorange, satellitePosition,
          gnss::LeverArm(leverArm, ecef_T_nav), satelliteClockBias, model) {}
#endif

}  // namespace gtsam
