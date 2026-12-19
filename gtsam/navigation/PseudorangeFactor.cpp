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

//***************************************************************************
UndifferencedPseudorangeFactor::UndifferencedPseudorangeFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const double tropoWetMapping, const double ionoCoefficient,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(
          model, {receiverPositionKey, receiverClockBiasKey, tropoZenithWetKey},
          {slantIonoKey},
          {gnss::AtmosphericPseudorange{{satellitePosition, satelliteClockBias},
                                        tropoWetMapping,
                                        ionoCoefficient},
           measuredPseudorange}) {}

//***************************************************************************
void UndifferencedPseudorangeFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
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
          model, {poseKey, receiverClockBiasKey, tropoZenithWetKey},
          {slantIonoKey},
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
  Base::print(s, keyFormatter);
}

//***************************************************************************
bool UndifferencedPseudorangeFactorArm::equals(const NonlinearFactor& expected,
                                            double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e && Base::equals(*e, tol);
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
DifferentialPseudorangeFactor::DifferentialPseudorangeFactor(
    Key receiverPositionKey, Key receiverClockBiasKey,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({receiverPositionKey, receiverClockBiasKey}, robust) {}

DifferentialPseudorangeFactor::DifferentialPseudorangeFactor(
    Key receiverPositionKey, Key receiverClockBiasKey,
    Key differentialCorrectionKey, double measuredPseudorange,
    const Point3& satellitePosition, double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model, {receiverPositionKey, receiverClockBiasKey},
           {differentialCorrectionKey},
           {{satellitePosition, satelliteClockBias}, measuredPseudorange}) {}

DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, receiverClockBiasKey}, robust, {arm}) {}

DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
    double measuredPseudorange, const Point3& satellitePosition,
    const gnss::LeverArm& arm, double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model, {poseKey, receiverClockBiasKey}, {differentialCorrectionKey},
           {{satellitePosition, satelliteClockBias}, measuredPseudorange},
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
