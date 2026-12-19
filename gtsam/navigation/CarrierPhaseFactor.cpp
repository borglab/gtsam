/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   CarrierPhaseFactor.cpp
 *  @brief  Implementation file for GNSS Carrier Phase factors
 *  @date   March 23, 2026
 **/

#include "CarrierPhaseFactor.h"

#include <gtsam/linear/JacobianFactor.h>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace gtsam {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//***************************************************************************
CarrierPhaseFactor::CarrierPhaseFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key ambiguityKey, const double measuredCarrierPhaseMeters,
    const Point3& satellitePosition, const double satelliteClockBias,
    double wavelength, const SharedNoiseModel& model)
    : Base(model, {receiverPositionKey, receiverClockBiasKey}, {ambiguityKey},
           {{wavelength, satellitePosition, satelliteClockBias},
            measuredCarrierPhaseMeters}) {}

CarrierPhaseFactor::CarrierPhaseFactor(const Key receiverPositionKey,
                                       const Key receiverClockBiasKey,
                                       const Key ambiguityKey,
                                       const double measuredCarrierPhaseMeters,
                                       const Point3& satellitePosition,
                                       const double satelliteClockBias,
                                       const SharedNoiseModel& model)
    : CarrierPhaseFactor(receiverPositionKey, receiverClockBiasKey,
                         ambiguityKey, measuredCarrierPhaseMeters,
                         satellitePosition, satelliteClockBias, 1.0, model) {}
#endif

//***************************************************************************
void CarrierPhaseFactor::print(const std::string& s,
                               const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
}

//***************************************************************************
bool CarrierPhaseFactor::equals(const NonlinearFactor& expected,
                                double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e && Base::equals(*e, tol);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//***************************************************************************
UndifferencedCarrierPhaseFactor::UndifferencedCarrierPhaseFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const double tropoWetMapping, const double ionoCoefficient,
    const double lambda_, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model,
           {receiverPositionKey, receiverClockBiasKey, tropoZenithWetKey},
           {slantIonoKey, ambiguityKey},
           {gnss::AtmosphericCarrierPhase{
                {lambda_, satellitePosition, satelliteClockBias},
                tropoWetMapping,
                ionoCoefficient},
            measuredCarrierPhaseMeters}) {}
#endif

//***************************************************************************
void UndifferencedCarrierPhaseFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
}

//***************************************************************************
bool UndifferencedCarrierPhaseFactor::equals(const NonlinearFactor& expected,
                                          double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e && Base::equals(*e, tol);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//***************************************************************************
UndifferencedCarrierPhaseFactorArm::UndifferencedCarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const gnss::LeverArm& arm, const double tropoWetMapping,
    const double ionoCoefficient, const double lambda_,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model, {poseKey, receiverClockBiasKey, tropoZenithWetKey},
           {slantIonoKey, ambiguityKey},
           {gnss::AtmosphericCarrierPhase{
                {lambda_, satellitePosition, satelliteClockBias},
                tropoWetMapping,
                ionoCoefficient},
            measuredCarrierPhaseMeters},
           {arm}) {}

UndifferencedCarrierPhaseFactorArm::UndifferencedCarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const Point3& leverArm, const double tropoWetMapping,
    const double ionoCoefficient, const double lambda_,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : UndifferencedCarrierPhaseFactorArm(
          poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey,
          ambiguityKey, measuredCarrierPhaseMeters, satellitePosition,
          gnss::LeverArm(leverArm), tropoWetMapping, ionoCoefficient, lambda_,
          satelliteClockBias, model) {}

UndifferencedCarrierPhaseFactorArm::UndifferencedCarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const double tropoWetMapping, const double ionoCoefficient,
    const double lambda_, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : UndifferencedCarrierPhaseFactorArm(
          poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey,
          ambiguityKey, measuredCarrierPhaseMeters, satellitePosition,
          gnss::LeverArm(leverArm, ecef_T_nav), tropoWetMapping,
          ionoCoefficient, lambda_, satelliteClockBias, model) {}
#endif

//***************************************************************************
void UndifferencedCarrierPhaseFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
}

//***************************************************************************
bool UndifferencedCarrierPhaseFactorArm::equals(const NonlinearFactor& expected,
                                             double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e && Base::equals(*e, tol);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//***************************************************************************
CarrierPhaseFactorArm::CarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const gnss::LeverArm& arm, const double satelliteClockBias,
    double wavelength, const SharedNoiseModel& model)
    : Base(model, {poseKey, receiverClockBiasKey}, {ambiguityKey},
           {{wavelength, satellitePosition, satelliteClockBias},
            measuredCarrierPhaseMeters},
           {arm}) {}

CarrierPhaseFactorArm::CarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const Point3& leverArm, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : CarrierPhaseFactorArm(poseKey, receiverClockBiasKey, ambiguityKey,
                            measuredCarrierPhaseMeters, satellitePosition,
                            gnss::LeverArm(leverArm), satelliteClockBias, 1.0,
                            model) {}

CarrierPhaseFactorArm::CarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : CarrierPhaseFactorArm(poseKey, receiverClockBiasKey, ambiguityKey,
                            measuredCarrierPhaseMeters, satellitePosition,
                            gnss::LeverArm(leverArm, ecef_T_nav),
                            satelliteClockBias, 1.0, model) {}
#endif

//***************************************************************************
void CarrierPhaseFactorArm::print(const std::string& s,
                                  const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
}

//***************************************************************************
bool CarrierPhaseFactorArm::equals(const NonlinearFactor& expected,
                                   double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e && Base::equals(*e, tol);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//***************************************************************************
DoubleDifferenceCarrierPhaseFactor::DoubleDifferenceCarrierPhaseFactor(
    const Key positionKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam, const SharedNoiseModel& model)
    : Base(model, positionKey, ambRefKey,
           {{lam, basePos, satRefBase, satRefRov},
            cpRovRefMeters - cpBaseRefMeters,
            0.0},
           ambTargetKey,
           {{lam, basePos, satTargetBase, satTargetRov},
            cpRovTargetMeters - cpBaseTargetMeters}) {}
#endif

//***************************************************************************
void DoubleDifferenceCarrierPhaseFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ")
            << "DoubleDifferenceCarrierPhaseFactor\n";
  Base::print("", keyFormatter);
}

//***************************************************************************
bool DoubleDifferenceCarrierPhaseFactor::equals(
    const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e && Base::equals(*e, tol);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//***************************************************************************
DoubleDifferenceCarrierPhaseFactorArm::DoubleDifferenceCarrierPhaseFactorArm(
    const Key poseKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam, const gnss::LeverArm& arm,
    const SharedNoiseModel& model)
    : Base(model, poseKey, ambRefKey,
           {{lam, basePos, satRefBase, satRefRov},
            cpRovRefMeters - cpBaseRefMeters,
            0.0},
           ambTargetKey,
           {{lam, basePos, satTargetBase, satTargetRov},
            cpRovTargetMeters - cpBaseTargetMeters},
           {arm}) {}

DoubleDifferenceCarrierPhaseFactorArm::DoubleDifferenceCarrierPhaseFactorArm(
    const Key poseKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam, const Point3& leverArm,
    const SharedNoiseModel& model)
    : DoubleDifferenceCarrierPhaseFactorArm(
          poseKey, ambRefKey, ambTargetKey, cpRovRefMeters, cpBaseRefMeters,
          cpRovTargetMeters, cpBaseTargetMeters, satRefRov, satTargetRov,
          satRefBase, satTargetBase, basePos, lam, gnss::LeverArm(leverArm),
          model) {}

DoubleDifferenceCarrierPhaseFactorArm::DoubleDifferenceCarrierPhaseFactorArm(
    const Key poseKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam, const Point3& leverArm,
    const Pose3& ecef_T_nav, const SharedNoiseModel& model)
    : DoubleDifferenceCarrierPhaseFactorArm(
          poseKey, ambRefKey, ambTargetKey, cpRovRefMeters, cpBaseRefMeters,
          cpRovTargetMeters, cpBaseTargetMeters, satRefRov, satTargetRov,
          satRefBase, satTargetBase, basePos, lam,
          gnss::LeverArm(leverArm, ecef_T_nav), model) {}
#endif

//***************************************************************************
void DoubleDifferenceCarrierPhaseFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ")
            << "DoubleDifferenceCarrierPhaseFactorArm\n";
  Base::print("", keyFormatter);
}

//***************************************************************************
bool DoubleDifferenceCarrierPhaseFactorArm::equals(
    const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e && Base::equals(*e, tol);
}

}  // namespace gtsam
