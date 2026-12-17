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

namespace gtsam {

//***************************************************************************
CarrierPhaseFactor::CarrierPhaseFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key ambiguityKey, const double measuredCarrierPhaseMeters,
    const Point3& satellitePosition, const double satelliteClockBias,
    double wavelength, const SharedNoiseModel& model)
    : Base(model, {receiverPositionKey, receiverClockBiasKey, ambiguityKey},
           {satellitePosition, satelliteClockBias, wavelength,
            measuredCarrierPhaseMeters}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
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
  gtsam::print(observation_.measured, "carrier phase (m): ");
  gtsam::print(Vector(observation_.model.pseudorange.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation_.model.wavelength, "ambiguity scale: ");
  gtsam::print(observation_.model.pseudorange.satelliteClockBias,
               "sat clock bias (s): ");
}

//***************************************************************************
bool CarrierPhaseFactor::equals(const NonlinearFactor& expected,
                                double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         gnss::sameObservation(observation_, e->observation_, tol);
}

//***************************************************************************
UndifferencedCarrierPhaseFactor::UndifferencedCarrierPhaseFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const double tropoWetMapping, const double ionoCoefficient,
    const double lambda_, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model,
           {receiverPositionKey, receiverClockBiasKey, tropoZenithWetKey,
            slantIonoKey, ambiguityKey},
           {satellitePosition, satelliteClockBias, lambda_, tropoWetMapping,
            ionoCoefficient, measuredCarrierPhaseMeters}) {}

//***************************************************************************
void UndifferencedCarrierPhaseFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(observation_.measured, "carrier phase (m): ");
  gtsam::print(Vector(observation_.model.model.pseudorange.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation_.model.model.pseudorange.satelliteClockBias,
               "sat clock bias (s): ");
  gtsam::print(tropoMapping(), "tropo wet mapping: ");
  gtsam::print(ionoCoefficient(), "iono coefficient: ");
  gtsam::print(wavelength(), "wavelength (m): ");
}

//***************************************************************************
bool UndifferencedCarrierPhaseFactor::equals(const NonlinearFactor& expected,
                                          double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         gnss::sameObservation(observation_, e->observation_, tol);
}

//***************************************************************************
UndifferencedCarrierPhaseFactorArm::UndifferencedCarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const gnss::LeverArm& arm, const double tropoWetMapping,
    const double ionoCoefficient, const double lambda_,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model,
           {poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey,
            ambiguityKey},
           {satellitePosition, satelliteClockBias, lambda_, tropoWetMapping,
            ionoCoefficient, measuredCarrierPhaseMeters},
           {arm}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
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
  gtsam::print(observation_.measured, "carrier phase (m): ");
  gtsam::print(Vector(observation_.model.model.pseudorange.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation_.model.model.pseudorange.satelliteClockBias,
               "sat clock bias (s): ");
  gtsam::print(Vector(arm_.b), "lever arm (body frame meters): ");
  gtsam::print(tropoMapping(), "tropo wet mapping: ");
  gtsam::print(ionoCoefficient(), "iono coefficient: ");
  gtsam::print(wavelength(), "wavelength (m): ");
  if (arm_.ecef_T_nav) {
    arm_.ecef_T_nav->print("ecef_T_nav:\n");
  }
}

//***************************************************************************
bool UndifferencedCarrierPhaseFactorArm::equals(const NonlinearFactor& expected,
                                             double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && arm_.equals(e->arm_, tol) &&
         gnss::sameObservation(observation_, e->observation_, tol);
}

//***************************************************************************
CarrierPhaseFactorArm::CarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const gnss::LeverArm& arm, const double satelliteClockBias,
    double wavelength, const SharedNoiseModel& model)
    : Base(model, {poseKey, receiverClockBiasKey, ambiguityKey},
           {satellitePosition, satelliteClockBias, wavelength,
            measuredCarrierPhaseMeters},
           {arm}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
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
  gtsam::print(observation_.measured, "carrier phase (m): ");
  gtsam::print(Vector(observation_.model.pseudorange.satellitePosition),
               "sat position (ECEF meters): ");
  gtsam::print(observation_.model.wavelength, "ambiguity scale: ");
  gtsam::print(observation_.model.pseudorange.satelliteClockBias,
               "sat clock bias (s): ");
  gtsam::print(Vector(arm_.b), "lever arm (body frame meters): ");
  if (arm_.ecef_T_nav) {
    arm_.ecef_T_nav->print("ecef_T_nav:\n");
  }
}

//***************************************************************************
bool CarrierPhaseFactorArm::equals(const NonlinearFactor& expected,
                                   double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         gnss::sameObservation(observation_, e->observation_, tol) &&
         arm_.equals(e->arm_, tol);
}

//***************************************************************************
DoubleDifferenceCarrierPhaseFactor::DoubleDifferenceCarrierPhaseFactor(
    const Key positionKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam, const SharedNoiseModel& model)
    : Base(model, {positionKey, ambRefKey, ambTargetKey},
           {satRefRov, satRefBase, basePos, lam,
            cpRovRefMeters - cpBaseRefMeters},
           {satTargetRov, satTargetBase, basePos, lam,
            cpRovTargetMeters - cpBaseTargetMeters}) {}

//***************************************************************************
void DoubleDifferenceCarrierPhaseFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ")
            << "DoubleDifferenceCarrierPhaseFactor\n";
  std::cout << "  lam: " << wavelength() << "\n";
  Base::print("", keyFormatter);
}

//***************************************************************************
bool DoubleDifferenceCarrierPhaseFactor::equals(
    const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && sameRows(*e, tol);
}

//***************************************************************************
DoubleDifferenceCarrierPhaseFactorArm::DoubleDifferenceCarrierPhaseFactorArm(
    const Key poseKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam, const gnss::LeverArm& arm,
    const SharedNoiseModel& model)
    : Base(model, {poseKey, ambRefKey, ambTargetKey},
           {satRefRov, satRefBase, basePos, lam,
            cpRovRefMeters - cpBaseRefMeters},
           {satTargetRov, satTargetBase, basePos, lam,
            cpRovTargetMeters - cpBaseTargetMeters},
           {arm}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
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
  std::cout << "  lam: " << wavelength() << "\n";
  Base::print("", keyFormatter);
}

//***************************************************************************
bool DoubleDifferenceCarrierPhaseFactorArm::equals(
    const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && sameRows(*e, tol) &&
         arm_.equals(e->arm_, tol);
}

}  // namespace gtsam
