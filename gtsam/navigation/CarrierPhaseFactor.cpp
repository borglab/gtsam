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
    const SharedNoiseModel& model)
    : Base(model, {receiverPositionKey, receiverClockBiasKey, ambiguityKey},
           {{satellitePosition, satelliteClockBias}, measuredCarrierPhaseMeters}) {}

//***************************************************************************
void CarrierPhaseFactor::print(const std::string& s,
                               const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(measurement_.measured, "carrier phase (m): ");
  gtsam::print(Vector(measurement_.satellite.position),
               "sat position (ECEF meters): ");
  gtsam::print(measurement_.satellite.clockBias, "sat clock bias (s): ");
}

//***************************************************************************
bool CarrierPhaseFactor::equals(const NonlinearFactor& expected,
                                double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         measurement_.equals(e->measurement_, tol);
}

//***************************************************************************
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
           {{satellitePosition, satelliteClockBias},
            {measuredCarrierPhaseMeters, lambda_},
            tropoWetMapping,
            ionoCoefficient}) {}

//***************************************************************************
void UndifferencedCarrierPhaseFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(measurement_.observable.measured, "carrier phase (m): ");
  gtsam::print(Vector(measurement_.satellite.position),
               "sat position (ECEF meters): ");
  gtsam::print(measurement_.satellite.clockBias, "sat clock bias (s): ");
  gtsam::print(tropoMapping(), "tropo wet mapping: ");
  gtsam::print(ionoCoefficient(), "iono coefficient: ");
  gtsam::print(wavelength(), "wavelength (m): ");
}

//***************************************************************************
bool UndifferencedCarrierPhaseFactor::equals(const NonlinearFactor& expected,
                                          double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         measurement_.equals(e->measurement_, tol);
}

//***************************************************************************
UndifferencedCarrierPhaseFactorArm::UndifferencedCarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const Point3& leverArm, const double tropoWetMapping,
    const double ionoCoefficient, const double lambda_,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model,
           {poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey,
            ambiguityKey},
           {{satellitePosition, satelliteClockBias},
            {measuredCarrierPhaseMeters, lambda_},
            tropoWetMapping,
            ionoCoefficient},
           {gnss::LeverArm(leverArm)}) {}

//***************************************************************************
UndifferencedCarrierPhaseFactorArm::UndifferencedCarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const double tropoWetMapping, const double ionoCoefficient,
    const double lambda_, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model,
           {poseKey, receiverClockBiasKey, tropoZenithWetKey, slantIonoKey,
            ambiguityKey},
           {{satellitePosition, satelliteClockBias},
            {measuredCarrierPhaseMeters, lambda_},
            tropoWetMapping,
            ionoCoefficient},
           {gnss::LeverArm(leverArm, ecef_T_nav)}) {}

//***************************************************************************
void UndifferencedCarrierPhaseFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(measurement_.observable.measured, "carrier phase (m): ");
  gtsam::print(Vector(measurement_.satellite.position),
               "sat position (ECEF meters): ");
  gtsam::print(measurement_.satellite.clockBias, "sat clock bias (s): ");
  gtsam::print(Vector(receiver_.arm.b), "lever arm (body frame meters): ");
  gtsam::print(tropoMapping(), "tropo wet mapping: ");
  gtsam::print(ionoCoefficient(), "iono coefficient: ");
  gtsam::print(wavelength(), "wavelength (m): ");
  if (receiver_.arm.ecef_T_nav) {
    receiver_.arm.ecef_T_nav->print("ecef_T_nav:\n");
  }
}

//***************************************************************************
bool UndifferencedCarrierPhaseFactorArm::equals(const NonlinearFactor& expected,
                                             double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         receiver_.arm.equals(e->receiver_.arm, tol) &&
         measurement_.equals(e->measurement_, tol);
}

//***************************************************************************
CarrierPhaseFactorArm::CarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const Point3& leverArm, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model, {poseKey, receiverClockBiasKey, ambiguityKey},
           {{satellitePosition, satelliteClockBias}, measuredCarrierPhaseMeters},
           {gnss::LeverArm(leverArm)}) {}

//***************************************************************************
CarrierPhaseFactorArm::CarrierPhaseFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Key ambiguityKey,
    const double measuredCarrierPhaseMeters, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model, {poseKey, receiverClockBiasKey, ambiguityKey},
           {{satellitePosition, satelliteClockBias}, measuredCarrierPhaseMeters},
           {gnss::LeverArm(leverArm, ecef_T_nav)}) {}

//***************************************************************************
void CarrierPhaseFactorArm::print(const std::string& s,
                                  const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(measurement_.measured, "carrier phase (m): ");
  gtsam::print(Vector(measurement_.satellite.position),
               "sat position (ECEF meters): ");
  gtsam::print(measurement_.satellite.clockBias, "sat clock bias (s): ");
  gtsam::print(Vector(receiver_.arm.b), "lever arm (body frame meters): ");
  if (receiver_.arm.ecef_T_nav) {
    receiver_.arm.ecef_T_nav->print("ecef_T_nav:\n");
  }
}

//***************************************************************************
bool CarrierPhaseFactorArm::equals(const NonlinearFactor& expected,
                                   double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         measurement_.equals(e->measurement_, tol) &&
         receiver_.arm.equals(e->receiver_.arm, tol);
}

//***************************************************************************
//***************************************************************************
DoubleDifferenceCarrierPhaseFactor::DoubleDifferenceCarrierPhaseFactor(
    const Key positionKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam,
    const SharedNoiseModel& model)
    : Base(model, positionKey, ambRefKey, ambTargetKey),
      dd_{cpRovRefMeters, cpBaseRefMeters, cpRovTargetMeters,
          cpBaseTargetMeters, satRefRov, satTargetRov, satRefBase,
          satTargetBase, basePos},
      lam_(lam) {}

//***************************************************************************
void DoubleDifferenceCarrierPhaseFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ")
            << "DoubleDifferenceCarrierPhaseFactor\n";
  std::cout << "  lam: " << lam_ << "\n";
  Base::print("", keyFormatter);
}

//***************************************************************************
bool DoubleDifferenceCarrierPhaseFactor::equals(
    const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && dd_.equals(e->dd_, tol) &&
         std::abs(lam_ - e->lam_) < tol;
}

//***************************************************************************
Vector1 DoubleDifferenceCarrierPhaseFactor::evaluateError(
    const Point3& pos, const double& ambRef, const double& ambTarget,
    OptionalMatrixType Hpos, OptionalMatrixType HambRef,
    OptionalMatrixType HambTarget) const {
  Matrix13 H_pos;
  const double ddModel = dd_.model(pos, Hpos ? &H_pos : nullptr);
  const double error =
      ddModel + lam_ * (ambRef - ambTarget) - dd_.observed();

  if (Hpos) *Hpos = H_pos;
  if (HambRef) *HambRef = Matrix{{lam_}};
  if (HambTarget) *HambTarget = Matrix{{-lam_}};

  return Vector1(error);
}

//***************************************************************************
DoubleDifferenceCarrierPhaseFactorArm::DoubleDifferenceCarrierPhaseFactorArm(
    const Key poseKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam, const Point3& leverArm,
    const SharedNoiseModel& model)
    : Base(model, poseKey, ambRefKey, ambTargetKey),
      dd_{cpRovRefMeters, cpBaseRefMeters, cpRovTargetMeters,
          cpBaseTargetMeters, satRefRov, satTargetRov, satRefBase,
          satTargetBase, basePos},
      lam_(lam),
      arm_(leverArm) {}

//***************************************************************************
DoubleDifferenceCarrierPhaseFactorArm::DoubleDifferenceCarrierPhaseFactorArm(
    const Key poseKey, const Key ambRefKey, const Key ambTargetKey,
    const double cpRovRefMeters, const double cpBaseRefMeters,
    const double cpRovTargetMeters, const double cpBaseTargetMeters,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const double lam, const Point3& leverArm,
    const Pose3& ecef_T_nav, const SharedNoiseModel& model)
    : Base(model, poseKey, ambRefKey, ambTargetKey),
      dd_{cpRovRefMeters, cpBaseRefMeters, cpRovTargetMeters,
          cpBaseTargetMeters, satRefRov, satTargetRov, satRefBase,
          satTargetBase, basePos},
      lam_(lam),
      arm_(leverArm, ecef_T_nav) {}

//***************************************************************************
void DoubleDifferenceCarrierPhaseFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ")
            << "DoubleDifferenceCarrierPhaseFactorArm\n";
  std::cout << "  lam: " << lam_ << "\n";
  Base::print("", keyFormatter);
}

//***************************************************************************
bool DoubleDifferenceCarrierPhaseFactorArm::equals(
    const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && dd_.equals(e->dd_, tol) &&
         std::abs(lam_ - e->lam_) < tol && arm_.equals(e->arm_, tol);
}

//***************************************************************************
Vector1 DoubleDifferenceCarrierPhaseFactorArm::evaluateError(
    const Pose3& pose, const double& ambRef, const double& ambTarget,
    OptionalMatrixType H_pose, OptionalMatrixType HambRef,
    OptionalMatrixType HambTarget) const {
  gnss::LeverArm::PoseFrame frame;
  const Point3 antennaPos =
      arm_.antennaPosition(pose, H_pose ? &frame : nullptr);

  Matrix13 H_antenna;
  const double ddModel =
      dd_.model(antennaPos, H_pose ? &H_antenna : nullptr);
  const double error =
      ddModel + lam_ * (ambRef - ambTarget) - dd_.observed();

  if (H_pose) *H_pose = arm_.antennaPoseJacobian(H_antenna, frame);
  if (HambRef) *HambRef = Matrix{{lam_}};
  if (HambTarget) *HambTarget = Matrix{{-lam_}};

  return Vector1(error);
}

}  // namespace gtsam
