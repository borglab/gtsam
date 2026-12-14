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

#include <array>
#include <stdexcept>
#include <utility>

namespace gtsam {

using gnss::C_LIGHT;

namespace {

double pseudorangeResidual(const PseudorangeMeasurement& meas,
                           const Point3& antennaPos, double clockBias,
                           OptionalJacobian<1, 3> H = {}) {
  Point3 direction;
  const double range =
      gnss::geodist(meas.satellitePosition, antennaPos, direction, H);
  return range + C_LIGHT * (clockBias - meas.satelliteClockBias) -
         meas.measuredPseudorange;
}

GaussianFactor::shared_ptr linearizePseudorange(
    const KeyVector& keys,
    const std::vector<PseudorangeMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust,
    const Point3& antennaPos, double clockBias,
    const Matrix36* Hpose = nullptr) {
  const auto n = static_cast<Eigen::Index>(measurements.size());
  VerticalBlockMatrix Ab{std::array{Hpose ? 6 : 3, 1}, n, true};
  auto position = Ab(0), clock = Ab(1), b = Ab(2);
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto& meas = measurements[i];
    Matrix13 gradient;
    const double residual =
        pseudorangeResidual(meas, antennaPos, clockBias, gradient);
    const double scale = gnss::whitenRow(residual, meas.sigma, robust, b(i, 0));
    gradient *= scale;
    if (Hpose) {
      position.row(i) = gradient * (*Hpose);
    } else {
      position.row(i) = gradient;
    }
    clock(i, 0) = scale * C_LIGHT;
  }
  return std::make_shared<JacobianFactor>(keys, std::move(Ab), nullptr);
}

Vector evaluatePseudorangeResiduals(
    const Point3& antennaPos, const double receiverClockBias,
    const std::vector<PseudorangeMeasurement>& measurements,
    OptionalMatrixType H_ant, OptionalMatrixType H_clk) {
  const auto numMeas = static_cast<Eigen::Index>(measurements.size());
  Vector errors(numMeas);
  if (H_ant) H_ant->resize(numMeas, 3);
  if (H_clk) H_clk->resize(numMeas, 1);

  Matrix13 H_geo;
  for (Eigen::Index i = 0; i < numMeas; ++i) {
    errors(i) =
        pseudorangeResidual(measurements[i], antennaPos, receiverClockBias,
                            H_ant ? &H_geo : nullptr);
    if (H_ant) H_ant->row(i) = H_geo;
    if (H_clk) (*H_clk)(i, 0) = C_LIGHT;
  }
  return errors;
}

}  // namespace

//***************************************************************************
// PseudorangeMeasurement
//***************************************************************************
PseudorangeMeasurement::PseudorangeMeasurement(
    const double measuredPseudorange, const Point3& satellitePosition,
    const double satelliteClockBias, const double sigma)
    : measuredPseudorange(measuredPseudorange),
      satellitePosition(satellitePosition),
      satelliteClockBias(satelliteClockBias),
      sigma(sigma) {
  if (!(sigma > 0.0)) {
    throw std::invalid_argument(
        "PseudorangeMeasurement: sigma must be positive");
  }
}

void PseudorangeMeasurement::print(const std::string& s) const {
  if (!s.empty()) std::cout << s << '\n';
  gtsam::print(measuredPseudorange, "  pseudorange (m): ");
  gtsam::print(Vector(satellitePosition), "  sat position (ECEF meters): ");
  gtsam::print(satelliteClockBias, "  sat clock bias (s): ");
  gtsam::print(sigma, "  sigma (m): ");
}

bool PseudorangeMeasurement::equals(const PseudorangeMeasurement& other,
                                    double tol) const {
  return traits<double>::Equals(measuredPseudorange, other.measuredPseudorange,
                                tol) &&
         traits<Point3>::Equals(satellitePosition, other.satellitePosition,
                                tol) &&
         traits<double>::Equals(satelliteClockBias, other.satelliteClockBias,
                                tol) &&
         traits<double>::Equals(sigma, other.sigma, tol);
}

//***************************************************************************
// PseudorangeFactor
//***************************************************************************
PseudorangeFactor::PseudorangeFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    std::vector<PseudorangeMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{receiverPositionKey, receiverClockBiasKey}),
      measurements_(std::move(measurements)),
      robust_(robust) {}

PseudorangeFactor::PseudorangeFactor(const Key receiverPositionKey,
                                     const Key receiverClockBiasKey,
                                     const double measuredPseudorange,
                                     const Point3& satellitePosition,
                                     const double satelliteClockBias,
                                     const SharedNoiseModel& model)
    : PseudorangeFactor(receiverPositionKey, receiverClockBiasKey) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredPseudorange, satellitePosition,
                             satelliteClockBias, sigma);
}

void PseudorangeFactor::add(const PseudorangeMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void PseudorangeFactor::print(const std::string& s,
                              const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  std::cout << "  measurements: " << measurements_.size() << '\n';
  for (const auto& meas : measurements_) {
    meas.print();
  }
  if (robust_) robust_->print("  robust: ");
}

bool PseudorangeFactor::equals(const NonlinearFactor& expected,
                               double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         gnss::measurementsEqual(measurements_, e->measurements_, tol) &&
         gnss::robustEquals(robust_, e->robust_, tol);
}

Vector PseudorangeFactor::evaluateError(
    const Point3& receiverPosition, const double& receiverClockBias,
    OptionalMatrixType HreceiverPos,
    OptionalMatrixType HreceiverClockBias) const {
  return evaluatePseudorangeResiduals(receiverPosition, receiverClockBias,
                                      measurements_, HreceiverPos,
                                      HreceiverClockBias);
}

double PseudorangeFactor::error(const Values& values) const {
  if (measurements_.empty()) return 0.0;
  const auto& antennaPos = values.at<Point3>(keys_[0]);
  const double clockBias = values.at<double>(keys_[1]);
  return gnss::batchedError(measurements_, robust_, [&](const auto& meas) {
    return pseudorangeResidual(meas, antennaPos, clockBias);
  });
}

GaussianFactor::shared_ptr PseudorangeFactor::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  return linearizePseudorange(keys_, measurements_, robust_,
                              values.at<Point3>(keys_[0]),
                              values.at<double>(keys_[1]));
}

//***************************************************************************
UndifferencedPseudorangeFactor::UndifferencedPseudorangeFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const double tropoWetMapping, const double ionoCoefficient,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model, receiverPositionKey, receiverClockBiasKey, tropoZenithWetKey,
           slantIonoKey),
      PseudorangeBase{measuredPseudorange, satellitePosition,
                      satelliteClockBias},
      tropoMap_(tropoWetMapping),
      ionoCoeff_(ionoCoefficient) {}

//***************************************************************************
void UndifferencedPseudorangeFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(measurement_, "pseudorange (m): ");
  gtsam::print(Vector(satPos_), "sat position (ECEF meters): ");
  gtsam::print(satClkBias_, "sat clock bias (s): ");
  gtsam::print(tropoMap_, "tropo wet mapping: ");
  gtsam::print(ionoCoeff_, "iono coefficient: ");
}

//***************************************************************************
bool UndifferencedPseudorangeFactor::equals(const NonlinearFactor& expected,
                                         double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<double>::Equals(measurement_, e->measurement_, tol) &&
         traits<Point3>::Equals(satPos_, e->satPos_, tol) &&
         traits<double>::Equals(satClkBias_, e->satClkBias_, tol) &&
         traits<double>::Equals(tropoMap_, e->tropoMap_, tol) &&
         traits<double>::Equals(ionoCoeff_, e->ionoCoeff_, tol);
}

//***************************************************************************
Vector UndifferencedPseudorangeFactor::evaluateError(
    const Point3& receiverPosition, const double& receiverClockBias,
    const double& tropoZenithWet, const double& slantIono,
    OptionalMatrixType HreceiverPos, OptionalMatrixType HreceiverClockBias,
    OptionalMatrixType HtropoZenithWet, OptionalMatrixType HslantIono) const {
  // Undifferenced PPP pseudorange model:
  //   rho = geodist(sat, rcv) + c*(dt_u - dt_s) + m_w*ZTD + mu_f*I_slant
  Point3 e;
  Matrix13 H_geo;
  const double range = gnss::geodist(satPos_, receiverPosition, e,
                                     HreceiverPos ? &H_geo : nullptr);
  const double rho = range + C_LIGHT * (receiverClockBias - satClkBias_) +
                     tropoMap_ * tropoZenithWet + ionoCoeff_ * slantIono;
  const double error = rho - measurement_;

  if (HreceiverPos) *HreceiverPos = H_geo;
  if (HreceiverClockBias) *HreceiverClockBias = I_1x1 * C_LIGHT;
  if (HtropoZenithWet) *HtropoZenithWet = I_1x1 * tropoMap_;
  if (HslantIono) *HslantIono = I_1x1 * ionoCoeff_;

  return Vector1(error);
}

//***************************************************************************
// PseudorangeFactorArm
//***************************************************************************
PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Point3& leverArm,
    std::vector<PseudorangeMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, receiverClockBiasKey}),
      arm_(leverArm),
      measurements_(std::move(measurements)),
      robust_(robust) {}

PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Point3& leverArm,
    const Pose3& ecef_T_nav, std::vector<PseudorangeMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, receiverClockBiasKey}),
      arm_(leverArm, ecef_T_nav),
      measurements_(std::move(measurements)),
      robust_(robust) {}

PseudorangeFactorArm::PseudorangeFactorArm(const Key poseKey,
                                           const Key receiverClockBiasKey,
                                           const double measuredPseudorange,
                                           const Point3& satellitePosition,
                                           const Point3& leverArm,
                                           const double satelliteClockBias,
                                           const SharedNoiseModel& model)
    : PseudorangeFactorArm(poseKey, receiverClockBiasKey, leverArm) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredPseudorange, satellitePosition,
                             satelliteClockBias, sigma);
}

PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : PseudorangeFactorArm(poseKey, receiverClockBiasKey, leverArm,
                           ecef_T_nav) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredPseudorange, satellitePosition,
                             satelliteClockBias, sigma);
}

void PseudorangeFactorArm::add(const PseudorangeMeasurement& measurement) {
  measurements_.push_back(measurement);
}

//***************************************************************************
UndifferencedPseudorangeFactorArm::UndifferencedPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, const double tropoWetMapping,
    const double ionoCoefficient, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model, poseKey, receiverClockBiasKey, tropoZenithWetKey,
           slantIonoKey),
      PseudorangeBase{measuredPseudorange, satellitePosition,
                      satelliteClockBias},
      arm_(leverArm),
      tropoMap_(tropoWetMapping),
      ionoCoeff_(ionoCoefficient) {}

//***************************************************************************
UndifferencedPseudorangeFactorArm::UndifferencedPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key tropoZenithWetKey, const Key slantIonoKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const double tropoWetMapping, const double ionoCoefficient,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model, poseKey, receiverClockBiasKey, tropoZenithWetKey,
           slantIonoKey),
      PseudorangeBase{measuredPseudorange, satellitePosition,
                      satelliteClockBias},
      arm_(leverArm, ecef_T_nav),
      tropoMap_(tropoWetMapping),
      ionoCoeff_(ionoCoefficient) {}

//***************************************************************************
void UndifferencedPseudorangeFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(measurement_, "pseudorange (m): ");
  gtsam::print(Vector(satPos_), "sat position (ECEF meters): ");
  gtsam::print(satClkBias_, "sat clock bias (s): ");
  gtsam::print(Vector(arm_.b), "lever arm (body frame meters): ");
  gtsam::print(tropoMap_, "tropo wet mapping: ");
  gtsam::print(ionoCoeff_, "iono coefficient: ");
  if (arm_.ecef_T_nav) {
    arm_.ecef_T_nav->print("ecef_T_nav: ");
  }
}

//***************************************************************************
bool UndifferencedPseudorangeFactorArm::equals(const NonlinearFactor& expected,
                                            double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<double>::Equals(measurement_, e->measurement_, tol) &&
         traits<Point3>::Equals(satPos_, e->satPos_, tol) &&
         traits<double>::Equals(satClkBias_, e->satClkBias_, tol) &&
         arm_.equals(e->arm_, tol) &&
         traits<double>::Equals(tropoMap_, e->tropoMap_, tol) &&
         traits<double>::Equals(ionoCoeff_, e->ionoCoeff_, tol);
}

//***************************************************************************
Vector UndifferencedPseudorangeFactorArm::evaluateError(
    const Pose3& pose, const double& receiverClockBias,
    const double& tropoZenithWet, const double& slantIono,
    OptionalMatrixType H_pose, OptionalMatrixType HreceiverClockBias,
    OptionalMatrixType HtropoZenithWet, OptionalMatrixType HslantIono) const {
  gnss::LeverArm::PoseFrame frame;
  const Point3 antennaPos =
      arm_.antennaPosition(pose, H_pose ? &frame : nullptr);

  Point3 e;
  Matrix13 H_antenna;
  const double range =
      gnss::geodist(satPos_, antennaPos, e, H_pose ? &H_antenna : nullptr);
  const double rho = range + C_LIGHT * (receiverClockBias - satClkBias_) +
                     tropoMap_ * tropoZenithWet + ionoCoeff_ * slantIono;
  const double error = rho - measurement_;

  if (H_pose) *H_pose = arm_.antennaPoseJacobian(H_antenna, frame);
  if (HreceiverClockBias) *HreceiverClockBias = I_1x1 * C_LIGHT;
  if (HtropoZenithWet) *HtropoZenithWet = I_1x1 * tropoMap_;
  if (HslantIono) *HslantIono = I_1x1 * ionoCoeff_;

  return Vector1(error);
}

//***************************************************************************
void PseudorangeFactorArm::print(const std::string& s,
                                 const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  std::cout << "  measurements: " << measurements_.size() << '\n';
  for (const auto& meas : measurements_) {
    meas.print();
  }
  gtsam::print(Vector(arm_.b), "lever arm (body frame meters): ");
  if (arm_.ecef_T_nav) {
    arm_.ecef_T_nav->print("ecef_T_nav: ");
  }
  if (robust_) robust_->print("  robust: ");
}

//***************************************************************************
bool PseudorangeFactorArm::equals(const NonlinearFactor& expected,
                                  double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && arm_.equals(e->arm_, tol) &&
         gnss::measurementsEqual(measurements_, e->measurements_, tol) &&
         gnss::robustEquals(robust_, e->robust_, tol);
}

//***************************************************************************
Vector PseudorangeFactorArm::evaluateError(
    const Pose3& pose, const double& receiverClockBias,
    OptionalMatrixType H_pose, OptionalMatrixType HreceiverClockBias) const {
  gnss::LeverArm::PoseFrame frame;
  const Point3 antennaPos =
      arm_.antennaPosition(pose, H_pose ? &frame : nullptr);

  Matrix H_ant;
  const Vector errors = evaluatePseudorangeResiduals(
      antennaPos, receiverClockBias, measurements_, H_pose ? &H_ant : nullptr,
      HreceiverClockBias);

  if (H_pose) {
    *H_pose = H_ant * arm_.antennaPoseJacobian(frame);
  }
  return errors;
}

//***************************************************************************
double PseudorangeFactorArm::error(const Values& values) const {
  if (measurements_.empty()) return 0.0;
  const Point3 antennaPos = arm_.antennaPosition(values.at<Pose3>(keys_[0]));
  const double clockBias = values.at<double>(keys_[1]);
  return gnss::batchedError(measurements_, robust_, [&](const auto& meas) {
    return pseudorangeResidual(meas, antennaPos, clockBias);
  });
}

//***************************************************************************
GaussianFactor::shared_ptr PseudorangeFactorArm::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  gnss::LeverArm::PoseFrame frame;
  const Point3 antennaPos =
      arm_.antennaPosition(values.at<Pose3>(keys_[0]), &frame);

  const Matrix36 Hpose = arm_.antennaPoseJacobian(frame);
  return linearizePseudorange(keys_, measurements_, robust_, antennaPos,
                              values.at<double>(keys_[1]), &Hpose);
}

//***************************************************************************
DifferentialPseudorangeFactor::DifferentialPseudorangeFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const Key differentialCorrectionKey, const double measuredPseudorange,
    const Point3& satellitePosition, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model, receiverPositionKey, receiverClockBiasKey,
           differentialCorrectionKey),
      PseudorangeBase{measuredPseudorange, satellitePosition,
                      satelliteClockBias} {}

//***************************************************************************
void DifferentialPseudorangeFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(measurement_, "pseudorange (m): ");
  gtsam::print(Vector(satPos_), "sat position (ECEF meters): ");
  gtsam::print(satClkBias_, "sat clock bias (s): ");
}

//***************************************************************************
bool DifferentialPseudorangeFactor::equals(const NonlinearFactor& expected,
                                           double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<double>::Equals(measurement_, e->measurement_, tol) &&
         traits<Point3>::Equals(satPos_, e->satPos_, tol) &&
         traits<double>::Equals(satClkBias_, e->satClkBias_, tol);
}

//***************************************************************************
Vector1 DifferentialPseudorangeFactor::evaluateError(
    const Point3& receiverPosition, const double& receiverClock_bias,
    const double& differentialCorrection, OptionalMatrixType HreceiverPos,
    OptionalMatrixType HreceiverClockBias,
    OptionalMatrixType HdifferentialCorrection) const {
  // Sagnac-corrected geodist keeps the geometry consistent with the DD factors.
  Point3 e;
  Matrix13 H_geo;
  const double range =
      gnss::geodist(satPos_, receiverPosition, e, HreceiverPos ? &H_geo : nullptr);
  const double rho = range + C_LIGHT * (receiverClock_bias - satClkBias_);
  const double error = rho - measurement_ - differentialCorrection;

  if (HreceiverPos) {
    *HreceiverPos = H_geo;
  }

  if (HreceiverClockBias) {
    *HreceiverClockBias = I_1x1 * C_LIGHT;
  }

  if (HdifferentialCorrection) {
    *HdifferentialCorrection = -I_1x1;
  }

  return Vector1(error);
}

//***************************************************************************
DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key differentialCorrectionKey, const double measuredPseudorange,
    const Point3& satellitePosition, const Point3& leverArm,
    const double satelliteClockBias, const SharedNoiseModel& model)
    : Base(model, poseKey, receiverClockBiasKey, differentialCorrectionKey),
      PseudorangeBase{measuredPseudorange, satellitePosition,
                      satelliteClockBias},
      arm_(leverArm) {}

//***************************************************************************
DifferentialPseudorangeFactorArm::DifferentialPseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const Key differentialCorrectionKey, const double measuredPseudorange,
    const Point3& satellitePosition, const Point3& leverArm,
    const Pose3& ecef_T_nav, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(model, poseKey, receiverClockBiasKey, differentialCorrectionKey),
      PseudorangeBase{measuredPseudorange, satellitePosition,
                      satelliteClockBias},
      arm_(leverArm, ecef_T_nav) {}

//***************************************************************************
void DifferentialPseudorangeFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(measurement_, "pseudorange (m): ");
  gtsam::print(Vector(satPos_), "sat position (ECEF meters): ");
  gtsam::print(satClkBias_, "sat clock bias (s): ");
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
         traits<double>::Equals(measurement_, e->measurement_, tol) &&
         traits<Point3>::Equals(satPos_, e->satPos_, tol) &&
         traits<double>::Equals(satClkBias_, e->satClkBias_, tol) &&
         arm_.equals(e->arm_, tol);
}

//***************************************************************************
Vector1 DifferentialPseudorangeFactorArm::evaluateError(
    const Pose3& pose, const double& receiverClockBias,
    const double& differentialCorrection, OptionalMatrixType H_pose,
    OptionalMatrixType HreceiverClockBias,
    OptionalMatrixType HdifferentialCorrection) const {
  gnss::LeverArm::PoseFrame frame;
  const Point3 antennaPos =
      arm_.antennaPosition(pose, H_pose ? &frame : nullptr);

  // Sagnac-corrected geodist keeps the geometry consistent with the DD factors.
  Point3 e;
  Matrix13 H_antenna;
  const double range =
      gnss::geodist(satPos_, antennaPos, e, H_pose ? &H_antenna : nullptr);
  const double rho = range + C_LIGHT * (receiverClockBias - satClkBias_);
  const double error = rho - measurement_ - differentialCorrection;

  if (H_pose) {
    *H_pose = arm_.antennaPoseJacobian(H_antenna, frame);
  }

  if (HreceiverClockBias) {
    *HreceiverClockBias = I_1x1 * C_LIGHT;
  }

  if (HdifferentialCorrection) {
    *HdifferentialCorrection = -I_1x1;
  }

  return Vector1(error);
}

//***************************************************************************
// SingleDifferencePseudorangeMeasurement
//***************************************************************************
SingleDifferencePseudorangeMeasurement::SingleDifferencePseudorangeMeasurement(
    double prRov, double prBase, const Point3& satRov, const Point3& satBase,
    double sigma)
    : pseudorange(prRov - prBase),
      satRov(satRov),
      satBase(satBase),
      sigma(sigma) {
  if (!std::isfinite(sigma) || sigma < 0.0) {
    throw std::invalid_argument(
        "Single-difference sigma must be finite and nonnegative");
  }
}

void SingleDifferencePseudorangeMeasurement::print(const std::string& s) const {
  std::cout << s << "SingleDifferencePseudorangeMeasurement(" << pseudorange
            << " m, sigma=" << sigma << " m)\n";
}

bool SingleDifferencePseudorangeMeasurement::equals(
    const SingleDifferencePseudorangeMeasurement& other, double tol) const {
  return traits<double>::Equals(pseudorange, other.pseudorange, tol) &&
         traits<Point3>::Equals(satRov, other.satRov, tol) &&
         traits<Point3>::Equals(satBase, other.satBase, tol) &&
         traits<double>::Equals(sigma, other.sigma, tol);
}

//***************************************************************************
// DoubleDifferencePseudoranges
//***************************************************************************
namespace gnss {

DoubleDifferencePseudoranges::DoubleDifferencePseudoranges(
    const Point3& basePos,
    const SingleDifferencePseudorangeMeasurement& reference,
    const std::vector<SingleDifferencePseudorangeMeasurement>& targets)
    : basePos_(basePos) {
  satellites_.reserve(1 + targets.size());
  append(reference);
  for (const auto& target : targets) append(target);
}

void DoubleDifferencePseudoranges::append(
    const SingleDifferencePseudorangeMeasurement& measurement) {
  const double sigma = measurement.sigma;
  if (!std::isfinite(sigma) || sigma < 0 ||
      (sigma == 0 && !satellites_.empty())) {
    throw std::invalid_argument(
        "DD sigmas must be finite and positive except for a fixed reference");
  }
  Point3 direction;
  const double range = geodist(measurement.satBase, basePos_, direction);
  satellites_.push_back(
      {measurement.satRov, range, measurement.pseudorange, sigma});
}

SharedNoiseModel DoubleDifferencePseudoranges::makeNoiseModel(
    const noiseModel::mEstimator::Base::shared_ptr& robust) const {
  if (satellites_.empty()) {
    throw std::logic_error("Missing DD reference satellite");
  }
  const auto n = static_cast<Eigen::Index>(satellites_.size() - 1);
  Vector sigmas(n);
  for (Eigen::Index i = 0; i < n; ++i) sigmas(i) = satellites_[i + 1].sigma;
  const double refSigma = satellites_.front().sigma;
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

void DoubleDifferencePseudoranges::add(
    const SingleDifferencePseudorangeMeasurement& target,
    SharedNoiseModel& model) {
  if (satellites_.empty()) {
    throw std::logic_error("A DD target requires a reference satellite");
  }
  noiseModel::mEstimator::Base::shared_ptr robust;
  const bool extendScalar =
      satellites_.size() == 2 && satellites_.front().sigma == 0.0;
  double sigma = 1.0;
  if (extendScalar) {
    // A scalar constructor stores its original 1-D noise model verbatim.
    extractScalarNoiseModel(model, sigma, robust);
    if (!(sigma > 0.0) || !std::isfinite(sigma)) {
      throw std::invalid_argument("Cannot extend a constrained DD observation");
    }
  } else if (const auto wrapper =
                 std::dynamic_pointer_cast<noiseModel::Robust>(model)) {
    robust = wrapper->robust();
  }
  append(target);
  if (extendScalar) satellites_[1].sigma = sigma;
  model = makeNoiseModel(robust);
}

Vector DoubleDifferencePseudoranges::evaluate(const Point3& antenna,
                                              OptionalMatrixType H,
                                              const Matrix36* Hpose) const {
  const auto n = static_cast<Eigen::Index>(satellites_.size()) - 1;
  if (n < 0) throw std::logic_error("Missing DD reference satellite");
  Vector errors(n);
  if (H) H->resize(n, Hpose ? 6 : 3);
  if (n == 0) return errors;

  Point3 direction;
  Matrix13 Href, Htarget;
  const auto& ref = satellites_.front();
  const double refRange =
      geodist(ref.satRov, antenna, direction, H ? &Href : nullptr) -
      ref.baseRange;
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto& target = satellites_[i + 1];
    const double targetRange =
        geodist(target.satRov, antenna, direction, H ? &Htarget : nullptr) -
        target.baseRange;
    errors(i) =
        (refRange - targetRange) - (ref.pseudorange - target.pseudorange);
    if (H) {
      if (Hpose) {
        H->row(i) = (Href - Htarget) * (*Hpose);
      } else {
        H->row(i) = Href - Htarget;
      }
    }
  }
  return errors;
}

bool DoubleDifferencePseudoranges::equals(
    const DoubleDifferencePseudoranges& other, double tol) const {
  if (!traits<Point3>::Equals(basePos_, other.basePos_, tol) ||
      satellites_.size() != other.satellites_.size()) {
    return false;
  }
  for (size_t i = 0; i < satellites_.size(); ++i) {
    const auto& a = satellites_[i];
    const auto& b = other.satellites_[i];
    if (!traits<Point3>::Equals(a.satRov, b.satRov, tol) ||
        !traits<double>::Equals(a.baseRange, b.baseRange, tol) ||
        !traits<double>::Equals(a.pseudorange, b.pseudorange, tol) ||
        (i == 0 && !traits<double>::Equals(a.sigma, b.sigma, tol))) {
      return false;
    }
  }
  return true;
}

}  // namespace gnss

//***************************************************************************
DoubleDifferencePseudorangeFactor::DoubleDifferencePseudorangeFactor(
    Key positionKey, const Point3& basePos,
    const SingleDifferencePseudorangeMeasurement& reference,
    const std::vector<SingleDifferencePseudorangeMeasurement>& targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(nullptr, positionKey), dd_(basePos, reference, targets) {
  noiseModel_ = dd_.makeNoiseModel(robust);
}

DoubleDifferencePseudorangeFactor::DoubleDifferencePseudorangeFactor(
    const Key positionKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const SharedNoiseModel& model)
    : Base(model, positionKey),
      dd_(basePos, {prRovRef, prBaseRef, satRefRov, satRefBase, 0.0},
          {{prRovTarget, prBaseTarget, satTargetRov, satTargetBase}}) {}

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
  return e != nullptr && Base::equals(*e, tol) && dd_.equals(e->dd_, tol);
}

//***************************************************************************
Vector DoubleDifferencePseudorangeFactor::evaluateError(
    const Point3& pos, OptionalMatrixType H) const {
  return dd_.evaluate(pos, H);
}

//***************************************************************************
DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    Key poseKey, const Point3& basePos, const Point3& leverArm,
    const SingleDifferencePseudorangeMeasurement& reference,
    const std::vector<SingleDifferencePseudorangeMeasurement>& targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(nullptr, poseKey), dd_(basePos, reference, targets), arm_(leverArm) {
  noiseModel_ = dd_.makeNoiseModel(robust);
}

DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    Key poseKey, const Point3& basePos, const Point3& leverArm,
    const Pose3& ecef_T_nav,
    const SingleDifferencePseudorangeMeasurement& reference,
    const std::vector<SingleDifferencePseudorangeMeasurement>& targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : DoubleDifferencePseudorangeFactorArm(poseKey, basePos, leverArm,
                                           reference, targets, robust) {
  arm_.ecef_T_nav = ecef_T_nav;
}

DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    const Key poseKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const Point3& leverArm,
    const SharedNoiseModel& model)
    : Base(model, poseKey),
      dd_(basePos, {prRovRef, prBaseRef, satRefRov, satRefBase, 0.0},
          {{prRovTarget, prBaseTarget, satTargetRov, satTargetBase}}),
      arm_(leverArm) {}

//***************************************************************************
DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    const Key poseKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const Point3& leverArm, const Pose3& ecef_T_nav,
    const SharedNoiseModel& model)
    : Base(model, poseKey),
      dd_(basePos, {prRovRef, prBaseRef, satRefRov, satRefBase, 0.0},
          {{prRovTarget, prBaseTarget, satTargetRov, satTargetBase}}),
      arm_(leverArm, ecef_T_nav) {}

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
  return e != nullptr && Base::equals(*e, tol) && dd_.equals(e->dd_, tol) &&
         arm_.equals(e->arm_, tol);
}

//***************************************************************************
Vector DoubleDifferencePseudorangeFactorArm::evaluateError(
    const Pose3& pose, OptionalMatrixType H_pose) const {
  gnss::LeverArm::PoseFrame frame;
  const Point3 antennaPos =
      arm_.antennaPosition(pose, H_pose ? &frame : nullptr);

  if (!H_pose) return dd_.evaluate(antennaPos, nullptr);
  const Matrix36 Hpose = arm_.antennaPoseJacobian(frame);
  return dd_.evaluate(antennaPos, H_pose, &Hpose);
}

}  // namespace gtsam
