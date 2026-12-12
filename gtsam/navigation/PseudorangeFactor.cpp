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

namespace gtsam {

using gnss::C_LIGHT;

namespace {

bool robustEquals(const noiseModel::mEstimator::Base::shared_ptr& lhs,
                  const noiseModel::mEstimator::Base::shared_ptr& rhs,
                  double tol) {
  if (!lhs && !rhs) return true;
  if (!lhs || !rhs) return false;
  return lhs->equals(*rhs, tol);
}

bool measurementsEqual(const std::vector<PseudorangeMeasurement>& lhs,
                       const std::vector<PseudorangeMeasurement>& rhs,
                       double tol) {
  if (lhs.size() != rhs.size()) return false;
  for (size_t i = 0; i < lhs.size(); ++i) {
    if (!lhs[i].equals(rhs[i], tol)) return false;
  }
  return true;
}

Vector evaluatePseudorangeResiduals(
    const Point3& antennaPos, const double receiverClockBias,
    const std::vector<PseudorangeMeasurement>& measurements,
    OptionalMatrixType H_ant, OptionalMatrixType H_clk) {
  const auto numMeas = static_cast<Eigen::Index>(measurements.size());
  Vector errors(numMeas);
  if (H_ant) H_ant->resize(numMeas, 3);
  if (H_clk) H_clk->resize(numMeas, 1);

  Point3 e;
  Matrix13 H_geo;
  for (Eigen::Index i = 0; i < numMeas; ++i) {
    const auto& meas = measurements[static_cast<size_t>(i)];
    const double range = gnss::geodist(meas.satellitePosition, antennaPos, e,
                                       H_ant ? &H_geo : nullptr);
    const double rho =
        range + C_LIGHT * (receiverClockBias - meas.satelliteClockBias);
    errors(i) = rho - meas.measuredPseudorange;
    if (H_ant) H_ant->row(i) = H_geo;
    if (H_clk) (*H_clk)(i, 0) = C_LIGHT;
  }
  return errors;
}

double accumulatePseudorangeError(
    const Point3& antennaPos, const double receiverClockBias,
    const std::vector<PseudorangeMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust) {
  double totalError = 0.0;
  Point3 e;
  for (const auto& meas : measurements) {
    const double range = gnss::geodist(meas.satellitePosition, antennaPos, e);
    const double rho =
        range + C_LIGHT * (receiverClockBias - meas.satelliteClockBias);
    const double whitened = (rho - meas.measuredPseudorange) / meas.sigma;
    if (robust) {
      totalError += robust->loss(-whitened);
    } else {
      totalError += 0.5 * whitened * whitened;
    }
  }
  return totalError;
}

void assemblePseudorangeLinearSystem(
    const Point3& antennaPos, const double receiverClockBias,
    const std::vector<PseudorangeMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust, Matrix& A_pos,
    Matrix& A_clk, Vector& b) {
  const auto numMeas = static_cast<Eigen::Index>(measurements.size());
  A_pos.resize(numMeas, 3);
  A_clk.resize(numMeas, 1);
  b.resize(numMeas);

  Point3 e;
  Matrix13 H_geo;
  for (Eigen::Index i = 0; i < numMeas; ++i) {
    const auto& meas = measurements[static_cast<size_t>(i)];
    const double range =
        gnss::geodist(meas.satellitePosition, antennaPos, e, &H_geo);
    const double rho =
        range + C_LIGHT * (receiverClockBias - meas.satelliteClockBias);
    const double invSigma = 1.0 / meas.sigma;
    const double rhs = -(rho - meas.measuredPseudorange) * invSigma;
    const double weight = robust ? robust->sqrtWeight(rhs) : 1.0;
    const double scale = weight * invSigma;

    A_pos.row(i) = scale * H_geo;
    A_clk(i, 0) = scale * C_LIGHT;
    b(i) = weight * rhs;
  }
}

Matrix36 computeAntennaPoseJacobian(const gnss::LeverArm& arm,
                                    const gnss::LeverArm::PoseFrame& frame) {
  Matrix36 H_ant_pose;
  H_ant_pose.leftCols<3>() = -frame.ecef_R_body * skewSymmetric(arm.b);
  H_ant_pose.rightCols<3>() = frame.ecef_R_body;
  return frame.has_nav ? Matrix36(H_ant_pose * frame.H_compose) : H_ant_pose;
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
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{receiverPositionKey, receiverClockBiasKey}),
      robust_(robust) {}

PseudorangeFactor::PseudorangeFactor(
    const Key receiverPositionKey, const Key receiverClockBiasKey,
    const std::vector<PseudorangeMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{receiverPositionKey, receiverClockBiasKey}),
      measurements_(measurements),
      robust_(robust) {}

PseudorangeFactor::PseudorangeFactor(const Key receiverPositionKey,
                                     const Key receiverClockBiasKey,
                                     const double measuredPseudorange,
                                     const Point3& satellitePosition,
                                     const double satelliteClockBias,
                                     const SharedNoiseModel& model)
    : Base(KeyVector{receiverPositionKey, receiverClockBiasKey}) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredPseudorange, satellitePosition,
                             satelliteClockBias, sigma);
}

void PseudorangeFactor::add(const PseudorangeMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void PseudorangeFactor::add(const double measuredPseudorange,
                            const Point3& satellitePosition,
                            const double satelliteClockBias,
                            const double sigma) {
  measurements_.emplace_back(measuredPseudorange, satellitePosition,
                             satelliteClockBias, sigma);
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
         measurementsEqual(measurements_, e->measurements_, tol) &&
         robustEquals(robust_, e->robust_, tol);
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
  const Point3 receiverPosition = values.at<Point3>(keys_[0]);
  const double receiverClockBias = values.at<double>(keys_[1]);
  return accumulatePseudorangeError(receiverPosition, receiverClockBias,
                                    measurements_, robust_);
}

GaussianFactor::shared_ptr PseudorangeFactor::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  const Point3 receiverPosition = values.at<Point3>(keys_[0]);
  const double receiverClockBias = values.at<double>(keys_[1]);

  Matrix A_pos, A_clk;
  Vector b;
  assemblePseudorangeLinearSystem(receiverPosition, receiverClockBias,
                                  measurements_, robust_, A_pos, A_clk, b);
  return std::make_shared<JacobianFactor>(keys_[0], A_pos, keys_[1], A_clk, b);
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
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, receiverClockBiasKey}),
      arm_(leverArm),
      robust_(robust) {}

PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Point3& leverArm,
    const Pose3& ecef_T_nav,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, receiverClockBiasKey}),
      arm_(leverArm, ecef_T_nav),
      robust_(robust) {}

PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Point3& leverArm,
    const std::vector<PseudorangeMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, receiverClockBiasKey}),
      arm_(leverArm),
      measurements_(measurements),
      robust_(robust) {}

PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey, const Point3& leverArm,
    const Pose3& ecef_T_nav,
    const std::vector<PseudorangeMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, receiverClockBiasKey}),
      arm_(leverArm, ecef_T_nav),
      measurements_(measurements),
      robust_(robust) {}

PseudorangeFactorArm::PseudorangeFactorArm(
    const Key poseKey, const Key receiverClockBiasKey,
    const double measuredPseudorange, const Point3& satellitePosition,
    const Point3& leverArm, const double satelliteClockBias,
    const SharedNoiseModel& model)
    : Base(KeyVector{poseKey, receiverClockBiasKey}), arm_(leverArm) {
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
    : Base(KeyVector{poseKey, receiverClockBiasKey}),
      arm_(leverArm, ecef_T_nav) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredPseudorange, satellitePosition,
                             satelliteClockBias, sigma);
}

void PseudorangeFactorArm::add(const PseudorangeMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void PseudorangeFactorArm::add(const double measuredPseudorange,
                               const Point3& satellitePosition,
                               const double satelliteClockBias,
                               const double sigma) {
  measurements_.emplace_back(measuredPseudorange, satellitePosition,
                             satelliteClockBias, sigma);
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
         measurementsEqual(measurements_, e->measurements_, tol) &&
         robustEquals(robust_, e->robust_, tol);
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
    *H_pose = H_ant * computeAntennaPoseJacobian(arm_, frame);
  }
  return errors;
}

//***************************************************************************
double PseudorangeFactorArm::error(const Values& values) const {
  if (measurements_.empty()) return 0.0;
  const Pose3 pose = values.at<Pose3>(keys_[0]);
  const double receiverClockBias = values.at<double>(keys_[1]);
  const Point3 antennaPos = arm_.antennaPosition(pose);
  return accumulatePseudorangeError(antennaPos, receiverClockBias,
                                    measurements_, robust_);
}

//***************************************************************************
GaussianFactor::shared_ptr PseudorangeFactorArm::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  const Pose3 pose = values.at<Pose3>(keys_[0]);
  const double receiverClockBias = values.at<double>(keys_[1]);

  gnss::LeverArm::PoseFrame frame;
  const Point3 antennaPos = arm_.antennaPosition(pose, &frame);

  Matrix A_ant, A_clk;
  Vector b;
  assemblePseudorangeLinearSystem(antennaPos, receiverClockBias, measurements_,
                                  robust_, A_ant, A_clk, b);
  const Matrix A_pose = A_ant * computeAntennaPoseJacobian(arm_, frame);

  return std::make_shared<JacobianFactor>(keys_[0], A_pose, keys_[1], A_clk, b);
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
DoubleDifferencePseudorangeFactor::DoubleDifferencePseudorangeFactor(
    const Key positionKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const SharedNoiseModel& model)
    : Base(model, positionKey),
      dd_{prRovRef, prBaseRef, prRovTarget, prBaseTarget,
          satRefRov, satTargetRov, satRefBase, satTargetBase, basePos} {}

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
  Matrix13 H_pos;
  const double ddModel = dd_.model(pos, H ? &H_pos : nullptr);
  const double error = ddModel - dd_.observed();
  if (H) *H = H_pos;
  return Vector1(error);
}

//***************************************************************************
DoubleDifferencePseudorangeFactorArm::DoubleDifferencePseudorangeFactorArm(
    const Key poseKey, const double prRovRef, const double prBaseRef,
    const double prRovTarget, const double prBaseTarget,
    const Point3& satRefRov, const Point3& satTargetRov,
    const Point3& satRefBase, const Point3& satTargetBase,
    const Point3& basePos, const Point3& leverArm,
    const SharedNoiseModel& model)
    : Base(model, poseKey),
      dd_{prRovRef, prBaseRef, prRovTarget, prBaseTarget,
          satRefRov, satTargetRov, satRefBase, satTargetBase, basePos},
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
      dd_{prRovRef, prBaseRef, prRovTarget, prBaseTarget,
          satRefRov, satTargetRov, satRefBase, satTargetBase, basePos},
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

  Matrix13 H_antenna;
  const double ddModel =
      dd_.model(antennaPos, H_pose ? &H_antenna : nullptr);
  const double error = ddModel - dd_.observed();

  if (H_pose) *H_pose = arm_.antennaPoseJacobian(H_antenna, frame);
  return Vector1(error);
}

}  // namespace gtsam
