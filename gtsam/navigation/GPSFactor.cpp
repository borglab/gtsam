/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   GPSFactor.cpp
 *  @author Frank Dellaert
 *  @brief  Implementation file for GPS factor
 *  @date   January 28, 2014
 **/

#include "GPSFactor.h"

#include <gtsam/navigation/expressions.h>
#include <gtsam/nonlinear/internal/SensorMount.h>

#include <stdexcept>

using namespace std;

namespace gtsam {

//***************************************************************************
void GPSFactor::print(const string& s, const KeyFormatter& keyFormatter) const {
  cout << (s.empty() ? "" : s + " ") << "GPSFactor on " << keyFormatter(key())
       << "\n";
  cout << "  GPS measurement: " << nT_ << "\n";
  noiseModel_->print("  noise model: ");
}

//***************************************************************************
bool GPSFactor::equals(const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && traits<Point3>::Equals(nT_, e->nT_, tol);
}

//***************************************************************************
Vector GPSFactor::evaluateError(const Pose3& nTb,
    OptionalMatrixType H) const {
  return nTb.translation(H) -nT_;
}

//***************************************************************************
pair<Pose3, Vector3> GPSFactor::EstimateState(double t1, const Point3& NED1,
    double t2, const Point3& NED2, double timestamp) {
  // Estimate initial velocity as difference in NED frame
  double dt = t2 - t1;
  if (dt == 0.0) {
    throw std::invalid_argument(
        "GPSFactor::EstimateState: t2 - t1 is zero; cannot estimate "
        "velocity by dividing by dt.");
  }
  Point3 nV = (NED2 - NED1) / dt;

  // Estimate initial position as linear interpolation
  Point3 nT = NED1 + nV * (timestamp - t1);

  // Estimate Rotation
  double yaw = atan2(nV.y(), nV.x());
  Rot3 nRy = Rot3::Yaw(yaw); // yaw frame
  Point3 yV = nRy.inverse() * nV; // velocity in yaw frame
  double pitch = -atan2(yV.z(), yV.x()), roll = 0;
  Rot3 nRb = Rot3::Ypr(yaw, pitch, roll);

  // Construct initial pose
  Pose3 nTb(nRb, nT); // nTb

  return make_pair(nTb, nV);
}

//***************************************************************************
void GPSFactorArm::print(const string& s, const KeyFormatter& keyFormatter) const {
  cout << s << "GPSFactorArm on " << keyFormatter(key()) << "\n";
  cout << "  GPS measurement: " << nT_.transpose() << "\n";
  cout << "  Lever arm: " << bL_.transpose() << "\n";
  noiseModel_->print("  noise model: ");
}

//***************************************************************************
bool GPSFactorArm::equals(const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<Point3>::Equals(nT_, e->nT_, tol) &&
         traits<Point3>::Equals(bL_, e->bL_, tol);
}

//***************************************************************************
namespace {
template <class State>
Vector3 antennaError(const State& state, const Point3& arm,
                     const Point3& measurement, OptionalMatrixType H,
                     OptionalMatrixType Harm) {
  const Matrix3 R = state.rotation().matrix();
  if (H) {
    H->setZero(3, traits<State>::dimension);
    H->leftCols<3>() = -R * skewSymmetric(arm);
    H->middleCols<3>(3) = R;
  }
  if (Harm) *Harm = R;
  if constexpr (std::is_same_v<State, Pose3>) {
    return state.translation() + R * arm - measurement;
  } else {
    return state.position() + R * arm - measurement;
  }
}
}  // namespace

Vector GPSFactorArm::unwhitenedError(const Values& values,
                                     OptionalMatrixVecType H) const {
  if (size() == 1) return Base::unwhitenedError(values, H);
  return antenna_.evaluate(values, keys_, H, [&]() {
    return transformFrom(Pose3_(keys_[0]), Point3_(keys_[1]));
  }) - nT_;
}

Vector GPSFactorArm::evaluateError(const Pose3& nTb,
                                   OptionalMatrixType H) const {
  if (size() != 1)
    throw std::logic_error("Use unwhitenedError(Values) for a keyed arm");
  return antennaError(nTb, bL_, nT_, H, nullptr);
}

//***************************************************************************
void GPSFactorArmCalib::print(const string& s, const KeyFormatter& keyFormatter) const {
  cout << s << "GPSFactorArmCalib on " << keyFormatter(key()) << "\n";
  cout << "  GPS measurement: " << nT_.transpose() << "\n";
  noiseModel_->print("  noise model: ");
}

//***************************************************************************
bool GPSFactorArmCalib::equals(const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<Point3>::Equals(nT_, e->nT_, tol);
}

//***************************************************************************
Vector3 GPSFactorArmCalib::evaluateError(const Pose3& nTb, const Point3& bL,
                                         OptionalMatrixType H1,
                                         OptionalMatrixType H2) const {
  return antennaError(nTb, bL, nT_, H1, H2);
}

//***************************************************************************
void GPSFactor2::print(const string& s, const KeyFormatter& keyFormatter) const {
  cout << s << "GPSFactor2 on " << keyFormatter(key()) << "\n";
  cout << "  GPS measurement: " << nT_.transpose() << endl;
  noiseModel_->print("  noise model: ");
}

//***************************************************************************
bool GPSFactor2::equals(const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<Point3>::Equals(nT_, e->nT_, tol);
}

//***************************************************************************
Vector GPSFactor2::evaluateError(const NavState& nTb,
    OptionalMatrixType H) const {
  return nTb.position(H) -nT_;
}

//***************************************************************************
void GPSFactor2Arm::print(const string& s, const KeyFormatter& keyFormatter) const {
  cout << s << "GPSFactor2Arm on " << keyFormatter(key()) << "\n";
  cout << "  GPS measurement: " << nT_.transpose() << "\n";
  cout << "  Lever arm: " << bL_.transpose() << "\n";
  noiseModel_->print("  noise model: ");
}

//***************************************************************************
bool GPSFactor2Arm::equals(const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<Point3>::Equals(nT_, e->nT_, tol) &&
         traits<Point3>::Equals(bL_, e->bL_, tol);
}

//***************************************************************************
Vector GPSFactor2Arm::unwhitenedError(const Values& values,
                                      OptionalMatrixVecType H) const {
  if (size() == 1) return Base::unwhitenedError(values, H);
  return antenna_.evaluate(values, keys_, H, [&]() {
    const NavState_ state(keys_[0]);
    return position(state) + rotate(attitude(state), Point3_(keys_[1]));
  }) - nT_;
}

Vector GPSFactor2Arm::evaluateError(const NavState& nTb,
                                    OptionalMatrixType H) const {
  if (size() != 1)
    throw std::logic_error("Use unwhitenedError(Values) for a keyed arm");
  return antennaError(nTb, bL_, nT_, H, nullptr);
}

//***************************************************************************
void GPSFactor2ArmCalib::print(const string& s, const KeyFormatter& keyFormatter) const {
  cout << s << "GPSFactor2ArmCalib on " << keyFormatter(key()) << "\n";
  cout << "  GPS measurement: " << nT_.transpose() << "\n";
  noiseModel_->print("  noise model: ");
}

//***************************************************************************
bool GPSFactor2ArmCalib::equals(const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<Point3>::Equals(nT_, e->nT_, tol);
}

//***************************************************************************
Vector3 GPSFactor2ArmCalib::evaluateError(const NavState& nTb,
                                          const Point3& bL,
                                          OptionalMatrixType H1,
                                          OptionalMatrixType H2) const {
  return antennaError(nTb, bL, nT_, H1, H2);
}

}/// namespace gtsam
