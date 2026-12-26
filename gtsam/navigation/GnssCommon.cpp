/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   GnssCommon.cpp
 *  @brief  Implementation of shared GNSS utilities.
 *  @date   April 16, 2026
 **/

#include "GnssCommon.h"

#include <gtsam/base/Testable.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>
#include <gtsam/nonlinear/internal/SensorMount.h>
#include <gtsam/slam/expressions.h>

#include <cmath>
#include <stdexcept>

namespace gtsam {
namespace gnss {

Vector3 detail::antennaExpression(const ArmStorage<true>& storage,
                                  const Values& values, const KeyVector& keys,
                                  bool velocity, Matrix36* Dpose, Matrix3* Drot,
                                  Matrix3* Doffset) {
  KeyVector inputs{keys.front(), keys.back()};
  if (velocity) inputs.push_back(keys[1]);
  std::vector<Matrix> H;
  const auto result = storage.antenna_.evaluate(
      values, inputs, Doffset ? &H : nullptr, [&]() -> Vector3_ {
        const Pose3_ body(keys.front());
        const Point3_ offset(keys.back());
        const auto& arm = storage.arm_;
        if (velocity) {
          // Range-rate gradients are already in the navigation frame.
          return Vector3_(keys[1]) +
                 rotate(rotation(body),
                        cross(Vector3_(arm.angularVelocity), offset));
        }
        const auto position = transformFrom(body, offset);
        if (arm.ecef_T_nav) {
          return transformFrom(Pose3_(*arm.ecef_T_nav), position);
        }
        return position;
      });
  if (!Doffset) return result;
  if (velocity) {
    *Drot = H[0].leftCols<3>();
  } else {
    *Dpose = H[0];
  }
  *Doffset = H[1];
  return result;
}

Point3 ecefFromLla(double latitudeDeg, double longitudeDeg, double height) {
  constexpr double a = 6378137.0;  // WGS84 semi-major axis (m).
  constexpr double f = 1.0 / 298.257223563;
  constexpr double e2 = f * (2.0 - f);
  const double lat = latitudeDeg * (M_PI / 180.0);
  const double lon = longitudeDeg * (M_PI / 180.0);
  const double sinLat = std::sin(lat);
  const double N = a / std::sqrt(1.0 - e2 * sinLat * sinLat);
  const double r = (N + height) * std::cos(lat);
  return {r * std::cos(lon), r * std::sin(lon),
          (N * (1.0 - e2) + height) * sinLat};
}

Rot3 enuRotationFromEcef(double latitudeDeg, double longitudeDeg) {
  const double lat = latitudeDeg * (M_PI / 180.0);
  const double lon = longitudeDeg * (M_PI / 180.0);
  const double slat = std::sin(lat), clat = std::cos(lat);
  const double slon = std::sin(lon), clon = std::cos(lon);
  return Rot3(-slon, clon, 0.0, -slat * clon, -slat * slon, clat, clat * clon,
              clat * slon, slat);
}

Point3 enuFromEcef(const Point3& ecef, const Point3& origin,
                   const Rot3& enu_R_ecef) {
  return enu_R_ecef.rotate(ecef - origin);
}

Point3 ecefFromEnu(const Point3& enu, const Point3& origin,
                   const Rot3& enu_R_ecef) {
  return origin + enu_R_ecef.unrotate(enu);
}

Matrix enuFromEcef(const Matrix& ecef, const Point3& origin,
                   const Rot3& enu_R_ecef) {
  if (ecef.cols() != 3)
    throw std::invalid_argument("enuFromEcef expects an N x 3 trajectory");
  return (ecef.rowwise() - origin.transpose()) * enu_R_ecef.transpose();
}

Matrix ecefFromEnu(const Matrix& enu, const Point3& origin,
                   const Rot3& enu_R_ecef) {
  if (enu.cols() != 3)
    throw std::invalid_argument("ecefFromEnu expects an N x 3 trajectory");
  return (enu * enu_R_ecef.matrix()).rowwise() + origin.transpose();
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
//*****************************************************************************
double DoubleDifferenceData::model(const Point3& rcv,
                                   OptionalJacobian<1, 3> H_rcv) const {
  const DifferencedPseudorange reference{basePos, satRefBase, satRefRov};
  const DifferencedPseudorange target{basePos, satTargetBase, satTargetRov};
  Matrix13 Href, Htarget;
  const double refRange = reference(rcv, H_rcv ? &Href : nullptr);
  const double targetRange = target(rcv, H_rcv ? &Htarget : nullptr);
  if (H_rcv) *H_rcv = Href - Htarget;
  return refRange - targetRange;
}

//*****************************************************************************
bool DoubleDifferenceData::equals(const DoubleDifferenceData& other,
                                  double tol) const {
  return std::abs(rovRef - other.rovRef) < tol &&
         std::abs(baseRef - other.baseRef) < tol &&
         std::abs(rovTarget - other.rovTarget) < tol &&
         std::abs(baseTarget - other.baseTarget) < tol &&
         traits<Point3>::Equals(satRefRov, other.satRefRov, tol) &&
         traits<Point3>::Equals(satTargetRov, other.satTargetRov, tol) &&
         traits<Point3>::Equals(satRefBase, other.satRefBase, tol) &&
         traits<Point3>::Equals(satTargetBase, other.satTargetBase, tol) &&
         traits<Point3>::Equals(basePos, other.basePos, tol);
}

//*****************************************************************************
Point3 LeverArm::antennaPosition(const Pose3& pose, PoseFrame* frame) const {
  if (!frame) return (*this)(pose);
  frame->has_nav = ecef_T_nav.has_value();
  const Pose3 ecef_T_body = frame->has_nav
                                ? ecef_T_nav->compose(pose, {}, &frame->H_compose)
                                : pose;
  frame->ecef_R_body = ecef_T_body.rotation().matrix();
  return ecef_T_body.transformFrom(b);
}

//*****************************************************************************
Matrix16 LeverArm::antennaPoseJacobian(const Matrix13& H_antenna,
                                      const PoseFrame& frame) const {
  const Matrix13 H_body = H_antenna * frame.ecef_R_body;
  Matrix16 H;
  H << -H_body * skewSymmetric(b), H_body;
  if (frame.has_nav) H = H * frame.H_compose;
  return H;
}
#endif

//*****************************************************************************
void LeverArm::print() const {
  if (offsetKey) {
    std::cout << "lever arm key: " << DefaultKeyFormatter(*offsetKey)
              << std::endl;
  } else {
    gtsam::print(Vector(b), "lever arm (body frame meters): ");
  }
  if (ecef_T_nav) ecef_T_nav->print("ecef_T_nav: ");
  if (!leverVelocity.isZero(0.0))
    gtsam::print(Vector(leverVelocity), "lever velocity omega x b (m/s): ");
}

//*****************************************************************************
bool LeverArm::equals(const LeverArm& other, double tol) const {
  if (offsetKey != other.offsetKey ||
      !traits<Vector3>::Equals(angularVelocity, other.angularVelocity, tol))
    return false;
  if (!traits<Point3>::Equals(b, other.b, tol)) return false;
  if (!traits<Vector3>::Equals(leverVelocity, other.leverVelocity, tol))
    return false;
  if (ecef_T_nav.has_value() != other.ecef_T_nav.has_value()) return false;
  if (ecef_T_nav && !ecef_T_nav->equals(*other.ecef_T_nav, tol)) return false;
  return true;
}

}  // namespace gnss
}  // namespace gtsam
