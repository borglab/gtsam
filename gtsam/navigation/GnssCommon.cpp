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

#include <cmath>

namespace gtsam {
namespace gnss {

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
  gtsam::print(Vector(b), "lever arm (body frame meters): ");
  if (ecef_T_nav) ecef_T_nav->print("ecef_T_nav: ");
  if (!leverVelocity.isZero(0.0))
    gtsam::print(Vector(leverVelocity), "lever velocity omega x b (m/s): ");
}

//*****************************************************************************
bool LeverArm::equals(const LeverArm& other, double tol) const {
  if (!traits<Point3>::Equals(b, other.b, tol)) return false;
  if (!traits<Vector3>::Equals(leverVelocity, other.leverVelocity, tol))
    return false;
  if (ecef_T_nav.has_value() != other.ecef_T_nav.has_value()) return false;
  if (ecef_T_nav && !ecef_T_nav->equals(*other.ecef_T_nav, tol)) return false;
  return true;
}

}  // namespace gnss
}  // namespace gtsam
