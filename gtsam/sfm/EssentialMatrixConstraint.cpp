/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010-2014, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   EssentialMatrixConstraint.cpp
 *  @author Frank Dellaert
 *  @author Pablo Alcantarilla
 *  @date   Jan 5, 2014
 **/

#include <gtsam/sfm/EssentialMatrixConstraint.h>
//#include <gtsam/linear/GaussianFactor.h>
//#include <gtsam/base/Testable.h>

#include <ostream>

namespace gtsam {

/* ************************************************************************* */
void EssentialMatrixConstraint::print(const std::string& s,
    const KeyFormatter& keyFormatter) const {
  std::cout << s << "EssentialMatrixConstraint(" << keyFormatter(this->key<1>())
      << "," << keyFormatter(this->key<2>()) << ")\n";
  measuredE_.print("  measured: ");
  this->noiseModel_->print("  noise model: ");
}

/* ************************************************************************* */
bool EssentialMatrixConstraint::equals(const NonlinearFactor& expected,
    double tol) const {
  const This *e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol)
      && this->measuredE_.equals(e->measuredE_, tol);
}

/* ************************************************************************* */
Vector5 EssentialMatrixConstraint::evaluateError(const Pose3& p1,
                                                 const Pose3& p2,
                                                 OptionalMatrixType Hp1,
                                                 OptionalMatrixType Hp2) const {
  // Compute the pose of frame 2 relative to frame 1.
  const Pose3 relativePose = p1.between(p2, Hp1, Hp2);
  if (!Hp1 && !Hp2) {
    // Return residual only in local coordinates (no jacobian requested)
    return measuredE_.localCoordinates(
        EssentialMatrix::FromPose3(relativePose));
  }

  // FromPose3 uses the relative rotation and the unit translation direction.
  // Its last two Jacobian rows use the predicted direction's tangent basis.
  Matrix56 D_prediction_relativePose;
  const EssentialMatrix predicted =
      EssentialMatrix::FromPose3(relativePose, D_prediction_relativePose);

  // Compute rotation and direction errors with jacobians in local coordinates
  // error = [rot_error, direction_error]
  Matrix3 D_error_rotation;
  Matrix2 D_error_direction;
  Vector5 error;
  error.head<3>() = measuredE_.rotation().localCoordinates(
      predicted.rotation(), {}, D_error_rotation);
  error.tail<2>() = measuredE_.direction().localCoordinates(
      predicted.direction(), {}, D_error_direction);

  // Differentiate the rotation error (top three rows) and direction error
  // (bottom two rows) with respect to all six relative-pose coordinates.
  Matrix56 D_error_relativePose;
  D_error_relativePose.topRows<3>() =
      D_error_rotation * D_prediction_relativePose.topRows<3>();
  D_error_relativePose.bottomRows<2>() =
      D_error_direction * D_prediction_relativePose.bottomRows<2>();

  // between() stored d(relativePose)/d(p1) in Hp1 and d(relativePose)/d(p2)
  // in Hp2 when requested. Replace each with the derivative the factor needs:
  // d(error)/d(p_i) = d(error)/d(relativePose) * d(relativePose)/d(p_i).
  if (Hp1) *Hp1 = D_error_relativePose * (*Hp1);
  if (Hp2) *Hp2 = D_error_relativePose * (*Hp2);
  return error;
}

} /// namespace gtsam
