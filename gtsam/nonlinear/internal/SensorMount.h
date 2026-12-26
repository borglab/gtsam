/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>

namespace gtsam::internal {

/// Evaluate a sensor model and split its right-local pose Jacobian between
/// the body and the mounting transform. The latter block is identity before
/// chaining through the sensor model.
template <class Pose, class Predict>
auto mountedError(const Pose& body, const Pose* mount, OptionalMatrixType Hbody,
                  OptionalMatrixType Hmount, Predict predict) {
  if (!mount) return predict(body, Hbody);
  Matrix Dbody;
  const Pose sensor = body.compose(*mount, Hbody ? &Dbody : nullptr);
  auto error = predict(sensor, Hbody);
  if (Hmount) *Hmount = *Hbody;
  if (Hbody) *Hbody *= Dbody;
  return error;
}

}  // namespace gtsam::internal
