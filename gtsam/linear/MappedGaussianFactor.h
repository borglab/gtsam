/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/linear/GaussianFactor.h>

namespace gtsam::internal {

/// Each row maps outer variable slots to one original tangent vector.
using TangentRows = std::vector<std::vector<std::pair<size_t, Matrix>>>;

/// Transform a matrix-free factor by a block sparse change of coordinates.
GTSAM_EXPORT GaussianFactor::shared_ptr mapOperator(
    const KeyVector& keys, GaussianFactor::shared_ptr factor, TangentRows rows);

}  // namespace gtsam::internal
