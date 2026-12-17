/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file MatlabGaussianFactor.h
 * MATLAB dispatch for linear factors returned through GaussianFactor.
 */
#pragma once

#include <gtsam/linear/JacobianFactor.h>

#include <memory>
#include <string>
#include <typeinfo>
#include <utility>

// The generated MEX source includes wrap/matlab.h before this overload.
// FixedJacobianFactor has a distinct C++ type for every set of dimensions.
// Keep registered types (including GaussianConditional) on the normal path.
// An unregistered Jacobian subclass can share its native object through the
// JacobianFactor proxy without copying the matrix or losing virtual dispatch.
inline mxArray* wrap_shared_ptr(std::shared_ptr<gtsam::GaussianFactor> factor,
                                const std::string& matlabName, bool isVirtual) {
  if (const auto* native = factor.get(); isVirtual && native) {
    const mxArray* registry =
        mexGetVariablePtr("global", "gtsamwrap_rttiRegistry");
    if (registry && !mxGetField(registry, 0, typeid(*native).name())) {
      if (auto jacobian =
              std::dynamic_pointer_cast<gtsam::JacobianFactor>(factor)) {
        return wrap_shared_ptr<gtsam::JacobianFactor>(
            std::move(jacobian), "gtsam.JacobianFactor", false);
      }
    }
  }
  return wrap_shared_ptr<gtsam::GaussianFactor>(std::move(factor), matlabName,
                                                isVirtual);
}
