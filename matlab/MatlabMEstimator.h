/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file MatlabMEstimator.h
 * MATLAB representation of optional robust estimators.
 */
#pragma once

#include <gtsam/linear/LossFunctions.h>

#include <memory>
#include <string>
#include <utility>

// The virtual proxy looks up typeid(*estimator), which requires a non-null
// pointer. Use MATLAB's empty array when the factor has no estimator.
inline mxArray* wrap_shared_ptr(
    std::shared_ptr<gtsam::noiseModel::mEstimator::Base> estimator,
    const std::string& matlabName, bool isVirtual) {
  if (!estimator) return mxCreateDoubleMatrix(0, 0, mxREAL);
  return wrap_shared_ptr<gtsam::noiseModel::mEstimator::Base>(
      std::move(estimator), matlabName, isVirtual);
}
