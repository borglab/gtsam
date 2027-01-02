/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file eigen_pybind.h
 * @brief The vectors and matrices of fixed size in the interface files, which
 * wrap converts directly from and to NumPy arrays
 *
 * Any other size still works, but with the slower conversion of pybind11. All
 * files of a module have to use the same conversion for a type, so both module
 * templates include this header.
 */

#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>

#include "wrap/pybind_eigen.h"

GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector1);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector2);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector3);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector4);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector5);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector6);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector7);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector9);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector10);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Vector15);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Matrix2);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Matrix3);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Matrix4);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Matrix5);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Matrix6);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Matrix7);
GTWRAP_DIRECT_EIGEN_CASTER(gtsam::Matrix9);
