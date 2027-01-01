/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

/**
 * @file    SOn-inl.h
 * @brief   Template implementations for SO(n)
 * @author  Frank Dellaert
 * @date    March 2019
 */

#include <gtsam/base/Matrix.h>

#include <iostream>

namespace gtsam {

// Implementation for N>=5 just uses dynamic version
template <int N>
typename SO<N>::MatrixNN SO<N>::Hat(const TangentVector& xi) {
  return SOn::Hat(xi);
}

// Implementation for N>=5 just uses dynamic version
template <int N>
typename SO<N>::TangentVector SO<N>::Vee(const MatrixNN& X) {
  return SOn::Vee(X);
}

// Implementation for N>=5 just uses dynamic version
template <int N>
SO<N> SO<N>::ChartAtOrigin::Retract(const TangentVector& xi) {
  return SO(SOn::ChartAtOrigin::Retract(xi).matrix());
}

// Implementation for N>=5 just uses dynamic version
template <int N>
typename SO<N>::TangentVector SO<N>::ChartAtOrigin::Local(const SO& R) {
  return SOn::ChartAtOrigin::Local(SOn(R));
}

template <int N>
SO<N> SO<N>::Expmap(const TangentVector& omega) {
  throw std::runtime_error("SO<N>::Expmap only implemented for SO3 and SO4.");
}

template <int N>
typename SO<N>::TangentVector SO<N>::Logmap(const SO& R) {
  throw std::runtime_error("SO<N>::Logmap only implemented for SO3.");
}

template <int N>
void SO<N>::print(const std::string& s) const {
    std::cout << s << matrix_ << std::endl;
}

}  // namespace gtsam
