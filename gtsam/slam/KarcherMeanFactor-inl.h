/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * @file KarcherMeanFactor.cpp
 * @author Frank Dellaert
 * @date March 2019
 */

#pragma once

#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/KarcherMeanFactor.h>
#include <optional>
#include <type_traits>

namespace gtsam {

namespace internal {

template <class T, class ALLOC>
T karcherMeanSeed(const std::vector<T, ALLOC>& samples) {
  constexpr bool isPose = std::is_same_v<T, Pose2> || std::is_same_v<T, Pose3>;
  if constexpr (isPose || std::is_same_v<T, Rot2> || std::is_same_v<T, Rot3>) {
    if (samples.size() < 2) return T();
    const auto rotation = [](const T& sample) {
      if constexpr (isPose)
        return sample.rotation();
      else
        return sample;
    };
    using R = decltype(rotation(samples.front()));
    auto sum = rotation(samples.front()).matrix();
    for (size_t i = 1; i < samples.size(); ++i) sum += rotation(samples[i]).matrix();
    const R center = R::ClosestTo(sum);
    const auto centerLog = R::Logmap(center);

    // Use the chordal center only for a tight cluster split by the identity chart.
    bool crossesCut = false;
    for (const auto& sample : samples) {
      const R r = rotation(sample);
      if (R::Logmap(center.between(r)).norm() >= M_PI_2) return T();
      if ((R::Logmap(r) - centerLog).norm() > M_PI) crossesCut = true;
    }
    if (!crossesCut) return T();
    if constexpr (isPose) {
      typename T::Translation translation = T::Translation::Zero();
      for (const auto& sample : samples) translation += sample.translation();
      return T(center, translation / static_cast<double>(samples.size()));
    } else {
      return center;
    }
  }
  return T();
}

}  // namespace internal

template <class T, class ALLOC>
T FindKarcherMeanImpl(const std::vector<T, ALLOC>& rotations) {
  static_assert(T::dimension != Eigen::Dynamic,
                "FindKarcherMean requires fixed-size manifolds.");
  // Cost function C(R) = \sum PriorFactor(R_i)::error(R)
  // No closed form solution.
  NonlinearFactorGraph graph;
  static const Key kKey(0);
  for (const auto& R : rotations) {
    graph.addPrior<T>(kKey, R, noiseModel::Unit::Create(R));
  }
  Values initial;
  initial.insert<T>(kKey, internal::karcherMeanSeed(rotations));
  auto result = GaussNewtonOptimizer(graph, initial).optimize();
  return result.at<T>(kKey);
}

template <class T>
T FindKarcherMean(const std::vector<T>& rotations) {
  return FindKarcherMeanImpl(rotations);
}

template <class T>
T FindKarcherMean(const std::vector<T, Eigen::aligned_allocator<T>>& rotations) {
  return FindKarcherMeanImpl(rotations);
}

template <class T>
T FindKarcherMean(std::initializer_list<T>&& rotations) {
  return FindKarcherMeanImpl(std::vector<T, Eigen::aligned_allocator<T> >(rotations));
}

template <class T>
template <typename CONTAINER>
KarcherMeanFactor<T>::KarcherMeanFactor(const CONTAINER &keys, int d,
                                        std::optional<double> beta)
    : NonlinearFactor(keys), d_(static_cast<size_t>(d)) {
  if (d <= 0) {
    throw std::invalid_argument(
        "KarcherMeanFactor needs dimension for dynamic types.");
  }
  // Create the constant Jacobian made of d*d identity matrices,
  // where d is the dimensionality of the manifold.
  Matrix A = Matrix::Identity(d, d);
  if (beta) A *= std::sqrt(*beta);
  std::map<Key, Matrix> terms;
  for (Key j : keys) {
    terms[j] = A;
  }
  whitenedJacobian_ =
      std::make_shared<JacobianFactor>(terms, Vector::Zero(d));
}
}  // namespace gtsam
