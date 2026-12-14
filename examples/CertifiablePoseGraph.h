/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// Shared pose graph construction for the certifiable SLAM examples.

#pragma once

#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/FrobeniusFactor.h>
#include <gtsam/slam/RelativeTranslationFactor.h>

#include <set>
#include <type_traits>

namespace gtsam::examples {

// Each pose has separate rotation and translation variables in the QCQP.
inline Key rotationKey(Key poseIndex) { return Symbol('R', poseIndex); }
inline Key translationKey(Key poseIndex) { return Symbol('t', poseIndex); }

struct CertifiablePoseGraph {
  NonlinearFactorGraph graph;
  std::set<Key> poseIndices;
  size_t odometryEdges = 0;
};

// Split each odometry measurement into a rotation and a translation factor.
template <int d>
CertifiablePoseGraph makeCertifiablePoseGraph(
    const NonlinearFactorGraph& source) {
  using Pose = std::conditional_t<d == 2, Pose2, Pose3>;
  using Rotation = std::conditional_t<d == 2, Rot2, Rot3>;
  CertifiablePoseGraph result;
  for (const auto& factor : source) {
    const auto edge = std::dynamic_pointer_cast<BetweenFactor<Pose>>(factor);
    if (!edge) continue;

    // GTSAM orders Pose2 coordinates as (translation, rotation) and Pose3
    // coordinates as (rotation, translation). Reduce each block separately.
    const auto gaussian =
        std::dynamic_pointer_cast<noiseModel::Gaussian>(edge->noiseModel());
    double kappa, tau;
    if constexpr (d == 3) {
      const Matrix6 info =
          gaussian ? gaussian->information() : Matrix6::Identity();
      kappa = 3.0 / (2.0 * info.topLeftCorner<3, 3>().inverse().trace());
      tau = 3.0 / info.bottomRightCorner<3, 3>().inverse().trace();
    } else {
      const Matrix3 info =
          gaussian ? gaussian->information() : Matrix3::Identity();
      kappa = info(2, 2);
      tau = 2.0 / info.topLeftCorner<2, 2>().inverse().trace();
    }

    const Key i = edge->key1(), j = edge->key2();
    result.graph.emplace_shared<FrobeniusBetweenFactor<Rotation>>(
        rotationKey(i), rotationKey(j), edge->measured().rotation(),
        noiseModel::Isotropic::Variance(traits<Rotation>::dimension,
                                        1.0 / kappa));
    result.graph.emplace_shared<RelativeTranslationFactor<d>>(
        rotationKey(i), translationKey(i), translationKey(j),
        edge->measured().translation(), tau);
    result.poseIndices.insert(i);
    result.poseIndices.insert(j);
    ++result.odometryEdges;
  }
  return result;
}

}  // namespace gtsam::examples
