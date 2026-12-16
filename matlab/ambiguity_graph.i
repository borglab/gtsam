/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)
 *
 * See LICENSE for the license information
 * -------------------------------------------------------------------------- */

// MATLAB-only AmbiguityGraph interface.
// Exposes the MAP resolve() surface without HybridBayesNet (not wrapped in
// MATLAB), and re-declares LatticeReduction in the same namespace block so
// gtwrap's MATLAB generator emits unwrap_enum<gtsam::LatticeReduction>.
namespace gtsam {

#include <gtsam/base/Lattice.h>
#include <gtsam/navigation/AmbiguityGraph.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

enum class LatticeReduction { None, LLL, KZ, MLAMBDA };

class GnssPartialAmbiguityParams {
  GnssPartialAmbiguityParams();
  GnssPartialAmbiguityParams(
      double minSuccessRate, double ratioThreshold = 3.0, size_t minFixed = 4,
      gtsam::LatticeReduction reduction = gtsam::LatticeReduction::MLAMBDA);
  double minSuccessRate;
  double ratioThreshold;
  size_t minFixed;
  gtsam::LatticeReduction reduction;
  void print(string s = "") const;
};

class AmbiguityGraph {
  AmbiguityGraph();
  AmbiguityGraph(const std::vector<gtsam::AmbiguityEdge>& edges);
  void print(string s = "") const;
  const std::vector<gtsam::AmbiguityEdge>& edges() const;
  const gtsam::Matrix& cycleBasis() const;
  const gtsam::Matrix& cutBasis() const;
  const std::vector<size_t>& treeEdgeIndices() const;
  gtsam::NonlinearFactorGraph cutSpaceFactors(double sigma = 1.0) const;
  gtsam::GnssAmbiguityResult resolve(
      const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& floatValues,
      const gtsam::KeyVector& targetKeys, bool computeSecondBest = false,
      gtsam::LatticeReduction reduction = gtsam::LatticeReduction::LLL) const;
  gtsam::GnssAmbiguityResult resolve(
      const gtsam::ISAM2& isam, const gtsam::Values& floatValues,
      const gtsam::KeyVector& targetKeys, bool computeSecondBest = false,
      gtsam::LatticeReduction reduction = gtsam::LatticeReduction::LLL) const;
  gtsam::GnssPartialAmbiguityResult resolvePartial(
      const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& floatValues,
      const gtsam::KeyVector& targetKeys,
      const gtsam::GnssPartialAmbiguityParams& params =
          gtsam::GnssPartialAmbiguityParams()) const;
  gtsam::GnssPartialAmbiguityResult resolvePartial(
      const gtsam::ISAM2& isam, const gtsam::Values& floatValues,
      const gtsam::KeyVector& targetKeys,
      const gtsam::GnssPartialAmbiguityParams& params =
          gtsam::GnssPartialAmbiguityParams()) const;
};

}  // namespace gtsam
