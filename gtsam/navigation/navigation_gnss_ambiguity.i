//*************************************************************************
// navigation_gnss_ambiguity: AmbiguityGraph and hybrid ambiguity resolution.
// Kept separate from navigation_gnss.i so Python can expose resolveHybrid
// after hybrid.i is registered while MATLAB wraps the MAP surface via
// matlab/ambiguity_graph.i without requiring HybridBayesNet.
// Author: Frank Dellaert
//*************************************************************************

namespace gtsam {

#include <gtsam/base/Lattice.h>
#include <gtsam/discrete/DiscreteKey.h>
#include <gtsam/hybrid/HybridBayesNet.h>
#include <gtsam/navigation/AmbiguityGraph.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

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

class GnssHybridAmbiguityResult {
  GnssHybridAmbiguityResult();
  gtsam::HybridBayesNet posterior;
  gtsam::DiscreteKey modeKey;
  gtsam::KeyVector targetKeys;
  gtsam::Values floatTargetValues;
  bool tangentSpace;
  gtsam::Matrix integerCandidates;
  gtsam::Vector squaredDistances;
  gtsam::Vector bieState() const;
  gtsam::Values bieValues() const;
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
  gtsam::GnssHybridAmbiguityResult resolveHybrid(
      const gtsam::NonlinearFactorGraph& graph, const gtsam::Values& floatValues,
      const gtsam::KeyVector& targetKeys, size_t kBest = 25,
      gtsam::LatticeReduction reduction = gtsam::LatticeReduction::LLL) const;
  gtsam::GnssHybridAmbiguityResult resolveHybrid(
      const gtsam::ISAM2& isam, const gtsam::Values& floatValues,
      const gtsam::KeyVector& targetKeys, size_t kBest = 25,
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
