/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   AmbiguityGraph.h
 *  @author Frank Dellaert
 *  @brief  Bipartite receiver-satellite carrier-phase ambiguity multigraph,
 *          symmetric cut-space gauge factor, and Lattice-backed hybrid integer
 *          ambiguity resolution.
 *  @date   December 12, 2026
 **/
#pragma once

#include <gtsam/base/Lattice.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <cstddef>
#include <string>
#include <vector>

namespace gtsam {

/**
 * Linear zero-sum gauge prior on a set of scalar ambiguity keys.
 *
 * Enforces sum_{k in keys} N_k = target (default 0) with a 1-D noise model.
 * Applying one such unit-weight factor per independent row of the bipartite
 * receiver-satellite incidence matrix B fixes all (R + S - 1) cut-space
 * ambiguity gauge modes with perfect conditioning and strictly zero bias on
 * every observable integer cycle (since D B^T = 0), without choosing a pivot
 * satellite.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT AmbiguityCutSpaceFactor : public NoiseModelFactor {
 private:
  typedef NoiseModelFactor Base;

  double target_ = 0.0;

 public:
  typedef std::shared_ptr<AmbiguityCutSpaceFactor> shared_ptr;
  typedef AmbiguityCutSpaceFactor This;

  /// Default constructor for serialization.
  AmbiguityCutSpaceFactor() = default;

  ~AmbiguityCutSpaceFactor() override = default;

  /**
   * Construct an AmbiguityCutSpaceFactor over a list of scalar ambiguity keys.
   *
   * @param ambiguityKeys Keys of scalar double ambiguity variables in the cut.
   * @param model 1-D noise model (unit sigma = 1.0 is recommended).
   * @param target Target sum value (default 0.0).
   */
  AmbiguityCutSpaceFactor(
      const KeyVector& ambiguityKeys,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1),
      double target = 0.0);

  /// @return a deep copy of this factor
  NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<NonlinearFactor>(
        NonlinearFactor::shared_ptr(new This(*this)));
  }

  /// Print the factor.
  void print(const std::string& s = "",
             const KeyFormatter& keyFormatter =
                 DefaultKeyFormatter) const override;

  /// Check equality up to a tolerance.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Unwhitened 1-D residual: sum_{k in keys} values.at<double>(k) - target.
  Vector unwhitenedError(
      const Values& x,
      OptionalMatrixVecType H = nullptr) const override;

  /// Target sum value.
  double target() const { return target_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(target_);
  }
#endif
};

template <>
struct traits<AmbiguityCutSpaceFactor>
    : public Testable<AmbiguityCutSpaceFactor> {};

/**
 * Topology descriptor for a single carrier-phase ambiguity variable in the
 * receiver-satellite bipartite multigraph.
 *
 * A cycle slip on `(receiverIndex, satelliteIndex, frequencyIndex)` is
 * represented by adding a second `AmbiguityEdge` with the same
 * `(receiverIndex, satelliteIndex, frequencyIndex)` and a new `key`, forming
 * a parallel edge (exact integer 2-cycle).
 *
 * @ingroup navigation
 */
struct GTSAM_EXPORT AmbiguityEdge {
  size_t receiverIndex = 0;   ///< Receiver index (0..R-1).
  size_t satelliteIndex = 0;  ///< Satellite index (0..S-1).
  size_t frequencyIndex = 0;  ///< Carrier frequency band index (0..F-1).
  Key key = 0;                ///< Scalar ambiguity key in the factor graph.

  AmbiguityEdge() = default;
  AmbiguityEdge(size_t receiverIndex, size_t satelliteIndex,
                size_t frequencyIndex, Key key)
      : receiverIndex(receiverIndex),
        satelliteIndex(satelliteIndex),
        frequencyIndex(frequencyIndex),
        key(key) {}
};

/**
 * Result of hybrid continuous-discrete GNSS ambiguity resolution via
 * `gtsam::Lattice` (Schnorr-Euchner K-best search + Gaussian mixture).
 *
 * @ingroup navigation
 */
struct GTSAM_EXPORT GnssHybridAmbiguityResult {
  Matrix cycleBasis;             ///< D (n x m) integer cycle basis.
  Vector floatCycleAmbiguities;  ///< u_hat = D * N_hat (n).
  Matrix cycleCovariance;        ///< Q_dd = D * Q_N * D^T (n x n).
  Matrix unimodularTransform;    ///< Lattice unimodular reduction matrix W.
  KClosestPointsResult lattice;  ///< K closest integer cycles & weights.
  Vector floatState;             ///< Stacked float target state x_hat (d).
  Matrix floatStateCovariance;   ///< Float covariance Sigma_xx (d x d).
  Matrix modeStates;             ///< (K x d) conditional means x_hat^(k).
  Matrix conditionalCovariance;  ///< Shared conditional covariance Sigma_{x|u}.
  Vector mapState;               ///< Mode 0 (MAP) target state (d).
  Vector bieState;               ///< Best Integer Equivariant (BIE) mean (d).
};

/**
 * Bipartite receiver-satellite carrier-phase ambiguity multigraph.
 *
 * Computes the exact integer fundamental cycle basis `D` and orthogonal
 * cut-space incidence basis `B` (`D * B^T == 0`) once at construction via
 * per-frequency spanning-forest BFS — handling arbitrary receiver counts,
 * partial satellite visibility, and parallel cycle-slip edges without choosing
 * a pivot satellite.
 *
 * Provides symmetric cut-space gauge factors (`cutSpaceFactors()`) and
 * single-pass `Marginals` + `gtsam::Lattice` hybrid integer resolution
 * (`resolve()`).
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT AmbiguityGraph {
 private:
  std::vector<AmbiguityEdge> edges_;
  Matrix cycleBasis_;
  Matrix cutBasis_;
  std::vector<size_t> treeEdgeIndices_;

 public:
  AmbiguityGraph() = default;

  /**
   * Construct an AmbiguityGraph from an ordered list of ambiguity edges.
   *
   * @param edges Ordered list of ambiguity edges (length m).
   */
  explicit AmbiguityGraph(const std::vector<AmbiguityEdge>& edges);

  /// Ordered list of ambiguity edges (length m).
  const std::vector<AmbiguityEdge>& edges() const { return edges_; }

  /// Exact integer fundamental cycle basis D (n x m).
  const Matrix& cycleBasis() const { return cycleBasis_; }

  /// Independent cut-space incidence rows B ((m - n) x m), with D * B^T == 0.
  const Matrix& cutBasis() const { return cutBasis_; }

  /// Spanning-forest edge indices (size m - n).
  const std::vector<size_t>& treeEdgeIndices() const {
    return treeEdgeIndices_;
  }

  /**
   * Build a `NonlinearFactorGraph` containing one `AmbiguityCutSpaceFactor`
   * per independent cut-space row, symmetrically pinning all unobservable
   * ambiguity gauge modes with zero bias on integer cycles.
   *
   * @param sigma 1-D standard deviation for each cut-space prior (default 1.0).
   */
  NonlinearFactorGraph cutSpaceFactors(double sigma = 1.0) const;

  /**
   * Resolve integer carrier-phase ambiguities from a converged float GNSS
   * factor graph using `Marginals` + `gtsam::Lattice`.
   *
   * Extracts the exact joint marginal over `[targetKeys..., ambiguityKeys...]`,
   * projects ambiguities onto `cycleBasis()`, enumerates the `kBest` closest
   * integer cycle vectors via `Lattice::FromCovariance`, and computes the
   * exact K-mode conditional Gaussian mixture (including MAP and BIE
   * estimates) over `targetKeys`.
   *
   * @param graph Converged float NonlinearFactorGraph (including gauge priors).
   * @param floatValues Converged float Values.
   * @param targetKeys Continuous target keys (e.g. rover Point3 keys).
   * @param kBest Number of integer modes K to enumerate (default 25).
   * @param reduction Lattice basis reduction method (default LLL).
   */
  GnssHybridAmbiguityResult resolve(
      const NonlinearFactorGraph& graph, const Values& floatValues,
      const KeyVector& targetKeys, size_t kBest = 25,
      LatticeReduction reduction = LatticeReduction::LLL) const;

  /**
   * Resolve integer carrier-phase ambiguities from an incremental `ISAM2`
   * float estimate using `ISAM2::jointMarginalCovariance` + `gtsam::Lattice`.
   *
   * @param isam Converged float ISAM2 instance (including gauge priors).
   * @param floatValues Converged float Values (e.g. `isam.calculateEstimate()`).
   * @param targetKeys Continuous target keys (e.g. rover Point3 keys).
   * @param kBest Number of integer modes K to enumerate (default 25).
   * @param reduction Lattice basis reduction method (default LLL).
   */
  GnssHybridAmbiguityResult resolve(
      const ISAM2& isam, const Values& floatValues, const KeyVector& targetKeys,
      size_t kBest = 25,
      LatticeReduction reduction = LatticeReduction::LLL) const;

 private:
  GnssHybridAmbiguityResult resolveFromJointCovariance(
      const Values& floatValues, const KeyVector& targetKeys,
      const Matrix& jointCov, size_t kBest, LatticeReduction reduction) const;
};

}  // namespace gtsam
