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
 *          symmetric cut-space gauge factor, and Lattice-backed MAP and hybrid
 *          integer ambiguity resolution.
 *  @date   December 12, 2026
 *
 *  References:
 *  - P. J. G. Teunissen, "The least-squares ambiguity decorrelation
 *    adjustment: a method for fast GPS integer ambiguity estimation,"
 *    Journal of Geodesy, 70(1-2):65-82, 1995. (LAMBDA / integer least squares)
 *  - E. Agrell, T. Eriksson, A. Vardy, and K. Zeger, "Closest Point Search in
 *    Lattices," IEEE Trans. Information Theory, 48(8):2201-2214, 2002.
 *    (LLL/KZ reduction and Schnorr-Euchner search used by gtsam::Lattice)
 *  - P. J. G. Teunissen, "Theory of integer equivariant estimation with
 *    application to GNSS," Journal of Geodesy, 77(7-8):402-410, 2003.
 *    (Best Integer Equivariant estimation via resolveHybrid / bieState)
 *  - D. Odijk, B. Zhang, A. Khodabandeh, R. Odolinski, and P. J. G. Teunissen,
 *    "On the estimability of parameters in undifferenced, uncombined GNSS
 *    network and PPP-RTK user models by means of S-system theory," Journal of
 *    Geodesy, 90(1):15-44, 2016. (Undifferenced ambiguity gauge structure)
 **/
#pragma once

#include <gtsam/base/Lattice.h>
#include <gtsam/discrete/DiscreteKey.h>
#include <gtsam/hybrid/HybridBayesNet.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <cstddef>
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace gtsam {

/**
 * Linear zero-sum gauge prior on a set of scalar ambiguity keys.
 *
 * Enforces sum_{k in keys} N_k = target (default 0) with a 1-D noise model.
 * Applying one such factor per independent row of the bipartite
 * receiver-satellite incidence matrix B pins all (R + S - 1) cut-space
 * ambiguity gauge modes without choosing a pivot satellite. Because the cut
 * and cycle spaces are orthogonal (D B^T = 0), whenever the observable
 * measurement model depends only on integer cycle combinations (i.e., is
 * invariant to cut-space gauge shifts), these priors leave every observable
 * integer cycle unbiased (note that the incidence rows B are orthogonal to D
 * but not orthonormal).
 *
 * @ingroup gnss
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
 * `(receiverIndex, satelliteIndex, frequencyIndex)` and a distinct `key`,
 * forming a parallel edge (exact integer 2-cycle).
 *
 * In the clock-eliminated GNSS examples, a continuous arc must connect
 * successive tracking intervals for each rover and frequency. If every arc
 * restarts, the two intervals have independent offsets. Reusing the same
 * receiver index then introduces an unobservable cycle.
 *
 * @ingroup gnss
 */
struct GTSAM_EXPORT AmbiguityEdge {
  size_t receiverIndex = 0;   ///< Receiver index (0..R-1).
  size_t satelliteIndex = 0;  ///< Satellite index (0..S-1).
  /**
   * Carrier frequency group index (0..F-1). Edges with distinct
   * `frequencyIndex` values are placed in separate bipartite components so no
   * cycles are formed across them. Even on the same nominal carrier frequency
   * (e.g., GPS L1 and Galileo E1), different receiver models can introduce a
   * fractional inter-system phase bias (ISB) that breaks integer cycles when
   * differenced across constellations; on mixed-receiver baselines, assign a
   * distinct `frequencyIndex` per `(constellation, frequency)` group.
   */
  size_t frequencyIndex = 0;
  Key key = 0;                ///< Scalar ambiguity key in the factor graph.

  AmbiguityEdge() = default;
  AmbiguityEdge(size_t receiverIndex, size_t satelliteIndex,
                size_t frequencyIndex, Key key)
      : receiverIndex(receiverIndex),
        satelliteIndex(satelliteIndex),
        frequencyIndex(frequencyIndex),
        key(key) {}

  /// Print the ambiguity key and its receiver, satellite, and frequency indices.
  void print(const std::string& s = "") const;
};

/**
 * Lightweight MAP result returned by `AmbiguityGraph::resolve(...)`.
 *
 * Always returns the best integer cycle vector and its conditional Gaussian
 * estimate regardless of ratio; callers decide whether to accept the fix.
 * When `computeSecondBest` is true, `secondSquaredDistance` holds the
 * runner-up squared Mahalanobis distance for ratio validation without building
 * a hybrid mixture; otherwise it is NaN.
 *
 * @ingroup gnss
 */
struct GTSAM_EXPORT GnssAmbiguityResult {
  Vector integerCycles;     ///< Best integer cycle vector u_0 in Z^n.
  Vector targetState;       ///< Conditional MAP state stacked in targetKeys order.
  Matrix targetCovariance;  ///< Conditional covariance Sigma_{x|u} (d x d).
  double squaredDistance = 0.0;  ///< Best squared Mahalanobis distance d_0^2.
  double secondSquaredDistance =
      std::numeric_limits<double>::quiet_NaN();  ///< Runner-up d_1^2 (or NaN).

  /// Print the MAP integer cycles, target state, and available distances.
  void print(const std::string& s = "") const;
};

/**
 * Configuration for decorrelated (Z-space) Partial Ambiguity Resolution (PAR)
 * in `AmbiguityGraph::resolvePartial(...)`.
 *
 * Selects the longest suffix z[k..n-1] (dropping the prefix z[0..k-1]) in the
 * chosen basis that achieves at least `minSuccessRate` (bootstrapped success
 * rate) and passes the ratio test `d_1^2 / d_0^2 >= ratioThreshold` (when
 * `ratioThreshold > 0`), without discarding entire satellites. Because only
 * prefixes are dropped, the selected subset depends on the basis ordering
 * (e.g. `MLAMBDA` orders components by precision, whereas `None` keeps the
 * cycle-basis order).
 *
 * @ingroup gnss
 */
struct GTSAM_EXPORT GnssPartialAmbiguityParams {
  /// Optional callback `(numFixed, successRate) -> ratioThreshold` (e.g. FFRT).
  using RatioThresholdFn = std::function<double(size_t, double)>;

  double minSuccessRate = 0.995;  ///< Minimum bootstrapped success rate in [0, 1].
  double ratioThreshold = 3.0;    ///< Fixed ratio threshold d_1^2 / d_0^2 (0 disables).
  size_t minFixed = 4;            ///< Minimum number of fixed Z-space combinations.
  LatticeReduction reduction =
      LatticeReduction::MLAMBDA;  ///< Lattice basis reduction strategy.
  RatioThresholdFn ratioThresholdFn;  ///< Overrides ratioThreshold when set.

  GnssPartialAmbiguityParams() = default;
  GnssPartialAmbiguityParams(
      double minSuccessRate, double ratioThreshold = 3.0, size_t minFixed = 4,
      LatticeReduction reduction = LatticeReduction::MLAMBDA,
      RatioThresholdFn ratioThresholdFn = {})
      : minSuccessRate(minSuccessRate),
        ratioThreshold(ratioThreshold),
        minFixed(minFixed),
        reduction(reduction),
        ratioThresholdFn(std::move(ratioThresholdFn)) {}

  void print(const std::string& s = "") const;
};

/**
 * Result returned by `AmbiguityGraph::resolvePartial(...)` (Z-space PAR).
 *
 * When `fixed` is true, `numFixed` (m = n - k) decorrelated integer linear
 * combinations `zTransform * u = fixedZ` were resolved and used to condition
 * `targetState` and `targetCovariance`. When `fixed` is false, `targetState`
 * and `targetCovariance` hold the float estimate and covariance.
 *
 * A partial fix can leave the targets almost as uncertain as the float
 * estimate, even if all its integers are right. The combinations that are the
 * easiest to fix may hardly depend on the targets. Compare `targetCovariance`
 * with the accuracy that you need before you rely on a partial fix.
 *
 * @ingroup gnss
 */
struct GTSAM_EXPORT GnssPartialAmbiguityResult {
  bool fixed = false;       ///< True if a Z-space subset passed validation.
  size_t numFixed = 0;      ///< Number of fixed Z-space combinations m = n - k.
  size_t numTotal = 0;      ///< Total number of observable fundamental cycles n.
  Vector fixedZ;            ///< Fixed integer Z-space vector z_2 in Z^m.
  Matrix zTransform;        ///< (m x n) integer matrix Z_2^T with z_2 = Z_2^T u.
  Vector targetState;       ///< Conditional (or float if !fixed) target state.
  Matrix targetCovariance;  ///< Conditional (or float if !fixed) covariance.
  double successRate = 0.0; ///< Bootstrapped success rate of the tested subset.
  double squaredDistance = 0.0;  ///< Best squared Mahalanobis distance d_0^2.
  double secondSquaredDistance =
      std::numeric_limits<double>::quiet_NaN();  ///< Runner-up d_1^2 (or NaN).

  /// Ratio d_1^2 / d_0^2 (inf if d_0^2 == 0 and d_1^2 > 0, NaN if unavailable).
  double ratio() const;

  /// Print a summary of the partial ambiguity resolution result.
  void print(const std::string& s = "") const;
};

/**
 * Opt-in hybrid continuous-discrete posterior returned by
 * `AmbiguityGraph::resolveHybrid(...)`.
 *
 * Represents the truncated joint posterior `P(x, m | Z) = P(x | m, Z) P(m | Z)`
 * as a `HybridBayesNet` with one collision-free K-valued discrete mode key
 * `modeKey` and a `HybridGaussianConditional` over the actual `targetKeys`
 * preserving all joint cross-covariances. Mode value `m` in `0..K-1` maps
 * directly to row `m` of `integerCandidates` and entry `m` of
 * `squaredDistances` (sorted by increasing squared distance, so `m = 0` is MAP).
 *
 * @ingroup gnss
 */
struct GTSAM_EXPORT GnssHybridAmbiguityResult {
  HybridBayesNet posterior;  ///< Joint P(x, m | Z) = P(x | m, Z) P(m | Z).
  DiscreteKey modeKey;       ///< Discoverable K-valued discrete mode key m.
  KeyVector targetKeys;      ///< Continuous target keys in requested order.
  Matrix integerCandidates;  ///< (K x n) row m is the integer vector for mode m.
  Vector squaredDistances;   ///< (K) squared Mahalanobis distances per mode.

  /**
   * Compute the truncated Best Integer Equivariant (BIE) estimate
   * (Teunissen, 2003) on demand as the weighted mean of the conditional mode
   * means stacked in `targetKeys` order.
   */
  Vector bieState() const;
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
 * Provides symmetric cut-space gauge factors (`cutSpaceFactors()`), fast
 * MAP-by-default resolution (`resolve()`), and opt-in K-mode hybrid posterior
 * construction (`resolveHybrid()`), each supporting both batch
 * `NonlinearFactorGraph` and incremental `ISAM2` float estimates.
 *
 * @ingroup gnss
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
   * Rejects duplicate edge keys with `std::invalid_argument` while preserving
   * parallel cycle-slip edges that have distinct keys.
   *
   * @param edges Ordered list of ambiguity edges (length m).
   */
  explicit AmbiguityGraph(const std::vector<AmbiguityEdge>& edges);

  /// Print the edge count and dimensions of the cycle and cut spaces.
  void print(const std::string& s = "") const;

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
   * Resolve the MAP integer cycle vector and conditional target state from a
   * converged batch float `NonlinearFactorGraph`.
   *
   * Searches for a single best candidate on the default fast path
   * (`computeSecondBest = false`), or two candidates when `computeSecondBest`
   * is true so callers can run ratio validation without building a mixture.
   *
   * @param graph Converged float NonlinearFactorGraph (including gauge priors).
   * @param floatValues Converged float Values.
   * @param targetKeys Continuous target keys in desired output order.
   * @param computeSecondBest If true, also compute runner-up squared distance.
   * @param reduction Lattice basis reduction method (default LLL).
   */
  GnssAmbiguityResult resolve(
      const NonlinearFactorGraph& graph, const Values& floatValues,
      const KeyVector& targetKeys, bool computeSecondBest = false,
      LatticeReduction reduction = LatticeReduction::LLL) const;

  /**
   * Resolve the MAP integer cycle vector and conditional target state from an
   * incremental `ISAM2` float estimate.
   *
   * @param isam Converged float ISAM2 instance (including gauge priors).
   * @param floatValues Converged float Values (e.g. `isam.calculateEstimate()`).
   * @param targetKeys Continuous target keys in desired output order.
   * @param computeSecondBest If true, also compute runner-up squared distance.
   * @param reduction Lattice basis reduction method (default LLL).
   */
  GnssAmbiguityResult resolve(
      const ISAM2& isam, const Values& floatValues, const KeyVector& targetKeys,
      bool computeSecondBest = false,
      LatticeReduction reduction = LatticeReduction::LLL) const;

  /**
   * Opt-in K-mode hybrid continuous-discrete ambiguity resolution from a
   * converged batch float `NonlinearFactorGraph`.
   *
   * Rejects `targetKeys` whose ambiguity edges contain any cycle within a
   * frequency band with `std::invalid_argument`, because fixing the cycle
   * imposes an exact linear constraint that makes the conditional covariance
   * singular (omit at least one edge per cycle, or use `resolve()` which
   * supports positive-semidefinite conditional covariances).
   *
   * @param graph Converged float NonlinearFactorGraph (including gauge priors).
   * @param floatValues Converged float Values.
   * @param targetKeys Continuous target keys in desired output order.
   * @param kBest Number of integer modes K to retain (default 25).
   * @param reduction Lattice basis reduction method (default LLL).
   */
  GnssHybridAmbiguityResult resolveHybrid(
      const NonlinearFactorGraph& graph, const Values& floatValues,
      const KeyVector& targetKeys, size_t kBest = 25,
      LatticeReduction reduction = LatticeReduction::LLL) const;

  /**
   * Opt-in K-mode hybrid continuous-discrete ambiguity resolution from an
   * incremental `ISAM2` float estimate.
   *
   * Rejects `targetKeys` whose ambiguity edges contain any cycle within a
   * frequency band with `std::invalid_argument`, because fixing the cycle
   * imposes an exact linear constraint that makes the conditional covariance
   * singular (omit at least one edge per cycle, or use `resolve()` which
   * supports positive-semidefinite conditional covariances).
   *
   * @param isam Converged float ISAM2 instance (including gauge priors).
   * @param floatValues Converged float Values (e.g. `isam.calculateEstimate()`).
   * @param targetKeys Continuous target keys in desired output order.
   * @param kBest Number of integer modes K to retain (default 25).
   * @param reduction Lattice basis reduction method (default LLL).
   */
  GnssHybridAmbiguityResult resolveHybrid(
      const ISAM2& isam, const Values& floatValues, const KeyVector& targetKeys,
      size_t kBest = 25,
      LatticeReduction reduction = LatticeReduction::LLL) const;

  /**
   * Resolve a partial subset of decorrelated Z-space integer combinations from
   * a converged batch float `NonlinearFactorGraph` (Z-space PAR).
   *
   * Selects the longest suffix z[k..n-1] (m = n - k >= `params.minFixed`) in
   * the chosen basis that passes both `Lattice::bootstrappedSuccessRate(k)` and
   * the ratio test on `G_3[k:, k:]`, then conditions `targetKeys` on the fixed
   * integer combinations `Z_2^T u = fixedZ`. Because it searches over suffixes
   * rather than arbitrary subsets, the result depends on the basis ordering
   * induced by `params.reduction`.
   */
  GnssPartialAmbiguityResult resolvePartial(
      const NonlinearFactorGraph& graph, const Values& floatValues,
      const KeyVector& targetKeys,
      const GnssPartialAmbiguityParams& params =
          GnssPartialAmbiguityParams()) const;

  /**
   * Resolve a partial subset of decorrelated Z-space integer combinations from
   * an incremental `ISAM2` float estimate (Z-space PAR).
   */
  GnssPartialAmbiguityResult resolvePartial(
      const ISAM2& isam, const Values& floatValues, const KeyVector& targetKeys,
      const GnssPartialAmbiguityParams& params =
          GnssPartialAmbiguityParams()) const;
};

}  // namespace gtsam
