/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   AmbiguityGraph.cpp
 *  @author Frank Dellaert
 *  @brief  Implementation of AmbiguityCutSpaceFactor and AmbiguityGraph.
 *  @date   December 12, 2026
 **/

#include <gtsam/discrete/DiscreteDistribution.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/hybrid/HybridGaussianConditional.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/navigation/AmbiguityGraph.h>
#include <gtsam/nonlinear/Marginals.h>

#include <Eigen/Cholesky>
#include <cmath>
#include <iostream>
#include <map>
#include <queue>
#include <set>
#include <stdexcept>
#include <utility>

namespace gtsam {

namespace {

using AdjacencyList = std::map<size_t, std::vector<std::pair<size_t, size_t>>>;

struct SpanningForest {
  std::map<size_t, size_t> parentVertex;
  std::map<size_t, size_t> parentEdge;
  std::map<size_t, size_t> depth;
  std::set<size_t> treeEdges;
  std::vector<size_t> treeEdgeOrder;
  std::vector<Vector> cutRows;
};

/// Reject duplicate edge keys while allowing parallel edges with distinct keys.
void validateEdges(const std::vector<AmbiguityEdge>& edges) {
  std::set<Key> seenKeys;
  for (const auto& edge : edges) {
    if (!seenKeys.insert(edge.key).second) {
      throw std::invalid_argument(
          "AmbiguityGraph: duplicate ambiguity edge key");
    }
  }
}

/// Build the bipartite receiver-satellite adjacency list for a subset of edges.
AdjacencyList buildBandAdjacency(const std::vector<AmbiguityEdge>& edges,
                                 const std::vector<size_t>& bandEdgeIndices) {
  AdjacencyList adj;
  for (const size_t edgeIdx : bandEdgeIndices) {
    const size_t u = 2 * edges[edgeIdx].receiverIndex;
    const size_t v = 2 * edges[edgeIdx].satelliteIndex + 1;
    adj[u].emplace_back(v, edgeIdx);
    adj[v].emplace_back(u, edgeIdx);
  }
  return adj;
}

/// Build a BFS spanning forest and independent cut-space rows for one band.
SpanningForest buildSpanningForest(const AdjacencyList& adj,
                                   Eigen::Index numTotalEdges) {
  SpanningForest forest;
  std::set<size_t> visited;

  for (const auto& [startVertex, neighbors] : adj) {
    if (visited.count(startVertex)) continue;

    visited.insert(startVertex);
    forest.depth[startVertex] = 0;
    std::queue<size_t> queue;
    queue.push(startVertex);

    while (!queue.empty()) {
      const size_t current = queue.front();
      queue.pop();
      for (const auto& [neighbor, edgeIdx] : adj.at(current)) {
        if (!visited.count(neighbor)) {
          visited.insert(neighbor);
          forest.parentVertex[neighbor] = current;
          forest.parentEdge[neighbor] = edgeIdx;
          forest.depth[neighbor] = forest.depth[current] + 1;
          forest.treeEdges.insert(edgeIdx);
          forest.treeEdgeOrder.push_back(edgeIdx);
          queue.push(neighbor);
        }
      }
      // Drop the root vertex of each component (linearly dependent cut row).
      if (current != startVertex) {
        Vector cutRow = Vector::Zero(numTotalEdges);
        for (const auto& [neighbor, edgeIdx] : adj.at(current)) {
          cutRow(static_cast<Eigen::Index>(edgeIdx)) = 1.0;
        }
        forest.cutRows.push_back(std::move(cutRow));
      }
    }
  }
  return forest;
}

/// Build exact integer fundamental cycle rows for all non-tree chords in a band.
std::vector<Vector> buildFundamentalCycles(
    const std::vector<AmbiguityEdge>& edges,
    const std::vector<size_t>& bandEdgeIndices, const SpanningForest& forest,
    Eigen::Index numTotalEdges) {
  std::vector<Vector> cycleRows;
  for (const size_t edgeIdx : bandEdgeIndices) {
    if (forest.treeEdges.count(edgeIdx)) continue;

    const size_t u = 2 * edges[edgeIdx].receiverIndex;      // even (receiver)
    const size_t v = 2 * edges[edgeIdx].satelliteIndex + 1; // odd (satellite)

    Vector cycleRow = Vector::Zero(numTotalEdges);
    cycleRow(static_cast<Eigen::Index>(edgeIdx)) = 1.0;

    std::vector<std::pair<size_t, size_t>> upFromV;
    std::vector<std::pair<size_t, size_t>> upFromU;
    size_t av = v;
    size_t au = u;
    while (forest.depth.at(av) > forest.depth.at(au)) {
      upFromV.emplace_back(av, forest.parentEdge.at(av));
      av = forest.parentVertex.at(av);
    }
    while (forest.depth.at(au) > forest.depth.at(av)) {
      upFromU.emplace_back(au, forest.parentEdge.at(au));
      au = forest.parentVertex.at(au);
    }
    while (av != au) {
      upFromV.emplace_back(av, forest.parentEdge.at(av));
      av = forest.parentVertex.at(av);
      upFromU.emplace_back(au, forest.parentEdge.at(au));
      au = forest.parentVertex.at(au);
    }

    // Walking satellite (odd) -> receiver (even) gets -1;
    // walking receiver (even) -> satellite (odd) gets +1.
    for (const auto& [fromVertex, treeEdge] : upFromV) {
      cycleRow(static_cast<Eigen::Index>(treeEdge)) =
          (fromVertex % 2 == 1) ? -1.0 : 1.0;
    }
    for (auto it = upFromU.rbegin(); it != upFromU.rend(); ++it) {
      const size_t toVertex = it->first;
      const size_t treeEdge = it->second;
      cycleRow(static_cast<Eigen::Index>(treeEdge)) =
          (toVertex % 2 == 0) ? -1.0 : 1.0;
    }

    cycleRows.push_back(std::move(cycleRow));
  }
  return cycleRows;
}

/// Extract a scalar ambiguity value from Values (supports both C++/Python
/// GenericValue<double> and MATLAB 1-D GenericValue<Vector> / Vector1).
double extractScalar(const Values& values, Key key) {
  const Value& val = values.at(key);
  if (const auto* d = dynamic_cast<const GenericValue<double>*>(&val)) {
    return d->value();
  }
  if (const auto* v = dynamic_cast<const GenericValue<Vector>*>(&val)) {
    if (v->value().size() == 1) {
      return v->value()(0);
    }
  }
  if (const auto* v1 = dynamic_cast<const GenericValue<Vector1>*>(&val)) {
    return v1->value()(0);
  }
  throw std::invalid_argument(
      "AmbiguityGraph: ambiguity keys must have scalar double or 1-D Vector "
      "values");
}

// Try to extract a Euclidean vector from Values (Point3, double, dynamic
// Vector, or fixed-size Vector1..Vector6). Returns false for manifold types
// such as Pose3, Rot3, or NavState.
bool tryExtractEuclideanVector(const Values& values, Key key, Vector* out) {
  const Value& val = values.at(key);
  if (const auto* p3 = dynamic_cast<const GenericValue<Point3>*>(&val)) {
    *out = Vector3(p3->value());
    return true;
  }
  if (const auto* v = dynamic_cast<const GenericValue<Vector>*>(&val)) {
    *out = v->value();
    return true;
  }
  if (const auto* d = dynamic_cast<const GenericValue<double>*>(&val)) {
    Vector1 v1;
    v1 << d->value();
    *out = v1;
    return true;
  }
  if (const auto* v1 = dynamic_cast<const GenericValue<Vector1>*>(&val)) {
    *out = v1->value();
    return true;
  }
  if (const auto* v2 = dynamic_cast<const GenericValue<Vector2>*>(&val)) {
    *out = v2->value();
    return true;
  }
  if (const auto* v4 = dynamic_cast<const GenericValue<Vector4>*>(&val)) {
    *out = v4->value();
    return true;
  }
  if (const auto* v5 = dynamic_cast<const GenericValue<Vector5>*>(&val)) {
    *out = v5->value();
    return true;
  }
  if (const auto* v6 = dynamic_cast<const GenericValue<Vector6>*>(&val)) {
    *out = v6->value();
    return true;
  }
  return false;
}

// Shared prepared conditioning state used by MAP, PAR, and hybrid paths.
struct PreparedConditioning {
  Values targetFloatValues;
  KeyVector targetKeys;
  bool allEuclidean = true;
  Vector xHat;  // Stacked Euclidean float state (empty if !allEuclidean)
  Eigen::Index dimX = 0;
  std::vector<Eigen::Index> targetOffsets;
  std::vector<Eigen::Index> targetDims;
  Vector uHat;
  Matrix sigmaXX;  // Float target covariance Sigma_xx (dimX x dimX)
  Matrix sigmaXU;  // Float cross-covariance Sigma_xu (dimX x n)
  Matrix gain;     // G = Sigma_xu * Q_uu^{-1} (dimX x n)
  Matrix condCov;  // Sigma_{x|u} = Sigma_xx - G * Sigma_ux (dimX x dimX)
  Lattice lattice;
};

// Retract all target keys on their respective manifolds using a stacked
// tangent-space update deltaX.
Values retractTargets(const PreparedConditioning& prep, const Vector& deltaX) {
  VectorValues delta;
  for (size_t i = 0; i < prep.targetKeys.size(); ++i) {
    delta.insert(prep.targetKeys[i],
                 deltaX.segment(prep.targetOffsets[i], prep.targetDims[i]));
  }
  return prep.targetFloatValues.retract(delta);
}

// Stack Euclidean target values in targetKeys order; returns empty Vector if
// any target key is a non-Euclidean manifold (use targetValues instead).
Vector stackTargetState(const PreparedConditioning& prep,
                        const Values& targetValues) {
  if (!prep.allEuclidean) {
    return Vector();
  }
  Vector state(prep.dimX);
  for (size_t i = 0; i < prep.targetKeys.size(); ++i) {
    Vector part;
    tryExtractEuclideanVector(targetValues, prep.targetKeys[i], &part);
    state.segment(prep.targetOffsets[i], prep.targetDims[i]) = part;
  }
  return state;
}

/// Build deduplicated query key list after validating edges and targetKeys.
KeyVector buildUniqueQueryKeys(const std::vector<AmbiguityEdge>& edges,
                               const KeyVector& targetKeys) {
  if (edges.empty()) {
    throw std::invalid_argument(
        "AmbiguityGraph: ambiguity graph has no edges");
  }
  if (targetKeys.empty()) {
    throw std::invalid_argument("AmbiguityGraph: targetKeys must not be empty");
  }

  std::set<Key> seenTargets;
  KeyVector uniqueKeys;
  uniqueKeys.reserve(targetKeys.size() + edges.size());
  std::set<Key> seenAll;

  for (const Key k : targetKeys) {
    if (!seenTargets.insert(k).second) {
      throw std::invalid_argument("AmbiguityGraph: duplicate target key");
    }
    seenAll.insert(k);
    uniqueKeys.push_back(k);
  }
  for (const auto& edge : edges) {
    if (seenAll.insert(edge.key).second) {
      uniqueKeys.push_back(edge.key);
    }
  }
  return uniqueKeys;
}

/// Explicitly assemble covariance blocks by key (handles unsorted keys and
/// target/edge overlap without corruption) and prepare shared conditioning.
PreparedConditioning prepareConditioning(
    const std::vector<AmbiguityEdge>& edges, const Matrix& cycleBasis,
    const Values& floatValues, const KeyVector& targetKeys,
    const JointMarginal& jointMarginal, LatticeReduction reduction) {
  const auto numEdges = static_cast<Eigen::Index>(edges.size());
  if (cycleBasis.rows() == 0) {
    throw std::invalid_argument(
        "AmbiguityGraph: ambiguity graph has no observable integer cycles");
  }

  // Collect target float values and tangent dimensions in requested order.
  Values targetFloatValues;
  std::vector<Vector> xParts;
  std::vector<Eigen::Index> targetDims;
  std::vector<Eigen::Index> targetOffsets;
  xParts.reserve(targetKeys.size());
  targetDims.reserve(targetKeys.size());
  targetOffsets.reserve(targetKeys.size());
  bool allEuclidean = true;
  Eigen::Index dimX = 0;
  for (const Key k : targetKeys) {
    const Value& val = floatValues.at(k);
    const auto d = static_cast<Eigen::Index>(val.dim());
    targetFloatValues.insert(k, val);
    targetOffsets.push_back(dimX);
    targetDims.push_back(d);
    dimX += d;
    Vector part;
    if (allEuclidean && tryExtractEuclideanVector(floatValues, k, &part)) {
      xParts.push_back(std::move(part));
    } else {
      allEuclidean = false;
    }
  }

  Vector xHat;
  if (allEuclidean) {
    xHat.resize(dimX);
    for (size_t i = 0; i < targetKeys.size(); ++i) {
      xHat.segment(targetOffsets[i], targetDims[i]) = xParts[i];
    }
  }

  Vector nHat(numEdges);
  for (size_t i = 0; i < edges.size(); ++i) {
    nHat(static_cast<Eigen::Index>(i)) = extractScalar(floatValues, edges[i].key);
  }

  // Explicitly assemble SigmaXX, SigmaXN, and QN block-by-block by key.
  Matrix SigmaXX(dimX, dimX);
  for (size_t i = 0; i < targetKeys.size(); ++i) {
    for (size_t j = 0; j < targetKeys.size(); ++j) {
      SigmaXX.block(targetOffsets[i], targetOffsets[j], targetDims[i],
                    targetDims[j]) =
          jointMarginal.at(targetKeys[i], targetKeys[j]);
    }
  }

  Matrix SigmaXN(dimX, numEdges);
  for (size_t i = 0; i < targetKeys.size(); ++i) {
    for (size_t j = 0; j < edges.size(); ++j) {
      SigmaXN.block(targetOffsets[i], static_cast<Eigen::Index>(j),
                    targetDims[i], 1) =
          jointMarginal.at(targetKeys[i], edges[j].key);
    }
  }

  Matrix QN(numEdges, numEdges);
  for (size_t i = 0; i < edges.size(); ++i) {
    for (size_t j = 0; j < edges.size(); ++j) {
      QN(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) =
          jointMarginal.at(edges[i].key, edges[j].key)(0, 0);
    }
  }

  // Project onto observable integer cycle space (avoid transpose aliasing).
  const Vector uHat = cycleBasis * nHat;
  Matrix Qdd = cycleBasis * QN * cycleBasis.transpose();
  Qdd = 0.5 * (Qdd + Qdd.transpose().eval());
  const Matrix SigmaXU = SigmaXN * cycleBasis.transpose();

  // Shared Gaussian conditioning via linear solve.
  const Eigen::LDLT<Matrix> ldltQdd(Qdd);
  const Matrix gain = ldltQdd.solve(SigmaXU.transpose()).transpose();
  Matrix condCov = SigmaXX - gain * SigmaXU.transpose();
  condCov = 0.5 * (condCov + condCov.transpose().eval());

  Lattice lattice = Lattice::FromCovariance(Qdd, reduction);

  return PreparedConditioning{std::move(targetFloatValues),
                              targetKeys,
                              allEuclidean,
                              std::move(xHat),
                              dimX,
                              std::move(targetOffsets),
                              std::move(targetDims),
                              uHat,
                              std::move(SigmaXX),
                              std::move(SigmaXU),
                              gain,
                              std::move(condCov),
                              std::move(lattice)};
}

/// Choose a collision-free discrete mode key not used anywhere in the graph.
DiscreteKey makeCollisionFreeModeKey(const Values& floatValues,
                                     const KeyVector& targetKeys,
                                     const std::vector<AmbiguityEdge>& edges,
                                     size_t cardinality) {
  std::set<Key> usedKeys;
  for (const Key k : floatValues.keys()) {
    usedKeys.insert(k);
  }
  for (const Key k : targetKeys) {
    usedKeys.insert(k);
  }
  for (const auto& edge : edges) {
    usedKeys.insert(edge.key);
  }

  std::uint64_t idx = 0;
  while (usedKeys.count(Symbol('m', idx)) != 0) {
    ++idx;
  }
  return DiscreteKey(Symbol('m', idx), cardinality);
}

/// Build the MAP result from prepared conditioning (k=1 fast path or k=2).
GnssAmbiguityResult solveMapFromPrepared(const PreparedConditioning& prep,
                                         bool computeSecondBest) {
  GnssAmbiguityResult result;
  if (!computeSecondBest) {
    const LatticePoint best = prep.lattice.closestInteger(prep.uHat);
    result.integerCycles = best.coordinates;
    result.squaredDistance = best.squaredDistance;
  } else {
    const KClosestPointsResult top2 = prep.lattice.kClosestIntegers(prep.uHat, 2);
    result.integerCycles = top2.coordinates.row(0).transpose();
    result.squaredDistance = top2.squaredDistances(0);
    if (top2.size() >= 2) {
      result.secondSquaredDistance = top2.squaredDistances(1);
    }
  }
  const Vector deltaX = prep.gain * (result.integerCycles - prep.uHat);
  result.targetValues = retractTargets(prep, deltaX);
  result.targetState = stackTargetState(prep, result.targetValues);
  result.targetCovariance = prep.condCov;
  return result;
}

/// Reject hybrid target sets whose ambiguity edges contain any cycle within a
/// frequency band (including parallel edges and cycles formed by combinations
/// of fundamental basis rows), since fixing the cycle imposes an exact linear
/// constraint that makes the conditional covariance singular.
void validateHybridTargetsAcyclic(const std::vector<AmbiguityEdge>& edges,
                                  const KeyVector& targetKeys) {
  const std::set<Key> targetSet(targetKeys.begin(), targetKeys.end());
  std::map<size_t, std::vector<size_t>> targetBandEdges;
  for (size_t i = 0; i < edges.size(); ++i) {
    if (targetSet.count(edges[i].key)) {
      targetBandEdges[edges[i].frequencyIndex].push_back(i);
    }
  }

  const auto numEdges = static_cast<Eigen::Index>(edges.size());
  for (const auto& [freqIdx, bandEdgeIndices] : targetBandEdges) {
    if (bandEdgeIndices.size() < 2) continue;
    const AdjacencyList adj = buildBandAdjacency(edges, bandEdgeIndices);
    const SpanningForest forest = buildSpanningForest(adj, numEdges);
    if (bandEdgeIndices.size() > forest.treeEdges.size()) {
      throw std::invalid_argument(
          "AmbiguityGraph::resolveHybrid: targetKeys contain all ambiguity "
          "edges of a cycle within frequency band " +
          std::to_string(freqIdx) +
          ", making the conditional covariance singular; omit at least one "
          "edge per cycle or use resolve() for a positive-semidefinite "
          "covariance");
    }
  }
}

/// Factor the shared conditional covariance once into upper-triangular R with
/// R^T * R = Sigma_{x|u}^{-1}.
Matrix computeSharedSquareRootInformation(const Matrix& condCov) {
  const Eigen::Index dimX = condCov.rows();
  const Eigen::LLT<Matrix> lltCov(condCov);
  if (lltCov.info() != Eigen::Success) {
    throw std::runtime_error(
        "AmbiguityGraph::resolveHybrid: conditional covariance is not positive "
        "definite");
  }
  Matrix invCov = lltCov.solve(Matrix::Identity(dimX, dimX));
  invCov = 0.5 * (invCov + invCov.transpose().eval());
  const Eigen::LLT<Matrix> lltInfo(invCov);
  if (lltInfo.info() != Eigen::Success) {
    throw std::runtime_error(
        "AmbiguityGraph::resolveHybrid: conditional information is not "
        "positive definite");
  }
  return lltInfo.matrixU();
}

/// Construct P(x, m | Z) = P(x | m, Z) P(m | Z) as a HybridBayesNet using the
/// precomputed shared upper-triangular square-root information R, preserving
/// target order, joint cross-covariances, and the mode-to-candidate mapping.
HybridBayesNet buildHybridPosterior(const PreparedConditioning& prep,
                                    const Matrix& R,
                                    const KClosestPointsResult& kres,
                                    const KeyVector& targetKeys,
                                    const DiscreteKey& modeKey) {
  const size_t K = kres.size();
  const Eigen::Index dimX = prep.dimX;

  std::vector<Eigen::Index> offsets(targetKeys.size(), 0);
  for (size_t i = 1; i < targetKeys.size(); ++i) {
    offsets[i] = offsets[i - 1] + prep.targetDims[i - 1];
  }

  // For Euclidean targets, build the posterior in absolute coordinates (xHat +
  // delta) for backwards compatibility. For manifold targets (e.g. Pose3),
  // build the posterior directly in the tangent space around floatTargetValues
  // so it is consistent with R and free of Logmap singularities.
  Matrix dAll(dimX, static_cast<Eigen::Index>(K));
  for (size_t m = 0; m < K; ++m) {
    const Vector uMode =
        kres.coordinates.row(static_cast<Eigen::Index>(m)).transpose();
    const Vector deltaMode = prep.gain * (uMode - prep.uHat);
    const Vector meanMode =
        prep.allEuclidean ? Vector(prep.xHat + deltaMode) : deltaMode;
    dAll.col(static_cast<Eigen::Index>(m)) = R * meanMode;
  }

  // Emit one single-frontal HybridGaussianConditional per target key from the
  // upper-triangular blocks of R: P(x_i | x_{i+1}, ..., x_{p-1}, m, Z).
  HybridBayesNet posterior;
  for (size_t i = 0; i < targetKeys.size(); ++i) {
    const Eigen::Index rowOff = offsets[i];
    const Eigen::Index di = prep.targetDims[i];
    std::vector<std::pair<Key, Matrix>> rowTerms;
    rowTerms.reserve(targetKeys.size() - i);
    for (size_t j = i; j < targetKeys.size(); ++j) {
      rowTerms.emplace_back(
          targetKeys[j],
          R.block(rowOff, offsets[j], di, prep.targetDims[j]));
    }
    std::vector<GaussianConditional::shared_ptr> modeConditionals;
    modeConditionals.reserve(K);
    for (size_t m = 0; m < K; ++m) {
      const Vector dBlock =
          dAll.block(rowOff, static_cast<Eigen::Index>(m), di, 1);
      modeConditionals.push_back(
          std::make_shared<GaussianConditional>(rowTerms, 1, dBlock));
    }
    posterior.push_back(std::make_shared<HybridGaussianConditional>(
        modeKey, modeConditionals));
  }

  std::vector<double> weightsVec(K);
  for (size_t m = 0; m < K; ++m) {
    weightsVec[m] = kres.weights(static_cast<Eigen::Index>(m));
  }
  posterior.push_back(
      std::make_shared<DiscreteDistribution>(modeKey, weightsVec));
  return posterior;
}

/// Build the opt-in HybridBayesNet posterior P(x, m | Z) = P(x | m, Z) P(m | Z)
/// factoring the shared conditional covariance once.
GnssHybridAmbiguityResult solveHybridFromPrepared(
    const PreparedConditioning& prep, const Values& floatValues,
    const KeyVector& targetKeys, const std::vector<AmbiguityEdge>& edges,
    size_t kBest) {
  const KClosestPointsResult kres =
      prep.lattice.kClosestIntegers(prep.uHat, kBest);
  const DiscreteKey modeKey =
      makeCollisionFreeModeKey(floatValues, targetKeys, edges, kres.size());
  const Matrix R = computeSharedSquareRootInformation(prep.condCov);
  HybridBayesNet posterior =
      buildHybridPosterior(prep, R, kres, targetKeys, modeKey);

  return GnssHybridAmbiguityResult{std::move(posterior),
                                   modeKey,
                                   targetKeys,
                                   prep.targetFloatValues,
                                   !prep.allEuclidean,
                                   kres.coordinates,
                                   kres.squaredDistances};
}

// Validate Z-space PAR parameters.
void validatePartialParams(const GnssPartialAmbiguityParams& params) {
  if (!std::isfinite(params.minSuccessRate) || params.minSuccessRate < 0.0 ||
      params.minSuccessRate > 1.0) {
    throw std::invalid_argument(
        "AmbiguityGraph::resolvePartial: minSuccessRate must be in [0, 1]");
  }
  if (!std::isfinite(params.ratioThreshold) || params.ratioThreshold < 0.0) {
    throw std::invalid_argument(
        "AmbiguityGraph::resolvePartial: ratioThreshold must be finite and "
        "non-negative");
  }
  if (params.minFixed == 0) {
    throw std::invalid_argument(
        "AmbiguityGraph::resolvePartial: minFixed must be at least 1");
  }
}

// Perform Z-space Partial Ambiguity Resolution on prepared conditioning state.
GnssPartialAmbiguityResult solvePartialFromPrepared(
    const PreparedConditioning& prep,
    const GnssPartialAmbiguityParams& params) {
  validatePartialParams(params);
  const size_t n = prep.lattice.dimension();

  GnssPartialAmbiguityResult result;
  result.numTotal = n;
  result.targetState = prep.xHat;
  result.targetValues = prep.targetFloatValues;
  result.targetCovariance = prep.sigmaXX;

  if (n < params.minFixed) {
    return result;
  }

  // W is unimodular integer (|det W| = 1) with u = W^T * z, so z = W^{-T} * u.
  // Round W^{-1} to exact integers to avoid floating-point drift.
  const Matrix Winv =
      prep.lattice.unimodularTransform().inverse().array().round().matrix();
  const Matrix ZallT = Winv.transpose();
  const Vector zHat = ZallT * prep.uHat;
  const Matrix& G3 = prep.lattice.lowerTriangular();

  for (size_t k = 0; k <= n - params.minFixed; ++k) {
    const double ps = prep.lattice.bootstrappedSuccessRate(k);
    result.successRate = ps;
    if (ps < params.minSuccessRate) {
      continue;
    }

    const auto m = static_cast<Eigen::Index>(n - k);
    const Matrix G3_22 = G3.bottomRightCorner(m, m);
    const Vector zHat2 = zHat.tail(m);
    const Lattice subLattice = prep.lattice.reducedSuffix(k);

    const double threshold =
        params.ratioThresholdFn
            ? params.ratioThresholdFn(static_cast<size_t>(m), ps)
            : params.ratioThreshold;
    if (!std::isfinite(threshold) || threshold < 0.0) {
      throw std::invalid_argument(
          "AmbiguityGraph::resolvePartial: ratioThresholdFn must return a "
          "finite non-negative threshold");
    }

    Vector zFixed;
    double d0 = 0.0;
    double d1 = std::numeric_limits<double>::quiet_NaN();
    bool accepted = false;

    if (threshold > 0.0) {
      const KClosestPointsResult kres = subLattice.kClosestIntegers(zHat2, 2);
      zFixed = kres.coordinates.row(0).transpose();
      d0 = kres.squaredDistances(0);
      if (kres.size() >= 2) {
        d1 = kres.squaredDistances(1);
        accepted = (d1 > d0) && (d0 == 0.0 || d1 >= threshold * d0);
      } else {
        d1 = std::numeric_limits<double>::infinity();
        accepted = true;
      }
    } else {
      const LatticePoint best = subLattice.closestInteger(zHat2);
      zFixed = best.coordinates;
      d0 = best.squaredDistance;
      accepted = true;
    }

    result.squaredDistance = d0;
    result.secondSquaredDistance = d1;

    if (accepted) {
      // Q_{z2,z2}^{-1} = G3_22 * G3_22^T directly from lower-triangular G3.
      const Matrix Z2T = ZallT.bottomRows(m);
      const Matrix Sigma_xz2 = prep.sigmaXU * Z2T.transpose();
      const Matrix M = Sigma_xz2 * G3_22;
      result.fixed = true;
      result.numFixed = static_cast<size_t>(m);
      result.fixedZ = std::move(zFixed);
      result.zTransform = Z2T;
      const Vector deltaX = M * (G3_22.transpose() * (result.fixedZ - zHat2));
      result.targetValues = retractTargets(prep, deltaX);
      result.targetState = stackTargetState(prep, result.targetValues);
      Matrix cov = prep.sigmaXX - M * M.transpose();
      result.targetCovariance = 0.5 * (cov + cov.transpose().eval());
      return result;
    }
  }

  return result;
}

}  // namespace

/* ************************************************************************* */
// AmbiguityCutSpaceFactor
/* ************************************************************************* */
AmbiguityCutSpaceFactor::AmbiguityCutSpaceFactor(const KeyVector& ambiguityKeys,
                                                 const SharedNoiseModel& model,
                                                 double target)
    : Base(model, ambiguityKeys), target_(target) {
  if (ambiguityKeys.empty()) {
    throw std::invalid_argument(
        "AmbiguityCutSpaceFactor: ambiguityKeys must not be empty");
  }
}

void AmbiguityCutSpaceFactor::print(const std::string& s,
                                    const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ") << "AmbiguityCutSpaceFactor(";
  for (const Key k : keys()) {
    std::cout << keyFormatter(k) << " ";
  }
  std::cout << ") target = " << target_ << "\n";
  if (noiseModel_) noiseModel_->print("  noise model: ");
}

bool AmbiguityCutSpaceFactor::equals(const NonlinearFactor& expected,
                                     double tol) const {
  const auto* e = dynamic_cast<const AmbiguityCutSpaceFactor*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         std::abs(target_ - e->target_) <= tol;
}

Vector AmbiguityCutSpaceFactor::unwhitenedError(
    const Values& x, OptionalMatrixVecType H) const {
  double sum = 0.0;
  const size_t n = keys().size();
  if (H) {
    H->resize(n);
  }
  for (size_t i = 0; i < n; ++i) {
    sum += extractScalar(x, keys()[i]);
    if (H) {
      (*H)[i] = Matrix11::Ones();
    }
  }
  Vector1 error;
  error << (sum - target_);
  return error;
}

/* ************************************************************************* */
// Ambiguity edges and resolution results
/* ************************************************************************* */
void AmbiguityEdge::print(const std::string& s) const {
  std::cout << (s.empty() ? "" : s + " ") << "AmbiguityEdge("
            << DefaultKeyFormatter(key) << ", receiver=" << receiverIndex
            << ", satellite=" << satelliteIndex << ", frequency="
            << frequencyIndex << ")\n";
}

void GnssAmbiguityResult::print(const std::string& s) const {
  std::cout << (s.empty() ? "" : s + " ") << "GnssAmbiguityResult(\n"
            << "  integerCycles: " << integerCycles.transpose() << "\n";
  if (targetState.size() > 0) {
    std::cout << "  targetState: " << targetState.transpose() << "\n";
  } else if (!targetValues.empty()) {
    targetValues.print("  targetValues:");
  }
  std::cout << "  squaredDistance: " << squaredDistance << "\n";
  if (std::isfinite(secondSquaredDistance)) {
    std::cout << "  secondSquaredDistance: " << secondSquaredDistance << "\n";
  }
  std::cout << ")\n";
}

void GnssPartialAmbiguityParams::print(const std::string& s) const {
  std::cout << (s.empty() ? "" : s + " ") << "GnssPartialAmbiguityParams("
            << "minSuccessRate=" << minSuccessRate
            << ", ratioThreshold=" << ratioThreshold
            << ", minFixed=" << minFixed << ")\n";
}

double GnssPartialAmbiguityResult::ratio() const {
  if (!std::isfinite(secondSquaredDistance) &&
      !std::isinf(secondSquaredDistance)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  if (squaredDistance == 0.0) {
    return secondSquaredDistance > 0.0
               ? std::numeric_limits<double>::infinity()
               : std::numeric_limits<double>::quiet_NaN();
  }
  return secondSquaredDistance / squaredDistance;
}

void GnssPartialAmbiguityResult::print(const std::string& s) const {
  std::cout << (s.empty() ? "" : s + " ") << "GnssPartialAmbiguityResult(\n"
            << "  fixed: " << (fixed ? "true" : "false") << " (" << numFixed
            << "/" << numTotal << ")\n"
            << "  successRate: " << successRate << "\n"
            << "  squaredDistance: " << squaredDistance << "\n";
  if (std::isfinite(secondSquaredDistance)) {
    std::cout << "  secondSquaredDistance: " << secondSquaredDistance
              << " (ratio=" << ratio() << ")\n";
  }
  if (targetState.size() > 0) {
    std::cout << "  targetState: " << targetState.transpose() << "\n";
  } else if (!targetValues.empty()) {
    targetValues.print("  targetValues:");
  }
  std::cout << ")\n";
}

Vector GnssHybridAmbiguityResult::bieState() const {
  const size_t K = modeKey.second;
  if (K == 0 || targetKeys.empty()) {
    return Vector();
  }

  const DiscreteBayesNet discreteMarginal = posterior.discreteMarginal();
  Vector weightedMean;
  bool initialized = false;

  for (size_t m = 0; m < K; ++m) {
    DiscreteValues assignment;
    assignment[modeKey.first] = m;
    const double weight = discreteMarginal.evaluate(assignment);
    const VectorValues modeValues = posterior.optimize(assignment);

    Eigen::Index totalDim = 0;
    for (const Key k : targetKeys) {
      totalDim += modeValues.at(k).size();
    }
    if (!initialized) {
      weightedMean = Vector::Zero(totalDim);
      initialized = true;
    }
    Eigen::Index offset = 0;
    for (const Key k : targetKeys) {
      const Vector& v = modeValues.at(k);
      weightedMean.segment(offset, v.size()) += weight * v;
      offset += v.size();
    }
  }
  return weightedMean;
}

Values GnssHybridAmbiguityResult::bieValues() const {
  const Vector mean = bieState();
  if (mean.size() == 0 || targetKeys.empty()) {
    return Values();
  }
  VectorValues delta;
  Eigen::Index offset = 0;
  for (const Key k : targetKeys) {
    const auto d = static_cast<Eigen::Index>(floatTargetValues.at(k).dim());
    Vector deltaK = mean.segment(offset, d);
    if (!tangentSpace) {
      Vector floatVec;
      tryExtractEuclideanVector(floatTargetValues, k, &floatVec);
      deltaK -= floatVec;
    }
    delta.insert(k, deltaK);
    offset += d;
  }
  return floatTargetValues.retract(delta);
}

/* ************************************************************************* */
// AmbiguityGraph
/* ************************************************************************* */
AmbiguityGraph::AmbiguityGraph(const std::vector<AmbiguityEdge>& edges)
    : edges_(edges) {
  validateEdges(edges_);

  const auto numEdges = static_cast<Eigen::Index>(edges_.size());
  if (numEdges == 0) {
    cycleBasis_ = Matrix::Zero(0, 0);
    cutBasis_ = Matrix::Zero(0, 0);
    return;
  }

  std::map<size_t, std::vector<size_t>> freqGroups;
  for (size_t i = 0; i < edges_.size(); ++i) {
    freqGroups[edges_[i].frequencyIndex].push_back(i);
  }

  std::vector<Vector> cycleRows;
  std::vector<Vector> cutRows;

  for (const auto& [freqIdx, bandEdgeIndices] : freqGroups) {
    const AdjacencyList adj = buildBandAdjacency(edges_, bandEdgeIndices);

    SpanningForest forest = buildSpanningForest(adj, numEdges);
    treeEdgeIndices_.insert(treeEdgeIndices_.end(),
                            forest.treeEdgeOrder.begin(),
                            forest.treeEdgeOrder.end());
    for (auto& cutRow : forest.cutRows) {
      cutRows.push_back(std::move(cutRow));
    }

    std::vector<Vector> bandCycles =
        buildFundamentalCycles(edges_, bandEdgeIndices, forest, numEdges);
    for (auto& cycleRow : bandCycles) {
      cycleRows.push_back(std::move(cycleRow));
    }
  }

  cycleBasis_.resize(static_cast<Eigen::Index>(cycleRows.size()), numEdges);
  for (size_t i = 0; i < cycleRows.size(); ++i) {
    cycleBasis_.row(static_cast<Eigen::Index>(i)) = cycleRows[i];
  }
  cutBasis_.resize(static_cast<Eigen::Index>(cutRows.size()), numEdges);
  for (size_t i = 0; i < cutRows.size(); ++i) {
    cutBasis_.row(static_cast<Eigen::Index>(i)) = cutRows[i];
  }
}

void AmbiguityGraph::print(const std::string& s) const {
  std::cout << (s.empty() ? "" : s + " ") << "AmbiguityGraph(edges="
            << edges_.size() << ", cycles=" << cycleBasis_.rows()
            << ", cuts=" << cutBasis_.rows() << ")\n";
}

NonlinearFactorGraph AmbiguityGraph::cutSpaceFactors(double sigma) const {
  NonlinearFactorGraph factors;
  const auto noise = noiseModel::Isotropic::Sigma(1, sigma);
  for (Eigen::Index row = 0; row < cutBasis_.rows(); ++row) {
    KeyVector cutKeys;
    for (Eigen::Index col = 0; col < cutBasis_.cols(); ++col) {
      if (std::abs(cutBasis_(row, col)) > 0.5) {
        cutKeys.push_back(edges_[static_cast<size_t>(col)].key);
      }
    }
    if (!cutKeys.empty()) {
      factors.emplace_shared<AmbiguityCutSpaceFactor>(cutKeys, noise, 0.0);
    }
  }
  return factors;
}

GnssAmbiguityResult AmbiguityGraph::resolve(const NonlinearFactorGraph& graph,
                                            const Values& floatValues,
                                            const KeyVector& targetKeys,
                                            bool computeSecondBest,
                                            LatticeReduction reduction) const {
  const KeyVector uniqueKeys = buildUniqueQueryKeys(edges_, targetKeys);
  const Marginals marginals(graph, floatValues);
  const JointMarginal jm = marginals.jointMarginalCovariance(uniqueKeys);
  const PreparedConditioning prep = prepareConditioning(
      edges_, cycleBasis_, floatValues, targetKeys, jm, reduction);
  return solveMapFromPrepared(prep, computeSecondBest);
}

GnssAmbiguityResult AmbiguityGraph::resolve(const ISAM2& isam,
                                            const Values& floatValues,
                                            const KeyVector& targetKeys,
                                            bool computeSecondBest,
                                            LatticeReduction reduction) const {
  const KeyVector uniqueKeys = buildUniqueQueryKeys(edges_, targetKeys);
  const JointMarginal jm = isam.jointMarginalCovariance(uniqueKeys);
  const PreparedConditioning prep = prepareConditioning(
      edges_, cycleBasis_, floatValues, targetKeys, jm, reduction);
  return solveMapFromPrepared(prep, computeSecondBest);
}

GnssHybridAmbiguityResult AmbiguityGraph::resolveHybrid(
    const NonlinearFactorGraph& graph, const Values& floatValues,
    const KeyVector& targetKeys, size_t kBest,
    LatticeReduction reduction) const {
  if (kBest == 0) {
    throw std::invalid_argument(
        "AmbiguityGraph::resolveHybrid: kBest must be at least 1");
  }
  const KeyVector uniqueKeys = buildUniqueQueryKeys(edges_, targetKeys);
  validateHybridTargetsAcyclic(edges_, targetKeys);
  const Marginals marginals(graph, floatValues);
  const JointMarginal jm = marginals.jointMarginalCovariance(uniqueKeys);
  const PreparedConditioning prep = prepareConditioning(
      edges_, cycleBasis_, floatValues, targetKeys, jm, reduction);
  return solveHybridFromPrepared(prep, floatValues, targetKeys, edges_, kBest);
}

GnssHybridAmbiguityResult AmbiguityGraph::resolveHybrid(
    const ISAM2& isam, const Values& floatValues, const KeyVector& targetKeys,
    size_t kBest, LatticeReduction reduction) const {
  if (kBest == 0) {
    throw std::invalid_argument(
        "AmbiguityGraph::resolveHybrid: kBest must be at least 1");
  }
  const KeyVector uniqueKeys = buildUniqueQueryKeys(edges_, targetKeys);
  validateHybridTargetsAcyclic(edges_, targetKeys);
  const JointMarginal jm = isam.jointMarginalCovariance(uniqueKeys);
  const PreparedConditioning prep = prepareConditioning(
      edges_, cycleBasis_, floatValues, targetKeys, jm, reduction);
  return solveHybridFromPrepared(prep, floatValues, targetKeys, edges_, kBest);
}

GnssPartialAmbiguityResult AmbiguityGraph::resolvePartial(
    const NonlinearFactorGraph& graph, const Values& floatValues,
    const KeyVector& targetKeys,
    const GnssPartialAmbiguityParams& params) const {
  validatePartialParams(params);
  const KeyVector uniqueKeys = buildUniqueQueryKeys(edges_, targetKeys);
  const Marginals marginals(graph, floatValues);
  const JointMarginal jm = marginals.jointMarginalCovariance(uniqueKeys);
  const PreparedConditioning prep = prepareConditioning(
      edges_, cycleBasis_, floatValues, targetKeys, jm, params.reduction);
  return solvePartialFromPrepared(prep, params);
}

GnssPartialAmbiguityResult AmbiguityGraph::resolvePartial(
    const ISAM2& isam, const Values& floatValues, const KeyVector& targetKeys,
    const GnssPartialAmbiguityParams& params) const {
  validatePartialParams(params);
  const KeyVector uniqueKeys = buildUniqueQueryKeys(edges_, targetKeys);
  const JointMarginal jm = isam.jointMarginalCovariance(uniqueKeys);
  const PreparedConditioning prep = prepareConditioning(
      edges_, cycleBasis_, floatValues, targetKeys, jm, params.reduction);
  return solvePartialFromPrepared(prep, params);
}

}  // namespace gtsam
