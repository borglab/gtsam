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

#include <gtsam/geometry/Point3.h>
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
    sum += x.at<double>(keys()[i]);
    if (H) {
      (*H)[i] = Matrix11::Ones();
    }
  }
  Vector1 error;
  error << (sum - target_);
  return error;
}

/* ************************************************************************* */
// AmbiguityGraph
/* ************************************************************************* */
AmbiguityGraph::AmbiguityGraph(const std::vector<AmbiguityEdge>& edges)
    : edges_(edges) {
  const auto m = static_cast<Eigen::Index>(edges_.size());
  if (m == 0) {
    cycleBasis_ = Matrix::Zero(0, 0);
    cutBasis_ = Matrix::Zero(0, 0);
    return;
  }

  // Group edge indices by frequency band (each band is an independent
  // bipartite multigraph between receiver vertices and satellite vertices).
  std::map<size_t, std::vector<size_t>> freqGroups;
  for (size_t i = 0; i < edges_.size(); ++i) {
    freqGroups[edges_[i].frequencyIndex].push_back(i);
  }

  std::vector<Vector> cycleRows;
  std::vector<Vector> cutRows;

  for (const auto& [freqIdx, edgeIndices] : freqGroups) {
    // Encode vertices in this band as: receiver r -> 2*r, satellite s -> 2*s+1.
    // (Even IDs = receivers, odd IDs = satellites.)
    std::map<size_t, std::vector<std::pair<size_t, size_t>>> adj;
    for (const size_t eIdx : edgeIndices) {
      const size_t u = 2 * edges_[eIdx].receiverIndex;
      const size_t v = 2 * edges_[eIdx].satelliteIndex + 1;
      adj[u].emplace_back(v, eIdx);
      adj[v].emplace_back(u, eIdx);
    }

    // BFS spanning forest over all vertices in this frequency band.
    std::set<size_t> visited;
    std::map<size_t, size_t> parentVertex;
    std::map<size_t, size_t> parentEdge;
    std::map<size_t, size_t> depth;
    std::set<size_t> treeEdges;

    for (const auto& [startV, neighbors] : adj) {
      if (visited.count(startV)) continue;

      // Drop the root vertex of each component from cutRows (linearly
      // dependent on the other vertices in the component).
      visited.insert(startV);
      depth[startV] = 0;
      std::queue<size_t> q;
      q.push(startV);

      while (!q.empty()) {
        const size_t cur = q.front();
        q.pop();
        for (const auto& [nbr, eIdx] : adj[cur]) {
          if (!visited.count(nbr)) {
            visited.insert(nbr);
            parentVertex[nbr] = cur;
            parentEdge[nbr] = eIdx;
            depth[nbr] = depth[cur] + 1;
            treeEdges.insert(eIdx);
            treeEdgeIndices_.push_back(eIdx);
            q.push(nbr);
          }
        }
        if (cur != startV) {
          Vector cutRow = Vector::Zero(m);
          for (const auto& [nbr, eIdx] : adj[cur]) {
            cutRow(static_cast<Eigen::Index>(eIdx)) = 1.0;
          }
          cutRows.push_back(std::move(cutRow));
        }
      }
    }

    // Every non-tree chord defines one exact fundamental integer cycle.
    for (const size_t eIdx : edgeIndices) {
      if (treeEdges.count(eIdx)) continue;

      const size_t u = 2 * edges_[eIdx].receiverIndex;      // even (receiver)
      const size_t v = 2 * edges_[eIdx].satelliteIndex + 1; // odd (satellite)

      Vector cycleRow = Vector::Zero(m);
      cycleRow(static_cast<Eigen::Index>(eIdx)) = 1.0;

      // Walk tree path from v back to u via lowest common ancestor.
      std::vector<std::pair<size_t, size_t>> upFromV;
      std::vector<std::pair<size_t, size_t>> upFromU;
      size_t av = v;
      size_t au = u;
      while (depth[av] > depth[au]) {
        upFromV.emplace_back(av, parentEdge[av]);
        av = parentVertex[av];
      }
      while (depth[au] > depth[av]) {
        upFromU.emplace_back(au, parentEdge[au]);
        au = parentVertex[au];
      }
      while (av != au) {
        upFromV.emplace_back(av, parentEdge[av]);
        av = parentVertex[av];
        upFromU.emplace_back(au, parentEdge[au]);
        au = parentVertex[au];
      }

      // Walking satellite (odd) -> receiver (even) gets -1;
      // walking receiver (even) -> satellite (odd) gets +1.
      for (const auto& [fromV, te] : upFromV) {
        cycleRow(static_cast<Eigen::Index>(te)) =
            (fromV % 2 == 1) ? -1.0 : 1.0;
      }
      for (auto it = upFromU.rbegin(); it != upFromU.rend(); ++it) {
        const size_t toV = it->first;
        const size_t te = it->second;
        cycleRow(static_cast<Eigen::Index>(te)) = (toV % 2 == 0) ? -1.0 : 1.0;
      }

      cycleRows.push_back(std::move(cycleRow));
    }
  }

  cycleBasis_.resize(static_cast<Eigen::Index>(cycleRows.size()), m);
  for (size_t i = 0; i < cycleRows.size(); ++i) {
    cycleBasis_.row(static_cast<Eigen::Index>(i)) = cycleRows[i];
  }
  cutBasis_.resize(static_cast<Eigen::Index>(cutRows.size()), m);
  for (size_t i = 0; i < cutRows.size(); ++i) {
    cutBasis_.row(static_cast<Eigen::Index>(i)) = cutRows[i];
  }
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

GnssHybridAmbiguityResult AmbiguityGraph::resolve(
    const NonlinearFactorGraph& graph, const Values& floatValues,
    const KeyVector& targetKeys, size_t kBest,
    LatticeReduction reduction) const {
  if (edges_.empty()) {
    throw std::invalid_argument(
        "AmbiguityGraph::resolve: ambiguity graph has no edges");
  }
  KeyVector jointKeys = targetKeys;
  jointKeys.reserve(targetKeys.size() + edges_.size());
  for (const auto& e : edges_) {
    jointKeys.push_back(e.key);
  }
  const Marginals marginals(graph, floatValues);
  const Matrix jointCov =
      marginals.jointMarginalCovariance(jointKeys).fullMatrix();
  return resolveFromJointCovariance(floatValues, targetKeys, jointCov, kBest,
                                    reduction);
}

GnssHybridAmbiguityResult AmbiguityGraph::resolve(
    const ISAM2& isam, const Values& floatValues, const KeyVector& targetKeys,
    size_t kBest, LatticeReduction reduction) const {
  if (edges_.empty()) {
    throw std::invalid_argument(
        "AmbiguityGraph::resolve: ambiguity graph has no edges");
  }
  KeyVector jointKeys = targetKeys;
  jointKeys.reserve(targetKeys.size() + edges_.size());
  for (const auto& e : edges_) {
    jointKeys.push_back(e.key);
  }
  const Matrix jointCov = isam.jointMarginalCovariance(jointKeys).fullMatrix();
  return resolveFromJointCovariance(floatValues, targetKeys, jointCov, kBest,
                                    reduction);
}

GnssHybridAmbiguityResult AmbiguityGraph::resolveFromJointCovariance(
    const Values& floatValues, const KeyVector& targetKeys,
    const Matrix& jointCov, size_t kBest, LatticeReduction reduction) const {
  const auto m = static_cast<Eigen::Index>(edges_.size());

  // Stack target continuous state vector x_hat (handles both C++ Point3 and
  // Python-inserted GenericValue<Vector> / GenericValue<double>).
  std::vector<Vector> xParts;
  Eigen::Index dimX = 0;
  for (const Key k : targetKeys) {
    const Value& val = floatValues.at(k);
    if (const auto* p3 = dynamic_cast<const GenericValue<Point3>*>(&val)) {
      const Vector3 p = p3->value();
      xParts.push_back(p);
      dimX += 3;
    } else if (const auto* v =
                   dynamic_cast<const GenericValue<Vector>*>(&val)) {
      dimX += v->value().size();
      xParts.push_back(v->value());
    } else if (const auto* d =
                   dynamic_cast<const GenericValue<double>*>(&val)) {
      Vector1 v1;
      v1 << d->value();
      xParts.push_back(v1);
      dimX += 1;
    } else {
      throw std::invalid_argument(
          "AmbiguityGraph::resolve: targetKeys must have Point3, double, or "
          "Vector values");
    }
  }

  Vector xHat(dimX);
  Eigen::Index offset = 0;
  for (const Vector& part : xParts) {
    xHat.segment(offset, part.size()) = part;
    offset += part.size();
  }

  Vector nHat(m);
  for (size_t i = 0; i < edges_.size(); ++i) {
    nHat(static_cast<Eigen::Index>(i)) = floatValues.at<double>(edges_[i].key);
  }

  const Matrix SigmaXX = jointCov.topLeftCorner(dimX, dimX);
  const Matrix SigmaXN = jointCov.topRightCorner(dimX, m);
  const Matrix QN = jointCov.bottomRightCorner(m, m);

  // Project onto observable integer cycle space.
  const Vector uHat = cycleBasis_ * nHat;
  Matrix Qdd = cycleBasis_ * QN * cycleBasis_.transpose();
  Qdd = 0.5 * (Qdd + Qdd.transpose());
  const Matrix SigmaXU = SigmaXN * cycleBasis_.transpose();

  // Exact K-best integer search via gtsam::Lattice.
  const Lattice lattice = Lattice::FromCovariance(Qdd, reduction);
  const KClosestPointsResult kres = lattice.kClosestIntegers(uHat, kBest);

  // Conditional Gaussian mixture over target continuous state x.
  const Eigen::LDLT<Matrix> ldltQdd(Qdd);
  const Matrix gain = ldltQdd.solve(SigmaXU.transpose()).transpose();
  Matrix condCov = SigmaXX - gain * SigmaXU.transpose();
  condCov = 0.5 * (condCov + condCov.transpose());

  const auto K = static_cast<Eigen::Index>(kres.size());
  Matrix modeStates(K, dimX);
  for (Eigen::Index k = 0; k < K; ++k) {
    const Vector du = kres.coordinates.row(k).transpose() - uHat;
    modeStates.row(k) = (xHat + gain * du).transpose();
  }

  const Vector mapState =
      (K > 0) ? Vector(modeStates.row(0).transpose()) : xHat;
  const Vector bieState =
      (K > 0) ? Vector(modeStates.transpose() * kres.weights) : xHat;

  return GnssHybridAmbiguityResult{
      cycleBasis_, uHat,     Qdd,        lattice.unimodularTransform(),
      kres,        xHat,     SigmaXX,    modeStates,
      condCov,     mapState, bieState};
}

}  // namespace gtsam
