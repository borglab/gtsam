/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   testAmbiguityGraph.cpp
 *  @author Frank Dellaert
 *  @brief  Unit tests for AmbiguityCutSpaceFactor and AmbiguityGraph
 *          (bipartite cycle/cut basis, cycle slips, and Lattice-backed batch
 *          and ISAM2 integer ambiguity resolution).
 *  @date   December 12, 2026
 **/

#include <CppUnitLite/TestHarness.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/AmbiguityGraph.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <vector>

using namespace gtsam;
using symbol_shorthand::N;  // carrier-phase ambiguity [cycles]
using symbol_shorthand::X;  // rover ECEF position [m]

namespace {

constexpr double kLambdaL1 = gnss::C_LIGHT / 1575.42e6;

std::vector<Point3> makeConstellation(size_t numSats, double epochShift = 0.0) {
  std::vector<Point3> sats;
  sats.reserve(numSats);
  const double rOrb = 26560000.0;
  for (size_t s = 0; s < numSats; ++s) {
    const double az = 2.0 * M_PI * static_cast<double>(s) /
                          static_cast<double>(numSats) +
                      0.18 * epochShift;
    const double el =
        0.35 + 0.09 * static_cast<double>(s % 4) + 0.03 * epochShift;
    const double rxy = rOrb * std::cos(el);
    sats.emplace_back(rxy * std::cos(az), rxy * std::sin(az),
                      rOrb * std::sin(el));
  }
  return sats;
}

}  // namespace

/* ************************************************************************* */
// Verifies AmbiguityCutSpaceFactor residual, Jacobians, clone, and equals.
TEST(AmbiguityGraph, CutSpaceFactorResidualAndJacobians) {
  const KeyVector keys = {N(0), N(1), N(2), N(3)};
  const AmbiguityCutSpaceFactor factor(keys, noiseModel::Unit::Create(1), 2.5);

  Values values;
  values.insert(N(0), 1.0);
  values.insert(N(1), -0.5);
  values.insert(N(2), 3.0);
  values.insert(N(3), 0.25);

  std::vector<Matrix> H;
  const Vector err = factor.unwhitenedError(values, &H);
  DOUBLES_EQUAL(1.0 - 0.5 + 3.0 + 0.25 - 2.5, err(0), 1e-12);
  LONGS_EQUAL(4, H.size());
  for (size_t i = 0; i < 4; ++i) {
    EXPECT(assert_equal(Matrix11::Ones(), H[i], 1e-12));
  }
  const auto cloned = factor.clone();
  EXPECT(factor.equals(*cloned));
}

/* ************************************************************************* */
// Verifies D * B^T == 0 and exact cycle/cut ranks for multi-rover, dual-freq,
// and cycle-slip parallel-edge multigraphs.
TEST(AmbiguityGraph, MultiRoverDualFreqAndCycleSlipOrthogonality) {
  // R = 3 receivers, S = 5 satellites, F = 2 frequencies, plus 1 cycle slip.
  const size_t R = 3;
  const size_t S = 5;
  const size_t F = 2;

  std::vector<AmbiguityEdge> edges;
  for (size_t f = 0; f < F; ++f) {
    for (size_t r = 0; r < R; ++r) {
      for (size_t s = 0; s < S; ++s) {
        edges.emplace_back(r, s, f, N(edges.size()));
      }
    }
  }
  // Parallel edge (cycle slip) on (r=1, s=2, f=0):
  edges.emplace_back(1, 2, 0, N(edges.size()));

  const AmbiguityGraph ambGraph(edges);
  const long expectedCycles = static_cast<long>(F * (R - 1) * (S - 1) + 1);
  const long expectedCuts = static_cast<long>(F * (R + S - 1));
  LONGS_EQUAL(expectedCycles, ambGraph.cycleBasis().rows());
  LONGS_EQUAL(expectedCuts, ambGraph.cutBasis().rows());
  LONGS_EQUAL(expectedCuts, static_cast<long>(ambGraph.treeEdgeIndices().size()));

  const Matrix zeroOrth = Matrix::Zero(expectedCycles, expectedCuts);
  const Matrix orthProd = ambGraph.cycleBasis() * ambGraph.cutBasis().transpose();
  EXPECT(assert_equal(zeroOrth, orthProd, 1e-12));

  const NonlinearFactorGraph cutFactors = ambGraph.cutSpaceFactors(1.0);
  LONGS_EQUAL(expectedCuts, static_cast<long>(cutFactors.size()));
}

/* ************************************************************************* */
// Verifies AmbiguityGraph::resolve() recovers exact DD integers and millimeter
// rover position for both batch NonlinearFactorGraph and incremental ISAM2.
TEST(AmbiguityGraph, BatchAndIsam2ResolveDoubleDifferenceRtk) {
  // 2 receivers (base + rover), S = 7 satellites, T = 3 epochs using the
  // existing DoubleDifferencePseudorangeFactor + DoubleDifferenceCarrierPhaseFactor.
  // Verifies AmbiguityGraph::resolve() on BOTH batch NonlinearFactorGraph and
  // incremental ISAM2 recovers the exact integer ambiguities and millimeter
  // rover position.
  const size_t S = 7;
  const size_t T = 3;
  const Point3 basePos(1112000.0, -4840000.0, 3980000.0);
  const Point3 roverPos(1112140.2, -4840095.6, 3980052.4);

  // Represent each satellite's between-receiver SD ambiguity N_sd(s) by
  // pairing (r=0, s) [pinned to 0] and (r=1, s) [N(s)] in a K_{2, S} graph.
  // Its cycle basis D has (S - 1) exact DD rows N(s) - N(0).
  std::vector<AmbiguityEdge> edges;
  std::vector<int> trueN(S, 0);
  for (size_t s = 0; s < S; ++s) {
    edges.emplace_back(0, s, 0, N(100 + s));  // base reference edges (pinned 0)
    edges.emplace_back(1, s, 0, N(s));        // rover SD ambiguity edges
    trueN[s] = static_cast<int>(4 * s) - 9;
  }

  const AmbiguityGraph ambGraph(edges);
  NonlinearFactorGraph batchGraph;
  Values batchInit;

  ISAM2Params isamParams;
  isamParams.factorization = ISAM2Params::QR;
  ISAM2 isam(isamParams);

  const Point3 initRover = roverPos + Vector3(1.5, -1.2, 0.9);
  batchInit.insert(X(1), initRover);
  for (size_t s = 0; s < S; ++s) {
    batchInit.insert(N(100 + s), 0.0);
    batchInit.insert(N(s), 0.0);
    batchGraph.emplace_shared<PriorFactor<double>>(
        N(100 + s), 0.0, noiseModel::Isotropic::Sigma(1, 1e-6));
  }
  // Pin reference satellite ambiguity N(0) to remove the receiver-clock gauge.
  batchGraph.emplace_shared<PriorFactor<double>>(
      N(0), 0.0, noiseModel::Isotropic::Sigma(1, 1.0));

  for (size_t t = 0; t < T; ++t) {
    const auto sats = makeConstellation(S, static_cast<double>(t));
    Point3 e;
    const double rhoBase0 = gnss::geodist(sats[0], basePos, e);
    const double rhoRover0 = gnss::geodist(sats[0], roverPos, e);

    NonlinearFactorGraph stepGraph;
    Values stepInit;
    if (t == 0) {
      stepInit = batchInit;
      stepGraph.push_back(batchGraph);
    }

    for (size_t s = 1; s < S; ++s) {
      const double rhoBaseS = gnss::geodist(sats[s], basePos, e);
      const double rhoRoverS = gnss::geodist(sats[s], roverPos, e);
      const double ds = static_cast<double>(s);
      const double dt = static_cast<double>(t);
      const double noiseC = 0.15 * std::sin(2.1 * ds + 3.1 * dt);
      const double noiseP = 0.0015 * std::cos(1.7 * ds + 2.3 * dt);

      const auto fPr = std::make_shared<DoubleDifferencePseudorangeFactor>(
          X(1), rhoRover0, rhoBase0, rhoRoverS + noiseC, rhoBaseS, sats[0],
          sats[s], sats[0], sats[s], basePos,
          noiseModel::Isotropic::Sigma(1, 0.5));
      const auto fCp = std::make_shared<DoubleDifferenceCarrierPhaseFactor>(
          X(1), N(0), N(s), rhoRover0 + kLambdaL1 * trueN[0], rhoBase0,
          rhoRoverS + kLambdaL1 * trueN[s] + noiseP, rhoBaseS, sats[0], sats[s],
          sats[0], sats[s], basePos, kLambdaL1,
          noiseModel::Isotropic::Sigma(1, 0.004));
      batchGraph.push_back(fPr);
      batchGraph.push_back(fCp);
      stepGraph.push_back(fPr);
      stepGraph.push_back(fCp);
    }
    isam.update(stepGraph, stepInit);
  }

  const Values batchEst = GaussNewtonOptimizer(batchGraph, batchInit).optimize();
  const Values isamEst = isam.calculateEstimate();

  const GnssHybridAmbiguityResult resBatch =
      ambGraph.resolve(batchGraph, batchEst, KeyVector{X(1)}, 20);
  const GnssHybridAmbiguityResult resIsam =
      ambGraph.resolve(isam, isamEst, KeyVector{X(1)}, 20);

  Vector trueEdgeN = Vector::Zero(static_cast<Eigen::Index>(edges.size()));
  for (size_t s = 0; s < S; ++s) {
    trueEdgeN(static_cast<Eigen::Index>(2 * s + 1)) =
        static_cast<double>(trueN[s]);
  }
  const Vector trueCycles = ambGraph.cycleBasis() * trueEdgeN;

  EXPECT(assert_equal(trueCycles,
                      Vector(resBatch.lattice.coordinates.row(0).transpose()),
                      1e-9));
  EXPECT(assert_equal(trueCycles,
                      Vector(resIsam.lattice.coordinates.row(0).transpose()),
                      1e-9));
  EXPECT(resBatch.lattice.weights(0) > 0.99);
  EXPECT(resIsam.lattice.weights(0) > 0.99);
  EXPECT((resBatch.mapState - Vector3(roverPos)).norm() < 0.01);
  EXPECT((resIsam.mapState - Vector3(roverPos)).norm() < 0.01);
  EXPECT(assert_equal(resBatch.mapState, resIsam.mapState, 1e-4));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
