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
 *          (bipartite cycle/cut basis, cycle slips, MAP-default and opt-in
 *          hybrid Lattice-backed batch and ISAM2 integer ambiguity resolution).
 *  @date   December 12, 2026
 **/

#include <CppUnitLite/TestHarness.h>
#include <gtsam/discrete/DiscreteValues.h>
#include <gtsam/hybrid/HybridValues.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/navigation/AmbiguityGraph.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <random>
#include <stdexcept>
#include <vector>

using namespace gtsam;
using symbol_shorthand::N;  // carrier-phase ambiguity [cycles]
using symbol_shorthand::X;  // rover ECEF position / target state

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
  const Eigen::Index expectedCycles = F * (R - 1) * (S - 1) + 1;
  const Eigen::Index expectedCuts = F * (R + S - 1);
  LONGS_EQUAL(expectedCycles, ambGraph.cycleBasis().rows());
  LONGS_EQUAL(expectedCuts, ambGraph.cutBasis().rows());
  LONGS_EQUAL(expectedCuts, ambGraph.treeEdgeIndices().size());

  const Matrix zeroOrth = Matrix::Zero(expectedCycles, expectedCuts);
  const Matrix orthProd =
      ambGraph.cycleBasis() * ambGraph.cutBasis().transpose();
  EXPECT(assert_equal(zeroOrth, orthProd, 1e-12));

  const NonlinearFactorGraph cutFactors = ambGraph.cutSpaceFactors(1.0);
  LONGS_EQUAL(expectedCuts, cutFactors.size());
}

/* ************************************************************************* */
// Verifies MAP resolve() and opt-in resolveHybrid() recover exact DD integers
// and millimeter rover position for both batch NonlinearFactorGraph and ISAM2.
TEST(AmbiguityGraph, BatchAndIsam2ResolveDoubleDifferenceRtk) {
  const size_t S = 7;
  const size_t T = 3;
  const Point3 basePos(1112000.0, -4840000.0, 3980000.0);
  const Point3 roverPos(1112140.2, -4840095.6, 3980052.4);

  std::vector<AmbiguityEdge> edges;
  std::vector<int> trueN(S, 0);
  for (size_t s = 0; s < S; ++s) {
    edges.emplace_back(0, s, 0, N(100 + s));
    edges.emplace_back(1, s, 0, N(s));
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
  batchGraph.emplace_shared<PriorFactor<double>>(
      N(0), 0.0, noiseModel::Isotropic::Sigma(1, 1.0));

  for (size_t t = 0; t < T; ++t) {
    const auto sats = makeConstellation(S, static_cast<double>(t));
    const double rhoBase0 = gnss::geometricRange(sats[0], basePos);
    const double rhoRover0 = gnss::geometricRange(sats[0], roverPos);

    NonlinearFactorGraph stepGraph;
    Values stepInit;
    if (t == 0) {
      stepInit = batchInit;
      stepGraph.push_back(batchGraph);
    }

    const auto fPr = std::make_shared<DoubleDifferencePseudorangeFactor>(X(1));
    fPr->add({basePos, sats[0], sats[0]}, rhoRover0 - rhoBase0, 0.0);
    const auto fCp = std::make_shared<DoubleDifferenceCarrierPhaseFactor>(X(1));
    fCp->add(N(0), {gnss::CdmaSignal::GpsL1, basePos, sats[0], sats[0]},
             rhoRover0 + kLambdaL1 * trueN[0] - rhoBase0, 0.0);

    for (size_t s = 1; s < S; ++s) {
      const double rhoBaseS = gnss::geometricRange(sats[s], basePos);
      const double rhoRoverS = gnss::geometricRange(sats[s], roverPos);
      const double ds = static_cast<double>(s);
      const double dt = static_cast<double>(t);
      const double noiseC = 0.15 * std::sin(2.1 * ds + 3.1 * dt);
      const double noiseP = 0.0015 * std::cos(1.7 * ds + 2.3 * dt);

      fPr->add({basePos, sats[s], sats[s]}, rhoRoverS + noiseC - rhoBaseS, 0.5);
      fCp->add(N(s), {gnss::CdmaSignal::GpsL1, basePos, sats[s], sats[s]},
               rhoRoverS + kLambdaL1 * trueN[s] + noiseP - rhoBaseS, 0.004);
    }
    batchGraph.push_back(fPr);
    batchGraph.push_back(fCp);
    stepGraph.push_back(fPr);
    stepGraph.push_back(fCp);
    isam.update(stepGraph, stepInit);
  }

  const Values batchEst = GaussNewtonOptimizer(batchGraph, batchInit).optimize();
  const Values isamEst = isam.calculateEstimate();

  Vector trueEdgeN = Vector::Zero(static_cast<Eigen::Index>(edges.size()));
  for (size_t s = 0; s < S; ++s) {
    trueEdgeN(static_cast<Eigen::Index>(2 * s + 1)) =
        static_cast<double>(trueN[s]);
  }
  const Vector trueCycles = ambGraph.cycleBasis() * trueEdgeN;

  // Fast MAP path (computeSecondBest = false -> secondSquaredDistance is NaN).
  const GnssAmbiguityResult mapBatch =
      ambGraph.resolve(batchGraph, batchEst, KeyVector{X(1)});
  const GnssAmbiguityResult mapIsam =
      ambGraph.resolve(isam, isamEst, KeyVector{X(1)});

  EXPECT(std::isnan(mapBatch.secondSquaredDistance));
  EXPECT(std::isnan(mapIsam.secondSquaredDistance));
  EXPECT(assert_equal(trueCycles, mapBatch.integerCycles, 1e-9));
  EXPECT(assert_equal(trueCycles, mapIsam.integerCycles, 1e-9));
  EXPECT((mapBatch.targetState - Vector3(roverPos)).norm() < 0.01);
  EXPECT((mapIsam.targetState - Vector3(roverPos)).norm() < 0.01);
  EXPECT(assert_equal(mapBatch.targetState, mapIsam.targetState, 1e-4));
  EXPECT(assert_equal(mapBatch.targetCovariance,
                      mapBatch.targetCovariance.transpose().eval(), 1e-12));

  // Runner-up squared distance requested explicitly without building mixture.
  const GnssAmbiguityResult mapBatch2 =
      ambGraph.resolve(batchGraph, batchEst, KeyVector{X(1)}, true);
  EXPECT(std::isfinite(mapBatch2.secondSquaredDistance));
  EXPECT(mapBatch2.secondSquaredDistance > mapBatch2.squaredDistance);
  EXPECT(assert_equal(mapBatch.integerCycles, mapBatch2.integerCycles, 1e-12));
  EXPECT(assert_equal(mapBatch.targetState, mapBatch2.targetState, 1e-12));

  // Opt-in hybrid resolution must agree with MAP on the unique best mode.
  const GnssHybridAmbiguityResult hybBatch =
      ambGraph.resolveHybrid(batchGraph, batchEst, KeyVector{X(1)}, 20);
  const GnssHybridAmbiguityResult hybIsam =
      ambGraph.resolveHybrid(isam, isamEst, KeyVector{X(1)}, 20);

  EXPECT(assert_equal(trueCycles,
                      Vector(hybBatch.integerCandidates.row(0).transpose()),
                      1e-9));
  EXPECT(assert_equal(trueCycles,
                      Vector(hybIsam.integerCandidates.row(0).transpose()),
                      1e-9));
  DOUBLES_EQUAL(mapBatch2.squaredDistance, hybBatch.squaredDistances(0), 1e-10);
  DOUBLES_EQUAL(mapBatch2.secondSquaredDistance, hybBatch.squaredDistances(1),
                1e-10);

  const DiscreteValues mpeBatch = hybBatch.posterior.mpe();
  const DiscreteValues mpeIsam = hybIsam.posterior.mpe();
  LONGS_EQUAL(0, static_cast<long>(mpeBatch.at(hybBatch.modeKey.first)));
  LONGS_EQUAL(0, static_cast<long>(mpeIsam.at(hybIsam.modeKey.first)));

  const HybridValues optBatch = hybBatch.posterior.optimize();
  const HybridValues optIsam = hybIsam.posterior.optimize();
  EXPECT(assert_equal(mapBatch.targetState, optBatch.continuous().at(X(1)), 1e-9));
  EXPECT(assert_equal(mapIsam.targetState, optIsam.continuous().at(X(1)), 1e-9));
  EXPECT(assert_equal(mapBatch.targetState, hybBatch.bieState(), 1e-6));
  EXPECT(assert_equal(mapIsam.targetState, hybIsam.bieState(), 1e-6));
}

/* ************************************************************************* */
// Hard constraints can leave no variance for some ambiguities and targets, or
// for combinations of them. All of them still resolve, also if the roundoff of
// a large float covariance hides which combinations are held.
TEST(AmbiguityGraph, ResolveWithHardConstraints) {
  std::vector<AmbiguityEdge> edges;
  for (size_t s = 0; s < 3; ++s) {
    edges.emplace_back(0, s, 0, N(10 + s));
    edges.emplace_back(1, s, 0, N(s));
  }
  const AmbiguityGraph ambiguityGraph(edges);
  const auto hard = noiseModel::Constrained::All(1);
  const auto noise = noiseModel::Isotropic::Sigma(1, 0.1);

  for (const double floatSigma : {0.1, 3e3}) {
    // Hold all ambiguities but N(0), which is 3. Then X(1) is N(0) + 0.5, X(2)
    // is held as well, and X(3) is held at 0.4 * X(1).
    NonlinearFactorGraph graph;
    for (size_t s = 0; s < 3; ++s) graph.addPrior(N(10 + s), 0.0, hard);
    graph.addPrior(N(0), 2.8, noiseModel::Isotropic::Sigma(1, floatSigma));
    graph.addPrior(N(1), -7.0, hard);
    graph.addPrior(N(2), 4.0, hard);
    graph.addPrior(X(2), 1.0, hard);
    graph.emplace_shared<BetweenFactor<double>>(N(0), X(1), 0.5, noise);
    Values values;
    for (const Key key : graph.keys()) values.insert(key, 0.0);
    values.insert(X(3), 0.0);
    graph.emplace_shared<LinearContainerFactor>(
        JacobianFactor(X(1), Matrix{{0.4}}, X(3), Matrix{{-1.0}}, Vector1(0.0),
                       hard),
        values);
    values = GaussNewtonOptimizer(graph, values).optimize();

    const KeyVector targetKeys{X(1), X(2), X(3)};
    const Matrix expectedCov{
        {0.01, 0.0, 0.004}, {0.0, 0.0, 0.0}, {0.004, 0.0, 0.0016}};
    const auto map = ambiguityGraph.resolve(graph, values, targetKeys);
    EXPECT(assert_equal(Vector3(3.5, 1.0, 1.4), map.targetState, 1e-6));
    EXPECT(assert_equal(expectedCov, map.targetCovariance, 1e-6));

    // The hybrid posterior is a density, so it keeps a tiny variance.
    const auto hybrid = ambiguityGraph.resolveHybrid(graph, values, targetKeys);
    DiscreteValues mode;
    mode[hybrid.modeKey.first] = 0;
    const GaussianBayesNet best = hybrid.posterior.choose(mode);
    EXPECT(assert_equal(Vector1(3.5), best.optimize().at(X(1)), 1e-6));
    const Matrix U = best.matrix(Ordering(targetKeys)).first.inverse();
    EXPECT(assert_equal(expectedCov, U * U.transpose(), 1e-7));
  }

  // The roundoff of large ambiguities does not add to the squared distance.
  const std::vector<AmbiguityEdge> parallel = {
      AmbiguityEdge(0, 0, 0, N(0)),
      AmbiguityEdge(0, 0, 0, N(1)),
  };
  const double difference = 98765432.0;
  NonlinearFactorGraph graph;
  graph.addPrior(N(0), 123456789.3, noise);
  graph.emplace_shared<BetweenFactor<double>>(N(0), N(1), difference, hard);
  Values values;
  values.insert(N(0), 123456789.3);
  values.insert(N(1), 123456789.3 + difference);
  const auto map =
      AmbiguityGraph(parallel).resolve(graph, values, KeyVector{N(0)});
  DOUBLES_EQUAL(difference, std::abs(map.integerCycles(0)), 0.0);
  DOUBLES_EQUAL(0.0, map.squaredDistance, 1e-3);
}

/* ************************************************************************* */
// Hard constraints can tie a target to the ambiguities. Then the integers leave
// no variance for it, also if weak priors cause a large roundoff.
TEST(AmbiguityGraph, HybridWithTargetHeldByAmbiguities) {
  const std::vector<AmbiguityEdge> edges = {
      AmbiguityEdge(0, 0, 0, N(0)),
      AmbiguityEdge(0, 0, 0, N(1)),
  };
  const auto weak = noiseModel::Isotropic::Sigma(1, 3e3);
  NonlinearFactorGraph graph;
  graph.addPrior(N(0), 0.0, weak);
  graph.addPrior(N(1), 0.0, weak);
  graph.addPrior(X(1), 0.0, noiseModel::Isotropic::Sigma(1, 0.01));
  Values values;
  for (const Key key : graph.keys()) values.insert(key, 0.0);
  // X(1) = 0.19 * (N(1) - N(0))
  graph.emplace_shared<LinearContainerFactor>(
      JacobianFactor(X(1), Matrix{{1.0}}, N(0), Matrix{{0.19}}, N(1),
                     Matrix{{-0.19}}, Vector1(0.0),
                     noiseModel::Constrained::All(1)),
      values);

  const KeyVector targetKeys{X(1)};
  const auto hybrid =
      AmbiguityGraph(edges).resolveHybrid(graph, values, targetKeys, 1);
  DiscreteValues mode;
  mode[hybrid.modeKey.first] = 0;
  const Matrix R =
      hybrid.posterior.choose(mode).matrix(Ordering(targetKeys)).first;
  DOUBLES_EQUAL(0.0, 1.0 / R(0, 0), 1e-4);
}

/* ************************************************************************* */
// A small variance is not a hard constraint. So a precise relation between two
// uncertain targets keeps its variance in the hybrid posterior.
TEST(AmbiguityGraph, HybridKeepsPreciseRelation) {
  const std::vector<AmbiguityEdge> edges = {
      AmbiguityEdge(0, 0, 0, N(0)),
      AmbiguityEdge(0, 0, 0, N(1)),
  };
  const auto unit = noiseModel::Unit::Create(1);
  NonlinearFactorGraph graph;
  for (const Key key : {N(0), N(1), X(1)}) graph.addPrior(key, 0.0, unit);
  graph.emplace_shared<BetweenFactor<double>>(
      X(1), X(2), 0.0, noiseModel::Isotropic::Sigma(1, 1e-5));
  Values values;
  for (const Key key : graph.keys()) values.insert(key, 0.0);

  const KeyVector targetKeys{X(1), X(2)};
  const auto hybrid =
      AmbiguityGraph(edges).resolveHybrid(graph, values, targetKeys, 1);
  DiscreteValues mode;
  mode[hybrid.modeKey.first] = 0;
  const Matrix R =
      hybrid.posterior.choose(mode).matrix(Ordering(targetKeys)).first;

  // The variance of X(2) - X(1) is |R^{-T} * (-1, 1)^T|^2.
  const Vector whitened = R.transpose().lu().solve(Vector2(-1.0, 1.0));
  DOUBLES_EQUAL(1.0, 1e10 * whitened.squaredNorm(), 1e-4);
}

/* ************************************************************************* */
// Regresses Defect #1: rejects duplicate edge/target keys and assembles exact
// covariance blocks for overlapping target/edge keys and unsorted/high keys.
TEST(AmbiguityGraph, DuplicateKeysRejectedAndOverlappingUnsortedKeysExact) {
  // Duplicate edge keys must throw std::invalid_argument.
  CHECK_EXCEPTION(
      AmbiguityGraph({AmbiguityEdge(0, 0, 0, N(0)),
                      AmbiguityEdge(0, 1, 0, N(0))}),
      std::invalid_argument);

  // Two independent parallel ambiguities: N(0) ~ N(0.1, 1.0), N(1) ~ N(0.2, 4.0).
  // Conditioning their difference N(1) - N(0) = 0 gives posterior mean 0.12
  // and posterior variance 0.8 for BOTH N(0) and N(1).
  const std::vector<AmbiguityEdge> edges = {
      AmbiguityEdge(0, 0, 0, N(0)),
      AmbiguityEdge(0, 0, 0, N(1)),
  };
  const AmbiguityGraph ambGraph(edges);
  LONGS_EQUAL(1, ambGraph.cycleBasis().rows());

  NonlinearFactorGraph graph;
  Values init;
  init.insert(N(0), 0.1);
  init.insert(N(1), 0.2);
  // Also add two distinct unsorted/high-valued continuous targets.
  const Key highKey = X(987654321ULL);
  const Key lowKey = X(2);
  init.insert(highKey, Vector2(3.0, -1.0));
  init.insert(lowKey, Vector1(5.0));

  graph.emplace_shared<PriorFactor<double>>(
      N(0), 0.1, noiseModel::Isotropic::Sigma(1, 1.0));
  graph.emplace_shared<PriorFactor<double>>(
      N(1), 0.2, noiseModel::Isotropic::Sigma(1, 2.0));
  graph.emplace_shared<PriorFactor<Vector2>>(
      highKey, Vector2(3.0, -1.0), noiseModel::Isotropic::Sigma(2, 0.5));
  graph.emplace_shared<PriorFactor<Vector1>>(
      lowKey, Vector1(5.0), noiseModel::Isotropic::Sigma(1, 0.25));

  const Values batchEst = GaussNewtonOptimizer(graph, init).optimize();
  ISAM2Params params;
  params.factorization = ISAM2Params::QR;
  ISAM2 isam(params);
  isam.update(graph, init);
  const Values isamEst = isam.calculateEstimate();

  // Duplicate target keys must throw std::invalid_argument on both overloads.
  CHECK_EXCEPTION(
      ambGraph.resolve(graph, batchEst, KeyVector{N(1), N(1)}),
      std::invalid_argument);
  CHECK_EXCEPTION(
      ambGraph.resolve(isam, isamEst, KeyVector{N(1), N(1)}),
      std::invalid_argument);

  // Requesting N(1) (overlapping an edge key) must yield 0.12 (not 0.28).
  const GnssAmbiguityResult resBatchOverlap =
      ambGraph.resolve(graph, batchEst, KeyVector{N(1)});
  const GnssAmbiguityResult resIsamOverlap =
      ambGraph.resolve(isam, isamEst, KeyVector{N(1)});
  DOUBLES_EQUAL(0.0, resBatchOverlap.integerCycles(0), 1e-12);
  DOUBLES_EQUAL(0.12, resBatchOverlap.targetState(0), 1e-12);
  DOUBLES_EQUAL(0.8, resBatchOverlap.targetCovariance(0, 0), 1e-12);
  DOUBLES_EQUAL(0.12, resIsamOverlap.targetState(0), 1e-12);
  DOUBLES_EQUAL(0.8, resIsamOverlap.targetCovariance(0, 0), 1e-12);

  // Requesting both {N(1), N(0)} in reverse order: both means 0.12, cov 0.8*11^T.
  const GnssAmbiguityResult resBothBatch =
      ambGraph.resolve(graph, batchEst, KeyVector{N(1), N(0)});
  const GnssAmbiguityResult resBothIsam =
      ambGraph.resolve(isam, isamEst, KeyVector{N(1), N(0)});
  EXPECT(assert_equal(Vector2(0.12, 0.12), resBothBatch.targetState, 1e-12));
  EXPECT(assert_equal(Vector2(0.12, 0.12), resBothIsam.targetState, 1e-12));
  EXPECT(assert_equal(0.8 * Matrix22::Ones(), resBothBatch.targetCovariance,
                      1e-12));
  EXPECT(assert_equal(0.8 * Matrix22::Ones(), resBothIsam.targetCovariance,
                      1e-12));

  // Unsorted distinct keys including a high-valued Symbol key.
  const KeyVector unsortedTargets = {highKey, lowKey};
  const GnssAmbiguityResult resUnsortedBatch =
      ambGraph.resolve(graph, batchEst, unsortedTargets);
  const GnssAmbiguityResult resUnsortedIsam =
      ambGraph.resolve(isam, isamEst, unsortedTargets);
  EXPECT(assert_equal(Vector3(3.0, -1.0, 5.0), resUnsortedBatch.targetState,
                      1e-12));
  EXPECT(assert_equal(Vector3(3.0, -1.0, 5.0), resUnsortedIsam.targetState,
                      1e-12));
  Matrix33 expectedCov = Matrix33::Zero();
  expectedCov(0, 0) = 0.25;
  expectedCov(1, 1) = 0.25;
  expectedCov(2, 2) = 0.0625;
  EXPECT(assert_equal(expectedCov, resUnsortedBatch.targetCovariance, 1e-12));
  EXPECT(assert_equal(expectedCov, resUnsortedIsam.targetCovariance, 1e-12));

  // Ambiguities that are known to 5e-7 cycles are not mistaken for fixed ones.
  // Their difference of 1e-6 has the variance 5e-13, so its square is 2.
  const auto precise = noiseModel::Isotropic::Sigma(1, 5e-7);
  NonlinearFactorGraph preciseGraph;
  preciseGraph.addPrior(N(0), 0.0, precise);
  preciseGraph.addPrior(N(1), 1e-6, precise);
  Values preciseValues;
  preciseValues.insert(N(0), 0.0);
  preciseValues.insert(N(1), 1e-6);
  const GnssAmbiguityResult resPrecise =
      ambGraph.resolve(preciseGraph, preciseValues, KeyVector{N(0), N(1)});
  DOUBLES_EQUAL(0.0, resPrecise.integerCycles(0), 1e-12);
  DOUBLES_EQUAL(2.0, resPrecise.squaredDistance, 1e-9);
  EXPECT(assert_equal(Vector2(5e-7, 5e-7), resPrecise.targetState, 1e-20));
  EXPECT(assert_equal(1.25e-13 * Matrix22::Ones(), resPrecise.targetCovariance,
                      1e-26));
}

/* ************************************************************************* */
// Verifies HybridBayesNet operations (mpe, choose, optimize, discreteMarginal,
// sample, bieState), nontrivial BIE != MAP mixture, single mode, low-ratio MAP,
// and multiple correlated targets on both batch and ISAM2.
TEST(AmbiguityGraph, HybridMixtureBieSingleModeAndCorrelatedTargets) {
  // Parallel 2-cycle: N(0) pinned tightly to 0, N(1) ~ N(0.45, 0.35^2) ->
  // cycle u = N(1) - N(0) has float mean 0.45 and std ~ 0.35, so mode 0 and
  // mode 1 both carry substantial probability mass (ratio < 2.0, BIE != MAP).
  const std::vector<AmbiguityEdge> edges = {
      AmbiguityEdge(0, 0, 0, N(0)),
      AmbiguityEdge(0, 0, 0, N(1)),
  };
  const AmbiguityGraph ambGraph(edges);

  NonlinearFactorGraph graph;
  Values init;
  init.insert(N(0), 0.0);
  init.insert(N(1), 0.45);
  init.insert(X(2), Vector2(0.0, 0.0));
  init.insert(X(1), Vector1(0.0));

  graph.emplace_shared<PriorFactor<double>>(
      N(0), 0.0, noiseModel::Isotropic::Sigma(1, 1e-6));
  graph.emplace_shared<PriorFactor<double>>(
      N(1), 0.45, noiseModel::Isotropic::Sigma(1, 0.35));

  // Correlate X(2) (dim 2) and X(1) (dim 1) with N(1) and with each other:
  //   X(2) - [2; -1] * N(1) = [1; 2] + noise(0.2)
  //   X(1) - [0.5, 0.5] * X(2) = -0.3 + noise(0.15)
  Matrix A_x2(2, 2);
  A_x2.setIdentity();
  Matrix A_n1(2, 1);
  A_n1 << -2.0, 1.0;
  Vector b1(2);
  b1 << 1.0, 2.0;
  graph.emplace_shared<LinearContainerFactor>(
      JacobianFactor(X(2), A_x2, N(1), A_n1, b1,
                     noiseModel::Isotropic::Sigma(2, 0.2)),
      init);

  Matrix A_x1(1, 1);
  A_x1 << 1.0;
  Matrix A_x2_couple(1, 2);
  A_x2_couple << -0.5, -0.5;
  Vector b2(1);
  b2 << -0.3;
  graph.emplace_shared<LinearContainerFactor>(
      JacobianFactor(X(1), A_x1, X(2), A_x2_couple, b2,
                     noiseModel::Isotropic::Sigma(1, 0.15)),
      init);

  const Values batchEst = GaussNewtonOptimizer(graph, init).optimize();
  ISAM2Params params;
  params.factorization = ISAM2Params::QR;
  ISAM2 isam(params);
  isam.update(graph, init);
  const Values isamEst = isam.calculateEstimate();

  // Request unsorted multi-dimensional correlated targets {X(2), X(1)}.
  const KeyVector targetKeys = {X(2), X(1)};

  // MAP resolve() MUST return the MAP estimate even when ratio < 2.0.
  const GnssAmbiguityResult mapBatch =
      ambGraph.resolve(graph, batchEst, targetKeys, true);
  const GnssAmbiguityResult mapIsam =
      ambGraph.resolve(isam, isamEst, targetKeys, true);
  const double ratio =
      mapBatch.secondSquaredDistance / mapBatch.squaredDistance;
  EXPECT(ratio > 1.0 && ratio < 2.0);
  DOUBLES_EQUAL(0.0, mapBatch.integerCycles(0), 1e-12);
  EXPECT(assert_equal(mapBatch.targetState, mapIsam.targetState, 1e-9));
  EXPECT(
      assert_equal(mapBatch.targetCovariance, mapIsam.targetCovariance, 1e-9));

  // Verify off-diagonal cross-covariance between X(2) and X(1) is nonzero.
  EXPECT(std::abs(mapBatch.targetCovariance(0, 2)) > 1e-3);

  // Opt-in hybrid resolution with K = 4 modes.
  const GnssHybridAmbiguityResult hybBatch =
      ambGraph.resolveHybrid(graph, batchEst, targetKeys, 4);
  const GnssHybridAmbiguityResult hybIsam =
      ambGraph.resolveHybrid(isam, isamEst, targetKeys, 4);

  LONGS_EQUAL(4, hybBatch.integerCandidates.rows());
  LONGS_EQUAL(4, hybBatch.squaredDistances.size());
  LONGS_EQUAL(4, static_cast<long>(hybBatch.modeKey.second));
  // Mode key must not collide with any target or edge key.
  EXPECT(hybBatch.modeKey.first != X(1));
  EXPECT(hybBatch.modeKey.first != X(2));
  EXPECT(hybBatch.modeKey.first != N(0));
  EXPECT(hybBatch.modeKey.first != N(1));

  // Verify discreteMarginal() matches normalized exp(-0.5 * d^2) weights.
  const DiscreteBayesNet discMarg = hybBatch.posterior.discreteMarginal();
  Vector expectedWeights(4);
  const double minD2 = hybBatch.squaredDistances.minCoeff();
  for (Eigen::Index m = 0; m < 4; ++m) {
    expectedWeights(m) = std::exp(-0.5 * (hybBatch.squaredDistances(m) - minD2));
  }
  expectedWeights /= expectedWeights.sum();
  for (size_t m = 0; m < 4; ++m) {
    DiscreteValues assign;
    assign[hybBatch.modeKey.first] = m;
    DOUBLES_EQUAL(expectedWeights(static_cast<Eigen::Index>(m)),
                  discMarg(assign), 1e-10);
  }

  // Verify mpe(), choose(), optimize(), and sample() on the HybridBayesNet.
  const DiscreteValues mpe = hybBatch.posterior.mpe();
  LONGS_EQUAL(0, static_cast<long>(mpe.at(hybBatch.modeKey.first)));

  const GaussianBayesNet chosen0 = hybBatch.posterior.choose(mpe);
  const VectorValues chosenOpt0 = chosen0.optimize();
  const HybridValues netOpt = hybBatch.posterior.optimize();
  EXPECT(assert_equal(mapBatch.targetState.head(2), chosenOpt0.at(X(2)), 1e-9));
  EXPECT(assert_equal(mapBatch.targetState.tail(1), chosenOpt0.at(X(1)), 1e-9));
  EXPECT(assert_equal(mapBatch.targetState.head(2),
                      netOpt.continuous().at(X(2)), 1e-9));
  EXPECT(assert_equal(mapBatch.targetState.tail(1),
                      netOpt.continuous().at(X(1)), 1e-9));

  // Verify choose() for mode 1 gives the mode-1 conditional mean (distinct from MAP).
  DiscreteValues mode1Assignment;
  mode1Assignment[hybBatch.modeKey.first] = 1;
  const VectorValues optMode1 = hybBatch.posterior.choose(mode1Assignment).optimize();
  EXPECT((optMode1.at(X(2)) - chosenOpt0.at(X(2))).norm() > 1.0);

  // Verify BIE differs from MAP and matches exact weighted mean of mode means.
  Vector expectedBie = Vector::Zero(3);
  for (size_t m = 0; m < 4; ++m) {
    DiscreteValues assign;
    assign[hybBatch.modeKey.first] = m;
    const VectorValues optM = hybBatch.posterior.choose(assign).optimize();
    Vector stacked(3);
    stacked.head(2) = optM.at(X(2));
    stacked.tail(1) = optM.at(X(1));
    expectedBie += expectedWeights(static_cast<Eigen::Index>(m)) * stacked;
  }
  const Vector bieBatch = hybBatch.bieState();
  const Vector bieIsam = hybIsam.bieState();
  EXPECT(assert_equal(expectedBie, bieBatch, 1e-10));
  EXPECT(assert_equal(bieBatch, bieIsam, 1e-9));
  EXPECT((bieBatch - mapBatch.targetState).norm() > 0.5);

  // Verify sample() succeeds and populates all keys.
  const HybridValues sampled = hybBatch.posterior.sample();
  EXPECT(sampled.continuous().exists(X(2)));
  EXPECT(sampled.continuous().exists(X(1)));
  EXPECT(sampled.discrete().count(hybBatch.modeKey.first) == 1);

  // Verify single-mode hybrid (kBest = 1): BIE equals MAP, weight is 1.0.
  const GnssHybridAmbiguityResult hybSingle =
      ambGraph.resolveHybrid(graph, batchEst, targetKeys, 1);
  LONGS_EQUAL(1, hybSingle.integerCandidates.rows());
  LONGS_EQUAL(1, static_cast<long>(hybSingle.modeKey.second));
  DiscreteValues singleMode0;
  singleMode0[hybSingle.modeKey.first] = 0;
  DOUBLES_EQUAL(1.0, hybSingle.posterior.discreteMarginal()(singleMode0),
                1e-12);
  EXPECT(assert_equal(mapBatch.targetState, hybSingle.bieState(), 1e-10));
  const HybridValues singleOpt = hybSingle.posterior.optimize();
  EXPECT(assert_equal(mapBatch.targetState.head(2),
                      singleOpt.continuous().at(X(2)), 1e-10));
  EXPECT(assert_equal(mapBatch.targetState.tail(1),
                      singleOpt.continuous().at(X(1)), 1e-10));
  const HybridValues singleSample = hybSingle.posterior.sample();
  EXPECT(singleSample.continuous().exists(X(2)));
  EXPECT(singleSample.continuous().exists(X(1)));

  // Fixed-seed Monte Carlo regression for PR #2998 GaussianConditional::sample:
  // verify sampled mean and full 3x3 covariance (including cross-covariance
  // between X(2) and X(1)) match resolve().targetState and targetCovariance.
  std::mt19937_64 rng(42);
  const size_t numSamples = 20000;
  Matrix samples(3, static_cast<Eigen::Index>(numSamples));
  for (size_t s = 0; s < numSamples; ++s) {
    const HybridValues draw = hybSingle.posterior.sample(&rng);
    samples.block<2, 1>(0, static_cast<Eigen::Index>(s)) =
        draw.continuous().at(X(2));
    samples(2, static_cast<Eigen::Index>(s)) = draw.continuous().at(X(1))(0);
  }
  const Vector sampleMean = samples.rowwise().mean();
  const Matrix centered = samples.colwise() - sampleMean;
  const Matrix sampleCov =
      (centered * centered.transpose()) / static_cast<double>(numSamples - 1);
  EXPECT(assert_equal(mapBatch.targetState, sampleMean, 1e-2));
  EXPECT(assert_equal(mapBatch.targetCovariance, sampleCov, 1e-2));
  EXPECT(std::abs(sampleCov(0, 2)) > 1e-3);
}

/* ************************************************************************* */
// Verifies resolveHybrid() structurally rejects targets whose ambiguity edges
// contain a cycle within a frequency band (full 2-cycle, 4-cycle formed by
// combining fundamental rows) while resolve() preserves PSD covariance and
// resolveHybrid() accepts partial overlap and distinct-frequency targets.
TEST(AmbiguityGraph, RejectsSingularCycleHybridTargetsAcrossOverloads) {
  // 1) Parallel 2-cycle with prior stds (1, 2) and (2, 3):
  //    resolve() returns exact PSD covariance (0.8 and 36/13);
  //    resolveHybrid() rejects full cycle {N(1), N(0)} with invalid_argument,
  //    while partial overlap {N(1)} succeeds on both batch and ISAM2.
  const std::vector<AmbiguityEdge> parallelEdges = {
      AmbiguityEdge(0, 0, 0, N(0)),
      AmbiguityEdge(0, 0, 0, N(1)),
  };
  const AmbiguityGraph parallelGraph(parallelEdges);

  for (const auto& [sigma0, sigma1, expectedVar] :
       std::vector<std::tuple<double, double, double>>{
           {1.0, 2.0, 0.8}, {2.0, 3.0, 36.0 / 13.0}}) {
    NonlinearFactorGraph graph;
    Values init;
    init.insert(N(0), 0.1);
    init.insert(N(1), 0.2);
    graph.emplace_shared<PriorFactor<double>>(
        N(0), 0.1, noiseModel::Isotropic::Sigma(1, sigma0));
    graph.emplace_shared<PriorFactor<double>>(
        N(1), 0.2, noiseModel::Isotropic::Sigma(1, sigma1));

    const Values batchEst = GaussNewtonOptimizer(graph, init).optimize();
    ISAM2Params params;
    params.factorization = ISAM2Params::QR;
    ISAM2 isam(params);
    isam.update(graph, init);
    const Values isamEst = isam.calculateEstimate();

    const KeyVector fullCycle = {N(1), N(0)};
    const GnssAmbiguityResult mapBatch =
        parallelGraph.resolve(graph, batchEst, fullCycle);
    const GnssAmbiguityResult mapIsam =
        parallelGraph.resolve(isam, isamEst, fullCycle);
    EXPECT(assert_equal(expectedVar * Matrix22::Ones(),
                        mapBatch.targetCovariance, 1e-12));
    EXPECT(assert_equal(expectedVar * Matrix22::Ones(),
                        mapIsam.targetCovariance, 1e-12));

    CHECK_EXCEPTION(parallelGraph.resolveHybrid(graph, batchEst, fullCycle, 3),
                    std::invalid_argument);
    CHECK_EXCEPTION(parallelGraph.resolveHybrid(isam, isamEst, fullCycle, 3),
                    std::invalid_argument);

    // Partial overlap (single edge of the 2-cycle) must still succeed.
    const KeyVector partial = {N(1)};
    const GnssHybridAmbiguityResult hybBatch =
        parallelGraph.resolveHybrid(graph, batchEst, partial, 3);
    const GnssHybridAmbiguityResult hybIsam =
        parallelGraph.resolveHybrid(isam, isamEst, partial, 3);
    DOUBLES_EQUAL(mapBatch.targetState(0),
                  hybBatch.posterior.optimize().continuous().at(N(1))(0),
                  1e-10);
    DOUBLES_EQUAL(mapIsam.targetState(0),
                  hybIsam.posterior.optimize().continuous().at(N(1))(0),
                  1e-10);
  }

  // 2) Cycle outside the chosen fundamental rows: K_{2,3} (2 receivers, 3 sats).
  //    BFS spanning tree roots at r=0, s=0, so the 2 fundamental rows each
  //    involve s=0. The 4 edges on {s=1, s=2} form a 4-cycle equal to the
  //    difference of the two fundamental rows (not a single fundamental row).
  std::vector<AmbiguityEdge> k23Edges;
  for (size_t r = 0; r < 2; ++r) {
    for (size_t s = 0; s < 3; ++s) {
      k23Edges.emplace_back(r, s, 0, N(10 * r + s));
    }
  }
  const AmbiguityGraph k23Graph(k23Edges);
  LONGS_EQUAL(2, k23Graph.cycleBasis().rows());

  NonlinearFactorGraph k23Fg;
  Values k23Init;
  for (size_t i = 0; i < k23Edges.size(); ++i) {
    const double mean = 0.05 * static_cast<double>(i);
    k23Init.insert(k23Edges[i].key, mean);
    k23Fg.emplace_shared<PriorFactor<double>>(
        k23Edges[i].key, mean,
        noiseModel::Isotropic::Sigma(1, 0.5 + 0.1 * static_cast<double>(i)));
  }
  const Values k23BatchEst = GaussNewtonOptimizer(k23Fg, k23Init).optimize();
  ISAM2Params k23Params;
  k23Params.factorization = ISAM2Params::QR;
  ISAM2 k23Isam(k23Params);
  k23Isam.update(k23Fg, k23Init);
  const Values k23IsamEst = k23Isam.calculateEstimate();

  const KeyVector nonFundamentalCycle = {N(1), N(2), N(11), N(12)};
  // resolve() succeeds and yields a rank-3 PSD covariance (zero along cycle).
  const GnssAmbiguityResult k23Map =
      k23Graph.resolve(k23Fg, k23BatchEst, nonFundamentalCycle);
  Vector4 cycleVec;
  cycleVec << 1.0, -1.0, -1.0, 1.0;
  DOUBLES_EQUAL(0.0, cycleVec.transpose() * k23Map.targetCovariance * cycleVec,
                1e-12);

  CHECK_EXCEPTION(
      k23Graph.resolveHybrid(k23Fg, k23BatchEst, nonFundamentalCycle, 3),
      std::invalid_argument);
  CHECK_EXCEPTION(
      k23Graph.resolveHybrid(k23Isam, k23IsamEst, nonFundamentalCycle, 3),
      std::invalid_argument);

  // Omitting one edge of that 4-cycle yields an acyclic 3-edge subset -> valid.
  const KeyVector acyclicSubset = {N(1), N(2), N(11)};
  const GnssHybridAmbiguityResult k23HybBatch =
      k23Graph.resolveHybrid(k23Fg, k23BatchEst, acyclicSubset, 3);
  const GnssHybridAmbiguityResult k23HybIsam =
      k23Graph.resolveHybrid(k23Isam, k23IsamEst, acyclicSubset, 3);
  EXPECT(assert_equal(k23HybBatch.bieState(), k23HybIsam.bieState(), 1e-9));

  // 3) Distinct frequencies: parallel (r=0, s=0) edges on f=0 and f=1.
  //    Selecting one edge from f=0 and one from f=1 forms no cycle within any
  //    frequency band and must succeed on both batch and ISAM2.
  const std::vector<AmbiguityEdge> dualFreqEdges = {
      AmbiguityEdge(0, 0, 0, N(200)),
      AmbiguityEdge(0, 0, 0, N(201)),
      AmbiguityEdge(0, 0, 1, N(210)),
      AmbiguityEdge(0, 0, 1, N(211)),
  };
  const AmbiguityGraph dualFreqGraph(dualFreqEdges);
  NonlinearFactorGraph dfFg;
  Values dfInit;
  for (size_t i = 0; i < dualFreqEdges.size(); ++i) {
    dfInit.insert(dualFreqEdges[i].key, 0.1 * static_cast<double>(i));
    dfFg.emplace_shared<PriorFactor<double>>(
        dualFreqEdges[i].key, 0.1 * static_cast<double>(i),
        noiseModel::Isotropic::Sigma(1, 1.0 + 0.5 * static_cast<double>(i)));
  }
  const Values dfBatchEst = GaussNewtonOptimizer(dfFg, dfInit).optimize();
  ISAM2Params dfParams;
  dfParams.factorization = ISAM2Params::QR;
  ISAM2 dfIsam(dfParams);
  dfIsam.update(dfFg, dfInit);
  const Values dfIsamEst = dfIsam.calculateEstimate();

  const KeyVector crossFreqTargets = {N(201), N(211)};
  const GnssHybridAmbiguityResult dfHybBatch =
      dualFreqGraph.resolveHybrid(dfFg, dfBatchEst, crossFreqTargets, 4);
  const GnssHybridAmbiguityResult dfHybIsam =
      dualFreqGraph.resolveHybrid(dfIsam, dfIsamEst, crossFreqTargets, 4);
  EXPECT(assert_equal(dfHybBatch.bieState(), dfHybIsam.bieState(), 1e-9));
}

/* ************************************************************************* */
// Verify Z-space PAR full parity, weak-component dropping, and custom FFRT callback.
TEST(AmbiguityGraph, ResolvePartialFullParityAndDropsWeak) {
  // 2 receivers x 5 satellites -> 4 fundamental DD cycles (n = 4).
  const std::vector<AmbiguityEdge> edges = {
      AmbiguityEdge(0, 0, 0, N(0)),  AmbiguityEdge(0, 1, 0, N(1)),
      AmbiguityEdge(0, 2, 0, N(2)),  AmbiguityEdge(0, 3, 0, N(3)),
      AmbiguityEdge(0, 4, 0, N(4)),  AmbiguityEdge(1, 0, 0, N(10)),
      AmbiguityEdge(1, 1, 0, N(11)), AmbiguityEdge(1, 2, 0, N(12)),
      AmbiguityEdge(1, 3, 0, N(13)), AmbiguityEdge(1, 4, 0, N(14)),
  };
  const AmbiguityGraph ambGraph(edges);
  EXPECT_LONGS_EQUAL(4, ambGraph.cycleBasis().rows());

  // Build a linear Gaussian graph coupling X(0) (Point3) with the 4 DD cycles:
  //   Cycle 0..2 are tight (sigma = 0.05), Cycle 3 is weak (sigma = 2.0).
  const Point3 xTrue(10.0, -5.0, 2.0);
  const Vector4 uTrue(3.0, -2.0, 5.0, 1.0);

  auto buildGraph = [&](double weakCycleSigma, double weakCycleNoise,
                        NonlinearFactorGraph& fg, Values& init) {
    fg = ambGraph.cutSpaceFactors(1.0);
    init.clear();
    init.insert(X(0), Point3(10.005, -4.995, 2.005));
    fg.emplace_shared<PriorFactor<Point3>>(
        X(0), Point3(10.005, -4.995, 2.005),
        noiseModel::Isotropic::Sigma(3, 0.015));
    Values zeros;
    zeros.insert(X(0), Point3(0.0, 0.0, 0.0));
    for (const auto& e : edges) {
      init.insert(e.key, 0.0);
      zeros.insert(e.key, 0.0);
    }

    // Add 4 synthetic linear carrier-phase observations:
    //   e_k^T * x + lambda * (D_k * N) = e_k^T * xTrue + lambda * uTrue_k + noise
    const double lam = 0.19;
    const std::array<Vector3, 4> dirs = {
        Vector3(1.0, 0.0, 0.2).normalized(),
        Vector3(0.0, 1.0, 0.3).normalized(),
        Vector3(-0.6, 0.4, 0.7).normalized(),
        Vector3(0.5, -0.7, 0.5).normalized(),
    };
    const std::array<double, 4> uNoise = {0.02, -0.015, 0.01, weakCycleNoise};
    const std::array<double, 4> cycleSigmas = {0.05, 0.05, 0.05,
                                               weakCycleSigma};

    for (size_t c = 0; c < 4; ++c) {
      // Tie cycle c directly with a prior on D_c * N (via AmbiguityCutSpaceFactor
      // is sum, so use a JacobianFactor in NonlinearFactorGraph via
      // LinearContainerFactor for exact Gaussian linear observation).
      const auto dRow = ambGraph.cycleBasis().row(static_cast<Eigen::Index>(c));
      std::vector<std::pair<Key, Matrix>> terms;
      terms.emplace_back(X(0), Matrix(dirs[c].transpose()));
      for (size_t j = 0; j < edges.size(); ++j) {
        const double coeff = dRow(static_cast<Eigen::Index>(j));
        if (std::abs(coeff) > 0.5) {
          terms.emplace_back(edges[j].key, Matrix11::Constant(lam * coeff));
        }
      }
      const double obs =
          dirs[c].dot(xTrue) + lam * (uTrue(static_cast<Eigen::Index>(c)) + uNoise[c]);
      const Vector1 rhs(obs);
      const auto noise = noiseModel::Isotropic::Sigma(1, lam * cycleSigmas[c]);
      fg.emplace_shared<LinearContainerFactor>(
          JacobianFactor(terms, rhs, noise), zeros);
    }
  };

  // Case 1: All 4 cycles tight -> resolvePartial fixes all 4 and matches resolve().
  {
    NonlinearFactorGraph fg;
    Values init;
    buildGraph(0.05, 0.02, fg, init);
    const Values batchEst = GaussNewtonOptimizer(fg, init).optimize();
    ISAM2Params isamParams;
    isamParams.factorization = ISAM2Params::QR;
    ISAM2 isam(isamParams);
    isam.update(fg, init);
    const Values isamEst = isam.calculateEstimate();

    const GnssAmbiguityResult fullMap =
        ambGraph.resolve(fg, batchEst, {X(0)}, true, LatticeReduction::MLAMBDA);
    const GnssPartialAmbiguityParams parParams(0.99, 2.0, 2,
                                               LatticeReduction::MLAMBDA);
    const GnssPartialAmbiguityResult parBatch =
        ambGraph.resolvePartial(fg, batchEst, {X(0)}, parParams);
    const GnssPartialAmbiguityResult parIsam =
        ambGraph.resolvePartial(isam, isamEst, {X(0)}, parParams);

    CHECK(parBatch.fixed);
    EXPECT_LONGS_EQUAL(4, parBatch.numFixed);
    EXPECT_LONGS_EQUAL(4, parBatch.numTotal);
    EXPECT(parBatch.successRate >= 0.99);
    EXPECT(assert_equal(fullMap.targetState, parBatch.targetState, 1e-8));
    EXPECT(assert_equal(fullMap.targetCovariance, parBatch.targetCovariance,
                        1e-8));
    EXPECT(assert_equal(parBatch.targetState, parIsam.targetState, 1e-8));
    EXPECT(assert_equal(parBatch.targetCovariance, parIsam.targetCovariance,
                        1e-8));
  }

  // Case 2: 1 weak cycle (sigma = 2.0) -> full AR fails bootstrapped rate,
  // Z-space PAR drops the weak component and fixes the 3 strong combinations.
  {
    NonlinearFactorGraph fg;
    Values init;
    buildGraph(2.0, 0.45, fg, init);
    const Values batchEst = GaussNewtonOptimizer(fg, init).optimize();
    ISAM2Params isamParams;
    isamParams.factorization = ISAM2Params::QR;
    ISAM2 isam(isamParams);
    isam.update(fg, init);
    const Values isamEst = isam.calculateEstimate();

    const GnssPartialAmbiguityParams parParams(0.99, 2.0, 2,
                                               LatticeReduction::MLAMBDA);
    const GnssPartialAmbiguityResult parBatch =
        ambGraph.resolvePartial(fg, batchEst, {X(0)}, parParams);
    const GnssPartialAmbiguityResult parIsam =
        ambGraph.resolvePartial(isam, isamEst, {X(0)}, parParams);

    CHECK(parBatch.fixed);
    EXPECT_LONGS_EQUAL(3, parBatch.numFixed);
    EXPECT_LONGS_EQUAL(4, parBatch.numTotal);
    EXPECT_LONGS_EQUAL(3, parBatch.fixedZ.size());
    EXPECT_LONGS_EQUAL(3, parBatch.zTransform.rows());
    EXPECT_LONGS_EQUAL(4, parBatch.zTransform.cols());
    EXPECT(parBatch.successRate >= 0.99);
    EXPECT(parBatch.ratio() >= 2.0);
    // zTransform entries must be exact integers.
    EXPECT(assert_equal(parBatch.zTransform,
                        parBatch.zTransform.array().round().matrix(), 1e-12));
    // Partial fix must strictly tighten covariance vs float.
    const Matrix floatCov = isam.marginalCovariance(X(0));
    EXPECT(parBatch.targetCovariance.trace() < floatCov.trace());
    EXPECT(assert_equal(parBatch.targetState, parIsam.targetState, 1e-8));
    EXPECT(assert_equal(parBatch.targetCovariance, parIsam.targetCovariance,
                        1e-8));

    // Parameter validation & unfixed fallback (minFixed > numTotal).
    const GnssPartialAmbiguityParams tooMany(0.99, 2.0, 10);
    const GnssPartialAmbiguityResult unfixed =
        ambGraph.resolvePartial(fg, batchEst, {X(0)}, tooMany);
    CHECK(!unfixed.fixed);
    EXPECT_LONGS_EQUAL(0, unfixed.numFixed);
    EXPECT(assert_equal(Vector3(batchEst.at<Point3>(X(0))), unfixed.targetState,
                        1e-10));

    CHECK_EXCEPTION(ambGraph.resolvePartial(
                        fg, batchEst, {X(0)},
                        GnssPartialAmbiguityParams(1.5, 2.0, 2)),
                    std::invalid_argument);
    CHECK_EXCEPTION(ambGraph.resolvePartial(
                        fg, batchEst, {X(0)},
                        GnssPartialAmbiguityParams(0.99, -1.0, 2)),
                    std::invalid_argument);
    CHECK_EXCEPTION(ambGraph.resolvePartial(
                        fg, batchEst, {X(0)},
                        GnssPartialAmbiguityParams(0.99, 2.0, 0)),
                    std::invalid_argument);

    // Custom ratioThresholdFn callback (e.g. external FFRT): reject m == 3 with
    // a huge threshold, accept m == 2 with a relaxed threshold.
    size_t callbackCalls = 0;
    GnssPartialAmbiguityParams ffrtParams(
        0.99, 3.0, 2, LatticeReduction::MLAMBDA,
        [&](size_t numFixed, double successRate) -> double {
          ++callbackCalls;
          EXPECT(successRate >= 0.99);
          return (numFixed >= 3) ? 1e12 : 1.5;
        });
    const GnssPartialAmbiguityResult ffrtRes =
        ambGraph.resolvePartial(fg, batchEst, {X(0)}, ffrtParams);
    CHECK(ffrtRes.fixed);
    EXPECT_LONGS_EQUAL(2, ffrtRes.numFixed);
    EXPECT_LONGS_EQUAL(2, callbackCalls);
  }
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
