/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 *  @file   DifferentialGnssAmbiguityExample.cpp
 *  @author Frank Dellaert
 *  @brief  Pure C++ end-to-end carrier-phase RTK example using
 *          DoubleDifferencePseudorangeFactor,
 *          DoubleDifferenceCarrierPhaseFactor, and AmbiguityGraph.
 *  @date   December 12, 2026
 */

#include <gtsam/discrete/DiscreteValues.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/AmbiguityGraph.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

namespace gnss = gtsam::gnss;
using gtsam::AmbiguityEdge;
using gtsam::AmbiguityGraph;
using gtsam::DiscreteBayesNet;
using gtsam::DiscreteValues;
using gtsam::DoubleDifferenceCarrierPhaseFactor;
using gtsam::DoubleDifferencePseudorangeFactor;
using gtsam::GaussNewtonOptimizer;
using gtsam::GnssAmbiguityResult;
using gtsam::GnssHybridAmbiguityResult;
using gtsam::KeyVector;
using gtsam::NonlinearFactorGraph;
using gtsam::Point3;
using gtsam::Values;
using gtsam::Vector;
using gtsam::Vector3;
using gtsam::symbol_shorthand::N;  // between-receiver SD ambiguity [cycles]
using gtsam::symbol_shorthand::X;  // rover ECEF position [m]

namespace {

constexpr double kLambdaL1 = gnss::C_LIGHT / 1575.42e6;

std::vector<Point3> makeConstellation(size_t numSats, double epochShift) {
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

void runHybridRtkDemo(size_t numEpochs, bool injectCycleSlip) {
  const size_t S = 7;
  const Point3 basePos(1112000.0, -4840000.0, 3980000.0);
  const Point3 roverPos(1112140.2, -4840095.6, 3980052.4);

  // Single-differenced ambiguities ΔN_{1,s} = N_{1,s} - N_{0,s} modeled as
  // parallel edges (receiver=1, satellite=0): cycle space gives all (S-1) DD
  // cycles (+1 for a cycle slip), and cut space is the single orthogonal
  // zero-sum gauge prior sum_s ΔN_{1,s} = 0 (zero dummy base variables!).
  std::vector<AmbiguityEdge> edges;
  std::vector<int> trueInts;
  for (size_t s = 0; s < S; ++s) {
    edges.emplace_back(1, 0, 0, N(s));
    trueInts.push_back(static_cast<int>(5 * s) - 11);
  }
  size_t slipEdgeIdx = 0;
  if (injectCycleSlip) {
    slipEdgeIdx = edges.size();
    edges.emplace_back(1, 0, 0, N(99));  // parallel 2-cycle on sat 2
    trueInts.push_back(trueInts[2] + 7);
  }

  const AmbiguityGraph ambGraph(edges);

  // Float factor graph: zero base-position, base-ambiguity, or clock variables!
  NonlinearFactorGraph graph;
  Values init;
  init.insert(X(1), roverPos + Vector3(1.5, -1.2, 0.9));
  for (const auto& edge : edges) {
    init.insert(edge.key, 0.0);
  }
  // Symmetric zero-sum cut-space gauge prior on rover SD ambiguities.
  graph.push_back(ambGraph.cutSpaceFactors(1.0));

  for (size_t t = 0; t < numEpochs; ++t) {
    const auto sats = makeConstellation(S, static_cast<double>(t));
    DoubleDifferencePseudorangeFactor code(X(1),
                                           gnss::ClockElimination::Projection);
    DoubleDifferenceCarrierPhaseFactor phase(
        X(1), gnss::ClockElimination::Projection);
    for (size_t s = 0; s < S; ++s) {
      const double bCode = 6.0 * static_cast<double>(s) - 2.0 * t;
      const double bPhase = -3.0 * static_cast<double>(s) + 1.5 * t;
      const double clkCode = 15.2 + 0.5 * t;
      const double clkPhase = -8.4 - 0.3 * t;
      const double rngBase = gnss::geometricRange(sats[s], basePos);
      const double rngRov = gnss::geometricRange(sats[s], roverPos);
      const double noiseC = 0.20 * std::sin(2.7 * s + 3.3 * t);
      const double noiseP = 0.0015 * std::cos(1.1 * s + 2.9 * t);
      const size_t eIdx =
          (injectCycleSlip && s == 2 && t >= 2) ? slipEdgeIdx : s;

      const double sigCodeSD = std::sqrt(2.0) * 0.6;
      const double sigPhaseSD = std::sqrt(2.0) * 0.004;
      code.add({basePos, sats[s], sats[s]},
               rngRov + clkCode + bCode + noiseC - (rngBase + bCode),
               sigCodeSD);
      phase.add(edges[eIdx].key, {kLambdaL1, basePos, sats[s], sats[s]},
                rngRov + clkPhase + bPhase + kLambdaL1 * trueInts[eIdx] +
                    noiseP - (rngBase + bPhase),
                sigPhaseSD);
    }
    graph.add(code);
    graph.add(phase);
  }

  const Values floatEst = GaussNewtonOptimizer(graph, init).optimize();
  const GnssAmbiguityResult mapRes =
      ambGraph.resolve(graph, floatEst, KeyVector{X(1)});
  const GnssHybridAmbiguityResult hybRes =
      ambGraph.resolveHybrid(graph, floatEst, KeyVector{X(1)}, 25);

  Vector trueN(static_cast<Eigen::Index>(trueInts.size()));
  for (size_t i = 0; i < trueInts.size(); ++i) {
    trueN(static_cast<Eigen::Index>(i)) = static_cast<double>(trueInts[i]);
  }
  const Vector trueCycles = ambGraph.cycleBasis() * trueN;
  const bool exactFix = (trueCycles - mapRes.integerCycles).norm() < 1e-6;

  const double floatErrCm =
      100.0 * (Vector3(floatEst.at<Point3>(X(1))) - Vector3(roverPos)).norm();
  const double mapErrCm = 100.0 * (mapRes.targetState - Vector3(roverPos)).norm();
  const double bieErrCm =
      100.0 * (hybRes.bieState() - Vector3(roverPos)).norm();

  const DiscreteBayesNet discMarg = hybRes.posterior.discreteMarginal();
  auto modeWeight = [&](size_t m) {
    DiscreteValues dv;
    dv[hybRes.modeKey.first] = m;
    return discMarg(dv);
  };

  std::cout << std::fixed << std::setprecision(3);
  std::cout << "=== clock-projected double difference GNSS RTK (T=" << numEpochs
            << ", slip=" << (injectCycleSlip ? "yes" : "no") << ", "
            << ambGraph.cycleBasis().rows() << " cycles) ===\n"
            << "  Top-3 mode weights: " << modeWeight(0) << ", "
            << modeWeight(1) << ", " << modeWeight(2) << "\n"
            << "  MAP == true integers: " << (exactFix ? "YES" : "NO") << "\n"
            << "  3D rover error [cm]: float=" << floatErrCm
            << " | MAP=" << mapErrCm << " | BIE=" << bieErrCm << "\n\n";
}

}  // namespace

int main() {
  runHybridRtkDemo(/*numEpochs=*/1, /*injectCycleSlip=*/false);
  runHybridRtkDemo(/*numEpochs=*/3, /*injectCycleSlip=*/true);
  return 0;
}
