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
#include <gtsam/navigation/GnssScenarioRunner.h>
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

void runHybridRtkDemo(size_t numEpochs, bool injectCycleSlip) {
  // The phase model below is GpsL1, to match this band.
  constexpr auto band = gtsam::GnssBand::L1;
  // A single position key is shared across epochs, so add a stationary rover.
  gtsam::GnssSimulationParams params;
  params.minElevation = M_PI / 12;
  auto runner =
      gtsam::GnssScenarioRunner::Atlanta(numEpochs, 15, 17, params,
                                         /*satellites=*/7, /*rovers=*/0);
  const gtsam::ConstantTwistScenario stationary(Vector3::Zero(),
                                                Vector3::Zero());
  runner.addAntenna(stationary, Point3(140.2, -95.6, 52.4));
  if (injectCycleSlip) runner.addSlip(1, runner.satelliteId(2), 2, 7);
  const auto data = runner.simulate(17);
  const Point3 basePos = data.receiver(0, 0).position;
  const Point3 roverPos = data.receiver(1, 0).position;
  const size_t S = runner.satelliteCount();

  // Single-differenced ambiguities ΔN_{1,s} = N_{1,s} - N_{0,s} modeled as
  // parallel edges (receiver=1, satellite=0): cycle space gives all (S-1) DD
  // cycles (+1 for a cycle slip), and cut space is the single orthogonal
  // zero-sum gauge prior sum_s ΔN_{1,s} = 0 (zero dummy base variables!).
  std::vector<AmbiguityEdge> edges;
  std::vector<int> trueInts;
  std::vector<std::vector<size_t>> edgeIndex(S);
  for (size_t s = 0; s < S; ++s) {
    const size_t id = runner.satelliteId(s);
    for (size_t t = 0; t < numEpochs; ++t) {
      const auto rover = data.truth(1, id, t, band);
      if (rover.arc < edgeIndex[s].size()) continue;
      edgeIndex[s].push_back(edges.size());
      edges.emplace_back(1, 0, 0, N(edges.size()));
      trueInts.push_back(rover.integerAmbiguity -
                         data.truth(0, id, t, band).integerAmbiguity);
    }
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
    DoubleDifferencePseudorangeFactor code(X(1),
                                           gnss::ClockElimination::Projection);
    DoubleDifferenceCarrierPhaseFactor phase(
        X(1), gnss::ClockElimination::Projection);
    for (size_t s = 0; s < S; ++s) {
      const size_t id = runner.satelliteId(s);
      const Point3 sat = data.satellite(id, t).position;
      const auto base = data.observation(0, id, t, band);
      const auto rover = data.observation(1, id, t, band);
      const size_t arc = data.truth(1, id, t, band).arc;
      const auto key = edges[edgeIndex[s][arc]].key;
      code.add({basePos, sat, sat}, rover.code - base.code,
               std::sqrt(2.0) * params.sigmaCode);
      phase.add(
          key,
          gnss::DifferencedCarrierPhase::With<gnss::GpsL1>(basePos, sat, sat),
          rover.phase - base.phase, std::sqrt(2.0) * params.sigmaPhase);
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
