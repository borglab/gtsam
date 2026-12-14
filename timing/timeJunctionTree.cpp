/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file timeJunctionTree.cpp
 * @brief Benchmark elimination tree and junction tree construction.
 * @date December 2026
 * @author Samanyu Badam
 */

#include <gtsam/inference/Ordering.h>
#include <gtsam/inference/VariableIndex.h>
#include <gtsam/linear/GaussianBayesTree.h>
#include <gtsam/linear/GaussianEliminationTree.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/GaussianJunctionTree.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/linear/VectorValues.h>

#include <algorithm>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>

#include "internal/TimingUtils.h"

namespace {

using gtsam::GaussianFactorGraph;
using gtsam::JacobianFactor;
using gtsam::Key;
using gtsam::timing::TimingSummary;

struct BenchmarkOptions {
  std::string graph = "random";
  size_t variables = 500;
  size_t factors = 50000;
  size_t side = 100;
  uint64_t seed = 42;
  size_t warmups = 1;
  size_t repetitions = 10;
  std::optional<std::string> outputPath;
};

/// Build a graph of 3-dimensional variables: a prior on every variable, then
/// one binary factor per edge of a random graph or of a square grid.
GaussianFactorGraph makeGraph(const BenchmarkOptions& options) {
  const bool grid = options.graph == "grid";
  const size_t side = options.side;
  const size_t variables = grid ? side * side : options.variables;
  const auto model = gtsam::noiseModel::Unit::Create(3);
  const gtsam::Vector3 b = gtsam::Vector3::Ones();

  GaussianFactorGraph graph;
  for (Key key = 0; key < variables; ++key) {
    graph.emplace_shared<JacobianFactor>(key, gtsam::I_3x3, b, model);
  }
  const auto connect = [&](Key key1, Key key2) {
    graph.emplace_shared<JacobianFactor>(key1, -gtsam::I_3x3, key2,
                                         gtsam::I_3x3, b, model);
  };
  if (grid) {
    for (size_t row = 0; row < side; ++row) {
      for (size_t column = 0; column < side; ++column) {
        const Key key = row * side + column;
        if (column + 1 < side) connect(key, key + 1);
        if (row + 1 < side) connect(key, key + side);
      }
    }
  } else {
    std::mt19937_64 rng(options.seed);
    std::uniform_int_distribution<Key> first(0, variables - 1);
    std::uniform_int_distribution<Key> offset(1, variables - 1);
    for (size_t i = 0; i < options.factors; ++i) {
      const Key key = first(rng);
      connect(key, (key + offset(rng)) % variables);
    }
  }
  return graph;
}

void printSummary(const std::string& name, const TimingSummary& summary) {
  std::cout << name << "_milliseconds_median=" << summary.median
            << " mean=" << summary.mean << " minimum=" << summary.minimum
            << " maximum=" << summary.maximum << '\n';
}

void printUsage() {
  std::cout << "Usage: timeJunctionTree [--graph random|grid] [--variables N] "
               "[--factors N] [--side N] [--seed N] [--warmup N] "
               "[--repeats N] [--output FILE]\n";
}

}  // namespace

int main(int argc, char** argv) {
  gtsam::timing::Arguments arguments(argc, argv);
  if (arguments.helpRequested()) {
    printUsage();
    return 0;
  }

  BenchmarkOptions options;
  options.graph = arguments.stringValue("--graph", options.graph);
  options.variables = arguments.sizeValue("--variables", options.variables);
  options.factors = arguments.sizeValue("--factors", options.factors);
  options.side = arguments.sizeValue("--side", options.side);
  options.seed = arguments.uint64Value("--seed", options.seed);
  options.warmups = arguments.sizeValue("--warmup", options.warmups);
  options.repetitions = arguments.sizeValue("--repeats", options.repetitions);
  options.outputPath = arguments.optionalString("--output");
  arguments.validateAllConsumed();
  if (options.graph != "random" && options.graph != "grid") {
    throw std::invalid_argument("--graph must be random or grid");
  }
  if (options.variables < 2 || options.side < 2 || options.repetitions == 0) {
    throw std::invalid_argument(
        "--variables and --side must be at least 2, --repeats at least 1");
  }

  const GaussianFactorGraph graph = makeGraph(options);
  const gtsam::Ordering ordering = gtsam::Ordering::Colamd(graph);
  const gtsam::VariableIndex index(graph);
  const gtsam::GaussianEliminationTree eliminationTree(graph, index, ordering);

  // Each step is timed as a whole, including the destruction of what it builds.
  const auto measure = [&options](auto&& step) {
    return gtsam::timing::summarizeSamples(
        gtsam::timing::measureMilliseconds(step, options.warmups,
                                           options.repetitions),
        gtsam::timing::MedianPolicy::kAverageMiddle);
  };
  const TimingSummary eliminationTreeTime = measure([&] {
    const gtsam::GaussianEliminationTree tree(graph, index, ordering);
  });
  const TimingSummary junctionTreeTime =
      measure([&] { const gtsam::GaussianJunctionTree tree(eliminationTree); });
  const TimingSummary multifrontalTime =
      measure([&] { graph.eliminateMultifrontal(ordering); });

  // The structure and the solution show whether two builds do the same work.
  const auto bayesTree = graph.eliminateMultifrontal(ordering);
  size_t largestClique = 0;
  for (const auto& [key, clique] : bayesTree->nodes()) {
    largestClique =
        std::max(largestClique, clique->conditional()->nrFrontals());
  }
  const double solutionNorm = bayesTree->optimize().norm();

  std::cout << "Elimination tree and junction tree construction benchmark\n";
  std::cout << "graph=" << options.graph << " variables=" << ordering.size()
            << " factors=" << graph.size() << " warmups=" << options.warmups
            << " repetitions=" << options.repetitions << '\n';
  std::cout << "cliques=" << bayesTree->size()
            << " largest_clique=" << largestClique
            << " solution_norm=" << std::setprecision(17) << solutionNorm
            << '\n';
  std::cout << std::fixed << std::setprecision(3);
  printSummary("elimination_tree", eliminationTreeTime);
  printSummary("junction_tree", junctionTreeTime);
  printSummary("eliminate_multifrontal", multifrontalTime);

  if (options.outputPath) {
    gtsam::timing::writeBenchmarkActionMetrics(
        *options.outputPath,
        {{"JunctionTree/elimination_tree", "ms", eliminationTreeTime.median},
         {"JunctionTree/junction_tree", "ms", junctionTreeTime.median},
         {"JunctionTree/eliminate_multifrontal", "ms",
          multifrontalTime.median}});
  }
  return 0;
}
