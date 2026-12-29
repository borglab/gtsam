/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   testSubgraphSolver.cpp
 *  @brief  Unit tests for SubgraphSolver
 *  @author Yong-Dian Jian
 **/

#include <gtsam/linear/SubgraphSolver.h>

#include <tests/smallExample.h>
#include <gtsam/base/utilities.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/iterative.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/BatchJacobianFactor.h>
#include <gtsam/linear/PCGSolver.h>
#include <gtsam/linear/SubgraphBuilder.h>
#include <gtsam/linear/SubgraphPreconditioner.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/inference/Symbol.h>

#include <CppUnitLite/TestHarness.h>

#include <limits>
#include <numeric>
#include <set>

using namespace std;
using namespace gtsam;

static size_t N = 3;
static SubgraphSolverParameters kParameters;
static auto kOrdering = example::planarOrdering(N);

/* ************************************************************************* */
/** unnormalized error */
static double error(const GaussianFactorGraph& fg, const VectorValues& x) {
  double total_error = 0.;
  for(const GaussianFactor::shared_ptr& factor: fg)
    total_error += factor->error(x);
  return total_error;
}

/* ************************************************************************* */
TEST( SubgraphSolver, Parameters )
{
  LONGS_EQUAL(SubgraphSolverParameters::SILENT, kParameters.verbosity());
  LONGS_EQUAL(500, kParameters.maxIterations);
}

/* ************************************************************************* */
TEST( SubgraphSolver, splitFactorGraph )
{
  // Build a planar graph
  const auto [Ab, xtrue] = example::planarGraph(N); // A*x-b

  SubgraphBuilderParameters params;
  params.augmentationFactor = 0.0;
  SubgraphBuilder builder(params);
  auto subgraph = builder(Ab);
  EXPECT_LONGS_EQUAL(9, subgraph.size());

  const auto [Ab1, Ab2] = splitFactorGraph(Ab, subgraph);
  EXPECT_LONGS_EQUAL(9, Ab1.size());
  EXPECT_LONGS_EQUAL(13, Ab2.size());
}

/* ************************************************************************* */
// Conflicting priors expose a change in the least-squares objective.
TEST(SubgraphSolver, ConflictingPriors) {
  GaussianFactorGraph graph;
  const Matrix A = Matrix::Identity(1, 1);
  graph.add(0, A, Vector1{0.0});
  graph.add(1, A, Vector1{2.0});
  graph.add(0, -A, 1, A, Vector1{0.0});

  const Ordering ordering = Ordering::Natural(graph);
  const auto solution =
      SubgraphSolver(graph, SubgraphSolverParameters(), ordering).optimize();
  EXPECT_DOUBLES_EQUAL(2.0 / 3.0, solution.at(0)(0), 1e-9);
  EXPECT_DOUBLES_EQUAL(4.0 / 3.0, solution.at(1)(0), 1e-9);
}

/* ************************************************************************* */
// Each tree and weight scheme should add exactly one distinct loop edge.
TEST(SubgraphSolver, DistinctAugmentation) {
  using Params = SubgraphBuilderParameters;
  GaussianFactorGraph graph;
  const Matrix A = Matrix::Identity(1, 1);
  graph.add(0, A, Vector1{1.0});
  graph.add(0, -A, 1, A, Vector1{1.0});
  graph.add(1, -A, 2, A, Vector1{1.0});
  graph.add(0, -A, 2, A, Vector1{3.0});
  graph.add(0, -A, 2, A, Vector1{4.0});

  for (auto tree : {Params::NATURALCHAIN, Params::BFS, Params::KRUSKAL}) {
    for (auto weight : {Params::EQUAL, Params::RHS_2NORM, Params::LHS_FNORM,
                        Params::RANDOM}) {
      Params params;
      params.skeletonType = tree;
      params.skeletonWeight = weight;
      const auto indices = SubgraphBuilder(params)(graph).edgeIndices();
      const set<size_t> unique(indices.begin(), indices.end());
      EXPECT_LONGS_EQUAL(4, indices.size());
      EXPECT_LONGS_EQUAL(4, unique.size());
      EXPECT(unique.count(0));
    }
  }
}

/* ************************************************************************* */
// Only one loop has positive weight, even though the budget allows two.
TEST(SubgraphSolver, ZeroWeightLoop) {
  GaussianFactorGraph graph;
  const Matrix A = Matrix::Identity(1, 1);
  graph.add(0, A, Vector1{0.0});
  graph.add(0, -A, 1, A, Vector1{1.0});
  graph.add(1, -A, 2, A, Vector1{1.0});
  graph.add(2, A, Vector1{0.0});
  graph.add(0, -A, 2, A, Vector1{0.0});
  graph.add(0, -A, 2, A, Vector1{3.0});

  SubgraphBuilderParameters params;
  params.skeletonType = SubgraphBuilderParameters::NATURALCHAIN;
  params.skeletonWeight = SubgraphBuilderParameters::RHS_2NORM;
  const auto indices = SubgraphBuilder(params)(graph).edgeIndices();
  EXPECT(indices == vector<size_t>({0, 3, 1, 2, 5}));
}

/* ************************************************************************* */
// A compact unary row needs a weight slot even with zero augmentation.
TEST(SubgraphSolver, CompactUnaryWeight) {
  GaussianFactorGraph graph;
  auto batch = std::make_shared<BatchJacobianFactor<1, 1>>(
      KeyVector{0}, vector<size_t>{1});
  batch->addRow({0}, {I_1x1}, Vector1{2.0});
  graph.push_back(batch);
  using Params = SubgraphBuilderParameters;
  Params params;
  params.skeletonType = Params::NATURALCHAIN;
  for (auto scheme : {Params::RHS_2NORM, Params::LHS_FNORM}) {
    params.skeletonWeight = scheme;
    const auto indices = SubgraphBuilder(params)(graph).edgeIndices();
    EXPECT(indices == vector<size_t>({0}));
  }
}

/* ************************************************************************* */
// Norm weighting must not materialize all 10,000 columns for each row.
TEST(SubgraphSolver, WideBatchWeights) {
  struct CompactOnly : BatchJacobianFactor<1, 1, 1> {
    using BatchJacobianFactor::BatchJacobianFactor;
    JacobianFactor toJacobianFactor() const override {
      throw logic_error("Unexpected dense batch conversion");
    }
  };
  constexpr size_t count = 10000;
  KeyVector keys(count);
  iota(keys.begin(), keys.end(), Key{0});
  auto batch = std::make_shared<CompactOnly>(keys, vector<size_t>(count, 1));
  GaussianFactorGraph graph;
  for (DenseIndex i = 1; i < static_cast<DenseIndex>(count); ++i) {
    batch->addRow({i - 1, i}, {-I_1x1, I_1x1}, Vector1{1.0});
    graph.add(i - 1, -I_1x1, i, I_1x1, Vector1{1.0});
  }
  graph.push_back(batch);
  using Params = SubgraphBuilderParameters;
  Params params;
  params.skeletonType = Params::NATURALCHAIN;
  params.augmentationFactor = 0.0;
  for (auto scheme : {Params::RHS_2NORM, Params::LHS_FNORM}) {
    params.skeletonWeight = scheme;
    EXPECT_LONGS_EQUAL(count - 1, SubgraphBuilder(params)(graph).size());
  }
}

/* ************************************************************************* */
// Parallel measurements cannot supply a missing link. On a complete chain,
// the second measurement must still contribute to the full objective.
TEST(SubgraphSolver, NaturalChainCoverage) {
  GaussianFactorGraph graph;
  graph.add(0, I_1x1, Vector1{0.0});
  graph.add(0, -I_1x1, 1, I_1x1, Vector1{1.0});
  graph.add(1, I_1x1, 0, -I_1x1, Vector1{3.0});
  graph.add(0, -I_1x1, 2, I_1x1, Vector1{3.0});
  SubgraphBuilderParameters params;
  params.skeletonType = SubgraphBuilderParameters::NATURALCHAIN;
  params.skeletonWeight = SubgraphBuilderParameters::EQUAL;
  params.augmentationFactor = 0.0;
  const SubgraphBuilder builder(params);
  CHECK_EXCEPTION(builder(graph), runtime_error);

  graph.add(1, -I_1x1, 2, I_1x1, Vector1{1.0});
  EXPECT(builder(graph).edgeIndices() == vector<size_t>({0, 1, 4}));
  const auto solution =
      SubgraphSolver(graph, SubgraphSolverParameters(params),
                     Ordering::Natural(graph)).optimize();
  EXPECT_DOUBLES_EQUAL(2.0, solution.at(1)(0), 1e-8);
  EXPECT_DOUBLES_EQUAL(3.0, solution.at(2)(0), 1e-8);
  EXPECT_DOUBLES_EQUAL(1.0, graph.error(solution), 1e-8);
}

/* ************************************************************************* */
// Invalid norms must be rejected before sorting or masking even a prior.
TEST(SubgraphSolver, NonfiniteNorm) {
  SubgraphBuilderParameters params;
  params.skeletonWeight = SubgraphBuilderParameters::RHS_2NORM;
  const SubgraphBuilder builder(params);
  for (double rhs : {numeric_limits<double>::quiet_NaN(),
                     numeric_limits<double>::infinity(), 1e200}) {
    GaussianFactorGraph graph;
    graph.add(0, I_1x1, Vector1{rhs});
    CHECK_EXCEPTION(builder(graph), invalid_argument);
  }
}

/* ************************************************************************* */
// BFS would otherwise emit the ternary factor twice as it discovers two keys.
TEST(SubgraphSolver, RejectTernaryBfs) {
  GaussianFactorGraph graph;
  graph.add(0, I_1x1, Vector1{1.0});
  graph.add(0, I_1x1, 1, I_1x1, 2, I_1x1, Vector1{0.0});
  SubgraphBuilderParameters params;
  params.skeletonType = SubgraphBuilderParameters::BFS;
  const SubgraphBuilder builder(params);
  CHECK_EXCEPTION(builder(graph), invalid_argument);
}

/* ************************************************************************* */
// Connectivity alone leaves the second coordinate of key 1 unconstrained.
// Disable augmentation to force recovery regardless of the random stream.
TEST(SubgraphSolver, RankDeficientSample) {
  using Params = SubgraphBuilderParameters;
  Params params;
  params.skeletonType = Params::BFS;
  params.skeletonWeight = Params::EQUAL;
  const Matrix12 u{{1.0, 0.0}}, v{{0.0, 1.0}};
  for (bool swapLoops : {false, true}) {
    GaussianFactorGraph graph;
    graph.add(0, I_1x1, Vector1{1.0});
    graph.add(0, -I_1x1, 1, u, Vector1{1.0});
    graph.add(0, -I_1x1, 1, v, Vector1{1.0});
    graph.add(0, -I_1x1, 1, u, Vector1{3.0});
    if (swapLoops) std::swap(graph[2], graph[3]);
    const auto ordering = Ordering::Natural(graph);
    for (double budget : {0.0, 1.0}) {
      params.augmentationFactor = budget;
      const auto solution =
          SubgraphSolver(graph, SubgraphSolverParameters(params), ordering)
              .optimize();
      EXPECT(assert_equal(Vector1{1.0}, solution.at(0), 1e-8));
      EXPECT(assert_equal(Vector2{3.0, 2.0}, solution.at(1), 1e-8));

      PCGSolverParameters pcg(
          std::make_shared<SubgraphPreconditionerParameters>(params));
      const auto result = PCGSolver(pcg).optimizeDetailed(graph);
      CHECK(result.stats.converged());
      EXPECT(assert_equal(solution, result.solution, 1e-8));
      EXPECT_DOUBLES_EQUAL(1.0, graph.error(result.solution), 1e-8);
      // Full QR gives an exact split preconditioner for the normal matrix.
      if (budget == 0.0) EXPECT_LONGS_EQUAL(1, result.stats.iterations);
    }
  }
}

/* ************************************************************************* */
// Each verbose consumer reports only its own full-graph retry. A successful
// sample and the default silent mode should produce no retry messages.
TEST(SubgraphSolver, RecoveryDiagnostics) {
  SubgraphBuilderParameters params;
  params.skeletonType = SubgraphBuilderParameters::BFS;
  params.skeletonWeight = SubgraphBuilderParameters::EQUAL;
  params.augmentationFactor = 0.0;
  for (bool deficient : {false, true}) {
    GaussianFactorGraph graph;
    graph.add(0, I_1x1, Vector1{0.0});
    graph.add(0, -I_1x1, 1, (deficient ? 0.0 : 1.0) * I_1x1, Vector1{0.0});
    graph.add(0, -I_1x1, 1, I_1x1, Vector1{1.0});
    for (bool verbose : {false, true}) {
      SubgraphSolverParameters solverParams(params);
      SubgraphPreconditionerParameters pcParams(params);
      if (verbose) {
        solverParams.setVerbosity("COMPLEXITY");
        pcParams.verbosity_ = PreconditionerParameters::COMPLEXITY;
      }
      RedirectCout capture;
      const SubgraphSolver solver(graph, solverParams, Ordering::Natural(graph));
      SubgraphPreconditioner pc(pcParams);
      pc.build(graph, KeyInfo(graph), {});
      const string output = capture.str();
      for (const string name : {"SubgraphSolver", "SubgraphPreconditioner"}) {
        const string message = name + ": indeterminate sample, retrying full-graph QR";
        const auto first = output.find(message);
        EXPECT((first != string::npos) == (verbose && deficient));
        EXPECT(first == output.rfind(message));
      }
    }
  }
}

/* ************************************************************************* */
// Retrying with every row must still expose a singular full system.
TEST(SubgraphSolver, SingularFullGraph) {
  GaussianFactorGraph graph;
  const Matrix12 u{{1.0, 0.0}};
  graph.add(0, I_1x1, Vector1{1.0});
  graph.add(0, -I_1x1, 1, u, Vector1{1.0});
  graph.add(0, -I_1x1, 1, u, Vector1{2.0});
  SubgraphBuilderParameters params;
  params.augmentationFactor = 0.0;
  const auto ordering = Ordering::Natural(graph);
  CHECK_EXCEPTION(SubgraphSolver(graph, SubgraphSolverParameters(params),
                                 ordering),
                  IndeterminateSystemException);
  PCGSolverParameters pcg(
      std::make_shared<SubgraphPreconditionerParameters>(params));
  CHECK_EXCEPTION(PCGSolver(pcg).optimizeDetailed(graph),
                  IndeterminateSystemException);
}

/* ************************************************************************* */
// Exercise the automatic split with the default augmentation factor.
TEST( SubgraphSolver, constructor1 )
{
  // Build a planar graph
  const auto [Ab, xtrue] = example::planarGraph(N); // A*x-b

  // The first constructor just takes a factor graph (and kParameters)
  // and it will split the graph into A1 and A2, where A1 is a spanning tree
  SubgraphSolver solver(Ab, kParameters, kOrdering);
  VectorValues optimized = solver.optimize(); // does PCG optimization
  DOUBLES_EQUAL(0.0, error(Ab, optimized), 1e-5);
}

/* ************************************************************************* */
TEST( SubgraphSolver, constructor2 )
{
  // Build a planar graph
  size_t N = 3;
  const auto [Ab, xtrue] = example::planarGraph(N); // A*x-b

  // Get the spanning tree, A1*x-b1 and A2*x-b2
  const auto [Ab1, Ab2] = example::splitOffPlanarTree(N, Ab);

  // The second constructor takes two factor graphs, so the caller can specify
  // the preconditioner (Ab1) and the constraints that are left out (Ab2)
  SubgraphSolver solver(Ab1, Ab2, kParameters, kOrdering);
  VectorValues optimized = solver.optimize();
  DOUBLES_EQUAL(0.0, error(Ab, optimized), 1e-5);
}

/* ************************************************************************* */
TEST( SubgraphSolver, constructor3 )
{
  // Build a planar graph
  size_t N = 3;
  const auto [Ab, xtrue] = example::planarGraph(N); // A*x-b

  // Get the spanning tree and corresponding kOrdering
  // A1*x-b1 and A2*x-b2
  const auto [Ab1, Ab2] = example::splitOffPlanarTree(N, Ab);

  // The caller solves |A1*x-b1|^2 == |R1*x-c1|^2, where R1 is square UT
  auto Rc1 = *Ab1.eliminateSequential();

  // The third constructor allows the caller to pass an already solved preconditioner Rc1_
  // as a Bayes net, in addition to the "loop closing constraints" Ab2, as before
  SubgraphSolver solver(Rc1, Ab2, kParameters);
  VectorValues optimized = solver.optimize();
  DOUBLES_EQUAL(0.0, error(Ab, optimized), 1e-5);
}

/* ************************************************************************* */
int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
/* ************************************************************************* */
