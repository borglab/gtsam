/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testHybridBayesTree.cpp
 * @brief   Unit tests for HybridBayesTree
 * @author  Varun Agrawal
 * @date    August 2022
 */

#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/VectorConstants.h>
#include <gtsam/base/serializationTestHelpers.h>
#include <gtsam/discrete/DiscreteFactorGraph.h>
#include <gtsam/hybrid/HybridBayesTree.h>
#include <gtsam/hybrid/HybridGaussianISAM.h>
#include <gtsam/inference/DotWriter.h>

#include <cmath>
#include <numeric>

#include "DiscreteFixture.h"
#include "Switching.h"

// Include for test suite
#include <CppUnitLite/TestHarness.h>

using namespace std;
using namespace gtsam;
using symbol_shorthand::D;
using symbol_shorthand::M;
using symbol_shorthand::X;
using symbol_shorthand::Y;

static const DiscreteKey m0(M(0), 2), m1(M(1), 2), m2(M(2), 2), m3(M(3), 2);

/* ************************************************************************* */
TEST(HybridGaussianFactorGraph, EliminateMultifrontal) {
  // Test multifrontal elimination
  HybridGaussianFactorGraph hfg;

  // Add priors on x0 and c1
  hfg.add(JacobianFactor(X(0), I_3x3, Z_3x1));
  hfg.add(DecisionTreeFactor(m1, {2, 8}));

  Ordering ordering;
  ordering.push_back(X(0));
  auto result = hfg.eliminatePartialMultifrontal(ordering);

  EXPECT_LONGS_EQUAL(result.first->size(), 1);
  EXPECT_LONGS_EQUAL(result.second->size(), 1);
}

/* ************************************************************************* */
TEST(HybridGaussianFactorGraph,
     HybridGaussianFactorGraphEliminateFullMultifrontalSimple) {
  HybridGaussianFactorGraph hfg;

  hfg.add(JacobianFactor(X(0), I_3x3, Z_3x1));
  hfg.add(JacobianFactor(X(0), I_3x3, X(1), -I_3x3, Z_3x1));

  hfg.add(HybridGaussianFactor(m1, two_component_fixture::components(X(1))));

  hfg.add(DecisionTreeFactor(m1, {2, 8}));
  hfg.add(DecisionTreeFactor({m1, m2}, "1 2 3 4"));

  HybridBayesTree::shared_ptr result = hfg.eliminateMultifrontal();

  // The bayes tree should have 3 cliques
  EXPECT_LONGS_EQUAL(3, result->size());
}

/* ************************************************************************* */
TEST(HybridGaussianFactorGraph, eliminateFullMultifrontalCLG) {
  HybridGaussianFactorGraph hfg;

  // Prior on x0
  hfg.add(JacobianFactor(X(0), I_3x3, Z_3x1));
  // Factor between x0-x1
  hfg.add(JacobianFactor(X(0), I_3x3, X(1), -I_3x3, Z_3x1));

  // Hybrid factor P(x1|c1)
  hfg.add(HybridGaussianFactor(m1, two_component_fixture::components(X(1))));
  // Prior factor on c1
  hfg.add(DecisionTreeFactor(m1, {2, 8}));

  // Get a constrained ordering keeping c1 last
  auto ordering_full = HybridOrdering(hfg);

  // Returns a Hybrid Bayes Tree with distribution P(x0|x1)P(x1|c1)P(c1)
  HybridBayesTree::shared_ptr hbt = hfg.eliminateMultifrontal(ordering_full);

  EXPECT_LONGS_EQUAL(3, hbt->size());
}

/* ************************************************************************* */
// Check assembling the Bayes Tree roots after we do partial elimination
TEST(HybridGaussianFactorGraph, eliminateFullMultifrontalTwoClique) {
  HybridGaussianFactorGraph hfg;

  hfg.add(JacobianFactor(X(0), I_3x3, X(1), -I_3x3, Z_3x1));
  hfg.add(JacobianFactor(X(1), I_3x3, X(2), -I_3x3, Z_3x1));

  hfg.add(HybridGaussianFactor(m0, two_component_fixture::components(X(0))));
  hfg.add(HybridGaussianFactor(m1, two_component_fixture::components(X(2))));

  hfg.add(DecisionTreeFactor({m1, m2}, "1 2 3 4"));

  hfg.add(JacobianFactor(X(3), I_3x3, X(4), -I_3x3, Z_3x1));
  hfg.add(JacobianFactor(X(4), I_3x3, X(5), -I_3x3, Z_3x1));

  hfg.add(HybridGaussianFactor(m3, two_component_fixture::components(X(3))));
  hfg.add(HybridGaussianFactor(m2, two_component_fixture::components(X(5))));

  auto ordering_full =
      Ordering::ColamdConstrainedLast(hfg, {M(0), M(1), M(2), M(3)});

  const auto [hbt, remaining] = hfg.eliminatePartialMultifrontal(ordering_full);

  // 9 cliques in the bayes tree and 0 remaining variables to eliminate.
  EXPECT_LONGS_EQUAL(9, hbt->size());
  EXPECT_LONGS_EQUAL(0, remaining->size());

  /*
  (Fan) Explanation: the Junction tree will need to re-eliminate to get to the
  marginal on X(1), which is not possible because it involves eliminating
  discrete before continuous. The solution to this, however, is in Murphy02.
  TLDR is that this is 1. expensive and 2. inexact. nevertheless it is doable.
  And I believe that we should do this.
  */
}

/* ************************************************************************* */
void dotPrint(const HybridGaussianFactorGraph::shared_ptr& hfg,
              const HybridBayesTree::shared_ptr& hbt,
              const Ordering& ordering) {
  DotWriter dw;
  dw.positionHints['c'] = 2;
  dw.positionHints['x'] = 1;
  std::cout << hfg->dot(DefaultKeyFormatter, dw);
  std::cout << "\n";
  hbt->dot(std::cout);

  std::cout << "\n";
  std::cout << hfg->eliminateSequential(ordering)->dot(DefaultKeyFormatter, dw);
}

/* ************************************************************************* */
// TODO(fan): make a graph like Varun's paper one
TEST(HybridGaussianFactorGraph, Switching) {
  auto N = 12;
  auto hfg = makeSwitchingChain(N);

  // X(5) will be the center, X(1-4), X(6-9)
  // X(3), X(7)
  // X(2), X(8)
  // X(1), X(4), X(6), X(9)
  // M(5) will be the center, M(1-4), M(6-8)
  // M(3), M(7)
  // M(1), M(4), M(2), M(6), M(8)
  // auto ordering_full =
  //     Ordering(KeyVector{X(1), X(4), X(2), X(6), X(9), X(8), X(3), X(7),
  //     X(5),
  //                        M(1), M(4), M(2), M(6), M(8), M(3), M(7), M(5)});
  Ordering ordering;

  {
    std::vector<int> naturalX(N);
    std::iota(naturalX.begin(), naturalX.end(), 1);
    std::vector<Key> ordX;
    std::transform(naturalX.begin(), naturalX.end(), std::back_inserter(ordX),
                   [](int x) { return X(x); });

    auto [ndX, lvls] = makeBinaryOrdering(ordX);
    std::copy(ndX.begin(), ndX.end(), std::back_inserter(ordering));
  }
  {
    std::vector<int> naturalC(N - 1);
    std::iota(naturalC.begin(), naturalC.end(), 1);
    std::vector<Key> ordC;
    std::transform(naturalC.begin(), naturalC.end(), std::back_inserter(ordC),
                   [](int x) { return M(x); });

    const auto [ndC, lvls] = makeBinaryOrdering(ordC);
    std::copy(ndC.begin(), ndC.end(), std::back_inserter(ordering));
  }

  const auto [hbt, remaining] = hfg->eliminatePartialMultifrontal(ordering);

  // 12 cliques in the bayes tree and 0 remaining variables to eliminate.
  EXPECT_LONGS_EQUAL(12, hbt->size());
  EXPECT_LONGS_EQUAL(0, remaining->size());
}

/* ************************************************************************* */
// TODO(fan): make a graph like Varun's paper one
TEST(HybridGaussianFactorGraph, SwitchingISAM) {
  auto N = 11;
  auto hfg = makeSwitchingChain(N);

  // X(5) will be the center, X(1-4), X(6-9)
  // X(3), X(7)
  // X(2), X(8)
  // X(1), X(4), X(6), X(9)
  // M(5) will be the center, M(1-4), M(6-8)
  // M(3), M(7)
  // M(1), M(4), M(2), M(6), M(8)
  // auto ordering_full =
  //     Ordering(KeyVector{X(1), X(4), X(2), X(6), X(9), X(8), X(3), X(7),
  //     X(5),
  //                        M(1), M(4), M(2), M(6), M(8), M(3), M(7), M(5)});
  Ordering ordering;

  {
    std::vector<int> naturalX(N);
    std::iota(naturalX.begin(), naturalX.end(), 1);
    std::vector<Key> ordX;
    std::transform(naturalX.begin(), naturalX.end(), std::back_inserter(ordX),
                   [](int x) { return X(x); });

    auto [ndX, lvls] = makeBinaryOrdering(ordX);
    std::copy(ndX.begin(), ndX.end(), std::back_inserter(ordering));
  }
  {
    std::vector<int> naturalC(N - 1);
    std::iota(naturalC.begin(), naturalC.end(), 1);
    std::vector<Key> ordC;
    std::transform(naturalC.begin(), naturalC.end(), std::back_inserter(ordC),
                   [](int x) { return M(x); });

    // std::copy(ordC.begin(), ordC.end(), std::back_inserter(ordering));
    const auto [ndC, lvls] = makeBinaryOrdering(ordC);
    std::copy(ndC.begin(), ndC.end(), std::back_inserter(ordering));
  }

  const auto [hbt, remaining] = hfg->eliminatePartialMultifrontal(ordering);

  auto new_fg = makeSwitchingChain(12);
  auto isam = HybridGaussianISAM(*hbt);

  // Run an ISAM update.
  HybridGaussianFactorGraph factorGraph;
  factorGraph.push_back(new_fg->at(new_fg->size() - 2));
  factorGraph.push_back(new_fg->at(new_fg->size() - 1));
  isam.update(factorGraph);

  // ISAM should have 12 factors after the last update
  EXPECT_LONGS_EQUAL(12, isam.size());
}

/* ************************************************************************* */
TEST(HybridGaussianFactorGraph, SwitchingTwoVar) {
  const int N = 7;
  auto hfg = makeSwitchingChain(N, X);
  hfg->push_back(*makeSwitchingChain(N, Y, D));

  for (int t = 1; t <= N; t++) {
    hfg->add(JacobianFactor(X(t), I_3x3, Y(t), -I_3x3, Vector3(1.0, 0.0, 0.0)));
  }

  KeyVector ordering;

  KeyVector naturalX(N);
  std::iota(naturalX.begin(), naturalX.end(), 1);
  KeyVector ordX;
  for (size_t i = 1; i <= N; i++) {
    ordX.emplace_back(X(i));
    ordX.emplace_back(Y(i));
  }

  for (size_t i = 1; i <= N - 1; i++) {
    ordX.emplace_back(M(i));
  }
  for (size_t i = 1; i <= N - 1; i++) {
    ordX.emplace_back(D(i));
  }

  {
    DotWriter dw;
    dw.positionHints['x'] = 1;
    dw.positionHints['c'] = 0;
    dw.positionHints['d'] = 3;
    dw.positionHints['y'] = 2;
    // std::cout << hfg->dot(DefaultKeyFormatter, dw);
    // std::cout << "\n";
  }

  {
    DotWriter dw;
    dw.positionHints['y'] = 9;
    // dw.positionHints['c'] = 0;
    // dw.positionHints['d'] = 3;
    dw.positionHints['x'] = 1;
    // std::cout << "\n";
    // std::cout << hfg->eliminateSequential(Ordering(ordX))
    //                  ->dot(DefaultKeyFormatter, dw);
    // hfg->eliminateMultifrontal(Ordering(ordX))->dot(std::cout);
  }

  Ordering ordering_partial;
  for (size_t i = 1; i <= N; i++) {
    ordering_partial.emplace_back(X(i));
    ordering_partial.emplace_back(Y(i));
  }
  const auto [hbn, remaining] =
      hfg->eliminatePartialSequential(ordering_partial);

  EXPECT_LONGS_EQUAL(14, hbn->size());
  EXPECT_LONGS_EQUAL(11, remaining->size());

  {
    DotWriter dw;
    dw.positionHints['x'] = 1;
    dw.positionHints['c'] = 0;
    dw.positionHints['d'] = 3;
    dw.positionHints['y'] = 2;
    // std::cout << remaining->dot(DefaultKeyFormatter, dw);
    // std::cout << "\n";
  }
}

/* ****************************************************************************/
// Test multifrontal optimize
TEST(HybridBayesTree, OptimizeMultifrontal) {
  Switching s(4);

  HybridBayesTree::shared_ptr hybridBayesTree =
      s.linearizedFactorGraph().eliminateMultifrontal();
  HybridValues delta = hybridBayesTree->optimize();

  VectorValues expectedValues;
  expectedValues.insert(X(0), -0.999904 * Vector1::Ones());
  expectedValues.insert(X(1), -0.99029 * Vector1::Ones());
  expectedValues.insert(X(2), -1.00971 * Vector1::Ones());
  expectedValues.insert(X(3), -1.0001 * Vector1::Ones());

  EXPECT(assert_equal(expectedValues, delta.continuous(), 1e-5));
}

namespace optimize_fixture {
HybridGaussianFactorGraph GetGaussianFactorGraph(size_t N) {
  Switching s(N);
  HybridGaussianFactorGraph graph;

  for (size_t i = 0; i < N - 1; i++) {
    graph.push_back(s.linearBinaryFactors.at(i));
  }
  for (size_t i = 0; i < N; i++) {
    graph.push_back(s.linearUnaryFactors.at(i));
  }
  for (size_t i = 0; i < N - 1; i++) {
    graph.push_back(s.modeChain.at(i));
  }

  return graph;
}
}  // namespace optimize_fixture

/* ****************************************************************************/
// Test for optimizing a HybridBayesTree with a given assignment.
TEST(HybridBayesTree, OptimizeAssignment) {
  using namespace optimize_fixture;

  size_t N = 4;

  HybridGaussianISAM isam;

  // Add the 3 hybrid factors, x0-x1, x1-x2, x2-x3
  // Then add the Gaussian factors, 1 prior on X(0),
  // 3 measurements on X(1), X(2), X(3)
  // Finally add the discrete factors
  // m0, m1-m0, m2-m1
  HybridGaussianFactorGraph graph1 = GetGaussianFactorGraph(N);

  isam.update(graph1);

  DiscreteValues assignment;
  assignment[M(0)] = 1;
  assignment[M(1)] = 1;
  assignment[M(2)] = 1;

  VectorValues delta = isam.optimize(assignment);

  // The linearization point has the same value as the key index,
  // e.g. X(1) = 1, X(2) = 2,
  // but the factors specify X(k) = k-1, so delta should be -1.
  VectorValues expected_delta;
  expected_delta.insert(make_pair(X(0), -Vector1::Ones()));
  expected_delta.insert(make_pair(X(1), -Vector1::Ones()));
  expected_delta.insert(make_pair(X(2), -Vector1::Ones()));
  expected_delta.insert(make_pair(X(3), -Vector1::Ones()));

  EXPECT(assert_equal(expected_delta, delta));

  Switching s(N);
  // Create ordering.
  Ordering ordering;
  for (size_t k = 0; k < s.K; k++) ordering.push_back(X(k));

  const auto [hybridBayesNet, remainingFactorGraph] =
      s.linearizedFactorGraph().eliminatePartialSequential(ordering);

  GaussianBayesNet gbn = hybridBayesNet->choose(assignment);
  VectorValues expected = gbn.optimize();

  EXPECT(assert_equal(expected, delta));
}

/* ****************************************************************************/
// Test for optimizing a HybridBayesTree.
TEST(HybridBayesTree, Optimize) {
  using namespace optimize_fixture;

  size_t N = 4;

  HybridGaussianISAM isam;
  // Add the 3 hybrid factors, x0-x1, x1-x2, x2-x3
  // Then add the Gaussian factors, 1 prior on X(0),
  // 3 measurements on X(1), X(2), X(3)
  // Finally add the discrete factors
  // m0, m1-m0, m2-m1
  HybridGaussianFactorGraph graph1 = GetGaussianFactorGraph(N);

  isam.update(graph1);

  HybridValues delta = isam.optimize();

  Switching s(N);
  // Create ordering.
  Ordering ordering;
  for (size_t k = 0; k < s.K; k++) ordering.push_back(X(k));

  const auto [hybridBayesNet, remainingFactorGraph] =
      s.linearizedFactorGraph().eliminatePartialSequential(ordering);

  DiscreteFactorGraph dfg = remainingFactorGraph->discreteFactors();

  // Add the probabilities for each branch
  DiscreteKeys discrete_keys = {{M(0), 2}, {M(1), 2}, {M(2), 2}};
  vector<double> probs = {0.012519475, 0.041280228, 0.075018647, 0.081663656,
                          0.037152205, 0.12248971,  0.07349729,  0.08};
  dfg.emplace_shared<DecisionTreeFactor>(discrete_keys, probs);

  DiscreteValues expectedMPE = dfg.optimize();
  VectorValues expectedValues = hybridBayesNet->optimize(expectedMPE);

  EXPECT(assert_equal(expectedMPE, delta.discrete()));
  EXPECT(assert_equal(expectedValues, delta.continuous()));
}

/* ****************************************************************************/
// Test for choosing a GaussianBayesTree from a HybridBayesTree.
TEST(HybridBayesTree, Choose) {
  using namespace optimize_fixture;

  size_t N = 4;

  HybridGaussianISAM isam;

  // Add the 3 hybrid factors, x0-x1, x1-x2, x2-x3
  // Then add the Gaussian factors, 1 prior on X(0),
  // 3 measurements on X(1), X(2), X(3)
  // Finally add the discrete factors
  // m0, m1-m0, m2-m1
  HybridGaussianFactorGraph graph1 = GetGaussianFactorGraph(N);

  isam.update(graph1);

  DiscreteValues assignment;
  assignment[M(0)] = 1;
  assignment[M(1)] = 1;
  assignment[M(2)] = 1;

  GaussianBayesTree gbt = isam.choose(assignment);

  // Specify ordering so it matches that of HybridGaussianISAM.
  Switching s(N);
  Ordering ordering(KeyVector{X(0), X(1), X(2), X(3), M(0), M(1), M(2)});
  auto bayesTree = s.linearizedFactorGraph().eliminateMultifrontal(ordering);

  auto expected_gbt = bayesTree->choose(assignment);

  EXPECT(assert_equal(expected_gbt, gbt));
}

/* ************************************************************************* */
// An empty tree has no cliques that pruning could remove, so optimizing it
// under an explicit assignment returns empty values instead of throwing.
TEST(HybridBayesTree, OptimizeEmptyTree) {
  EXPECT(assert_equal(VectorValues(),
                      HybridBayesTree().optimize(DiscreteValues())));
}

/* ************************************************************************* */
TEST(HybridBayesTree, Dot) {
  // Create a HybridGaussianFactorGraph
  HybridGaussianFactorGraph hgfg;

  // Gaussian Factor (prior on X0)
  auto priorModel = noiseModel::Isotropic::Sigma(1, 1.0);
  Matrix A = -Matrix::Identity(1, 1);
  Vector b = Vector::Zero(1);
  hgfg.emplace_shared<JacobianFactor>(X(0), A, b, priorModel);

  // Discrete Factor (prior on D0)
  DiscreteKey dk0(D(0), 2);
  hgfg.emplace_shared<DecisionTreeFactor>(dk0, "0.7 0.3");

  // Hybrid Gaussian Factor (measurement on X1 depends on D1)
  DiscreteKey dk1(D(1), 2);
  // Measurement model 0: N(X1; 0, 1)
  auto meas0Model = noiseModel::Isotropic::Sigma(1, 1.0);
  Matrix A1 = Matrix::Identity(1, 1);
  Vector b1 = Vector::Zero(1);
  std::vector<GaussianFactor::shared_ptr> components;
  components.push_back(std::make_shared<JacobianFactor>(X(1), A1, b1, meas0Model));
  // Measurement model 1: N(X1; 2, 0.5)
  auto meas1Model = noiseModel::Isotropic::Sigma(1, 0.5);
  Vector b2{{2.0}};
  components.push_back(std::make_shared<JacobianFactor>(X(1), A1, b2, meas1Model));
  hgfg.emplace_shared<HybridGaussianFactor>(dk1, components);

  // Eliminate multifrontal and check number of cliques
  auto hbt = hgfg.eliminateMultifrontal();
  EXPECT_LONGS_EQUAL(4, hbt->size());

  std::string expected =
    R"(digraph G{
8646911284551352320[label="x0"];
7205759403792793600[label="d0"];
7205759403792793601[label="d1"];
7205759403792793601->8646911284551352321
8646911284551352321[label="x1 : d1"];
})";
  EXPECT(assert_equal(expected, hbt->dot(DefaultKeyFormatter)));
}

/* ************************************************************************* */
namespace prune_fixture {

/*
 * Hybrid graph on x0 and binary modes m0, m1: a unit prior on x0, a unit
 * measurement of x0 whose mean is 2 when m0 = 0 and 0 when m0 = 1, and a joint
 * discrete factor on (m0, m1) given by `table`. Elimination gives a discrete
 * root clique on (m0, m1) and a hybrid clique x0 | m0.
 *
 * Eliminating x0 weights each mode by exp(-min over x0 of the Gaussian error),
 * since both modes share one noise model and hence one normalization constant.
 * For mean mu the error is x0^2 / 2 + (x0 - mu)^2 / 2, minimized at mu / 2 with
 * value mu^2 / 4, so the weights are exp(-1) for m0 = 0 and 1 for m0 = 1, and
 * P(m0, m1) is proportional to table(m0, m1) * weight(m0).
 */
HybridGaussianFactorGraph GetGraph(const std::string& table) {
  HybridGaussianFactorGraph graph;
  const auto model = noiseModel::Isotropic::Sigma(1, 1.0);
  graph.emplace_shared<JacobianFactor>(X(0), I_1x1, Vector1(0.0), model);
  std::vector<GaussianFactor::shared_ptr> components{
      std::make_shared<JacobianFactor>(X(0), I_1x1, Vector1(2.0), model),
      std::make_shared<JacobianFactor>(X(0), I_1x1, Vector1(0.0), model)};
  graph.emplace_shared<HybridGaussianFactor>(m0, components);
  graph.emplace_shared<DecisionTreeFactor>(DiscreteKeys{m0, m1}, table);
  return graph;
}

// Probability the root clique assigns to (m0, m1) = (mode0, mode1).
double RootProbability(const HybridBayesTree& bayesTree, size_t mode0,
                       size_t mode1) {
  DiscreteValues assignment{{M(0), mode0}, {M(1), mode1}};
  return bayesTree[M(0)]->conditional()->asDiscrete()->evaluate(assignment);
}

// With table [1 2 3 4], P(m0, m1) is proportional to [e^-1, 2e^-1, 3, 4], so
// pruning to 2 keeps (1, 0) and (1, 1), renormalizes them to 3/7 and 4/7,
// removes the m0 = 0 component of x0 | m0, and leaves the MPE (1, 1)
// unchanged. There are no ties, so Throw passes.
TEST(HybridBayesTree, PruneKeepsMostProbable) {
  HybridBayesTree::shared_ptr bayesTree =
      GetGraph("1 2 3 4").eliminateMultifrontal();
  EXPECT_LONGS_EQUAL(2, bayesTree->size());
  EXPECT_LONGS_EQUAL(
      2, (*bayesTree)[X(0)]->conditional()->asHybrid()->nrComponents());
  const double weight0 = std::exp(-1.0);
  const double normalizer = 3.0 * weight0 + 7.0;
  EXPECT_DOUBLES_EQUAL(weight0 / normalizer,
                       RootProbability(*bayesTree, 0, 0), 1e-9);
  EXPECT_DOUBLES_EQUAL(4.0 / normalizer, RootProbability(*bayesTree, 1, 1),
                       1e-9);
  const DiscreteValues expectedMPE{{M(0), 1}, {M(1), 1}};
  EXPECT(assert_equal(expectedMPE, bayesTree->mpe()));

  bayesTree->prune(2, PruneTiePolicy::Throw);

  EXPECT_DOUBLES_EQUAL(0.0, RootProbability(*bayesTree, 0, 0), 1e-9);
  EXPECT_DOUBLES_EQUAL(0.0, RootProbability(*bayesTree, 0, 1), 1e-9);
  EXPECT_DOUBLES_EQUAL(3.0 / 7.0, RootProbability(*bayesTree, 1, 0), 1e-9);
  EXPECT_DOUBLES_EQUAL(4.0 / 7.0, RootProbability(*bayesTree, 1, 1), 1e-9);
  const auto hybrid = (*bayesTree)[X(0)]->conditional()->asHybrid();
  EXPECT(hybrid->pruned());
  EXPECT_LONGS_EQUAL(1, hybrid->nrComponents());
  EXPECT(!hybrid->choose({{M(0), 0}}));
  EXPECT(assert_equal(expectedMPE, bayesTree->mpe()));
}

// With a uniform table, P(m0, m1) is proportional to [e^-1, e^-1, 1, 1], so
// pruning to 1 has to choose between the equally likely (1, 0) and (1, 1).
// Throw must raise before modifying the tree; Ignore must keep one of them
// with probability 1 and remove the m0 = 0 component of x0 | m0.
TEST(HybridBayesTree, PruneTiePolicy) {
  const HybridGaussianFactorGraph graph = GetGraph("1 1 1 1");
  HybridBayesTree::shared_ptr bayesTree = graph.eliminateMultifrontal();

  CHECK_EXCEPTION(bayesTree->prune(1, PruneTiePolicy::Throw),
                  std::runtime_error);
  EXPECT(assert_equal(*graph.eliminateMultifrontal(), *bayesTree));

  bayesTree->prune(1, PruneTiePolicy::Ignore);
  EXPECT_DOUBLES_EQUAL(0.0, RootProbability(*bayesTree, 0, 0), 1e-9);
  EXPECT_DOUBLES_EQUAL(0.0, RootProbability(*bayesTree, 0, 1), 1e-9);
  EXPECT_DOUBLES_EQUAL(1.0,
                       RootProbability(*bayesTree, 1, 0) +
                           RootProbability(*bayesTree, 1, 1),
                       1e-9);
  EXPECT(RootProbability(*bayesTree, 1, 0) == 0.0 ||
         RootProbability(*bayesTree, 1, 1) == 0.0);
  EXPECT_LONGS_EQUAL(
      1, (*bayesTree)[X(0)]->conditional()->asHybrid()->nrComponents());
}

// Pruning to 2 removes the m0 = 0 component of x0 | m0, so optimizing under
// m0 = 0 must throw rather than return an incomplete estimate. Under m0 = 1,
// x0 has a unit prior and a unit measurement both at 0, so its estimate is 0.
TEST(HybridBayesTree, OptimizePrunedAssignment) {
  HybridBayesTree::shared_ptr bayesTree =
      GetGraph("1 2 3 4").eliminateMultifrontal();
  bayesTree->prune(2, PruneTiePolicy::Throw);

  CHECK_EXCEPTION(bayesTree->optimize(DiscreteValues{{M(0), 0}, {M(1), 0}}),
                  std::runtime_error);
  const VectorValues expected{{X(0), Vector1(0.0)}};
  EXPECT(assert_equal(
      expected, bayesTree->optimize(DiscreteValues{{M(0), 1}, {M(1), 0}})));
}

}  // namespace prune_fixture
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
