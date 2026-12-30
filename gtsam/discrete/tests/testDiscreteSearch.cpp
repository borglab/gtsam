/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * testDiscreteSearch.cpp
 *
 *  @date January, 2025
 *  @author Frank Dellaert
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/discrete/DiscreteSearch.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <vector>

#include "AsiaExample.h"

using namespace gtsam;

// Create Asia Bayes net, FG, and Bayes tree once
namespace asia {
using namespace asia_example;
static const DiscreteBayesNet bayesNet = createAsiaExample();

// Create factor graph and optimize with max-product for MPE
static const DiscreteFactorGraph factorGraph(bayesNet);
static const DiscreteValues mpe = factorGraph.optimize();

// Create ordering
static const Ordering ordering{D, X, B, E, L, T, S, A};

// Create Bayes tree
static const DiscreteBayesTree bayesTree =
    *factorGraph.eliminateMultifrontal(ordering);
}  // namespace asia

/* ************************************************************************* */
TEST(DiscreteBayesNet, EmptyKBest) {
  DiscreteBayesNet net;  // no factors
  DiscreteSearch search(net);
  auto solutions = search.run(3);
  // Expect one solution with empty assignment, error=0
  EXPECT_LONGS_EQUAL(1, solutions.size());
  EXPECT_DOUBLES_EQUAL(0, std::fabs(solutions[0].error), 1e-9);
}

/* ************************************************************************* */
TEST(DiscreteBayesTree, EmptyTree) {
  DiscreteBayesTree bt;

  DiscreteSearch search(bt);
  auto solutions = search.run(3);

  // We expect exactly 1 solution with error = 0.0 (the empty assignment).
  EXPECT_LONGS_EQUAL(1, solutions.size());
  EXPECT_DOUBLES_EQUAL(0, std::fabs(solutions[0].error), 1e-9);
}

/* ************************************************************************* */
TEST(DiscreteBayesNet, AsiaKBest) {
  auto fromETree =
      DiscreteSearch::FromFactorGraph(asia::factorGraph, asia::ordering);
  auto fromJunctionTree =
      DiscreteSearch::FromFactorGraph(asia::factorGraph, asia::ordering, true);
  const DiscreteSearch fromBayesNet(asia::bayesNet);
  const DiscreteSearch fromBayesTree(asia::bayesTree);

  for (auto& search :
       {fromETree, fromJunctionTree, fromBayesNet, fromBayesTree}) {
    // Ask for the MPE
    auto mpe = search.run();

    // Regression on error lower bound
    EXPECT_DOUBLES_EQUAL(1.205536, search.lowerBound(), 1e-5);

    // Check that the cost-to-go heuristic decreases from there
    auto slots = search.slots();
    double previousHeuristic = search.lowerBound();
    for (auto&& slot : slots) {
      EXPECT(slot.heuristic <= previousHeuristic);
      previousHeuristic = slot.heuristic;
    }

    EXPECT_LONGS_EQUAL(1, mpe.size());
    // Regression test: check the MPE solution
    EXPECT_DOUBLES_EQUAL(1.236627, std::fabs(mpe[0].error), 1e-5);

    // Check it is equal to MPE via inference
    EXPECT(assert_equal(asia::mpe, mpe[0].assignment));

    // Ask for top 4 solutions
    auto solutions = search.run(4);

    EXPECT_LONGS_EQUAL(4, solutions.size());
    // Regression test: check the first and last solution
    EXPECT_DOUBLES_EQUAL(1.236627, std::fabs(solutions[0].error), 1e-5);
    EXPECT_DOUBLES_EQUAL(2.201708, std::fabs(solutions[3].error), 1e-5);
  }
}

/* ************************************************************************* */
// Compare the K best solutions, for every K, with a full enumeration.
static bool matchesEnumeration(const DiscreteFactorGraph& graph,
                               const DiscreteKeys& keys,
                               const Ordering& ordering,
                               bool buildJunctionTree) {
  std::vector<double> expected;
  for (const auto& values : DiscreteValues::CartesianProduct(keys)) {
    expected.push_back(-std::log(graph(values)));
  }
  std::sort(expected.begin(), expected.end());

  const auto search =
      DiscreteSearch::FromFactorGraph(graph, ordering, buildJunctionTree);
  for (size_t K = 1; K <= expected.size(); ++K) {
    const auto solutions = search.run(K);
    if (solutions.size() != K) return false;
    std::set<DiscreteValues> distinct;
    for (size_t i = 0; i < K; ++i) {
      const auto& [error, assignment] = solutions[i];
      distinct.insert(assignment);
      const double actual = -std::log(graph(assignment));
      if (!(std::fabs(error - expected[i]) <= 1e-9)) return false;
      if (!(std::fabs(actual - expected[i]) <= 1e-9)) return false;
    }
    if (distinct.size() != K) return false;
  }
  return true;
}

/* ************************************************************************* */
// In a chain with only pairwise factors the last variable has no factor left
// when its node in the elimination tree is reached.
TEST(DiscreteSearch, PairwiseChain) {
  const DiscreteKey A(0, 2), B(1, 3), C(2, 2);
  DiscreteFactorGraph graph;
  graph.add(A & B, "1 2 3 4 5 6");
  graph.add(B & C, "7 1 2 5 3 4");

  const DiscreteKeys keys = A & B & C;
  const Ordering ordering{0, 1, 2};
  EXPECT(matchesEnumeration(graph, keys, ordering, false));
  EXPECT(matchesEnumeration(graph, keys, ordering, true));
}

/* ************************************************************************* */
// All factors on the root clique A, B, C belong to its three children, so the
// root of the junction tree has no factor, or one that only mentions A.
TEST(DiscreteSearch, RootCliqueWithoutFactors) {
  const DiscreteKey X(0, 2), Y(1, 2), Z(2, 2), A(3, 2), B(4, 3), C(5, 2);
  DiscreteFactorGraph graph;
  graph.add(X & A & B, "1 2 3 4 5 6 7 8 9 1 2 3");
  graph.add(Y & B & C, "3 1 4 1 5 9 2 6 5 3 5 8");
  graph.add(Z & A & C, "2 7 1 8 2 8 1 9");

  const DiscreteKeys keys = X & Y & Z & A & B & C;
  const Ordering ordering{0, 1, 2, 3, 4, 5};
  EXPECT(matchesEnumeration(graph, keys, ordering, false));
  EXPECT(matchesEnumeration(graph, keys, ordering, true));

  graph.add(A, "1 3");
  EXPECT(matchesEnumeration(graph, keys, ordering, false));
  EXPECT(matchesEnumeration(graph, keys, ordering, true));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
