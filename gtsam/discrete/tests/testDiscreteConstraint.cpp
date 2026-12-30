/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testDiscreteConstraint.cpp
// Verify cardinalities and search for discrete constraints.
// Authors: GTSAM contributors.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/discrete/AllDiff.h>
#include <gtsam/discrete/BinaryAllDiff.h>
#include <gtsam/discrete/DiscreteSearch.h>
#include <gtsam/discrete/Domain.h>
#include <gtsam/discrete/SingleValue.h>

#include <limits>

using namespace gtsam;

// Each constraint exposes the same state counts as its decision tree.
TEST(DiscreteConstraint, Cardinalities) {
  const DiscreteKey a(7, 3), b(2, 2);
  const Domain domain(a, 1);
  const SingleValue fixed(a.first, a.second, 1);
  const BinaryAllDiff binary(a, b);
  const AllDiff all(DiscreteKeys{a, b});
  const DiscreteFactor* factors[] = {&domain, &fixed, &binary, &all};
  for (const auto* factor : factors) {
    EXPECT(factor->cardinalities() ==
           factor->toDecisionTreeFactor().cardinalities());
    LONGS_EQUAL(3, factor->cardinality(a.first));
  }
  LONGS_EQUAL(2, binary.cardinality(b.first));
  LONGS_EQUAL(2, all.cardinality(b.first));
}

// Removing allowed values preserves the variable's original state space.
TEST(DiscreteConstraint, RestrictedDomain) {
  const DiscreteKey key(7, 3);
  Domain domain(key);
  domain.erase(0);
  domain.erase(2);
  LONGS_EQUAL(1, domain.nrValues());
  LONGS_EQUAL(3, domain.cardinality(key.first));
  EXPECT(domain.discreteKey() == key);
  const auto factor = domain.toDecisionTreeFactor();
  for (size_t value = 0; value < key.second; ++value) {
    DOUBLES_EQUAL(value == 1 ? 1.0 : 0.0,
                  factor(DiscreteValues{{key.first, value}}), 1e-9);
  }
}

// Both search modes can assign a fixed key alone or with a domain factor.
TEST(DiscreteConstraint, Search) {
  const DiscreteKey key(1, 2);
  for (bool includeDomain : {false, true}) {
    DiscreteFactorGraph graph;
    if (includeDomain) graph.emplace_shared<Domain>(key);
    graph.emplace_shared<SingleValue>(key, 1);
    for (bool junction : {false, true}) {
      const auto search = DiscreteSearch::FromFactorGraph(
          graph, Ordering{key.first}, junction);
      const auto solutions = search.run(2);
      LONGS_EQUAL(2, solutions.size());
      LONGS_EQUAL(1, solutions.at(0).assignment.at(key.first));
      DOUBLES_EQUAL(0.0, solutions.at(0).error, 1e-9);
      LONGS_EQUAL(0, solutions.at(1).assignment.at(key.first));
      EXPECT(solutions.at(1).error == std::numeric_limits<double>::infinity());
    }
  }
}

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
