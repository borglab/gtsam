/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * testDecisionTreeFactor.cpp
 *
 *  @date Feb 5, 2012
 *  @author Frank Dellaert
 *  @author Duy-Nguyen Ta
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/serializationTestHelpers.h>
#include <gtsam/discrete/DecisionTreeFactor.h>
#include <gtsam/discrete/DiscreteDistribution.h>
#include <gtsam/discrete/DiscreteFactor.h>
#include <gtsam/discrete/Signature.h>
#include <gtsam/discrete/TableFactor.h>
#include <gtsam/inference/Key.h>
#include <gtsam/inference/Ordering.h>

#include <algorithm>
#include <functional>
#include <limits>
#include <vector>

using namespace std;
using namespace gtsam;

/** Convert Signature into CPT */
namespace {
static DecisionTreeFactor create(const Signature& signature) {
  DecisionTreeFactor p(signature.discreteKeys(), signature.cpt());
  return p;
}
}  // namespace

/* ************************************************************************* */
TEST(DecisionTreeFactor, ConstructorsMatch) {
  // Declare two keys
  DiscreteKey X(0, 2), Y(1, 3);

  // Create with vector and with string
  const std::vector<double> table{2, 5, 3, 6, 4, 7};
  DecisionTreeFactor f1({X, Y}, table);
  DecisionTreeFactor f2({X, Y}, "2 5 3 6 4 7");
  EXPECT(assert_equal(f1, f2));
}

/* ************************************************************************* */
TEST(DecisionTreeFactor, constructors) {
  // Declare a bunch of keys
  DiscreteKey X(0, 2), Y(1, 3), Z(2, 2);

  // Create factors
  DecisionTreeFactor f1(X, {2, 8});
  DecisionTreeFactor f2(X & Y, "2 5 3 6 4 7");
  DecisionTreeFactor f3(X & Y & Z, "2 5 3 6 4 7 25 55 35 65 45 75");
  EXPECT_LONGS_EQUAL(1, f1.size());
  EXPECT_LONGS_EQUAL(2, f2.size());
  EXPECT_LONGS_EQUAL(3, f3.size());

  DiscreteValues x121{{0, 1}, {1, 2}, {2, 1}};
  EXPECT_DOUBLES_EQUAL(8, f1(x121), 1e-9);
  EXPECT_DOUBLES_EQUAL(7, f2(x121), 1e-9);
  EXPECT_DOUBLES_EQUAL(75, f3(x121), 1e-9);

  // Assert that error = -log(value)
  EXPECT_DOUBLES_EQUAL(-log(f1(x121)), f1.error(x121), 1e-9);

  // Construct from DiscreteConditional
  DiscreteConditional conditional(X | Y = "1/1 2/3 1/4");
  DecisionTreeFactor f4(conditional);
  EXPECT_DOUBLES_EQUAL(0.8, f4(x121), 1e-9);
}

/* ************************************************************************* */
TEST(DecisionTreeFactor, Error) {
  // Declare a bunch of keys
  DiscreteKey X(0, 2), Y(1, 3), Z(2, 2);

  // Create factors
  DecisionTreeFactor f(X & Y & Z, "2 5 3 6 4 7 25 55 35 65 45 75");

  auto errors = f.errorTree();
  // regression
  AlgebraicDecisionTree<Key> expected(
      {X, Y, Z},
      vector<double>{-0.69314718, -1.6094379, -1.0986123, -1.7917595,
                     -1.3862944, -1.9459101, -3.2188758, -4.0073332, -3.5553481,
                     -4.1743873, -3.8066625, -4.3174881});
  EXPECT(assert_equal(expected, errors, 1e-6));
}

/* ************************************************************************* */
TEST(DecisionTreeFactor, multiplication) {
  DiscreteKey v0(0, 2), v1(1, 2), v2(2, 2);

  // Multiply with a DiscreteDistribution, i.e., Bayes Law!
  DiscreteDistribution prior(v1 % "1/3");
  DecisionTreeFactor f1(v0 & v1, "1 2 3 4");
  DecisionTreeFactor expected(v0 & v1, "0.25 1.5 0.75 3");
  CHECK(assert_equal(expected, static_cast<DecisionTreeFactor>(prior) * f1));
  CHECK(assert_equal(expected, f1 * prior));

  // Multiply two factors
  DecisionTreeFactor f2(v1 & v2, "5 6 7 8");
  DecisionTreeFactor actual = f1 * f2;
  DecisionTreeFactor expected2(v0 & v1 & v2, "5 6 14 16 15 18 28 32");
  CHECK(assert_equal(expected2, actual));
}

/* ************************************************************************* */
TEST(DecisionTreeFactor, Divide) {
  DiscreteKey A(0, 2), S(1, 2);
  DecisionTreeFactor pA = create(A % "99/1"), pS = create(S % "50/50");
  DecisionTreeFactor joint = pA * pS;

  DecisionTreeFactor s = joint / pA;

  // Factors are not equal due to difference in keys
  EXPECT(assert_inequal(pS, s));

  // The underlying data should be the same
#ifdef GTSAM_DT_MERGING
  using ADT = AlgebraicDecisionTree<Key>;
  EXPECT(assert_equal(ADT(pS), ADT(s)));
#endif

  KeySet keys(joint.keys());
  keys.insert(pA.keys().begin(), pA.keys().end());
  EXPECT(assert_inequal(KeySet(pS.keys()), keys));
}

/* ************************************************************************* */
// Dividing by a TableFactor divides this factor by it, not the reverse.
TEST(DecisionTreeFactor, DivideByTable) {
  const DiscreteKey A(0, 2);
  const DecisionTreeFactor tree(A, "2 8");
  const auto quotient = tree / std::make_shared<TableFactor>(A, "1 4");
  CHECK(std::dynamic_pointer_cast<TableFactor>(quotient));
  EXPECT(assert_equal(DecisionTreeFactor(A, "2 2"),
                      quotient->toDecisionTreeFactor()));
}

/* ************************************************************************* */
TEST(DecisionTreeFactor, sum_max) {
  DiscreteKey v0(0, 3), v1(1, 2);
  DecisionTreeFactor f1(v0 & v1, "1 2  3 4  5 6");

  DecisionTreeFactor expected(v1, "9 12");
  auto actual = std::dynamic_pointer_cast<DecisionTreeFactor>(f1.sum(1));
  CHECK(actual);
  CHECK(assert_equal(expected, *actual, 1e-5));

  DecisionTreeFactor expected2(v1, "5 6");
  auto actual2 = std::dynamic_pointer_cast<DecisionTreeFactor>(f1.max(1));
  CHECK(actual2);
  CHECK(assert_equal(expected2, *actual2));

  DecisionTreeFactor f2(v1 & v0, "1 2  3 4  5 6");
  auto actual22 = std::dynamic_pointer_cast<DecisionTreeFactor>(f2.sum(1));
  CHECK(actual22);
}

/* ************************************************************************* */
// Check enumerate yields the correct list of assignment/value pairs.
TEST(DecisionTreeFactor, enumerate) {
  DiscreteKey A(12, 3), B(5, 2);
  DecisionTreeFactor f(A & B, "1 2  3 4  5 6");
  auto actual = f.enumerate();
  std::vector<std::pair<DiscreteValues, double>> expected;
  DiscreteValues values;
  for (size_t a : {0, 1, 2}) {
    for (size_t b : {0, 1}) {
      values[12] = a;
      values[5] = b;
      expected.emplace_back(values, f(values));
    }
  }
  EXPECT(actual == expected);
}

/* ************************************************************************* */
// Test if restricting a factor based on DiscreteValues works.
TEST(DecisionTreeFactor, Restrict) {
  // Test for restricting a single value from multiple values.
  DiscreteKey A(12, 2), B(5, 3);
  DecisionTreeFactor f1(A & B, "1 2  3 4  5 6");
  DiscreteValues fixedValues = {{A.first, 1}};

  DecisionTreeFactor restricted_f1 =
      *std::static_pointer_cast<DecisionTreeFactor>(f1.restrict(fixedValues));

  DecisionTreeFactor expected_f1(B, "4 5 6");
  EXPECT(assert_equal(expected_f1, restricted_f1));

  // Test for restricting a multiple value from multiple values.
  DiscreteKey C(91, 2);
  DecisionTreeFactor f2(A & B & C, "1 2  3 4  5 6  7 8  9 10  11 12");
  fixedValues = {{A.first, 0}, {B.first, 2}};

  DecisionTreeFactor restricted_f2 =
      *std::static_pointer_cast<DecisionTreeFactor>(f2.restrict(fixedValues));

  DecisionTreeFactor expected_f2(C, "5 6");
  EXPECT(assert_equal(expected_f2, restricted_f2));

  // Edge case of restricting a single value when it is the only value.
  DecisionTreeFactor f3(A, "50 100");
  fixedValues = {{A.first, 1}};  // select 100

  DecisionTreeFactor restricted_f3 =
      *std::static_pointer_cast<DecisionTreeFactor>(f3.restrict(fixedValues));

  EXPECT_LONGS_EQUAL(0, restricted_f3.discreteKeys().size());
  // There should only be 1 value which is 100
  EXPECT_LONGS_EQUAL(1, restricted_f3.nrValues());
  EXPECT_LONGS_EQUAL(1, restricted_f3.nrLeaves());
  EXPECT_DOUBLES_EQUAL(100, restricted_f3.evaluate(DiscreteValues()), 1e-9);
}

namespace pruning_fixture {

DiscreteKey A(1, 2), B(2, 2), C(3, 2);
DecisionTreeFactor f(A& B& C, "1 5 3 7 2 6 4 8");

DiscreteKey D(4, 2);
DecisionTreeFactor factor(
    D& C & B & A,
    "0.0 0.0 0.0 0.60658897 0.61241912 0.61241969 0.61247685 0.61247742 0.0 "
    "0.0 0.0 0.99995287 1.0 1.0 1.0 1.0");

}  // namespace pruning_fixture

/* ************************************************************************* */
// Check if computing the correct threshold works.
TEST(DecisionTreeFactor, ComputeThreshold) {
  using namespace pruning_fixture;

  // Only keep the leaves with the top 5 values.
  double threshold = f.computeThreshold(5);
  EXPECT_DOUBLES_EQUAL(4.0, threshold, 1e-9);

  // Check for more extreme pruning where we only keep the top 2 leaves
  threshold = f.computeThreshold(2);
  EXPECT_DOUBLES_EQUAL(7.0, threshold, 1e-9);

  threshold = factor.computeThreshold(5);
  EXPECT_DOUBLES_EQUAL(0.99995287, threshold, 1e-9);

  threshold = factor.computeThreshold(3);
  EXPECT_DOUBLES_EQUAL(1.0, threshold, 1e-9);

  threshold = factor.computeThreshold(6);
  EXPECT_DOUBLES_EQUAL(0.61247742, threshold, 1e-9);
}

/* ************************************************************************* */
// Check pruning of the decision tree works as expected.
TEST(DecisionTreeFactor, Prune) {
  using namespace pruning_fixture;

  // Only keep the leaves with the top 5 values.
  size_t maxNrAssignments = 5;
  auto pruned5 =
      std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(maxNrAssignments));

  // Pruned leaves should be 0
  DecisionTreeFactor expected(A & B & C, "0 5 0 7 0 6 4 8");
  EXPECT(assert_equal(expected, *pruned5));

  // Check for more extreme pruning where we only keep the top 2 leaves
  maxNrAssignments = 2;
  auto pruned2 =
      std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(maxNrAssignments));
  DecisionTreeFactor expected2(A & B & C, "0 0 0 7 0 0 0 8");
  EXPECT(assert_equal(expected2, *pruned2));

  DecisionTreeFactor expected3(D & C & B & A,
                               "0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 0.0 "
                               "0.999952870000 1.0 1.0 1.0 1.0");
  maxNrAssignments = 5;
  auto pruned3 = std::dynamic_pointer_cast<DecisionTreeFactor>(
      factor.prune(maxNrAssignments));
  EXPECT(assert_equal(expected3, *pruned3));

  // Edge case where the number of hypotheses are less than maxNrAssignments
  DecisionTreeFactor f(A, "0.50001 0.49999");
  auto pruned4 = std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(10));
  DecisionTreeFactor expected4(A, "0.50001 0.49999");
  EXPECT(assert_equal(expected4, *pruned4));
}

// Check that pruning keeps the largest values regardless of where they appear
// in the tree, and fills only the remaining slots with tied values.
TEST(DecisionTreeFactor, PruneKeepsLargestValues) {
  DiscreteKey X(0, 5);
  DecisionTreeFactor f(X, "0.2 0.2 0.1 0.2 0.3");

  // The threshold is the 3rd largest value, counting duplicates.
  EXPECT_DOUBLES_EQUAL(0.2, f.computeThreshold(3), 1e-9);

  auto pruned =
      std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(3));

  DecisionTreeFactor expected(X, "0.2 0.2 0.0 0.0 0.3");
  EXPECT(assert_equal(expected, *pruned));
}

// Check that a uniform factor, which merges into a single leaf, is pruned to
// exactly N assignments: the first N in table order.
TEST(DecisionTreeFactor, PruneUniformToN) {
  DiscreteKey X(0, 3), Y(1, 3);
  DecisionTreeFactor f(X & Y, "1 1 1 1 1 1 1 1 1");
  EXPECT_LONGS_EQUAL(1, f.nrLeaves());

  auto pruned = std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(4));
  DecisionTreeFactor expected(X & Y, "1 1 1 1 0 0 0 0 0");
  EXPECT(assert_equal(expected, *pruned));
}

// Check that a tied leaf covering more assignments than the slots left is
// split, keeping its first assignments, while larger values are all kept.
TEST(DecisionTreeFactor, PruneSplitsTiedLeaf) {
  DiscreteKey X(0, 2), Y(1, 2), Z(2, 2);
  // The value for Y=0 is 0.5 regardless of Z, so each 0.5 leaf covers both
  // values of Z. prune(4) keeps 0.9, the whole X=0 leaf, and only Z=0 of the
  // X=1 leaf.
  DecisionTreeFactor f(X & Y & Z, "0.5 0.5 0.1 0.1 0.5 0.5 0.1 0.9");

  auto pruned = std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(4));
  DecisionTreeFactor expected(X & Y & Z, "0.5 0.5 0 0 0.5 0 0 0.9");
  EXPECT(assert_equal(expected, *pruned));
}

// Check that splitting a tied leaf covering 2^30 assignments builds a small
// tree instead of expanding the leaf.
TEST(DecisionTreeFactor, PruneSplitsCompressedLeafWithoutExpanding) {
  DecisionTreeFactor f(DiscreteKey(0, 2), "0.4 0.4");
  for (size_t k = 1; k < 30; ++k) {
    f = f * DecisionTreeFactor(DiscreteKey(k, 2), "1 1");
  }
  EXPECT_LONGS_EQUAL(1, f.nrLeaves());

  // Key 0 varies slowest in table order, so the first 5 assignments set only
  // keys 27 to 29, as 000, 001, 010, 011 and 100.
  const auto pruned = std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(5));
  EXPECT(pruned->nrLeaves() < 100);

  // Evaluate with the listed keys set to 1 and all others to 0.
  auto evaluate = [&](const std::vector<Key>& ones) {
    DiscreteValues values;
    for (Key k = 0; k < 30; ++k) values[k] = 0;
    for (Key k : ones) values[k] = 1;
    return (*pruned)(values);
  };
  EXPECT_DOUBLES_EQUAL(0.4, evaluate({}), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.4, evaluate({28, 29}), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.4, evaluate({27}), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.0, evaluate({27, 29}), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.0, evaluate({0}), 1e-12);
}

// Check that pruneBreaksTies is true exactly when more values are tied with the
// N-th largest than fit. The 0.2s are the 2nd to 4th largest values, so N = 2
// and N = 3 must choose among them, while N = 4 keeps all three.
TEST(DecisionTreeFactor, PruneBreaksTies) {
  DiscreteKey X(0, 5);
  DecisionTreeFactor f(X, "0.2 0.2 0.1 0.2 0.3");

  EXPECT(!f.pruneBreaksTies(0));
  EXPECT(!f.pruneBreaksTies(1));
  EXPECT(f.pruneBreaksTies(2));
  EXPECT(f.pruneBreaksTies(3));
  EXPECT(!f.pruneBreaksTies(4));
  EXPECT(!f.pruneBreaksTies(5));
}

// Check that a single leaf covering more tied assignments than N breaks ties,
// including one covering 2^30 assignments.
TEST(DecisionTreeFactor, PruneBreaksTiesInCompressedLeaf) {
  DiscreteKey X(0, 3), Y(1, 3);
  DecisionTreeFactor uniform(X & Y, "1 1 1 1 1 1 1 1 1");
  EXPECT(uniform.pruneBreaksTies(4));
  EXPECT(!uniform.pruneBreaksTies(9));

  DecisionTreeFactor large(DiscreteKey(0, 2), "0.4 0.4");
  for (size_t k = 1; k < 30; ++k) {
    large = large * DecisionTreeFactor(DiscreteKey(k, 2), "1 1");
  }
  EXPECT_LONGS_EQUAL(1, large.nrLeaves());
  EXPECT(large.pruneBreaksTies(5));
}

// Check that each leaf counts all the assignments it covers, including those
// of keys the tree no longer branches on after compression.
TEST(DecisionTreeFactor, PruneCompressedKey) {
  DiscreteKey X(0, 2), Y(1, 2);
  DecisionTreeFactor f(X & Y, "0.1 0.4 0.1 0.4");

  // The values don't depend on X, so compression removes it from the tree.
  EXPECT_LONGS_EQUAL(1, f.labels().size());

  // Each 0.4 leaf stands for two assignments, so it alone fills the top 2.
  EXPECT_DOUBLES_EQUAL(0.4, f.computeThreshold(2), 1e-9);

  auto pruned = std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(2));
  DecisionTreeFactor expected(X & Y, "0 0.4 0 0.4");
  EXPECT(assert_equal(expected, *pruned));
}

// Check that keeping zero assignments prunes everything, as TableFactor does.
TEST(DecisionTreeFactor, PruneToZero) {
  DiscreteKey X(0, 3);
  DecisionTreeFactor f(X, "0.2 0.5 0.3");

  auto pruned = std::dynamic_pointer_cast<DecisionTreeFactor>(f.prune(0));
  DecisionTreeFactor expected(X, "0 0 0");
  EXPECT(assert_equal(expected, *pruned));
}

// Check that a leaf's assignment count saturates instead of overflowing when
// compression removes as many binary keys as size_t has bits, and that only
// one of the 0.9 leaf's 2^64 assignments survives pruning to 1.
TEST(DecisionTreeFactor, PruneCompressedMultiplicityOverflow) {
  const size_t bits = std::numeric_limits<size_t>::digits;
  const DiscreteKey Y(bits, 2);
  DecisionTreeFactor f(Y, "0.1 0.9");
  for (size_t k = 0; k < bits; ++k)
    f = f * DecisionTreeFactor(DiscreteKey(k, 2), "1 1");

  EXPECT_LONGS_EQUAL(2, f.nrLeaves());
  EXPECT_DOUBLES_EQUAL(0.9, f.computeThreshold(1), 1e-12);
  const auto pruned = f.prune(1);

  // The first assignment in table order sets every other key to 0.
  DiscreteValues values;
  for (size_t k = 0; k < bits; ++k) values[k] = 0;
  values[Y.first] = 1;
  EXPECT_DOUBLES_EQUAL(0.9, (*pruned)(values), 1e-12);
  values[bits - 1] = 1;
  EXPECT_DOUBLES_EQUAL(0.0, (*pruned)(values), 1e-12);
  values[bits - 1] = 0;
  values[Y.first] = 0;
  EXPECT_DOUBLES_EQUAL(0.0, (*pruned)(values), 1e-12);
}

// Check that the threshold is the N-th largest value over many leaves, both
// for small N, where the heap stays bounded, and for N up to the total count.
TEST(DecisionTreeFactor, ComputeThresholdManyLeaves) {
  // 1024 assignments over 10 binary keys, where every value appears twice in
  // branches that don't merge, so ties must be counted across leaves.
  DiscreteKeys keys;
  for (size_t k = 0; k < 10; ++k) keys.emplace_back(k, 2);
  std::vector<double> table;
  for (size_t i = 0; i < 1024; ++i) {
    const size_t tiedValue = ((i * 37) % 1024) / 2;
    table.push_back(static_cast<double>(tiedValue));
  }
  const DecisionTreeFactor f(keys, table);
  EXPECT_LONGS_EQUAL(1024, f.nrLeaves());

  std::vector<double> sorted = table;
  std::sort(sorted.begin(), sorted.end(), std::greater<double>());
  for (size_t N : {1, 2, 3, 5, 100, 1023, 1024}) {
    EXPECT_DOUBLES_EQUAL(sorted[N - 1], f.computeThreshold(N), 1e-12);
  }
  EXPECT_DOUBLES_EQUAL(0.0, f.computeThreshold(1025), 1e-12);
}

// Check that pruning a leaf covering 2^30 assignments uses one weighted entry
// rather than materializing a copy of its value per assignment.
TEST(DecisionTreeFactor, PruneCompressedLeafWithoutExpanding) {
  DecisionTreeFactor f(DiscreteKey(0, 2), "0.4 0.4");
  for (size_t k = 1; k < 30; ++k)
    f = f * DecisionTreeFactor(DiscreteKey(k, 2), "1 1");
  EXPECT_LONGS_EQUAL(1, f.nrLeaves());

  const size_t nrAssignments = size_t(1) << 30;
  EXPECT_DOUBLES_EQUAL(0.4, f.computeThreshold(nrAssignments), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.0, f.computeThreshold(nrAssignments + 1), 1e-12);
  const auto pruned = f.prune(nrAssignments);
  EXPECT_DOUBLES_EQUAL(0.4, (*pruned)(DiscreteValues{}), 1e-12);
}

/* ************************************************************************** */
// Asia Bayes Network
/* ************************************************************************** */

#define DISABLE_DOT

void maybeSaveDotFile(const DecisionTreeFactor& f, const string& filename) {
#ifndef DISABLE_DOT
  std::vector<std::string> names = {"A", "S", "T", "L", "B", "E", "X", "D"};
  auto formatter = [&](Key key) { return names[key]; };
  f.dot(filename, formatter, true);
#endif
}

/* ************************************************************************* */
// test Asia Joint
TEST(DecisionTreeFactor, joint) {
  DiscreteKey A(0, 2), S(1, 2), T(2, 2), L(3, 2), B(4, 2), E(5, 2), X(6, 2),
      D(7, 2);

  gttic_(asiaCPTs);
  DecisionTreeFactor pA = create(A % "99/1");
  DecisionTreeFactor pS = create(S % "50/50");
  DecisionTreeFactor pT = create(T | A = "99/1 95/5");
  DecisionTreeFactor pL = create(L | S = "99/1 90/10");
  DecisionTreeFactor pB = create(B | S = "70/30 40/60");
  DecisionTreeFactor pE = create((E | T, L) = "F T T T");
  DecisionTreeFactor pX = create(X | E = "95/5 2/98");
  DecisionTreeFactor pD = create((D | E, B) = "9/1 2/8 3/7 1/9");

  // Create joint
  gttic_(asiaJoint);
  DecisionTreeFactor joint = pA;
  maybeSaveDotFile(joint, "Asia-A");
  joint = joint * pS;
  maybeSaveDotFile(joint, "Asia-AS");
  joint = joint * pT;
  maybeSaveDotFile(joint, "Asia-AST");
  joint = joint * pL;
  maybeSaveDotFile(joint, "Asia-ASTL");
  joint = joint * pB;
  maybeSaveDotFile(joint, "Asia-ASTLB");
  joint = joint * pE;
  maybeSaveDotFile(joint, "Asia-ASTLBE");
  joint = joint * pX;
  maybeSaveDotFile(joint, "Asia-ASTLBEX");
  joint = joint * pD;
  maybeSaveDotFile(joint, "Asia-ASTLBEXD");

  // Check that discrete keys are as expected
  EXPECT(assert_equal(joint.discreteKeys(), {A, S, T, L, B, E, X, D}));

  // Check that summing out variables maintains the keys even if merged, as is
  // the case with S.
  auto noAB = joint.sum(Ordering{A.first, B.first});
  EXPECT(assert_equal(noAB->discreteKeys(), {S, T, L, E, X, D}));
}

/* ************************************************************************* */
TEST(DecisionTreeFactor, DotWithNames) {
  DiscreteKey A(12, 3), B(5, 2);
  DecisionTreeFactor f(A & B, "1 2  3 4  5 6");
  auto formatter = [](Key key) { return key == 12 ? "A" : "B"; };

  for (bool showZero : {true, false}) {
    string actual = f.dot(formatter, showZero);
    // pretty weak test, as ids are pointers and not stable across platforms.
    string expected = "digraph G {";
    EXPECT(actual.substr(0, 11) == expected);
  }
}

/* ************************************************************************* */
// Check markdown representation looks as expected.
TEST(DecisionTreeFactor, markdown) {
  DiscreteKey A(12, 3), B(5, 2);
  DecisionTreeFactor f(A & B, "1 2  3 4  5 6");
  string expected =
      "|A|B|value|\n"
      "|:-:|:-:|:-:|\n"
      "|0|0|1|\n"
      "|0|1|2|\n"
      "|1|0|3|\n"
      "|1|1|4|\n"
      "|2|0|5|\n"
      "|2|1|6|\n";
  auto formatter = [](Key key) { return key == 12 ? "A" : "B"; };
  string actual = f.markdown(formatter);
  EXPECT(actual == expected);
}

/* ************************************************************************* */
// Check markdown representation with a value formatter.
TEST(DecisionTreeFactor, markdownWithValueFormatter) {
  DiscreteKey A(12, 3), B(5, 2);
  DecisionTreeFactor f(A & B, "1 2  3 4  5 6");
  string expected =
      "|A|B|value|\n"
      "|:-:|:-:|:-:|\n"
      "|Zero|-|1|\n"
      "|Zero|+|2|\n"
      "|One|-|3|\n"
      "|One|+|4|\n"
      "|Two|-|5|\n"
      "|Two|+|6|\n";
  auto keyFormatter = [](Key key) { return key == 12 ? "A" : "B"; };
  DecisionTreeFactor::Names names{{12, {"Zero", "One", "Two"}},
                                  {5, {"-", "+"}}};
  string actual = f.markdown(keyFormatter, names);
  EXPECT(actual == expected);
}

/* ************************************************************************* */
// Check html representation with a value formatter.
TEST(DecisionTreeFactor, htmlWithValueFormatter) {
  DiscreteKey A(12, 3), B(5, 2);
  DecisionTreeFactor f(A & B, "1 2  3 4  5 6");
  string expected =
      "<div>\n"
      "<table class='DecisionTreeFactor'>\n"
      "  <thead>\n"
      "    <tr><th>A</th><th>B</th><th>value</th></tr>\n"
      "  </thead>\n"
      "  <tbody>\n"
      "    <tr><th>Zero</th><th>-</th><td>1</td></tr>\n"
      "    <tr><th>Zero</th><th>+</th><td>2</td></tr>\n"
      "    <tr><th>One</th><th>-</th><td>3</td></tr>\n"
      "    <tr><th>One</th><th>+</th><td>4</td></tr>\n"
      "    <tr><th>Two</th><th>-</th><td>5</td></tr>\n"
      "    <tr><th>Two</th><th>+</th><td>6</td></tr>\n"
      "  </tbody>\n"
      "</table>\n"
      "</div>";
  auto keyFormatter = [](Key key) { return key == 12 ? "A" : "B"; };
  DecisionTreeFactor::Names names{{12, {"Zero", "One", "Two"}},
                                  {5, {"-", "+"}}};
  string actual = f.html(keyFormatter, names);
  EXPECT(actual == expected);
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
