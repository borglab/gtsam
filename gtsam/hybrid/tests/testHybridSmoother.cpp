/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testHybridSmoother.cpp
 * @brief   Unit tests for HybridSmoother
 * @author  Varun Agrawal
 */

#include <gtsam/discrete/DiscreteBayesNet.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/hybrid/HybridNonlinearFactorGraph.h>
#include <gtsam/hybrid/HybridNonlinearISAM.h>
#include <gtsam/hybrid/HybridSmoother.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/inference/inferenceExceptions.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianBayesTree.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>

// Include for test suite
#include <CppUnitLite/TestHarness.h>

#include <string>

#include "DiscreteFixture.h"
#include "Switching.h"

using namespace std;
using namespace gtsam;

using symbol_shorthand::X;
using symbol_shorthand::Z;

/****************************************************************************/
// Both marginals equal the strict threshold with all four assignments.
// Keeping just one assignment fixes both modes regardless of the tie winner.
TEST(HybridSmoother, JointPruneTie) {
  using symbol_shorthand::M;
  HybridNonlinearFactorGraph graph;
  for (size_t i = 0; i < 2; ++i) {
    const auto prior =
        make_shared<JacobianFactor>(X(0), Matrix::Identity(1, 1), Vector1(0.0));
    graph.emplace_shared<HybridGaussianFactor>(
        DiscreteKey{M(i), 2}, vector<GaussianFactor::shared_ptr>{prior, prior});
  }
  HybridSmoother strict(0.5, PruneTiePolicy::Throw);
  CHECK_EXCEPTION(strict.update(graph, Values{}, 2), std::runtime_error);
  HybridSmoother smoother(0.5, PruneTiePolicy::Ignore);
  smoother.update(graph, Values{}, 4);
  EXPECT(smoother.fixedValues().empty());
  HybridSmoother pruned(0.5, PruneTiePolicy::Ignore);
  pruned.update(graph, Values{}, 1);
  EXPECT_LONGS_EQUAL(2, pruned.fixedValues().size());
  EXPECT(pruned.hybridBayesNet().discreteMarginal().empty());
}

/****************************************************************************/
// Test error computation.
TEST(HybridSmoother, Error) {
  using namespace estimation_fixture;

  size_t K = 5;

  // Switching example of robot moving in 1D
  // with given measurements and equal mode priors.
  HybridNonlinearFactorGraph graph;
  Values initial;
  Switching switching = InitializeEstimationProblem(
      K, 1.0, 0.1, measurements, "1/1 1/1", &graph, &initial);

  HybridSmoother smoother;
  constexpr size_t maxNrLeaves = 5;

  // Loop over timesteps from 1...K-1
  for (size_t k = 1; k < K; k++) {
    if (k > 1) graph.push_back(switching.modeChain.at(k - 1));  // Mode chain
    graph.push_back(switching.binaryFactors.at(k - 1));         // Motion Model
    graph.push_back(switching.unaryFactors.at(k));              // Measurement

    initial.insert(X(k), switching.linearizationPoint.at<double>(X(k)));

    smoother.update(graph, initial, maxNrLeaves);

    // Clear all the factors from the graph
    graph.resize(0);
  }

  HybridValues delta = smoother.optimize();

  double expected_error = 1.238331316;

  double hybrid_error = smoother.error(delta);
  // regression
  EXPECT_DOUBLES_EQUAL(expected_error, hybrid_error, 1e-8);

  double linear_error = smoother.error(delta.continuous());
  // regression
  EXPECT_DOUBLES_EQUAL(expected_error, linear_error, 1e-8);
}

/****************************************************************************/
// Test approximate inference with an additional pruning step.
TEST(HybridSmoother, IncrementalSmoother) {
  using namespace estimation_fixture;

  size_t K = 5;

  // Switching example of robot moving in 1D
  // with given measurements and equal mode priors.
  HybridNonlinearFactorGraph graph;
  Values initial;
  Switching switching = InitializeEstimationProblem(
      K, 1.0, 0.1, measurements, "1/1 1/1", &graph, &initial);

  HybridSmoother smoother;
  constexpr size_t maxNrLeaves = 5;

  // Loop over timesteps from 1...K-1
  for (size_t k = 1; k < K; k++) {
    if (k > 1) graph.push_back(switching.modeChain.at(k - 1));  // Mode chain
    graph.push_back(switching.binaryFactors.at(k - 1));         // Motion Model
    graph.push_back(switching.unaryFactors.at(k));              // Measurement

    initial.insert(X(k), switching.linearizationPoint.at<double>(X(k)));

    smoother.update(graph, initial, maxNrLeaves);

    // Clear all the factors from the graph
    graph.resize(0);
  }

  auto& hybridBayesNet = smoother.hybridBayesNet();
  // The discrete conditional stays a table holding the kept assignments.
  const auto discrete = hybridBayesNet.at(5)->asDiscrete();
  EXPECT(std::dynamic_pointer_cast<TableFactor>(discrete->factor()));
  EXPECT_LONGS_EQUAL(maxNrLeaves, discrete->nrValues());
#ifdef GTSAM_DT_MERGING
  EXPECT_LONGS_EQUAL(11, discrete->toDecisionTreeFactor().nrLeaves());
#else
  EXPECT_LONGS_EQUAL(16, discrete->toDecisionTreeFactor().nrLeaves());
#endif

  // Get the continuous delta update as well as
  // the optimal discrete assignment.
  HybridValues delta = hybridBayesNet.optimize();

  // Check discrete assignment
  DiscreteValues expected_discrete;
  for (size_t k = 0; k < K - 1; k++) {
    expected_discrete[M(k)] = discrete_seq[k];
  }
  EXPECT(assert_equal(expected_discrete, delta.discrete()));

  // Update nonlinear solution and verify
  Values result = initial.retract(delta.continuous());
  Values expected_continuous;
  for (size_t k = 0; k < K; k++) {
    expected_continuous.insert(X(k), measurements[k]);
  }
  EXPECT(assert_equal(expected_continuous, result));
}

/****************************************************************************/
// Relinearizing a linear problem moves the linearization point to the current
// estimate, which is already exact. So the estimate must not change, and the
// new Bayes net's solution must be zero. Applying the step twice would move the
// estimate by the step again.
TEST(HybridSmoother, RelinearizeKeepsEstimate) {
  using namespace estimation_fixture;

  size_t K = 5;
  HybridNonlinearFactorGraph graph;
  Values initial;
  Switching switching = InitializeEstimationProblem(
      K, 1.0, 0.1, measurements, "1/1 1/1", &graph, &initial);

  HybridSmoother smoother;
  for (size_t k = 1; k < K; k++) {
    if (k > 1) graph.push_back(switching.modeChain.at(k - 1));
    graph.push_back(switching.binaryFactors.at(k - 1));
    graph.push_back(switching.unaryFactors.at(k));
    initial.insert(X(k), switching.linearizationPoint.at<double>(X(k)));
    smoother.update(graph, initial, 5);
    graph.resize(0);
  }

  auto estimate = [&smoother]() {
    return smoother.linearizationPoint().retract(
        smoother.optimize().continuous());
  };
  const Values before = estimate();
  const DiscreteValues mpe = smoother.optimize().discrete();
  // The initial values are not the solution, so there is a step to apply.
  EXPECT(smoother.optimize().continuous().norm() > 1e-3);

  smoother.relinearize();
  EXPECT(assert_equal(before, smoother.linearizationPoint(), 1e-9));
  EXPECT(assert_equal(before, estimate(), 1e-9));
  EXPECT_DOUBLES_EQUAL(0.0, smoother.optimize().continuous().norm(), 1e-9);
  EXPECT(assert_equal(mpe, smoother.optimize().discrete()));

  // Relinearizing again changes nothing.
  smoother.relinearize();
  EXPECT(assert_equal(before, estimate(), 1e-9));
}

/****************************************************************************/
// After relinearize, an update linearizes its factors at the smoother's point
// for keys it already has, whatever guess the caller passes for them. A scalar
// starts at 0 with a unit prior at 2; after relinearizing, an equally weighted
// prior at 4 must give the mean 3, both when the caller resubmits the original
// guess 0 and when it passes the refreshed point 2.
TEST(HybridSmoother, UpdateAfterRelinearizeKeepsPoint) {
  const auto unit = noiseModel::Isotropic::Sigma(1, 1.0);
  Values original;
  original.insert(X(0), 0.0);

  for (const bool refreshed : {false, true}) {
    HybridSmoother smoother;
    HybridNonlinearFactorGraph first;
    first.emplace_shared<PriorFactor<double>>(X(0), 2.0, unit);
    smoother.update(first, original);
    smoother.relinearize();

    HybridNonlinearFactorGraph second;
    second.emplace_shared<PriorFactor<double>>(X(0), 4.0, unit);
    smoother.update(second,
                    refreshed ? smoother.linearizationPoint() : original);

    const Values estimate =
        smoother.linearizationPoint().retract(smoother.optimize().continuous());
    EXPECT_DOUBLES_EQUAL(3.0, estimate.at<double>(X(0)), 1e-9);
  }
}

/****************************************************************************/
// A relinearization whose elimination fails must leave the smoother as it was,
// with the old point still paired with the old Bayes net. Two independent
// scalars start at 0 with unit priors at 2 and 1; an ordering without the
// second makes elimination throw, and a full ordering then still gives 2.
TEST(HybridSmoother, FailedRelinearizeKeepsState) {
  const auto unit = noiseModel::Isotropic::Sigma(1, 1.0);
  HybridNonlinearFactorGraph graph;
  graph.emplace_shared<PriorFactor<double>>(X(0), 2.0, unit);
  graph.emplace_shared<PriorFactor<double>>(X(1), 1.0, unit);
  Values initial;
  initial.insert(X(0), 0.0);
  initial.insert(X(1), 0.0);

  HybridSmoother smoother;
  smoother.update(graph, initial);
  auto estimate = [&smoother]() {
    return smoother.linearizationPoint().retract(
        smoother.optimize().continuous());
  };
  const Values point = smoother.linearizationPoint();
  const Values before = estimate();

  CHECK_EXCEPTION(smoother.relinearize(Ordering(KeyVector{X(0)})),
                  InconsistentEliminationRequested);
  EXPECT(assert_equal(point, smoother.linearizationPoint()));
  EXPECT(assert_equal(before, estimate()));

  smoother.relinearize(Ordering(KeyVector{X(0), X(1)}));
  EXPECT_DOUBLES_EQUAL(2.0, estimate().at<double>(X(0)), 1e-9);
}

/****************************************************************************/
// On a nonlinear problem each relinearization is a Gauss-Newton step from the
// current estimate. So after the first update and i relinearizations, the
// estimate is i + 1 Gauss-Newton iterations from the initial values, and it
// converges to the exact solution of a pose chain whose measurements agree.
// Applying a step twice would overshoot after the first relinearization.
TEST(HybridSmoother, RelinearizeIsGaussNewton) {
  const DiscreteKey m0(M(0), 2);
  const Pose2 odometry(1.0, 0.0, M_PI_2);
  auto tight = noiseModel::Isotropic::Sigma(3, 0.1);
  auto loose = noiseModel::Isotropic::Sigma(3, 10.0);
  auto prior = std::make_shared<PriorFactor<Pose2>>(X(0), Pose2(), tight);
  auto between01 =
      std::make_shared<BetweenFactor<Pose2>>(X(0), X(1), odometry, tight);
  auto between12 =
      std::make_shared<BetweenFactor<Pose2>>(X(1), X(2), odometry, tight);

  // The second odometry measurement is tight or loose, and tight is likelier.
  HybridNonlinearFactorGraph graph;
  graph.push_back(prior);
  graph.push_back(between01);
  std::vector<NoiseModelFactor::shared_ptr> components{
      std::make_shared<BetweenFactor<Pose2>>(X(1), X(2), odometry, loose),
      between12};
  graph.emplace_shared<HybridNonlinearFactor>(m0, components);
  graph.push_back(DecisionTreeFactor(m0, "1 9"));

  Values initial;
  initial.insert(X(0), Pose2(0.2, -0.3, 0.4));
  initial.insert(X(1), Pose2(1.5, 0.6, 1.0));
  initial.insert(X(2), Pose2(0.3, 1.7, 2.5));

  // Gauss-Newton on the tight measurements alone.
  NonlinearFactorGraph tightGraph;
  tightGraph.push_back(prior);
  tightGraph.push_back(between01);
  tightGraph.push_back(between12);
  Values gaussNewton = initial;
  auto gaussNewtonStep = [&]() {
    gaussNewton =
        gaussNewton.retract(tightGraph.linearize(gaussNewton)->optimize());
  };

  HybridSmoother smoother;
  smoother.update(graph, initial);
  gaussNewtonStep();
  for (size_t i = 0; i < 5; i++) {
    const HybridValues delta = smoother.optimize();
    EXPECT_LONGS_EQUAL(1, delta.discrete().at(M(0)));
    EXPECT(assert_equal(
        gaussNewton, smoother.linearizationPoint().retract(delta.continuous()),
        1e-9));
    smoother.relinearize();
    gaussNewtonStep();
  }

  Values expected;
  expected.insert(X(0), Pose2());
  expected.insert(X(1), odometry);
  expected.insert(X(2), odometry * odometry);
  EXPECT(assert_equal(expected, gaussNewton, 1e-6));
}

/****************************************************************************/
// Test if pruned Bayes net is set to correct error and no errors are thrown.
TEST(HybridSmoother, ValidPruningError) {
  using namespace estimation_fixture;

  size_t K = 8;

  // Switching example of robot moving in 1D
  // with given measurements and equal mode priors.
  HybridNonlinearFactorGraph graph;
  Values initial;
  Switching switching = InitializeEstimationProblem(
      K, 0.1, 0.1, measurements, "1/1 1/1", &graph, &initial);
  HybridSmoother smoother;

  constexpr size_t maxNrLeaves = 3;
  for (size_t k = 1; k < K; k++) {
    if (k > 1) graph.push_back(switching.modeChain.at(k - 1));  // Mode chain
    graph.push_back(switching.binaryFactors.at(k - 1));         // Motion Model
    graph.push_back(switching.unaryFactors.at(k));              // Measurement

    initial.insert(X(k), switching.linearizationPoint.at<double>(X(k)));

    smoother.update(graph, initial, maxNrLeaves);

    // Clear all the factors from the graph
    graph.resize(0);
  }

  auto& hybridBayesNet = smoother.hybridBayesNet();
  // The discrete conditional stays a table holding the kept assignments.
  const auto discrete = hybridBayesNet.at(8)->asDiscrete();
  EXPECT(std::dynamic_pointer_cast<TableFactor>(discrete->factor()));
  EXPECT_LONGS_EQUAL(maxNrLeaves, discrete->nrValues());
#ifdef GTSAM_DT_MERGING
  EXPECT_LONGS_EQUAL(14, discrete->toDecisionTreeFactor().nrLeaves());
#else
  EXPECT_LONGS_EQUAL(128, discrete->toDecisionTreeFactor().nrLeaves());
#endif

  // Get the continuous delta update as well as
  // the optimal discrete assignment.
  HybridValues delta = smoother.hybridBayesNet().optimize();

  auto errorTree = smoother.hybridBayesNet().errorTree(delta.continuous());
  EXPECT_DOUBLES_EQUAL(1e-8, errorTree(delta.discrete()), 1e-8);
}

/****************************************************************************/
// Test if dead mode removal works.
TEST(HybridSmoother, DeadModeRemoval) {
  using namespace estimation_fixture;

  size_t K = 8;

  // Switching example of robot moving in 1D
  // with given measurements and equal mode priors.
  HybridNonlinearFactorGraph graph;
  Values initial;
  Switching switching = InitializeEstimationProblem(
      K, 0.1, 0.1, measurements, "1/1 1/1", &graph, &initial);

  // Smoother with dead mode removal enabled: a mode is fixed once one of its
  // values has a marginal probability above 0.99.
  HybridSmoother smoother(0.99);

  constexpr size_t maxNrLeaves = 3;
  for (size_t k = 1; k < K; k++) {
    if (k > 1) graph.push_back(switching.modeChain.at(k - 1));  // Mode chain
    graph.push_back(switching.binaryFactors.at(k - 1));         // Motion Model
    graph.push_back(switching.unaryFactors.at(k));              // Measurement

    initial.insert(X(k), switching.linearizationPoint.at<double>(X(k)));

    smoother.update(graph, initial, maxNrLeaves);

    // Clear all the factors from the graph
    graph.resize(0);
  }

  // Every mode is decisive in this example, so all of them get fixed.
  EXPECT_LONGS_EQUAL(K - 1, smoother.fixedValues().size());

  // Get the continuous delta update as well as the optimal discrete
  // assignment, which includes the fixed modes.
  HybridValues delta = smoother.optimize();

  // Check discrete assignment
  DiscreteValues expected_discrete;
  for (size_t k = 0; k < K - 1; k++) {
    expected_discrete[M(k)] = discrete_seq[k];
  }
  EXPECT(assert_equal(expected_discrete, delta.discrete()));

  // Update nonlinear solution and verify
  Values result = initial.retract(delta.continuous());
  Values expected_continuous;
  for (size_t k = 0; k < K; k++) {
    expected_continuous.insert(X(k), measurements[k]);
  }
  EXPECT(assert_equal(expected_continuous, result));
}

/****************************************************************************/
// Fixing a mode should also remove it from older conditionals that the update
// did not re-eliminate. Here the second update fixes m0, but P(x0 | x1, m0)
// from the first update is not part of it.
TEST(HybridSmoother, FixedModeRemovedFromOlderConditionals) {
  using namespace estimation_fixture;

  const size_t K = 3;
  HybridNonlinearFactorGraph graph;
  Values initial;
  Switching switching = InitializeEstimationProblem(
      K, 0.3, 0.3, {0.0, 0.0, 0.0}, "1/1 1/1", &graph, &initial);

  HybridSmoother smoother(0.99);
  constexpr size_t maxNrLeaves = 2;
  for (size_t k = 1; k < K; k++) {
    if (k > 1) graph.push_back(switching.modeChain.at(k - 1));  // Mode chain
    graph.push_back(switching.binaryFactors.at(k - 1));         // Motion Model
    graph.push_back(switching.unaryFactors.at(k));              // Measurement
    initial.insert(X(k), switching.linearizationPoint.at<double>(X(k)));
    smoother.update(graph, initial, maxNrLeaves);
    graph.resize(0);
  }
  EXPECT(smoother.fixedValues().count(M(0)) > 0);

  // No conditional depends on a fixed mode anymore.
  for (const auto& conditional : smoother.hybridBayesNet()) {
    for (const auto& [key, cardinality] : conditional->discreteKeys()) {
      EXPECT(smoother.fixedValues().count(key) == 0);
    }
  }

  // So the Bayes net can be solved on its own, without the fixed values, and
  // gives the same continuous solution as the smoother.
  const HybridValues delta = smoother.hybridBayesNet().optimize();
  EXPECT(assert_equal(smoother.optimize().continuous(), delta.continuous()));
}

/****************************************************************************/
// An update without pruning keeps the discrete chain, such as P(m0 | m1). When
// a later pruning update fixes m1 without re-eliminating m0, that discrete
// conditional must be restricted too, or the solution can contradict m1's
// fixed value.
TEST(HybridSmoother, FixedModeRemovedFromOlderDiscreteConditionals) {
  using namespace estimation_fixture;

  const size_t K = 4;
  HybridNonlinearFactorGraph graph;
  Values initial;
  Switching switching = InitializeEstimationProblem(
      K, 0.3, 0.3, {0.0, 1.0, 2.0, 3.0}, "1/1 1/1", &graph, &initial);

  HybridSmoother smoother(0.6);
  // Only the first and last updates prune.
  const std::vector<std::optional<size_t>> maxNrLeaves{2, std::nullopt, 2};
  for (size_t k = 1; k < K; k++) {
    if (k > 1) graph.push_back(switching.modeChain.at(k - 1));  // Mode chain
    graph.push_back(switching.binaryFactors.at(k - 1));         // Motion Model
    graph.push_back(switching.unaryFactors.at(k));              // Measurement
    initial.insert(X(k), switching.linearizationPoint.at<double>(X(k)));
    smoother.update(graph, initial, maxNrLeaves.at(k - 1));
    graph.resize(0);
  }
  EXPECT(smoother.fixedValues().count(M(1)) > 0);

  // No conditional depends on a fixed mode anymore.
  for (const auto& conditional : smoother.hybridBayesNet()) {
    for (const auto& [key, cardinality] : conditional->discreteKeys()) {
      EXPECT(smoother.fixedValues().count(key) == 0);
    }
  }

  // So the solution agrees with every fixed mode.
  const DiscreteValues solution = smoother.optimize().discrete();
  for (const auto& [key, value] : smoother.fixedValues()) {
    EXPECT_LONGS_EQUAL(value, solution.at(key));
  }
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
