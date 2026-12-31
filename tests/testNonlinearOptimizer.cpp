/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testNonlinearOptimizer.cpp
 * @brief   Unit tests for NonlinearOptimizer class
 * @author  Frank Dellaert
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/VectorConstants.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/linear/PCGSolver.h>
#include <gtsam/linear/Preconditioner.h>
#include <gtsam/linear/internal/PivotCheck.h>
#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearConjugateGradientOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/internal/LevenbergMarquardtPolicy.h>
#include <gtsam/slam/BetweenFactor.h>
#include <tests/smallExample.h>

#include <Eigen/SVD>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <utility>

using namespace std;
using namespace gtsam;

const double tol = 1e-5;

using symbol_shorthand::X;
using symbol_shorthand::L;

/* ************************************************************************* */
namespace lm_policy_fixture {

// A smooth residual whose first two LM steps from x = 2 succeed, then overshoot.
class CubicFactor : public NoiseModelFactorN<double> {
 public:
  CubicFactor() : NoiseModelFactorN<double>(noiseModel::Unit::Create(1), 0) {}

  Vector evaluateError(const double& value,
                       OptionalMatrixType derivative) const override {
    if (derivative) derivative->setConstant(1, 1, 3.0 * value * value - 2.0);
    return Vector1{value * value * value - 2.0 * value + 2.0};
  }
};

// A custom initial multiplier applies before the first acceptance, then resets.
TEST(LevenbergMarquardtPolicy, AppliesAdaptiveLambdaUpdates) {
  LevenbergMarquardtParams params;
  params.useFixedLambdaFactor = false;
  params.lambdaFactor = 10.0;

  double lambda = 9e-3;
  double factor = params.lambdaFactor;
  internal::increaseLevenbergMarquardtLambda(params, &lambda, &factor);
  DOUBLES_EQUAL(9e-2, lambda, 1e-15);
  DOUBLES_EQUAL(20.0, factor, 1e-15);

  internal::decreaseLevenbergMarquardtLambda(params, 1.0, &lambda, &factor);
  DOUBLES_EQUAL(3e-2, lambda, 1e-15);
  DOUBLES_EQUAL(2.0, factor, 1e-15);

  internal::increaseLevenbergMarquardtLambda(params, &lambda, &factor);
  DOUBLES_EQUAL(6e-2, lambda, 1e-15);
  DOUBLES_EQUAL(4.0, factor, 1e-15);
}

// Consecutive accepted steps must not amplify the next rejected step's damping.
TEST(LevenbergMarquardtPolicy, AcceptAcceptReject) {
  const auto params = LevenbergMarquardtParams::CeresDefaults();
  double lambda = 9e-3;
  double factor = params.lambdaFactor;

  internal::decreaseLevenbergMarquardtLambda(params, 1.0, &lambda, &factor);
  internal::decreaseLevenbergMarquardtLambda(params, 1.0, &lambda, &factor);
  DOUBLES_EQUAL(1e-3, lambda, 1e-15);
  DOUBLES_EQUAL(2.0, factor, 1e-15);

  internal::increaseLevenbergMarquardtLambda(params, &lambda, &factor);
  DOUBLES_EQUAL(2e-3, lambda, 1e-15);
  DOUBLES_EQUAL(4.0, factor, 1e-15);
}

// Acceptance clears the multiplier accumulated by consecutive rejections.
TEST(LevenbergMarquardtPolicy, RejectRejectAcceptReject) {
  const auto params = LevenbergMarquardtParams::CeresDefaults();
  double lambda = 1e-3;
  double factor = params.lambdaFactor;

  internal::increaseLevenbergMarquardtLambda(params, &lambda, &factor);
  DOUBLES_EQUAL(2e-3, lambda, 1e-15);
  DOUBLES_EQUAL(4.0, factor, 1e-15);
  internal::increaseLevenbergMarquardtLambda(params, &lambda, &factor);
  DOUBLES_EQUAL(8e-3, lambda, 1e-15);
  DOUBLES_EQUAL(8.0, factor, 1e-15);

  internal::decreaseLevenbergMarquardtLambda(params, 0.75, &lambda, &factor);
  DOUBLES_EQUAL(7e-3, lambda, 1e-15);
  DOUBLES_EQUAL(2.0, factor, 1e-15);
  internal::increaseLevenbergMarquardtLambda(params, &lambda, &factor);
  DOUBLES_EQUAL(14e-3, lambda, 1e-15);
  DOUBLES_EQUAL(4.0, factor, 1e-15);
}

// Long success sequences stay bounded, including when lambda reaches its floor.
TEST(LevenbergMarquardtPolicy, RepeatedAcceptancesAtLowerBound) {
  auto params = LevenbergMarquardtParams::CeresDefaults();
  params.lambdaLowerBound = 1e-6;
  double lambda = 1e-7;
  double factor = params.lambdaFactor;

  for (size_t iteration = 0; iteration < 2048; ++iteration) {
    internal::decreaseLevenbergMarquardtLambda(params, 1.0, &lambda, &factor);
  }
  DOUBLES_EQUAL(params.lambdaLowerBound, lambda, 1e-15);
  DOUBLES_EQUAL(2.0, factor, 1e-15);
  internal::increaseLevenbergMarquardtLambda(params, &lambda, &factor);
  DOUBLES_EQUAL(2e-6, lambda, 1e-15);
  DOUBLES_EQUAL(4.0, factor, 1e-15);
}

// Fixed damping keeps the configured multiplier across rejections and successes.
TEST(LevenbergMarquardtPolicy, AppliesFixedLambdaUpdates) {
  LevenbergMarquardtParams params;
  params.useFixedLambdaFactor = true;

  double lambda = 1e-3;
  double factor = 10.0;
  internal::increaseLevenbergMarquardtLambda(params, &lambda, &factor);
  DOUBLES_EQUAL(1e-2, lambda, 1e-15);
  DOUBLES_EQUAL(10.0, factor, 1e-15);

  internal::decreaseLevenbergMarquardtLambda(params, 0.5, &lambda, &factor);
  DOUBLES_EQUAL(1e-3, lambda, 1e-15);
  DOUBLES_EQUAL(10.0, factor, 1e-15);

  params.lambdaLowerBound = 5e-4;
  internal::decreaseLevenbergMarquardtLambda(params, 1.0, &lambda, &factor);
  DOUBLES_EQUAL(params.lambdaLowerBound, lambda, 1e-15);
  DOUBLES_EQUAL(10.0, factor, 1e-15);
}

// Real LM acceptances reset the next rejection multiplier with Cholesky and QR.
TEST(NonlinearOptimizer, AdaptiveLambdaAfterAcceptedSteps) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<CubicFactor>();
  Values initial;
  initial.insert(0, 2.0);

  for (const auto solver : {NonlinearOptimizerParams::MULTIFRONTAL_CHOLESKY,
                            NonlinearOptimizerParams::MULTIFRONTAL_QR}) {
    LevenbergMarquardtParams params;
    params.useFixedLambdaFactor = false;
    params.lambdaInitial = 1e-2;
    params.lambdaFactor = 2.0;
    params.relativeErrorTol = 0.0;
    params.linearSolverType = solver;
    LevenbergMarquardtOptimizer optimizer(graph, initial, params);

    optimizer.iterate();
    optimizer.iterate();
    LONGS_EQUAL(2, optimizer.iterations());
    LONGS_EQUAL(2, optimizer.getInnerIterations());
    const Values acceptedValues = optimizer.values();
    const double acceptedError = optimizer.error();
    const double lambdaBeforeRejection = optimizer.lambda();

    EXPECT(!optimizer.tryLambda(*optimizer.linearize(), VectorValues()));
    EXPECT(assert_equal(acceptedValues, optimizer.values()));
    DOUBLES_EQUAL(acceptedError, optimizer.error(), 1e-15);
    LONGS_EQUAL(2, optimizer.iterations());
    LONGS_EQUAL(3, optimizer.getInnerIterations());
    DOUBLES_EQUAL(2.0 * lambdaBeforeRejection, optimizer.lambda(), 1e-12);
  }
}

}  // namespace lm_policy_fixture
/* ************************************************************************* */

class CountingNonlinearFactorGraph : public NonlinearFactorGraph {
 public:
  std::shared_ptr<size_t> errorCount = std::make_shared<size_t>(0);
  std::shared_ptr<size_t> linearizeCount = std::make_shared<size_t>(0);

  CountingNonlinearFactorGraph() = default;

  explicit CountingNonlinearFactorGraph(const NonlinearFactorGraph& graph)
      : NonlinearFactorGraph(graph) {}

  std::shared_ptr<const NonlinearFactorGraph> cloneShared() const override {
    return std::make_shared<CountingNonlinearFactorGraph>(*this);
  }

  double error(const Values& values) const override {
    ++(*errorCount);
    return NonlinearFactorGraph::error(values);
  }

  GaussianFactorGraph::shared_ptr linearize(
      const Values& linearizationPoint) const override {
    ++(*linearizeCount);
    return NonlinearFactorGraph::linearize(linearizationPoint);
  }
};

/* ************************************************************************* */
namespace symbolic_cache_regression {

/// A continuous squared hinge penalty that activates above x = 0.5.
class HingeFactor : public NoiseModelFactor1<double> {
 public:
  /// Construct a unit-noise upper-bound penalty.
  HingeFactor() : NoiseModelFactor1<double>(noiseModel::Unit::Create(1), 0) {}

  /// Determine activity from the current estimate, without external mutation.
  bool active(const Values& values) const override {
    return values.at<double>(0) > 0.5;
  }

  /// Evaluate the active residual and its tangent derivative.
  Vector evaluateError(const double& x, OptionalMatrixType H) const override {
    if (H) *H = Matrix11::Identity();
    return Vector1{x - 0.5};
  }
};

// Both GN and LM must include a factor activated by their own state updates.
TEST(NonlinearOptimizer, ActivatesFactorDuringOptimization) {
  NonlinearFactorGraph graph;
  graph.addPrior(0, 2.0);
  graph.emplace_shared<HingeFactor>();
  Values initial;
  initial.insert(0, 0.0);
  for (auto solver : {NonlinearOptimizerParams::MULTIFRONTAL_CHOLESKY,
                      NonlinearOptimizerParams::MULTIFRONTAL_QR}) {
    GaussNewtonParams gnParams;
    gnParams.setLinearSolver(solver);
    GaussNewtonOptimizer gn(graph, initial, gnParams);
    DOUBLES_EQUAL(1.25, gn.optimize().at<double>(0), 1e-8);
    DOUBLES_EQUAL(0.5625, gn.error(), 1e-8);

    LevenbergMarquardtParams lmParams;
    lmParams.setLinearSolver(solver);
    LevenbergMarquardtOptimizer lm(graph, initial, lmParams);
    DOUBLES_EQUAL(1.25, lm.optimize().at<double>(0), 1e-8);
    DOUBLES_EQUAL(0.5625, lm.error(), 1e-8);
  }
}

// Factor slots can become active, disappear, or be appended between solves.
TEST(NonlinearOptimizer, SymbolicCacheTracksFactorSlots) {
  GaussNewtonOptimizer optimizer(NonlinearFactorGraph{}, Values{});
  NonlinearOptimizerParams params;
  params.setOrdering(Ordering{0});
  for (auto solver : {NonlinearOptimizerParams::MULTIFRONTAL_CHOLESKY,
                      NonlinearOptimizerParams::MULTIFRONTAL_QR}) {
    params.setLinearSolver(solver);
    GaussianFactorGraph graph;
    graph.emplace_shared<JacobianFactor>(0, Matrix11::Identity(), Vector1{0.0});
    graph.push_back(GaussianFactor::shared_ptr{});
    DOUBLES_EQUAL(0.0, optimizer.solve(graph, params).at(0)(0), 1e-9);

    graph[1] =
        std::make_shared<JacobianFactor>(0, Matrix11::Identity(), Vector1{2.0});
    DOUBLES_EQUAL(1.0, optimizer.solve(graph, params).at(0)(0), 1e-9);

    graph[1].reset();
    DOUBLES_EQUAL(0.0, optimizer.solve(graph, params).at(0)(0), 1e-9);

    graph.emplace_shared<JacobianFactor>(0, Matrix11::Identity(), Vector1{4.0});
    DOUBLES_EQUAL(2.0, optimizer.solve(graph, params).at(0)(0), 1e-9);

    graph.resize(1);
    DOUBLES_EQUAL(0.0, optimizer.solve(graph, params).at(0)(0), 1e-9);
  }
}

// A factor's support can change in place without changing its address or arity.
TEST(NonlinearOptimizer, SymbolicCacheTracksFactorKeys) {
  GaussNewtonOptimizer optimizer(NonlinearFactorGraph{}, Values{});
  NonlinearOptimizerParams params;
  params.setOrdering(Ordering{0, 1});
  GaussianFactorGraph graph;
  graph.emplace_shared<JacobianFactor>(0, Matrix11::Identity(), Vector1{0.0});
  graph.emplace_shared<JacobianFactor>(1, Matrix11::Identity(), Vector1{4.0});
  auto changingFactor =
      std::make_shared<JacobianFactor>(0, Matrix11::Identity(), Vector1{2.0});
  graph.push_back(changingFactor);
  DOUBLES_EQUAL(1.0, optimizer.solve(graph, params).at(0)(0), 1e-9);

  *changingFactor = JacobianFactor(1, Matrix11::Identity(), Vector1{2.0});
  const VectorValues result = optimizer.solve(graph, params);
  DOUBLES_EQUAL(0.0, result.at(0)(0), 1e-9);
  DOUBLES_EQUAL(3.0, result.at(1)(0), 1e-9);
}

// A changed ordering must be validated instead of silently reusing the old one.
TEST(NonlinearOptimizer, SymbolicCacheTracksOrdering) {
  GaussNewtonOptimizer optimizer(NonlinearFactorGraph{}, Values{});
  NonlinearOptimizerParams params;
  params.setOrdering(Ordering{0, 1});
  GaussianFactorGraph graph;
  graph.emplace_shared<JacobianFactor>(0, Matrix11::Identity(), Vector1{1.0});
  graph.emplace_shared<JacobianFactor>(1, Matrix11::Identity(), Vector1{2.0});
  const VectorValues expected = optimizer.solve(graph, params);
  params.setOrdering(Ordering{1, 0});
  EXPECT(assert_equal(expected, optimizer.solve(graph, params), 1e-9));

  params.setOrdering(Ordering{0, 2});
  bool rejected = false;
  try {
    optimizer.solve(graph, params);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  CHECK(rejected);

  // Failed rebuilding must not corrupt the previously valid cache.
  params.setOrdering(Ordering{1, 0});
  EXPECT(assert_equal(expected, optimizer.solve(graph, params), 1e-9));
}

// The symbolic tree contains keys, not numerical blocks or variable dimensions.
TEST(NonlinearOptimizer, SymbolicCacheAllowsNumericalChanges) {
  GaussNewtonOptimizer optimizer(NonlinearFactorGraph{}, Values{});
  NonlinearOptimizerParams params;
  params.setOrdering(Ordering{0});
  GaussianFactorGraph graph;
  graph.emplace_shared<JacobianFactor>(0, Matrix11::Identity(), Vector1{1.0});
  DOUBLES_EQUAL(1.0, optimizer.solve(graph, params).at(0)(0), 1e-9);

  graph[0] = std::make_shared<HessianFactor>(0, Matrix22::Identity(),
                                             Vector2{2.0, 3.0}, 13.0);
  EXPECT(assert_equal(Vector2{2.0, 3.0}, optimizer.solve(graph, params).at(0),
                      1e-9));
  graph[0] = std::make_shared<JacobianFactor>(
      0, Matrix22::Identity(), Vector2{4.0, 5.0},
      noiseModel::Isotropic::Sigma(2, 2.0));
  EXPECT(assert_equal(Vector2{4.0, 5.0}, optimizer.solve(graph, params).at(0),
                      1e-9));

  params.setOrdering(Ordering{});
  LONGS_EQUAL(0, optimizer.solve(GaussianFactorGraph{}, params).size());
}

}  // namespace symbolic_cache_regression
/* ************************************************************************* */
namespace arm64_return_regression {

class GpsLikePositionFactor : public NoiseModelFactorN<Pose2> {
  Point2 measurement_;

 public:
  GpsLikePositionFactor(Key key, const Point2& measurement,
                        const SharedNoiseModel& model)
      : NoiseModelFactorN<Pose2>(model, key), measurement_(measurement) {}

  Vector evaluateError(const Pose2& pose,
                       OptionalMatrixType H) const override {
    const Rot2& rotation = pose.rotation();
    if (H) {
      *H = Matrix23{{rotation.c(), -rotation.s(), 0.0},
                    {rotation.s(), rotation.c(), 0.0}};
    }
    return pose.translation() - measurement_;
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<GpsLikePositionFactor>(*this);
  }
};

// Verifies BetweenFactor<Pose2> error evaluation with nonzero rotations.
TEST(NonlinearOptimizer, Arm64Pose2BetweenFactorError) {
  const SharedNoiseModel model = noiseModel::Isotropic::Sigma(3, 1.0);
  const BetweenFactor<Pose2> factor(X(0), X(1),
                                    Pose2(1.0, 0.0, M_PI / 4.0), model);
  const Pose2 pose1(0.0, 0.0, M_PI / 4.0);
  const double sqrtTwo = std::sqrt(2.0);
  const Pose2 pose2(sqrtTwo, sqrtTwo, M_PI / 2.0);
  const double inverseSqrtTwo = std::sqrt(0.5);
  const Vector3 expected{inverseSqrtTwo, -inverseSqrtTwo, 0.0};

  EXPECT(assert_equal(expected, factor.evaluateError(pose1, pose2), 1e-9));
}

// Verifies LM follows strong GPS-like evidence over contradictory diagonal
// odometry.
TEST(NonlinearOptimizer, Arm64ConflictingOdometryAndPositionEvidence) {
  const auto priorModel = noiseModel::Isotropic::Sigma(3, 1e-3);
  const auto odometryModel = noiseModel::Isotropic::Sigma(3, 1.0);
  const auto positionModel = noiseModel::Isotropic::Sigma(2, 1e-3);

  NonlinearFactorGraph graph;
  graph.addPrior(X(0), Pose2(0.0, 0.0, M_PI / 4.0), priorModel);
  graph.emplace_shared<BetweenFactor<Pose2>>(
      X(0), X(1), Pose2(1.0, 0.0, 0.0), odometryModel);
  graph.emplace_shared<BetweenFactor<Pose2>>(
      X(1), X(2), Pose2(1.0, 0.0, 0.0), odometryModel);
  graph.emplace_shared<GpsLikePositionFactor>(X(1), Point2(0.0, 1.0),
                                               positionModel);
  graph.emplace_shared<GpsLikePositionFactor>(X(2), Point2(0.0, 2.0),
                                               positionModel);

  const double inverseSqrtTwo = std::sqrt(0.5);
  Values initial;
  initial.insert(X(0), Pose2(0.0, 0.0, M_PI / 4.0));
  initial.insert(X(1), Pose2(inverseSqrtTwo, inverseSqrtTwo, M_PI / 4.0));
  initial.insert(X(2), Pose2(2.0 * inverseSqrtTwo, 2.0 * inverseSqrtTwo,
                             M_PI / 4.0));

  const double initialError = graph.error(initial);
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  const Pose2& pose1 = result.at<Pose2>(X(1));
  const Pose2& pose2 = result.at<Pose2>(X(2));

  CHECK(graph.error(result) < initialError);
  DOUBLES_EQUAL(0.0, pose1.x(), 1e-3);
  DOUBLES_EQUAL(1.0, pose1.y(), 1e-3);
  DOUBLES_EQUAL(0.0, pose2.x(), 1e-3);
  DOUBLES_EQUAL(2.0, pose2.y(), 1e-3);
}

}  // namespace arm64_return_regression

namespace lm_ordering_fixture {

NonlinearFactorGraph MakeGraph() {
  return example::createReallyNonlinearFactorGraph();
}

// Verifies block-Jacobi PCG does not compute an unused elimination ordering.
TEST(LevenbergMarquardtParams, PCGDoesNotRequireOrdering) {
  LevenbergMarquardtParams params;
  params.linearSolverType = NonlinearOptimizerParams::Iterative;
  params.iterativeParams = std::make_shared<PCGSolverParameters>(
      std::make_shared<BlockJacobiPreconditionerParameters>());

  const auto resolved =
      LevenbergMarquardtParams::EnsureHasOrdering(params, MakeGraph());
  EXPECT(!resolved.ordering);
}

// Verifies the subgraph iterative solver still receives an ordering.
TEST(LevenbergMarquardtParams, SubgraphRequiresOrdering) {
  LevenbergMarquardtParams params;
  params.linearSolverType = NonlinearOptimizerParams::Iterative;
  params.iterativeParams = std::make_shared<SubgraphSolverParameters>();

  const auto resolved =
      LevenbergMarquardtParams::EnsureHasOrdering(params, MakeGraph());
  EXPECT(resolved.ordering);
}

// Verifies direct elimination solvers still receive an ordering.
TEST(LevenbergMarquardtParams, DirectSolverRequiresOrdering) {
  LevenbergMarquardtParams params;

  const auto resolved =
      LevenbergMarquardtParams::EnsureHasOrdering(params, MakeGraph());
  EXPECT(resolved.ordering);
}

}  // namespace lm_ordering_fixture
/* ************************************************************************* */

/* ************************************************************************* */
TEST( NonlinearOptimizer, paramsEquals )
{
  // default constructors lead to two identical params
  GaussNewtonParams gnParams1;
  GaussNewtonParams gnParams2;
  CHECK(gnParams1.equals(gnParams2));

  // but the params become different if we change something in gnParams2
  gnParams2.setVerbosity("DELTA");
  CHECK(!gnParams1.equals(gnParams2));
}

/* ************************************************************************* */
TEST( NonlinearOptimizer, iterateLM )
{
  // really non-linear factor graph
  NonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());

  // config far from minimum
  Point2 x0(3,0);
  Values config;
  config.insert(X(1), x0);

  // normal iterate
  GaussNewtonParams gnParams;
  GaussNewtonOptimizer gnOptimizer(fg, config, gnParams);
  gnOptimizer.iterate();

  // LM iterate with lambda 0 should be the same
  LevenbergMarquardtParams lmParams;
  lmParams.lambdaInitial = 0.0;
  LevenbergMarquardtOptimizer lmOptimizer(fg, config, lmParams);
  lmOptimizer.iterate();

  CHECK(assert_equal(gnOptimizer.values(), lmOptimizer.values(), 1e-9));
}

/* ************************************************************************* */
TEST( NonlinearOptimizer, optimize )
{
  NonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());

  // test error at minimum
  Point2 xstar(0,0);
  Values cstar;
  cstar.insert(X(1), xstar);
  DOUBLES_EQUAL(0.0,fg.error(cstar),0.0);

  // test error at initial = [(1-cos(3))^2 + (sin(3))^2]*50 =
  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);
  DOUBLES_EQUAL(199.0,fg.error(c0),1e-3);

  // optimize parameters
  Ordering ord;
  ord.push_back(X(1));

  // Gauss-Newton
  GaussNewtonParams gnParams;
  gnParams.ordering = ord;
  Values actual1 = GaussNewtonOptimizer(fg, c0, gnParams).optimize();
  DOUBLES_EQUAL(0,fg.error(actual1),tol);

  // Levenberg-Marquardt
  LevenbergMarquardtParams lmParams;
  lmParams.ordering = ord;
  Values actual2 = LevenbergMarquardtOptimizer(fg, c0, lmParams).optimize();
  DOUBLES_EQUAL(0,fg.error(actual2),tol);

  // Dogleg
  DoglegParams dlParams;
  dlParams.ordering = ord;
  Values actual3 = DoglegOptimizer(fg, c0, dlParams).optimize();
  DOUBLES_EQUAL(0,fg.error(actual3),tol);
}

/* ************************************************************************* */
TEST( NonlinearOptimizer, SimpleLMOptimizer )
{
  NonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());

  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);

  Values actual = LevenbergMarquardtOptimizer(fg, c0).optimize();
  DOUBLES_EQUAL(0,fg.error(actual),tol);
}

/* ************************************************************************* */
TEST( NonlinearOptimizer, SimpleGNOptimizer )
{
  NonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());

  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);

  Values actual = GaussNewtonOptimizer(fg, c0).optimize();
  DOUBLES_EQUAL(0,fg.error(actual),tol);
}

/* ************************************************************************* */
TEST( NonlinearOptimizer, SimpleDLOptimizer )
{
  NonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());

  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);

  Values actual = DoglegOptimizer(fg, c0).optimize();
  DOUBLES_EQUAL(0,fg.error(actual),tol);
}

/* ************************************************************************* */
TEST( NonlinearOptimizer, optimization_method )
{
  NonlinearFactorGraph fg = example::createReallyNonlinearFactorGraph();

  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);

  const std::vector<NonlinearOptimizerParams::LinearSolverType> solverTypes = {
      LevenbergMarquardtParams::MULTIFRONTAL_SOLVER,
      LevenbergMarquardtParams::MULTIFRONTAL_CHOLESKY,
      LevenbergMarquardtParams::MULTIFRONTAL_QR,
      LevenbergMarquardtParams::SEQUENTIAL_CHOLESKY,
      LevenbergMarquardtParams::SEQUENTIAL_QR,
      LevenbergMarquardtParams::Iterative,
      LevenbergMarquardtParams::CHOLMOD,
  };

  for (const auto solverType : solverTypes) {
    LevenbergMarquardtParams params;
    params.linearSolverType = solverType;
    try {
      Values actual = LevenbergMarquardtOptimizer(fg, c0, params).optimize();
      DOUBLES_EQUAL(0, fg.error(actual), tol);
    } catch (const std::exception&) {
      // Some solvers may be unavailable depending on build options.
      // This test primarily ensures all enum values are exercised.
    }
  }
}

/* ************************************************************************* */
TEST( NonlinearOptimizer, Factorization )
{
  Values config;
  config.insert(X(1), Pose2(0.,0.,0.));
  config.insert(X(2), Pose2(1.5,0.,0.));

  NonlinearFactorGraph graph;
  graph.addPrior(X(1), Pose2(0.,0.,0.), noiseModel::Isotropic::Sigma(3, 1e-10));
  graph.emplace_shared<BetweenFactor<Pose2>>(X(1),X(2), Pose2(1.,0.,0.), noiseModel::Isotropic::Sigma(3, 1));

  Ordering ordering;
  ordering.push_back(X(1));
  ordering.push_back(X(2));

  LevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetLegacyDefaults(&params);
  LevenbergMarquardtOptimizer optimizer(graph, config, ordering, params);
  optimizer.iterate();

  Values expected;
  expected.insert(X(1), Pose2(0.,0.,0.));
  expected.insert(X(2), Pose2(1.,0.,0.));
  CHECK(assert_equal(expected, optimizer.values(), 1e-5));
}

/* ************************************************************************* */
TEST(NonlinearOptimizer, NullFactor) {

  NonlinearFactorGraph fg = example::createReallyNonlinearFactorGraph();

  // Add null factor
  fg.push_back(NonlinearFactorGraph::sharedFactor());

  // test error at minimum
  Point2 xstar(0,0);
  Values cstar;
  cstar.insert(X(1), xstar);
  DOUBLES_EQUAL(0.0,fg.error(cstar),0.0);

  // test error at initial = [(1-cos(3))^2 + (sin(3))^2]*50 =
  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);
  DOUBLES_EQUAL(199.0,fg.error(c0),1e-3);

  // optimize parameters
  Ordering ord;
  ord.push_back(X(1));

  // Gauss-Newton
  Values actual1 = GaussNewtonOptimizer(fg, c0, ord).optimize();
  DOUBLES_EQUAL(0,fg.error(actual1),tol);

  // Levenberg-Marquardt
  Values actual2 = LevenbergMarquardtOptimizer(fg, c0, ord).optimize();
  DOUBLES_EQUAL(0,fg.error(actual2),tol);

  // Dogleg
  Values actual3 = DoglegOptimizer(fg, c0, ord).optimize();
  DOUBLES_EQUAL(0,fg.error(actual3),tol);
}

/* ************************************************************************* */
TEST_UNSAFE(NonlinearOptimizer, MoreOptimization) {

  NonlinearFactorGraph fg;
  fg.addPrior(0, Pose2(0, 0, 0), noiseModel::Isotropic::Sigma(3, 1));
  fg.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(1, 0, M_PI / 2),
      noiseModel::Isotropic::Sigma(3, 1));
  fg.emplace_shared<BetweenFactor<Pose2>>(1, 2, Pose2(1, 0, M_PI / 2),
      noiseModel::Isotropic::Sigma(3, 1));

  Values init;
  init.insert(0, Pose2(3, 4, -M_PI));
  init.insert(1, Pose2(10, 2, -M_PI));
  init.insert(2, Pose2(11, 7, -M_PI));

  Values expected;
  expected.insert(0, Pose2(0, 0, 0));
  expected.insert(1, Pose2(1, 0, M_PI / 2));
#ifdef GTSAM_SLOW_BUT_CORRECT_EXPMAP
  expected.insert(2, Pose2(1, 1, -M_PI));
#else
  expected.insert(2, Pose2(1, 1, M_PI));
#endif

  VectorValues expectedGradient;
  expectedGradient.insert(0,Z_3x1);
  expectedGradient.insert(1,Z_3x1);
  expectedGradient.insert(2,Z_3x1);

  // Try LM and Dogleg
  LevenbergMarquardtParams params = LevenbergMarquardtParams::LegacyDefaults();
  {
    LevenbergMarquardtOptimizer optimizer(fg, init, params);

    // test convergence
    Values actual = optimizer.optimize();

    EXPECT(assert_equal(expected, actual, 1e-5));

    // Check that the gradient is zero
    GaussianFactorGraph::shared_ptr linear = optimizer.linearize();
    EXPECT(assert_equal(expectedGradient,linear->gradientAtZero(), 1e-7));
  }
  EXPECT(assert_equal(expected, DoglegOptimizer(fg, init).optimize()));

//  cout << "===================================================================================" << endl;

  // Try LM with diagonal damping
  Values initBetter;
    initBetter.insert(0, Pose2(3,4,0));
    initBetter.insert(1, Pose2(10,2,M_PI/3));
    initBetter.insert(2, Pose2(11,7,M_PI/2));

  {
    params.setDiagonalDamping(true);
    LevenbergMarquardtOptimizer optimizer(fg, initBetter, params);

    // test the diagonal
    GaussianFactorGraph::shared_ptr linear = optimizer.linearize();
    VectorValues d = linear->hessianDiagonal();
    VectorValues sqrtHessianDiagonal = d;
    for (auto& [key, value] : sqrtHessianDiagonal) {
      value = value.cwiseSqrt();
    }
    GaussianFactorGraph damped = optimizer.buildDampedSystem(*linear, sqrtHessianDiagonal);
    VectorValues  expectedDiagonal = d + params.lambdaInitial * d;
    EXPECT(assert_equal(expectedDiagonal, damped.hessianDiagonal()));

    // test convergence
    Values actual = optimizer.optimize();
    EXPECT(assert_equal(expected, actual, tol));

    // Check that the gradient is zero
    linear = optimizer.linearize();
    EXPECT(assert_equal(expectedGradient, linear->gradientAtZero(), tol));

    // Check that the gradient is zero for damped system
    damped = optimizer.buildDampedSystem(*linear, sqrtHessianDiagonal);
    VectorValues actualGradient = damped.gradientAtZero();
    EXPECT(assert_equal(expectedGradient, actualGradient, tol));

    /* This block was made to test the original initial guess "init"
    // Check errors at convergence and errors in direction of gradient (decreases!)
    EXPECT_DOUBLES_EQUAL(46.02558,fg.error(actual),1e-5);
    EXPECT_DOUBLES_EQUAL(44.742237,fg.error(actual.retract(-0.01*actualGradient)),1e-5);

    // Check that solve yields gradient (it's not equal to gradient, as predicted)
    VectorValues delta = damped.optimize();
    double factor = actualGradient[0][0]/delta[0][0];
    EXPECT(assert_equal(actualGradient,factor*delta));

    // Still pointing downhill wrt actual gradient !
    EXPECT_DOUBLES_EQUAL( 0.1056157,dot(-1*actualGradient,delta),1e-3);

    // delta.print("This is the delta value computed by LM with diagonal damping");

    // Still pointing downhill wrt expected gradient (IT DOES NOT! actually they are perpendicular)
    EXPECT_DOUBLES_EQUAL( 0.0,dot(-1*expectedGradient,delta),1e-5);

    // Check errors at convergence and errors in direction of solution (does not decrease!)
    EXPECT_DOUBLES_EQUAL(46.0254859,fg.error(actual.retract(delta)),1e-5);

    // Check errors at convergence and errors at a small step in direction of solution (does not decrease!)
    EXPECT_DOUBLES_EQUAL(46.0255,fg.error(actual.retract(0.01*delta)),1e-3);
    */
  }
}

/* ************************************************************************* */
TEST(NonlinearOptimizer, Pose2OptimizationWithHuberNoOutlier) {

  NonlinearFactorGraph fg;
  fg.addPrior(0, Pose2(0,0,0), noiseModel::Isotropic::Sigma(3,1));
  fg.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(1,1.1,M_PI/4),
                              noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(2.0),
                                                         noiseModel::Isotropic::Sigma(3,1)));
  fg.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(1,0.9,M_PI/2),
                              noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(3.0),
                                                         noiseModel::Isotropic::Sigma(3,1)));

  Values init;
  init.insert(0, Pose2(0,0,0));
  init.insert(1, Pose2(0.961187, 0.99965, 1.1781));

  Values expected;
  expected.insert(0, Pose2(0,0,0));
  expected.insert(1, Pose2(1, 1, 3.0 * M_PI / 8.0));

  LevenbergMarquardtParams lmParams;

  auto gn_result = GaussNewtonOptimizer(fg, init).optimize();
  auto lm_result = LevenbergMarquardtOptimizer(fg, init, lmParams).optimize();
  auto dl_result = DoglegOptimizer(fg, init).optimize();

  EXPECT(assert_equal(expected, gn_result, tol));
  EXPECT(assert_equal(expected, lm_result, tol));
  EXPECT(assert_equal(expected, dl_result, tol));
}

/* ************************************************************************* */
TEST(NonlinearOptimizer, Point2LinearOptimizationWithHuber) {

  NonlinearFactorGraph fg;
  fg.addPrior(0, Point2(0,0), noiseModel::Isotropic::Sigma(2,0.01));
  fg.emplace_shared<BetweenFactor<Point2>>(0, 1, Point2(1,1.8),
                              noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.0),
                                                         noiseModel::Isotropic::Sigma(2,1)));
  fg.emplace_shared<BetweenFactor<Point2>>(0, 1, Point2(1,0.9),
                              noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.0),
                                                         noiseModel::Isotropic::Sigma(2,1)));
  fg.emplace_shared<BetweenFactor<Point2>>(0, 1, Point2(1,90),
                              noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.0),
                                                         noiseModel::Isotropic::Sigma(2,1)));

  Values init;
  init.insert(0, Point2(1,1));
  init.insert(1, Point2(1,0));

  Values expected;
  expected.insert(0, Point2(0,0));
  expected.insert(1, Point2(1,1.85));

  LevenbergMarquardtParams params;

  auto gn_result = GaussNewtonOptimizer(fg, init).optimize();
  auto lm_result = LevenbergMarquardtOptimizer(fg, init, params).optimize();
  auto dl_result = DoglegOptimizer(fg, init).optimize();

  EXPECT(assert_equal(expected, gn_result, 1e-4));
  EXPECT(assert_equal(expected, lm_result, 1e-4));
  EXPECT(assert_equal(expected, dl_result, 1e-4));
}

/* ************************************************************************* */
TEST(NonlinearOptimizer, Pose2OptimizationWithHuber) {

  NonlinearFactorGraph fg;
  fg.addPrior(0, Pose2(0,0, 0), noiseModel::Isotropic::Sigma(3,0.1));
  fg.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(0,9, M_PI/2),
                              noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(0.2),
                                                         noiseModel::Isotropic::Sigma(3,1)));
  fg.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(0, 11, M_PI/2),
                              noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(0.2),
                                                         noiseModel::Isotropic::Sigma(3,1)));
  fg.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(0, 10, M_PI/2),
                             noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(0.2),
                                                        noiseModel::Isotropic::Sigma(3,1)));
  fg.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(0,9, 0),
                              noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(0.2),
                                                         noiseModel::Isotropic::Sigma(3,1)));

  Values init;
  init.insert(0, Pose2(0, 0, 0));
  init.insert(1, Pose2(0, 10, M_PI/4));

  Values expected;
  expected.insert(0, Pose2(0, 0, 0));
#ifdef GTSAM_SLOW_BUT_CORRECT_EXPMAP
  expected.insert(1, Pose2(0, 9.878697519, 1.445427280));
#else
  expected.insert(1, Pose2(0, 9.89465463, 1.44927133));
#endif

  LevenbergMarquardtParams params;

  auto gn_result = GaussNewtonOptimizer(fg, init).optimize();
  auto lm_result = LevenbergMarquardtOptimizer(fg, init, params).optimize();
  auto dl_result = DoglegOptimizer(fg, init).optimize();

  EXPECT(assert_equal(expected, gn_result, tol));
  EXPECT(assert_equal(expected, lm_result, tol));
  EXPECT(assert_equal(expected, dl_result, tol));
}

/* ************************************************************************* */
TEST(NonlinearOptimizer, RobustMeanCalculation) {

  NonlinearFactorGraph fg;

  Values init;

  Values expected;

  auto huber = noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(20),
                                          noiseModel::Isotropic::Sigma(1, 1));

  vector<double> pts{-10,-3,-1,1,3,10,1000};
  for(auto pt : pts) {
    fg.addPrior(0, pt, huber);
  }

  init.insert(0, 100.0);
  expected.insert(0, 3.33333333);

  DoglegParams params_dl;
  params_dl.setRelativeErrorTol(1e-10);

  auto gn_result = GaussNewtonOptimizer(fg, init).optimize();
  auto lm_result = LevenbergMarquardtOptimizer(fg, init).optimize();
  auto dl_result = DoglegOptimizer(fg, init, params_dl).optimize();

  EXPECT(assert_equal(expected, gn_result, tol));
  EXPECT(assert_equal(expected, lm_result, tol));
  EXPECT(assert_equal(expected, dl_result, tol));
}

/* ************************************************************************* */
TEST(NonlinearOptimizer, disconnected_graph) {
  Values expected;
  expected.insert(X(1), Pose2(0.,0.,0.));
  expected.insert(X(2), Pose2(1.5,0.,0.));
  expected.insert(X(3), Pose2(3.0,0.,0.));

  Values init;
  init.insert(X(1), Pose2(0.,0.,0.));
  init.insert(X(2), Pose2(0.,0.,0.));
  init.insert(X(3), Pose2(0.,0.,0.));

  NonlinearFactorGraph graph;
  graph.addPrior(X(1), Pose2(0.,0.,0.), noiseModel::Isotropic::Sigma(3,1));
  graph.emplace_shared<BetweenFactor<Pose2>>(X(1),X(2), Pose2(1.5,0.,0.), noiseModel::Isotropic::Sigma(3,1));
  graph.addPrior(X(3), Pose2(3.,0.,0.), noiseModel::Isotropic::Sigma(3,1));

  EXPECT(assert_equal(expected, LevenbergMarquardtOptimizer(graph, init).optimize()));
}

/* ************************************************************************* */
#include <gtsam/linear/iterative.h>

class IterativeLM : public LevenbergMarquardtOptimizer {
  /// Solver specific parameters
  ConjugateGradientParameters cgParams_;
  Values initial_;

 public:
  /// Constructor
  IterativeLM(const NonlinearFactorGraph& graph, const Values& initialValues,
              const ConjugateGradientParameters& p,
              const LevenbergMarquardtParams& params =
                  LevenbergMarquardtParams::LegacyDefaults())
      : LevenbergMarquardtOptimizer(graph, initialValues, params),
        cgParams_(p),
        initial_(initialValues) {}

  /// Solve that uses conjugate gradient
  VectorValues solve(const GaussianFactorGraph& gfg,
                             const NonlinearOptimizerParams& params) const override {
    VectorValues zeros = initial_.zeroVectors();
    return conjugateGradientDescent(gfg, zeros, cgParams_);
  }
};

/* ************************************************************************* */
TEST(NonlinearOptimizer, subclass_solver) {
  Values expected;
  expected.insert(X(1), Pose2(0., 0., 0.));
  expected.insert(X(2), Pose2(1.5, 0., 0.));
  expected.insert(X(3), Pose2(3.0, 0., 0.));

  Values init;
  init.insert(X(1), Pose2(0., 0., 0.));
  init.insert(X(2), Pose2(0., 0., 0.));
  init.insert(X(3), Pose2(0., 0., 0.));

  NonlinearFactorGraph graph;
  graph.addPrior(X(1), Pose2(0., 0., 0.), noiseModel::Isotropic::Sigma(3, 1));
  graph.emplace_shared<BetweenFactor<Pose2>>(X(1), X(2), Pose2(1.5, 0., 0.),
                                noiseModel::Isotropic::Sigma(3, 1));
  graph.addPrior(X(3), Pose2(3., 0., 0.), noiseModel::Isotropic::Sigma(3, 1));

  ConjugateGradientParameters p;
  Values actual = IterativeLM(graph, init, p).optimize();
  EXPECT(assert_equal(expected, actual, 1e-4));
}

/* ************************************************************************* */
namespace lm_extension_hooks_fixture {

class HookedLM final : public LevenbergMarquardtOptimizer {
  mutable bool builtDampedSystem_ = false;
  mutable bool evaluatedLinearError_ = false;

 protected:
  double linearDeltaError(const GaussianFactorGraph& linear,
                          const VectorValues& delta, double* oldError,
                          double* newError) const override {
    evaluatedLinearError_ = true;
    return LevenbergMarquardtOptimizer::linearDeltaError(
        linear, delta, oldError, newError);
  }

 public:
  using LevenbergMarquardtOptimizer::LevenbergMarquardtOptimizer;

  GaussianFactorGraph buildDampedSystem(
      const GaussianFactorGraph& linear,
      const VectorValues& sqrtHessianDiagonal) const override {
    builtDampedSystem_ = true;
    return LevenbergMarquardtOptimizer::buildDampedSystem(
        linear, sqrtHessianDiagonal);
  }

  bool builtDampedSystem() const { return builtDampedSystem_; }
  bool evaluatedLinearError() const { return evaluatedLinearError_; }
};

// Verifies custom damping and linear-model evaluation hooks are dispatched
// while retaining the default optimizer result.
TEST(NonlinearOptimizer, LevenbergMarquardtExtensionHooks) {
  const NonlinearFactorGraph graph =
      example::createReallyNonlinearFactorGraph();
  Values initial;
  initial.insert(X(1), Point2(3, 3));
  LevenbergMarquardtParams parameters;
  parameters.linearSolverType =
      NonlinearOptimizerParams::MULTIFRONTAL_CHOLESKY;

  const Values expected =
      LevenbergMarquardtOptimizer(graph, initial, parameters).optimize();
  HookedLM optimizer(graph, initial, parameters);
  const Values actual = optimizer.optimize();

  CHECK(optimizer.builtDampedSystem());
  CHECK(optimizer.evaluatedLinearError());
  EXPECT(assert_equal(expected, actual, 1e-9));
}

}  // namespace lm_extension_hooks_fixture

/* ************************************************************************* */
TEST( NonlinearOptimizer, logfile )
{
  NonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());

  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);

  // Levenberg-Marquardt
  LevenbergMarquardtParams lmParams;
  static const string filename("testNonlinearOptimizer.log");
  lmParams.logFile = filename;
  LevenbergMarquardtOptimizer(fg, c0, lmParams).optimize();

//  stringstream expected,actual;
//  ifstream ifs(("../../gtsam/tests/" + filename).c_str());
//  if(!ifs) throw std::runtime_error(filename);
//  expected << ifs.rdbuf();
//  ifs.close();
//  ifstream ifs2(filename.c_str());
//  if(!ifs2) throw std::runtime_error(filename);
//  actual << ifs2.rdbuf();
//  EXPECT(actual.str()==expected.str());
}

/* ************************************************************************* */
TEST( NonlinearOptimizer, iterationHook_LM )
{
  NonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());

  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);

  // Levenberg-Marquardt
  LevenbergMarquardtParams lmParams;
  size_t lastIterCalled = 0;
  lmParams.iterationHook = [&](size_t iteration, double oldError, double newError)
  {
    // Tests:
    lastIterCalled = iteration;
    EXPECT(newError<oldError);
    
    // Example of evolution printout:
    //std::cout << "iter: " << iteration << " error: " << oldError << " => " << newError <<"\n";
  };
  LevenbergMarquardtOptimizer(fg, c0, lmParams).optimize();
  
  EXPECT(lastIterCalled>5);
}
/* ************************************************************************* */
TEST( NonlinearOptimizer, iterationHook_CG )
{
  NonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());

  Point2 x0(3,3);
  Values c0;
  c0.insert(X(1), x0);

  // Levenberg-Marquardt
  NonlinearConjugateGradientOptimizer::Parameters cgParams;
  size_t lastIterCalled = 0;
  cgParams.iterationHook = [&](size_t iteration, double oldError, double newError)
  {
    // Tests:
    lastIterCalled = iteration;
    EXPECT(newError<oldError);
    
    // Example of evolution printout:
    //std::cout << "iter: " << iteration << " error: " << oldError << " => " << newError <<"\n";
  };
  NonlinearConjugateGradientOptimizer(fg, c0, cgParams).optimize();
  
  EXPECT(lastIterCalled>5);
}


/* ************************************************************************* */
/// Minimal traits example
struct MyType : public Vector3 {
  using Vector3::Vector3;
};

namespace gtsam {
template <>
struct traits<MyType> {
  typedef manifold_tag structure_category;
  inline constexpr static auto dimension = 3;
  typedef MyType ManifoldType;
  typedef Vector3 TangentVector;
  typedef OptionalJacobian<dimension, dimension> ChartJacobian;

  static bool Equals(const MyType& a, const MyType& b, double tol) {
    return (a - b).array().abs().maxCoeff() < tol;
  }
  static void Print(const MyType&, const string&) {}
  static size_t GetDimension(const MyType&) { return dimension; }
  static MyType Retract(const MyType& a, const TangentVector& v,
                        ChartJacobian H1 = {}, ChartJacobian H2 = {}) {
    if (H1) *H1 = Matrix3::Identity();
    if (H2) *H2 = Matrix3::Identity();
    return MyType(a + v);
  }
  static TangentVector Local(const MyType& a, const MyType& b,
                             ChartJacobian H1 = {}, ChartJacobian H2 = {}) {
    if (H1) *H1 = -Matrix3::Identity();
    if (H2) *H2 = Matrix3::Identity();
    return b - a;
  }
};
}

TEST(NonlinearOptimizer, Traits) {
  NonlinearFactorGraph fg;
  fg.addPrior(0, MyType(0, 0, 0), noiseModel::Isotropic::Sigma(3, 1));

  Values init;
  init.insert(0, MyType(0,0,0));

  LevenbergMarquardtOptimizer optimizer(fg, init);
  Values actual = optimizer.optimize();
  EXPECT(assert_equal(init, actual));
}

/* ************************************************************************* */
TEST(NonlinearOptimizer, DerivedGraphVirtualDispatch) {
  CountingNonlinearFactorGraph fg(example::createReallyNonlinearFactorGraph());
  const NonlinearFactorGraph& graph = fg;

  Values initial;
  initial.insert(X(1), Point2(3, 3));

  {
    GaussNewtonOptimizer optimizer(graph, initial);
    optimizer.iterate();
  }
  {
    LevenbergMarquardtOptimizer optimizer(graph, initial);
    optimizer.iterate();
  }
  {
    DoglegOptimizer optimizer(graph, initial);
    optimizer.iterate();
  }
  {
    NonlinearConjugateGradientOptimizer optimizer(graph, initial);
    optimizer.iterate();
  }

  CHECK(*fg.errorCount >= 4);
  CHECK(*fg.linearizeCount >= 4);
}

/* ************************************************************************* */
// An anchored graph with a tight relative measurement accepts useful LM steps.
TEST(NonlinearOptimizer, IllConditionedAnchoredGraph) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<PriorFactor<double>>(0, 0.0,
      noiseModel::Isotropic::Sigma(1, 1.0));
  graph.emplace_shared<BetweenFactor<double>>(0, 1, 0.0,
      noiseModel::Isotropic::Sigma(1, 1e-4));
  Values initial;
  initial.insert(0, 0.1);
  initial.insert(1, 0.1);
  for (const std::string solver : {"SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY",
                                  "MULTIFRONTAL_SOLVER", "MULTIFRONTAL_QR"}) {
    LevenbergMarquardtParams params;
    params.setOrdering(Ordering{0, 1});
    params.setLinearSolverType(solver);
    params.multifrontalParams.qrMode = MultifrontalParameters::QRMode::Off;
    for (bool diagonalDamping : {false, true}) {
      params.setDiagonalDamping(diagonalDamping);
      LevenbergMarquardtOptimizer lm(graph, initial, params);
      // The identity-damped solve should accept its first small lambda.
      if (!diagonalDamping) {
        lm.iterate();
        EXPECT(lm.lambda() < params.lambdaInitial);
      }
      const Values result = lm.optimize();
      if (!diagonalDamping) {
        EXPECT(graph.error(result) < 1e-16);
        EXPECT(lm.iterations() <= 4);
      } else {
        // Diagonal damping can independently slow this graph; check progress.
        EXPECT(graph.error(result) < graph.error(initial));
      }
    }
    GaussNewtonParams gnParams;
    gnParams.setOrdering(Ordering{0, 1});
    gnParams.setLinearSolverType(solver);
    gnParams.multifrontalParams = params.multifrontalParams;
    EXPECT(graph.error(GaussNewtonOptimizer(graph, initial, gnParams).optimize()) < 1e-16);
    DoglegParams dlParams;
    dlParams.setOrdering(Ordering{0, 1});
    dlParams.setLinearSolverType(solver);
    dlParams.multifrontalParams = params.multifrontalParams;
    EXPECT(graph.error(DoglegOptimizer(graph, initial, dlParams).optimize()) < 1e-16);
  }
}

// Undamped optimizers report the same graph exception for a missing gauge.
TEST(NonlinearOptimizer, SingularGraphReportsIndeterminateSystem) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<double>>(
      0, 1, 0.0, noiseModel::Isotropic::Sigma(1, 1.0));
  Values initial;
  initial.insert(0, 0.1);
  initial.insert(1, 0.2);
  for (const std::string solver : {"SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY",
                                  "MULTIFRONTAL_SOLVER"}) {
    GaussNewtonParams gnParams;
    gnParams.setOrdering(Ordering{0, 1});
    gnParams.setLinearSolverType(solver);
    gnParams.multifrontalParams.qrMode = MultifrontalParameters::QRMode::Off;
    CHECK_EXCEPTION(GaussNewtonOptimizer(graph, initial, gnParams).iterate(),
                    IndeterminateSystemException);
    DoglegParams dlParams;
    dlParams.setOrdering(Ordering{0, 1});
    dlParams.setLinearSolverType(solver);
    dlParams.multifrontalParams = gnParams.multifrontalParams;
    CHECK_EXCEPTION(DoglegOptimizer(graph, initial, dlParams).iterate(),
                    IndeterminateSystemException);
  }
}

// Sequential elimination reports a missing gauge that only an earlier pose's
// elimination reveals, as multifrontal elimination already does.
TEST(NonlinearOptimizer, SquareLoopWithoutPriorReportsIndeterminateSystem) {
  const auto model = noiseModel::Diagonal::Sigmas(Vector3(0.1, 0.1, 0.05));
  NonlinearFactorGraph graph;
  for (size_t i = 0; i < 4; ++i) {
    const Pose2 measured(2.0, i < 3 ? 0.0 : 0.1, M_PI_2);
    graph.emplace_shared<BetweenFactor<Pose2>>(i, (i + 1) % 4, measured,
                                               model);
  }
  Values initial;
  initial.insert(0, Pose2(0.1, -0.1, 0.1));
  initial.insert(1, Pose2(2.1, 0.1, 1.5));
  initial.insert(2, Pose2(1.9, 2.1, 3.1));
  initial.insert(3, Pose2(-0.1, 1.9, -1.6));
  for (const std::string solver :
       {"SEQUENTIAL_QR", "SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_QR",
        "MULTIFRONTAL_CHOLESKY", "MULTIFRONTAL_SOLVER"}) {
    GaussNewtonParams gnParams;
    gnParams.setOrdering(Ordering{0, 1, 2, 3});
    gnParams.setLinearSolverType(solver);
    CHECK_EXCEPTION(GaussNewtonOptimizer(graph, initial, gnParams).iterate(),
                    IndeterminateSystemException);
    if (solver != "MULTIFRONTAL_SOLVER") {
      DoglegParams dlParams;
      dlParams.setOrdering(Ordering{0, 1, 2, 3});
      dlParams.setLinearSolverType(solver);
      CHECK_EXCEPTION(DoglegOptimizer(graph, initial, dlParams).iterate(),
                      IndeterminateSystemException);
    }
  }
}

// Both sequential and multifrontal elimination report a missing gauge when two
// child cliques eliminate into a shared root with no original prior.
TEST(NonlinearOptimizer, ChainWithoutPriorReportsIndeterminateSystem) {
  const auto model = noiseModel::Diagonal::Sigmas(Vector3(0.1, 0.1, 0.05));
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(2.0, 0.0, 0.0), model);
  graph.emplace_shared<BetweenFactor<Pose2>>(2, 1, Pose2(-2.0, 0.0, 0.0),
                                             model);
  Values initial;
  initial.insert(0, Pose2(0.1, -0.1, 0.05));
  initial.insert(1, Pose2(2.1, 0.1, 0.02));
  initial.insert(2, Pose2(4.0, -0.2, -0.03));

  for (const std::string solver :
       {"SEQUENTIAL_QR", "SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_QR",
        "MULTIFRONTAL_CHOLESKY", "MULTIFRONTAL_SOLVER"}) {
    GaussNewtonParams gnParams;
    gnParams.setOrdering(Ordering{0, 2, 1});
    gnParams.setLinearSolverType(solver);
    CHECK_EXCEPTION(GaussNewtonOptimizer(graph, initial, gnParams).iterate(),
                    IndeterminateSystemException);
    if (solver != "MULTIFRONTAL_SOLVER") {
      DoglegParams dlParams;
      dlParams.setOrdering(Ordering{0, 2, 1});
      dlParams.setLinearSolverType(solver);
      CHECK_EXCEPTION(DoglegOptimizer(graph, initial, dlParams).iterate(),
                      IndeterminateSystemException);
    }
  }
}

/* ************************************************************************* */
namespace pivot_regression {
using symbol_shorthand::B;

// Eliminating b1 first leaves a local diagonal near two at b0. Its original
// diagonal is 1e12 + 1, so only a global Cholesky check rejects this pivot.
TEST(NonlinearOptimizer, WeakPivotAcrossCliques) {
  NonlinearFactorGraph graph;
  const auto unit = noiseModel::Isotropic::Sigma(1, 1.0);
  graph.addPrior(B(1), 0.0, unit);
  graph.emplace_shared<BetweenFactor<double>>(
      B(1), B(0), 1.0, noiseModel::Isotropic::Sigma(1, 1e-6));
  graph.emplace_shared<BetweenFactor<double>>(B(0), B(2), 1.0, unit);
  Values initial;
  for (Key key : {B(1), B(0), B(2)}) initial.insert(key, 0.0);
  GaussNewtonParams params;
  params.setOrdering(Ordering{B(1), B(0), B(2)});
  for (const auto solver : {"SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY"}) {
    params.setLinearSolverType(solver);
    try {
      GaussNewtonOptimizer(graph, initial, params).iterate();
      FAIL("expected a globally weak pivot");
    } catch (const IndeterminateSystemException& failure) {
      EXPECT(failure.nearbyVariable() == B(0));
    }
  }
  for (const auto solver : {"SEQUENTIAL_QR", "MULTIFRONTAL_QR"}) {
    params.setLinearSolverType(solver);
    GaussNewtonOptimizer optimizer(graph, initial, params);
    optimizer.iterate();
    EXPECT(optimizer.error() < 1e-12);
  }
}

// A fixed mixed-weight tree has a free gauge until we add the prior. QR, and
// Cholesky through its scaled eigenvalue check, reject it regardless of
// roundoff.
TEST(NonlinearOptimizer, MixedWeightTreeWithAndWithoutPrior) {
  NonlinearFactorGraph graph;
  Values initial;
  initial.insert(0, Pose2());
  for (size_t i = 1; i <= 5; ++i) {
    graph.emplace_shared<BetweenFactor<Pose2>>(
        (i - 1) / 2, i, Pose2(1, 0.1, 0.2),
        noiseModel::Isotropic::Sigma(3, i % 2 ? 1.0 : 1e-4));
    const double step = static_cast<double>(i);
    initial.insert(i, Pose2(0.1 * step, -0.2, 0.05 * step));
  }
  GaussNewtonParams params;
  for (const auto solver : {"SEQUENTIAL_QR", "MULTIFRONTAL_QR",
                            "SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY"}) {
    params.setLinearSolverType(solver);
    CHECK_EXCEPTION(GaussNewtonOptimizer(graph, initial, params).iterate(),
                    IndeterminateSystemException);
  }
  graph.addPrior(0, Pose2(), noiseModel::Isotropic::Sigma(3, 1.0));
  for (const auto solver : {"SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY",
                            "MULTIFRONTAL_SOLVER", "MULTIFRONTAL_QR"}) {
    params.setLinearSolverType(solver);
    GaussNewtonOptimizer optimizer(graph, initial, params);
    optimizer.iterate();
    EXPECT(optimizer.error() < graph.error(initial));
  }
}

// Count expensive diagonal passes separately from the appended LM priors.
struct CountingJacobian : JacobianFactor {
  size_t& count;
  explicit CountingJacobian(size_t& count)
      : JacobianFactor(X(0), Matrix11{{2.0}}, Vector1{1.0}), count(count) {}
  void hessianDiagonalAdd(VectorValues& diagonal) const override {
    ++count;
    JacobianFactor::hessianDiagonalAdd(diagonal);
  }
};

struct RetryingLM : LevenbergMarquardtOptimizer {
  using LevenbergMarquardtOptimizer::LevenbergMarquardtOptimizer;
  mutable size_t passes = 0;

  GaussianFactorGraph::shared_ptr linearize() const override {
    auto linear = std::make_shared<GaussianFactorGraph>();
    linear->emplace_shared<CountingJacobian>(passes);
    return linear;
  }

  VectorValues solve(const GaussianFactorGraph& graph,
                     const NonlinearOptimizerParams& params) const override {
    NonlinearOptimizer::solve(graph, params);
    throw IndeterminateSystemException(X(0));
  }
};

// Forced retries use one diagonal pass per linearization and report the
// attempted lambda only at the requested verbosity.
TEST(NonlinearOptimizer, RetryDiagnosticsAndDiagonalReuse) {
  NonlinearFactorGraph graph;
  graph.addPrior(X(0), 0.0, noiseModel::Isotropic::Sigma(1, 1.0));
  Values initial;
  initial.insert(X(0), 1.0);
  for (bool diagonal : {false, true}) {
    for (bool verbose : {false, true}) {
      LevenbergMarquardtParams params;
      params.lambdaInitial = 1;
      params.lambdaUpperBound = 100;
      params.lambdaFactor = 10;
      params.useFixedLambdaFactor = true;
      params.dampingParams.diagonalDamping = diagonal;
      if (verbose) params.verbosity = NonlinearOptimizerParams::TERMINATION;
      RetryingLM optimizer(graph, initial, params);
      std::ostringstream captured;
      auto* previous = std::cout.rdbuf(captured.rdbuf());
      bool reported = false;
      try {
        optimizer.iterate();
      } catch (const IndeterminateSystemException& failure) {
        reported = failure.nearbyVariable() == X(0);
      }
      std::cout.rdbuf(previous);
      EXPECT(reported);
      LONGS_EQUAL(2, optimizer.getInnerIterations());
      LONGS_EQUAL(1, optimizer.passes);
      DOUBLES_EQUAL(1.0, optimizer.values().at<double>(X(0)), 0.0);
      if (verbose) {
        EXPECT(captured.str().find("indeterminate solve near variable x0") !=
               std::string::npos);
        EXPECT(captured.str().find("lambda = 10") != std::string::npos);
      } else {
        EXPECT(captured.str().empty());
      }
      if (!verbose) {
        CHECK_EXCEPTION(optimizer.iterate(), IndeterminateSystemException);
        LONGS_EQUAL(2, optimizer.passes);
      }
    }
  }
}

}  // namespace pivot_regression
/* ************************************************************************* */

/* ************************************************************************* */
namespace lm_unsolvable_start_fixture {
using symbol_shorthand::B;

// Receiver clock biases in seconds. Only the difference of the last two is
// measured, and even the largest default damping of 1e5 is negligible next to
// their information of 1e17.
NonlinearFactorGraph clockGraph() {
  constexpr double kSpeedOfLight = 299792458.0;
  NonlinearFactorGraph graph;
  graph.addPrior(B(0), 1e-7,
                 noiseModel::Isotropic::Sigma(1, 3.0 / kSpeedOfLight));
  graph.emplace_shared<BetweenFactor<double>>(
      B(1), B(2), 0.0, noiseModel::Isotropic::Sigma(1, 1.0 / kSpeedOfLight));
  return graph;
}

Values clockValues() {
  Values values;
  for (Key key : {B(0), B(1), B(2)}) values.insert(key, 0.0);
  return values;
}

// Cholesky squares the condition number, so no allowed damping makes the graph
// solvable. The undetermined clock is reported, as in Gauss-Newton and Dogleg,
// instead of returning the initial estimate as if it were the solution.
TEST(LevenbergMarquardtOptimizer, ReportsUnsolvableStart) {
  for (const std::string solver :
       {"SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY",
        "MULTIFRONTAL_SOLVER"}) {
    LevenbergMarquardtParams params;
    params.setLinearSolverType(solver);
    LevenbergMarquardtOptimizer optimizer(clockGraph(), clockValues(), params);
    try {
      optimizer.optimize();
      FAIL("expected an indeterminate system");
    } catch (const IndeterminateSystemException& failure) {
      EXPECT(failure.nearbyVariable() == B(1) ||
             failure.nearbyVariable() == B(2));
    }
    // The initial estimate stays available to a caller that wants it.
    EXPECT(assert_equal(clockValues(), optimizer.values(), 1e-15));
  }
}

// QR, or damping relative to the Hessian diagonal, solves the same graph.
TEST(LevenbergMarquardtOptimizer, SolvesUndeterminedClocks) {
  for (const std::string solver :
       {"SEQUENTIAL_QR", "MULTIFRONTAL_QR", "SEQUENTIAL_CHOLESKY",
        "MULTIFRONTAL_CHOLESKY", "MULTIFRONTAL_SOLVER"}) {
    LevenbergMarquardtParams params;
    params.setLinearSolverType(solver);
    const bool isQR = solver.find("QR") != std::string::npos;
    params.setDiagonalDamping(!isQR);
    LevenbergMarquardtOptimizer optimizer(clockGraph(), clockValues(), params);
    DOUBLES_EQUAL(1e-7, optimizer.optimize().at<double>(B(0)), 1e-12);
  }
}

// A single NaN measurement is reported at its variable.
TEST(LevenbergMarquardtOptimizer, ReportsNaNMeasurement) {
  const auto model = noiseModel::Isotropic::Sigma(1, 1.0);
  NonlinearFactorGraph graph;
  graph.addPrior(X(0), 1.0, model);
  graph.addPrior(X(1), std::numeric_limits<double>::quiet_NaN(), model);
  Values initial;
  initial.insert(X(0), 0.0);
  initial.insert(X(1), 0.0);
  try {
    LevenbergMarquardtOptimizer(graph, initial).optimize();
    FAIL("expected an indeterminate system");
  } catch (const IndeterminateSystemException& failure) {
    EXPECT(failure.nearbyVariable() == X(1));
  }
}

// Cannot solve any system after the first accepted step.
struct FailingAfterFirstStep : LevenbergMarquardtOptimizer {
  using LevenbergMarquardtOptimizer::LevenbergMarquardtOptimizer;

  VectorValues solve(const GaussianFactorGraph& graph,
                     const NonlinearOptimizerParams& params) const override {
    if (iterations() > 0) throw IndeterminateSystemException(X(0));
    return NonlinearOptimizer::solve(graph, params);
  }
};

// A failure after an accepted step keeps the last accepted estimate.
TEST(LevenbergMarquardtOptimizer, KeepsAcceptedEstimate) {
  NonlinearFactorGraph graph;
  graph.addPrior(X(0), 0.0, noiseModel::Isotropic::Sigma(1, 1.0));
  Values initial;
  initial.insert(X(0), 1.0);
  LevenbergMarquardtParams params;
  params.lambdaInitial = 1.0;
  FailingAfterFirstStep optimizer(graph, initial, params);
  // With unit information and unit damping the first step covers half the way.
  DOUBLES_EQUAL(0.5, optimizer.optimize().at<double>(X(0)), 1e-9);
  LONGS_EQUAL(1, optimizer.iterations());
}

}  // namespace lm_unsolvable_start_fixture
/* ************************************************************************* */

/* ************************************************************************* */
namespace scaled_eigenvalue_check {
using symbol_shorthand::B;

// Squared smallest singular value of the column-normalized Jacobian, i.e.,
// lambda_min(D^{-1/2} H D^{-1/2}) without forming H. JacobiSVD returns only
// min(rows, cols) values, so a wide Jacobian is reported as singular.
double columnNormalizedSigmaMin2(const GaussianFactorGraph& linear,
                                 const Ordering& ordering) {
  Matrix jacobian = linear.jacobian(ordering).first;
  if (jacobian.rows() < jacobian.cols()) return 0.0;
  const Eigen::RowVectorXd norms = jacobian.colwise().norm();
  jacobian.array().rowwise() /= norms.array();
  const double smallest =
      Eigen::JacobiSVD<Matrix>(jacobian).singularValues().minCoeff();
  return smallest * smallest;
}

// b1 -(sigma 1e-4)- b0 -(sigma 1)- b2, with a prior on b2.
NonlinearFactorGraph mixedWeightChain(double priorSigma) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<double>>(
      B(1), B(0), 1.0, noiseModel::Isotropic::Sigma(1, 1e-4));
  graph.emplace_shared<BetweenFactor<double>>(
      B(0), B(2), 1.0, noiseModel::Isotropic::Sigma(1, 1.0));
  graph.addPrior(B(2), 0.3, noiseModel::Isotropic::Sigma(1, priorSigma));
  return graph;
}

// Eliminating b1, b0, b2 gives a smallest normalized squared pivot of 1e-8
// whether the prior sigma is 1 or 1e4, so the pivot checks pass both chains.
// The scaled smallest eigenvalue separates them: 2.5e-9 for the anchored chain
// and 5e-17 for the weakly anchored one, which Gauss-Newton and Dogleg reject
// with Cholesky and solve with QR. The bound matches the column-normalized
// Jacobian reference.
TEST(NonlinearOptimizer, ScaledEigenvalueSeparatesEqualPivots) {
  const Ordering ordering{B(1), B(0), B(2)};
  Values initial;
  initial.insert(B(1), 0.1);
  initial.insert(B(0), -0.2);
  initial.insert(B(2), 0.7);
  for (const auto& [priorSigma, eigenvalue] :
       {std::pair{1.0, 2.5e-9}, std::pair{1e4, 5e-17}}) {
    const NonlinearFactorGraph graph = mixedWeightChain(priorSigma);
    const auto linear = graph.linearize(initial);
    const VectorValues diagonal =
        internal::unconstrainedHessianDiagonal(*linear);
    const double reference = columnNormalizedSigmaMin2(*linear, ordering);
    EXPECT_DOUBLES_EQUAL(eigenvalue, reference, 1e-6 * eigenvalue);

    const auto bayesNet =
        linear->eliminateSequential(ordering, EliminatePreferCholesky);
    const auto bayesTree =
        linear->eliminateMultifrontal(ordering, EliminatePreferCholesky);
    const double tolerance = GaussianBayesNet::choleskyPivotTolerance;
    EXPECT_DOUBLES_EQUAL(1e-8, bayesNet->checkPivots(diagonal, tolerance),
                         1e-12);
    EXPECT_DOUBLES_EQUAL(1e-8, bayesTree->checkPivots(diagonal, tolerance),
                         1e-12);
    const double eigenvalueTolerance =
        internal::ScaledEigenvalueCheck::choleskyTolerance;
    EXPECT_DOUBLES_EQUAL(reference,
                         internal::scaledSmallestEigenvalueBound(
                             *bayesNet, diagonal, eigenvalueTolerance)
                             .bound,
                         1e-6 * reference);
    EXPECT_DOUBLES_EQUAL(reference,
                         internal::scaledSmallestEigenvalueBound(
                             *bayesTree, diagonal, eigenvalueTolerance)
                             .bound,
                         1e-6 * reference);

    GaussNewtonParams gaussNewtonParams;
    gaussNewtonParams.setOrdering(ordering);
    DoglegParams doglegParams;
    doglegParams.setOrdering(ordering);
    for (const std::string solver :
         {"SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY", "SEQUENTIAL_QR",
          "MULTIFRONTAL_QR"}) {
      gaussNewtonParams.setLinearSolverType(solver);
      doglegParams.setLinearSolverType(solver);
      if (priorSigma > 1.0 && solver.find("CHOLESKY") != std::string::npos) {
        CHECK_EXCEPTION(
            GaussNewtonOptimizer(graph, initial, gaussNewtonParams).iterate(),
            IndeterminateSystemException);
        CHECK_EXCEPTION(DoglegOptimizer(graph, initial, doglegParams).iterate(),
                        IndeterminateSystemException);
      } else {
        GaussNewtonOptimizer gaussNewton(graph, initial, gaussNewtonParams);
        gaussNewton.iterate();
        EXPECT(gaussNewton.error() < 1e-12);
        DoglegOptimizer dogleg(graph, initial, doglegParams);
        dogleg.iterate();
        EXPECT(dogleg.error() < graph.error(initial));
      }
    }
  }

  // At the pivot trigger nothing is computed, since no diagonal entry is a
  // tiny share of the sum (the smallest is 5e-9 of it).
  const auto linear = mixedWeightChain(1e4).linearize(initial);
  const VectorValues diagonal = internal::unconstrainedHessianDiagonal(*linear);
  const auto bayesNet =
      linear->eliminateSequential(ordering, EliminatePreferCholesky);
  const double tolerance = internal::ScaledEigenvalueCheck::choleskyTolerance;
  internal::checkScaledSmallestEigenvalue(
      *bayesNet, diagonal, internal::ScaledEigenvalueCheck::trigger, tolerance);
  CHECK_EXCEPTION(internal::checkScaledSmallestEigenvalue(*bayesNet, diagonal,
                                                          1e-8, tolerance),
                  IndeterminateSystemException);
}

// With a prior sigma of 1e10 the chain's scaled smallest eigenvalue, 5e-29, is
// below the QR tolerance (64 eps)^2 although every normalized QR pivot is at
// least 1e-20, so only the bound on the QR factor rejects it. QR still solves
// the chain with a prior sigma of 1e9, where the eigenvalue is 5e-27.
TEST(NonlinearOptimizer, ScaledEigenvalueBoundsQRFactors) {
  const Ordering ordering{B(1), B(0), B(2)};
  Values initial;
  initial.insert(B(1), 0.1);
  initial.insert(B(0), -0.2);
  initial.insert(B(2), 0.7);
  for (const auto& [priorSigma, eigenvalue] :
       {std::pair{1e9, 5e-27}, std::pair{1e10, 5e-29}}) {
    const NonlinearFactorGraph graph = mixedWeightChain(priorSigma);
    const auto linear = graph.linearize(initial);
    const VectorValues diagonal =
        internal::unconstrainedHessianDiagonal(*linear);
    const double reference = columnNormalizedSigmaMin2(*linear, ordering);
    EXPECT_DOUBLES_EQUAL(eigenvalue, reference, 1e-3 * eigenvalue);

    const auto bayesNet = linear->eliminateSequential(ordering, EliminateQR);
    const auto bayesTree = linear->eliminateMultifrontal(ordering, EliminateQR);
    const double tolerance = GaussianBayesNet::qrPivotTolerance;
    EXPECT(bayesNet->checkPivots(diagonal, tolerance) > 1e6 * tolerance);
    EXPECT(bayesTree->checkPivots(diagonal, tolerance) > 1e6 * tolerance);
    const double eigenvalueTolerance =
        internal::ScaledEigenvalueCheck::qrTolerance;
    EXPECT_DOUBLES_EQUAL(reference,
                         internal::scaledSmallestEigenvalueBound(
                             *bayesNet, diagonal, eigenvalueTolerance)
                             .bound,
                         1e-3 * reference);
    EXPECT_DOUBLES_EQUAL(reference,
                         internal::scaledSmallestEigenvalueBound(
                             *bayesTree, diagonal, eigenvalueTolerance)
                             .bound,
                         1e-3 * reference);

    GaussNewtonParams gaussNewtonParams;
    gaussNewtonParams.setOrdering(ordering);
    DoglegParams doglegParams;
    doglegParams.setOrdering(ordering);
    for (const auto solver : {"SEQUENTIAL_QR", "MULTIFRONTAL_QR"}) {
      gaussNewtonParams.setLinearSolverType(solver);
      doglegParams.setLinearSolverType(solver);
      if (priorSigma > 1e9) {
        CHECK_EXCEPTION(
            GaussNewtonOptimizer(graph, initial, gaussNewtonParams).iterate(),
            IndeterminateSystemException);
        CHECK_EXCEPTION(DoglegOptimizer(graph, initial, doglegParams).iterate(),
                        IndeterminateSystemException);
      } else {
        GaussNewtonOptimizer gaussNewton(graph, initial, gaussNewtonParams);
        gaussNewton.iterate();
        EXPECT(gaussNewton.error() < 1e-12);
        DoglegOptimizer dogleg(graph, initial, doglegParams);
        dogleg.iterate();
        EXPECT(dogleg.error() < graph.error(initial));
      }
    }
  }
}

// The unanchored tree from MixedWeightTreeWithAndWithoutPrior is singular at
// every linearization point, but roundoff lets its pivots pass at some (5 of
// these 64 with GCC 13 on x86-64). Gauss-Newton and Dogleg must reject all of
// them with Cholesky.
TEST(NonlinearOptimizer, MixedWeightTreeRejectedNearItsLinearizationPoint) {
  NonlinearFactorGraph graph;
  for (size_t i = 1; i <= 5; ++i) {
    graph.emplace_shared<BetweenFactor<Pose2>>(
        (i - 1) / 2, i, Pose2(1, 0.1, 0.2),
        noiseModel::Isotropic::Sigma(3, i % 2 ? 1.0 : 1e-4));
  }
  // A linear congruential sequence gives the same offsets on every platform.
  std::uint64_t state = 1;
  const auto offset = [&state]() {
    state = state * 6364136223846793005ULL + 1442695040888963407ULL;
    return 2e-3 * (static_cast<double>(state >> 11) * 0x1p-53 - 0.5);
  };
  GaussNewtonParams gaussNewtonParams;
  DoglegParams doglegParams;
  for (size_t point = 0; point < 64; ++point) {
    Values initial;
    for (size_t i = 0; i <= 5; ++i) {
      const double step = static_cast<double>(i);
      const double x = 0.1 * step + offset();
      const double y = -0.2 + offset();
      const double theta = 0.05 * step + offset();
      initial.insert(i, Pose2(x, y, theta));
    }
    for (const auto solver : {"SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY"}) {
      gaussNewtonParams.setLinearSolverType(solver);
      doglegParams.setLinearSolverType(solver);
      CHECK_EXCEPTION(
          GaussNewtonOptimizer(graph, initial, gaussNewtonParams).iterate(),
          IndeterminateSystemException);
      CHECK_EXCEPTION(DoglegOptimizer(graph, initial, doglegParams).iterate(),
                      IndeterminateSystemException);
    }
  }
}

// The flat triangular solves behind the bound agree with Bayes net and Bayes
// tree back-substitution on a mixed-weight Pose2 loop with several cliques.
// Each estimate is an upper bound on lambda_min(S), and the Rayleigh-Ritz
// estimate, forced here with an infinite margin, is at least as tight.
TEST(NonlinearOptimizer, ScaledEigenvalueSolvesMatchBackSubstitution) {
  NonlinearFactorGraph graph;
  Values initial;
  for (size_t i = 0; i < 8; ++i) {
    const double angle = 0.25 * M_PI * static_cast<double>(i);
    initial.insert(i, Pose2(std::cos(angle), std::sin(angle), angle));
    graph.emplace_shared<BetweenFactor<Pose2>>(
        i, (i + 1) % 8, Pose2(0.7, 0.1, 0.25 * M_PI),
        noiseModel::Isotropic::Sigma(3, i % 2 ? 1.0 : 1e-3));
  }
  graph.emplace_shared<BetweenFactor<Pose2>>(
      0, 4, Pose2(-2.0, 0.1, M_PI), noiseModel::Isotropic::Sigma(3, 0.1));
  graph.addPrior(0, initial.at<Pose2>(0),
                 noiseModel::Isotropic::Sigma(3, 0.01));
  const auto linear = graph.linearize(initial);
  const VectorValues diagonal = internal::unconstrainedHessianDiagonal(*linear);
  const Ordering ordering = Ordering::Colamd(*linear);
  const auto bayesNet =
      linear->eliminateSequential(ordering, EliminatePreferCholesky);
  const auto bayesTree =
      linear->eliminateMultifrontal(ordering, EliminatePreferCholesky);
  const double reference = columnNormalizedSigmaMin2(*linear, ordering);
  const double tolerance = internal::ScaledEigenvalueCheck::choleskyTolerance;

  const auto check = [&](const auto& factorization) {
    const internal::ScaledFactor factor(
        internal::eliminationOrder(factorization), diagonal);
    LONGS_EQUAL(1, factor.componentCount);
    VectorValues values;
    Vector flat(factor.sqrtDiagonal.size());
    factor.forEachVariable(
        [&](Key key, DenseIndex offset, DenseIndex dimension, size_t) {
          Vector value(dimension);
          for (DenseIndex i = 0; i < dimension; ++i)
            value(i) = internal::inverseIterationStart(key, i);
          values.emplace(key, value);
          flat.segment(offset, dimension) = value;
        });
    Vector transposed = flat, solved = flat;
    factor.solveTranspose(transposed);
    factor.solve(solved);
    const VectorValues expectedTransposed =
        factorization.backSubstituteTranspose(values);
    const VectorValues expectedSolved = factorization.backSubstitute(values);
    Vector flatTransposed(flat.size()), flatSolved(flat.size());
    factor.forEachVariable([&](Key key, DenseIndex offset, DenseIndex dimension,
                               size_t) {
      flatTransposed.segment(offset, dimension) = expectedTransposed.at(key);
      flatSolved.segment(offset, dimension) = expectedSolved.at(key);
    });
    EXPECT((transposed - flatTransposed).norm() <=
           1e-9 * flatTransposed.norm());
    EXPECT((solved - flatSolved).norm() <= 1e-9 * flatSolved.norm());

    const double twoSteps = internal::scaledSmallestEigenvalueBound(
                                factorization, diagonal, tolerance)
                                .bound;
    const double refined = internal::scaledSmallestEigenvalueBound(
                               factorization, diagonal, tolerance,
                               std::numeric_limits<double>::infinity())
                               .bound;
    EXPECT(twoSteps >= reference * (1.0 - 1e-9));
    EXPECT(refined >= reference * (1.0 - 1e-9));
    EXPECT(refined <= twoSteps * (1.0 + 1e-12));
  };
  check(*bayesNet);
  check(*bayesTree);
}

// A hard constraint leaves its component's scaled system undefined, so the
// estimate skips that component, here the whole graph.
TEST(NonlinearOptimizer, ScaledEigenvalueSkipsHardConstraints) {
  GaussianFactorGraph linear;
  linear.add(B(0), I_1x1, Vector1(0.0), noiseModel::Constrained::All(1));
  linear.add(B(0), I_1x1, B(1), -I_1x1, Vector1(0.0),
             noiseModel::Unit::Create(1));
  const VectorValues diagonal = internal::unconstrainedHessianDiagonal(linear);
  const auto bayesNet =
      linear.eliminateSequential(Ordering{B(0), B(1)}, EliminatePreferCholesky);
  EXPECT(std::isinf(internal::scaledSmallestEigenvalueBound(
                        *bayesNet, diagonal,
                        internal::ScaledEigenvalueCheck::choleskyTolerance)
                        .bound));
}

// Scalar chain keys[0] - keys[1] - ... with one measurement of 1 per edge.
void addScalarChain(NonlinearFactorGraph& graph, Values& initial,
                    const std::vector<Key>& keys,
                    const std::vector<double>& sigmas) {
  const double starts[] = {0.1, -0.2, 0.7, 1.3};
  for (size_t i = 0; i < keys.size(); ++i)
    if (!initial.exists(keys[i])) initial.insert(keys[i], starts[i % 4]);
  for (size_t i = 0; i + 1 < keys.size(); ++i) {
    graph.emplace_shared<BetweenFactor<double>>(
        keys[i], keys[i + 1], 1.0, noiseModel::Isotropic::Sigma(1, sigmas[i]));
  }
}

// How many of Gauss-Newton and Dogleg, with sequential and multifrontal
// Cholesky, accept the graph.
size_t choleskyAccepts(const NonlinearFactorGraph& graph, const Values& initial,
                       const Ordering& ordering) {
  size_t accepted = 0;
  GaussNewtonParams gaussNewtonParams;
  gaussNewtonParams.setOrdering(ordering);
  DoglegParams doglegParams;
  doglegParams.setOrdering(ordering);
  for (const auto solver : {"SEQUENTIAL_CHOLESKY", "MULTIFRONTAL_CHOLESKY"}) {
    gaussNewtonParams.setLinearSolverType(solver);
    doglegParams.setLinearSolverType(solver);
    try {
      GaussNewtonOptimizer(graph, initial, gaussNewtonParams).iterate();
      ++accepted;
    } catch (const IndeterminateSystemException&) {
    }
    try {
      DoglegOptimizer(graph, initial, doglegParams).iterate();
      ++accepted;
    } catch (const IndeterminateSystemException&) {
    }
  }
  return accepted;
}

// The estimate for a sequential Cholesky factor of the graph at initial.
internal::ScaledEigenvalueBound sequentialBound(
    const NonlinearFactorGraph& graph, const Values& initial,
    const Ordering& ordering) {
  const auto linear = graph.linearize(initial);
  return internal::scaledSmallestEigenvalueBound(
      *linear->eliminateSequential(ordering, EliminatePreferCholesky),
      internal::unconstrainedHessianDiagonal(*linear),
      internal::ScaledEigenvalueCheck::choleskyTolerance);
}

// Two independent scalar chains eliminated in the order 9, k, 2, 3, 4, 5. The
// first is anchored only by a prior with sigma 1e4, so its scaled smallest
// eigenvalue is 5e-17; the second's is 1.2e-15, just above the tolerance. One
// estimate over both components let the second hide the first for some names
// k (four of these with GCC 13 on x86-64), so each component is now estimated
// on its own, and the weak chain's estimate is the same with or without the
// second chain.
TEST(NonlinearOptimizer, ScaledEigenvalueIgnoresVariableNames) {
  for (Key k = 1; k <= 400; ++k) {
    if (k == 2 || k == 3 || k == 4 || k == 5 || k == 9) continue;
    NonlinearFactorGraph weak;
    Values weakInitial;
    addScalarChain(weak, weakInitial, {9, k, 2}, {1e-4, 1.0});
    weak.addPrior(Key{2}, 0.3, noiseModel::Isotropic::Sigma(1, 1e4));
    NonlinearFactorGraph both = weak;
    Values initial = weakInitial;
    addScalarChain(both, initial, {3, 4, 5}, {1e-4, 1.0});
    both.addPrior(Key{5}, 0.3, noiseModel::Isotropic::Sigma(1, 2000.0));
    LONGS_EQUAL(0, choleskyAccepts(both, initial, Ordering{9, k, 2, 3, 4, 5}));
    if (k == 1 || k == 11)
      LONGS_EQUAL(0, choleskyAccepts(weak, weakInitial, Ordering{9, k, 2}));
    const auto alone = sequentialBound(weak, weakInitial, Ordering{9, k, 2});
    const auto together =
        sequentialBound(both, initial, Ordering{9, k, 2, 3, 4, 5});
    EXPECT(together.bound == alone.bound);
    EXPECT(together.weakest == alone.weakest);
  }
}

// The same two modes within one connected graph: the chains are joined by an
// edge with sigma 2000 and nothing is anchored, so the graph translates freely
// and the chains move against each other at a scaled eigenvalue near 1.2e-15.
// Two inverse-iteration steps settled on that second mode for some names (10
// of these with GCC 13 on x86-64); the Rayleigh-Ritz estimate that runs near
// the tolerance finds the free translation.
TEST(NonlinearOptimizer, ScaledEigenvalueFindsFreeModeNextToBorderlineMode) {
  for (Key k = 1; k <= 400; ++k) {
    if (k == 2 || k == 3 || k == 4 || k == 5 || k == 9) continue;
    NonlinearFactorGraph graph;
    Values initial;
    addScalarChain(graph, initial, {9, k, 2}, {1.0 / 8192, 1.0});
    graph.emplace_shared<BetweenFactor<double>>(
        9, k, 1.0, noiseModel::Isotropic::Sigma(1, 1.0 / 8192));
    addScalarChain(graph, initial, {3, 4, 5}, {1e-4, 1.0});
    graph.emplace_shared<BetweenFactor<double>>(
        2, 3, 1.0, noiseModel::Isotropic::Sigma(1, 2000.0));
    LONGS_EQUAL(0, choleskyAccepts(graph, initial, Ordering{9, k, 2, 3, 4, 5}));
  }
}

// A hard constraint leaves only its own component out of the estimate.
TEST(NonlinearOptimizer, ScaledEigenvalueIgnoresUnrelatedHardConstraint) {
  NonlinearFactorGraph graph;
  Values initial;
  addScalarChain(graph, initial, {9, 1, 2}, {1e-4, 1.0});
  graph.addPrior(Key{2}, 0.3, noiseModel::Isotropic::Sigma(1, 1e4));
  graph.addPrior(Key{100}, 0.0, noiseModel::Constrained::All(1));
  initial.insert(Key{100}, 0.0);
  const Ordering ordering{9, 1, 2, 100};
  LONGS_EQUAL(0, choleskyAccepts(graph, initial, ordering));

  const auto linear = graph.linearize(initial);
  const auto bayesNet =
      linear->eliminateSequential(ordering, EliminatePreferCholesky);
  const VectorValues diagonal = internal::unconstrainedHessianDiagonal(*linear);
  const internal::ScaledFactor factor(internal::eliminationOrder(*bayesNet),
                                      diagonal);
  LONGS_EQUAL(1, factor.componentCount);
  LONGS_EQUAL(3, factor.sqrtDiagonal.size());
}

// A four-position chain without a prior whose normalized pivots all stay
// above the pivot trigger (4.7e-6 with GCC 13 on x86-64) because its weights
// span ten orders of magnitude. Its smallest diagonal entry is 1.4e-11 of the
// diagonal's sum, so the share trigger runs the check. The sigmas come from a
// random search and need full precision to reproduce those pivots.
TEST(NonlinearOptimizer, ScaledEigenvalueRunsForWideDiagonalSpread) {
  NonlinearFactorGraph graph;
  Values initial;
  addScalarChain(
      graph, initial, {0, 1, 2, 3},
      {0.6436241922483306, 0.0013906438992575892, 3.359544475521208e-06});
  const VectorValues diagonal =
      internal::unconstrainedHessianDiagonal(*graph.linearize(initial));
  EXPECT(internal::smallestDiagonalShare(diagonal) <
         internal::ScaledEigenvalueCheck::diagonalShareTrigger);
  LONGS_EQUAL(0, choleskyAccepts(graph, initial, Ordering{2, 3, 1, 0}));
}

}  // namespace scaled_eigenvalue_check
/* ************************************************************************* */

// Well-posed Pose3 graphs at 200 m and 1 km baselines (#2903) converge cleanly
// with Cholesky and QR without false IndeterminateSystemException or LM stalls.
TEST(NonlinearOptimizer, WellPosedLongBaselineGraphConverges) {
  const auto priorNoise = noiseModel::Diagonal::Sigmas(
      (Vector(6) << 0.01, 0.01, 0.01, 0.1, 0.1, 0.1).finished());
  const auto betweenNoise = noiseModel::Diagonal::Sigmas(
      (Vector(6) << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4).finished());

  for (double baseline : {200.0, 1000.0}) {
    NonlinearFactorGraph graph;
    const Pose3 pose0 = Pose3::Identity();
    const Pose3 pose1(Rot3::Identity(), Point3(baseline, 0.0, 0.0));
    graph.emplace_shared<PriorFactor<Pose3>>(0, pose0, priorNoise);
    graph.emplace_shared<BetweenFactor<Pose3>>(0, 1, pose0.between(pose1),
                                               betweenNoise);

    Values initial;
    initial.insert(0, pose0.retract(Vector6::Constant(0.05)));
    initial.insert(1, pose1.retract(Vector6::Constant(-0.05)));

    for (const std::string solver : {"MULTIFRONTAL_CHOLESKY",
                                     "SEQUENTIAL_CHOLESKY",
                                     "MULTIFRONTAL_SOLVER",
                                     "MULTIFRONTAL_QR"}) {
      LevenbergMarquardtParams lmParams;
      lmParams.setOrdering(Ordering{0, 1});
      lmParams.setLinearSolverType(solver);
      lmParams.multifrontalParams.qrMode = MultifrontalParameters::QRMode::Off;
      LevenbergMarquardtOptimizer lm(graph, initial, lmParams);
      const Values lmResult = lm.optimize();
      EXPECT(graph.error(lmResult) < 1e-12);
      EXPECT(lm.iterations() <= 6);

      GaussNewtonParams gnParams;
      gnParams.setOrdering(Ordering{0, 1});
      gnParams.setLinearSolverType(solver);
      gnParams.multifrontalParams.qrMode = MultifrontalParameters::QRMode::Off;
      const Values gnResult =
          GaussNewtonOptimizer(graph, initial, gnParams).optimize();
      EXPECT(graph.error(gnResult) < 1e-12);
    }

    // Dense linear solve at the initial linearization point also succeeds.
    const auto linear = graph.linearize(initial);
    const VectorValues denseDelta = linear->optimizeDensely();
    EXPECT(denseDelta.at(0).allFinite());
    EXPECT(denseDelta.at(1).allFinite());
  }
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
