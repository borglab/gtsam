/**
 * @file    testGaussianISAM2.cpp
 * @brief   Unit tests for GaussianISAM2
 * @author  Michael Kaess
 */

#include <gtsam/nonlinear/ISAM2.h>

#include <tests/smallExample.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/sam/BearingRangeFactor.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/constrained/NonlinearEquality.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianBayesTree.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/base/debug.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/treeTraversal-inst.h>

#include <CppUnitLite/TestHarness.h>

#include <cassert>

using namespace std;
using namespace gtsam;
using std::shared_ptr;

static const SharedNoiseModel model;

//  SETDEBUG("ISAM2 update", true);
//  SETDEBUG("ISAM2 update verbose", true);
//  SETDEBUG("ISAM2 recalculate", true);

// Set up parameters
SharedDiagonal odoNoise =
    noiseModel::Diagonal::Sigmas(Vector{{0.1, 0.1, M_PI / 100.0}});
SharedDiagonal brNoise =
    noiseModel::Diagonal::Sigmas(Vector{{M_PI / 100.0, 0.1}});

ISAM2 createSlamlikeISAM2(
    Values* init_values = nullptr,
    NonlinearFactorGraph* full_graph = nullptr,
    const ISAM2Params& params = ISAM2Params(ISAM2GaussNewtonParams(0.001), 0.0,
                                            0, false, true,
                                            ISAM2Params::CHOLESKY, true,
                                            DefaultKeyFormatter, true),
    size_t maxPoses = 10) {
  // These variables will be reused and accumulate factors and values
  ISAM2 isam(params);
  Values fullinit;
  NonlinearFactorGraph fullgraph;

  // i keeps track of the time step
  size_t i = 0;

  // Add a prior at time 0 and update isam
  {
    NonlinearFactorGraph newfactors;
    newfactors.addPrior(0, Pose2(0.0, 0.0, 0.0), odoNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((0), Pose2(0.01, 0.01, 0.01));
    fullinit.insert((0), Pose2(0.01, 0.01, 0.01));

    isam.update(newfactors, init);
  }

  if(i > maxPoses)
    goto done;

  // Add odometry from time 0 to time 5
  for( ; i<5; ++i) {
    NonlinearFactorGraph newfactors;
    newfactors.emplace_shared<BetweenFactor<Pose2>>(i, i+1, Pose2(1.0, 0.0, 0.0), odoNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((i+1), Pose2(double(i+1)+0.1, -0.1, 0.01));
    fullinit.insert((i+1), Pose2(double(i+1)+0.1, -0.1, 0.01));

    isam.update(newfactors, init);

    if(i > maxPoses)
      goto done;
  }

  if(i > maxPoses)
    goto done;

  // Add odometry from time 5 to 6 and landmark measurement at time 5
  {
    NonlinearFactorGraph newfactors;
    newfactors.emplace_shared<BetweenFactor<Pose2>>(i, i+1, Pose2(1.0, 0.0, 0.0), odoNoise);
    newfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(i, 100, Rot2::fromAngle(M_PI/4.0), 5.0, brNoise);
    newfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(i, 101, Rot2::fromAngle(-M_PI/4.0), 5.0, brNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((i+1), Pose2(1.01, 0.01, 0.01));
    init.insert(100, Point2(5.0/sqrt(2.0), 5.0/sqrt(2.0)));
    init.insert(101, Point2(5.0/sqrt(2.0), -5.0/sqrt(2.0)));
    fullinit.insert((i+1), Pose2(1.01, 0.01, 0.01));
    fullinit.insert(100, Point2(5.0/sqrt(2.0), 5.0/sqrt(2.0)));
    fullinit.insert(101, Point2(5.0/sqrt(2.0), -5.0/sqrt(2.0)));

    isam.update(newfactors, init);
    ++ i;
  }

  if(i > maxPoses)
    goto done;

  // Add odometry from time 6 to time 10
  for( ; i<10; ++i) {
    NonlinearFactorGraph newfactors;
    newfactors.emplace_shared<BetweenFactor<Pose2>>(i, i+1, Pose2(1.0, 0.0, 0.0), odoNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((i+1), Pose2(double(i+1)+0.1, -0.1, 0.01));
    fullinit.insert((i+1), Pose2(double(i+1)+0.1, -0.1, 0.01));

    isam.update(newfactors, init);

    if(i > maxPoses)
      goto done;
  }

  if(i > maxPoses)
    goto done;

  // Add odometry from time 10 to 11 and landmark measurement at time 10
  {
    NonlinearFactorGraph newfactors;
    newfactors.emplace_shared<BetweenFactor<Pose2>>(i, i+1, Pose2(1.0, 0.0, 0.0), odoNoise);
    newfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(i, 100, Rot2::fromAngle(M_PI/4.0 + M_PI/16.0), 4.5, brNoise);
    newfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(i, 101, Rot2::fromAngle(-M_PI/4.0 + M_PI/16.0), 4.5, brNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((i+1), Pose2(6.9, 0.1, 0.01));
    fullinit.insert((i+1), Pose2(6.9, 0.1, 0.01));

    isam.update(newfactors, init);
    ++ i;
  }

done:

  if (full_graph)
    *full_graph = fullgraph;

  if (init_values)
    *init_values = fullinit;

  return isam;
}

/* ************************************************************************* */
//TEST(ISAM2, CheckRelinearization) {
//
//  typedef GaussianISAM2<Values>::Impl Impl;
//
//  // Create values where indices 1 and 3 are above the threshold of 0.1
//  VectorValues values;
//  values.reserve(4, 10);
//  values.push_back_preallocated(Vector2(0.09, 0.09));
//  values.push_back_preallocated(Vector3(0.11, 0.11, 0.09));
//  values.push_back_preallocated(Vector3(0.09, 0.09, 0.09));
//  values.push_back_preallocated(Vector2(0.11, 0.11));
//
//  // Create a permutation
//  Permutation permutation(4);
//  permutation[0] = 2;
//  permutation[1] = 0;
//  permutation[2] = 1;
//  permutation[3] = 3;
//
//  Permuted<VectorValues> permuted(permutation, values);
//
//  // After permutation, the indices above the threshold are 2 and 2
//  KeySet expected;
//  expected.insert(2);
//  expected.insert(3);
//
//  // Indices checked by CheckRelinearization
//  KeySet actual = Impl::CheckRelinearization(permuted, 0.1);
//
//  EXPECT(assert_equal(expected, actual));
//}

/* ************************************************************************* */
struct ConsistencyVisitor
{
  bool consistent;
  const ISAM2& isam;
  ConsistencyVisitor(const ISAM2& isam) :
    consistent(true), isam(isam) {}
  int operator()(const ISAM2::sharedClique& node, int& parentData)
  {
    if(find(isam.roots().begin(), isam.roots().end(), node) == isam.roots().end())
    {
      if(node->parent_.expired())
        consistent = false;
      if(find(node->parent()->children.begin(), node->parent()->children.end(), node) == node->parent()->children.end())
        consistent = false;
    }
    for(Key j: node->conditional()->frontals())
    {
      if(isam.nodes().at(j).get() != node.get())
        consistent = false;
    }
    return 0;
  }
};

/* ************************************************************************* */
bool isam_check(const NonlinearFactorGraph& fullgraph, const Values& fullinit, const ISAM2& isam, Test& test, TestResult& result) {

  TestResult& result_ = result;
  const string name_ = test.getName();

  Values actual = isam.calculateEstimate();
  Values expected = fullinit.retract(fullgraph.linearize(fullinit)->optimize());

  bool isamEqual = assert_equal(expected, actual);

  // Check information
  GaussianFactorGraph isamGraph(isam);
  isamGraph.push_back(isam.roots().front()->cachedFactor_);
  Matrix expectedHessian = fullgraph.linearize(isam.getLinearizationPoint())->augmentedHessian();
  Matrix actualHessian = isamGraph.augmentedHessian();
  expectedHessian.bottomRightCorner(1,1) = actualHessian.bottomRightCorner(1,1);
  bool isamTreeEqual = assert_equal(expectedHessian, actualHessian);

  // Check consistency
  ConsistencyVisitor visitor(isam);
  int data; // Unused
  treeTraversal::DepthFirstForest(isam, data, visitor);
  bool consistent = visitor.consistent;

  // The following two checks make sure that the cached gradients are maintained and used correctly

  // Check gradient at each node
  bool nodeGradientsOk = true;
  for (const auto& [key, clique] : isam.nodes()) {
    // Compute expected gradient
    GaussianFactorGraph jfg;
    jfg.push_back(clique->conditional());
    VectorValues expectedGradient = jfg.gradientAtZero();
    // Compare with actual gradients
    DenseIndex variablePosition = 0;
    for(GaussianConditional::const_iterator jit = clique->conditional()->begin(); jit != clique->conditional()->end(); ++jit) {
      const DenseIndex dim = clique->conditional()->getDim(jit);
      Vector actual = clique->gradientContribution().segment(variablePosition, dim);
      bool gradOk = assert_equal(expectedGradient[*jit], actual);
      EXPECT(gradOk);
      nodeGradientsOk = nodeGradientsOk && gradOk;
      variablePosition += dim;
    }
    bool dimOk = clique->gradientContribution().rows() == variablePosition;
    EXPECT(dimOk);
    nodeGradientsOk = nodeGradientsOk && dimOk;
  }

  // Check gradient
  VectorValues expectedGradient = GaussianFactorGraph(isam).gradientAtZero();
  VectorValues expectedGradient2 = GaussianFactorGraph(isam).gradient(VectorValues::Zero(expectedGradient));
  VectorValues actualGradient = isam.gradientAtZero();
  bool expectedGradOk = assert_equal(expectedGradient2, expectedGradient);
  EXPECT(expectedGradOk);
  bool totalGradOk = assert_equal(expectedGradient, actualGradient);
  EXPECT(totalGradOk);

  return nodeGradientsOk && expectedGradOk && totalGradOk && isamEqual && isamTreeEqual && consistent;
}

/* ************************************************************************* */
TEST(ISAM2, simple)
{
  for(size_t i = 0; i < 10; ++i) {
    // These variables will be reused and accumulate factors and values
    Values fullinit;
    NonlinearFactorGraph fullgraph;
    ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph, ISAM2Params(ISAM2GaussNewtonParams(0.001), 0.0, 0, false), i);

    // Compare solutions
    EXPECT(isam_check(fullgraph, fullinit, isam, *this, result_));
  }
}

/* ************************************************************************* */
TEST(ISAM2, slamlike_solution_gaussnewton)
{
  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph, ISAM2Params(ISAM2GaussNewtonParams(0.001), 0.0, 0, false));

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

/* ************************************************************************* */
TEST(ISAM2, slamlike_solution_dogleg)
{
  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph, ISAM2Params(ISAM2DoglegParams(1.0), 0.0, 0, false));

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

/* ************************************************************************* */
TEST(ISAM2, SlamlikeSolutionDoglegLineSearch) {
  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(
      &fullinit, &fullgraph,
      ISAM2Params(ISAM2DoglegLineSearchParams(0.1, 1.0, 3, 1e-4, false, 1e-3),
                  0.0, 0, false));

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

/* ************************************************************************* */
TEST(ISAM2, slamlike_solution_gaussnewton_qr)
{
  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph, ISAM2Params(ISAM2GaussNewtonParams(0.001), 0.0, 0, false, false, ISAM2Params::QR));

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

/* ************************************************************************* */
TEST(ISAM2, slamlike_solution_dogleg_qr)
{
  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph, ISAM2Params(ISAM2DoglegParams(1.0), 0.0, 0, false, false, ISAM2Params::QR));

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

/* ************************************************************************* */
TEST(ISAM2, SlamlikeSolutionDoglegLineSearchQr) {
  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(
      &fullinit, &fullgraph,
      ISAM2Params(ISAM2DoglegLineSearchParams(0.1, 10.0, 3, 1e-4, false, 1e-3),
                  0.0, 0, false, false, ISAM2Params::QR));

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

/* ************************************************************************* */
// Initial values that already satisfy the factors give a zero Gauss-Newton
// step. That is a valid state, not a bad line-search configuration:
// calculateEstimate() must return the values rather than throw.
TEST(ISAM2, DoglegLineSearchZeroGaussNewtonStep) {
  NonlinearFactorGraph graph;
  graph.addPrior(0, Pose2(1.0, 2.0, 0.3), noiseModel::Isotropic::Sigma(3, 0.1));
  Values initial;
  initial.insert(0, Pose2(1.0, 2.0, 0.3));  // exact

  ISAM2 isam(ISAM2Params{ISAM2DoglegLineSearchParams{}});
  isam.update(graph, initial);
  // Threw "Would cause infinite search" before the fix; the test harness
  // reports an uncaught exception as a failure.
  Values estimate = isam.calculateEstimate();
  EXPECT(assert_equal(initial, estimate));

  // A later update that is also already consistent must not throw either.
  NonlinearFactorGraph odometry;
  odometry.emplace_shared<BetweenFactor<Pose2>>(
      0, 1, Pose2(1.0, 0.0, 0.0), noiseModel::Isotropic::Sigma(3, 0.1));
  Values next;
  next.insert(1, Pose2(1.0, 2.0, 0.3).compose(Pose2(1.0, 0.0, 0.0)));
  isam.update(odometry, next);
  estimate = isam.calculateEstimate();
  EXPECT(assert_equal(next.at<Pose2>(1), estimate.at<Pose2>(1)));
}

/* ************************************************************************* */
TEST(ISAM2, clone) {

  ISAM2 clone1;

  {
    ISAM2 isam = createSlamlikeISAM2();
    clone1 = isam;

    ISAM2 clone2(isam);

    // Modify original isam
    NonlinearFactorGraph factors;
    factors.emplace_shared<BetweenFactor<Pose2>>(0, 10,
        isam.calculateEstimate<Pose2>(0).between(isam.calculateEstimate<Pose2>(10)), noiseModel::Unit::Create(3));
    isam.update(factors);

    CHECK(assert_equal(createSlamlikeISAM2(), clone2));
  }

  // This is to (perhaps unsuccessfully) try to corrupt unallocated memory referenced
  // if the references in the iSAM2 copy point to the old instance which deleted at
  // the end of the {...} section above.
  ISAM2 temp = createSlamlikeISAM2();

  CHECK(assert_equal(createSlamlikeISAM2(), clone1));
  CHECK(assert_equal(clone1, temp));

  // Check clone empty
  ISAM2 isam;
  clone1 = isam;
  CHECK(assert_equal(ISAM2(), clone1));
}

/* ************************************************************************* */
TEST(ISAM2, removeFactors)
{
  // This test builds a graph in the same way as the "slamlike" test above, but
  // then removes the 2nd-to-last landmark measurement

  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph, ISAM2Params(ISAM2GaussNewtonParams(0.001), 0.0, 0, false));

  // Remove the 2nd measurement on landmark 0 (Key 100)
  FactorIndices toRemove;
  toRemove.push_back(12);
  isam.update(NonlinearFactorGraph(), Values(), toRemove);

  // Remove the factor from the full system
  fullgraph.remove(12);

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

/* ************************************************************************* */
TEST(ISAM2, removeVariables)
{
  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph, ISAM2Params(ISAM2GaussNewtonParams(0.001), 0.0, 0, false));

  // Remove the measurement on landmark 0 (Key 100)
  FactorIndices toRemove;
  toRemove.push_back(7);
  toRemove.push_back(14);
  isam.update(NonlinearFactorGraph(), Values(), toRemove);

  // Remove the factors and variable from the full system
  fullgraph.remove(7);
  fullgraph.remove(14);
  fullinit.erase(100);

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

/* ************************************************************************* */
TEST(ISAM2, swapFactors)
{
  // This test builds a graph in the same way as the "slamlike" test above, but
  // then swaps the 2nd-to-last landmark measurement with a different one

  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph);

  // Remove the measurement on landmark 0 and replace with a different one
  {
    size_t swap_idx = isam.getFactorsUnsafe().size()-2;
    FactorIndices toRemove;
    toRemove.push_back(swap_idx);
    fullgraph.remove(swap_idx);

    NonlinearFactorGraph swapfactors;
//    swapfactors += BearingRange<Pose2,Point2>(10, 100, Rot2::fromAngle(M_PI/4.0 + M_PI/16.0), 4.5, brNoise; // original factor
    swapfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(10, 100, Rot2::fromAngle(M_PI/4.0 + M_PI/16.0), 5.0, brNoise);
    fullgraph.push_back(swapfactors);
    isam.update(swapfactors, Values(), toRemove);
  }

  // Compare solutions
  EXPECT(assert_equal(fullgraph, NonlinearFactorGraph(isam.getFactorsUnsafe())));
  EXPECT(isam_check(fullgraph, fullinit, isam, *this, result_));

  // Check gradient at each node
  for (const auto& [key, clique]: isam.nodes()) {
    // Compute expected gradient
    GaussianFactorGraph jfg;
    jfg.push_back(clique->conditional());
    VectorValues expectedGradient = jfg.gradientAtZero();
    // Compare with actual gradients
    DenseIndex variablePosition = 0;
    for(GaussianConditional::const_iterator jit = clique->conditional()->begin(); jit != clique->conditional()->end(); ++jit) {
      const DenseIndex dim = clique->conditional()->getDim(jit);
      Vector actual = clique->gradientContribution().segment(variablePosition, dim);
      EXPECT(assert_equal(expectedGradient[*jit], actual));
      variablePosition += dim;
    }
    EXPECT_LONGS_EQUAL((long)clique->gradientContribution().rows(), (long)variablePosition);
  }

  // Check gradient
  VectorValues expectedGradient = GaussianFactorGraph(isam).gradientAtZero();
  VectorValues expectedGradient2 = GaussianFactorGraph(isam).gradient(VectorValues::Zero(expectedGradient));
  VectorValues actualGradient = isam.gradientAtZero();
  EXPECT(assert_equal(expectedGradient2, expectedGradient));
  EXPECT(assert_equal(expectedGradient, actualGradient));
}

/* ************************************************************************* */
TEST(ISAM2, constrained_ordering)
{
  // These variables will be reused and accumulate factors and values
  ISAM2 isam(ISAM2Params(ISAM2GaussNewtonParams(0.001), 0.0, 0, false));
  Values fullinit;
  NonlinearFactorGraph fullgraph;

  // We will constrain x3 and x4 to the end
  FastMap<Key, int> constrained;
  constrained.insert(make_pair((3), 1));
  constrained.insert(make_pair((4), 2));

  // i keeps track of the time step
  size_t i = 0;

  // Add a prior at time 0 and update isam
  {
    NonlinearFactorGraph newfactors;
    newfactors.addPrior(0, Pose2(0.0, 0.0, 0.0), odoNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((0), Pose2(0.01, 0.01, 0.01));
    fullinit.insert((0), Pose2(0.01, 0.01, 0.01));

    isam.update(newfactors, init);
  }

  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));

  // Add odometry from time 0 to time 5
  for( ; i<5; ++i) {
    NonlinearFactorGraph newfactors;
    newfactors.emplace_shared<BetweenFactor<Pose2>>(i, i+1, Pose2(1.0, 0.0, 0.0), odoNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((i+1), Pose2(double(i+1)+0.1, -0.1, 0.01));
    fullinit.insert((i+1), Pose2(double(i+1)+0.1, -0.1, 0.01));

    if(i >= 3)
      isam.update(newfactors, init, FactorIndices(), constrained);
    else
      isam.update(newfactors, init);
  }

  // Add odometry from time 5 to 6 and landmark measurement at time 5
  {
    NonlinearFactorGraph newfactors;
    newfactors.emplace_shared<BetweenFactor<Pose2>>(i, i+1, Pose2(1.0, 0.0, 0.0), odoNoise);
    newfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(i, 100, Rot2::fromAngle(M_PI/4.0), 5.0, brNoise);
    newfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(i, 101, Rot2::fromAngle(-M_PI/4.0), 5.0, brNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((i+1), Pose2(1.01, 0.01, 0.01));
    init.insert(100, Point2(5.0/sqrt(2.0), 5.0/sqrt(2.0)));
    init.insert(101, Point2(5.0/sqrt(2.0), -5.0/sqrt(2.0)));
    fullinit.insert((i+1), Pose2(1.01, 0.01, 0.01));
    fullinit.insert(100, Point2(5.0/sqrt(2.0), 5.0/sqrt(2.0)));
    fullinit.insert(101, Point2(5.0/sqrt(2.0), -5.0/sqrt(2.0)));

    isam.update(newfactors, init, FactorIndices(), constrained);
    ++ i;
  }

  // Add odometry from time 6 to time 10
  for( ; i<10; ++i) {
    NonlinearFactorGraph newfactors;
    newfactors.emplace_shared<BetweenFactor<Pose2>>(i, i+1, Pose2(1.0, 0.0, 0.0), odoNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((i+1), Pose2(double(i+1)+0.1, -0.1, 0.01));
    fullinit.insert((i+1), Pose2(double(i+1)+0.1, -0.1, 0.01));

    isam.update(newfactors, init, FactorIndices(), constrained);
  }

  // Add odometry from time 10 to 11 and landmark measurement at time 10
  {
    NonlinearFactorGraph newfactors;
    newfactors.emplace_shared<BetweenFactor<Pose2>>(i, i+1, Pose2(1.0, 0.0, 0.0), odoNoise);
    newfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(i, 100, Rot2::fromAngle(M_PI/4.0 + M_PI/16.0), 4.5, brNoise);
    newfactors.emplace_shared<BearingRangeFactor<Pose2, Point2>>(i, 101, Rot2::fromAngle(-M_PI/4.0 + M_PI/16.0), 4.5, brNoise);
    fullgraph.push_back(newfactors);

    Values init;
    init.insert((i+1), Pose2(6.9, 0.1, 0.01));
    fullinit.insert((i+1), Pose2(6.9, 0.1, 0.01));

    isam.update(newfactors, init, FactorIndices(), constrained);
    ++ i;
  }

  // Compare solutions
  EXPECT(isam_check(fullgraph, fullinit, isam, *this, result_));

  // Check gradient at each node
  for (const auto& [key, clique]: isam.nodes()) {
    // Compute expected gradient
    GaussianFactorGraph jfg;
    jfg.push_back(clique->conditional());
    VectorValues expectedGradient = jfg.gradientAtZero();
    // Compare with actual gradients
    DenseIndex variablePosition = 0;
    for(GaussianConditional::const_iterator jit = clique->conditional()->begin(); jit != clique->conditional()->end(); ++jit) {
      const DenseIndex dim = clique->conditional()->getDim(jit);
      Vector actual = clique->gradientContribution().segment(variablePosition, dim);
      EXPECT(assert_equal(expectedGradient[*jit], actual));
      variablePosition += dim;
    }
    LONGS_EQUAL((long)clique->gradientContribution().rows(), (long)variablePosition);
  }

  // Check gradient
  VectorValues expectedGradient = GaussianFactorGraph(isam).gradientAtZero();
  VectorValues expectedGradient2 = GaussianFactorGraph(isam).gradient(VectorValues::Zero(expectedGradient));
  VectorValues actualGradient = isam.gradientAtZero();
  EXPECT(assert_equal(expectedGradient2, expectedGradient));
  EXPECT(assert_equal(expectedGradient, actualGradient));
}

/* ************************************************************************* */
// ISAM2 keeps only the affected keys of the constraint groups, so groups
// consecutive from 0 can leave a few variables with high group indices.
TEST(ISAM2, constrained_ordering_partial_update) {
  const auto noise = noiseModel::Isotropic::Sigma(3, 0.1);
  const size_t n = 6;
  NonlinearFactorGraph graph;
  Values values;
  FastMap<Key, int> groups;
  graph.addPrior(0, Pose2(), noise);
  values.insert(0, Pose2());
  groups[0] = 0;
  for (size_t i = 1; i < n; ++i) {
    graph.emplace_shared<BetweenFactor<Pose2>>(i - 1, i, Pose2(1, 0, 0),
                                               noise);
    values.insert(i, Pose2(static_cast<double>(i), 0, 0));
    groups[i] = static_cast<int>(i);
  }
  ISAM2 isam;
  isam.update(graph, values, FactorIndices(), groups);

  // A new factor on the last two variables only affects their cliques.
  NonlinearFactorGraph newFactors;
  newFactors.emplace_shared<BetweenFactor<Pose2>>(n - 2, n - 1, Pose2(1, 0, 0),
                                                  noise);
  isam.update(newFactors, Values(), FactorIndices(), groups);

  EXPECT(assert_equal(Pose2(n - 1.0, 0, 0),
                      isam.calculateEstimate<Pose2>(n - 1), 1e-9));
}

/* ************************************************************************* */
TEST(ISAM2, slamlike_solution_partial_relinearization_check)
{
  // These variables will be reused and accumulate factors and values
  Values fullinit;
  NonlinearFactorGraph fullgraph;
  ISAM2Params params(ISAM2GaussNewtonParams(0.001), 0.0, 0, false);
  params.enablePartialRelinearizationCheck = true;
  ISAM2 isam = createSlamlikeISAM2(&fullinit, &fullgraph, params);

  // Compare solutions
  CHECK(isam_check(fullgraph, fullinit, isam, *this, result_));
}

namespace {
  bool checkMarginalizeLeaves(ISAM2& isam, const FastList<Key>& leafKeys) {
    Matrix expectedAugmentedHessian, expected3AugmentedHessian;
    KeyVector toKeep;
    for (const auto& [key, clique]: isam.getDelta()) {
      if(find(leafKeys.begin(), leafKeys.end(), key) == leafKeys.end()) {
        toKeep.push_back(key);
      }
    }

    // Calculate expected marginal from iSAM2 tree
    expectedAugmentedHessian = GaussianFactorGraph(isam).marginal(toKeep, EliminateQR)->augmentedHessian();

    // Calculate expected marginal from cached linear factors
    //assert(isam.params().cacheLinearizedFactors);
    //Matrix expected2AugmentedHessian = isam.linearFactors_.marginal(toKeep, EliminateQR)->augmentedHessian();

    // Calculate expected marginal from original nonlinear factors
    expected3AugmentedHessian = isam.getFactorsUnsafe().linearize(isam.getLinearizationPoint())
      ->marginal(toKeep, EliminateQR)->augmentedHessian();

    // Do marginalization
    isam.marginalizeLeaves(leafKeys);

    // Check
    GaussianFactorGraph actualMarginalGraph(isam);
    Matrix actualAugmentedHessian = actualMarginalGraph.augmentedHessian();
    //Matrix actual2AugmentedHessian = linearFactors_.augmentedHessian();
    Matrix actual3AugmentedHessian = isam.getFactorsUnsafe().linearize(
      isam.getLinearizationPoint())->augmentedHessian();
    assert(actualAugmentedHessian.allFinite());

    // Check full marginalization
    //cout << "treeEqual" << endl;
    bool treeEqual = assert_equal(expectedAugmentedHessian, actualAugmentedHessian, 1e-6);
    //actualAugmentedHessian.bottomRightCorner(1,1) = expected2AugmentedHessian.bottomRightCorner(1,1); bool linEqual = assert_equal(expected2AugmentedHessian, actualAugmentedHessian, 1e-6);
    //cout << "nonlinEqual" << endl;
    actualAugmentedHessian.bottomRightCorner(1,1) = expected3AugmentedHessian.bottomRightCorner(1,1); bool nonlinEqual = assert_equal(expected3AugmentedHessian, actualAugmentedHessian, 1e-6);
    //bool linCorrect = assert_equal(expected3AugmentedHessian, expected2AugmentedHessian, 1e-6);
    //actual2AugmentedHessian.bottomRightCorner(1,1) = expected3AugmentedHessian.bottomRightCorner(1,1); bool afterLinCorrect = assert_equal(expected3AugmentedHessian, actual2AugmentedHessian, 1e-6);
    //cout << "nonlinCorrect" << endl;
    bool afterNonlinCorrect = assert_equal(expected3AugmentedHessian, actual3AugmentedHessian, 1e-6);

    bool ok = treeEqual && /*linEqual &&*/ nonlinEqual && /*linCorrect &&*/ /*afterLinCorrect &&*/ afterNonlinCorrect;
    return ok;
  }

  std::optional<FastMap<Key, int>> createOrderingConstraints(const ISAM2& isam, const KeyVector& newKeys, const KeySet& marginalizableKeys)
  {
    if (marginalizableKeys.empty()) {
      return {};
    } else {
      FastMap<Key, int> constrainedKeys = FastMap<Key, int>();
      // Generate ordering constraints so that the marginalizable variables will be eliminated first
      // Set all existing and new variables to Group1
      for (const auto& key_val : isam.getDelta()) {
        constrainedKeys.emplace(key_val.first, 1);
      }
      for (const auto& key : newKeys) {
        constrainedKeys.emplace(key, 1);
      }
      // And then re-assign the marginalizable variables to Group0 so that they'll all be leaf nodes
      for (const auto& key : marginalizableKeys) {
        constrainedKeys.at(key) = 0;
      }
      return constrainedKeys;
    }
  }

  void markAffectedKeys(const Key& key, const ISAM2Clique::shared_ptr& rootClique, KeyList& additionalKeys)
  {
    std::stack<ISAM2Clique::shared_ptr> frontier;
    frontier.push(rootClique);
    // Basic DFS to find additional keys
    while (!frontier.empty()) {
      // Get the top of the stack
      const ISAM2Clique::shared_ptr clique = frontier.top();
      frontier.pop();
      // Check if we have more keys and children to add
      if (std::find(clique->conditional()->beginParents(), clique->conditional()->endParents(), key) !=
          clique->conditional()->endParents()) {
        for (Key i : clique->conditional()->frontals()) {
          additionalKeys.push_back(i);
        }
        for (const ISAM2Clique::shared_ptr& child : clique->children) {
          frontier.push(child);
        }
      }
    }
  }

  bool updateAndMarginalize(const NonlinearFactorGraph& newFactors, const Values& newValues, const KeySet& marginalizableKeys, ISAM2& isam)
  {
    // Force ISAM2 to put marginalizable variables at the beginning
    auto orderingConstraints = createOrderingConstraints(isam, newValues.keys(), marginalizableKeys);

    // Mark additional keys between the marginalized keys and the leaves
    KeyList markedKeys;
    for (Key key : marginalizableKeys) {
      markedKeys.push_back(key);
      ISAM2Clique::shared_ptr clique = isam[key];
      for (const ISAM2Clique::shared_ptr& child : clique->children) {
        markAffectedKeys(key, child, markedKeys);
      }
    }

    // Update
    isam.update(newFactors, newValues, FactorIndices{}, orderingConstraints, {}, markedKeys);

    if (!marginalizableKeys.empty()) {
      FastList<Key> leafKeys(marginalizableKeys.begin(), marginalizableKeys.end());
      return checkMarginalizeLeaves(isam, leafKeys);
    }
    else {
      return true;
    }
  }
}

/* ************************************************************************* */
namespace wildfire {

// A chain of six numbers that should all be equal, with a prior on the last one
ISAM2 createChain() {
  ISAM2Params params;
  params.enableRelinearization = false;
  ISAM2 isam(params);
  NonlinearFactorGraph graph;
  Values values;
  for (int i = 0; i < 6; ++i) {
    values.insert(i, 0.0);
    if (i > 0) {
      graph.emplace_shared<BetweenFactor<double>>(
          i - 1, i, 0.0, noiseModel::Isotropic::Sigma(1, 0.01));
    }
  }
  graph.addPrior(5, 0.0, noiseModel::Unit::Create(1));
  isam.update(graph, values);
  return isam;
}

// Changes below the wildfire threshold add up until they reach all variables.
TEST(ISAM2, SmallChangesAddUp) {
  ISAM2 isam = createChain();
  // Each update raises the mean by 0.0008. The default threshold is 0.001.
  for (int k = 1; k < 20; ++k) {
    NonlinearFactorGraph graph;
    graph.addPrior(5, 0.0016 * k, noiseModel::Unit::Create(1));
    isam.update(graph);
    const Values estimate = isam.calculateEstimate();
    for (int i = 0; i < 6; ++i)
      EXPECT_DOUBLES_EQUAL(0.0008 * k, estimate.at<double>(i), 0.001);
  }
}

// All variables also follow an estimate that returns after a full solve.
TEST(ISAM2, ReturnAfterFullSolve) {
  ISAM2 isam = createChain();
  isam.calculateEstimate();
  NonlinearFactorGraph graph;
  graph.addPrior(5, 1.0, noiseModel::Isotropic::Sigma(1, 1e-3));
  const auto added = isam.update(graph);
  const Values moved = isam.calculateBestEstimate();
  isam.update({}, {}, added.newFactorsIndices);
  const Values returned = isam.calculateEstimate();
  for (int i = 0; i < 6; ++i) {
    EXPECT_DOUBLES_EQUAL(1.0, moved.at<double>(i), 1e-4);
    EXPECT_DOUBLES_EQUAL(0.0, returned.at<double>(i), 0.001);
  }
}

// So does a clique that has lost a variable by marginalization.
TEST(ISAM2, WildfireAfterMarginalization) {
  ISAM2 isam;
  NonlinearFactorGraph graph, moved;
  Values values;
  FastMap<Key, int> order;
  for (int i = 0; i < 10; ++i) {
    values.insert(i, 0.0);
    graph.addPrior(i, 0.0, noiseModel::Unit::Create(1));
    order[i] = i;
  }
  // 0 and 1 are in one clique below 2 and 3. The others stay on their own, so
  // that an update of 3 is not a batch update.
  for (const auto& keys : {KeyVector{0, 1}, KeyVector{0, 2}, KeyVector{1, 2},
                           KeyVector{2, 3}}) {
    graph.emplace_shared<BetweenFactor<double>>(
        keys[0], keys[1], 0.0, noiseModel::Isotropic::Sigma(1, 1e-4));
  }
  isam.update(graph, values, {}, order);
  isam.calculateEstimate();
  EXPECT(isam[0] == isam[1]);
  EXPECT(isam[1] != isam[2]);
  isam.marginalizeLeaves({0});
  moved.addPrior(3, 1.0, noiseModel::Isotropic::Sigma(1, 1e-3));
  isam.update(moved);
  EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(1), 0.001);
}

// One change makes 0 solve again, while another one is still below the threshold.
// When that one reverses, 0 must not be left behind.
TEST(ISAM2, ReversalOfASmallChange) {
  const auto noise = [](double sigma) {
    return noiseModel::Isotropic::Sigma(1, sigma);
  };
  for (const int steps : {1, 2, 3}) {
    // 0 follows 2 and depends on 1 as well. 1 follows 3, and 2 follows 4.
    ISAM2 isam;
    NonlinearFactorGraph graph;
    Values values;
    FastMap<Key, int> order;
    for (int i = 0; i < 10; ++i) {
      values.insert(i, 0.0);
      graph.addPrior(i, 0.0, noise(1));
      order[i] = i;
    }
    for (const int i : {0, 1, 2})
      graph.emplace_shared<BetweenFactor<double>>(i, i + 2, 0.0, noise(1e-3));
    for (const int i : {0, 1, 2, 3, 4})
      graph.emplace_shared<BetweenFactor<double>>(i, i + 1, 0.0, noise(1));
    graph.emplace_shared<BetweenFactor<double>>(3, 5, 0.0, noise(1));
    isam.update(graph, values, {}, order);
    isam.calculateEstimate();

    // 3 moves once, above the threshold of 0.001. 4 moves by 0.0009, and then
    // to the other side in one or more steps.
    FactorIndices last;
    for (int step = 0; step <= steps; ++step) {
      NonlinearFactorGraph moved;
      moved.addPrior(3, 0.003, noise(1e-5));
      moved.addPrior(4, 0.0009 - 0.0018 * step / steps, noise(1e-5));
      last = isam.update(moved, Values(), last).newFactorsIndices;
      isam.calculateEstimate();
    }
    const double estimate = isam.calculateEstimate<double>(0);
    const Values exact = isam.calculateBestEstimate();
    EXPECT_DOUBLES_EQUAL(-0.0009, exact.at<double>(0), 1e-6);
    EXPECT_DOUBLES_EQUAL(exact.at<double>(0), estimate, 0.001);
  }
}

}  // namespace wildfire
/* ************************************************************************* */
TEST(ISAM2, marginalizeLeaves1) {
  ISAM2 isam;
  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, model);

  factors.emplace_shared<BetweenFactor<double>>(0, 1, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(1, 2, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(0, 2, 0.0, model);

  Values values;
  values.insert(0, 0.0);
  values.insert(1, 0.0);
  values.insert(2, 0.0);

  FastMap<Key, int> constrainedKeys;
  constrainedKeys.insert(make_pair(0, 0));
  constrainedKeys.insert(make_pair(1, 1));
  constrainedKeys.insert(make_pair(2, 2));

  isam.update(factors, values, FactorIndices(), constrainedKeys);

  FastList<Key> leafKeys {0};
  EXPECT(checkMarginalizeLeaves(isam, leafKeys));
}

/* ************************************************************************* */
TEST(ISAM2, marginalizeLeaves2) {
  ISAM2 isam;

  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, model);

  factors.emplace_shared<BetweenFactor<double>>(0, 1, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(1, 2, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(0, 2, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(2, 3, 0.0, model);

  Values values;
  values.insert(0, 0.0);
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  values.insert(3, 0.0);

  FastMap<Key, int> constrainedKeys;
  constrainedKeys.insert(make_pair(0, 0));
  constrainedKeys.insert(make_pair(1, 1));
  constrainedKeys.insert(make_pair(2, 2));
  constrainedKeys.insert(make_pair(3, 3));

  isam.update(factors, values, FactorIndices(), constrainedKeys);

  FastList<Key> leafKeys {0};
  EXPECT(checkMarginalizeLeaves(isam, leafKeys));
}

/* ************************************************************************* */
TEST(ISAM2, marginalizeLeaves3) {
  ISAM2 isam;

  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, model);

  factors.emplace_shared<BetweenFactor<double>>(0, 1, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(1, 2, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(0, 2, 0.0, model);

  factors.emplace_shared<BetweenFactor<double>>(2, 3, 0.0, model);

  factors.emplace_shared<BetweenFactor<double>>(3, 4, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(4, 5, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(3, 5, 0.0, model);

  Values values;
  values.insert(0, 0.0);
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  values.insert(3, 0.0);
  values.insert(4, 0.0);
  values.insert(5, 0.0);

  FastMap<Key, int> constrainedKeys;
  constrainedKeys.insert(make_pair(0, 0));
  constrainedKeys.insert(make_pair(1, 1));
  constrainedKeys.insert(make_pair(2, 2));
  constrainedKeys.insert(make_pair(3, 3));
  constrainedKeys.insert(make_pair(4, 4));
  constrainedKeys.insert(make_pair(5, 5));

  isam.update(factors, values, FactorIndices(), constrainedKeys);

  FastList<Key> leafKeys {0};
  EXPECT(checkMarginalizeLeaves(isam, leafKeys));
}

/* ************************************************************************* */
TEST(ISAM2, marginalizeLeaves4) {
  ISAM2 isam;

  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(0, 2, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(1, 2, 0.0, model);

  Values values;
  values.insert(0, 0.0);
  values.insert(1, 0.0);
  values.insert(2, 0.0);

  FastMap<Key, int> constrainedKeys;
  constrainedKeys.insert(make_pair(0, 0));
  constrainedKeys.insert(make_pair(1, 1));
  constrainedKeys.insert(make_pair(2, 2));

  isam.update(factors, values, FactorIndices(), constrainedKeys);

  FastList<Key> leafKeys {1};
  EXPECT(checkMarginalizeLeaves(isam, leafKeys));
}

/* ************************************************************************* */
TEST(ISAM2, marginalizeLeaves5)
{
  // Create isam2
  ISAM2 isam = createSlamlikeISAM2();

  // Marginalize
  FastList<Key> marginalizeKeys {0};
  EXPECT(checkMarginalizeLeaves(isam, marginalizeKeys));
}

/* ************************************************************************* */
TEST(ISAM2, marginalizeLeaves6)
{
  auto nm = noiseModel::Isotropic::Sigma(6, 1.0);

  int gridDim = 10;

  auto idxToKey = [gridDim](int i, int j){return i * gridDim + j;};

  NonlinearFactorGraph factors;
  Values values;
  ISAM2 isam;

  // Create a grid of pose variables
  for (int i = 0; i < gridDim; ++i) {
    for (int j = 0; j < gridDim; ++j) {
      Pose3 pose = Pose3(Rot3::Identity(), Point3(i, j, 0));
      Key key = idxToKey(i, j);
      // Place a prior on the first pose
      factors.addPrior(key, Pose3(Rot3::Identity(), Point3(i, j, 0)), nm);
      values.insert(key, pose);
      if (i > 0) {
        factors.emplace_shared<BetweenFactor<Pose3>>(idxToKey(i - 1, j), key, Pose3(Rot3::Identity(), Point3(1, 0, 0)),nm);
      }
      if (j > 0) {
        factors.emplace_shared<BetweenFactor<Pose3>>(idxToKey(i, j - 1), key, Pose3(Rot3::Identity(), Point3(0, 1, 0)),nm);
      }
    }
  }

  // Optimize the graph
  EXPECT(updateAndMarginalize(factors, values, {}, isam));
  auto estimate = isam.calculateBestEstimate();

  // Get the list of keys
  std::vector<Key> key_list(static_cast<size_t>(gridDim) * gridDim);
  std::iota(key_list.begin(), key_list.end(), 0);

  // Shuffle the keys -> we will marginalize the keys one by one in this order
  std::shuffle(key_list.begin(), key_list.end(), std::default_random_engine(1234));

  for (const auto& key : key_list) {
    KeySet marginalKeys;
    marginalKeys.insert(key);
    EXPECT(updateAndMarginalize({}, {}, marginalKeys, isam));
    estimate = isam.calculateBestEstimate();
  }
}

/* ************************************************************************* */
// A marginalized leaf clique whose separator holds only kept variables, below a
// parent clique that mixes marginalized and kept frontals.
TEST(ISAM2, marginalizeLeaves7) {
  ISAM2 isam;

  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(0, 1, 0.0, model);
  factors.emplace_shared<BetweenFactor<double>>(1, 2, 0.0, model);
  Values values;
  values.insert(0, 0.0);
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  isam.update(factors, values);

  NonlinearFactorGraph newFactors;
  newFactors.emplace_shared<BetweenFactor<double>>(2, 3, 0.0, model);
  Values newValues;
  newValues.insert(3, 0.0);
  FastMap<Key, int> constrainedKeys;
  constrainedKeys.insert(make_pair(0, 0));
  constrainedKeys.insert(make_pair(2, 0));
  constrainedKeys.insert(make_pair(1, 1));
  constrainedKeys.insert(make_pair(3, 1));
  isam.update(newFactors, newValues, FactorIndices(), constrainedKeys, {},
              KeyList{1, 2});

  // P(2 3 1) with child P(0 | 1): 0 is a leaf, but its clique does not depend
  // on 2, the marginalized frontal of its parent.
  const ISAM2::sharedClique root = isam.roots().front();
  EXPECT_LONGS_EQUAL(1, isam.roots().size());
  EXPECT(root->conditional()->frontals() == (KeyVector{2, 3, 1}));
  EXPECT(isam[0]->parent() == root);
  EXPECT(isam[0]->conditional()->parents() == (KeyVector{1}));

  FastList<Key> leafKeys {0, 2};
  EXPECT(checkMarginalizeLeaves(isam, leafKeys));
}

/* ************************************************************************* */
TEST(ISAM2, MarginalizeRoot)
{
  auto nm = noiseModel::Isotropic::Sigma(6, 1.0);

  NonlinearFactorGraph factors;
  Values values;
  ISAM2 isam;

  // Create a factor graph with one variable and a prior
  Pose3 root = Pose3::Identity();
  Key rootKey(0);
  values.insert(rootKey, root);
  factors.addPrior(rootKey, Pose3::Identity(), nm);

  // Optimize the graph
  EXPECT(updateAndMarginalize(factors, values, {}, isam));
  auto estimate = isam.calculateBestEstimate();
  EXPECT(estimate.size() == 1);

  // And remove the node from the graph
  KeySet marginalizableKeys;
  marginalizableKeys.insert(rootKey);

  EXPECT(updateAndMarginalize({}, {}, marginalizableKeys, isam));

  estimate = isam.calculateBestEstimate();
  EXPECT(estimate.empty());
}

/* ************************************************************************* */
TEST(ISAM2, marginalizationSize)
{
  auto nm = noiseModel::Isotropic::Sigma(6, 1.0);

  NonlinearFactorGraph factors;
  Values values;
  ISAM2Params params;
  params.findUnusedFactorSlots = true;
  ISAM2 isam{params};

  // Create a pose variable
  Key aKey(0);
  values.insert(aKey, Pose3::Identity());
  factors.addPrior(aKey, Pose3::Identity(), nm);
  // Create another pose variable linked to the first
  Pose3 b = Pose3::Identity();
  Key bKey(1);
  values.insert(bKey, Pose3::Identity());
  factors.emplace_shared<BetweenFactor<Pose3>>(aKey, bKey, Pose3::Identity(), nm);
  // Optimize the graph
  EXPECT(updateAndMarginalize(factors, values, {}, isam));

  // Now remove a variable -> we should not see the number of factors increase
  gtsam::KeySet to_remove;
  to_remove.insert(aKey);
  const auto numFactorsBefore = isam.getFactorsUnsafe().size();
  updateAndMarginalize({}, {}, to_remove, isam);
  EXPECT(numFactorsBefore == isam.getFactorsUnsafe().size());
}

/* ************************************************************************* */
TEST(ISAM2, marginalCovariance)
{
  // Create isam2
  ISAM2 isam = createSlamlikeISAM2();

  // Check marginal
  Matrix expected = Marginals(isam.getFactorsUnsafe(), isam.getLinearizationPoint()).marginalCovariance(5);
  Matrix actual = isam.marginalCovariance(5);
  EXPECT(assert_equal(expected, actual));
}

/* ************************************************************************* */
TEST(ISAM2, marginalInformation) {
  ISAM2 isam = createSlamlikeISAM2();

  Matrix expected = Marginals(isam.getFactorsUnsafe(), isam.getLinearizationPoint(),
                              Marginals::CHOLESKY)
                        .marginalInformation(5);
  Matrix actual = isam.marginalInformation(5);
  EXPECT(assert_equal(expected, actual));
}

/* ************************************************************************* */
TEST(ISAM2, jointMarginals) {
  ISAM2 isam = createSlamlikeISAM2();
  const KeyVector query{101, 5, 100};
  Marginals marginals(isam.getFactorsUnsafe(), isam.getLinearizationPoint(),
                      Marginals::CHOLESKY);

  EXPECT(assert_equal(marginals.jointMarginalCovariance(query).fullMatrix(),
                      isam.jointMarginalCovariance(query).fullMatrix(), 1e-9));
  EXPECT(assert_equal(marginals.jointMarginalInformation(query).fullMatrix(),
                      isam.jointMarginalInformation(query).fullMatrix(), 1e-9));
}

/* ************************************************************************* */
TEST(ISAM2, calculate_nnz)
{
  ISAM2 isam = createSlamlikeISAM2();
  int expected = 241;
  const auto actual = isam.roots().front()->calculate_nnz();

  EXPECT_LONGS_EQUAL(expected, actual);
}

/* ************************************************************************* */
TEST(ISAM2, PredictUpdateInfo) {
  // Setup iSAM2
  ISAM2Params params;
  params.findUnusedFactorSlots = true;
  params.enableDetailedResults = true;

  ISAM2 isam{params};

  // Generate scenario - Straight motion along X w/ loop closures at 3 points
  for (int i = 0; i < 50; i++) {
    ISAM2UpdateParams update_params;
    NonlinearFactorGraph factors;
    Values values;
    // Add Values
    values.insert(i, Pose2(i, 0, 0));

    // Add Odometry
    if (i == 0) {
      factors.emplace_shared<PriorFactor<Pose2>>(0, Pose2(), odoNoise);
    } else {
      factors.emplace_shared<BetweenFactor<Pose2>>(i - 1, i, Pose2(1, 0, 0),
                                                   odoNoise);
    }

    // Add Loop Closures at various points
    if (i == 10)
      factors.emplace_shared<BetweenFactor<Pose2>>(10, 0, Pose2(-10, 0, 0),
                                                   odoNoise);
    if (i == 20)
      factors.emplace_shared<BetweenFactor<Pose2>>(20, 5, Pose2(-15, 0, 0),
                                                   odoNoise);
    if (i == 40)
      factors.emplace_shared<BetweenFactor<Pose2>>(40, 35, Pose2(5, 0, 0),
                                                   odoNoise);

    // Predict the Update
    std::pair<KeySet, bool> predicted =
        isam.predictUpdateInfo(factors, values, update_params);

    // Actually perform the update
    ISAM2Result result = isam.update(factors, values, update_params);
    isam.calculateEstimate();

    // Validate
    if (result.details()->variableStatus.size() == size_t(i + 1)) {
      EXPECT(predicted.second);
    } else {
      for (auto kvp : result.details()->variableStatus) {
        if (kvp.second.isReeliminated) {
          EXPECT(predicted.first.count(kvp.first) == 1 ||
                 kvp.second.isAboveRelinThreshold);
        }
      }
    }
  }
}

/* ************************************************************************* */
// Without a query, the solution is out of date when a relinearization is due.
// The prediction has to update it first, like the update itself.
TEST(ISAM2, PredictUpdateInfoWithoutQuery) {
  ISAM2Params params;
  params.relinearizeSkip = 5;
  params.relinearizeThreshold = 0.05;
  params.enableDetailedResults = true;
  ISAM2 isam(params);

  // The initial estimates are off, so every fifth update relinearizes.
  const auto model = noiseModel::Isotropic::Sigma(1, 0.1);
  for (int k = 0; k < 30; ++k) {
    NonlinearFactorGraph factors;
    if (k) {
      factors.emplace_shared<BetweenFactor<double>>(k - 1, k, 1.0, model);
    } else {
      factors.addPrior(0, 0.0, model);
    }
    Values values;
    values.insert<double>(k, k + 0.3);
    const KeySet predicted =
        isam.predictUpdateInfo(factors, values, ISAM2UpdateParams()).first;

    KeySet actual;
    ISAM2Result result = isam.update(factors, values);
    for (const auto& [key, status] : result.details()->variableStatus) {
      if (status.isReeliminated) actual.insert(key);
    }
    EXPECT(predicted == actual);
  }
}

/* ************************************************************************* */
class FixActiveFactor : public NoiseModelFactorN<Vector2> {
  using Base = NoiseModelFactorN<Vector2>;
  bool is_active_;

public:
  FixActiveFactor(const gtsam::Key& key, const bool active)
      : Base(noiseModel::Unit::Create(2), key), is_active_(active) {}

  virtual bool active(const gtsam::Values &values) const override {
    return is_active_;
  }

  virtual Vector
  evaluateError(const Vector2& x,
                Base::OptionalMatrixTypeT<Vector2> H = nullptr) const override {
    if (H) {
      *H = Vector2::Identity();
    }
    return Vector2::Zero();
  }
};

TEST(ActiveFactorTesting, Issue1596) {
  // Issue1596: When a derived Nonlinear Factor is not active, the linearization returns a nullptr (NonlinearFactor.cpp:156), which  
  //            causes an error when `EliminateSymbolic` is called (SymbolicFactor-inst.h:45) due to not checking if the factor is nullptr.
  const gtsam::Key key{Symbol('x', 0)};

  ISAM2 isam;
  Values values;
  NonlinearFactorGraph graph;

  // Insert an active factor
  values.insert<Vector2>(key, Vector2::Zero());
  graph.emplace_shared<FixActiveFactor>(key, true);

  // No problem here
  isam.update(graph, values);

  graph = NonlinearFactorGraph();
  
  // Inserting a factor that is never active
  graph.emplace_shared<FixActiveFactor>(key, false);

  // This call throws the error if the pointer is not validated on (SymbolicFactor-inst.h:45)
  isam.update(graph);

  // If the bug is fixed, this line is reached.
  EXPECT(isam.getFactorsUnsafe().size() == 2);
}

/* ************************************************************************* */
TEST(ISAM2, AdaptiveReorder_NnzTracking) {
  // Verify that treeNnz is populated and nnz baseline is set after first update
  ISAM2Params params;
  params.enableAdaptiveReorder = true;
  params.adaptiveReorderThreshold = 2.0;
  ISAM2 isam(params);

  NonlinearFactorGraph graph;
  Values init;

  // Add a prior
  graph.addPrior(0, Pose2(0.0, 0.0, 0.0), odoNoise);
  init.insert(0, Pose2(0.01, 0.01, 0.01));
  ISAM2Result result = isam.update(graph, init);

  // After first update, nnz should be set
  EXPECT(result.treeNnz > 0);
  EXPECT(!result.batchReorderTriggered);

  // Add a chain of poses
  for (int i = 0; i < 5; ++i) {
    graph = NonlinearFactorGraph();
    init = Values();
    graph.emplace_shared<BetweenFactor<Pose2>>(i, i + 1,
        Pose2(1.0, 0.0, 0.0), odoNoise);
    init.insert(i + 1, Pose2(double(i + 1) + 0.1, -0.1, 0.01));
    result = isam.update(graph, init);
  }

  // Nnz should be growing but no reorder yet (small problem)
  EXPECT(result.treeNnz > 0);
}

/* ************************************************************************* */
TEST(ISAM2, AdaptiveReorder_Triggered) {
  // Use a very low threshold to force a reorder
  ISAM2Params params;
  params.enableAdaptiveReorder = true;
  params.adaptiveReorderThreshold = 1.01;  // trigger on any fill-in growth
  params.relinearizeSkip = 1;
  ISAM2 isam(params);

  NonlinearFactorGraph graph;
  Values init;

  graph.addPrior(0, Pose2(0.0, 0.0, 0.0), odoNoise);
  init.insert(0, Pose2(0.01, 0.01, 0.01));
  isam.update(graph, init);

  // Build a longer chain so there's some structure
  for (int i = 0; i < 10; ++i) {
    graph = NonlinearFactorGraph();
    init = Values();
    graph.emplace_shared<BetweenFactor<Pose2>>(i, i + 1,
        Pose2(1.0, 0.0, 0.0), odoNoise);
    init.insert(i + 1, Pose2(double(i + 1) + 0.1, -0.1, 0.01));
    isam.update(graph, init);
  }

  // Add a loop closure that changes the structure
  graph = NonlinearFactorGraph();
  init = Values();
  graph.emplace_shared<BetweenFactor<Pose2>>(0, 10,
      Pose2(10.0, 0.0, 0.0), odoNoise);
  ISAM2Result result = isam.update(graph, init);

  // With threshold 1.01, the loop closure fill-in should trigger a reorder
  // on this or the next update
  bool triggered = result.batchReorderTriggered;
  if (!triggered) {
    // Try one more update to see if fill-in was detected
    graph = NonlinearFactorGraph();
    graph.emplace_shared<BetweenFactor<Pose2>>(5, 10,
        Pose2(5.0, 0.0, 0.0), odoNoise);
    result = isam.update(graph, init);
    triggered = result.batchReorderTriggered;
  }

  // With threshold 1.01, any fill-in growth triggers a batch reorder
  EXPECT(triggered);
  EXPECT(result.treeNnz > 0);
}

/* ************************************************************************* */
// Default updates leave full-tree statistics to an explicit query.
TEST(ISAM2, AdaptiveReorder_DisabledByDefault) {
  // With default params, adaptive reorder should never trigger
  ISAM2 isam;

  NonlinearFactorGraph graph;
  Values init;

  graph.addPrior(0, Pose2(0.0, 0.0, 0.0), odoNoise);
  init.insert(0, Pose2(0.01, 0.01, 0.01));
  ISAM2Result result = isam.update(graph, init);

  EXPECT(!result.batchReorderTriggered);
  EXPECT_LONGS_EQUAL(0, result.treeNnz);
  EXPECT_LONGS_EQUAL(6, isam.treeNnz());
}

/* ************************************************************************* */
namespace optional_tree_statistics {

// Requested statistics remain exact across incremental and batch updates.
TEST(ISAM2, OptionalTreeStatistics) {
  for (bool adaptive : {false, true}) {
    for (bool detailed : {false, true}) {
      ISAM2Params params;
      params.enableAdaptiveReorder = adaptive;
      params.enableDetailedResults = detailed;
      params.adaptiveReorderThreshold = 1.01;
      ISAM2 isam(params);
      const auto checkStatistics = [&](const ISAM2Result& result) {
        EXPECT_LONGS_EQUAL(adaptive || detailed ? isam.treeNnz() : 0,
                          result.treeNnz);
      };
      for (Key key = 0; key < 8; ++key) {
        NonlinearFactorGraph graph;
        Values initial;
        initial.insert(key, double(key));
        if (key == 0)
          graph.addPrior(0, 0.0, noiseModel::Unit::Create(1));
        else
          graph.emplace_shared<BetweenFactor<double>>(
              key - 1, key, 1.0, noiseModel::Unit::Create(1));
        checkStatistics(isam.update(graph, initial));
        EXPECT_DOUBLES_EQUAL(double(key), isam.calculateEstimate<double>(key), 1e-9);
      }
      NonlinearFactorGraph loop;
      loop.emplace_shared<BetweenFactor<double>>(
          0, 7, 7.0, noiseModel::Unit::Create(1));
      const auto loopResult = isam.update(loop);
      checkStatistics(loopResult);
      checkStatistics(isam.update());
      checkStatistics(isam.update({}, {}, loopResult.newFactorsIndices));
      EXPECT_DOUBLES_EQUAL(7.0, isam.calculateEstimate<double>(7), 1e-9);
    }
  }
}

// Statistics reflect marginalization immediately, including copied solvers.
TEST(ISAM2, TreeStatisticsAfterMarginalization) {
  ISAM2Params params;
  params.enableDetailedResults = true;
  ISAM2 isam(params);
  NonlinearFactorGraph graph;
  graph.addPrior(0, 0.0, noiseModel::Unit::Create(1));
  graph.emplace_shared<BetweenFactor<double>>(
      0, 1, 1.0, noiseModel::Unit::Create(1));
  graph.emplace_shared<BetweenFactor<double>>(
      1, 2, 1.0, noiseModel::Unit::Create(1));
  Values initial;
  for (Key key = 0; key < 3; ++key) initial.insert(key, double(key));
  FastMap<Key, int> constraints;
  for (Key key = 0; key < 3; ++key) constraints[key] = int(key);
  const auto before = isam.update(graph, initial, {}, constraints);
  isam.marginalizeLeaves({0});
  EXPECT(isam.treeNnz() < before.treeNnz);
  EXPECT_LONGS_EQUAL(isam.treeNnz(), isam.update().treeNnz);
  ISAM2 copy(isam);
  EXPECT_LONGS_EQUAL(isam.treeNnz(), copy.update().treeNnz);
  EXPECT_DOUBLES_EQUAL(2.0, copy.calculateEstimate<double>(2), 1e-9);
}

}  // namespace optional_tree_statistics
/* ************************************************************************* */
namespace batch_factor_removal {

// Batch reordering preserves live variables when removing most of the graph.
TEST(ISAM2, BatchReorderWithUnusedKeys) {
  for (bool cache : {false, true}) {
    for (bool reuseSlots : {false, true}) {
      ISAM2Params params;
      params.cacheLinearizedFactors = cache;
      params.findUnusedFactorSlots = reuseSlots;
      ISAM2 isam(params);
      NonlinearFactorGraph graph;
      Values initial;
      for (Key key = 0; key < 10; ++key) {
        graph.addPrior(key, double(key), noiseModel::Unit::Create(1));
        initial.insert(key, double(key) + 0.1);
      }
      const auto added = isam.update(graph, initial);
      const FactorIndices removed(added.newFactorsIndices.begin(),
                                  added.newFactorsIndices.begin() + 8);
      const auto result = isam.update({}, {}, removed);
      EXPECT(result.batchReorderTriggered);
      EXPECT_LONGS_EQUAL(8, result.unusedKeys.size());
      EXPECT_LONGS_EQUAL(2, isam.getLinearizationPoint().size());
      EXPECT_DOUBLES_EQUAL(8.0, isam.calculateEstimate<double>(8), 1e-9);
      EXPECT_DOUBLES_EQUAL(9.0, isam.calculateEstimate<double>(9), 1e-9);

      NonlinearFactorGraph next;
      next.addPrior(10, 10.0, noiseModel::Unit::Create(1));
      Values nextInitial;
      nextInitial.insert(10, 10.1);
      isam.update(next, nextInitial);
      EXPECT_LONGS_EQUAL(3, isam.getLinearizationPoint().size());
      EXPECT_DOUBLES_EQUAL(10.0, isam.calculateEstimate<double>(10), 1e-9);
    }
  }
}

}  // namespace batch_factor_removal
/* ************************************************************************* */
TEST(ISAM2, constrained_gradient_at_zero) {
  // A hard-constrained variable should not receive gradient contributions from
  // regular factors after the Bayes tree aggregates clique gradients.
  ISAM2Params params(ISAM2DoglegParams(1.0), 0.0, 0, false);
  ISAM2 isam(params);
  NonlinearFactorGraph graph;
  Values init;
  const Pose2 origin(0.0, 0.0, 0.0);

  graph.emplace_shared<NonlinearEquality<Pose2>>(1, origin);
  graph.emplace_shared<BetweenFactor<Pose2>>(
      0, 1, Pose2(1.0, 0.0, 0.0), odoNoise);
  init.insert(0, origin);
  init.insert(1, origin);

  FastMap<Key, int> constrainedKeys;
  constrainedKeys.emplace(1, 1);
  isam.update(graph, init, FactorIndices(), constrainedKeys);

  const VectorValues gradient = isam.gradientAtZero();
  EXPECT(assert_equal(Vector3::Zero(), gradient.at(1)));
  EXPECT(gradient.at(0).norm() > 0.0);
}

/* ************************************************************************* */
TEST(ISAM2, constrained_gradient_at_zero_mixed_components) {
  // Only constrained scalar components should be represented as zero.
  ISAM2Params params(ISAM2DoglegParams(1.0), 0.0, 0, false);
  ISAM2 isam(params);
  NonlinearFactorGraph graph;
  Values init;

  graph.emplace_shared<PriorFactor<Point2>>(
      1, Point2(0.0, 0.0),
      noiseModel::Constrained::MixedSigmas(Vector2(0.0, 1.0)));
  graph.emplace_shared<BetweenFactor<Point2>>(
      0, 1, Point2(1.0, 1.0), noiseModel::Isotropic::Sigma(2, 1.0));
  init.insert(0, Point2(0.0, 0.0));
  init.insert(1, Point2(0.0, 0.0));

  FastMap<Key, int> constrainedKeys;
  constrainedKeys.emplace(1, 1);
  isam.update(graph, init, FactorIndices(), constrainedKeys);

  const VectorValues gradient = isam.gradientAtZero();
  EXPECT(std::abs(gradient.at(1)(0)) < 1e-9);
  EXPECT(std::abs(gradient.at(1)(1)) > 1e-9);
}

/* ************************************************************************* */
// Removing the prior at 4 exposes a weak pivot. Its strong incident edge
// (3, 4) is hidden by an orphan's Schur complement during a partial update.
TEST(ISAM2, OriginalDiagonalAcrossOrphanBoundary) {
  for (bool cache : {false, true}) {
    for (bool batch : {false, true}) {
      for (auto factorization : {ISAM2Params::CHOLESKY, ISAM2Params::QR}) {
        ISAM2Params params;
        params.cacheLinearizedFactors = cache;
        params.factorization = factorization;
        params.enableRelinearization = false;
        ISAM2 isam(params);
        NonlinearFactorGraph factors;
        Values values;
        FastMap<Key, int> groups;
        factors.addPrior(0, 0.0, noiseModel::Unit::Create(1));
        for (int i = 0; i < 6; ++i) {
          groups[i] = i;
          values.insert(i, 0.0);
          if (i > 0) {
            factors.emplace_shared<BetweenFactor<double>>(
                i - 1, i, 0.0,
                noiseModel::Isotropic::Sigma(1, i == 4 ? 1e-6 : 1.0));
          }
        }
        factors.addPrior(4, 0.0, noiseModel::Isotropic::Sigma(1, 0.01));
        const auto added =
            isam.update(factors, values, FactorIndices(), groups);
        EXPECT(isam[3] != isam[4]);
        ISAM2UpdateParams update;
        update.removeFactorIndices = {added.newFactorsIndices.back()};
        update.constrainedKeys = groups;
        if (batch) update.extraReelimKeys = FastList<Key>{0, 1, 2, 3, 4, 5};

        if (factorization == ISAM2Params::CHOLESKY && (cache || batch)) {
          try {
            isam.update({}, {}, update);
            FAIL("expected weak pivot at key 4");
          } catch (const IndeterminateSystemException& failure) {
            EXPECT(failure.nearbyVariable() == 4);
          }
        } else {
          const auto result = isam.update({}, {}, update);
          EXPECT(result.batchReorderTriggered == batch);
          DOUBLES_EQUAL(0.0, isam.calculateEstimate<double>(4), 1e-9);
        }
      }
    }
  }
}

/* ************************************************************************* */
// Marginalization fixes the linearization point of a bias. The weights of its
// robust factors still have to follow the estimate.
namespace fixed_bias {
const Key bias = 0;
const auto weak = noiseModel::Isotropic::Sigma(1, 1.0);
const auto strong = noiseModel::Isotropic::Sigma(1, 1e-3);
const auto huber =
    noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.345),
                               noiseModel::Isotropic::Sigma(1, 0.1));

// Add factors, with new variables at 0. The bias comes last in the elimination,
// so that every other variable can be marginalized.
void add(const NonlinearFactorGraph& factors, ISAM2* isam) {
  Values values;
  for (const Key key : factors.keys()) {
    if (!isam->valueExists(key)) values.insert(key, 0.0);
  }
  FastMap<Key, int> biasLast;
  biasLast[bias] = 1;
  isam->update(factors, values, FactorIndices(), biasLast);
}

// Marginalizing pose 1 leaves a weak prior on the bias, with information 0.5.
void addAndFixBias(ISAM2* isam) {
  NonlinearFactorGraph graph;
  graph.addPrior(1, 0.0, weak);
  graph.emplace_shared<BetweenFactor<double>>(1, bias, 0.0, weak);
  add(graph, isam);
  isam->marginalizeLeaves({1});
}

// Three good measurements win against an outlier, although it agrees with the
// linearization point. Then a better sensor shows that the outlier was right.
TEST(ISAM2, RobustWeightsOnFixedVariable) {
  for (const bool batch : {false, true}) {
    ISAM2 isam(ISAM2Params(ISAM2GaussNewtonParams(0.0)));
    NonlinearFactorGraph others, graph, better;
    // With many other poses, an update around the bias stays incremental.
    for (Key pose = 10; !batch && pose < 30; ++pose)
      others.addPrior(pose, 0.0, strong);
    add(others, &isam);
    addAndFixBias(&isam);
    for (const Key pose : {2, 3, 4, 5}) {
      graph.addPrior(pose, 0.0, strong);
      graph.emplace_shared<BetweenFactor<double>>(pose, bias,
                                                  pose == 5 ? 0.0 : 3.0, huber);
    }
    add(graph, &isam);

    // The weights follow whenever these factors are eliminated again.
    ISAM2UpdateParams again;
    again.extraReelimKeys = FastList<Key>{bias, 2, 3, 4, 5};
    const auto converge = [&]() {
      for (size_t i = 0; i < 40; ++i)
        isam.update(NonlinearFactorGraph(), Values(), again);
      return isam.calculateEstimate<double>(bias);
    };

    // A good measurement has the information of its sigma, 1 / 0.1^2. An
    // outlier pulls with a constant force, 1.345 / 0.1.
    EXPECT_DOUBLES_EQUAL((300 * 3.0 - 13.45) / 300.5, converge(), 1e-4);
    better.addPrior(bias, 0.0, noiseModel::Isotropic::Sigma(1, 0.01));
    isam.update(better);
    EXPECT_DOUBLES_EQUAL(3 * 13.45 / (100 + 0.5 + 1e4), converge(), 1e-4);
  }
}

// A new robust factor is weighted at the current estimate, even if nobody asked
// for it and no check for relinearization is due. The bias is below the root of
// the tree here, and moves because the root does.
TEST(ISAM2, NewRobustFactorOnFixedVariable) {
  ISAM2 isam;
  addAndFixBias(&isam);
  NonlinearFactorGraph chain, moved, graph;
  chain.emplace_shared<BetweenFactor<double>>(bias, 2, 0.0, strong);
  chain.emplace_shared<BetweenFactor<double>>(2, 3, 0.0, strong);
  add(chain, &isam);
  moved.addPrior(3, 3.0, strong);
  isam.update(moved);
  EXPECT(!isam[bias]->isRoot());
  graph.addPrior(4, 0.0, weak);
  graph.emplace_shared<BetweenFactor<double>>(4, bias, 3.0, huber);
  add(graph, &isam);
  EXPECT_DOUBLES_EQUAL(101.0, isam.marginalInformation(4)(0, 0), 0.1);
}

// A batch step also linearizes the factors that the update doesn't reach. Their
// weights need the current estimate as well, even if nobody asked for it.
TEST(ISAM2, RobustWeightsInBatchStep) {
  for (const bool connected : {false, true}) {
    ISAM2 isam;
    addAndFixBias(&isam);
    NonlinearFactorGraph graph, moved, others;
    graph.addPrior(bias, 0.0, noiseModel::Isotropic::Sigma(1, 0.1));
    for (const Key pose : {2, 3}) {
      graph.addPrior(pose, 0.0, weak);
      graph.emplace_shared<BetweenFactor<double>>(pose, bias, 3.0, huber);
    }
    for (Key pose = 10; pose < 20; ++pose) others.addPrior(pose, 0.0, weak);
    graph.push_back(others);
    if (connected)
      graph.emplace_shared<BetweenFactor<double>>(10, bias, 0.0, weak);
    add(graph, &isam);
    isam.calculateEstimate();
    moved.addPrior(bias, 3.0, strong);
    isam.update(moved);
    EXPECT(isam.update(others).batchReorderTriggered);
    for (const Key pose : {2, 3})
      EXPECT_DOUBLES_EQUAL(101.0, isam.marginalInformation(pose)(0, 0), 0.1);
  }
}

// The weights must not cost an extra solve for delta in every update. Each
// solve may hold back changes below the wildfire threshold, like the ones here.
TEST(ISAM2, RobustWeightsNeedNoExtraSolve) {
  const auto accurate = noiseModel::Isotropic::Sigma(1, 0.01);
  ISAM2 isam;
  addAndFixBias(&isam);
  NonlinearFactorGraph chain;
  chain.addPrior(2, 0.0, weak);
  chain.emplace_shared<BetweenFactor<double>>(2, 3, 0.0, strong);
  chain.emplace_shared<BetweenFactor<double>>(3, 4, 0.0, strong);
  add(chain, &isam);
  for (int i = 1; i <= 3; ++i) {
    // The mean of all measurements of pose 4 is 0.0008 * i.
    NonlinearFactorGraph graph;
    graph.addPrior(4, 0.0008 * (2 * i - 1), accurate);
    graph.emplace_shared<BetweenFactor<double>>(4, bias, 0.0, huber);
    isam.update(graph);
  }
  const Values estimate = isam.calculateEstimate();
  EXPECT(assert_equal(isam.calculateBestEstimate(), estimate, 1e-9));
}

// The solve for the weights only covers the cliques that an update removes.
// Changes elsewhere have to stay pending until the next query.
TEST(ISAM2, RobustWeightsLeaveOtherChangesPending) {
  ISAM2 isam;
  addAndFixBias(&isam);
  NonlinearFactorGraph graph, moved, measured;
  graph.addPrior(2, 0.0, weak);
  graph.addPrior(bias, 0.0, huber);
  add(graph, &isam);
  isam.calculateEstimate();
  moved.addPrior(2, 3.0, strong);
  isam.update(moved);
  measured.addPrior(bias, 0.0, huber);
  isam.update(measured);
  EXPECT_DOUBLES_EQUAL(3.0, isam.calculateEstimate<double>(2), 1e-3);
}

// Marginalizing part of a clique keeps the weights that the clique was
// eliminated with, even if the estimate has moved since. Otherwise the marginal
// factor would disagree with the tree.
TEST(ISAM2, MarginalizeLeavesKeepsRobustWeights) {
  for (const bool cache : {true, false}) {
    ISAM2Params params;
    params.cacheLinearizedFactors = cache;
    ISAM2 isam(params);
    addAndFixBias(&isam);
    NonlinearFactorGraph graph, moved;
    moved.addPrior(bias, 1.0, weak);
    isam.update(moved);
    graph.addPrior(2, 0.0, weak);
    graph.emplace_shared<BetweenFactor<double>>(2, bias, 5.0, huber);
    add(graph, &isam);
    EXPECT(isam[2] == isam[bias]);
    const double estimate = isam.calculateEstimate<double>(bias);
    isam.marginalizeLeaves({2});

    ISAM2UpdateParams again;
    again.extraReelimKeys = FastList<Key>{bias};
    isam.update(NonlinearFactorGraph(), Values(), again);
    EXPECT_DOUBLES_EQUAL(estimate, isam.calculateEstimate<double>(bias), 1e-9);
  }
}
}  // namespace fixed_bias

/* ************************************************************************* */
int main() { TestResult tr; return TestRegistry::runAllTests(tr);}
/* ************************************************************************* */
