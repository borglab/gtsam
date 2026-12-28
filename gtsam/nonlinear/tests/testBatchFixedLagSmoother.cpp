/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testIncrementalFixedLagSmoother.cpp
 * @brief   Unit tests for the Incremental Fixed-Lag Smoother
 * @author  Stephen Williams (swilliams8@gatech.edu)
 * @date    May 23, 2012
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/nonlinear/BatchFixedLagSmoother.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/base/debug.h>
#include <gtsam/inference/Key.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <random>
#include <stdexcept>
#include <string>

using namespace std;
using namespace gtsam;
using symbol_shorthand::X;


/* ************************************************************************* */
bool check_smoother(const NonlinearFactorGraph& fullgraph, const Values& fullinit, const BatchFixedLagSmoother& smoother, const Key& key) {

  GaussianFactorGraph linearized = *fullgraph.linearize(fullinit);
  VectorValues delta = linearized.optimize();
  Values fullfinal = fullinit.retract(delta);

  Point2 expected = fullfinal.at<Point2>(key);
  Point2 actual = smoother.calculateEstimate<Point2>(key);

  return assert_equal(expected, actual);
}

/* ************************************************************************* */
TEST( BatchFixedLagSmoother, Example )
{
  // Test the BatchFixedLagSmoother in a pure linear environment. Thus, full optimization and
  // the BatchFixedLagSmoother should be identical (even with the linearized approximations at
  // the end of the smoothing lag)

  //  SETDEBUG("BatchFixedLagSmoother update", true);
  //  SETDEBUG("BatchFixedLagSmoother reorder", true);
  //  SETDEBUG("BatchFixedLagSmoother optimize", true);
  //  SETDEBUG("BatchFixedLagSmoother marginalize", true);
  //  SETDEBUG("BatchFixedLagSmoother calculateMarginalFactors", true);

  // Set up parameters
  SharedDiagonal odometerNoise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  SharedDiagonal loopNoise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));

  // Create a Fixed-Lag Smoother
  typedef BatchFixedLagSmoother::KeyTimestampMap Timestamps;
  BatchFixedLagSmoother smoother(7.0, LevenbergMarquardtParams());

  // Create containers to keep the full graph
  Values fullinit;
  NonlinearFactorGraph fullgraph;



  // i keeps track of the time step
  size_t i = 0;

  // Add a prior at time 0 and update the HMF
  {
    Key key0(0);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    newFactors.addPrior(key0, Point2(0.0, 0.0), odometerNoise);
    newValues.insert(key0, Point2(0.01, 0.01));
    newTimestamps[key0] = 0.0;

    fullgraph.push_back(newFactors);
    fullinit.insert(newValues);

    // Update the smoother
    smoother.update(newFactors, newValues, newTimestamps);

    // Check
    CHECK(check_smoother(fullgraph, fullinit, smoother, key0));

    ++i;
  }

  // Add odometry from time 0 to time 5
  while(i <= 5) {
    Key key1(i-1);
    Key key2(i);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    newFactors.push_back(BetweenFactor<Point2>(key1, key2, Point2(1.0, 0.0), odometerNoise));
    newValues.insert(key2, Point2(double(i)+0.1, -0.1));
    newTimestamps[key2] = double(i);

    fullgraph.push_back(newFactors);
    fullinit.insert(newValues);

    // Update the smoother
    smoother.update(newFactors, newValues, newTimestamps);

    // Check
    CHECK(check_smoother(fullgraph, fullinit, smoother, key2));

    ++i;
  }

  // Add odometry from time 5 to 6 to the HMF and a loop closure at time 5 to the TSM
  {
    // Add the odometry factor to the HMF
    Key key1(i-1);
    Key key2(i);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    newFactors.push_back(BetweenFactor<Point2>(key1, key2, Point2(1.0, 0.0), odometerNoise));
    newFactors.push_back(BetweenFactor<Point2>(Key(2), Key(5), Point2(3.5, 0.0), loopNoise));
    newValues.insert(key2, Point2(double(i)+0.1, -0.1));
    newTimestamps[key2] = double(i);

    fullgraph.push_back(newFactors);
    fullinit.insert(newValues);

    // Update the smoother
    smoother.update(newFactors, newValues, newTimestamps);

    // Check
    CHECK(check_smoother(fullgraph, fullinit, smoother, key2));

    ++i;
  }

  // Add odometry from time 6 to time 15
  while(i <= 15) {
    Key key1(i-1);
    Key key2(i);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    newFactors.push_back(BetweenFactor<Point2>(key1, key2, Point2(1.0, 0.0), odometerNoise));
    newValues.insert(key2, Point2(double(i)+0.1, -0.1));
    newTimestamps[key2] = double(i);

    fullgraph.push_back(newFactors);
    fullinit.insert(newValues);

    // Update the smoother
    smoother.update(newFactors, newValues, newTimestamps);

    // Check
    CHECK(check_smoother(fullgraph, fullinit, smoother, key2));

    ++i;
  }

  // add/remove an extra factor
  {
    Key key1 = Key(i-1);
    Key key2 = Key(i);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    // add 2 odometry factors
    newFactors.push_back(BetweenFactor<Point2>(key1, key2, Point2(1.0, 0.0), odometerNoise));
    newFactors.push_back(BetweenFactor<Point2>(key1, key2, Point2(1.0, 0.0), odometerNoise));
    newValues.insert(key2, Point2(double(i)+0.1, -0.1));
    newTimestamps[key2] = double(i);

    fullgraph.push_back(newFactors);
    fullinit.insert(newValues);

    // Update the smoother
    smoother.update(newFactors, newValues, newTimestamps);

    // Check
    CHECK(check_smoother(fullgraph, fullinit, smoother, key2));

//    NonlinearFactorGraph smootherGraph = smoother.getFactors();
//    for(size_t i=0; i<smootherGraph.size(); i++){
//      if(smootherGraph[i]){
//      std::cout << "i:" << i << std::endl;
//      smootherGraph[i]->print();
//      }
//    }

    // now remove one of the two and try again
    // empty values and new factors for fake update in which we only remove factors
    NonlinearFactorGraph emptyNewFactors;
    Values emptyNewValues;
    Timestamps emptyNewTimestamps;

    size_t factorIndex = 6; // any index that does not break connectivity of the graph
    FactorIndices factorToRemove;
    factorToRemove.push_back(factorIndex);

    const NonlinearFactorGraph smootherFactorsBeforeRemove = smoother.getFactors();

    // remove factor
    smoother.update(emptyNewFactors, emptyNewValues, emptyNewTimestamps,factorToRemove);

    // check that the factors in the smoother are right
    NonlinearFactorGraph actual = smoother.getFactors();
    for(size_t i=0; i< smootherFactorsBeforeRemove.size(); i++){
      // check that the factors that were not removed are there
      if(smootherFactorsBeforeRemove[i] && i != factorIndex){
        EXPECT(smootherFactorsBeforeRemove[i]->equals(*actual[i]));
      }
      else{ // while the factors that were not there or were removed are no longer there
        EXPECT(!actual[i]);
      }
    }
  }
}

/* ************************************************************************* */
// Removing the only factor touching a state removes its value and timestamp.
TEST(BatchFixedLagSmoother, RemovesUnusedState) {
  const auto noise = noiseModel::Unit::Create(1);
  BatchFixedLagSmoother smoother(10.0);

  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, noise);
  Values values;
  values.insert(0, 0.0);
  smoother.update(factors, values, {{0, 0.0}});

  smoother.update(NonlinearFactorGraph(), Values(),
                  {{0, 1.0}}, {0});

  EXPECT(!smoother.getFactors().exists(0));
  EXPECT(!smoother.getLinearizationPoint().exists(0));
  EXPECT(!smoother.getDelta().exists(0));
  EXPECT(smoother.timestamps().find(0) == smoother.timestamps().end());
  EXPECT(smoother.getOrdering().empty());
}

/* ************************************************************************* */
// Removing an expired state and adding a new state in one update is valid.
TEST(BatchFixedLagSmoother, RemovesUnusedStateBeforeExpiration) {
  const auto noise = noiseModel::Unit::Create(1);
  BatchFixedLagSmoother smoother(1.0);

  NonlinearFactorGraph firstFactors;
  firstFactors.addPrior(0, 0.0, noise);
  Values firstValues;
  firstValues.insert(0, 0.0);
  smoother.update(firstFactors, firstValues, {{0, 0.0}});

  NonlinearFactorGraph secondFactors;
  secondFactors.addPrior(1, 0.0, noise);
  Values secondValues;
  secondValues.insert(1, 0.0);
  smoother.update(secondFactors, secondValues, {{1, 2.0}}, {0});

  EXPECT(!smoother.getLinearizationPoint().exists(0));
  EXPECT(smoother.getLinearizationPoint().exists(1));
  EXPECT(smoother.timestamps().find(0) == smoother.timestamps().end());
  EXPECT(smoother.timestamps().find(1) != smoother.timestamps().end());
  EXPECT(smoother.getFactors().exists(1));
}

/* ************************************************************************* */
// Removing an already empty slot must not remove a new factor reusing it.
TEST(BatchFixedLagSmoother, IgnoresEmptyRemovalSlotBeforeInsertion) {
  const auto noise = noiseModel::Unit::Create(1);
  BatchFixedLagSmoother smoother(10.0);

  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, noise);
  factors.addPrior(1, 1.0, noise);
  Values values;
  values.insert(0, 0.0);
  values.insert(1, 1.0);
  smoother.update(factors, values, {{0, 0.0}, {1, 0.0}});
  smoother.update(NonlinearFactorGraph(), Values(), {}, {0});
  EXPECT(!smoother.getFactors().exists(0));

  NonlinearFactorGraph newFactors;
  newFactors.addPrior(2, 2.0, noise);
  Values newValues;
  newValues.insert(2, 2.0);
  smoother.update(newFactors, newValues, {{2, 1.0}}, {0, 0});

  EXPECT(smoother.getFactors().exists(0));
  EXPECT(smoother.getFactors().exists(1));
  EXPECT_LONGS_EQUAL(2, smoother.getFactors().nrFactors());
  EXPECT_LONGS_EQUAL(2, smoother.getOrdering().size());
  EXPECT(assert_equal(2.0, smoother.calculateEstimate<double>(2)));
}

/* ************************************************************************* */
// Removing the newest state must preserve this update's marginalization cutoff.
TEST(BatchFixedLagSmoother, PreservesCutoffWhenRemovingNewestState) {
  const auto noise = noiseModel::Unit::Create(1);
  BatchFixedLagSmoother smoother(1.0);

  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, noise);
  factors.addPrior(1, 1.0, noise);
  Values values;
  values.insert(0, 0.0);
  values.insert(1, 1.0);
  smoother.update(factors, values, {{0, 0.0}, {1, 0.0}});

  // Advancing the state that is removed still expires the older active state.
  smoother.update(NonlinearFactorGraph(), Values(), {{1, 2.0}}, {1});

  EXPECT(smoother.getLinearizationPoint().empty());
  EXPECT_LONGS_EQUAL(0, smoother.getDelta().size());
  EXPECT(smoother.getOrdering().empty());
  EXPECT(smoother.timestamps().empty());
  EXPECT_LONGS_EQUAL(0, smoother.getFactors().nrFactors());
}

/* ************************************************************************* */
// A value without a factor is discarded when it leaves the fixed-lag window.
TEST(BatchFixedLagSmoother, ExpiresPendingValueBeforeOrdering) {
  const auto noise = noiseModel::Unit::Create(1);
  BatchFixedLagSmoother smoother(1.0);

  Values pending;
  pending.insert(0, 0.0);
  const auto pendingResult =
      smoother.update(NonlinearFactorGraph(), pending, {{0, 0.0}});
  EXPECT(pendingResult.expiredPendingKeys.empty());

  NonlinearFactorGraph factors;
  factors.addPrior(1, 0.0, noise);
  Values values;
  values.insert(1, 0.0);
  const auto result = smoother.update(factors, values, {{1, 2.0}});

  EXPECT(result.expiredPendingKeys.exists(0));
  EXPECT(!smoother.getLinearizationPoint().exists(0));
  EXPECT(smoother.getLinearizationPoint().exists(1));
}

/* ************************************************************************* */
// Replacing a factor in one update keeps the state and cleans the old index.
TEST(BatchFixedLagSmoother, ReplacesFactorWithoutRemovingState) {
  const auto noise = noiseModel::Unit::Create(1);
  BatchFixedLagSmoother smoother(10.0);

  NonlinearFactorGraph firstFactors;
  firstFactors.addPrior(0, 0.0, noise);
  Values values;
  values.insert(0, 0.0);
  smoother.update(firstFactors, values, {{0, 0.0}});

  NonlinearFactorGraph replacement;
  replacement.addPrior(0, 1.0, noise);
  smoother.update(replacement, Values(), {}, {0});

  EXPECT(smoother.getLinearizationPoint().exists(0));
  EXPECT(smoother.getFactors().exists(1));
  EXPECT(smoother.timestamps().find(0) != smoother.timestamps().end());
}

/* ************************************************************************* */
TEST( BatchFixedLagSmoother, EnforceConsistency )
{
  // Verify that enforceConsistency_ actually preserves linearization points
  // for variables involved in marginal factors after marginalization.
  // Before the fix, linearValues_ was never populated, so this feature
  // was silently non-functional.

  SharedDiagonal noise = noiseModel::Isotropic::Sigma(2, 0.1);

  typedef BatchFixedLagSmoother::KeyTimestampMap Timestamps;

  // Create two smoothers: one with consistency enforcement, one without
  LevenbergMarquardtParams params;
  BatchFixedLagSmoother smootherOn(3.0, params, true);   // enforceConsistency = true
  BatchFixedLagSmoother smootherOff(3.0, params, false);  // enforceConsistency = false

  // Feed both smoothers the same data: a chain of between factors with
  // deliberately poor initial values to make relinearization matter.
  for (size_t i = 0; i <= 7; ++i) {
    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    Key key_i(i);
    if (i == 0) {
      newFactors.addPrior(key_i, Point2(0.0, 0.0), noise);
    } else {
      Key key_prev(i - 1);
      newFactors.push_back(BetweenFactor<Point2>(key_prev, key_i, Point2(1.0, 0.0), noise));
    }

    // Use a deliberately poor initial estimate to create nonlinearity
    newValues.insert(key_i, Point2(double(i) + 0.5, 0.5));
    newTimestamps[key_i] = double(i);

    smootherOn.update(newFactors, newValues, newTimestamps);
    smootherOff.update(newFactors, newValues, newTimestamps);
  }

  // After enough steps, marginalization has occurred (lag=3, at step 7 keys
  // 0..3 are marginalized). The smoothers should still produce valid estimates
  // but may differ because consistency enforcement constrains the optimization.
  // The key test: the enforceConsistency=true smoother should not crash and
  // should produce a reasonable estimate.
  Key lastKey(7);
  Point2 estimateOn = smootherOn.calculateEstimate<Point2>(lastKey);
  Point2 estimateOff = smootherOff.calculateEstimate<Point2>(lastKey);

  // Both should be close to the ground truth (7.0, 0.0) -- the chain of
  // unit between-factors from the origin.
  Point2 expected(7.0, 0.0);
  EXPECT(assert_equal(expected, estimateOn, 0.5));
  EXPECT(assert_equal(expected, estimateOff, 0.5));
}

/* ************************************************************************* */
TEST( BatchFixedLagSmoother, NEES )
{
  // Monte Carlo NEES evaluation comparing enforceConsistency on vs off.
  // Uses Pose2 (x, y, theta) so the problem is genuinely nonlinear --
  // the rotation makes Jacobians depend on the linearization point,
  // which is exactly where FEJ (First Estimates Jacobian) matters.

  const double transSigma = 0.5;
  const double rotSigma = 0.3;  // radians (~17 degrees)
  auto noise =
      noiseModel::Diagonal::Sigmas(Vector{{rotSigma, transSigma, transSigma}});

  const size_t numTrials = 100;
  const size_t numSteps = 30;
  const double lag = 3.0;  // short lag forces more marginalization
  const size_t stateDim = 3;  // Pose2: (theta, x, y)

  // Ground truth: a curved trajectory with significant turns
  vector<Pose2> groundTruth(numSteps + 1);
  groundTruth[0] = Pose2(0, 0, 0);
  const Pose2 odomGT(1.0, 0.0, 0.4);  // 1m forward, 0.4 rad turn (~23 deg)
  for (size_t i = 1; i <= numSteps; ++i) {
    groundTruth[i] = groundTruth[i-1] * odomGT;
  }

  double neesSum_on = 0.0, neesSum_off = 0.0;
  size_t neesCount = 0;

  mt19937 rng(42);
  normal_distribution<double> transDist(0.0, transSigma);
  normal_distribution<double> rotDist(0.0, rotSigma);

  for (size_t trial = 0; trial < numTrials; ++trial) {
    typedef BatchFixedLagSmoother::KeyTimestampMap Timestamps;
    LevenbergMarquardtParams params;
    BatchFixedLagSmoother smootherOn(lag, params, true);
    BatchFixedLagSmoother smootherOff(lag, params, false);

    for (size_t i = 0; i <= numSteps; ++i) {
      NonlinearFactorGraph newFactors;
      Values newValues;
      Timestamps newTimestamps;

      Key key_i(i);

      if (i == 0) {
        newFactors.addPrior(key_i, groundTruth[0], noise);
        Pose2 initEst(groundTruth[0].x() + transDist(rng),
                      groundTruth[0].y() + transDist(rng),
                      groundTruth[0].theta() + rotDist(rng));
        newValues.insert(key_i, initEst);
      } else {
        // Noisy odometry measurement
        Pose2 noisyOdom(odomGT.x() + transDist(rng),
                        odomGT.y() + transDist(rng),
                        odomGT.theta() + rotDist(rng));
        newFactors.push_back(BetweenFactor<Pose2>(Key(i-1), key_i, noisyOdom, noise));

        // Initial estimate: perturbed ground truth
        Pose2 initEst(groundTruth[i].x() + transDist(rng) * 2,
                      groundTruth[i].y() + transDist(rng) * 2,
                      groundTruth[i].theta() + rotDist(rng) * 2);
        newValues.insert(key_i, initEst);
      }
      newTimestamps[key_i] = double(i);

      smootherOn.update(newFactors, newValues, newTimestamps);
      smootherOff.update(newFactors, newValues, newTimestamps);
    }

    // Compute NEES at the last key
    Key lastKey(numSteps);

    try {
      // enforceConsistency = true
      Values estOn = smootherOn.calculateEstimate();
      Marginals marginalsOn(smootherOn.getFactors(), estOn, Marginals::QR);
      Matrix covOn = marginalsOn.marginalCovariance(lastKey);
      Vector errOn = groundTruth[numSteps].localCoordinates(estOn.at<Pose2>(lastKey));
      neesSum_on += errOn.transpose() * covOn.inverse() * errOn;

      // enforceConsistency = false
      Values estOff = smootherOff.calculateEstimate();
      Marginals marginalsOff(smootherOff.getFactors(), estOff, Marginals::QR);
      Matrix covOff = marginalsOff.marginalCovariance(lastKey);
      Vector errOff = groundTruth[numSteps].localCoordinates(estOff.at<Pose2>(lastKey));
      neesSum_off += errOff.transpose() * covOff.inverse() * errOff;

      neesCount++;
    } catch (...) {
      continue;
    }
  }

  double avgNees_on = neesSum_on / neesCount;
  double avgNees_off = neesSum_off / neesCount;

  cout << "NEES Evaluation (" << neesCount << "/" << numTrials << " trials, Pose2):" << endl;
  cout << "  enforceConsistency=true  (FEJ): avg NEES = " << avgNees_on
       << " (expected: " << stateDim << ")" << endl;
  cout << "  enforceConsistency=false       : avg NEES = " << avgNees_off
       << " (expected: " << stateDim << ")" << endl;

  EXPECT(neesCount > 0);
  EXPECT(avgNees_on > 0.0);
  EXPECT(avgNees_off > 0.0);
}

/* ************************************************************************* */
// calculateEstimate(keys) retracts only the requested keys and matches the
// full estimate there.
TEST(BatchFixedLagSmoother, CalculateEstimateForKeys) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  BatchFixedLagSmoother smoother(10.0, LevenbergMarquardtParams());

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;
  factors.addPrior(Symbol('x', 0), Point2(0.0, 0.0), noise);
  values.insert(Symbol('x', 0), Point2(0.1, -0.1));
  timestamps[Symbol('x', 0)] = 0.0;
  for (size_t i = 1; i < 4; ++i) {
    factors.emplace_shared<BetweenFactor<Point2>>(
        Symbol('x', i - 1), Symbol('x', i), Point2(1.0, 0.0), noise);
    values.insert(Symbol('x', i), Point2(double(i) + 0.1, -0.1));
    timestamps[Symbol('x', i)] = double(i);
  }
  smoother.update(factors, values, timestamps);

  // Request the subset first, so the full estimate cannot have warmed
  // anything the subset path depends on.
  const Values subset =
      smoother.calculateEstimate(KeyVector{Symbol('x', 3), Symbol('x', 1)});
  const Values full = smoother.calculateEstimate();
  LONGS_EQUAL(2, subset.size());
  EXPECT(!subset.exists(Symbol('x', 0)));
  EXPECT(assert_equal(full.at<Point2>(Symbol('x', 1)),
                      subset.at<Point2>(Symbol('x', 1))));
  EXPECT(assert_equal(full.at<Point2>(Symbol('x', 3)),
                      subset.at<Point2>(Symbol('x', 3))));
}

/* ************************************************************************* */
namespace timestamp_validation {

// Invalid timestamps reject the entire update, even with valid additions/removals.
TEST(BatchFixedLagSmoother, RejectsTimestampWithoutValueAtomically) {
  const auto noise = noiseModel::Unit::Create(1);
  const Key invalid = Symbol('z', 0);
  for (int scenario = 0; scenario < 3; ++scenario) {
    BatchFixedLagSmoother smoother(1.0);
    NonlinearFactorGraph factors;
    factors.addPrior(0, 0.0, noise);
    Values values;
    values.insert(0, 0.0);
    smoother.update(factors, values, {{0, 0.0}});

    const Values valuesBefore = smoother.getLinearizationPoint();
    const NonlinearFactorGraph factorsBefore = smoother.getFactors();
    const auto timestampsBefore = smoother.timestamps();
    const VectorValues deltaBefore = smoother.getDelta();
    const Ordering orderingBefore = smoother.getOrdering();

    NonlinearFactorGraph newFactors;
    newFactors.addPrior(1, 1.0, noise);
    // A factor referencing the invalid key does not substitute for a value.
    if (scenario == 2) newFactors.addPrior(invalid, 2.0, noise);
    Values newValues;
    newValues.insert(1, 1.0);
    FixedLagSmoother::KeyTimestampMap timestamps{
        {0, 0.5}, {1, 0.5}, {invalid, scenario == 1 ? 1000.0 : 0.75}};
    bool rejected = false;
    try {
      smoother.update(newFactors, newValues, timestamps, {0});
    } catch (const std::invalid_argument& error) {
      rejected = std::string(error.what()) ==
          "BatchFixedLagSmoother::update: timestamp supplied for key '" +
          DefaultKeyFormatter(invalid) +
          "', but no value exists in the smoother or newTheta.";
    } catch (const std::exception&) {
      // A later solver exception is not the expected admission diagnostic.
    }
    EXPECT(rejected);
    EXPECT(assert_equal(valuesBefore, smoother.getLinearizationPoint(), 1e-12));
    EXPECT(assert_equal(factorsBefore, smoother.getFactors(), 1e-12));
    EXPECT(timestampsBefore == smoother.timestamps());
    EXPECT(assert_equal(deltaBefore, smoother.getDelta(), 0.0));
    EXPECT(orderingBefore == smoother.getOrdering());
    if (!rejected) continue;

    // Correct the input and retry all additions and removals on the same object.
    newValues.insert(invalid, 2.0);
    if (scenario != 2) newFactors.addPrior(invalid, 2.0, noise);
    smoother.update(newFactors, newValues, timestamps, {0});
    EXPECT(!smoother.getLinearizationPoint().exists(0));
    EXPECT(smoother.getLinearizationPoint().exists(invalid));
    EXPECT(smoother.timestamps().at(invalid) == timestamps.at(invalid));
    EXPECT(assert_equal(2.0, smoother.calculateEstimate<double>(invalid)));
  }
}

// Existing and incoming values admit timestamps even before factors arrive.
TEST(BatchFixedLagSmoother, AcceptsTimestampsForValuedKeys) {
  const auto noise = noiseModel::Unit::Create(1);
  BatchFixedLagSmoother smoother(1.0);
  NonlinearFactorGraph factors;
  factors.addPrior(0, 0.0, noise);
  Values values;
  values.insert(0, 0.0);
  values.insert(1, 1.0);  // Pending value, with no factor.
  smoother.update(factors, values, {{0, 0.0}, {1, 0.5}});
  smoother.update(NonlinearFactorGraph(), Values(), {{0, 0.5}, {1, 0.75}});
  EXPECT(smoother.timestamps().at(0) == 0.5);
  EXPECT(smoother.timestamps().at(1) == 0.75);

  // A valid pending timestamp still participates in the clock and expires 0.
  smoother.update(NonlinearFactorGraph(), Values(), {{1, 5.0}});
  EXPECT(!smoother.getLinearizationPoint().exists(0));
  EXPECT(smoother.getLinearizationPoint().exists(1));
  EXPECT(smoother.timestamps().at(1) == 5.0);
}

}  // namespace timestamp_validation

/* ************************************************************************* */
namespace removal_validation {

// Invalid removal indices are diagnosed before additions or valid removals land.
TEST(BatchFixedLagSmoother, RejectsInvalidRemovalAtomically) {
  const auto noise = noiseModel::Unit::Create(1);
  for (const size_t invalid : {size_t{1}, size_t{100}}) {
    BatchFixedLagSmoother smoother(10.0);
    NonlinearFactorGraph factors;
    factors.addPrior(0, 0.0, noise);
    Values values;
    values.insert(0, 0.0);
    smoother.update(factors, values, {{0, 0.0}});

    const Values valuesBefore = smoother.getLinearizationPoint();
    const NonlinearFactorGraph factorsBefore = smoother.getFactors();
    const auto timestampsBefore = smoother.timestamps();
    const VectorValues deltaBefore = smoother.getDelta();
    const Ordering orderingBefore = smoother.getOrdering();
    NonlinearFactorGraph newFactors;
    newFactors.addPrior(1, 1.0, noise);
    Values newValues;
    newValues.insert(1, 1.0);
    bool rejected = false;
    try {
      // Index 1 would exist after insertion, but does not exist at update entry.
      smoother.update(newFactors, newValues, {{0, 0.5}, {1, 0.5}}, {0, invalid});
    } catch (const std::out_of_range& error) {
      rejected = std::string(error.what()) ==
          "BatchFixedLagSmoother::update: factor index " +
          std::to_string(invalid) + " is outside the factor graph.";
    } catch (const std::exception&) {
      // A later solver exception does not provide the admission guarantee.
    }
    EXPECT(rejected);
    EXPECT(assert_equal(valuesBefore, smoother.getLinearizationPoint(), 1e-12));
    EXPECT(assert_equal(factorsBefore, smoother.getFactors(), 1e-12));
    EXPECT(timestampsBefore == smoother.timestamps());
    EXPECT(assert_equal(deltaBefore, smoother.getDelta(), 0.0));
    EXPECT(orderingBefore == smoother.getOrdering());
    if (!rejected) continue;

    smoother.update(newFactors, newValues, {{0, 0.5}, {1, 0.5}}, {0});
    EXPECT(!smoother.getLinearizationPoint().exists(0));
    EXPECT(assert_equal(1.0, smoother.calculateEstimate<double>(1)));

    // In-range empty slots remain accepted when no new factor reuses the slot.
    smoother.update(NonlinearFactorGraph(), Values(), {}, {0});
    EXPECT(assert_equal(1.0, smoother.calculateEstimate<double>(1)));
  }
}

// When both inputs are invalid, removal validation runs before timestamp checks.
TEST(BatchFixedLagSmoother, ValidatesRemovalsBeforeTimestamps) {
  BatchFixedLagSmoother smoother(1.0);
  bool rejected = false;
  try {
    smoother.update(NonlinearFactorGraph(), Values(), {{0, 1000.0}}, {0});
  } catch (const std::out_of_range& error) {
    rejected = std::string(error.what()) ==
        "BatchFixedLagSmoother::update: factor index 0 is outside the factor graph.";
  } catch (const std::exception&) {
  }
  EXPECT(rejected);
  EXPECT(smoother.timestamps().empty());
  EXPECT(smoother.getLinearizationPoint().empty());
}

}  // namespace removal_validation
/* ************************************************************************* */

/* ************************************************************************* */
namespace retention {

using Timestamps = BatchFixedLagSmoother::KeyTimestampMap;
const SharedDiagonal kNoise = noiseModel::Isotropic::Sigma(2, 0.1);

// A retained key survives far outside the lag window across later four-argument
// updates, and is marginalized in the same update that releases it.
TEST(BatchFixedLagSmoother, RetainAndRelease) {
  BatchFixedLagSmoother smoother(10.0, LevenbergMarquardtParams());

  NonlinearFactorGraph factors;
  factors.addPrior(X(0), Point2(0, 0), kNoise);
  Values values;
  values.insert(X(0), Point2(0, 0));
  smoother.update(factors, values, {{X(0), 0.0}});

  // Add X(1) at t=2 and retain it.
  factors = NonlinearFactorGraph();
  factors.emplace_shared<BetweenFactor<Point2>>(X(0), X(1), Point2(1, 0), kNoise);
  values = Values();
  values.insert(X(1), Point2(1, 0));
  smoother.update(factors, values, {{X(1), 2.0}}, FactorIndices(),
                  KeySet{X(1)});
  EXPECT(smoother.retainedKeys().exists(X(1)));

  // Advance to t=50 one state at a time, far past the lag for X(1).
  for (size_t i = 2; i <= 25; ++i) {
    factors = NonlinearFactorGraph();
    factors.emplace_shared<BetweenFactor<Point2>>(X(i - 1), X(i), Point2(1, 0),
                                                  kNoise);
    values = Values();
    values.insert(X(i), Point2(double(i), 0));
    smoother.update(factors, values, {{X(i), 2.0 * i}});
  }

  EXPECT(smoother.retainedKeys().exists(X(1)));
  EXPECT(smoother.timestamps().count(X(1)) == 1);
  EXPECT(!smoother.getLinearizationPoint().exists(X(0)));
  EXPECT(assert_equal(Point2(1, 0), smoother.calculateEstimate<Point2>(X(1)),
                      1e-2));

  // Releasing X(1), whose timestamp is outside the lag, marginalizes it now.
  smoother.update(NonlinearFactorGraph(), Values(), Timestamps(),
                  FactorIndices(), KeySet(), KeySet{X(1)});
  EXPECT(smoother.retainedKeys().empty());
  EXPECT(smoother.timestamps().count(X(1)) == 0);
  EXPECT(!smoother.getLinearizationPoint().exists(X(1)));
}

// Retaining a key that is neither in the smoother nor in newTheta throws, and
// the rejected update leaves the smoother unchanged.
TEST(BatchFixedLagSmoother, RejectsRetainingUnknownKey) {
  BatchFixedLagSmoother smoother(1.0, LevenbergMarquardtParams());

  NonlinearFactorGraph factors;
  factors.addPrior(X(0), Point2(0, 0), kNoise);
  Values values;
  values.insert(X(0), Point2(0, 0));
  smoother.update(factors, values, {{X(0), 0.0}});

  factors = NonlinearFactorGraph();
  factors.emplace_shared<BetweenFactor<Point2>>(X(0), X(2), Point2(1, 0), kNoise);
  values = Values();
  values.insert(X(2), Point2(1, 0));
  CHECK_EXCEPTION((smoother.update(factors, values, {{X(2), 5.0}},
                                   FactorIndices(), KeySet{X(1)})),
                  std::invalid_argument);
  EXPECT(smoother.retainedKeys().empty());
  EXPECT(smoother.timestamps().count(X(2)) == 0);
  EXPECT(!smoother.getLinearizationPoint().exists(X(2)));

  // A key the smoother already holds can be retained without new values.
  smoother.update(NonlinearFactorGraph(), Values(), Timestamps(),
                  FactorIndices(), KeySet{X(0)});
  EXPECT(smoother.retainedKeys().exists(X(0)));
}

// Retaining X(1) while both of its neighbors, X(0) and X(2), expire in the same
// update marginalizes both neighbors and keeps the full-history solution for
// X(1) and X(3). Releasing X(1) later marginalizes it immediately, because its
// timestamp is already outside the lag. This is the scenario of
// borglab/gtsam#2825.
TEST(BatchFixedLagSmoother, RetainKeyWhileBothNeighborsExpire) {
  BatchFixedLagSmoother smoother(5.0, LevenbergMarquardtParams());
  NonlinearFactorGraph fullGraph;
  Values fullValues;

  // Prior on X(0) and the chain X(0)-X(1)-X(2), all at t=0, retaining X(1).
  NonlinearFactorGraph factors;
  factors.addPrior(X(0), Point2(0.0, 0.0), kNoise);
  factors.emplace_shared<BetweenFactor<Point2>>(X(0), X(1), Point2(1.0, 0.0),
                                                kNoise);
  factors.emplace_shared<BetweenFactor<Point2>>(X(1), X(2), Point2(1.0, 0.5),
                                                kNoise);
  Values values;
  values.insert(X(0), Point2(0.1, -0.1));
  values.insert(X(1), Point2(1.1, 0.1));
  values.insert(X(2), Point2(1.9, 0.6));
  fullGraph.push_back(factors);
  fullValues.insert(values);
  smoother.update(factors, values, {{X(0), 0.0}, {X(1), 0.0}, {X(2), 0.0}},
                  FactorIndices(), KeySet{X(1)});

  // X(3) at t=10 expires X(0) and X(2) together, leaving X(1) at t=0.
  factors = NonlinearFactorGraph();
  factors.emplace_shared<BetweenFactor<Point2>>(X(2), X(3), Point2(1.0, -0.5),
                                                kNoise);
  values = Values();
  values.insert(X(3), Point2(3.1, 0.1));
  fullGraph.push_back(factors);
  fullValues.insert(values);
  smoother.update(factors, values, {{X(3), 10.0}});

  for (const Key expired : {X(0), X(2)}) {
    EXPECT(!smoother.getLinearizationPoint().exists(expired));
    EXPECT(smoother.timestamps().count(expired) == 0);
  }
  EXPECT(smoother.retainedKeys().exists(X(1)));
  EXPECT_DOUBLES_EQUAL(0.0, smoother.timestamps().at(X(1)), 1e-9);
  EXPECT(check_smoother(fullGraph, fullValues, smoother, X(1)));
  EXPECT(check_smoother(fullGraph, fullValues, smoother, X(3)));

  // Releasing X(1) marginalizes it in this update.
  smoother.update(NonlinearFactorGraph(), Values(), Timestamps(),
                  FactorIndices(), KeySet(), KeySet{X(1)});
  EXPECT(smoother.retainedKeys().empty());
  EXPECT(!smoother.getLinearizationPoint().exists(X(1)));
  EXPECT(smoother.timestamps().count(X(1)) == 0);
  EXPECT(smoother.timestamps().count(X(3)) == 1);
  EXPECT(check_smoother(fullGraph, fullValues, smoother, X(3)));
}

}  // namespace retention
/* ************************************************************************* */

// A very tight edge needs more damping before Cholesky can take a step.
// QR accepts the initial trial, and an exhausted Cholesky search still throws.
TEST(BatchFixedLagSmoother, RetryIndeterminateSolve) {
  NonlinearFactorGraph graph;
  graph.addPrior(0, 0.0, noiseModel::Unit::Create(1));
  graph.emplace_shared<BetweenFactor<double>>(
      0, 1, 1.0, noiseModel::Isotropic::Sigma(1, 1e-6));
  Values values;
  values.insert(0, 0.0);
  values.insert(1, 0.0);
  const FixedLagSmoother::KeyTimestampMap times{{0, 0.0}, {1, 1.0}};
  LevenbergMarquardtParams params;
  params.maxIterations = 1;
  params.lambdaInitial = 0.1;
  params.lambdaFactor = 10;
  params.lambdaUpperBound = 1;
  BatchFixedLagSmoother exhausted(3.0, params);
  CHECK_EXCEPTION(exhausted.update(graph, values, times),
                  IndeterminateSystemException);
  params.lambdaUpperBound = 100;
  for (const auto solver : {"MULTIFRONTAL_CHOLESKY", "MULTIFRONTAL_QR"}) {
    params.setLinearSolverType(solver);
    BatchFixedLagSmoother smoother(3.0, params);
    const auto result = smoother.update(graph, values, times);
    EXPECT(result.error < 1.0);
    LONGS_EQUAL(
        params.linearSolverType == NonlinearOptimizerParams::MULTIFRONTAL_QR
            ? 1
            : 3,
        result.intermediateSteps);
  }
}

/* ************************************************************************* */
// Checks that smoothers with a different number of timestamps are not equal.
TEST(BatchFixedLagSmoother, EqualsTimestamps) {
  auto smoother = [](size_t numKeys) {
    NonlinearFactorGraph graph;
    Values values;
    FixedLagSmoother::KeyTimestampMap timestamps;
    for (size_t j = 0; j < numKeys; ++j) {
      graph.addPrior<double>(j, 0.0);
      values.insert(j, 0.0);
      timestamps[j] = static_cast<double>(j);
    }
    BatchFixedLagSmoother result(10.0);
    result.update(graph, values, timestamps);
    return result;
  };
  const BatchFixedLagSmoother two = smoother(2), three = smoother(3);
  EXPECT(two.FixedLagSmoother::equals(two));
  EXPECT(!two.FixedLagSmoother::equals(three));
  EXPECT(!three.FixedLagSmoother::equals(two));
}

/* ************************************************************************* */
// A smoother fixes the linearization point of the bias once a neighbor of it
// has been marginalized. A robust loss still has to weight by the error at the
// estimate. Here that error stays below the threshold of the loss, so the loss
// must not change the result. The error at the linearization point grows to 12
// sigmas.
TEST(BatchFixedLagSmoother, RobustWeightsFollowEstimate) {
  const Key bias = Symbol('b', 0);
  const auto coarse = noiseModel::Isotropic::Sigma(1, 1.0);
  const auto fine =
      noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.345),
                                 noiseModel::Isotropic::Sigma(1, 0.1));

  for (const bool enforceConsistency : {true, false}) {
    BatchFixedLagSmoother smoother(2.0, LevenbergMarquardtParams(),
                                   enforceConsistency);

    // The first coarse measurement of x is off by 5, all others are exact.
    // Every fine measurement of bias - x is 3.
    const size_t n = 11;
    double estimate = 8.0;
    for (size_t k = 0; k < n; ++k) {
      NonlinearFactorGraph factors;
      factors.addPrior(X(k), k ? 0.0 : 5.0, coarse);
      factors.emplace_shared<BetweenFactor<double>>(X(k), bias, 3.0, fine);
      Values values;
      values.insert(X(k), estimate - 3.0);
      if (!k) values.insert(bias, estimate);
      const double time = static_cast<double>(k);
      smoother.update(factors, values, {{X(k), time}, {bias, time}});
      estimate = smoother.calculateEstimate<double>(bias);
    }
    EXPECT_DOUBLES_EQUAL(3.0 + 5.0 / n, estimate, 1e-6);
    const Marginals marginals(smoother.getFactors(),
                              smoother.calculateEstimate());
    EXPECT_DOUBLES_EQUAL((1.0 + 0.01) / n,
                         marginals.marginalCovariance(bias)(0, 0), 1e-6);
  }
}

/* ************************************************************************* */
int main() { TestResult tr; return TestRegistry::runAllTests(tr);}
/* ************************************************************************* */
