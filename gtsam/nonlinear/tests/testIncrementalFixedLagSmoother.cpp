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

#include <gtsam/base/debug.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Key.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/dataset.h>  // For writeG2o
#include <gtsam/nonlinear/BayesTreeMarginalizationHelper.h>
#include <gtsam/nonlinear/IncrementalFixedLagSmoother.h>

#include <CppUnitLite/TestHarness.h>

// #include <algorithm>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace std;
using namespace gtsam;
using symbol_shorthand::X;
using BetweenPoint2 = BetweenFactor<Point2>;

/* ************************************************************************* */
bool check_smoother(const NonlinearFactorGraph& fullgraph,
                    const Values& fullinit,
                    const IncrementalFixedLagSmoother& smoother,
                    const Key& key) {
  GaussianFactorGraph linearized = *fullgraph.linearize(fullinit);
  VectorValues delta = linearized.optimize();
  Values fullfinal = fullinit.retract(delta);

  Point2 expected = fullfinal.at<Point2>(key);
  Point2 actual = smoother.calculateEstimate<Point2>(key);

  return assert_equal(expected, actual);
}

/* ************************************************************************* */
void PrintSymbolicTreeHelper(const ISAM2Clique::shared_ptr& clique,
                             const std::string indent = "") {
  // Print the current clique
  std::cout << indent << "P( ";
  for (Key key : clique->conditional()->frontals()) {
    std::cout << DefaultKeyFormatter(key) << " ";
  }
  if (clique->conditional()->nrParents() > 0) std::cout << "| ";
  for (Key key : clique->conditional()->parents()) {
    std::cout << DefaultKeyFormatter(key) << " ";
  }
  std::cout << ")" << std::endl;

  // Recursively print all of the children
  for (const ISAM2Clique::shared_ptr& child : clique->children) {
    PrintSymbolicTreeHelper(child, indent + " ");
  }
}

/* ************************************************************************* */
void PrintSymbolicTree(const ISAM2& isam, const std::string& label) {
  std::cout << label << std::endl;
  if (!isam.roots().empty()) {
    for (const ISAM2::sharedClique& root : isam.roots()) {
      PrintSymbolicTreeHelper(root);
    }
  } else
    std::cout << "{Empty Tree}" << std::endl;
}

/* ************************************************************************* */
bool FactorInvolvesKey(const NonlinearFactor::shared_ptr& factor, Key key) {
  if (!factor) return false;
  const KeyVector& keys = factor->keys();
  return std::find(keys.begin(), keys.end(), key) != keys.end();
}

/* ************************************************************************* */
TEST(IncrementalFixedLagSmoother, UpdateResultMarginalizationMetadata) {
  // With smootherLag=2, keys with timestamp < (currentTime - lag) are
  // marginalized. Adding X(3) at t=3 marginalizes X(0) at t=0.
  SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  typedef IncrementalFixedLagSmoother::KeyTimestampMap Timestamps;
  IncrementalFixedLagSmoother smoother(2.0, ISAM2Params());

  auto addOdometry = [&](size_t from, size_t to, double timestamp) {
    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;
    if (from == to) {
      newFactors.addPrior(X(to), Point2(0.0, 0.0), noise);
    } else {
      newFactors.emplace_shared<BetweenPoint2>(X(from), X(to), Point2(1.0, 0.0),
                                               noise);
    }
    newValues.insert(X(to), Point2(double(to), 0.0));
    newTimestamps[X(to)] = timestamp;
    return smoother.update(newFactors, newValues, newTimestamps);
  };

  FixedLagSmoother::Result result = addOdometry(0, 0, 0.0);
  EXPECT(result.keysOfDeletedNodes.empty());
  EXPECT(result.marginalFactorIndices.empty());
  EXPECT(result.deletedFactorIndices.empty());

  result = addOdometry(0, 1, 1.0);
  EXPECT(result.keysOfDeletedNodes.empty());
  EXPECT(result.marginalFactorIndices.empty());
  EXPECT(result.deletedFactorIndices.empty());

  result = addOdometry(1, 2, 2.0);
  EXPECT(result.keysOfDeletedNodes.empty());
  EXPECT(result.marginalFactorIndices.empty());
  EXPECT(result.deletedFactorIndices.empty());

  const NonlinearFactorGraph factorsBeforeMarginalization = smoother.getFactors();
  result = addOdometry(2, 3, 3.0);

  // keysOfDeletedNodes
  LONGS_EQUAL(1, result.keysOfDeletedNodes.size());
  EXPECT(result.keysOfDeletedNodes.exists(X(0)));
  EXPECT(result.getKeysOfDeletedNodes().exists(X(0)));
  // every expired key had a factor here, so nothing was reaped as pending
  EXPECT(result.expiredPendingKeys.empty());
  EXPECT(result.getExpiredPendingKeys().empty());

  // Marginalized key removed from the smoother state
  EXPECT(!smoother.getLinearizationPoint().exists(X(0)));
  EXPECT(smoother.timestamps().find(X(0)) == smoother.timestamps().end());

  // deletedFactorIndices: slots cleared and referred to factors on X(0)
  CHECK(result.deletedFactorIndices.size() > 0);
  for (size_t index : result.deletedFactorIndices) {
    EXPECT(!smoother.getFactors()[index]);
    EXPECT(FactorInvolvesKey(factorsBeforeMarginalization[index], X(0)));
  }
  EXPECT(result.getDeletedFactorIndices() == result.deletedFactorIndices);

  // marginalFactorIndices: new summary factors added, not involving X(0)
  CHECK(result.marginalFactorIndices.size() > 0);
  for (size_t index : result.marginalFactorIndices) {
    const auto& factor = smoother.getFactors()[index];
    EXPECT(factor);
    EXPECT(!FactorInvolvesKey(factor, X(0)));
  }
  EXPECT(result.getMarginalFactorIndices() == result.marginalFactorIndices);

  // Remaining keys still estimated
  EXPECT(smoother.getLinearizationPoint().exists(X(1)));
  EXPECT(smoother.getLinearizationPoint().exists(X(2)));
  EXPECT(smoother.getLinearizationPoint().exists(X(3)));
}

/* ************************************************************************* */
TEST(IncrementalFixedLagSmoother, Example) {
  // Test the IncrementalFixedLagSmoother in a pure linear environment. Thus,
  // full optimization and the IncrementalFixedLagSmoother should be identical
  // (even with the linearized approximations at the end of the smoothing lag)

  SETDEBUG("IncrementalFixedLagSmoother update", true);

  // Set up parameters
  SharedDiagonal odoNoise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  SharedDiagonal loopNoise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));

  // Create a Fixed-Lag Smoother
  typedef IncrementalFixedLagSmoother::KeyTimestampMap Timestamps;
  IncrementalFixedLagSmoother smoother(12.0, ISAM2Params());

  // Create containers to keep the full graph
  Values fullinit;
  NonlinearFactorGraph fullgraph;

  // i keeps track of the time step
  size_t i = 0;

  // Add a prior at time 0 and update the HMF
  {
    Key key0 = X(0);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    newFactors.addPrior(key0, Point2(0.0, 0.0), odoNoise);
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
  while (i <= 5) {
    Key key1 = X(i - 1);
    Key key2 = X(i);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    newFactors.emplace_shared<BetweenPoint2>(key1, key2, Point2(1.0, 0.0),
                                             odoNoise);
    newValues.insert(key2, Point2(double(i) + 0.1, -0.1));
    newTimestamps[key2] = double(i);

    fullgraph.push_back(newFactors);
    fullinit.insert(newValues);

    // Update the smoother
    smoother.update(newFactors, newValues, newTimestamps);

    // Check
    CHECK(check_smoother(fullgraph, fullinit, smoother, key2));

    ++i;
  }

  // Add odometry from time 5 to 6 to the HMF and a loop closure at time 5 to
  // the TSM
  {
    // Add the odometry factor to the HMF
    Key key1 = X(i - 1);
    Key key2 = X(i);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    newFactors.emplace_shared<BetweenPoint2>(key1, key2, Point2(1.0, 0.0),
                                             odoNoise);
    newFactors.emplace_shared<BetweenPoint2>(X(2), X(5), Point2(3.5, 0.0),
                                             loopNoise);
    newValues.insert(key2, Point2(double(i) + 0.1, -0.1));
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
  while (i <= 15) {
    Key key1 = X(i - 1);
    Key key2 = X(i);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    // Add the odometry factor twice to ensure the removeFactor test below
    // works, where we need to keep the connectivity of the graph.
    newFactors.emplace_shared<BetweenPoint2>(key1, key2, Point2(1.0, 0.0),
                                             odoNoise);
    newFactors.emplace_shared<BetweenPoint2>(key1, key2, Point2(1.0, 0.0),
                                             odoNoise);
    newValues.insert(key2, Point2(double(i) + 0.1, -0.1));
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
    Key key1 = X(i - 1);
    Key key2 = X(i);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    // add 2 odometry factors
    newFactors.emplace_shared<BetweenPoint2>(key1, key2, Point2(1.0, 0.0),
                                             odoNoise);
    newFactors.emplace_shared<BetweenPoint2>(key1, key2, Point2(1.0, 0.0),
                                             odoNoise);
    newValues.insert(key2, Point2(double(i) + 0.1, -0.1));
    newTimestamps[key2] = double(i);
    ++i;

    fullgraph.push_back(newFactors);
    fullinit.insert(newValues);

    // Update the smoother
    smoother.update(newFactors, newValues, newTimestamps);

    // Check
    CHECK(check_smoother(fullgraph, fullinit, smoother, key2));

    // now remove one of the two and try again
    // empty values and new factors for fake update in which we only remove
    // factors
    NonlinearFactorGraph emptyNewFactors;
    Values emptyNewValues;
    Timestamps emptyNewTimestamps;

    size_t factorIndex =
        25;  // any index that does not break connectivity of the graph
    FactorIndices factorToRemove;
    factorToRemove.push_back(factorIndex);

    const NonlinearFactorGraph smootherFactorsBeforeRemove =
        smoother.getFactors();

    std::cout << "fullgraph.size() = " << fullgraph.size() << std::endl;
    std::cout << "smootherFactorsBeforeRemove.size() = "
              << smootherFactorsBeforeRemove.size() << std::endl;

    // remove factor
    smoother.update(emptyNewFactors, emptyNewValues, emptyNewTimestamps,
                    factorToRemove);

    // Note: the following test (checking that the number of factor is reduced
    // by 1) fails  since we are not reusing slots, hence also when removing a
    // factor we do not change the size of the factor graph size_t
    // nrFactorsAfterRemoval = smoother.getFactors().size();
    // DOUBLES_EQUAL(nrFactorsBeforeRemoval-1, nrFactorsAfterRemoval, 1e-5);

    // check that the factors in the smoother are right
    NonlinearFactorGraph actual = smoother.getFactors();
    for (size_t i = 0; i < smootherFactorsBeforeRemove.size(); i++) {
      // check that the factors that were not removed are there
      if (smootherFactorsBeforeRemove[i] && i != factorIndex) {
        EXPECT(smootherFactorsBeforeRemove[i]->equals(*actual[i]));
      } else {  // while the factors that were not there or were removed are no
                // longer there
        EXPECT(!actual[i]);
      }
    }
  }

  {
    SETDEBUG("BayesTreeMarginalizationHelper", true);
    PrintSymbolicTree(smoother.getISAM2(),
                      "Bayes Tree Before marginalization test:");

    // Do pressure test on marginalization. Enlarge max_i to enhance the test.
    const int max_i = 500;
    while (i <= max_i) {
      Key key_0 = X(i);
      Key key_1 = X(i - 1);
      Key key_2 = X(i - 2);
      Key key_3 = X(i - 3);
      Key key_4 = X(i - 4);
      Key key_5 = X(i - 5);
      Key key_6 = X(i - 6);
      Key key_7 = X(i - 7);
      Key key_8 = X(i - 8);
      Key key_9 = X(i - 9);
      Key key_10 = X(i - 10);

      NonlinearFactorGraph newFactors;
      Values newValues;
      Timestamps newTimestamps;

      // To make a complex graph
      const Point2 z(1.0, 0.0);
      newFactors.emplace_shared<BetweenPoint2>(key_1, key_0, z, odoNoise);
      if (i % 2 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_2, key_1, z, odoNoise);
      if (i % 3 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_3, key_2, z, odoNoise);
      if (i % 4 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_4, key_3, z, odoNoise);
      if (i % 5 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_5, key_4, z, odoNoise);
      if (i % 6 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_6, key_5, z, odoNoise);
      if (i % 7 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_7, key_6, z, odoNoise);
      if (i % 8 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_8, key_7, z, odoNoise);
      if (i % 9 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_9, key_8, z, odoNoise);
      if (i % 10 == 0)
        newFactors.emplace_shared<BetweenPoint2>(key_10, key_9, z, odoNoise);

      newValues.insert(key_0, Point2(double(i) + 0.1, -0.1));
      newTimestamps[key_0] = double(i);

      fullgraph.push_back(newFactors);
      fullinit.insert(newValues);

      // Update the smoother
      smoother.update(newFactors, newValues, newTimestamps);

      // Check
      CHECK(check_smoother(fullgraph, fullinit, smoother, key_0));
      PrintSymbolicTree(
          smoother.getISAM2(),
          "Bayes Tree marginalization test: i = " + std::to_string(i));

      ++i;
    }
  }
}

// A pending value remains available for a factor that arrives within the lag.
TEST(IncrementalFixedLagSmoother, ConnectsPendingValueBeforeItAgesOut) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(1.0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;

  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  values.insert(X(1), Point2(1.0, 0.0));
  timestamps[X(0)] = 0.0;
  timestamps[X(1)] = 1.0;
  smoother.update(factors, values, timestamps);

  EXPECT(smoother.getLinearizationPoint().exists(X(1)));
  EXPECT(smoother.timestamps().find(X(1)) != smoother.timestamps().end());

  factors.resize(0);
  values.clear();
  timestamps.clear();
  factors.emplace_shared<BetweenPoint2>(X(0), X(1), Point2(1.0, 0.0), noise);
  smoother.update(factors, values, timestamps);

  EXPECT(smoother.getLinearizationPoint().exists(X(1)));
  EXPECT(!smoother.getISAM2().getVariableIndex().empty(X(1)));
}

/* ************************************************************************* */
// Both constructors keep the default of reusing the slots of removed factors,
// unless given other iSAM2 parameters, and use the default options.
TEST(IncrementalFixedLagSmoother, Params) {
  EXPECT(IncrementalFixedLagSmoother().params().findUnusedFactorSlots);
  EXPECT(IncrementalFixedLagSmoother(1.0, ISAM2Params())
             .smootherParams()
             .newestKeysLast);
  IncrementalFixedLagSmootherParams params;
  EXPECT(params.isam2.findUnusedFactorSlots);
  EXPECT(params.newestKeysLast);
  params.newestKeysLast = false;
  EXPECT(!IncrementalFixedLagSmoother(1.0, params)
              .smootherParams()
              .newestKeysLast);
  EXPECT(
      IncrementalFixedLagSmoother(1.0, params).params().findUnusedFactorSlots);
  EXPECT(!IncrementalFixedLagSmoother(1.0, ISAM2Params())
              .params()
              .findUnusedFactorSlots);
}

/* ************************************************************************* */
// By default, the newest variables stay at the root of the Bayes tree, also
// in updates that marginalize and in updates without new factors.
TEST(IncrementalFixedLagSmoother, NewestKeysLast) {
  using symbol_shorthand::V;
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(5.0);
  const auto depth = [&](Key key) {
    size_t levels = 0;
    for (auto clique = smoother.getISAM2()[key]; clique->parent();
         clique = clique->parent()) {
      ++levels;
    }
    return levels;
  };

  // Two variables per step, linked to each other and to the previous step.
  for (size_t i = 0; i < 20; ++i) {
    NonlinearFactorGraph factors;
    Values values;
    FixedLagSmoother::KeyTimestampMap timestamps;
    values.insert(X(i), Point2(0.0, 0.0));
    values.insert(V(i), Point2(0.0, 0.0));
    timestamps[X(i)] = static_cast<double>(i);
    timestamps[V(i)] = static_cast<double>(i);
    factors.emplace_shared<BetweenPoint2>(X(i), V(i), Point2(0.0, 0.0), noise);
    if (i == 0) {
      factors.addPrior(X(0), Point2(0.0, 0.0), noise);
    } else {
      factors.emplace_shared<BetweenPoint2>(X(i - 1), X(i), Point2(0.0, 0.0),
                                            noise);
      factors.emplace_shared<BetweenPoint2>(V(i - 1), V(i), Point2(0.0, 0.0),
                                            noise);
      factors.emplace_shared<BetweenPoint2>(X(i - 1), V(i), Point2(0.0, 0.0),
                                            noise);
    }
    smoother.update(factors, values, timestamps);
    EXPECT_LONGS_EQUAL(0, depth(X(i)));
    smoother.update();
    EXPECT_LONGS_EQUAL(0, depth(X(i)));
  }
}

// A pending value with no factor is removed once it leaves the lag window.
TEST(IncrementalFixedLagSmoother, ReapsPendingValueAfterLag) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(1.0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;

  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  values.insert(X(1), Point2(1.0, 0.0));
  timestamps[X(0)] = 0.0;
  timestamps[X(1)] = 1.0;
  smoother.update(factors, values, timestamps);

  factors.resize(0);
  values.clear();
  timestamps.clear();
  factors.addPrior(X(2), Point2(2.0, 0.0), noise);
  values.insert(X(2), Point2(2.0, 0.0));
  timestamps[X(2)] = 3.0;
  const FixedLagSmoother::Result result =
      smoother.update(factors, values, timestamps);

  EXPECT(!smoother.getLinearizationPoint().exists(X(1)));
  EXPECT(smoother.getLinearizationPoint().exists(X(2)));
  EXPECT(smoother.timestamps().find(X(1)) == smoother.timestamps().end());

  // The result reports the reaped pending key, so a caller holding queued
  // measurements for X(1) can drop them without diffing the estimate. X(0)
  // had a factor and was marginalized instead, so it is reported separately.
  LONGS_EQUAL(1, result.expiredPendingKeys.size());
  EXPECT(result.expiredPendingKeys.exists(X(1)));
  EXPECT(result.getExpiredPendingKeys().exists(X(1)));
  EXPECT(!result.keysOfDeletedNodes.exists(X(1)));
  EXPECT(result.keysOfDeletedNodes.exists(X(0)));
}

// A timestamp naming no value -- neither an existing one nor one supplied in
// this update -- is rejected with an error identifying the key, before any
// state is mutated. The invalid entry arrives mixed with valid factors, values
// and timestamps, and sorts after them, so a partially mutating implementation
// cannot pass; rejection must be atomic. No timestamp is retained, so the
// retry supplies the value together with the same timestamp.
TEST(IncrementalFixedLagSmoother, TimestampWithoutValueOrFactor) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(1.0);
  const Key invalid = Symbol('z', 0);  // sorts after X(1) in the map

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;

  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  timestamps[X(0)] = 0.0;
  smoother.update(factors, values, timestamps);

  const Values before = smoother.calculateEstimate();
  const NonlinearFactorGraph factorsBefore = smoother.getFactors();
  const FixedLagSmoother::KeyTimestampMap timestampsBefore =
      smoother.timestamps();

  // Valid input for X(1) plus one timestamp with no value anywhere.
  factors.resize(0);
  values.clear();
  timestamps.clear();
  factors.emplace_shared<BetweenPoint2>(X(0), X(1), Point2(1.0, 0.0), noise);
  values.insert(X(1), Point2(1.0, 0.0));
  timestamps[X(1)] = 0.5;
  timestamps[invalid] = 0.75;  // no value, no factor
  bool rejectedNamingTheKey = false;
  try {
    smoother.update(factors, values, timestamps);
  } catch (const std::invalid_argument& e) {
    rejectedNamingTheKey =
        std::string(e.what()).find(DefaultKeyFormatter(invalid)) !=
        std::string::npos;
  }
  EXPECT(rejectedNamingTheKey);

  // Atomic: the valid parts of the rejected update must not have landed.
  EXPECT(assert_equal(before, smoother.calculateEstimate(), 0.0));
  EXPECT(assert_equal(factorsBefore, smoother.getFactors(), 0.0));
  EXPECT(timestampsBefore == smoother.timestamps());
  EXPECT(!smoother.getLinearizationPoint().exists(X(1)));

  // The corrected retry supplies the missing value, with the previously
  // rejected timestamp still present: both must be accepted together.
  values.insert(invalid, Point2(9.0, 9.0));
  smoother.update(factors, values, timestamps);
  EXPECT(smoother.getLinearizationPoint().exists(X(1)));
  EXPECT(smoother.getLinearizationPoint().exists(invalid));
  DOUBLES_EQUAL(0.75, smoother.timestamps().at(invalid), 0.0);
  DOUBLES_EQUAL(0.5, smoother.timestamps().at(X(1)), 0.0);
}

/* ************************************************************************* */
namespace seeded_cleanup {

// Timestamps naming no value are rejected at admission, so #2769's cleanup
// branch is publicly unreachable. This subclass seeds that state directly, for
// the tests that exercise the cleanup itself.
class TestableIncrementalFixedLagSmoother : public IncrementalFixedLagSmoother {
 public:
  using IncrementalFixedLagSmoother::IncrementalFixedLagSmoother;
  void injectTimestampForTest(Key key, double timestamp) {
    KeyTimestampMap timestamps{{key, timestamp}};
    updateKeyTimestampMap(timestamps);
  }
};

// #2769's cleanup of an aged timestamp-only key, in the connected graph shape.
// Admission now rejects such input, so the state is seeded directly and
// asserted present before ageing, keeping the test non-vacuous.
TEST(IncrementalFixedLagSmoother, SeededTimestampWithoutValueIsCleanedUp) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  TestableIncrementalFixedLagSmoother smoother(1.0);
  const Key phantom = Symbol('p', 0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;

  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  timestamps[X(0)] = 0.0;
  smoother.update(factors, values, timestamps);

  smoother.injectTimestampForTest(phantom, 0.0);
  EXPECT(smoother.timestamps().find(phantom) != smoother.timestamps().end());

  // X(1) is joined to X(0), so marginalizing X(0) leaves a marginal factor.
  factors.resize(0);
  values.clear();
  timestamps.clear();
  factors.emplace_shared<BetweenPoint2>(X(0), X(1), Point2(1.0, 0.0), noise);
  values.insert(X(1), Point2(1.0, 0.0));
  timestamps[X(1)] = 5.0;
  smoother.update(factors, values, timestamps);

  EXPECT(smoother.timestamps().find(phantom) == smoother.timestamps().end());
  EXPECT(!smoother.getLinearizationPoint().exists(phantom));
  EXPECT(smoother.getLinearizationPoint().exists(X(1)));
  EXPECT(!smoother.getLinearizationPoint().exists(X(0)));  // marginalized
}

// The same seeded phantom key, but the following variable is in its own
// connected component. The cleanup reached a different failure from the
// connected case, so both graph shapes stay covered. Seeded and asserted
// present before ageing, since admission now rejects this input.
TEST(IncrementalFixedLagSmoother, TimestampWithoutValueOrFactorDisconnected) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  TestableIncrementalFixedLagSmoother smoother(1.0);
  const Key phantom = Symbol('p', 0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;

  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  timestamps[X(0)] = 0.0;
  smoother.update(factors, values, timestamps);

  smoother.injectTimestampForTest(phantom, 0.0);
  EXPECT(smoother.timestamps().find(phantom) != smoother.timestamps().end());

  // No factor links X(1) to X(0).
  factors.resize(0);
  values.clear();
  timestamps.clear();
  factors.addPrior(X(1), Point2(1.0, 0.0), noise);
  values.insert(X(1), Point2(1.0, 0.0));
  timestamps[X(1)] = 5.0;
  smoother.update(factors, values, timestamps);

  EXPECT(smoother.timestamps().find(phantom) == smoother.timestamps().end());
  EXPECT(smoother.getLinearizationPoint().exists(X(1)));
}

// A key with a value but no factor is still reaped, not treated as stale, and
// both partition arms are exercised in the same update. The stale entry is
// seeded and asserted present before ageing, since admission now rejects it.
TEST(IncrementalFixedLagSmoother, PendingValueStillReapedAlongsideStaleKey) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  TestableIncrementalFixedLagSmoother smoother(1.0);
  const Key phantom = Symbol('p', 0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;

  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  values.insert(X(1), Point2(1.0, 0.0));  // value, no factor -> pending
  timestamps[X(0)] = 0.0;
  timestamps[X(1)] = 0.0;
  smoother.update(factors, values, timestamps);

  smoother.injectTimestampForTest(phantom,
                                  0.0);  // no value, no factor -> stale
  EXPECT(smoother.getLinearizationPoint().exists(X(1)));
  EXPECT(smoother.timestamps().find(X(1)) != smoother.timestamps().end());
  EXPECT(smoother.timestamps().find(phantom) != smoother.timestamps().end());

  factors.resize(0);
  values.clear();
  timestamps.clear();
  factors.addPrior(X(2), Point2(2.0, 0.0), noise);
  values.insert(X(2), Point2(2.0, 0.0));
  timestamps[X(2)] = 5.0;
  smoother.update(factors, values, timestamps);

  EXPECT(!smoother.getLinearizationPoint().exists(X(1)));  // reaped
  EXPECT(smoother.timestamps().find(X(1)) == smoother.timestamps().end());
  EXPECT(smoother.timestamps().find(phantom) == smoother.timestamps().end());
}

}  // namespace seeded_cleanup
/* ************************************************************************* */

// A clique-less key should be named rather than failing inside the Bayes tree
// with a message that identifies neither the key nor the caller.
TEST(BayesTreeMarginalizationHelper, MissingCliqueNamesTheKey) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(10.0);
  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;
  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  timestamps[X(0)] = 0.0;
  smoother.update(factors, values, timestamps);

  const KeyVector absent{Symbol('z', 9)};
  bool named = false;
  try {
    BayesTreeMarginalizationHelper<ISAM2>::gatherAdditionalKeysToReEliminate(
        smoother.getISAM2(), absent);
  } catch (const std::out_of_range& e) {
    named = std::string(e.what()).find("z9") != std::string::npos;
  }
  EXPECT(named);
}

/* ************************************************************************* */
TEST( IncrementalFixedLagSmoother, ExampleWithFactorRemoval )
{
  // Test the IncrementalFixedLagSmoother in a pure linear environment. Thus, full optimization and
  // the IncrementalFixedLagSmoother should be identical (even with the linearized approximations at
  // the end of the smoothing lag)

  SETDEBUG("IncrementalFixedLagSmoother update", true);

  // Set up parameters
  SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));

  // Create a Fixed-Lag Smoother
  typedef IncrementalFixedLagSmoother::KeyTimestampMap Timestamps;
  IncrementalFixedLagSmoother smoother(5.0, ISAM2Params());

  // Create containers to keep the full graph
  Values fullinit;
  NonlinearFactorGraph fullgraph;

  // i keeps track of the time step
  size_t i = 0;

  // Add a prior at time 0 and update the HMF
  {
    Key key0 = X(0);

    NonlinearFactorGraph newFactors;
    Values newValues;
    Timestamps newTimestamps;

    newFactors.addPrior(key0, Point2(0.0, 0.0), noise);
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

  FactorIndices factorsToRemove;
  size_t ref_i = 0;
  Key prev_key = 0;

  // The lambda below helps to set up a usage pattern of the smoother where we
  // add new values and update at a certain frequency, but do not keep all added
  // values in the smoother in the long term. This is achieved by storing the
  // indices of the new factors being added, and using them to remove the
  // factors later. The removal of factors may cause keys to become unused and
  // be removed from the smoother.
  const auto add_x_check_keep_every_y = [&](size_t num_new_values,
                                      size_t keep_every) {
    for (size_t j = 0; j < num_new_values; ++j) {
      Key key1 = X(ref_i);
      Key key2 = X(i);

      NonlinearFactorGraph newFactors;
      Values newValues;
      Timestamps newTimestamps;

      newFactors.push_back(
          BetweenFactor<Point2>(key1, key2, Point2(i - ref_i, 0.0), noise));
      newFactors.addPrior(key2, Point2(double(i), 0.0), noise);
      newValues.insert(key2, Point2(double(i) + 0.1, -0.1));
      newTimestamps[key2] = double(i);

      auto fullNewFactorIndices = fullgraph.add_factors(newFactors);
      fullinit.insert(newValues);

      // Update the smoother
      smoother.update(newFactors, newValues, newTimestamps, factorsToRemove);

      // Check that removed factors are not there.
      //
      // NOTE: this test only work when factor slots are not being reused.
      const NonlinearFactorGraph& actual = smoother.getFactors();
      for (auto factor_i : factorsToRemove) {
        EXPECT(not actual[factor_i]);
      }

      if (not factorsToRemove.empty()) {
        // Check that the previously added value is not in the smoother
        // anymore.
        EXPECT(not smoother.getLinearizationPoint().exists(prev_key));
      }

      // Store indexes of new factors so we're able to remove them later, if
      // needed.
      factorsToRemove = smoother.getISAM2Result().newFactorsIndices;

      // Check
      CHECK(check_smoother(fullgraph, fullinit, smoother, key2));

      // Decide if we want to keep the new value in the smoother
      if ((j + 1) % keep_every == 0) {
        // We want to keep it. Clear factorsToRemove so newValue stays
        // connected to the graph.
        factorsToRemove.clear();
        // Store new reference
        ref_i = i;
      } else {
        // We do not want to keep it. Remove value and factors from the
        // full* structures, preparing them for the next pass.
        for (const auto index : fullNewFactorIndices) {
          fullgraph.remove(index);
        }
        fullinit.erase(key2);
      }

      prev_key = key2;
      ++i;
    }
  };

  // NOTE: The call below adds 9 values, keeping every 3rd value. This setup
  // exposed 2 bugs:
  //
  //   1. A bug in the IncrementalFixedLagSmoother that happened whenever a
  //      marginalization occurred while keys became unused due to factor
  //      removal.
  //
  //   2. A bug in ISAM2 (but caused by IncrementalFixedLagSmoother) that
  //      happened whenever the following conditions held:
  //
  //      1. Keys were being marginalized during the update;
  //
  //      2. Factors were being removed during the same update, and removing
  //         them made some keys to become unused;
  //
  //      3. More than 65% of keys were being affected by the update (see
  //         kBatchThreshold in ISAM2.cpp), making ISAM2 prefer to call
  //         ISAM2::recalculateBatch instead of ISAM2::recalculateIncremental.
  //
  //      The first bug appeared in this setup when i == 7. The second appeared
  //      when i == 9, but only after the first bug was fixed.
  //
  // Both bugs were fixed in PR #2474.
  add_x_check_keep_every_y(9, 3);

  // In the lines below:
  //
  //   - First we add a new value, and leave it ready to be removed in the
  //     following update;
  //
  //   - Then we advance the time enough so that this value becomes both unused
  //     and marginalizable.
  //
  // This setup exposed another bug, also fixed on PR #2474.
  add_x_check_keep_every_y(1, 3);
  i = 16;
  add_x_check_keep_every_y(1, 1);
}

/* ************************************************************************* */
// A key can become unused without ever having had a timestamp: give it a value
// and a factor but no timestamp, then remove the factor. ISAM2 reports it in
// unusedKeys, which update() passes straight to eraseKeyTimestampMap. There is
// no timestamp to erase and that is not an error.
//
// The two arms differ only in whether a timestamp is supplied, which isolates
// the missing entry as the cause; the second arm threw "map::at" before this
// was handled.
TEST(FixedLagSmoother, EraseKeyTimestampMapWithoutTimestamp) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));

  for (bool giveTimestamp : {true, false}) {
    IncrementalFixedLagSmoother smoother(10.0);
    NonlinearFactorGraph factors;
    Values values;
    FixedLagSmoother::KeyTimestampMap timestamps;

    factors.addPrior(X(1), Point2(0.0, 0.0), noise);
    values.insert(X(1), Point2(0.0, 0.0));
    if (giveTimestamp) timestamps[X(1)] = 0.0;
    smoother.update(factors, values, timestamps);
    EXPECT(smoother.getLinearizationPoint().exists(X(1)));

    // Remove the only factor touching X(1); ISAM2 now reports it in unusedKeys.
    const FactorIndices toRemove{0};
    smoother.update(NonlinearFactorGraph(), Values(),
                    FixedLagSmoother::KeyTimestampMap(), toRemove);

    EXPECT(smoother.timestamps().find(X(1)) == smoother.timestamps().end());
    EXPECT(!smoother.getLinearizationPoint().exists(X(1)));
  }
}

/* ************************************************************************* */
// The other callers pass keys obtained from findKeysBefore, which are in the
// map by construction. Marginalization must still erase their timestamps.
TEST(FixedLagSmoother, EraseKeyTimestampMapStillErasesPresentKeys) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(1.0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;
  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  timestamps[X(0)] = 0.0;
  smoother.update(factors, values, timestamps);
  EXPECT(smoother.timestamps().find(X(0)) != smoother.timestamps().end());

  factors.resize(0);
  values.clear();
  timestamps.clear();
  factors.emplace_shared<BetweenPoint2>(X(0), X(1), Point2(1.0, 0.0), noise);
  values.insert(X(1), Point2(1.0, 0.0));
  timestamps[X(1)] = 5.0;
  smoother.update(factors, values, timestamps);

  EXPECT(smoother.timestamps().find(X(0)) == smoother.timestamps().end());
  EXPECT(!smoother.getLinearizationPoint().exists(X(0)));
  EXPECT(smoother.getLinearizationPoint().exists(X(1)));
}

/* ************************************************************************* */
namespace timestamp_validation {

// Timestamps for keys the smoother can account for are accepted: an existing
// active value, a previously supplied pending value, and a value arriving in
// the same update. None of these may be rejected by the validation.
TEST(IncrementalFixedLagSmoother, AcceptsTimestampsForValuedKeys) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(10.0);
  const Key pending = Symbol('p', 0);

  // Same-update value with no factor: accepted.
  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;
  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  values.insert(pending, Point2(1.0, 0.0));  // value + timestamp, no factor
  timestamps[X(0)] = 0.0;
  timestamps[pending] = 0.5;
  smoother.update(factors, values, timestamps);
  EXPECT(smoother.getLinearizationPoint().exists(pending));

  // Existing active value (X(0)) and previously pending value: both accepted
  // in a timestamps-only update.
  timestamps.clear();
  timestamps[X(0)] = 1.0;
  timestamps[pending] = 1.5;
  smoother.update(NonlinearFactorGraph(), Values(), timestamps);
  DOUBLES_EQUAL(1.0, smoother.timestamps().at(X(0)), 0.0);
  DOUBLES_EQUAL(1.5, smoother.timestamps().at(pending), 0.0);
}

// A pending value's timestamp participates in the smoother clock normally: it
// may advance the window and expire established states. A timestamp on such a
// key that is wildly inconsistent with the stream is caller error, outside the
// validation's protection.
TEST(IncrementalFixedLagSmoother, PendingValueTimestampAdvancesClock) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(1.0);
  const Key pending = Symbol('p', 0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;
  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  timestamps[X(0)] = 0.0;
  smoother.update(factors, values, timestamps);

  values.clear();
  timestamps.clear();
  values.insert(pending, Point2(1.0, 0.0));  // value, no factor
  timestamps[pending] = 5.0;
  smoother.update(NonlinearFactorGraph(), values, timestamps);

  EXPECT(!smoother.getLinearizationPoint().exists(X(0)));  // 5.0 - 1.0 > 0.0
  EXPECT(smoother.timestamps().find(X(0)) == smoother.timestamps().end());
  EXPECT(smoother.getLinearizationPoint().exists(pending));
}

// A value and its timestamp may arrive before the factor that constrains
// them, with the connecting factor landing in a later update and the timestamp
// not resent. The key becomes active and keeps the timestamp it was given.
TEST(IncrementalFixedLagSmoother, PendingValueKeepsTimestampWhenFactorArrives) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(10.0);
  const Key pending = Symbol('p', 0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;
  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.0, 0.0));
  timestamps[X(0)] = 0.0;
  smoother.update(factors, values, timestamps);

  values.clear();
  timestamps.clear();
  values.insert(pending, Point2(1.0, 0.0));  // value + timestamp, no factor
  timestamps[pending] = 0.5;
  smoother.update(NonlinearFactorGraph(), values, timestamps);

  factors.resize(0);
  values.clear();
  timestamps.clear();  // the timestamp is not resent
  factors.emplace_shared<BetweenPoint2>(X(0), pending, Point2(1.0, 0.0), noise);
  smoother.update(factors, values, timestamps);

  EXPECT(smoother.getLinearizationPoint().exists(pending));
  bool connected = false;
  for (const auto& factor : smoother.getFactors()) {
    if (FactorInvolvesKey(factor, X(0)) && FactorInvolvesKey(factor, pending)) {
      connected = true;
      break;
    }
  }
  EXPECT(connected);
  DOUBLES_EQUAL(0.5, smoother.timestamps().at(pending), 0.0);
}

}  // namespace timestamp_validation
/* ************************************************************************* */

/* ************************************************************************* */
// calculateEstimate(keys) returns only the requested keys, equal to the full
// estimate at those keys, and rejects keys the smoother does not hold.
TEST(IncrementalFixedLagSmoother, CalculateEstimateForKeys) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(10.0);

  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;
  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  values.insert(X(0), Point2(0.1, -0.1));
  timestamps[X(0)] = 0.0;
  for (size_t i = 1; i < 4; ++i) {
    factors.emplace_shared<BetweenFactor<Point2>>(X(i - 1), X(i),
                                                  Point2(1.0, 0.0), noise);
    values.insert(X(i), Point2(double(i) + 0.1, -0.1));
    timestamps[X(i)] = double(i);
  }
  smoother.update(factors, values, timestamps);

  // Request the subset first, so the full estimate cannot have warmed
  // anything the subset path depends on.
  const Values subset = smoother.calculateEstimate(KeyVector{X(3), X(1)});
  const Values full = smoother.calculateEstimate();
  LONGS_EQUAL(2, subset.size());
  EXPECT(!subset.exists(X(0)));
  EXPECT(assert_equal(full.at<Point2>(X(1)), subset.at<Point2>(X(1))));
  EXPECT(assert_equal(full.at<Point2>(X(3)), subset.at<Point2>(X(3))));
  CHECK_EXCEPTION(smoother.calculateEstimate(KeyVector{X(9)}),
                  ValuesKeyDoesNotExist);
}

/* ************************************************************************* */
// Refreshing the timestamp of a variable keeps it in the window while both of
// its neighbours on the chain are marginalized in the same update.
TEST(IncrementalFixedLagSmoother, MarginalizeNeighborsOfRetainedKey) {
  const SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.1));
  IncrementalFixedLagSmoother smoother(5.0);

  NonlinearFactorGraph allFactors;
  NonlinearFactorGraph factors;
  Values values;
  FixedLagSmoother::KeyTimestampMap timestamps;
  factors.addPrior(X(0), Point2(0.0, 0.0), noise);
  factors.emplace_shared<BetweenFactor<Point2>>(X(0), X(1), Point2(1.0, 0.2),
                                                noise);
  factors.emplace_shared<BetweenFactor<Point2>>(X(1), X(2), Point2(0.9, -0.1),
                                                noise);
  for (size_t i = 0; i < 3; ++i) {
    values.insert(X(i), Point2(double(i), 0.0));
    timestamps[X(i)] = 0.0;
  }
  smoother.update(factors, values, timestamps);
  allFactors.push_back(factors);
  Values allValues = values;

  NonlinearFactorGraph newFactors;
  newFactors.emplace_shared<BetweenFactor<Point2>>(X(2), X(3), Point2(1.1, 0.3),
                                                   noise);
  Values newValues;
  newValues.insert(X(3), Point2(3.0, 0.0));
  FixedLagSmoother::KeyTimestampMap newTimestamps;
  newTimestamps[X(3)] = 10.0;
  newTimestamps[X(1)] = 10.0;
  smoother.update(newFactors, newValues, newTimestamps);
  allFactors.push_back(newFactors);
  allValues.insert(newValues);

  // The problem is linear, so marginalization is exact and the smoother must
  // agree with solving the full history.
  const Values expected =
      allValues.retract(allFactors.linearize(allValues)->optimize());
  const Values actual = smoother.calculateEstimate();
  LONGS_EQUAL(2, actual.size());
  EXPECT(
      assert_equal(expected.at<Point2>(X(1)), actual.at<Point2>(X(1)), 1e-9));
  EXPECT(
      assert_equal(expected.at<Point2>(X(3)), actual.at<Point2>(X(3)), 1e-9));
  LONGS_EQUAL(2, smoother.timestamps().size());
}

/* ************************************************************************* */
namespace removal_validation {

// Invalid removal indices are diagnosed before additions or valid removals land.
TEST(IncrementalFixedLagSmoother, RejectsInvalidRemovalAtomically) {
  const auto noise = noiseModel::Unit::Create(1);
  for (const size_t invalid : {size_t{1}, size_t{100}}) {
    IncrementalFixedLagSmoother smoother(10.0);
    NonlinearFactorGraph factors;
    factors.addPrior(0, 0.0, noise);
    Values values;
    values.insert(0, 0.0);
    smoother.update(factors, values, {{0, 0.0}});

    const Values valuesBefore = smoother.getLinearizationPoint();
    const NonlinearFactorGraph factorsBefore = smoother.getFactors();
    const auto timestampsBefore = smoother.timestamps();
    const ISAM2 isamBefore = smoother.getISAM2();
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
          "IncrementalFixedLagSmoother::update: factor index " +
          std::to_string(invalid) + " is outside the factor graph.";
    } catch (const std::exception&) {
      // A later solver exception does not provide the admission guarantee.
    }
    EXPECT(rejected);
    EXPECT(assert_equal(valuesBefore, smoother.getLinearizationPoint(), 1e-12));
    EXPECT(assert_equal(factorsBefore, smoother.getFactors(), 1e-12));
    EXPECT(timestampsBefore == smoother.timestamps());
    EXPECT(isamBefore.equals(smoother.getISAM2(), 1e-12));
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
TEST(IncrementalFixedLagSmoother, ValidatesRemovalsBeforeTimestamps) {
  IncrementalFixedLagSmoother smoother(1.0);
  bool rejected = false;
  try {
    smoother.update(NonlinearFactorGraph(), Values(), {{0, 1000.0}}, {0});
  } catch (const std::out_of_range& error) {
    rejected = std::string(error.what()) ==
        "IncrementalFixedLagSmoother::update: factor index 0 is outside the factor graph.";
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

using Timestamps = IncrementalFixedLagSmoother::KeyTimestampMap;
const SharedDiagonal kNoise = noiseModel::Isotropic::Sigma(2, 0.1);

// A retained key survives far outside the lag window across later four-argument
// updates, and is marginalized in the same update that releases it.
TEST(IncrementalFixedLagSmoother, RetainAndRelease) {
  IncrementalFixedLagSmoother smoother(10.0, ISAM2Params());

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
TEST(IncrementalFixedLagSmoother, RejectsRetainingUnknownKey) {
  IncrementalFixedLagSmoother smoother(1.0, ISAM2Params());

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
TEST(IncrementalFixedLagSmoother, RetainKeyWhileBothNeighborsExpire) {
  IncrementalFixedLagSmoother smoother(5.0, ISAM2Params());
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
namespace constrained_clique_split {

const Key kBurn = Symbol('b', 0);

// A state [p, v] with hard dynamics x1 = F x0 + G b, a burn b, and soft
// measurements. Linear factors are wrapped so they can carry a Constrained
// noise model into iSAM2.
NonlinearFactorGraph chainWithHardDynamics(const Values& linearizationPoint) {
  const Matrix22 F = (Matrix22() << 1, 1, 0, 1).finished();
  const Vector2 G(0, 1);
  const Matrix12 H(1, 0);
  auto wrap = [&](const JacobianFactor& factor) {
    return std::make_shared<LinearContainerFactor>(factor, linearizationPoint);
  };

  NonlinearFactorGraph graph;
  graph.addPrior<Vector2>(X(0), Vector2::Zero(),
                          noiseModel::Diagonal::Sigmas(Vector2(1.0, 0.1)));
  graph.addPrior<Vector1>(kBurn, Vector1::Zero(),
                          noiseModel::Isotropic::Sigma(1, 0.05));
  graph.push_back(wrap(JacobianFactor(
      X(0), -F, X(1), I_2x2, kBurn, -G, Vector2::Zero(),
      noiseModel::Constrained::All(2))));
  graph.push_back(wrap(JacobianFactor(X(1), H, kBurn, Matrix11::Constant(0.8),
                                      Vector1::Zero(),
                                      noiseModel::Isotropic::Sigma(1, 0.5))));
  return graph;
}

// Marginalizing x0 out of a clique that still holds x1 and the burn splits the
// clique. The remaining rows must keep their own noise-model sigmas: the
// Constrained model of the hard dynamics marks only its own two rows as hard.
// Before the fix every row after the first read a sigma from the row above it,
// so a soft row was read as hard and a marginal covariance came back as zero.
TEST(IncrementalFixedLagSmoother, ConstrainedCliqueSplitKeepsNoiseModelRows) {
  Values linearizationPoint;
  linearizationPoint.insert(X(0), Vector2(0, 0));
  linearizationPoint.insert(X(1), Vector2(0, 0));
  linearizationPoint.insert(kBurn, Vector1(0));
  const NonlinearFactorGraph graph = chainWithHardDynamics(linearizationPoint);

  // Smoother with a lag that expires x0 while x1 and the burn stay, and a
  // reference that never marginalizes.
  IncrementalFixedLagSmoother smoother(0.5, ISAM2Params());
  IncrementalFixedLagSmoother reference(1e9, ISAM2Params());
  const FixedLagSmoother::KeyTimestampMap stamps{
      {X(0), 0.0}, {X(1), 1.0}, {kBurn, 0.5}};
  smoother.update(graph, linearizationPoint, stamps);
  reference.update(graph, linearizationPoint, stamps);

  EXPECT(!smoother.getLinearizationPoint().exists(X(0)));
  EXPECT(smoother.getLinearizationPoint().exists(X(1)));

  // Every conditional has one noise-model sigma per row.
  for (const auto& [key, clique] : smoother.getISAM2().nodes()) {
    const auto& conditional = clique->conditional();
    EXPECT_LONGS_EQUAL(conditional->rows(), conditional->get_model()->dim());
  }

  for (const Key key : {X(1), kBurn}) {
    const Matrix actual = smoother.getISAM2().marginalCovariance(key);
    const Matrix expected = reference.getISAM2().marginalCovariance(key);
    EXPECT(assert_equal(expected, actual, 1e-9));
  }
}

}  // namespace constrained_clique_split
/* ************************************************************************* */

// Force the old endpoint to be eliminated before the newer variables.
// The smoother inherits iSAM2's global check before marginalization.
TEST(IncrementalFixedLagSmoother, WeakPivotBeforeMarginalization) {
  NonlinearFactorGraph graph;
  graph.addPrior(0, 0.0, noiseModel::Unit::Create(1));
  graph.emplace_shared<BetweenFactor<double>>(
      0, 1, 0.0, noiseModel::Isotropic::Sigma(1, 1e-6));
  graph.emplace_shared<BetweenFactor<double>>(1, 2, 0.0,
                                              noiseModel::Unit::Create(1));
  Values values;
  for (Key key : {0, 1, 2}) values.insert(key, 0.0);
  const FixedLagSmoother::KeyTimestampMap times{{0, 0.0}, {1, 1.0}, {2, 2.0}};
  IncrementalFixedLagSmoother smoother(1.5);
  CHECK_EXCEPTION(smoother.update(graph, values, times),
                  IndeterminateSystemException);
  ISAM2Params params;
  params.factorization = ISAM2Params::QR;
  IncrementalFixedLagSmoother qr(1.5, params);
  const auto result = qr.update(graph, values, times);
  EXPECT(result.keysOfDeletedNodes.exists(0));
  DOUBLES_EQUAL(0.0, qr.calculateEstimate<double>(1), 1e-9);
}

/* ************************************************************************* */
// A smoother fixes the linearization point of the bias once a neighbor of it
// has been marginalized. The estimate then moves on, by more than 30 sigmas of
// the robust factors. Their errors at the estimate stay below the threshold of
// the loss, so the loss must not change the result. The lags lead through batch
// and incremental updates, and through whole and partly marginalized cliques.
TEST(IncrementalFixedLagSmoother, RobustWeightsFollowEstimate) {
  const Key bias = Symbol('b', 0);
  const auto coarse = noiseModel::Isotropic::Sigma(1, 1.0);
  const auto fine = noiseModel::Isotropic::Sigma(1, 0.1);
  const auto huber = noiseModel::Robust::Create(
      noiseModel::mEstimator::Huber::Create(1.345), fine);

  for (const size_t lag : {0, 1, 10}) {
    for (const int skip : {1, 10}) {
      for (const bool cache : {true, false}) {
        ISAM2Params params;
        params.relinearizeThreshold = 1e-3;
        params.relinearizeSkip = skip;
        params.cacheLinearizedFactors = cache;
        params.findUnusedFactorSlots = true;
        const auto time = [](size_t k) { return static_cast<double>(k); };
        IncrementalFixedLagSmoother plain(time(lag), params);
        IncrementalFixedLagSmoother robust(time(lag), params);

        // The coarse measurements of x are 5 until the bias is fixed, and 0
        // afterwards. Every fine measurement of bias - x is 3.
        double estimate = 8.0;
        for (size_t k = 0; k < 40; ++k) {
          const auto factors = [&](const SharedNoiseModel& model) {
            NonlinearFactorGraph graph;
            graph.addPrior(X(k), k < lag + 2 ? 5.0 : 0.0, coarse);
            graph.emplace_shared<BetweenFactor<double>>(X(k), bias, 3.0, model);
            if (k) {
              graph.emplace_shared<BetweenFactor<double>>(X(k - 1), X(k), 0.0,
                                                          coarse);
            }
            return graph;
          };
          Values values;
          values.insert(X(k), estimate - 3.0);
          if (!k) values.insert(bias, estimate);
          const FixedLagSmoother::KeyTimestampMap timestamps{{X(k), time(k)},
                                                             {bias, time(k)}};
          plain.update(factors(fine), values, timestamps);
          robust.update(factors(huber), values, timestamps);
          estimate = plain.calculateEstimate<double>(bias);
        }
        EXPECT_DOUBLES_EQUAL(estimate, robust.calculateEstimate<double>(bias),
                             1e-6);
        EXPECT(assert_equal(plain.marginalCovariance(bias),
                            robust.marginalCovariance(bias), 1e-6));
      }
    }
  }
}

/* ************************************************************************* */
// The trust region of Dogleg compares the linear model with the nonlinear error
// at the linearization point. Weights from the estimate would shrink it until
// the estimate gets stuck.
TEST(IncrementalFixedLagSmoother, RobustWeightsWithDogleg) {
  const Key bias = Symbol('b', 0);
  const auto coarse = noiseModel::Isotropic::Sigma(1, 1.0);
  const auto fine =
      noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.345),
                                 noiseModel::Isotropic::Sigma(1, 0.1));
  ISAM2Params params{ISAM2DoglegParams()};
  params.relinearizeThreshold = 1e-3;
  params.relinearizeSkip = 1;
  params.findUnusedFactorSlots = true;
  IncrementalFixedLagSmoother smoother(2.0, params);

  // The first coarse measurement of x is off by 5, all others are exact. Every
  // fine measurement of bias - x is 3.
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
  EXPECT_DOUBLES_EQUAL(3.0 + 5.0 / n, estimate, 0.1);
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
