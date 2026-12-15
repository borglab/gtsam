/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file ConcurrentFilteringAndSmoothingExample.cpp
 * @brief Demonstration of the concurrent filtering and smoothing architecture using
 * a planar robot example and multiple odometry-like sensors
 * @author Stephen Williams
 */

/**
 * A simple 2D pose slam example with multiple odometry-like measurements
 *  - The robot initially faces along the X axis (horizontal, to the right in 2D)
 *  - The robot moves forward at 2m/s
 *  - We have measurements between each pose from multiple odometry sensors
 */

// This example demonstrates the use of the Concurrent Filtering and Smoothing architecture in GTSAM unstable
#include <gtsam_unstable/nonlinear/ConcurrentBatchFilter.h>
#include <gtsam_unstable/nonlinear/ConcurrentBatchSmoother.h>

// We will compare the results to a similar Fixed-Lag Smoother
#include <gtsam/nonlinear/BatchFixedLagSmoother.h>

// In GTSAM, measurement functions are represented as 'factors'. Several common factors
// have been provided with the library for solving robotics/SLAM/Bundle Adjustment problems.
// Here we will use Between factors for the relative motion described by odometry measurements.
// Also, we will initialize the robot at the origin using a Prior factor.
#include <gtsam/slam/BetweenFactor.h>

// When the factors are created, we will add them to a Factor Graph. As the factors we are using
// are nonlinear factors, we will need a Nonlinear Factor Graph.
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

// The nonlinear solvers within GTSAM are iterative solvers, meaning they linearize the
// nonlinear functions around an initial linearization point, then solve the linear system
// to update the linearization point. This happens repeatedly until the solver converges
// to a consistent set of variable values. This requires us to specify an initial guess
// for each variable, held in a Values container.
#include <gtsam/nonlinear/Values.h>

// We will use simple integer Keys to uniquely identify each robot pose.
#include <gtsam/inference/Key.h>

// We will use Pose2 variables (x, y, theta) to represent the robot positions
#include <gtsam/geometry/Pose2.h>

#include <iomanip>

using namespace std;
using namespace gtsam;


int main(int argc, char** argv) {

  // Use integer milliseconds as pose keys and seconds as smoother timestamps.
  constexpr Key kStepMs = 250;
  constexpr Key kLagMs = 2000;
  constexpr Key kLoopClosureMs = 5000;
  constexpr Key kTransferMs = 8000;

  // Create a Concurrent Filter and Smoother
  ConcurrentBatchFilter concurrentFilter;
  ConcurrentBatchSmoother concurrentSmoother;

  // And a fixed lag smoother with a short lag
  BatchFixedLagSmoother fixedlagSmoother(kLagMs / 1000.0);

  // And a fixed lag smoother with very long lag (i.e. a full batch smoother)
  BatchFixedLagSmoother batchSmoother(1000.0);


  // Create containers to store the factors and linearization points that
  // will be sent to the smoothers
  NonlinearFactorGraph newFactors;
  Values newValues;
  FixedLagSmoother::KeyTimestampMap newTimestamps;

  // Create a prior on the first pose, placing it at the origin
  Pose2 priorMean(0.0, 0.0, 0.0); // prior at origin
  auto priorNoise = noiseModel::Diagonal::Sigmas(Vector3(0.3, 0.3, 0.1));
  Key priorKey = 0;
  newFactors.addPrior(priorKey, priorMean, priorNoise);
  newValues.insert(priorKey, priorMean); // Initialize the first pose at the mean of the prior
  newTimestamps[priorKey] = 0.0; // Set the timestamp associated with this key to 0.0 seconds;

  // The loop closure connects the first pose to the pose at five seconds.
  NonlinearFactorGraph loopClosure;
  loopClosure.emplace_shared<BetweenFactor<Pose2>>(
      priorKey, kLoopClosureMs, Pose2(9.5, 1.0, 0.0),
      noiseModel::Diagonal::Sigmas(Vector3(0.5, 0.5, 0.25)));

  for (Key currentKey = kStepMs; currentKey <= 15000; currentKey += kStepMs) {
    const Key previousKey = currentKey - kStepMs;
    const double time = static_cast<double>(currentKey) / 1000.0;
    newTimestamps[currentKey] = time;

    // Initialize each pose assuming a forward speed of 2 m/s.
    newValues.insert(currentKey, Pose2(time * 2.0, 0.0, 0.0));

    // Add odometry from two sensors with different noise models.
    newFactors.emplace_shared<BetweenFactor<Pose2>>(
        previousKey, currentKey, Pose2(0.61, -0.08, 0.02),
        noiseModel::Diagonal::Sigmas(Vector3(0.1, 0.1, 0.05)));
    newFactors.emplace_shared<BetweenFactor<Pose2>>(
        previousKey, currentKey, Pose2(0.47, 0.03, 0.01),
        noiseModel::Diagonal::Sigmas(Vector3(0.05, 0.05, 0.05)));

    // Move the pose that just left the lag window to the concurrent smoother.
    FastList<Key> oldKeys;
    if (previousKey >= kLagMs) {
      oldKeys.push_back(previousKey - kLagMs);
    }

    concurrentFilter.update(newFactors, newValues, oldKeys);
    fixedlagSmoother.update(newFactors, newValues, newTimestamps);
    batchSmoother.update(newFactors, newValues, newTimestamps);

    // Synchronize the concurrent filter and smoother once per second.
    if (currentKey % 1000 == 0) {
      concurrentSmoother.update();
      synchronize(concurrentFilter, concurrentSmoother);
      if (currentKey > kTransferMs) {
        cout << "Syncing Concurrent Filter and Smoother." << endl;
      }
    }

    // Print the optimized current pose
    cout << setprecision(5) << "Timestamp = " << time << endl;
    concurrentFilter.calculateEstimate<Pose2>(currentKey).print("Concurrent Estimate: ");
    fixedlagSmoother.calculateEstimate<Pose2>(currentKey).print("Fixed Lag Estimate:  ");
    batchSmoother.calculateEstimate<Pose2>(currentKey).print("Batch Estimate:      ");
    cout << endl;

    newTimestamps.clear();
    newValues.clear();
    newFactors.resize(0);

    if (currentKey == kLoopClosureMs) {
      // Only the batch smoother has both poses. The fixed-lag smoother has
      // discarded the first pose, and the concurrent system has them split.
      cout << "All three versions should be identical." << endl;
      cout << "Adding a loop closure factor to the Batch version only." << endl;
      batchSmoother.update(loopClosure);
    } else if (currentKey == kTransferMs) {
      // The 5 s pose has now reached the concurrent smoother. The filter
      // receives the correction at the next synchronization.
      cout << "Adding the loop closure factor to the Concurrent version." << endl;
      cout << "It should match the Batch solution after the next sync." << endl;
      concurrentSmoother.update(loopClosure);
    }
  }

  // Compare the keys retained by each smoother after 15 seconds.
  cout << "After 15.0 seconds, each version contains the following keys:" << endl;
  cout << "  Concurrent Filter Keys: " << endl;
  for(const auto key: concurrentFilter.getLinearizationPoint().keys()) {
    cout << setprecision(5) << "    Key: " << key << endl;
  }
  cout << "  Concurrent Smoother Keys: " << endl;
  for(const auto key: concurrentSmoother.getLinearizationPoint().keys()) {
    cout << setprecision(5) << "    Key: " << key << endl;
  }
  cout << "  Fixed-Lag Smoother Keys: " << endl;
  for(const auto& key_timestamp: fixedlagSmoother.timestamps()) {
    cout << setprecision(5) << "    Key: " << key_timestamp.first << endl;
  }
  cout << "  Batch Smoother Keys: " << endl;
  for(const auto& key_timestamp: batchSmoother.timestamps()) {
    cout << setprecision(5) << "    Key: " << key_timestamp.first << endl;
  }

  return 0;
}
