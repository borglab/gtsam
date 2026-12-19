/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * @file timeISAM2Update.cpp
 * @brief Benchmark ISAM2::update while a planar trajectory grows one pose at a
 * time.
 * @date December 2026
 */

#include <gtsam/geometry/Pose2.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PoseTranslationPrior.h>

#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "internal/TimingUtils.h"

namespace {

using gtsam::Key;
using gtsam::NonlinearFactorGraph;
using gtsam::Pose2;
using gtsam::Values;

struct BenchmarkOptions {
  size_t poses = 20000;
  size_t block = 2000;
  size_t priorEvery = 10;
  uint64_t seed = 42;
  std::optional<std::string> outputPath;
};

// Noisy measurements of a vehicle that drives 0.1 m per step on a circle of
// radius 10 m, with an absolute position measurement every few steps.
class Measurements {
 public:
  explicit Measurements(uint64_t seed) : rng_(seed) {}

  // Measured motion from the previous pose to the next one; advances truth.
  Pose2 odometry() {
    const Pose2 motion(0.1, 0.0, 0.01);
    truth_ = truth_.compose(motion);
    return Pose2(motion.x() + 0.01 * noise_(rng_),
                 motion.y() + 0.002 * noise_(rng_),
                 motion.theta() + 0.001 * noise_(rng_));
  }

  // Measured position of the current pose.
  gtsam::Point2 position() {
    return truth_.translation() +
           gtsam::Point2(0.05 * noise_(rng_), 0.05 * noise_(rng_));
  }

 private:
  std::mt19937_64 rng_;
  std::normal_distribution<double> noise_;
  Pose2 truth_;
};

void printUsage() {
  std::cout << "Usage: timeISAM2Update [--poses N] [--block N] "
               "[--prior-every N] [--seed N] [--output FILE]\n";
}

}  // namespace

int main(int argc, char** argv) {
  gtsam::timing::Arguments arguments(argc, argv);
  if (arguments.helpRequested()) {
    printUsage();
    return 0;
  }

  BenchmarkOptions options;
  options.poses = arguments.sizeValue("--poses", options.poses);
  options.block = arguments.sizeValue("--block", options.block);
  options.priorEvery = arguments.sizeValue("--prior-every", options.priorEvery);
  options.seed = arguments.uint64Value("--seed", options.seed);
  options.outputPath = arguments.optionalString("--output");
  arguments.validateAllConsumed();
  if (options.block == 0 || options.poses < options.block) {
    throw std::invalid_argument(
        "--block must be at least 1 and at most --poses");
  }

  const auto odometryModel =
      gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(0.01, 0.002, 0.001));
  const auto positionModel = gtsam::noiseModel::Isotropic::Sigma(2, 0.05);
  Measurements measurements(options.seed);

  // The first pose is anchored; every later update adds one pose, its
  // odometry factor and, every few poses, a position measurement.
  gtsam::ISAM2 isam;
  {
    NonlinearFactorGraph factors;
    Values values;
    factors.emplace_shared<gtsam::PriorFactor<Pose2>>(
        0, Pose2(), gtsam::noiseModel::Isotropic::Sigma(3, 0.01));
    values.insert(0, Pose2());
    isam.update(factors, values);
  }

  std::cout << "ISAM2 update benchmark on a growing planar trajectory\n";
  std::cout << "poses=" << options.poses << " block=" << options.block
            << " prior_every=" << options.priorEvery << '\n';
  std::cout << "poses,cliques,update_milliseconds_median,p90,maximum\n";

  std::vector<gtsam::timing::BenchmarkMetric> metrics;
  std::vector<double> samples;
  samples.reserve(options.block);
  for (Key key = 1; key <= options.poses; ++key) {
    NonlinearFactorGraph factors;
    Values values;
    const Pose2 odometry = measurements.odometry();
    factors.emplace_shared<gtsam::BetweenFactor<Pose2>>(key - 1, key, odometry,
                                                        odometryModel);
    if (options.priorEvery > 0 && key % options.priorEvery == 0) {
      factors.emplace_shared<gtsam::PoseTranslationPrior<Pose2>>(
          key, measurements.position(), positionModel);
    }
    values.insert(key, isam.calculateEstimate<Pose2>(key - 1) * odometry);

    // Only the update itself is timed, including what it destroys.
    samples.push_back(1e3 * gtsam::timing::measureSeconds(
                                [&] { isam.update(factors, values); }));

    if (samples.size() == options.block) {
      const auto summary = gtsam::timing::summarizeSamples(
          samples, gtsam::timing::MedianPolicy::kAverageMiddle);
      std::cout << key + 1 << ',' << isam.size() << ',' << std::fixed
                << std::setprecision(4) << summary.median << ','
                << summary.p90 << ',' << summary.maximum << '\n'
                << std::defaultfloat;
      metrics.push_back({"ISAM2Update/" + std::to_string(key + 1) + "_poses",
                         "ms", summary.median});
      samples.clear();
    }
  }

  // The final estimate shows whether two builds do the same work.
  const Pose2 last = isam.calculateEstimate<Pose2>(options.poses);
  std::cout << "last_pose=" << std::setprecision(17) << last.x() << ' '
            << last.y() << ' ' << last.theta() << '\n';

  if (options.outputPath) {
    gtsam::timing::writeBenchmarkActionMetrics(*options.outputPath, metrics);
  }
  return 0;
}
