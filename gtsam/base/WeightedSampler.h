/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    WeightedSampler.h
 * @brief   Fast sampling without replacement.
 * @author  Frank Dellaert
 * @date    May 2019
 **/

#pragma once

#include <cmath>
#include <queue>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gtsam {
/*
 * Fast sampling without replacement.
 * Example usage:
 *   std::mt19937 rng(42);
 *   WeightedSampler<std::mt19937> sampler(&rng);
 *   auto samples = sampler.sampleWithoutReplacement(5, weights);
 */
template <class Engine = std::mt19937>
class WeightedSampler {
 private:
  Engine* engine_;  // random number generation engine

 public:
  /**
   * Construct from random number generation engine
   * We only store a pointer to it.
   */
  explicit WeightedSampler(Engine* engine) : engine_(engine) {}

  /**
   * Draw distinct indices in order, proportional to the remaining weights.
   * Zero weights are excluded. A request for zero samples consumes no draws.
   * @throws std::invalid_argument for negative or nonfinite weights.
   * @throws std::runtime_error if too few weights are positive.
   */
  std::vector<size_t> sampleWithoutReplacement(
      size_t numSamples, const std::vector<double>& weights) {
    if (numSamples == 0) return {};

    // Independent exponential clocks with rates w select each next index
    // with probability w / sum(remaining weights). Keep the earliest clocks
    // in a max-heap. Log times avoid overflow when weights are very small.
    std::priority_queue<std::pair<double, size_t>> reservoir;
    std::exponential_distribution<double> exponential;
    for (size_t i = 0; i < weights.size(); ++i) {
      const double weight = weights[i];
      if (!std::isfinite(weight) || weight < 0.0) {
        throw std::invalid_argument(
            "WeightedSampler requires finite nonnegative weights");
      }
      if (weight == 0.0) continue;

      double draw = exponential(*engine_);
      while (draw == 0.0) draw = exponential(*engine_);
      const double time = std::log(draw) - std::log(weight);
      if (reservoir.size() == numSamples) {
        if (time >= reservoir.top().first) continue;
        reservoir.pop();
      }
      reservoir.emplace(time, i);
    }

    if (reservoir.size() < numSamples) {
      throw std::runtime_error("Not enough positive weights to sample");
    }

    std::vector<size_t> result(numSamples);
    for (auto it = result.rbegin(); it != result.rend(); ++it) {
      *it = reservoir.top().second;
      reservoir.pop();
    }
    return result;
  }
};

}  // namespace gtsam
