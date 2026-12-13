/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file timeLattice.cpp
 * @brief Compare lattice preprocessing and exact integer search on matched
 * inputs.
 */

#include <gtsam/base/Lattice.h>
#include <gtsam/base/tests/LatticeScenarios.h>

#include <array>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "internal/TimingUtils.h"

using namespace gtsam;

namespace {

struct Method {
  LatticeReduction reduction;
  const char* name;
  int maxDimension;
};

constexpr std::array<Method, 4> methods{{
    {LatticeReduction::None, "None", 10},
    {LatticeReduction::LLL, "LLL", 32},
    {LatticeReduction::KZ, "KZ", 16},
    {LatticeReduction::MLAMBDA, "MLAMBDA", 32},
}};

double median(const std::vector<double>& samples) {
  return timing::summarizeSamples(samples, timing::MedianPolicy::kAverageMiddle)
      .median;
}

void benchmark(int n, size_t seed, size_t k, size_t repeats) {
  using Clock = std::chrono::steady_clock;
  using Microseconds = std::chrono::duration<double, std::micro>;
  const auto [covariance, estimate] = lattice_scenarios::gnssLike(n, seed);
  const auto reference =
      Lattice::FromCovariance(covariance, LatticeReduction::LLL)
          .kClosestIntegers(estimate, k);
  for (size_t i = 0; i < methods.size(); ++i) {
    // Rotate the order to distribute slowdowns across strategies.
    const auto& method = methods[(i + seed) % methods.size()];
    if (n > method.maxDimension) continue;
    const auto warmup = Lattice::FromCovariance(covariance, method.reduction);
    if (!reference.equals(warmup.kClosestIntegers(estimate, k), 1e-8)) {
      throw std::runtime_error("Lattice strategies disagree for seed " +
                               std::to_string(seed) + " with " + method.name);
    }
    const size_t nodes = internal::latticeSearchNodes(warmup, estimate, k);
    std::vector<double> reduction, search, total;
    for (size_t trial = 0; trial < repeats; ++trial) {
      const auto start = Clock::now();
      const auto lattice =
          Lattice::FromCovariance(covariance, method.reduction);
      const auto ready = Clock::now();
      const auto result = lattice.kClosestIntegers(estimate, k);
      const auto end = Clock::now();
      reduction.push_back(Microseconds(ready - start).count());
      search.push_back(Microseconds(end - ready).count());
      total.push_back(Microseconds(end - start).count());
    }
    std::cout << n << ',' << seed << ',' << k << ',' << method.name << ','
              << median(reduction) << ',' << median(search) << ','
              << median(total) << ',' << nodes << '\n';
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    timing::Arguments args(argc, argv);
    const size_t k = args.sizeValue("--k", 2);
    const size_t cases = args.sizeValue("--cases", 21);
    const size_t repeats = args.sizeValue("--repeats", 7);
    args.validateAllConsumed();
    if (!k || !cases || !repeats)
      throw std::invalid_argument("Expected positive counts");
    std::cout << "n,seed,k,method,reduction_us,search_us,total_us,nodes\n";
    for (const int n : {4, 6, 8, 10, 12, 16, 20, 24, 28, 32}) {
      for (size_t i = 0; i < cases; ++i) {
        benchmark(n, 200 + 31 * n + i, k, repeats);
      }
      std::cout.flush();
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
