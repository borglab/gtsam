/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testWeightedSampler.cpp
 * @brief   Unit test for WeightedSampler
 * @author  Frank Dellaert
 * @date    MAy 2019
 **/

#include <gtsam/base/WeightedSampler.h>

#include <CppUnitLite/TestHarness.h>

#include <limits>
#include <random>
#include <set>

using namespace std;
using namespace gtsam;

TEST(WeightedSampler, sampleWithoutReplacement) {
  vector<double> weights{1, 2, 3, 4, 3, 2, 1};
  std::mt19937 rng(42);
  WeightedSampler<std::mt19937> sampler(&rng);
  auto samples = sampler.sampleWithoutReplacement(5, weights);
  EXPECT_LONGS_EQUAL(5, samples.size());
}

/* ************************************************************************* */
// Zero entries never enter the reservoir, even at the start of the input.
TEST(WeightedSampler, WeightDomain) {
  std::mt19937 rng(42);
  WeightedSampler<> sampler(&rng);
  const vector<double> weights{0.0, numeric_limits<double>::min(), 0.0,
                               numeric_limits<double>::max()};
  const auto sample = sampler.sampleWithoutReplacement(2, weights);
  const set<size_t> indices(sample.begin(), sample.end());
  EXPECT(indices == set<size_t>({1, 3}));
  CHECK_EXCEPTION(sampler.sampleWithoutReplacement(3, weights), runtime_error);
  EXPECT(sampler.sampleWithoutReplacement(0, {}).empty());
  for (double invalid : {-1.0, numeric_limits<double>::infinity(),
                         -numeric_limits<double>::infinity(),
                         numeric_limits<double>::quiet_NaN()}) {
    CHECK_EXCEPTION(sampler.sampleWithoutReplacement(1, {1.0, invalid}),
                    invalid_argument);
  }
}

/* ************************************************************************* */
// Both the first and subsequent draws should track the remaining weight.
TEST(WeightedSampler, InclusionFrequencies) {
  size_t first = 0, second = 0, equal = 0;
  constexpr size_t trials = 4096;
  for (size_t seed = 0; seed < trials; ++seed) {
    std::mt19937 rng(seed);
    WeightedSampler<> sampler(&rng);
    equal += sampler.sampleWithoutReplacement(1, {1, 1})[0] == 0;
    const auto sample = sampler.sampleWithoutReplacement(2, {2, 1, 3});
    if (sample[0] == 0) {
      ++first;
      second += sample[1] == 2;
    }
  }
  EXPECT_DOUBLES_EQUAL(0.5, double(equal) / trials, 0.04);
  EXPECT_DOUBLES_EQUAL(1.0 / 3.0, double(first) / trials, 0.04);
  CHECK(first > 0);
  EXPECT_DOUBLES_EQUAL(0.75, double(second) / first, 0.06);
}

//******************************************************************************
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
