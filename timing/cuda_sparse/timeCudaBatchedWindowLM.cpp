/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/** @file timeCudaBatchedWindowLM.cpp
 * @author Frank Dellaert
 *
 * Benchmark the eight-window DFG-TAMP workload from borglab/gtsam#2955.
 * The generator, seed, and LM settings match Kartik Shaji's original benchmark.
 */
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/cuda/SparseLevenbergMarquardt.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gtsam;
using namespace gtsam::cuda;
using Clock = std::chrono::steady_clock;

namespace {

constexpr int kNumBlocks = 8;   // T timesteps, matches the reported run.
constexpr int kBlockDim = 192;  // 3 slots x 64 dims, matches the reported run.
constexpr int kBatchSize = 8;   // B window graphs per training step.

/// The x2^2 term gives real curvature so repeated LM iterations do
/// genuinely different linearizations.
class NonlinearCouplingFactor : public NoiseModelFactorN<Vector, Vector> {
 public:
  using Base = NoiseModelFactorN<Vector, Vector>;

  NonlinearCouplingFactor(Key key1, Key key2, const Vector& offset,
                          const SharedNoiseModel& model)
      : Base(model, key1, key2), offset_(offset) {}

  Vector evaluateError(const Vector& x1, const Vector& x2,
                       OptionalMatrixType H1,
                       OptionalMatrixType H2) const override {
    const Vector coupled = x2 + 0.1 * x2.array().square().matrix();
    if (H1) *H1 = Matrix::Identity(x1.size(), x1.size());
    if (H2) {
      *H2 = -(Matrix::Identity(x2.size(), x2.size()) +
              (0.2 * x2.array()).matrix().asDiagonal().toDenseMatrix());
    }
    return x1 - coupled - offset_;
  }

 private:
  Vector offset_;
};

NonlinearFactorGraph buildChainGraph(std::mt19937* rng) {
  std::normal_distribution<double> noise(0.0, 1.0);
  NonlinearFactorGraph graph;
  const auto noiseModel = noiseModel::Isotropic::Sigma(kBlockDim, 0.1);

  for (int t = 0; t < kNumBlocks; ++t) {
    Vector anchor(kBlockDim);
    for (int d = 0; d < kBlockDim; ++d) anchor(d) = noise(*rng);
    graph.emplace_shared<PriorFactor<Vector>>(Symbol('x', t), anchor,
                                              noiseModel);
  }
  for (int t = 0; t + 1 < kNumBlocks; ++t) {
    Vector offset(kBlockDim);
    for (int d = 0; d < kBlockDim; ++d) offset(d) = 0.05 * noise(*rng);
    graph.emplace_shared<NonlinearCouplingFactor>(
        Symbol('x', t), Symbol('x', t + 1), offset, noiseModel);
  }
  return graph;
}

Values buildInitialValues(std::mt19937* rng) {
  std::normal_distribution<double> noise(0.0, 1.0);
  Values values;
  for (int t = 0; t < kNumBlocks; ++t) {
    Vector x(kBlockDim);
    for (int d = 0; d < kBlockDim; ++d) x(d) = noise(*rng);
    values.insert(Symbol('x', t), x);
  }
  return values;
}

// Retain every lane so that validation is outside the end-to-end timer.
struct Run {
  std::vector<Values> values;
  size_t attempts = 0, plans = 0, layouts = 0, analyses = 0;
  double validationSeconds = 0, setupSeconds = 0;
};

}  // namespace

int main(int argc, char** argv) {
  const std::string mode = argc > 1 ? argv[1] : "Cudss";
  const int repeats = argc > 2 ? std::stoi(argv[2]) : 3;
  if (repeats < 1 ||
      (mode != "Cudss" && mode != "DenseCholesky" && mode != "CPU"))
    throw std::invalid_argument(
        "Usage: timeCudaBatchedWindowLM [CPU|Cudss|DenseCholesky] [repeats]");
  std::mt19937 rng(12345);
  std::vector<NonlinearFactorGraph> graphs;
  std::vector<Values> initials;
  for (int i = 0; i < kBatchSize; ++i) {
    graphs.push_back(buildChainGraph(&rng));
    initials.push_back(buildInitialValues(&rng));
  }
  SparseLevenbergMarquardtParams params;
  params.maxIterations = 30;
  params.fallbackOnUnsupported = false;
  params.linear.backend = mode == "DenseCholesky"
                              ? LinearSolverType::DenseCholesky
                              : LinearSolverType::Cudss;
  auto cpu = [&] {
    Run run;
    for (size_t i = 0; i < graphs.size(); ++i) {
      LevenbergMarquardtOptimizer optimizer(graphs[i], initials[i], params);
      run.values.push_back(optimizer.optimize());
      run.attempts += optimizer.getInnerIterations();
    }
    return run;
  };
  const auto reference = cpu().values;
  auto gpu = [&] {
    Run run;
    auto batch = optimizeBatch(graphs, initials, params);
    run.plans = batch.hostPlans;
    run.layouts = batch.deviceLayouts;
    run.analyses = batch.cudssAnalyses;
    run.validationSeconds = batch.validationSeconds;
    run.setupSeconds = batch.setupSeconds;
    run.values = std::move(batch.values);
    for (const auto& lane : batch.diagnostics) {
      if (lane.backend != SparseLevenbergMarquardtBackend::Device)
        throw std::runtime_error("unexpected CPU fallback");
      run.attempts += lane.lambdaAttempts;
    }
    return run;
  };
  std::vector<double> times;
  for (int rep = 0; rep <= repeats; ++rep) {
    const auto start = Clock::now();
    const Run run = mode == "CPU" ? cpu() : gpu();
    const double seconds =
        std::chrono::duration<double>(Clock::now() - start).count();
    double maxError = 0, maxDelta = 0;
    for (size_t i = 0; i < graphs.size(); ++i) {
      const double expected = graphs[i].error(reference[i]);
      const double actual = graphs[i].error(run.values.at(i));
      const double error = std::abs(actual - expected);
      for (int t = 0; t < kNumBlocks; ++t) {
        const Key key = Symbol('x', t);
        const Vector delta =
            run.values[i].at<Vector>(key) - reference[i].at<Vector>(key);
        if (!delta.allFinite()) throw std::runtime_error("nonfinite solution");
        maxDelta = std::max(maxDelta, delta.lpNorm<Eigen::Infinity>());
      }
      maxError = std::max(maxError, error);
      if (!std::isfinite(actual) || error > 1e-8 + 1e-7 * expected ||
          maxDelta > 2e-5)
        throw std::runtime_error("CPU solution disagreement in graph " +
                                 std::to_string(i) + ", max delta " +
                                 std::to_string(maxDelta));
    }
    if (rep) {
      times.push_back(seconds);
      std::cout << mode << " seconds=" << seconds
                << " attempts=" << run.attempts << " plans=" << run.plans
                << " layouts=" << run.layouts << " analyses=" << run.analyses
                << " validation_s=" << run.validationSeconds
                << " setup_s=" << run.setupSeconds << " max_delta=" << maxDelta
                << " max_objective_difference=" << maxError << std::endl;
    }
  }
  std::sort(times.begin(), times.end());
  std::cout << "median_seconds="
            << (times[(times.size() - 1) / 2] + times[times.size() / 2]) / 2
            << std::endl;
}
