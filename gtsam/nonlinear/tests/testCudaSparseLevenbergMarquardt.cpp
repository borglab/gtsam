/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testCudaSparseLevenbergMarquardt.cpp
 * @brief   Unit tests for the general CUDA sparse Levenberg-Marquardt optimizer
 * @author  Ruogu Li
 * @author  Frank Dellaert
 * @date    Jul 14, 2026
 */

#include <CppUnitLite/TestHarness.h>
#include <cuda_runtime_api.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/types.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/CustomFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/cuda/SparseLevenbergMarquardt.h>
#include <gtsam/nonlinear/cuda/internal/DeviceSparseJacobianNormalEquations.h>
#include <gtsam/nonlinear/cuda/internal/HostSparseJacobian.h>
#include <gtsam/nonlinear/cuda/internal/PcgLmPolicy.h>
#include <gtsam/nonlinear/cuda/internal/SparseJacobianPlan.h>
#include <gtsam/nonlinear/cuda/internal/StreamingSparseJacobianLinearizer.h>
#include <gtsam/sam/RangeFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/ReferenceFrameFactor.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <typeinfo>
#include <utility>
#include <vector>

using namespace gtsam;
using namespace gtsam::cuda;

/* ************************************************************************* */
namespace sparse_lm_fixture {

/// Returns the demangled dynamic type name of one factor in a graph. The factor
/// is bound to a reference first because typeid over an operand with side
/// effects warns under -Wpotentially-evaluated-expression.
std::string FactorTypeName(const NonlinearFactorGraph& graph, size_t index) {
  const NonlinearFactor& factor = *graph[index];
  return demangle(typeid(factor).name());
}

// Verifies PcgLmPolicy::EvaluatesFiniteIterationLimitedStep.
TEST(PcgLmPolicy, EvaluatesFiniteIterationLimitedStep) {
  LinearSolveStats stats;
  stats.backend = LinearSolverType::Pcg;
  stats.lastPcgConverged = false;
  stats.lastPcgBreakdown = false;
  stats.pcgMaxIterationHits = 1;

  CHECK(classifyPcgLmStep(stats) ==
        PcgLmStepDisposition::EvaluateInexactStep);
}

// Verifies PcgLmPolicy::RejectsNumericalBreakdown.
TEST(PcgLmPolicy, RejectsNumericalBreakdown) {
  LinearSolveStats stats;
  stats.backend = LinearSolverType::Pcg;
  stats.lastPcgConverged = false;
  stats.lastPcgBreakdown = true;
  stats.pcgBreakdownCount = 1;

  CHECK(classifyPcgLmStep(stats) ==
        PcgLmStepDisposition::RejectAndRetry);
}


const Key kPose0 = Symbol('x', 0);
const Key kPose1 = Symbol('x', 1);
const Key kPose2 = Symbol('x', 2);
const Key kScalar0 = Symbol('s', 0);
const Key kScalar1 = Symbol('s', 1);
const Key kHeteroPose0 = Symbol('q', 0);
const Key kHeteroPose1 = Symbol('q', 1);
const Key kGlobalPoint = Symbol('l', 0);
const Key kLocalPoint = Symbol('l', 1);

struct Pose2LmProblem {
  NonlinearFactorGraph graph;
  Values initial;
};

bool IsFiniteNonnegativeTiming(double seconds) {
  return std::isfinite(seconds) && seconds >= 0.0;
}

bool AllSparseLmTimingsAreFiniteNonnegative(
    const SparseLevenbergMarquardtStageTimings& timings) {
  return IsFiniteNonnegativeTiming(timings.totalWall) &&
         IsFiniteNonnegativeTiming(timings.initialError) &&
         IsFiniteNonnegativeTiming(timings.plan) &&
         IsFiniteNonnegativeTiming(timings.persistentSetupWall) &&
         IsFiniteNonnegativeTiming(timings.deviceInitializeWall) &&
         IsFiniteNonnegativeTiming(timings.patternH2d) &&
         IsFiniteNonnegativeTiming(timings.structureSetup) &&
         IsFiniteNonnegativeTiming(timings.setupD2h) &&
         IsFiniteNonnegativeTiming(timings.hostZero) &&
         IsFiniteNonnegativeTiming(timings.factorLinearizationAndPackingWall) &&
         IsFiniteNonnegativeTiming(timings.factorLinearizationCpuSum) &&
         IsFiniteNonnegativeTiming(timings.csrPackingCpuSum) &&
         IsFiniteNonnegativeTiming(timings.numericH2d) &&
         IsFiniteNonnegativeTiming(timings.transposeUpdate) &&
         IsFiniteNonnegativeTiming(timings.normalJtJ) &&
         IsFiniteNonnegativeTiming(timings.normalJtb) &&
         IsFiniteNonnegativeTiming(timings.diagonalExtraction) &&
         IsFiniteNonnegativeTiming(timings.oldModelError) &&
         IsFiniteNonnegativeTiming(timings.dampingPreparation) &&
         IsFiniteNonnegativeTiming(timings.dampingApplication) &&
         IsFiniteNonnegativeTiming(timings.cudssAnalysis) &&
         IsFiniteNonnegativeTiming(timings.cudssFactorAndSolve) &&
         IsFiniteNonnegativeTiming(timings.cudssDataInfoBoundaryWall) &&
         IsFiniteNonnegativeTiming(timings.newModelError) &&
         IsFiniteNonnegativeTiming(timings.attemptD2h) &&
         IsFiniteNonnegativeTiming(timings.attemptHostBuild) &&
         IsFiniteNonnegativeTiming(timings.retract) &&
         IsFiniteNonnegativeTiming(timings.nonlinearTrialError);
}

bool AllSparseLmTimingsAreZero(const SparseLevenbergMarquardtStageTimings& timings) {
  return timings.totalWall == 0.0 && timings.initialError == 0.0 &&
         timings.plan == 0.0 && timings.persistentSetupWall == 0.0 &&
         timings.deviceInitializeWall == 0.0 && timings.patternH2d == 0.0 &&
         timings.structureSetup == 0.0 && timings.setupD2h == 0.0 &&
         timings.hostZero == 0.0 &&
         timings.factorLinearizationAndPackingWall == 0.0 &&
         timings.factorLinearizationCpuSum == 0.0 &&
         timings.csrPackingCpuSum == 0.0 && timings.numericH2d == 0.0 &&
         timings.transposeUpdate == 0.0 && timings.normalJtJ == 0.0 &&
         timings.normalJtb == 0.0 && timings.diagonalExtraction == 0.0 &&
         timings.oldModelError == 0.0 && timings.dampingPreparation == 0.0 &&
         timings.dampingApplication == 0.0 && timings.cudssAnalysis == 0.0 &&
         timings.cudssFactorAndSolve == 0.0 &&
         timings.cudssDataInfoBoundaryWall == 0.0 &&
         timings.newModelError == 0.0 && timings.attemptD2h == 0.0 &&
         timings.attemptHostBuild == 0.0 && timings.retract == 0.0 &&
         timings.nonlinearTrialError == 0.0;
}

Pose2LmProblem MakePose2LmProblem() {
  Pose2LmProblem problem;
  const auto priorNoise =
      noiseModel::Diagonal::Sigmas((Vector(3) << 0.15, 0.15, 0.1).finished());
  const auto odometryNoise =
      noiseModel::Diagonal::Sigmas((Vector(3) << 0.2, 0.2, 0.15).finished());

  problem.graph.emplace_shared<PriorFactor<Pose2>>(kPose0, Pose2(0.0, 0.0, 0.0),
                                                   priorNoise);
  problem.graph.emplace_shared<BetweenFactor<Pose2>>(
      kPose0, kPose1, Pose2(2.0, 0.2, 0.1), odometryNoise);
  problem.graph.emplace_shared<BetweenFactor<Pose2>>(
      kPose1, kPose2, Pose2(1.5, -0.1, -0.08), odometryNoise);

  problem.initial.insert(kPose0, Pose2(0.35, -0.25, 0.18));
  problem.initial.insert(kPose1, Pose2(2.45, -0.35, -0.05));
  problem.initial.insert(kPose2, Pose2(3.15, 0.45, 0.2));
  return problem;
}

SparseLevenbergMarquardtResult RunTwoOuterProfiledPose2(
    const Pose2LmProblem& problem, bool collectTiming) {
  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 2;
  params.relativeErrorTol = 0.0;
  params.absoluteErrorTol = 0.0;
  params.errorTol = 0.0;
  params.useFixedLambdaFactor = true;
  params.collectTiming = collectTiming;

  SparseLevenbergMarquardtOptimizer optimizer(problem.graph,
                                                  problem.initial, params);
  (void)optimizer.optimize();
  return optimizer.result();
}

bool SparseLmSizesAndTransfersAreExact(
    const SparseLevenbergMarquardtResult& result,
    const NonlinearFactorGraph& graph, const SparseJacobianPlan& plan) {
  const SparseLevenbergMarquardtSystemSize& size = result.systemSize;
  const SparseLevenbergMarquardtTransferCounts& transfers = result.transfers;
  if (size.factors != graph.size() ||
      size.jacobianRows != static_cast<size_t>(plan.rows()) ||
      size.jacobianColumns != static_cast<size_t>(plan.columns()) ||
      size.jacobianNonzeros != static_cast<size_t>(plan.nonzeros()) ||
      size.normalNonzeros == 0) {
    return false;
  }

  const size_t expectedPatternH2d =
      sizeof(int) * (static_cast<size_t>(plan.rows() + 1 + plan.nonzeros()) +
                     static_cast<size_t>(plan.columns() + 1 +
                                         size.normalNonzeros + plan.columns()));
  const size_t expectedSetupD2h =
      2 * sizeof(int) *
      static_cast<size_t>(plan.columns() + 1 + size.normalNonzeros);
  const size_t expectedNumericH2d =
      result.outerLinearizations * sizeof(double) *
      static_cast<size_t>(plan.nonzeros() + plan.rows());
  const size_t expectedAttemptD2h = result.lambdaAttempts * sizeof(double) *
                                    static_cast<size_t>(plan.columns() + 2);

  return transfers.patternH2dBytes == expectedPatternH2d &&
         transfers.setupD2hBytes == expectedSetupD2h &&
         transfers.numericH2dBytes == expectedNumericH2d &&
         transfers.attemptD2hBytes == expectedAttemptD2h &&
         transfers.totalH2dBytes() == expectedPatternH2d + expectedNumericH2d &&
         transfers.totalD2hBytes() ==
             expectedSetupD2h + expectedAttemptD2h + transfers.pcgD2hBytes;
}

bool HasCudaDevice() {
  int count = 0;
  const cudaError_t status = cudaGetDeviceCount(&count);
  if (status != cudaSuccess) {
    // Do not leave a discovery error pending for a subsequent fallback test.
    (void)cudaGetLastError();
    return false;
  }
  return count > 0;
}

bool CanRunSparseLevenbergMarquardt() {
#if GTSAM_ENABLE_CUDSS
  return HasCudaDevice() &&
         DeviceSparseJacobianNormalEquations::preflightCapability().supported;
#else
  return false;
#endif
}

bool CanRunCudaSparsePcg() {
  return HasCudaDevice() &&
         DeviceSparseJacobianNormalEquations::preflightCapability(
             DeviceNormalSolverBackend::Pcg)
             .supported;
}

bool CanRunBatchBackend(LinearSolverType backend) {
  if (backend == LinearSolverType::Pcg) return CanRunCudaSparsePcg();
  if (backend == LinearSolverType::Cudss)
    return CanRunSparseLevenbergMarquardt();
  // Dense Cholesky also materializes the normal matrix with SpGEMMreuse.
  return HasCudaDevice() &&
         DeviceSparseJacobianNormalEquations::preflightCapability().supported;
}

class HessianOnlyScalarFactor : public NonlinearFactor {
 public:
  HessianOnlyScalarFactor(Key key, double target)
      : NonlinearFactor(KeyVector{key}), key_(key), target_(target) {}

  size_t dim() const override { return 1; }

  double error(const Values& values) const override {
    const double residual = values.at<double>(key_) - target_;
    return 0.5 * residual * residual;
  }

  std::shared_ptr<GaussianFactor> linearize(
      const Values& values) const override {
    const double residual = values.at<double>(key_) - target_;
    return std::make_shared<HessianFactor>(
        key_, Matrix::Identity(1, 1), Vector1(-residual), residual * residual);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<HessianOnlyScalarFactor>(*this);
  }

 private:
  Key key_;
  double target_;
};

struct ChangingRowState {
  mutable std::mutex mutex;
  std::vector<double> linearizedAt;
};

class ChangingRowScalarFactor : public NonlinearFactor {
 public:
  ChangingRowScalarFactor(Key key, double target,
                          std::shared_ptr<ChangingRowState> state)
      : NonlinearFactor(KeyVector{key}),
        key_(key),
        target_(target),
        state_(std::move(state)) {}

  size_t dim() const override { return 1; }
  bool sendable() const override { return false; }

  double error(const Values& values) const override {
    const double residual = values.at<double>(key_) - target_;
    return 0.5 * residual * residual;
  }

  std::shared_ptr<GaussianFactor> linearize(
      const Values& values) const override {
    const double value = values.at<double>(key_);
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      state_->linearizedAt.push_back(value);
    }

    const Eigen::Index rows = value < 0.0 ? 1 : 2;
    const double scale = 1.0 / std::sqrt(static_cast<double>(rows));
    const Matrix A = Matrix::Constant(rows, 1, scale);
    const Vector b = Vector::Constant(rows, (target_ - value) * scale);
    return std::make_shared<JacobianFactor>(key_, A, b);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<ChangingRowScalarFactor>(*this);
  }

 private:
  Key key_;
  double target_;
  std::shared_ptr<ChangingRowState> state_;
};

class NullLinearizationFactor : public NonlinearFactor {
 public:
  explicit NullLinearizationFactor(Key key) : NonlinearFactor(KeyVector{key}) {}
  size_t dim() const override { return 1; }
  bool active(const Values& values) const override {
    return values.at<double>(keys().front()) < 0.0;
  }
  double error(const Values& values) const override {
    return active(values) ? 1.0 : 0.0;
  }
  std::shared_ptr<GaussianFactor> linearize(const Values&) const override {
    return nullptr;
  }
};

class ZeroRowScalarFactor : public NonlinearFactor {
 public:
  explicit ZeroRowScalarFactor(Key key) : NonlinearFactor(KeyVector{key}) {}

  size_t dim() const override { return 0; }
  double error(const Values&) const override { return 0.0; }
  std::shared_ptr<GaussianFactor> linearize(const Values&) const override {
    return {};
  }
  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<ZeroRowScalarFactor>(*this);
  }
};

class NonFiniteJacobianScalarFactor : public NonlinearFactor {
 public:
  explicit NonFiniteJacobianScalarFactor(Key key)
      : NonlinearFactor(KeyVector{key}), key_(key) {}

  size_t dim() const override { return 1; }
  double error(const Values& values) const override {
    const double value = values.at<double>(key_);
    return 0.5 * value * value;
  }
  std::shared_ptr<GaussianFactor> linearize(
      const Values& values) const override {
    Matrix A = Matrix::Identity(1, 1);
    A(0, 0) = std::numeric_limits<double>::quiet_NaN();
    return std::make_shared<JacobianFactor>(key_, A,
                                            Vector1(-values.at<double>(key_)));
  }
  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<NonFiniteJacobianScalarFactor>(*this);
  }

 private:
  Key key_;
};

struct CustomCallbackState {
  std::atomic<size_t> errorCalls{0};
  std::atomic<size_t> jacobianCalls{0};
  mutable std::mutex mutex;
  std::vector<std::thread::id> jacobianThreads;
};

struct SnapshotState {
  mutable std::mutex mutex;
  std::vector<Values> linearizationPoints;
};

class RecordingPoint2PriorFactor : public NoiseModelFactorN<Point2> {
 public:
  using Base = NoiseModelFactorN<Point2>;

  RecordingPoint2PriorFactor(Key key, const Point2& prior,
                             const SharedNoiseModel& model,
                             std::shared_ptr<SnapshotState> snapshots)
      : Base(model, key), prior_(prior), snapshots_(std::move(snapshots)) {}

  bool sendable() const override { return false; }

  Vector evaluateError(const Point2& point,
                       OptionalMatrixType H = OptionalNone) const override {
    if (H) *H = Matrix::Identity(2, 2);
    return point - prior_;
  }

  std::shared_ptr<GaussianFactor> linearize(
      const Values& values) const override {
    {
      std::lock_guard<std::mutex> lock(snapshots_->mutex);
      snapshots_->linearizationPoints.push_back(values);
    }
    return NoiseModelFactor::linearize(values);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<RecordingPoint2PriorFactor>(*this);
  }

 private:
  Point2 prior_;
  std::shared_ptr<SnapshotState> snapshots_;
};

struct DenseJacobianReference {
  Matrix jacobian;
  Vector rhs;
};

Matrix DenseFromCsr(const SparseJacobianPlan& plan,
                    const HostSparseJacobian& host) {
  Matrix dense = Matrix::Zero(plan.rows(), plan.columns());
  for (int row = 0; row < plan.rows(); ++row) {
    for (int index = plan.rowPointers()[static_cast<size_t>(row)];
         index < plan.rowPointers()[static_cast<size_t>(row + 1)]; ++index) {
      dense(row, plan.columnIndices()[static_cast<size_t>(index)]) =
          host.valuesData()[static_cast<size_t>(index)];
    }
  }
  return dense;
}

Vector RhsFromHost(const HostSparseJacobian& host) {
  Vector rhs(static_cast<Eigen::Index>(host.rhsSize()));
  for (size_t row = 0; row < host.rhsSize(); ++row) {
    rhs(static_cast<Eigen::Index>(row)) = host.rhsData()[row];
  }
  return rhs;
}

DenseJacobianReference AssembleDenseReferenceBySlot(
    const NonlinearFactorGraph& graph, const Values& values,
    const KeyInfo& columns, const SparseJacobianPlan& plan) {
  DenseJacobianReference reference{Matrix::Zero(plan.rows(), plan.columns()),
                                   Vector::Zero(plan.rows())};
  const GaussianFactorGraph::shared_ptr linear = graph.linearize(values);
  if (linear->size() != graph.size()) {
    throw std::runtime_error("reference linearization lost graph slots");
  }

  for (size_t factorIndex = 0; factorIndex < linear->size(); ++factorIndex) {
    const GaussianFactor::shared_ptr& gaussian = (*linear)[factorIndex];
    if (!gaussian) continue;
    const auto jacobian = std::dynamic_pointer_cast<JacobianFactor>(gaussian);
    if (!jacobian) {
      throw std::runtime_error("reference requires JacobianFactor results");
    }

    const auto [localA, localB] = jacobian->jacobian();
    const SparseJacobianFactorWritePlan& factorPlan = plan.factor(factorIndex);
    Eigen::Index localColumn = 0;
    for (const Key key : jacobian->keys()) {
      const KeyInfoEntry& column = columns.at(key);
      reference.jacobian.block(
          factorPlan.rowBegin, static_cast<Eigen::Index>(column.start),
          factorPlan.rowCount, static_cast<Eigen::Index>(column.dim)) =
          localA.middleCols(localColumn,
                            static_cast<Eigen::Index>(column.dim));
      localColumn += static_cast<Eigen::Index>(column.dim);
    }
    reference.rhs.segment(factorPlan.rowBegin, factorPlan.rowCount) = localB;
  }
  return reference;
}

SharedNoiseModel MakeHeterogeneousNoise(const Vector& sigmas, bool robust) {
  const SharedNoiseModel diagonal = noiseModel::Diagonal::Sigmas(sigmas);
  if (!robust) return diagonal;
  return noiseModel::Robust::Create(
      noiseModel::mEstimator::Huber::Create(1.345), diagonal);
}

struct HeterogeneousProblem {
  NonlinearFactorGraph graph;
  Values initial;
  std::shared_ptr<SnapshotState> snapshots;
};

HeterogeneousProblem MakeHeterogeneousProblem(bool robust) {
  HeterogeneousProblem problem;
  problem.snapshots = std::make_shared<SnapshotState>();

  const Pose2 truePose0(0.3, -0.2, 0.15);
  const Pose2 odometry(1.2, 0.1, -0.08);
  const Pose2 truePose1 = truePose0.compose(odometry);
  const Point2 trueGlobal(2.4, 1.1);
  const Point2 trueLocal = truePose0.transformFrom(trueGlobal);
  const double trueRange = (trueGlobal - truePose1.translation()).norm();

  problem.graph.emplace_shared<PriorFactor<Pose2>>(
      kHeteroPose0, truePose0,
      MakeHeterogeneousNoise((Vector(3) << 0.12, 0.18, 0.09).finished(),
                             robust));
  problem.graph.push_back(std::make_shared<RecordingPoint2PriorFactor>(
      kGlobalPoint, trueGlobal,
      MakeHeterogeneousNoise((Vector(2) << 0.2, 0.15).finished(), robust),
      problem.snapshots));
  problem.graph.emplace_shared<BetweenFactor<Pose2>>(
      kHeteroPose0, kHeteroPose1, odometry,
      MakeHeterogeneousNoise((Vector(3) << 0.16, 0.14, 0.11).finished(),
                             robust));
  problem.graph.emplace_shared<RangeFactor<Pose2, Point2>>(
      kHeteroPose1, kGlobalPoint, trueRange,
      MakeHeterogeneousNoise(Vector1(0.12), robust));
  problem.graph.emplace_shared<ReferenceFrameFactor<Point2, Pose2>>(
      kGlobalPoint, kHeteroPose0, kLocalPoint,
      MakeHeterogeneousNoise((Vector(2) << 0.18, 0.22).finished(), robust));

  problem.initial.insert(
      kHeteroPose0,
      truePose0.retract((Vector(3) << 0.28, -0.24, 0.16).finished()));
  problem.initial.insert(
      kHeteroPose1,
      truePose1.retract((Vector(3) << -0.35, 0.31, -0.13).finished()));
  problem.initial.insert(kGlobalPoint, trueGlobal + Point2(0.42, -0.36));
  problem.initial.insert(kLocalPoint, trueLocal + Point2(-0.33, 0.29));
  return problem;
}

struct HookRecord {
  size_t iteration = 0;
  double oldError = 0.0;
  double newError = 0.0;
};

struct ReferenceAttempt {
  size_t acceptedIterationsBeforeAttempt = 0;
  // Match the existing CUDA SFM profile convention: zero-based per outer
  // linearization, resetting after each accepted step.
  size_t attempt = 0;
  double lambda = 0.0;
  bool accepted = false;
};

struct ReferenceLmRun {
  Values values;
  SparseLevenbergMarquardtTerminationReason termination =
      SparseLevenbergMarquardtTerminationReason::None;
  size_t outerLinearizations = 0;
  size_t acceptedSteps = 0;
  size_t lambdaAttempts = 0;
  double initialError = 0.0;
  double finalError = 0.0;
  double finalLambda = 0.0;
  std::vector<ReferenceAttempt> attempts;
  std::vector<HookRecord> hooks;
};

VectorValues ReferenceSqrtHessianDiagonal(
    const GaussianFactorGraph& linear, const LevenbergMarquardtParams& params) {
  VectorValues result;
  if (!params.dampingParams.diagonalDamping) return result;

  result = linear.hessianDiagonal();
  for (auto& [key, diagonal] : result) {
    (void)key;
    diagonal = diagonal.cwiseMax(params.dampingParams.minDiagonal)
                   .cwiseMin(params.dampingParams.maxDiagonal)
                   .cwiseSqrt();
  }
  return result;
}

// Drive GTSAM's public CPU tryLambda() one attempt at a time. This keeps the
// expected state-machine trace independent of the CUDA optimizer while using
// the same accepted/rejected-step semantics as ordinary GTSAM LM.
ReferenceLmRun RunCpuTryLambdaReference(
    const NonlinearFactorGraph& graph, const Values& initial,
    const LevenbergMarquardtParams& requestedParams) {
  ReferenceLmRun result;
  result.values = initial;
  result.initialError = graph.error(initial);
  result.finalError = result.initialError;
  result.finalLambda = requestedParams.lambdaInitial;

  if (result.initialError <= requestedParams.errorTol) {
    result.termination = SparseLevenbergMarquardtTerminationReason::ErrorThreshold;
    return result;
  }
  if (requestedParams.maxIterations == 0) {
    result.termination = SparseLevenbergMarquardtTerminationReason::MaxIterations;
    return result;
  }

  LevenbergMarquardtParams cpuParams = requestedParams;
  cpuParams.iterationHook = {};
  LevenbergMarquardtOptimizer optimizer(graph, initial, cpuParams);

  while (true) {
    const double previousError = optimizer.error();
    const size_t acceptedBefore = optimizer.iterations();
    const GaussianFactorGraph::shared_ptr linear = optimizer.linearize();
    const VectorValues sqrtDiagonal =
        ReferenceSqrtHessianDiagonal(*linear, cpuParams);
    ++result.outerLinearizations;

    bool accepted = false;
    size_t attemptWithinOuter = 0;
    while (true) {
      const double lambdaBeforeAttempt = optimizer.lambda();
      const bool stop = optimizer.tryLambda(*linear, sqrtDiagonal);
      accepted = optimizer.iterations() > acceptedBefore;

      ++result.lambdaAttempts;
      result.attempts.push_back(ReferenceAttempt{
          acceptedBefore, attemptWithinOuter++, lambdaBeforeAttempt, accepted});
      if (stop) break;
    }

    result.hooks.push_back(
        HookRecord{optimizer.iterations(), previousError, optimizer.error()});

    if (!accepted) {
      result.termination = optimizer.lambda() >= cpuParams.lambdaUpperBound
                               ? SparseLevenbergMarquardtTerminationReason::LambdaUpperBound
                               : SparseLevenbergMarquardtTerminationReason::SmallCostChange;
      break;
    }
    if (optimizer.iterations() >= cpuParams.maxIterations) {
      result.termination = SparseLevenbergMarquardtTerminationReason::MaxIterations;
      break;
    }
    if (checkConvergence(cpuParams, previousError, optimizer.error())) {
      result.termination = SparseLevenbergMarquardtTerminationReason::Converged;
      break;
    }
  }

  result.values = optimizer.values();
  result.acceptedSteps = optimizer.iterations();
  result.finalError = optimizer.error();
  result.finalLambda = optimizer.lambda();
  return result;
}

void CheckCpuFallback(
    TestResult& result_, const std::string& name_,
    const NonlinearFactorGraph& graph, const Values& initial,
    SparseLevenbergMarquardtFallbackReason expectedReason,
    DirectJacobianFailure expectedFailure = DirectJacobianFailure::None,
    size_t expectedFactorIndex = std::numeric_limits<size_t>::max(),
    const std::string& expectedStatusDetail = {},
    const std::string& exactFallbackDetail = {}) {
  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 20;
  params.collectTiming = true;

  const Values expected =
      LevenbergMarquardtOptimizer(graph, initial, params).optimize();
  SparseLevenbergMarquardtOptimizer optimizer(graph, initial, params);
  const Values actual = optimizer.optimize();
  const SparseLevenbergMarquardtResult& result = optimizer.result();

  DOUBLES_EQUAL(graph.error(expected), graph.error(actual), 1e-8);
  EXPECT(assert_equal(expected, actual, 1e-7));
  CHECK(result.backend == SparseLevenbergMarquardtBackend::CpuFallback);
  CHECK(result.fallbackReason == expectedReason);
  CHECK(result.fallbackStatus.failure == expectedFailure);
  CHECK(!result.fallbackDetail.empty());
  if (!expectedStatusDetail.empty()) {
    CHECK(result.fallbackStatus.detail == expectedStatusDetail);
  }
  if (!exactFallbackDetail.empty()) {
    CHECK(result.fallbackDetail == exactFallbackDetail);
  }
  DOUBLES_EQUAL(graph.error(initial), result.initialError, 1e-12);
  DOUBLES_EQUAL(graph.error(actual), result.finalError, 1e-12);
  if (expectedReason == SparseLevenbergMarquardtFallbackReason::PlanIncompatible) {
    CHECK(std::isfinite(result.timings.plan));
    CHECK(result.timings.plan > 0.0);
  }

  if (expectedFailure != DirectJacobianFailure::None) {
    EXPECT_LONGS_EQUAL(expectedFactorIndex, result.fallbackStatus.factorIndex);
    CHECK(!result.fallbackStatus.detail.empty());
    CHECK(result.fallbackDetail.find(std::to_string(expectedFactorIndex)) !=
          std::string::npos);
    const std::string dynamicFactorType =
        FactorTypeName(graph, expectedFactorIndex);
    CHECK(result.fallbackDetail.find(dynamicFactorType) != std::string::npos);
    CHECK(result.fallbackDetail.find(result.fallbackStatus.detail) !=
          std::string::npos);
  }

  params.fallbackOnUnsupported = false;
  std::string thrownDetail;
  try {
    SparseLevenbergMarquardtOptimizer disabled(graph, initial, params);
    (void)disabled.optimize();
    CHECK(false);
  } catch (const std::runtime_error& error) {
    thrownDetail = error.what();
  }
  CHECK(!thrownDetail.empty());
  CHECK(thrownDetail.find(result.fallbackDetail) != std::string::npos);
  if (!exactFallbackDetail.empty()) {
    CHECK(thrownDetail == exactFallbackDetail);
  }
  if (expectedFailure != DirectJacobianFailure::None) {
    CHECK(thrownDetail.find(std::to_string(expectedFactorIndex)) !=
          std::string::npos);
    CHECK(thrownDetail.find(
              FactorTypeName(graph, expectedFactorIndex)) !=
          std::string::npos);
  }
}


static_assert(std::is_base_of_v<LevenbergMarquardtParams,
                                SparseLevenbergMarquardtParams>);

// Verifies SparseLevenbergMarquardt::ExposesPrototypeParamsDefaults.
TEST(SparseLevenbergMarquardt, ExposesPrototypeParamsDefaults) {
  const SparseLevenbergMarquardtParams params;
  CHECK(params.fallbackOnUnsupported);
  CHECK(!params.collectTiming);
  CHECK(!params.collectAttemptTrace);
  CHECK(!params.validateStructureEveryIteration);
}

// Verifies SparseLevenbergMarquardt::ProfilesTwoAcceptedOuterIterationsWithExactTransfers.
TEST(SparseLevenbergMarquardt,
     ProfilesTwoAcceptedOuterIterationsWithExactTransfers) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();
  const KeyInfo columns(problem.initial.dims());
  const SparseJacobianPlan plan(problem.graph, columns);
  const SparseLevenbergMarquardtResult result =
      RunTwoOuterProfiledPose2(problem, true);

  CHECK(result.backend == SparseLevenbergMarquardtBackend::Device);
  EXPECT_LONGS_EQUAL(2, result.outerLinearizations);
  EXPECT_LONGS_EQUAL(2, result.acceptedSteps);
  EXPECT_LONGS_EQUAL(1, result.cudssAnalyses);
  CHECK(result.lambdaAttempts >= result.acceptedSteps);
  CHECK(SparseLmSizesAndTransfersAreExact(result, problem.graph, plan));
  CHECK(AllSparseLmTimingsAreFiniteNonnegative(result.timings));
  CHECK(result.timings.totalWall > 0.0);
  CHECK(result.timings.factorLinearizationCpuSum > 0.0);
  CHECK(result.timings.cudssAnalysis > 0.0);
  CHECK(result.timings.cudssFactorAndSolve > 0.0);
  CHECK(result.timings.cudssDataInfoBoundaryWall > 0.0);
  const double mappedDeviceStageTotal =
      result.timings.patternH2d + result.timings.structureSetup +
      result.timings.setupD2h + result.timings.numericH2d +
      result.timings.transposeUpdate + result.timings.normalJtJ +
      result.timings.normalJtb + result.timings.diagonalExtraction +
      result.timings.oldModelError + result.timings.dampingPreparation +
      result.timings.dampingApplication + result.timings.cudssAnalysis +
      result.timings.cudssFactorAndSolve + result.timings.newModelError +
      result.timings.attemptD2h;
  CHECK(mappedDeviceStageTotal > 0.0);
}

// Verifies SparseLevenbergMarquardt::TimingDisabledKeepsTimingsZeroAndExactTransfers.
TEST(SparseLevenbergMarquardt,
     TimingDisabledKeepsTimingsZeroAndExactTransfers) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();
  const KeyInfo columns(problem.initial.dims());
  const SparseJacobianPlan plan(problem.graph, columns);
  const SparseLevenbergMarquardtResult result =
      RunTwoOuterProfiledPose2(problem, false);

  CHECK(result.backend == SparseLevenbergMarquardtBackend::Device);
  EXPECT_LONGS_EQUAL(2, result.outerLinearizations);
  EXPECT_LONGS_EQUAL(2, result.acceptedSteps);
  EXPECT_LONGS_EQUAL(1, result.cudssAnalyses);
  CHECK(SparseLmSizesAndTransfersAreExact(result, problem.graph, plan));
  CHECK(AllSparseLmTimingsAreZero(result.timings));
}


void CheckPose2Parity(TestResult& result_, const std::string& name_,
                      bool diagonalDamping) {
  if (!CanRunSparseLevenbergMarquardt()) return;

  const Pose2LmProblem problem = MakePose2LmProblem();
  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 20;
  params.dampingParams.diagonalDamping = diagonalDamping;

  const Values expected =
      LevenbergMarquardtOptimizer(problem.graph, problem.initial, params)
          .optimize();
  SparseLevenbergMarquardtOptimizer optimizer(problem.graph,
                                                  problem.initial, params);
  const Values actual = optimizer.optimize();
  const SparseLevenbergMarquardtResult& result = optimizer.result();

  DOUBLES_EQUAL(problem.graph.error(expected), problem.graph.error(actual),
                1e-8);
  EXPECT(assert_equal(expected, actual, 1e-7));
  EXPECT(assert_equal(actual, optimizer.values(), 1e-12));
  DOUBLES_EQUAL(problem.graph.error(actual), optimizer.error(), 1e-12);
  CHECK(result.backend == SparseLevenbergMarquardtBackend::Device);
  CHECK(result.fallbackReason == SparseLevenbergMarquardtFallbackReason::None);
  CHECK(result.termination != SparseLevenbergMarquardtTerminationReason::None);
  DOUBLES_EQUAL(problem.graph.error(problem.initial), result.initialError,
                1e-12);
  DOUBLES_EQUAL(problem.graph.error(actual), result.finalError, 1e-12);
  EXPECT_LONGS_EQUAL(1, result.cudssAnalyses);
}


// Verifies SparseLevenbergMarquardt::MatchesCpuPose2Result.
TEST(SparseLevenbergMarquardt, MatchesCpuPose2Result) {
  CheckPose2Parity(result_, name_, true);
}

// Verifies SparseLevenbergMarquardt::MatchesCpuPose2ResultWithIdentityDamping.
TEST(SparseLevenbergMarquardt, MatchesCpuPose2ResultWithIdentityDamping) {
  CheckPose2Parity(result_, name_, false);
}

// Verifies SparseLevenbergMarquardt::FallsBackForPlanIncompatible.
TEST(SparseLevenbergMarquardt, FallsBackForPlanIncompatible) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  Pose2LmProblem problem = MakePose2LmProblem();
  problem.initial.insert(Symbol('u', 0), Point2(3.0, -2.0));
  CheckCpuFallback(result_, name_, problem.graph, problem.initial,
                   SparseLevenbergMarquardtFallbackReason::PlanIncompatible);
}

// Verifies SparseLevenbergMarquardt::FallsBackForDirectJacobianSemanticFailure.
TEST(SparseLevenbergMarquardt, FallsBackForDirectJacobianSemanticFailure) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  NonlinearFactorGraph graph;
  graph.emplace_shared<PriorFactor<Pose2>>(kPose0, Pose2(),
                                           noiseModel::Constrained::All(3));
  Values initial;
  initial.insert(kPose0, Pose2(0.2, -0.1, 0.05));

  CheckCpuFallback(result_, name_, graph, initial,
                   SparseLevenbergMarquardtFallbackReason::DirectJacobianUnsupported,
                   DirectJacobianFailure::ConstrainedFactor, 0);
}

// A Hessian linearization triggers scalar fallback and is invalid in a batch.
TEST(SparseLevenbergMarquardt, ReturnedHessianFallsBackOnlyForScalarLM) {
  if (!CanRunSparseLevenbergMarquardt()) return;

  NonlinearFactorGraph graph;
  graph.emplace_shared<PriorFactor<double>>(
      kScalar0, 1.0, noiseModel::Isotropic::Sigma(1, 0.5));
  graph.push_back(std::make_shared<HessianOnlyScalarFactor>(kScalar0, 2.0));
  Values initial;
  initial.insert(kScalar0, -3.0);

  CheckCpuFallback(result_, name_, graph, initial,
                   SparseLevenbergMarquardtFallbackReason::DirectJacobianUnsupported,
                   DirectJacobianFailure::UnsupportedGaussianFactor, 1,
                   "expected JacobianFactor, got " +
                       demangle(typeid(HessianFactor).name()));
  CHECK_EXCEPTION(optimizeBatch({graph}, {initial}), std::invalid_argument);
}

// Verifies SparseLevenbergMarquardt::ChangingRowsRestartCpuFromOriginalAfterAcceptedCudaPrefix.
TEST(SparseLevenbergMarquardt,
     ChangingRowsRestartCpuFromOriginalAfterAcceptedCudaPrefix) {
  if (!CanRunSparseLevenbergMarquardt()) return;

  const auto changingState = std::make_shared<ChangingRowState>();
  NonlinearFactorGraph graph;
  graph.emplace_shared<PriorFactor<double>>(kScalar0, 2.0,
                                            noiseModel::Unit::Create(1));
  graph.push_back(
      std::make_shared<ChangingRowScalarFactor>(kScalar0, 2.0, changingState));
  Values initial;
  initial.insert(kScalar0, -2.0);

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 10;
  params.collectTiming = true;
  const Values expected =
      LevenbergMarquardtOptimizer(graph, initial, params).optimize();
  {
    std::lock_guard<std::mutex> lock(changingState->mutex);
    changingState->linearizedAt.clear();
  }

  std::vector<HookRecord> hooks;
  params.iterationHook = [&](size_t iteration, double oldError,
                             double newError) {
    hooks.push_back(HookRecord{iteration, oldError, newError});
  };
  SparseLevenbergMarquardtOptimizer optimizer(graph, initial, params);
  const Values actual = optimizer.optimize();
  const SparseLevenbergMarquardtResult& result = optimizer.result();

  EXPECT(assert_equal(expected, actual, 1e-9));
  DOUBLES_EQUAL(graph.error(expected), graph.error(actual), 1e-10);
  CHECK(result.backend == SparseLevenbergMarquardtBackend::CpuFallback);
  CHECK(result.fallbackReason ==
        SparseLevenbergMarquardtFallbackReason::DirectJacobianUnsupported);
  CHECK(result.fallbackStatus.failure ==
        DirectJacobianFailure::StructuralMismatch);
  EXPECT_LONGS_EQUAL(1, result.fallbackStatus.factorIndex);
  CHECK(result.fallbackStatus.detail ==
        "Jacobian row count does not match the sparse plan");
  CHECK(result.fallbackDetail.find("1") != std::string::npos);
  CHECK(result.fallbackDetail.find(FactorTypeName(graph, 1)) !=
        std::string::npos);

  // Result counters intentionally describe only the abandoned CUDA prefix;
  // the final Values/error below describe a fresh CPU solve from `initial`.
  EXPECT_LONGS_EQUAL(2, result.outerLinearizations);
  EXPECT_LONGS_EQUAL(1, result.iterations);
  EXPECT_LONGS_EQUAL(1, result.acceptedSteps);
  EXPECT_LONGS_EQUAL(1, result.lambdaAttempts);
  EXPECT_LONGS_EQUAL(1, result.cudssAnalyses);
  const KeyInfo prefixColumns(initial.dims());
  const SparseJacobianPlan prefixPlan(graph, prefixColumns);
  CHECK(result.systemSize.factors == graph.size());
  CHECK(result.systemSize.jacobianRows ==
        static_cast<size_t>(prefixPlan.rows()));
  CHECK(result.systemSize.jacobianColumns ==
        static_cast<size_t>(prefixPlan.columns()));
  CHECK(result.systemSize.jacobianNonzeros ==
        static_cast<size_t>(prefixPlan.nonzeros()));
  CHECK(result.systemSize.normalNonzeros > 0);
  CHECK(result.transfers.numericH2dBytes ==
        sizeof(double) *
            static_cast<size_t>(prefixPlan.nonzeros() + prefixPlan.rows()));
  CHECK(result.transfers.attemptD2hBytes ==
        sizeof(double) * static_cast<size_t>(prefixPlan.columns() + 2));
  CHECK(result.transfers.patternH2dBytes > 0);
  CHECK(result.transfers.setupD2hBytes > 0);
  CHECK(result.timings.totalWall > 0.0);
  DOUBLES_EQUAL(graph.error(initial), result.initialError, 1e-12);
  DOUBLES_EQUAL(graph.error(actual), result.finalError, 1e-12);

  std::vector<double> linearizedAt;
  {
    std::lock_guard<std::mutex> lock(changingState->mutex);
    linearizedAt = changingState->linearizedAt;
  }
  CHECK(linearizedAt.size() >= 3);
  DOUBLES_EQUAL(-2.0, linearizedAt[0], 1e-12);
  CHECK(linearizedAt[1] > 0.0);
  DOUBLES_EQUAL(-2.0, linearizedAt[2], 1e-12);

  // Hooks are also two-phase: one accepted CUDA iteration is reported, then
  // CPU LM restarts its iteration numbering and old error from the original.
  CHECK(hooks.size() >= 2);
  EXPECT_LONGS_EQUAL(1, hooks[0].iteration);
  EXPECT_LONGS_EQUAL(1, hooks[1].iteration);
  DOUBLES_EQUAL(graph.error(initial), hooks[0].oldError, 1e-12);
  DOUBLES_EQUAL(graph.error(initial), hooks[1].oldError, 1e-12);

  params.fallbackOnUnsupported = false;
  params.iterationHook = {};
  std::string disabledDetail;
  try {
    SparseLevenbergMarquardtOptimizer disabled(graph, initial, params);
    (void)disabled.optimize();
    CHECK(false);
  } catch (const std::runtime_error& error) {
    disabledDetail = error.what();
  }
  CHECK(disabledDetail.find("factor 1") != std::string::npos);
  CHECK(disabledDetail.find(FactorTypeName(graph, 1)) !=
        std::string::npos);
  CHECK(disabledDetail.find(
            "Jacobian row count does not match the sparse plan") !=
        std::string::npos);
}

// Verifies SparseLevenbergMarquardt::ZeroRowOnlyKeyIsPlanIncompatibleButCpuOrderingCanSolve.
TEST(SparseLevenbergMarquardt,
     ZeroRowOnlyKeyIsPlanIncompatibleButCpuOrderingCanSolve) {
  if (!CanRunSparseLevenbergMarquardt()) return;

  NonlinearFactorGraph graph;
  graph.emplace_shared<PriorFactor<double>>(kScalar0, 1.5,
                                            noiseModel::Unit::Create(1));
  graph.push_back(std::make_shared<ZeroRowScalarFactor>(kScalar1));
  Values initial;
  initial.insert(kScalar0, -2.0);
  initial.insert(kScalar1, 7.0);

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 10;
  Ordering cpuSolvableOrdering;
  cpuSolvableOrdering.push_back(kScalar0);
  params.ordering = cpuSolvableOrdering;

  const Values expected =
      LevenbergMarquardtOptimizer(graph, initial, params).optimize();
  SparseLevenbergMarquardtOptimizer optimizer(graph, initial, params);
  const Values actual = optimizer.optimize();
  const SparseLevenbergMarquardtResult& result = optimizer.result();

  EXPECT(assert_equal(expected, actual, 1e-9));
  DOUBLES_EQUAL(7.0, actual.at<double>(kScalar1), 1e-12);
  CHECK(result.backend == SparseLevenbergMarquardtBackend::CpuFallback);
  CHECK(result.fallbackReason == SparseLevenbergMarquardtFallbackReason::PlanIncompatible);
  CHECK(result.fallbackStatus.failure == DirectJacobianFailure::None);
  EXPECT_LONGS_EQUAL(std::numeric_limits<size_t>::max(),
                     result.fallbackStatus.factorIndex);
  CHECK(result.fallbackDetail.find("uncovered key") != std::string::npos);
  CHECK(result.fallbackDetail.find(DefaultKeyFormatter(kScalar1)) !=
        std::string::npos);

  params.fallbackOnUnsupported = false;
  std::string disabledDetail;
  try {
    SparseLevenbergMarquardtOptimizer disabled(graph, initial, params);
    (void)disabled.optimize();
    CHECK(false);
  } catch (const std::runtime_error& error) {
    disabledDetail = error.what();
  }
  CHECK(disabledDetail == result.fallbackDetail);
}

// Verifies SparseLevenbergMarquardt::AppliesCustomGtsamOrderingToCudssWithoutChangingObjective.
TEST(SparseLevenbergMarquardt,
     AppliesCustomGtsamOrderingToCudssWithoutChangingObjective) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();

  SparseLevenbergMarquardtParams automaticParams;
  LevenbergMarquardtParams::SetCeresDefaults(&automaticParams);
  automaticParams.maxIterations = 5;
  SparseLevenbergMarquardtOptimizer automaticOptimizer(
      problem.graph, problem.initial, automaticParams);
  const Values automaticValues = automaticOptimizer.optimize();

  SparseLevenbergMarquardtParams orderedParams = automaticParams;
  orderedParams.setOrdering(Ordering{kPose2, kPose0, kPose1});
  SparseLevenbergMarquardtOptimizer orderedOptimizer(
      problem.graph, problem.initial, orderedParams);
  const Values orderedValues = orderedOptimizer.optimize();

  EXPECT(assert_equal(automaticValues, orderedValues, 1e-9));
  DOUBLES_EQUAL(automaticOptimizer.error(), orderedOptimizer.error(), 1e-12);
  EXPECT(!automaticOptimizer.result()
              .linearSolveStats.userOrderingApplied);
  EXPECT(orderedOptimizer.result().linearSolveStats.userOrderingApplied);
  EXPECT(std::vector<int>({6, 7, 8, 0, 1, 2, 3, 4, 5}) ==
         orderedOptimizer.result().appliedScalarPermutation);
}

// Verifies SparseLevenbergMarquardt::GeneralPcgUsesSharedSessionAndMatchesDirectObjective.
TEST(SparseLevenbergMarquardt,
     GeneralPcgUsesSharedSessionAndMatchesDirectObjective) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();

  SparseLevenbergMarquardtParams directParams;
  LevenbergMarquardtParams::SetCeresDefaults(&directParams);
  directParams.maxIterations = 5;
  SparseLevenbergMarquardtOptimizer direct(
      problem.graph, problem.initial, directParams);
  (void)direct.optimize();

  SparseLevenbergMarquardtParams pcgParams = directParams;
  pcgParams.linear.backend = LinearSolverType::Pcg;
  pcgParams.pcg.maxIterations = 100;
  pcgParams.pcg.relativeTolerance = 1e-10;
  pcgParams.collectTiming = true;
  SparseLevenbergMarquardtOptimizer pcg(
      problem.graph, problem.initial, pcgParams);
  const Values pcgValues = pcg.optimize();
  const SparseLevenbergMarquardtResult& result = pcg.result();

  DOUBLES_EQUAL(direct.error(), pcg.error(), 1e-9);
  EXPECT(assert_equal(direct.values(), pcgValues, 1e-7));
  CHECK(result.linearSolveStats.backend == LinearSolverType::Pcg);
  EXPECT_LONGS_EQUAL(1, result.linearSolveStats.analysisCount);
  EXPECT_LONGS_EQUAL(result.lambdaAttempts,
                     result.linearSolveStats.solveCount);
  EXPECT_LONGS_EQUAL(result.linearSolveStats.solveCount, result.pcgSolves);
  EXPECT_LONGS_EQUAL(result.linearSolveStats.pcgIterationsTotal,
                     result.pcgIterationsTotal);
  CHECK(result.linearSolveStats.lastPcgConverged);
  CHECK(result.linearSolveStats.lastPcgIterations > 0);
  CHECK(result.timings.pcgSolve > 0.0);
  CHECK(result.linearSolveStats.pcgD2hBytes > 0);
  EXPECT_LONGS_EQUAL(result.linearSolveStats.pcgD2hBytes,
                     result.transfers.pcgD2hBytes);
  DOUBLES_EQUAL(result.linearSolveStats.pcgD2hSeconds,
                result.timings.pcgD2h, 0.0);
  CHECK(result.linearSolveStats.pcgD2hSeconds > 0.0);
  CHECK(result.linearSolveStats.pcgD2hSeconds <
        result.linearSolveStats.solveSeconds);
  EXPECT_LONGS_EQUAL(0, result.systemSize.normalNonzeros);
}

// Verifies SparseLevenbergMarquardt::EvaluatesFiniteIterationLimitedPcgStep.
TEST(SparseLevenbergMarquardt,
     EvaluatesFiniteIterationLimitedPcgStep) {
  if (!CanRunCudaSparsePcg()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.linear.backend = LinearSolverType::Pcg;
  params.fallbackOnUnsupported = false;
  params.maxIterations = 1;
  params.relativeErrorTol = 0.0;
  params.absoluteErrorTol = 0.0;
  params.errorTol = 0.0;
  params.pcg.maxIterations = 1;
  params.pcg.relativeTolerance = 1e-30;
  params.pcg.convergenceCheckInterval = 1;
  params.pcg.warmStart = false;
  params.collectAttemptTrace = true;

  SparseLevenbergMarquardtOptimizer optimizer(
      problem.graph, problem.initial, params);
  (void)optimizer.optimize();
  const SparseLevenbergMarquardtResult& result = optimizer.result();

  CHECK(result.linearSolveStats.pcgMaxIterationHits > 0);
  bool evaluatedIterationLimitedStep = false;
  for (const SparseLevenbergMarquardtAttemptRecord& attempt :
       result.attemptTrace) {
    if (attempt.pcgSolve && !attempt.pcgConverged &&
        !attempt.pcgBreakdown && attempt.linearizedChange != 0.0) {
      evaluatedIterationLimitedStep = true;
    }
  }
  CHECK(evaluatedIterationLimitedStep);
}

// Verifies SparseLevenbergMarquardt::NonFiniteJacobianIsFatalWithStageIndexAndType.
TEST(SparseLevenbergMarquardt,
     NonFiniteJacobianIsFatalWithStageIndexAndType) {
  if (!CanRunSparseLevenbergMarquardt()) return;

  NonlinearFactorGraph graph;
  graph.emplace_shared<PriorFactor<double>>(kScalar0, 0.0,
                                            noiseModel::Unit::Create(1));
  graph.push_back(std::make_shared<NonFiniteJacobianScalarFactor>(kScalar0));
  Values initial;
  initial.insert(kScalar0, 1.0);

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  std::string detail;
  try {
    SparseLevenbergMarquardtOptimizer optimizer(graph, initial, params);
    (void)optimizer.optimize();
    CHECK(false);
  } catch (const std::runtime_error& error) {
    detail = error.what();
  }

  CHECK(detail.find("factor linearization") != std::string::npos);
  CHECK(detail.find("factor 1") != std::string::npos);
  CHECK(detail.find(FactorTypeName(graph, 1)) != std::string::npos);
  CHECK(detail.find("Jacobian block contains a non-finite coefficient") !=
        std::string::npos);
}

// Verifies SparseLevenbergMarquardt::NonSendableCustomFactorRunsEachCallbackExactlyOnCaller.
TEST(SparseLevenbergMarquardt,
     NonSendableCustomFactorRunsEachCallbackExactlyOnCaller) {
  if (!CanRunSparseLevenbergMarquardt()) return;

  const auto callbackState = std::make_shared<CustomCallbackState>();
  const std::thread::id callerThread = std::this_thread::get_id();
  constexpr double target = 1.25;
  const CustomErrorFunction callback = [callbackState](
                                           const CustomFactor&,
                                           const Values& values,
                                           OptionalJacobianVector jacobians) {
    if (jacobians) {
      callbackState->jacobianCalls.fetch_add(1);
      {
        std::lock_guard<std::mutex> lock(callbackState->mutex);
        callbackState->jacobianThreads.push_back(std::this_thread::get_id());
      }
      jacobians->get()[0] = Matrix::Identity(1, 1);
    } else {
      callbackState->errorCalls.fetch_add(1);
    }
    return Vector1(values.at<double>(kScalar0) - target);
  };

  NonlinearFactorGraph graph;
  graph.emplace_shared<CustomFactor>(noiseModel::Unit::Create(1),
                                     KeyVector{kScalar0}, callback);
  Values initial;
  initial.insert(kScalar0, -3.0);

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 3;
  params.errorTol = 0.0;
  params.relativeErrorTol = 0.0;
  params.absoluteErrorTol = 0.0;

  SparseLevenbergMarquardtOptimizer optimizer(graph, initial, params);
  (void)optimizer.optimize();
  const SparseLevenbergMarquardtResult& result = optimizer.result();

  CHECK(result.backend == SparseLevenbergMarquardtBackend::Device);
  CHECK(result.outerLinearizations > 0);
  EXPECT_LONGS_EQUAL(result.outerLinearizations,
                     callbackState->jacobianCalls.load());
  EXPECT_LONGS_EQUAL(1 + result.lambdaAttempts,
                     callbackState->errorCalls.load());
  CHECK(std::isfinite(result.finalError));

  std::vector<std::thread::id> jacobianThreads;
  {
    std::lock_guard<std::mutex> lock(callbackState->mutex);
    jacobianThreads = callbackState->jacobianThreads;
  }
  EXPECT_LONGS_EQUAL(result.outerLinearizations, jacobianThreads.size());
  for (const std::thread::id thread : jacobianThreads) {
    CHECK(thread == callerThread);
  }
}


void CheckStreamedJacobiansAtSnapshots(TestResult& result_,
                                       const std::string& name_,
                                       const NonlinearFactorGraph& graph,
                                       const std::vector<Values>& snapshots) {
  for (const Values& values : snapshots) {
    const KeyInfo columns(values.dims());
    const SparseJacobianPlan plan(graph, columns);
    HostSparseJacobian host(plan);
    host.clear();

    const DirectJacobianStatus status =
        StreamingSparseJacobianLinearizer().linearize(graph, values, columns,
                                                      plan, &host);
    CHECK(status.ok());
    const DenseJacobianReference reference =
        AssembleDenseReferenceBySlot(graph, values, columns, plan);
    EXPECT(assert_equal(reference.jacobian, DenseFromCsr(plan, host), 1e-11));
    EXPECT(assert_equal(reference.rhs, RhsFromHost(host), 1e-11));
  }
}

void CheckHeterogeneousParity(TestResult& result_, const std::string& name_,
                              bool robust) {
  if (!CanRunSparseLevenbergMarquardt()) return;

  HeterogeneousProblem cpuProblem = MakeHeterogeneousProblem(robust);
  HeterogeneousProblem cudaProblem = MakeHeterogeneousProblem(robust);
  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 20;
  params.dampingParams.diagonalDamping = true;

  LevenbergMarquardtOptimizer cpuOptimizer(cpuProblem.graph, cpuProblem.initial,
                                           params);
  const Values expected = cpuOptimizer.optimize();
  SparseLevenbergMarquardtOptimizer cudaOptimizer(
      cudaProblem.graph, cudaProblem.initial, params);
  const Values actual = cudaOptimizer.optimize();
  const SparseLevenbergMarquardtResult& cudaResult = cudaOptimizer.result();

  std::vector<Values> snapshots;
  {
    std::lock_guard<std::mutex> lock(cudaProblem.snapshots->mutex);
    snapshots = cudaProblem.snapshots->linearizationPoints;
  }

  CHECK(cudaResult.backend == SparseLevenbergMarquardtBackend::Device);
  // The CPU and CUDA direct solvers can take different accepted-step paths
  // after a numerically borderline LM trial while still converging to the
  // same solution.  Correctness is established below by objective and Values
  // parity, so require valid progress rather than identical iteration counts.
  CHECK(cpuOptimizer.iterations() > 0);
  CHECK(cudaResult.acceptedSteps > 0);
  CHECK(cudaResult.acceptedSteps <= cudaResult.outerLinearizations);
  CHECK(cudaResult.acceptedSteps <= cudaResult.lambdaAttempts);
  EXPECT_LONGS_EQUAL(cudaResult.outerLinearizations, snapshots.size());
  CHECK(!snapshots.empty());

  const double expectedError = cpuProblem.graph.error(expected);
  const double actualError = cudaProblem.graph.error(actual);
  const double errorTolerance =
      1e-8 * std::max({1.0, std::abs(expectedError), std::abs(actualError)});
  DOUBLES_EQUAL(expectedError, actualError, errorTolerance);
  DOUBLES_EQUAL(actualError, cudaResult.finalError, 1e-12);
  CHECK(expected.localCoordinates(actual).norm() <= 1e-6);

  CheckStreamedJacobiansAtSnapshots(result_, name_, cudaProblem.graph,
                                    snapshots);
}


// Verifies SparseLevenbergMarquardt::MatchesHeterogeneousGraphWithDiagonalDamping.
TEST(SparseLevenbergMarquardt,
     MatchesHeterogeneousGraphWithDiagonalDamping) {
  CheckHeterogeneousParity(result_, name_, false);
}

// Verifies SparseLevenbergMarquardt::MatchesHeterogeneousHuberGraphWithDiagonalDamping.
TEST(SparseLevenbergMarquardt,
     MatchesHeterogeneousHuberGraphWithDiagonalDamping) {
  CheckHeterogeneousParity(result_, name_, true);
}

// Verifies SparseLevenbergMarquardt::FallsBackWhenCudaUnavailable.
TEST(SparseLevenbergMarquardt, FallsBackWhenCudaUnavailable) {
  if (HasCudaDevice()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();
  CheckCpuFallback(result_, name_, problem.graph, problem.initial,
                   SparseLevenbergMarquardtFallbackReason::RuntimeUnavailable);
}

// Verifies SparseLevenbergMarquardt::FallsBackWhenToolkitUnsupported.
TEST(SparseLevenbergMarquardt, FallsBackWhenToolkitUnsupported) {
#if GTSAM_ENABLE_CUDSS
  if (!HasCudaDevice()) return;
  if (DeviceSparseJacobianNormalEquations::preflightCapability().supported)
    return;
  const Pose2LmProblem problem = MakePose2LmProblem();
  CheckCpuFallback(result_, name_, problem.graph, problem.initial,
                   SparseLevenbergMarquardtFallbackReason::ToolkitUnsupported);
#endif
}

#if !GTSAM_ENABLE_CUDSS
// Verifies SparseLevenbergMarquardt::FallsBackWhenCudssUnavailable.
TEST(SparseLevenbergMarquardt, FallsBackWhenCudssUnavailable) {
  if (!HasCudaDevice()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();
  CheckCpuFallback(
      result_, name_, problem.graph, problem.initial,
      SparseLevenbergMarquardtFallbackReason::CudssUnavailable, DirectJacobianFailure::None,
      std::numeric_limits<size_t>::max(), {}, "cuDSS support is not compiled");
}

// Verifies SparseLevenbergMarquardt::PcgRunsWithoutCudss.
TEST(SparseLevenbergMarquardt, PcgRunsWithoutCudss) {
  if (!CanRunCudaSparsePcg()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();
  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.linear.backend = LinearSolverType::Pcg;
  params.fallbackOnUnsupported = false;
  params.maxIterations = 2;
  params.pcg.maxIterations = 100;
  params.pcg.relativeTolerance = 1e-10;
  SparseLevenbergMarquardtOptimizer optimizer(
      problem.graph, problem.initial, params);
  (void)optimizer.optimize();
  CHECK(optimizer.error() < problem.graph.error(problem.initial));
  CHECK(optimizer.result().backend == SparseLevenbergMarquardtBackend::Device);
  CHECK(optimizer.result().linearSolveStats.backend ==
        LinearSolverType::Pcg);
}
#endif


void CheckCudaAgainstReference(TestResult& result_, const std::string& name_,
                               const NonlinearFactorGraph& graph,
                               const Values& initial,
                               SparseLevenbergMarquardtParams params,
                               const ReferenceLmRun& expected) {
  std::vector<HookRecord> actualHooks;
  params.iterationHook = [&](size_t iteration, double oldError,
                             double newError) {
    actualHooks.push_back(HookRecord{iteration, oldError, newError});
  };

  SparseLevenbergMarquardtOptimizer optimizer(graph, initial, params);
  const Values actualValues = optimizer.optimize();
  const SparseLevenbergMarquardtResult& actual = optimizer.result();

  CHECK(actual.backend == SparseLevenbergMarquardtBackend::Device);
  CHECK(actual.fallbackReason == SparseLevenbergMarquardtFallbackReason::None);
  CHECK(actual.termination == expected.termination);
  EXPECT_LONGS_EQUAL(expected.outerLinearizations, actual.outerLinearizations);
  EXPECT_LONGS_EQUAL(expected.acceptedSteps, actual.iterations);
  EXPECT_LONGS_EQUAL(expected.acceptedSteps, actual.acceptedSteps);
  EXPECT_LONGS_EQUAL(expected.lambdaAttempts, actual.lambdaAttempts);
  EXPECT_LONGS_EQUAL(expected.attempts.size(), actual.attemptTrace.size());
  DOUBLES_EQUAL(expected.initialError, actual.initialError, 1e-12);
  DOUBLES_EQUAL(expected.finalError, actual.finalError, 1e-8);
  DOUBLES_EQUAL(expected.finalLambda, actual.finalLambda, 1e-14);
  EXPECT(assert_equal(expected.values, actualValues, 1e-7));

  for (size_t i = 0; i < expected.attempts.size(); ++i) {
    const ReferenceAttempt& reference = expected.attempts[i];
    const SparseLevenbergMarquardtAttemptRecord& attempt = actual.attemptTrace[i];
    EXPECT_LONGS_EQUAL(reference.acceptedIterationsBeforeAttempt,
                       attempt.acceptedIterationsBeforeAttempt);
    EXPECT_LONGS_EQUAL(reference.attempt, attempt.attempt);
    DOUBLES_EQUAL(reference.lambda, attempt.lambda, 1e-14);
    CHECK(reference.accepted == attempt.accepted);
    CHECK(std::isfinite(attempt.linearizedChange));
    CHECK(std::isfinite(attempt.nonlinearChange));
    CHECK(std::isfinite(attempt.modelFidelity));
  }

  EXPECT_LONGS_EQUAL(expected.hooks.size(), actualHooks.size());
  for (size_t i = 0; i < expected.hooks.size(); ++i) {
    EXPECT_LONGS_EQUAL(expected.hooks[i].iteration, actualHooks[i].iteration);
    DOUBLES_EQUAL(expected.hooks[i].oldError, actualHooks[i].oldError, 1e-8);
    DOUBLES_EQUAL(expected.hooks[i].newError, actualHooks[i].newError, 1e-8);
  }

  if (expected.outerLinearizations > 0) {
    EXPECT_LONGS_EQUAL(1, actual.cudssAnalyses);
  } else {
    EXPECT_LONGS_EQUAL(0, actual.cudssAnalyses);
  }
}



void CheckAcceptedTraceMode(TestResult& result_, const std::string& name_,
                            bool useFixedLambdaFactor) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 2;
  params.relativeErrorTol = 0.0;
  params.absoluteErrorTol = 0.0;
  params.errorTol = 0.0;
  params.useFixedLambdaFactor = useFixedLambdaFactor;
  params.collectAttemptTrace = true;

  const ReferenceLmRun expected =
      RunCpuTryLambdaReference(problem.graph, problem.initial, params);
  CHECK(expected.termination == SparseLevenbergMarquardtTerminationReason::MaxIterations);
  EXPECT_LONGS_EQUAL(2, expected.outerLinearizations);
  EXPECT_LONGS_EQUAL(2, expected.acceptedSteps);
  EXPECT_LONGS_EQUAL(2, expected.hooks.size());

  CheckCudaAgainstReference(result_, name_, problem.graph, problem.initial,
                            params, expected);
}


// Verifies SparseLevenbergMarquardt::MatchesCpuFixedLambdaTraceAndReusesAnalysis.
TEST(SparseLevenbergMarquardt,
     MatchesCpuFixedLambdaTraceAndReusesAnalysis) {
  CheckAcceptedTraceMode(result_, name_, true);
}

// Verifies SparseLevenbergMarquardt::MatchesCpuAdaptiveLambdaTraceAndReusesAnalysis.
TEST(SparseLevenbergMarquardt,
     MatchesCpuAdaptiveLambdaTraceAndReusesAnalysis) {
  CheckAcceptedTraceMode(result_, name_, false);
}

// Verifies SparseLevenbergMarquardt::InitialErrorThresholdExitsBeforeCudaSetup.
TEST(SparseLevenbergMarquardt, InitialErrorThresholdExitsBeforeCudaSetup) {
  const Pose2LmProblem problem = MakePose2LmProblem();
  const double initialError = problem.graph.error(problem.initial);
  std::vector<HookRecord> hooks;

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.errorTol = initialError + 1.0;
  params.fallbackOnUnsupported = false;
  params.collectAttemptTrace = true;
  params.iterationHook = [&](size_t iteration, double oldError,
                             double newError) {
    hooks.push_back(HookRecord{iteration, oldError, newError});
  };

  SparseLevenbergMarquardtOptimizer optimizer(problem.graph,
                                                  problem.initial, params);
  const Values actual = optimizer.optimize();
  const SparseLevenbergMarquardtResult& result = optimizer.result();

  EXPECT(assert_equal(problem.initial, actual, 1e-12));
  CHECK(result.backend == SparseLevenbergMarquardtBackend::Device);
  CHECK(result.fallbackReason == SparseLevenbergMarquardtFallbackReason::None);
  CHECK(result.termination == SparseLevenbergMarquardtTerminationReason::ErrorThreshold);
  EXPECT_LONGS_EQUAL(0, result.outerLinearizations);
  EXPECT_LONGS_EQUAL(0, result.iterations);
  EXPECT_LONGS_EQUAL(0, result.lambdaAttempts);
  EXPECT_LONGS_EQUAL(0, result.acceptedSteps);
  EXPECT_LONGS_EQUAL(0, result.cudssAnalyses);
  EXPECT_LONGS_EQUAL(0, result.attemptTrace.size());
  EXPECT_LONGS_EQUAL(0, hooks.size());
  DOUBLES_EQUAL(initialError, result.initialError, 1e-12);
  DOUBLES_EQUAL(initialError, result.finalError, 1e-12);
  DOUBLES_EQUAL(params.lambdaInitial, result.finalLambda, 1e-15);
}

// Verifies SparseLevenbergMarquardt::ZeroMaxIterationsExitsBeforeCudaSetup.
TEST(SparseLevenbergMarquardt, ZeroMaxIterationsExitsBeforeCudaSetup) {
  const Pose2LmProblem problem = MakePose2LmProblem();
  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 0;
  params.errorTol = 0.0;
  params.fallbackOnUnsupported = false;

  SparseLevenbergMarquardtOptimizer optimizer(problem.graph,
                                                  problem.initial, params);
  const Values actual = optimizer.optimize();
  const SparseLevenbergMarquardtResult& result = optimizer.result();

  EXPECT(assert_equal(problem.initial, actual, 1e-12));
  CHECK(result.termination == SparseLevenbergMarquardtTerminationReason::MaxIterations);
  EXPECT_LONGS_EQUAL(0, result.outerLinearizations);
  EXPECT_LONGS_EQUAL(0, result.lambdaAttempts);
  EXPECT_LONGS_EQUAL(0, result.cudssAnalyses);
  DOUBLES_EQUAL(problem.graph.error(problem.initial), result.initialError,
                1e-12);
  DOUBLES_EQUAL(result.initialError, result.finalError, 1e-12);
  DOUBLES_EQUAL(params.lambdaInitial, result.finalLambda, 1e-15);
}

// Verifies SparseLevenbergMarquardt::RejectedSmallCostAttemptTerminatesWithoutIncreasingLambda.
TEST(SparseLevenbergMarquardt,
     RejectedSmallCostAttemptTerminatesWithoutIncreasingLambda) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 10;
  params.useFixedLambdaFactor = true;
  params.minModelFidelity = 2.0;
  params.relativeErrorTol = 2.0;
  params.absoluteErrorTol = 0.0;
  params.errorTol = 0.0;
  params.collectAttemptTrace = true;

  const ReferenceLmRun expected =
      RunCpuTryLambdaReference(problem.graph, problem.initial, params);
  CHECK(expected.termination == SparseLevenbergMarquardtTerminationReason::SmallCostChange);
  EXPECT_LONGS_EQUAL(1, expected.outerLinearizations);
  EXPECT_LONGS_EQUAL(1, expected.lambdaAttempts);
  EXPECT_LONGS_EQUAL(0, expected.acceptedSteps);
  CHECK(!expected.attempts.front().accepted);
  DOUBLES_EQUAL(params.lambdaInitial, expected.finalLambda, 1e-15);
  EXPECT_LONGS_EQUAL(1, expected.hooks.size());
  EXPECT_LONGS_EQUAL(0, expected.hooks.front().iteration);
  DOUBLES_EQUAL(expected.hooks.front().oldError,
                expected.hooks.front().newError, 1e-15);

  CheckCudaAgainstReference(result_, name_, problem.graph, problem.initial,
                            params, expected);
}

// Verifies SparseLevenbergMarquardt::AdaptiveRejectionsStopAtLambdaUpperBoundAfterHook.
TEST(SparseLevenbergMarquardt,
     AdaptiveRejectionsStopAtLambdaUpperBoundAfterHook) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  const Pose2LmProblem problem = MakePose2LmProblem();

  SparseLevenbergMarquardtParams params;
  LevenbergMarquardtParams::SetCeresDefaults(&params);
  params.maxIterations = 10;
  params.lambdaInitial = 1.0;
  params.lambdaFactor = 2.0;
  params.lambdaLowerBound = 0.0;
  params.lambdaUpperBound = 8.0;
  params.useFixedLambdaFactor = false;
  params.minModelFidelity = 2.0;
  params.relativeErrorTol = 0.0;
  params.absoluteErrorTol = 0.0;
  params.errorTol = 0.0;
  params.collectAttemptTrace = true;

  const ReferenceLmRun expected =
      RunCpuTryLambdaReference(problem.graph, problem.initial, params);
  CHECK(expected.termination ==
        SparseLevenbergMarquardtTerminationReason::LambdaUpperBound);
  EXPECT_LONGS_EQUAL(1, expected.outerLinearizations);
  EXPECT_LONGS_EQUAL(2, expected.lambdaAttempts);
  EXPECT_LONGS_EQUAL(0, expected.acceptedSteps);
  EXPECT_LONGS_EQUAL(2, expected.attempts.size());
  DOUBLES_EQUAL(1.0, expected.attempts[0].lambda, 1e-15);
  DOUBLES_EQUAL(2.0, expected.attempts[1].lambda, 1e-15);
  CHECK(!expected.attempts[0].accepted);
  CHECK(!expected.attempts[1].accepted);
  DOUBLES_EQUAL(params.lambdaUpperBound, expected.finalLambda, 1e-15);
  EXPECT_LONGS_EQUAL(1, expected.hooks.size());
  EXPECT_LONGS_EQUAL(0, expected.hooks.front().iteration);
  DOUBLES_EQUAL(expected.hooks.front().oldError,
                expected.hooks.front().newError, 1e-15);

  CheckCudaAgainstReference(result_, name_, problem.graph, problem.initial,
                            params, expected);
}

// Compare independent trajectories with repeated keys and different initial
// rotations.
TEST(BatchedLM, IndependentPose2Solutions) {
  auto first = MakePose2LmProblem();
  first.graph.emplace_shared<BetweenFactor<Pose2>>(
      kPose2, kPose0, Pose2(-3.4, 0.1, 0.05),
      noiseModel::Isotropic::Sigma(3, 0.2));
  auto second = first;
  second.initial.update(kPose2, Pose2(1.0, 0.3, 1.8));
  auto done = first;
  done.initial =
      LevenbergMarquardtOptimizer(done.graph, done.initial).optimize();
  for (const auto backend : {LinearSolverType::Pcg, LinearSolverType::Cudss,
                             LinearSolverType::DenseCholesky}) {
    if (!CanRunBatchBackend(backend)) continue;
    SparseLevenbergMarquardtParams params;
    params.linear.backend = backend;
    params.fallbackOnUnsupported = false;
    params.pcg.relativeTolerance = 1e-9;
    if (backend == LinearSolverType::Cudss)
      params.ordering = Ordering{kPose2, kPose0, kPose1};
    params.errorTol = done.graph.error(done.initial) + 1e-12;
    const auto batch =
        optimizeBatch({first.graph, done.graph, second.graph},
                      {first.initial, done.initial, second.initial}, params);
    EXPECT_LONGS_EQUAL(3, batch.values.size());
    EXPECT_LONGS_EQUAL(0, batch.diagnostics.at(1).lambdaAttempts);
    for (const size_t i : {size_t(0), size_t(2)}) {
      const auto& problem = i == 0 ? first : second;
      const Values reference =
          LevenbergMarquardtOptimizer(problem.graph, problem.initial, params)
              .optimize();
      CHECK(batch.values.at(i).equals(reference, 1e-5));
      EXPECT_DOUBLES_EQUAL(problem.graph.error(reference),
                           batch.diagnostics.at(i).finalError, 1e-8);
      CHECK(batch.diagnostics.at(i).linearSolveStats.solveCount > 0);
      if (backend == LinearSolverType::Cudss)
        CHECK(batch.diagnostics.at(i).linearSolveStats.userOrderingApplied);
    }
  }
}

// Contract checking precedes solver selection, fallback, and early termination.
TEST(BatchedLM, RejectsDifferentTopologyBeforeOptimization) {
  const auto chain = MakePose2LmProblem();
  auto star = chain;
  star.graph[2] = std::make_shared<BetweenFactor<Pose2>>(
      kPose0, kPose2, Pose2(0.4, -0.3, 0.2), noiseModel::Unit::Create(3));
  std::vector<NonlinearFactorGraph> graphs(17, chain.graph);
  graphs[8] = star.graph;
  std::vector<Values> initials(graphs.size(), chain.initial);
  SparseLevenbergMarquardtParams params;
  params.maxIterations = 0;
  for (bool fallback : {false, true}) {
    params.fallbackOnUnsupported = fallback;
    try {
      optimizeBatch(graphs, initials, params);
      CHECK(false);
    } catch (const std::invalid_argument& error) {
      CHECK(std::string(error.what()).find("batch[8]: factor[2]") !=
            std::string::npos);
    }
  }
}

// A missing residual dimension identifies the same slot in any batch member.
TEST(BatchedLM, RejectsMissingResidualDimension) {
  const auto prior = std::make_shared<PriorFactor<double>>(kScalar0, 2.0);
  NonlinearFactorGraph graph;
  graph.resize(1);
  graph.push_back(prior);
  Values initial;
  initial.insert(kScalar0, 0.0);
  for (size_t index : {0, 1}) {
    std::vector<NonlinearFactorGraph> graphs(2, graph);
    graphs[index][1] = prior->cloneWithNewNoiseModel(nullptr);
    try {
      optimizeBatch(graphs, {initial, initial});
      CHECK(false);
    } catch (const std::invalid_argument& error) {
      const std::string expected =
          "batch[" + std::to_string(index) +
          "]: factor[1]: cannot determine residual dimension";
      CHECK(std::string(error.what()).find(expected) != std::string::npos);
    }
  }
}

// Null rows are valid for an inactive factor. An active one must report its
// batch member and factor slot, including when CPU fallback is enabled.
TEST(BatchedLM, RejectsActiveNullLinearization) {
  if (!CanRunCudaSparsePcg()) return;
  NonlinearFactorGraph graph;
  graph.addPrior(kScalar0, 2.0, noiseModel::Unit::Create(1));
  graph.emplace_shared<NullLinearizationFactor>(kScalar0);
  Values inactive, active;
  inactive.insert(kScalar0, 1.0);
  active.insert(kScalar0, -1.0);
  SparseLevenbergMarquardtParams params;
  params.linear.backend = LinearSolverType::Pcg;
  params.fallbackOnUnsupported = true;
  for (bool timing : {false, true}) {
    params.collectTiming = timing;
    const auto valid = optimizeBatch({graph}, {inactive}, params);
    EXPECT_DOUBLES_EQUAL(2.0, valid.values.at(0).at<double>(kScalar0), 1e-6);
    try {
      optimizeBatch({graph, graph}, {inactive, active}, params);
      CHECK(false);
    } catch (const std::invalid_argument& error) {
      const std::string detail = error.what();
      CHECK(detail.find("batch[1]") != std::string::npos);
      CHECK(detail.find("factor 1") != std::string::npos);
      CHECK(detail.find("active factor returned a null linearization") !=
            std::string::npos);
    }
  }
}

// A changed row count violates the declared layout on a later LM iteration.
TEST(BatchedLM, RejectsChangingJacobianDespiteFallback) {
  if (!CanRunCudaSparsePcg()) return;
  NonlinearFactorGraph graph;
  graph.addPrior(kScalar0, 2.0, noiseModel::Unit::Create(1));
  graph.emplace_shared<ChangingRowScalarFactor>(
      kScalar0, 2.0, std::make_shared<ChangingRowState>());
  Values initial;
  initial.insert(kScalar0, -2.0);
  SparseLevenbergMarquardtParams params;
  params.linear.backend = LinearSolverType::Pcg;
  try {
    optimizeBatch({graph}, {initial}, params);
    CHECK(false);
  } catch (const std::invalid_argument& error) {
    CHECK(std::string(error.what()).find("batch[0]") != std::string::npos);
    CHECK(std::string(error.what()).find("factor 1") != std::string::npos);
  }
}

// The quadratic residual needs damping retries near zero. The linear residual
// accepts its first step. Both start active and report their own attempt
// history.
TEST(BatchedLM, MixedActiveRetries) {
  std::vector<NonlinearFactorGraph> graphs(2);
  for (size_t i = 0; i < graphs.size(); ++i)
    graphs[i].emplace_shared<CustomFactor>(
        noiseModel::Unit::Create(1), KeyVector{kScalar0},
        [i](const CustomFactor&, const Values& values,
            OptionalJacobianVector H) -> Vector {
          const double x = values.at<double>(kScalar0);
          if (H) H->get()[0] = Matrix11::Constant(i ? 2 * x : 1.0);
          return Vector1(i ? x * x - 1 : x - 1);
        });
  Values initial;
  initial.insert(kScalar0, 0.01);
  for (auto backend : {LinearSolverType::Cudss, LinearSolverType::DenseCholesky,
                       LinearSolverType::Pcg}) {
    if (!CanRunBatchBackend(backend)) continue;
    SparseLevenbergMarquardtParams params;
    params.linear.backend = backend;
    params.maxIterations = 1;
    params.fallbackOnUnsupported = false;
    params.collectAttemptTrace = true;
    params.collectTiming = true;
    const auto batch = optimizeBatch(graphs, {initial, initial}, params);
    EXPECT_LONGS_EQUAL(1, batch.diagnostics[0].lambdaAttempts);
    CHECK(batch.diagnostics[1].lambdaAttempts > 1);
    for (size_t i = 0; i < graphs.size(); ++i) {
      LevenbergMarquardtOptimizer cpu(graphs[i], initial, params);
      CHECK(batch.values[i].equals(cpu.optimize(), 1e-7));
      EXPECT_LONGS_EQUAL(cpu.getInnerIterations(),
                         batch.diagnostics[i].lambdaAttempts);
      // Each active direct lane downloads its scalar step and two model errors.
      if (backend != LinearSolverType::Pcg) {
        const auto& diagnostic = batch.diagnostics[i];
        EXPECT_LONGS_EQUAL(3 * sizeof(double) * diagnostic.lambdaAttempts,
                           diagnostic.transfers.attemptD2hBytes);
        CHECK(diagnostic.timings.attemptD2h > 0);
      }
    }
  }
}

// One member refreshes its Jacobian while the other retries its old system.
TEST(BatchedLM, CudssAssemblesOnlyFreshMembers) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  NonlinearFactorGraph graph;
  graph.emplace_shared<CustomFactor>(
      noiseModel::Unit::Create(1), KeyVector{kScalar0},
      [](const CustomFactor&, const Values& values,
         OptionalJacobianVector H) -> Vector {
        const double x = values.at<double>(kScalar0);
        if (H) H->get()[0] = Matrix11::Constant(2 * x);
        return Vector1(x * x - 1);
      });
  std::vector<Values> initials(2);
  initials[0].insert(kScalar0, 0.01);
  initials[1].insert(kScalar0, 2.0);
  SparseLevenbergMarquardtParams params;
  params.linear.backend = LinearSolverType::Cudss;
  params.fallbackOnUnsupported = false;
  params.maxIterations = 3;
  params.collectAttemptTrace = true;
  params.collectTiming = true;
  params.dampingParams.diagonalDamping = true;
  params.dampingParams.minDiagonal = 0.25;
  params.dampingParams.maxDiagonal = 4.0;
  const auto batch = optimizeBatch({graph, graph}, initials, params);
  CHECK(!batch.diagnostics.at(0).attemptTrace.at(0).accepted);
  CHECK(batch.diagnostics.at(1).attemptTrace.at(0).accepted);
  for (size_t i = 0; i < initials.size(); ++i) {
    const auto expected = RunCpuTryLambdaReference(graph, initials[i], params);
    const auto& actual = batch.diagnostics[i];
    EXPECT_LONGS_EQUAL(expected.outerLinearizations,
                       actual.outerLinearizations);
    EXPECT_LONGS_EQUAL(2 * sizeof(double) * expected.outerLinearizations,
                       actual.transfers.numericH2dBytes);
    CHECK(actual.timings.normalJtJ > 0);
    EXPECT_LONGS_EQUAL(expected.attempts.size(), actual.attemptTrace.size());
    for (size_t j = 0; j < expected.attempts.size(); ++j) {
      const auto& attempt = actual.attemptTrace.at(j);
      CHECK(attempt.accepted == expected.attempts[j].accepted);
      DOUBLES_EQUAL(expected.attempts[j].lambda, attempt.lambda, 1e-12);
    }
    CHECK(expected.values.equals(batch.values[i], 1e-8));
  }
}

// A wide Jacobian needs more CUDA threads to pack the step than to evaluate
// the residual. Check the last coordinate of each independent solution.
TEST(BatchedLM, DownloadsFullStepForWideJacobian) {
  constexpr int dimension = 257;
  std::vector<NonlinearFactorGraph> graphs(2);
  Values initial;
  initial.insert<Vector>(0, Vector::Zero(dimension));
  for (size_t i = 0; i < graphs.size(); ++i) {
    graphs[i].emplace_shared<CustomFactor>(
        noiseModel::Unit::Create(1), KeyVector{0},
        [target = static_cast<double>(i + 1)](
            const CustomFactor&, const Values& values,
            OptionalJacobianVector H) -> Vector {
          const auto& x = values.at<Vector>(0);
          if (H) H->get()[0] = Matrix::Ones(1, x.size());
          return Vector1(x.sum() - target);
        });
  }
  for (auto backend :
       {LinearSolverType::Cudss, LinearSolverType::DenseCholesky}) {
    if (!CanRunBatchBackend(backend)) continue;
    SparseLevenbergMarquardtParams params;
    params.linear.backend = backend;
    params.fallbackOnUnsupported = false;
    params.maxIterations = 1;
    params.lambdaInitial = 1;
    const auto batch = optimizeBatch(graphs, {initial, initial}, params);
    for (size_t i = 0; i < graphs.size(); ++i) {
      const auto reference =
          LevenbergMarquardtOptimizer(graphs[i], initial, params).optimize();
      CHECK(batch.values[i].equals(reference, 1e-8));
    }
  }
}

// PCG's independent block-Jacobi workspaces support up to 16 scalars per key.
TEST(BatchedLM, PcgVariableWidth) {
  if (!CanRunCudaSparsePcg()) return;
  SparseLevenbergMarquardtParams params;
  params.linear.backend = LinearSolverType::Pcg;
  params.fallbackOnUnsupported = false;
  for (int dim : {16, 17}) {
    NonlinearFactorGraph graph;
    graph.addPrior<Vector>(0, Vector::Ones(dim), noiseModel::Unit::Create(dim));
    Values initial;
    initial.insert<Vector>(0, Vector::Zero(dim));
    if (dim == 17) {
      CHECK_EXCEPTION(optimizeBatch({graph}, {initial}, params),
                      std::invalid_argument);
    } else {
      const auto batch =
          optimizeBatch({graph, graph}, {initial, initial}, params);
      EXPECT_LONGS_EQUAL(1, batch.deviceLayouts);
      CHECK(batch.values[0].equals(
          LevenbergMarquardtOptimizer(graph, initial).optimize(), 1e-8));
      CHECK(batch.values[1].equals(batch.values[0], 1e-8));
    }
  }
}

// Each trajectory has a different normal matrix and RHS, including across
// native batch boundaries. The last partial chunk uses the original analysis.
TEST(BatchedLM, CudssUsesOneAnalysisForFullAndPartialChunks) {
  if (!CanRunSparseLevenbergMarquardt()) return;
  constexpr size_t count = 256;
  std::vector<NonlinearFactorGraph> graphs(count);
  std::vector<Values> initials(count);
  for (size_t i = 0; i < count; ++i) {
    const double offset = static_cast<double>(i);
    graphs[i].addPrior(0, Point2(offset + 1.0, -2.0),
                       noiseModel::Isotropic::Sigma(2, 1.0 + 0.1 * offset));
    initials[i].insert(0, Point2(0.0, 0.0));
  }
  SparseLevenbergMarquardtParams params;
  params.fallbackOnUnsupported = false;
  params.maxIterations = 1;
  params.lambdaInitial = 1;
  const auto batch = optimizeBatch(graphs, initials, params);
  EXPECT_LONGS_EQUAL(1, batch.hostPlans);
  EXPECT_LONGS_EQUAL(1, batch.deviceLayouts);
  EXPECT_LONGS_EQUAL(1, batch.cudssAnalyses);
  const size_t width = LinearSolverSession::maxCudssBatchSize();
  for (size_t i = 0; i < count; ++i) {
    const auto reference =
        LevenbergMarquardtOptimizer(graphs[i], initials[i], params).optimize();
    CHECK(batch.values[i].equals(reference, 1e-8));
    const bool firstAtWidth = i < width;
    EXPECT_LONGS_EQUAL(firstAtWidth ? 1 : 0,
                       batch.diagnostics[i].cudssAnalyses);
    EXPECT_LONGS_EQUAL(
        1, batch.diagnostics[i].linearSolveStats.factorizationCount);
  }
}

// A lane at its optimum stays finished while another retries its damping.
TEST(BatchedLM, IndependentRetries) {
  if (!CanRunCudaSparsePcg()) return;
  const auto problem = MakePose2LmProblem();
  const Values solved =
      LevenbergMarquardtOptimizer(problem.graph, problem.initial).optimize();
  SparseLevenbergMarquardtParams params;
  params.linear.backend = LinearSolverType::Pcg;
  params.fallbackOnUnsupported = false;
  params.errorTol = 1e-12;
  params.minModelFidelity = 2;
  params.relativeErrorTol = 0;
  params.lambdaInitial = 1;
  params.lambdaUpperBound = 100;
  const auto batch = optimizeBatch({problem.graph, problem.graph},
                                   {solved, problem.initial}, params);
  EXPECT_LONGS_EQUAL(0, batch.diagnostics[0].lambdaAttempts);
  CHECK(batch.diagnostics[1].lambdaAttempts > 1);
  CHECK(batch.diagnostics[1].termination ==
        SparseLevenbergMarquardtTerminationReason::LambdaUpperBound);
}

}  // namespace sparse_lm_fixture
/* ************************************************************************* */

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
