/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    SparseLevenbergMarquardt.cpp
 * @brief   Levenberg-Marquardt with a persistent CUDA sparse linear system
 * @author  Ruogu Li
 * @date    Jul 14, 2026
 */

#include <cuda_runtime_api.h>
#include <gtsam/base/TaskScheduler.h>
#include <gtsam/base/cuda/Context.h>
#include <gtsam/base/types.h>
#include <gtsam/config.h>
#include <gtsam/linear/cuda/LinearSolver.h>
#include <gtsam/linear/cuda/internal/BlockOrdering.h>
#include <gtsam/linear/cuda/internal/PcgSolver.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/cuda/SparseLevenbergMarquardt.h>
#include <gtsam/nonlinear/cuda/internal/DeviceSparseJacobianNormalEquations.h>
#include <gtsam/nonlinear/cuda/internal/HostSparseJacobian.h>
#include <gtsam/nonlinear/cuda/internal/PcgLmPolicy.h>
#include <gtsam/nonlinear/cuda/internal/SparseJacobianPlan.h>
#include <gtsam/nonlinear/cuda/internal/StreamingSparseJacobianLinearizer.h>
#include <gtsam/nonlinear/internal/LevenbergMarquardtPolicy.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <utility>

namespace gtsam::cuda {
namespace {

using Clock = std::chrono::steady_clock;

double secondsSince(const Clock::time_point& start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}

Clock::time_point maybeStartTiming(bool enabled) {
  return enabled ? Clock::now() : Clock::time_point{};
}

void accumulateTiming(bool enabled, const Clock::time_point& start,
                      double* total) {
  if (enabled) *total += secondsSince(start);
}

template <class Function>
decltype(auto) runDeviceStage(const char* stage, Function&& function) {
  try {
    return std::forward<Function>(function)();
  } catch (const std::exception& error) {
    throw std::runtime_error(std::string("CUDA sparse LM failure during ") +
                             stage + ": " + error.what());
  } catch (...) {
    throw std::runtime_error(std::string("CUDA sparse LM failure during ") +
                             stage + ": unknown exception");
  }
}

std::string runtimeDiscoveryDetail(cudaError_t status) {
  std::ostringstream message;
  message << "CUDA device discovery failed: " << cudaGetErrorName(status)
          << " (" << cudaGetErrorString(status) << ")";
  return message.str();
}

std::string directFailureDetail(const NonlinearFactorGraph& graph,
                                const DirectJacobianStatus& status) {
  std::ostringstream message;
  message << "direct sparse Jacobian linearization is unsupported";
  if (status.factorIndex != std::numeric_limits<size_t>::max()) {
    message << " at factor " << status.factorIndex;
    if (status.factorIndex < graph.size() && graph[status.factorIndex]) {
      // Bound to a reference first because typeid over an operand with side
      // effects warns under -Wpotentially-evaluated-expression.
      const NonlinearFactor& factor = *graph[status.factorIndex];
      message << " (" << demangle(typeid(factor).name()) << ")";
    }
  }
  if (!status.detail.empty()) {
    message << ": " << status.detail;
  }
  return message.str();
}

void requireFiniteInitialError(double error) {
  if (!std::isfinite(error)) {
    throw std::runtime_error(
        "CUDA sparse LM initial nonlinear error is non-finite");
  }
}

void requireFiniteAttempt(const DeviceSparseJacobianAttemptResult& attempt) {
  if (!std::isfinite(attempt.model.oldError) ||
      !std::isfinite(attempt.model.newError) ||
      !std::isfinite(attempt.model.change())) {
    throw std::runtime_error(
        "CUDA sparse LM model-error evaluation produced a non-finite value");
  }
  for (Eigen::Index index = 0; index < attempt.delta.size(); ++index) {
    if (!std::isfinite(attempt.delta(index))) {
      throw std::runtime_error(
          "CUDA sparse LM solve produced a non-finite delta");
    }
  }
}

struct LevenbergMarquardtState {
  double lambda = 0.0;
  double currentFactor = 0.0;
  size_t acceptedIterations = 0;
  size_t totalInnerAttempts = 0;
};

}  // namespace

struct SparseLevenbergMarquardtOptimizer::Impl {
  std::shared_ptr<const NonlinearFactorGraph> graph;
  Values initialValues;
  Values currentValues;
  SparseLevenbergMarquardtParams parameters;
  SparseLevenbergMarquardtResult optimizationResult;
  double currentError = std::numeric_limits<double>::quiet_NaN();
  bool optimized = false;
  Clock::time_point totalWallStart;
  bool totalWallTimingActive = false;

  // Destruction is in reverse declaration order. In particular, device is
  // destroyed (and synchronizes its fixed stream) before the pinned host
  // buffer and before the stream-owning context.
  std::shared_ptr<Context> context;
  LevenbergMarquardtState state;
  bool needsLinearization = true;
  size_t attemptWithinOuter = 0;
  DeviceArray<double> denseMatrix;
  std::unique_ptr<KeyInfo> keyInfo;
  std::unique_ptr<SparseJacobianPlan> plan;
  std::unique_ptr<HostSparseJacobian> host;
  std::unique_ptr<StreamingSparseJacobianLinearizer> linearizer;
  std::unique_ptr<DeviceSparseJacobianNormalEquations> device;
  std::unique_ptr<LinearSolverSession> linearSession;

  Impl(const NonlinearFactorGraph& inputGraph, const Values& inputValues,
       const SparseLevenbergMarquardtParams& inputParameters)
      : graph(inputGraph.cloneShared()),
        initialValues(inputValues),
        currentValues(inputValues),
        parameters(inputParameters) {
    if (!graph) {
      throw std::invalid_argument(
          "SparseLevenbergMarquardtOptimizer graph clone is null");
    }
  }

  void startTotalWallTiming() {
    totalWallTimingActive = parameters.collectTiming;
    if (totalWallTimingActive) totalWallStart = Clock::now();
  }

  void finishTotalWallTiming() {
    if (!totalWallTimingActive) return;
    optimizationResult.timings.totalWall += secondsSince(totalWallStart);
    totalWallTimingActive = false;
  }

  void snapshotDeviceProfile() {
    SparseLevenbergMarquardtSystemSize& size = optimizationResult.systemSize;
    size.factors = graph->size();
    if (plan) {
      size.jacobianRows = static_cast<size_t>(plan->rows());
      size.jacobianColumns = static_cast<size_t>(plan->columns());
      size.jacobianNonzeros = static_cast<size_t>(plan->nonzeros());
    }
    if (!device) {
      return;
    }

    size.normalNonzeros =
        device->hasNormalMatrix()
            ? static_cast<size_t>(device->system().nonzeros())
            : 0;
    const DeviceSparseJacobianProfile& deviceProfile = device->profile();
    if (linearSession)
      optimizationResult.linearSolveStats = linearSession->stats();
    SparseLevenbergMarquardtTransferCounts& transfers = optimizationResult.transfers;
    transfers.patternH2dBytes = deviceProfile.patternH2dBytes;
    transfers.numericH2dBytes = deviceProfile.numericH2dBytes;
    transfers.setupD2hBytes = deviceProfile.setupD2hBytes;
    transfers.attemptD2hBytes = deviceProfile.attemptD2hBytes;
    transfers.pcgD2hBytes = optimizationResult.linearSolveStats.pcgD2hBytes;

    SparseLevenbergMarquardtStageTimings& timings = optimizationResult.timings;
    timings.deviceInitializeWall = deviceProfile.initializeWall;
    timings.patternH2d = deviceProfile.patternH2d;
    timings.structureSetup = deviceProfile.structureSetup;
    timings.setupD2h = deviceProfile.setupD2h;
    timings.numericH2d = deviceProfile.numericH2d;
    timings.transposeUpdate = deviceProfile.transposeUpdate;
    timings.normalJtJ = deviceProfile.normalJtJ;
    timings.normalJtb = deviceProfile.normalJtb;
    timings.diagonalExtraction = deviceProfile.diagonalExtraction;
    timings.oldModelError = deviceProfile.oldModelError;
    timings.dampingPreparation = deviceProfile.dampingPreparation;
    timings.dampingApplication = deviceProfile.dampingApplication;
    timings.pcgPreconditionerBuild = deviceProfile.pcgPreconditionerBuild;
    if (parameters.collectTiming &&
        optimizationResult.linearSolveStats.backend ==
            LinearSolverType::Cudss) {
      timings.cudssAnalysis =
          optimizationResult.linearSolveStats.analysisSeconds;
      timings.cudssFactorAndSolve =
          optimizationResult.linearSolveStats.factorizationSeconds +
          optimizationResult.linearSolveStats.solveSeconds;
      timings.cudssDataInfoBoundaryWall =
          optimizationResult.linearSolveStats.dataInfoBoundarySeconds;
    } else if (optimizationResult.linearSolveStats.backend ==
               LinearSolverType::Pcg) {
      timings.pcgSolve = optimizationResult.linearSolveStats.solveSeconds;
      timings.pcgD2h = optimizationResult.linearSolveStats.pcgD2hSeconds;
      optimizationResult.pcgIterationsTotal =
          optimizationResult.linearSolveStats.pcgIterationsTotal;
      optimizationResult.pcgSolves =
          optimizationResult.linearSolveStats.solveCount;
      optimizationResult.pcgMaxIterationHits =
          optimizationResult.linearSolveStats.pcgMaxIterationHits;
    }
    timings.newModelError = deviceProfile.newModelError;
    timings.attemptD2h = deviceProfile.attemptD2h;
    timings.attemptHostBuild = deviceProfile.attemptHostBuild;
  }

  void clearDeviceState() {
    linearSession.reset();
    device.reset();
    linearizer.reset();
    host.reset();
    plan.reset();
    keyInfo.reset();
    context.reset();
  }

  void updateFinalState() {
    snapshotDeviceProfile();
    optimizationResult.iterations = state.acceptedIterations;
    optimizationResult.acceptedSteps = state.acceptedIterations;
    optimizationResult.lambdaAttempts = state.totalInnerAttempts;
    optimizationResult.finalError = currentError;
    optimizationResult.finalLambda = state.lambda;
    optimizationResult.cudssAnalyses =
        parameters.linear.backend == LinearSolverType::Cudss
            ? optimizationResult.linearSolveStats.analysisCount
            : 0;
  }

  void finish(SparseLevenbergMarquardtTerminationReason reason) {
    optimizationResult.termination = reason;
    updateFinalState();
    finishTotalWallTiming();
    optimized = true;
  }

  void runCpuFallback(SparseLevenbergMarquardtFallbackReason reason,
                      const DirectJacobianStatus& status,
                      const std::string& detail) {
    if (!parameters.fallbackOnUnsupported) {
      throw std::runtime_error(detail);
    }

    updateFinalState();
    finishTotalWallTiming();
    clearDeviceState();
    LevenbergMarquardtParams cpuParameters = parameters;
    LevenbergMarquardtOptimizer cpu(*graph, initialValues, cpuParameters);
    currentValues = cpu.optimize();
    currentError = graph->error(currentValues);
    optimizationResult.backend = SparseLevenbergMarquardtBackend::CpuFallback;
    optimizationResult.fallbackReason = reason;
    optimizationResult.fallbackStatus = status;
    optimizationResult.fallbackDetail = detail;
    optimizationResult.finalError = currentError;
    optimized = true;
  }

  void initialize(std::shared_ptr<Context>* batchContext = nullptr) {
    clearDeviceState();
    currentValues = initialValues;
    optimizationResult = {};
    optimizationResult.linearSolveStats.backend = parameters.linear.backend;
    optimizationResult.systemSize.factors = graph->size();
    optimizationResult.finalLambda = parameters.lambdaInitial;
    startTotalWallTiming();

    Clock::time_point stageStart = maybeStartTiming(parameters.collectTiming);
    currentError = graph->error(currentValues);
    accumulateTiming(parameters.collectTiming, stageStart,
                     &optimizationResult.timings.initialError);
    requireFiniteInitialError(currentError);
    optimizationResult.initialError = currentError;
    optimizationResult.finalError = currentError;

    state = {parameters.lambdaInitial, parameters.lambdaFactor};
    if (currentError <= parameters.errorTol) {
      return finish(SparseLevenbergMarquardtTerminationReason::ErrorThreshold);
    }
    if (parameters.maxIterations == 0) {
      return finish(SparseLevenbergMarquardtTerminationReason::MaxIterations);
    }

    int deviceCount = 0;
    const cudaError_t discoveryStatus = cudaGetDeviceCount(&deviceCount);
    if (discoveryStatus != cudaSuccess) {
      const std::string detail = runtimeDiscoveryDetail(discoveryStatus);
      // Do not leave a discovery error pending for the CPU fallback.
      (void)cudaGetLastError();
      return runCpuFallback(
          SparseLevenbergMarquardtFallbackReason::RuntimeUnavailable, {},
          detail);
    }
    if (deviceCount <= 0) {
      return runCpuFallback(
          SparseLevenbergMarquardtFallbackReason::RuntimeUnavailable, {},
          "no CUDA device is available");
    }

    if (!batchContext &&
        parameters.linear.backend == LinearSolverType::DenseCholesky) {
      throw std::invalid_argument(
          "general CUDA sparse LM does not support dense Cholesky");
    }
    const DeviceNormalSolverBackend deviceBackend =
        parameters.linear.backend == LinearSolverType::Pcg
            ? DeviceNormalSolverBackend::Pcg
            : DeviceNormalSolverBackend::Cudss;
#if !GTSAM_ENABLE_CUDSS
    if (parameters.linear.backend == LinearSolverType::Cudss) {
      return runCpuFallback(
          SparseLevenbergMarquardtFallbackReason::CudssUnavailable, {},
          "cuDSS support is not compiled");
    }
#endif
    const DeviceSparseJacobianCapability capability =
        DeviceSparseJacobianNormalEquations::preflightCapability(deviceBackend);
    if (!capability.supported) {
      return runCpuFallback(
          SparseLevenbergMarquardtFallbackReason::ToolkitUnsupported, {},
          capability.detail);
    }

    const Clock::time_point planStart =
        maybeStartTiming(parameters.collectTiming);
    try {
      keyInfo = std::make_unique<KeyInfo>(initialValues.dims());
      plan = std::make_unique<SparseJacobianPlan>(*graph, *keyInfo);
      if (plan->rows() <= 0 || plan->columns() <= 0 || plan->nonzeros() <= 0) {
        throw std::invalid_argument(
            "direct sparse Jacobian plan must have positive dimensions");
      }
    } catch (const std::invalid_argument& error) {
      accumulateTiming(parameters.collectTiming, planStart,
                       &optimizationResult.timings.plan);
      return runCpuFallback(
          SparseLevenbergMarquardtFallbackReason::PlanIncompatible, {},
          std::string("sparse Jacobian plan is incompatible: ") + error.what());
    }
    accumulateTiming(parameters.collectTiming, planStart,
                     &optimizationResult.timings.plan);
    snapshotDeviceProfile();

    DeviceNormalSolverOptions solverOptions;
    solverOptions.backend = deviceBackend;
    if (parameters.ordering) {
      if (parameters.linear.backend != LinearSolverType::Cudss) {
        throw std::invalid_argument(
            "CUDA sparse LM GTSAM ordering is supported only by cuDSS");
      }
      solverOptions.scalarPermutation =
          compileScalarPermutation(*keyInfo, *parameters.ordering);
      optimizationResult.appliedScalarPermutation =
          solverOptions.scalarPermutation;
    }
    if (deviceBackend == DeviceNormalSolverBackend::Pcg) {
      solverOptions.pcg.maxIterations = parameters.pcg.maxIterations;
      solverOptions.pcg.relativeTolerance = parameters.pcg.relativeTolerance;
      solverOptions.pcg.warmStart = parameters.pcg.warmStart;
      solverOptions.pcg.convergenceCheckInterval =
          parameters.pcg.convergenceCheckInterval;
      solverOptions.pcg.preconditioner = DevicePcgPreconditioner::BlockJacobi;
      solverOptions.columnBlockOffsets = cudaBlockOffsets(*keyInfo);
    }

    stageStart = maybeStartTiming(parameters.collectTiming);
    runDeviceStage("persistent setup", [&] {
      if (batchContext && deviceBackend != DeviceNormalSolverBackend::Pcg) {
        if (!*batchContext) *batchContext = std::make_shared<Context>();
        context = *batchContext;
      } else {
        context = std::make_shared<Context>();
      }
      host = std::make_unique<HostSparseJacobian>(*plan);
      linearizer = std::make_unique<StreamingSparseJacobianLinearizer>();
      device = std::make_unique<DeviceSparseJacobianNormalEquations>();
      device->initialize(*plan, context->stream(), parameters.collectTiming,
                         solverOptions);
      if (!batchContext || deviceBackend == DeviceNormalSolverBackend::Pcg)
        linearSession =
            std::make_unique<LinearSolverSession>(parameters.linear);
      if (deviceBackend == DeviceNormalSolverBackend::Pcg) {
        linearSession->analyze(plan->columns(), parameters.pcg,
                               context->stream(), parameters.collectTiming);
      }
    });
    accumulateTiming(parameters.collectTiming, stageStart,
                     &optimizationResult.timings.persistentSetupWall);
    snapshotDeviceProfile();
    needsLinearization = true;
  }

  void linearize() {
    attemptWithinOuter = 0;
    needsLinearization = false;
    ++optimizationResult.outerLinearizations;

    auto stageStart = maybeStartTiming(parameters.collectTiming);
    host->clear();
    accumulateTiming(parameters.collectTiming, stageStart,
                     &optimizationResult.timings.hostZero);

    stageStart = maybeStartTiming(parameters.collectTiming);
    StreamingLinearizationProfile streamingProfile;
    const DirectJacobianStatus linearizationStatus = linearizer->linearize(
        *graph, currentValues, *keyInfo, *plan, host.get(), nullptr,
        parameters.validateStructureEveryIteration,
        parameters.collectTiming ? &streamingProfile : nullptr);
    if (parameters.collectTiming) {
      optimizationResult.timings.factorLinearizationAndPackingWall +=
          secondsSince(stageStart);
      optimizationResult.timings.factorLinearizationCpuSum +=
          streamingProfile.factorLinearizationCpuSum;
      optimizationResult.timings.csrPackingCpuSum +=
          streamingProfile.csrPackingCpuSum;
    }
    if (!linearizationStatus.ok()) {
      const std::string detail =
          directFailureDetail(*graph, linearizationStatus);
      if (linearizationStatus.failure ==
          DirectJacobianFailure::NonFiniteValues) {
        throw std::runtime_error(
            "CUDA sparse LM failure during factor linearization: " + detail);
      }
      const bool globalStructuralMismatch =
          linearizationStatus.failure ==
              DirectJacobianFailure::StructuralMismatch &&
          linearizationStatus.factorIndex == std::numeric_limits<size_t>::max();
      return runCpuFallback(
          globalStructuralMismatch
              ? SparseLevenbergMarquardtFallbackReason::PlanIncompatible
              : SparseLevenbergMarquardtFallbackReason::
                    DirectJacobianUnsupported,
          linearizationStatus, detail);
    }

    runDeviceStage("numeric upload",
                   [&] { device->uploadNumerics(*host, context->stream()); });

    runDeviceStage("normal-equation formation",
                   [&] { device->formUndampedSystem(context->stream()); });

    runDeviceStage("damping preparation", [&] {
      device->prepareDamping(parameters.dampingParams.diagonalDamping,
                             parameters.dampingParams.minDiagonal,
                             parameters.dampingParams.maxDiagonal,
                             context->stream());
    });

    if (parameters.linear.backend == LinearSolverType::Pcg) {
      linearSession->invalidateWarmStart();
    }

    runDeviceStage("linear analysis", [&] {
      if (linearSession && linearSession->stats().analysisCount == 0) {
        if (optimizationResult.appliedScalarPermutation.empty()) {
          linearSession->analyze(device->mutableSystem(),
                                 &device->deviceDelta(), context->stream());
        } else {
          linearSession->analyze(
              device->mutableSystem(), &device->deviceDelta(),
              optimizationResult.appliedScalarPermutation, context->stream());
        }
      }
    });
  }

  void prepareDampedSystem() {
    if (parameters.linear.backend == LinearSolverType::Pcg)
      device->prepareOperatorSystem(state.lambda, context->stream());
    else
      device->applyExplicitDamping(state.lambda, context->stream());
  }

  void solveOne() {
    if (parameters.linear.backend == LinearSolverType::Pcg)
      linearSession->solve(device->linearOperator(), device->preconditioner(),
                           device->deviceRhs(), &device->deviceDelta(),
                           context->stream());
    else
      linearSession->solve(device->system(), &device->deviceDelta(),
                           context->stream());
  }

  // Evaluate the undamped model reduction directly, including with diagonal LM
  // damping.
  double evaluateTrial(SparseLevenbergMarquardtAttemptRecord* record,
                       Values* trial) {
    runDeviceStage("linear model evaluation",
                   [&] { device->evaluateSolvedDelta(context->stream()); });
    const auto attempt = runDeviceStage("attempt result download", [&] {
      return device->downloadAttemptResult(context->stream());
    });
    requireFiniteAttempt(attempt);
    record->linearizedChange = attempt.model.change();
    if (record->linearizedChange < 0) return currentError;

    const VectorValues delta = buildVectorValues(attempt.delta, *keyInfo);
    auto start = maybeStartTiming(parameters.collectTiming);
    *trial = currentValues.retract(delta);
    accumulateTiming(parameters.collectTiming, start,
                     &optimizationResult.timings.retract);
    start = maybeStartTiming(parameters.collectTiming);
    const double error = graph->error(*trial);
    accumulateTiming(parameters.collectTiming, start,
                     &optimizationResult.timings.nonlinearTrialError);
    if (!std::isfinite(error))
      throw std::runtime_error(
          "CUDA sparse LM failure during nonlinear trial error: non-finite "
          "error");
    record->nonlinearChange = currentError - error;
    if (record->linearizedChange >
        std::numeric_limits<double>::epsilon() * attempt.model.oldError) {
      record->modelFidelity =
          record->nonlinearChange / record->linearizedChange;
      if (!std::isfinite(record->modelFidelity))
        throw std::runtime_error("CUDA sparse LM model fidelity is non-finite");
      record->accepted = record->modelFidelity > parameters.minModelFidelity;
    }
    return error;
  }

  void completeAttempt() {
    SparseLevenbergMarquardtAttemptRecord record;
    record.acceptedIterationsBeforeAttempt = state.acceptedIterations;
    record.attempt = attemptWithinOuter++;
    record.lambda = state.lambda;
    bool evaluate = true;
    if (parameters.linear.backend == LinearSolverType::Pcg) {
      const auto& stats = linearSession->stats();
      record.pcgSolve = true;
      record.pcgIterations = stats.lastPcgIterations;
      record.pcgConverged = stats.lastPcgConverged;
      record.pcgBreakdown = stats.lastPcgBreakdown;
      evaluate =
          classifyPcgLmStep(stats) != PcgLmStepDisposition::RejectAndRetry;
      if (!evaluate) linearSession->invalidateWarmStart();
    }
    ++state.totalInnerAttempts;
    const double previousError = currentError;
    Values trial;
    const double trialError =
        evaluate ? evaluateTrial(&record, &trial) : currentError;
    snapshotDeviceProfile();
    if (parameters.collectAttemptTrace)
      optimizationResult.attemptTrace.push_back(record);

    auto reason = SparseLevenbergMarquardtTerminationReason::None;
    if (record.accepted) {
      currentValues = std::move(trial);
      currentError = trialError;
      ++state.acceptedIterations;
      gtsam::internal::decreaseLevenbergMarquardtLambda(
          parameters, record.modelFidelity, &state.lambda,
          &state.currentFactor);
      needsLinearization = true;
    } else if (evaluate && record.linearizedChange >= 0 &&
               std::abs(record.nonlinearChange) <
                   parameters.relativeErrorTol * currentError) {
      reason = SparseLevenbergMarquardtTerminationReason::SmallCostChange;
    } else {
      gtsam::internal::increaseLevenbergMarquardtLambda(
          parameters, &state.lambda, &state.currentFactor);
      if (state.lambda < parameters.lambdaUpperBound) return;
      reason = SparseLevenbergMarquardtTerminationReason::LambdaUpperBound;
    }
    if (parameters.iterationHook)
      parameters.iterationHook(state.acceptedIterations, previousError,
                               currentError);
    if (reason != SparseLevenbergMarquardtTerminationReason::None)
      return finish(reason);
    if (state.acceptedIterations >= parameters.maxIterations)
      return finish(SparseLevenbergMarquardtTerminationReason::MaxIterations);
    if (checkConvergence(parameters, previousError, currentError))
      finish(SparseLevenbergMarquardtTerminationReason::Converged);
  }

  const Values& optimize() {
    if (optimized) return currentValues;
    initialize();
    while (!optimized) {
      if (needsLinearization) linearize();
      if (optimized) break;
      runDeviceStage("CUDA linear solve", [&] {
        prepareDampedSystem();
        solveOne();
      });
      completeAttempt();
    }
    return currentValues;
  }
  // One group owns the solver sessions for a compatible pattern and ordering.
  struct Group {
    std::vector<Impl*> members;

    bool compatible(const Impl& item) const {
      const auto& first = *members.front();
      switch (item.parameters.linear.backend) {
        case LinearSolverType::DenseCholesky:
          return first.plan->columns() == item.plan->columns();
        case LinearSolverType::Pcg:
          return true;
        case LinearSolverType::Cudss:
          return first.plan->columns() == item.plan->columns() &&
                 first.plan->rowPointers() == item.plan->rowPointers() &&
                 first.plan->columnIndices() == item.plan->columnIndices() &&
                 first.optimizationResult.appliedScalarPermutation ==
                     item.optimizationResult.appliedScalarPermutation;
      }
      return false;
    }

    void solveDirect(const std::vector<Impl*>& active,
                     LinearSolverSession& direct) {
      auto& first = *active.front();
      const auto stream = first.context->stream();
      const auto before = direct.stats();
      if (first.parameters.linear.backend == LinearSolverType::DenseCholesky) {
        std::vector<DenseSpdSystemView> systems;
        for (Impl* item : active) {
          const auto& system = item->device->system();
          system.copyDenseLower(&item->denseMatrix, stream);
          auto& delta = item->device->deviceDelta();
          delta.copyFrom(system.rhs(), stream);
          systems.push_back({system.rows(), system.rows(),
                             item->denseMatrix.data(), delta.data()});
        }
        direct.solveBatch(systems, stream);
      } else {
        std::vector<const DeviceSparseSpdSystem*> systems;
        std::vector<DeviceArray<double>*> outputs;
        for (Impl* item : active) {
          systems.push_back(&item->device->system());
          outputs.push_back(&item->device->deviceDelta());
        }
        if (before.analysisCount == 0)
          direct.solveBatch(systems, outputs,
                            first.optimizationResult.appliedScalarPermutation,
                            stream);
        else
          direct.solveBatchWithAnalyzedPattern(systems, outputs, stream);
      }
      const auto& after = direct.stats();
      for (Impl* item : active) {
        auto& stats = item->optimizationResult.linearSolveStats;
        stats.backend = first.parameters.linear.backend;
        stats.userOrderingApplied = after.userOrderingApplied;
        stats.analysisCount += after.analysisCount - before.analysisCount;
        ++stats.factorizationCount;
        ++stats.solveCount;
        stats.analysisSeconds += after.analysisSeconds - before.analysisSeconds;
        stats.factorizationSeconds +=
            after.factorizationSeconds - before.factorizationSeconds;
        stats.solveSeconds += after.solveSeconds - before.solveSeconds;
        stats.dataInfoBoundarySeconds +=
            after.dataInfoBoundarySeconds - before.dataInfoBoundarySeconds;
      }
    }

    void optimizeRange(size_t begin, size_t end,
                       std::map<size_t, LinearSolverSession>& sessions) {
      const auto& options = members[begin]->parameters.linear;
      std::unique_ptr<TaskScheduler<void>> workers;
      int deviceId = 0;
      if (options.backend == LinearSolverType::Pcg && end - begin > 1) {
        GTSAM_CUDA_CHECK(cudaGetDevice(&deviceId));
        workers = std::make_unique<TaskScheduler<void>>(std::min<size_t>(
            end - begin, std::max(1u, std::thread::hardware_concurrency())));
      }
      while (true) {
        std::vector<Impl*> active;
        for (size_t i = begin; i < end; ++i) {
          Impl* item = members[i];
          if (!item->optimized && item->needsLinearization) item->linearize();
          if (item->optimized) continue;
          item->prepareDampedSystem();
          active.push_back(item);
        }
        if (active.empty()) return;
        if (options.backend != LinearSolverType::Pcg) {
          // In the final chunk no larger width can become active again.
          if (end == members.size())
            sessions.erase(sessions.upper_bound(active.size()), sessions.end());
          const auto width =
              options.backend == LinearSolverType::Cudss ? active.size() : 0;
          solveDirect(active,
                      sessions.try_emplace(width, options).first->second);
        } else if (!workers || active.size() == 1) {
          active.front()->solveOne();
        } else {
          std::vector<std::future<void>> solves;
          for (Impl* item : active) {
            solves.push_back(workers->schedule([item, deviceId] {
              GTSAM_CUDA_CHECK(cudaSetDevice(deviceId));
              item->solveOne();
            }));
          }
          for (auto& solve : solves) solve.get();
        }
        for (Impl* item : active) item->completeAttempt();
      }
    }

    void optimize() {
      const bool cudss =
          members.front()->parameters.linear.backend == LinearSolverType::Cudss;
      const size_t width =
          cudss ? LinearSolverSession::maxCudssBatchSize() : members.size();
      // Uniform cuDSS analysis fixes the native batch width. Keep one session
      // per encountered width while successive chunks use this pattern.
      std::map<size_t, LinearSolverSession> sessions;
      for (size_t i = 0; i < members.size(); i += width)
        optimizeRange(i, i + std::min(width, members.size() - i), sessions);
    }
  };
};

SparseLevenbergMarquardtOptimizer::SparseLevenbergMarquardtOptimizer(
    const NonlinearFactorGraph& graph, const Values& initialValues,
    const SparseLevenbergMarquardtParams& params)
    : impl_(std::make_unique<Impl>(graph, initialValues, params)) {}

SparseLevenbergMarquardtOptimizer::~SparseLevenbergMarquardtOptimizer() =
    default;

const Values& SparseLevenbergMarquardtOptimizer::optimize() {
  return impl_->optimize();
}

const Values& SparseLevenbergMarquardtOptimizer::values() const {
  return impl_->currentValues;
}

double SparseLevenbergMarquardtOptimizer::error() const {
  return impl_->currentError;
}

const SparseLevenbergMarquardtParams&
SparseLevenbergMarquardtOptimizer::params() const {
  return impl_->parameters;
}

const SparseLevenbergMarquardtResult&
SparseLevenbergMarquardtOptimizer::result() const {
  return impl_->optimizationResult;
}

BatchedLevenbergMarquardtResult optimizeBatch(
    const std::vector<NonlinearFactorGraph>& graphs,
    const std::vector<Values>& initialValues,
    const SparseLevenbergMarquardtParams& params) {
  if (graphs.size() != initialValues.size())
    throw std::invalid_argument(
        "optimizeBatch needs one initial Values per graph");
  using Item = SparseLevenbergMarquardtOptimizer::Impl;
  std::shared_ptr<Context> batchContext;
  std::vector<std::unique_ptr<Item>> items;
  std::vector<Item::Group> groups;
  for (size_t i = 0; i < graphs.size(); ++i) {
    auto& item = items.emplace_back(
        std::make_unique<Item>(graphs[i], initialValues[i], params));
    item->initialize(&batchContext);
    if (item->optimized) continue;
    auto group = std::find_if(groups.begin(), groups.end(),
                              [&](const Item::Group& candidate) {
                                return candidate.compatible(*item);
                              });
    if (group == groups.end()) group = groups.emplace(groups.end());
    group->members.push_back(item.get());
  }
  for (auto& group : groups) group.optimize();
  BatchedLevenbergMarquardtResult result;
  for (auto& item : items) {
    result.values.push_back(std::move(item->currentValues));
    result.diagnostics.push_back(std::move(item->optimizationResult));
  }
  return result;
}

}  // namespace gtsam::cuda
