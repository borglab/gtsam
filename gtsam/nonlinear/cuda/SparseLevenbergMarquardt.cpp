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
 * @author  Frank Dellaert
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
#include <memory>
#include <optional>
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
  DeviceSparseJacobianProfile laneProfile;
  std::optional<size_t> batchIndex;
  DeviceDirectLmSlot* directSlot = nullptr;
  std::shared_ptr<const KeyInfo> keyInfo;
  std::shared_ptr<const SparseJacobianPlan> plan;
  std::shared_ptr<HostSparseJacobian> host;
  std::shared_ptr<DeviceSparseJacobianNormalEquations> device;
  std::shared_ptr<LinearSolverSession> linearSession;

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
    const auto& deviceProfile = batchIndex ? laneProfile : device->profile();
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
    directSlot = nullptr;
    linearSession.reset();
    device.reset();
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

  struct DeviceAvailability {
    SparseLevenbergMarquardtFallbackReason reason{};
    std::string detail;
  };

  static DeviceAvailability deviceAvailability(LinearSolverType backend,
                                               bool batch) {
    int deviceCount = 0;
    const cudaError_t discoveryStatus = cudaGetDeviceCount(&deviceCount);
    if (discoveryStatus != cudaSuccess) {
      const std::string detail = runtimeDiscoveryDetail(discoveryStatus);
      // Do not leave a discovery error pending for the CPU fallback.
      (void)cudaGetLastError();
      return {SparseLevenbergMarquardtFallbackReason::RuntimeUnavailable,
              detail};
    }
    if (deviceCount <= 0) {
      return {SparseLevenbergMarquardtFallbackReason::RuntimeUnavailable,
              "no CUDA device is available"};
    }

    if (!batch && backend == LinearSolverType::DenseCholesky) {
      throw std::invalid_argument(
          "general CUDA sparse LM does not support dense Cholesky");
    }
    const DeviceNormalSolverBackend deviceBackend =
        backend == LinearSolverType::Pcg ? DeviceNormalSolverBackend::Pcg
                                         : DeviceNormalSolverBackend::Cudss;
#if !GTSAM_ENABLE_CUDSS
    if (backend == LinearSolverType::Cudss) {
      return {SparseLevenbergMarquardtFallbackReason::CudssUnavailable,
              "cuDSS support is not compiled"};
    }
#endif
    const DeviceSparseJacobianCapability capability =
        DeviceSparseJacobianNormalEquations::preflightCapability(deviceBackend);
    if (!capability.supported) {
      return {SparseLevenbergMarquardtFallbackReason::ToolkitUnsupported,
              capability.detail};
    }

    return {};
  }

  void initialize() {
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

    if (batchIndex) return;
    const auto availability =
        deviceAvailability(parameters.linear.backend, false);
    if (!availability.detail.empty())
      return runCpuFallback(availability.reason, {}, availability.detail);

    const Clock::time_point planStart =
        maybeStartTiming(parameters.collectTiming);
    try {
      keyInfo = std::make_shared<KeyInfo>(initialValues.dims());
      plan = std::make_shared<SparseJacobianPlan>(*graph, *keyInfo);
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

    setupDevice(deviceOptions(), true);
  }

  DeviceNormalSolverOptions deviceOptions() const {
    const auto deviceBackend =
        parameters.linear.backend == LinearSolverType::Pcg
            ? DeviceNormalSolverBackend::Pcg
            : DeviceNormalSolverBackend::Cudss;
    DeviceNormalSolverOptions solverOptions;
    solverOptions.backend = deviceBackend;
    solverOptions.groupAssembly =
        batchIndex.has_value() &&
        parameters.linear.backend == LinearSolverType::Cudss;
    if (parameters.ordering) {
      if (parameters.linear.backend != LinearSolverType::Cudss) {
        throw std::invalid_argument(
            "CUDA sparse LM GTSAM ordering is supported only by cuDSS");
      }
      solverOptions.scalarPermutation =
          compileScalarPermutation(*keyInfo, *parameters.ordering);
    }
    if (deviceBackend == DeviceNormalSolverBackend::Pcg) {
      solverOptions.pcg.maxIterations = parameters.pcg.maxIterations;
      solverOptions.pcg.relativeTolerance = parameters.pcg.relativeTolerance;
      solverOptions.pcg.warmStart = parameters.pcg.warmStart;
      solverOptions.pcg.convergenceCheckInterval =
          parameters.pcg.convergenceCheckInterval;
      solverOptions.pcg.preconditioner = DevicePcgPreconditioner::BlockJacobi;
      if (batchIndex) {
        for (const auto& [key, entry] : *keyInfo)
          if (entry.dim > JacobianNormalPreconditioner::kMaxBlockWidth)
            throw std::invalid_argument(
                "batch PCG key " + DefaultKeyFormatter(key) +
                " has tangent dimension " + std::to_string(entry.dim) +
                "; block Jacobi supports at most 16");
      }
      solverOptions.columnBlockOffsets = cudaBlockOffsets(*keyInfo);
    }

    return solverOptions;
  }

  void setupDevice(
      const DeviceNormalSolverOptions& solverOptions, bool scalar,
      const DeviceSparseJacobianNormalEquations* patternSource = nullptr) {
    const auto deviceBackend = solverOptions.backend;
    const auto stageStart = maybeStartTiming(parameters.collectTiming);
    optimizationResult.appliedScalarPermutation =
        solverOptions.scalarPermutation;
    runDeviceStage("persistent setup", [&] {
      context = std::make_shared<Context>();
      host = std::make_shared<HostSparseJacobian>(*plan);

      device = std::make_shared<DeviceSparseJacobianNormalEquations>();
      if (scalar)
        device->initialize(*plan, context->stream(), parameters.collectTiming,
                           solverOptions);
      else
        device->initializeBatch(*plan, context->stream(),
                                parameters.collectTiming, solverOptions,
                                patternSource);
      if (scalar || deviceBackend == DeviceNormalSolverBackend::Pcg)
        linearSession =
            std::make_shared<LinearSolverSession>(parameters.linear);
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

  void linearize(std::vector<DirectLmLinearization>* group = nullptr) {
    if (batchIndex) device->setLaneProfile(laneProfile);
    attemptWithinOuter = 0;
    needsLinearization = false;
    ++optimizationResult.outerLinearizations;

    auto stageStart = maybeStartTiming(parameters.collectTiming);
    host->clear();
    accumulateTiming(parameters.collectTiming, stageStart,
                     &optimizationResult.timings.hostZero);

    stageStart = maybeStartTiming(parameters.collectTiming);
    StreamingLinearizationProfile streamingProfile;
    const DirectJacobianStatus linearizationStatus =
        StreamingSparseJacobianLinearizer().linearize(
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
      if (batchIndex)
        throw std::invalid_argument("batch[" + std::to_string(*batchIndex) +
                                    "]: " + detail);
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

    if (group) {
      group->push_back({*host, *directSlot, laneProfile});
      return;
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

    if (directSlot) device->saveLinearization(*directSlot);
    runDeviceStage("linear analysis", [&] {
      if (parameters.linear.backend != LinearSolverType::Pcg && linearSession &&
          linearSession->stats().analysisCount == 0) {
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
    if (batchIndex) device->setLaneProfile(laneProfile);
    if (directSlot) return device->dampSlot(*directSlot, state.lambda);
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
  double evaluateTrial(const DeviceSparseJacobianAttemptResult& attempt,
                       SparseLevenbergMarquardtAttemptRecord* record,
                       Values* trial) {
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

  void completeAttempt(
      std::optional<DeviceSparseJacobianAttemptResult> attempt = std::nullopt) {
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
    if (evaluate && !attempt) {
      if (batchIndex) device->setLaneProfile(laneProfile);
      attempt = runDeviceStage("linear model evaluation and download", [&] {
        device->evaluateSolvedDelta(context->stream());
        return device->downloadAttemptResult(context->stream());
      });
    }
    const double trialError =
        evaluate ? evaluateTrial(*attempt, &record, &trial) : currentError;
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
  struct Batch {
    std::vector<Impl*> members;

    // Destruction releases the device producer before its stream.
    struct Lane {
      std::shared_ptr<Context> context;
      std::shared_ptr<HostSparseJacobian> host;
      std::shared_ptr<DeviceSparseJacobianNormalEquations> device;
      std::shared_ptr<LinearSolverSession> pcgSession;
      DeviceDirectLmSlot numerics;
    };

    std::vector<Lane> lanes;
    std::unique_ptr<LinearSolverSession> directSession;
    std::unique_ptr<TaskScheduler<void>> workers;
    int deviceId = 0;

    void solveDirect(const std::vector<Impl*>& active) {
      auto& direct = *directSession;
      auto& first = *active.front();
      const auto stream = first.context->stream();
      const auto before = direct.stats();
      if (first.parameters.linear.backend == LinearSolverType::DenseCholesky) {
        std::vector<DenseSpdSystemView> systems;
        for (Impl* item : active) {
          const auto& system = item->directSlot->system;
          system.copyDenseLower(&item->directSlot->dense, stream);
          auto& delta = item->directSlot->delta;
          delta.copyFrom(system.rhs(), stream);
          systems.push_back({system.rows(), system.rows(),
                             item->directSlot->dense.data(), delta.data()});
        }
        direct.solveBatch(systems, stream);
      } else {
        std::vector<const DeviceSparseSpdSystem*> systems;
        std::vector<DeviceArray<double>*> outputs;
        for (Impl* item : active) {
          systems.push_back(&item->directSlot->system);
          outputs.push_back(&item->directSlot->delta);
        }
        if (before.analysisCount == 0)
          direct.solveBatch(systems, outputs,
                            first.optimizationResult.appliedScalarPermutation,
                            stream, lanes.size());
        else
          direct.solveBatchWithAnalyzedPattern(systems, outputs, stream,
                                               lanes.size());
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

    void optimizeRange(size_t begin, size_t end, bool groupAssembly) {
      while (true) {
        std::vector<Impl*> active;
        std::vector<DirectLmLinearization> fresh;
        for (size_t i = begin; i < end; ++i) {
          Impl* item = members[i];
          if (item->optimized) continue;
          if (item->needsLinearization)
            item->linearize(groupAssembly ? &fresh : nullptr);
          active.push_back(item);
        }
        if (active.empty()) return;
        if (!fresh.empty()) {
          auto& first = *active.front();
          runDeviceStage("batched normal-equation formation", [&] {
            first.device->assembleBatch(fresh, first.parameters.dampingParams);
          });
        }
        for (auto* item : active) item->prepareDampedSystem();
        if (directSession) {
          solveDirect(active);
          std::vector<DirectLmDownload> downloads;
          downloads.reserve(active.size());
          for (Impl* item : active)
            downloads.push_back({*item->directSlot, item->laneProfile});
          auto results =
              runDeviceStage("batch model evaluation and download", [&] {
                return active.front()->device->downloadDirectBatch(downloads);
              });
          for (size_t i = 0; i < active.size(); ++i)
            active[i]->completeAttempt(std::move(results[i]));
          continue;
        }
        if (!workers || active.size() == 1) {
          active.front()->solveOne();
        } else {
          std::vector<std::future<void>> solves;
          for (Impl* item : active) {
            solves.push_back(workers->schedule([item, deviceId = deviceId] {
              GTSAM_CUDA_CHECK(cudaSetDevice(deviceId));
              item->solveOne();
            }));
          }
          for (auto& solve : solves) solve.get();
        }
        for (Impl* item : active) item->completeAttempt();
      }
    }

    void initializeWorkspace(const DeviceNormalSolverOptions& options,
                             BatchedLevenbergMarquardtResult& result) {
      auto& first = *members.front();
      const auto backend = first.parameters.linear.backend;
      size_t capacity = members.size();
      if (backend == LinearSolverType::Cudss)
        capacity = std::min(capacity, LinearSolverSession::maxCudssBatchSize());
      if (backend == LinearSolverType::Pcg)
        capacity = std::min<size_t>(
            capacity, std::max(1u, std::thread::hardware_concurrency()));

      const auto setupStart = Clock::now();
      lanes.resize(capacity);
      const bool pcg = backend == LinearSolverType::Pcg;
      if (!pcg)
        directSession =
            std::make_unique<LinearSolverSession>(first.parameters.linear);
      else if (capacity > 1) {
        GTSAM_CUDA_CHECK(cudaGetDevice(&deviceId));
        workers = std::make_unique<TaskScheduler<void>>(capacity);
      }
      for (size_t i = 0; i < capacity; ++i) {
        auto& lane = lanes[i];
        if (i == 0 || pcg) {
          auto& item = *members[i];
          item.setupDevice(options, false,
                           i ? lanes.front().device.get() : nullptr);
          lane.context = item.context;
          lane.host = item.host;
          lane.device = item.device;
          lane.pcgSession = item.linearSession;
          item.laneProfile = lane.device->profile();
          result.deviceLayouts += item.laneProfile.patternH2dBytes != 0;
        } else {
          lane.context = lanes.front().context;
          lane.device = lanes.front().device;
          lane.host = std::make_shared<HostSparseJacobian>(*first.plan);
        }
      }
      result.setupSeconds = secondsSince(setupStart);
    }

    void optimize(BatchedLevenbergMarquardtResult& result) {
      if (members.empty()) return;
      Impl& first = *members.front();
      const auto backend = first.parameters.linear.backend;
      const auto availability = deviceAvailability(backend, true);
      if (!availability.detail.empty()) {
        for (Impl* member : members)
          member->runCpuFallback(availability.reason, {}, availability.detail);
        return;
      }
      const auto options = first.deviceOptions();
      initializeWorkspace(options, result);
      const bool pcg = backend == LinearSolverType::Pcg;
      for (size_t begin = 0; begin < members.size(); begin += lanes.size()) {
        const size_t end = std::min(members.size(), begin + lanes.size());
        for (size_t i = begin; i < end; ++i) {
          auto& lane = lanes[i - begin];
          auto& item = *members[i];
          item.context = lane.context;
          item.host = lane.host;
          item.device = lane.device;
          item.linearSession = lane.pcgSession;
          item.directSlot = pcg ? nullptr : &lane.numerics;
          item.optimizationResult.appliedScalarPermutation =
              options.scalarPermutation;
          if (pcg && begin) item.linearSession->startIndependentPcgSystem();
        }
        optimizeRange(begin, end, options.groupAssembly);
        for (size_t i = begin; i < end; ++i) members[i]->clearDeviceState();
      }
      if (backend == LinearSolverType::Cudss)
        result.cudssAnalyses = directSession->stats().analysisCount;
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
  BatchedLevenbergMarquardtResult result;
  if (graphs.empty()) return result;
  const auto validationStart = Clock::now();
  std::shared_ptr<const KeyInfo> columns;
  std::shared_ptr<const SparseJacobianPlan> plan;
  for (size_t i = 0; i < graphs.size(); ++i) {
    try {
      if (i == 0) {
        columns = std::make_shared<KeyInfo>(initialValues[i].dims());
        plan = std::make_shared<SparseJacobianPlan>(graphs[i], *columns);
        ++result.hostPlans;
      } else {
        plan->validateLayout(graphs[i], initialValues[i]);
      }
    } catch (const std::invalid_argument& error) {
      throw std::invalid_argument("batch[" + std::to_string(i) +
                                  "]: " + error.what());
    }
  }
  result.validationSeconds = secondsSince(validationStart);
  std::vector<std::unique_ptr<Item>> items;
  Item::Batch batch;
  for (size_t i = 0; i < graphs.size(); ++i) {
    auto& item = items.emplace_back(
        std::make_unique<Item>(graphs[i], initialValues[i], params));
    item->batchIndex = i;
    item->initialize();
    if (item->optimized) continue;
    item->plan = plan;
    item->keyInfo = columns;
    batch.members.push_back(item.get());
  }
  batch.optimize(result);
  for (auto& item : items) {
    result.values.push_back(std::move(item->currentValues));
    result.diagnostics.push_back(std::move(item->optimizationResult));
  }
  return result;
}

}  // namespace gtsam::cuda
