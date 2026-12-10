/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    DenseCholeskySolver.cpp
 * @brief   Persistent cuSOLVER DN Cholesky backend for dense SPD systems
 * @author  Ruogu Li
 * @date    Aug 15, 2026
 */

#include <cusolverDn.h>
#include <gtsam/base/ThreadsafeException.h>
#include <gtsam/base/cuda/Errors.h>
#include <gtsam/linear/cuda/internal/CholeskyCheck.h>
#include <gtsam/linear/cuda/internal/DenseCholeskySolver.h>

#include <algorithm>
#include <chrono>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace gtsam::cuda {
namespace {

const char* cusolverStatusName(cusolverStatus_t status) {
  switch (status) {
    case CUSOLVER_STATUS_SUCCESS:
      return "CUSOLVER_STATUS_SUCCESS";
    case CUSOLVER_STATUS_NOT_INITIALIZED:
      return "CUSOLVER_STATUS_NOT_INITIALIZED";
    case CUSOLVER_STATUS_ALLOC_FAILED:
      return "CUSOLVER_STATUS_ALLOC_FAILED";
    case CUSOLVER_STATUS_INVALID_VALUE:
      return "CUSOLVER_STATUS_INVALID_VALUE";
    case CUSOLVER_STATUS_ARCH_MISMATCH:
      return "CUSOLVER_STATUS_ARCH_MISMATCH";
    case CUSOLVER_STATUS_MAPPING_ERROR:
      return "CUSOLVER_STATUS_MAPPING_ERROR";
    case CUSOLVER_STATUS_EXECUTION_FAILED:
      return "CUSOLVER_STATUS_EXECUTION_FAILED";
    case CUSOLVER_STATUS_INTERNAL_ERROR:
      return "CUSOLVER_STATUS_INTERNAL_ERROR";
    case CUSOLVER_STATUS_MATRIX_TYPE_NOT_SUPPORTED:
      return "CUSOLVER_STATUS_MATRIX_TYPE_NOT_SUPPORTED";
    case CUSOLVER_STATUS_NOT_SUPPORTED:
      return "CUSOLVER_STATUS_NOT_SUPPORTED";
    case CUSOLVER_STATUS_ZERO_PIVOT:
      return "CUSOLVER_STATUS_ZERO_PIVOT";
    case CUSOLVER_STATUS_INVALID_LICENSE:
      return "CUSOLVER_STATUS_INVALID_LICENSE";
    case CUSOLVER_STATUS_IRS_PARAMS_NOT_INITIALIZED:
      return "CUSOLVER_STATUS_IRS_PARAMS_NOT_INITIALIZED";
    case CUSOLVER_STATUS_IRS_PARAMS_INVALID:
      return "CUSOLVER_STATUS_IRS_PARAMS_INVALID";
    case CUSOLVER_STATUS_IRS_PARAMS_INVALID_PREC:
      return "CUSOLVER_STATUS_IRS_PARAMS_INVALID_PREC";
    case CUSOLVER_STATUS_IRS_PARAMS_INVALID_REFINE:
      return "CUSOLVER_STATUS_IRS_PARAMS_INVALID_REFINE";
    case CUSOLVER_STATUS_IRS_PARAMS_INVALID_MAXITER:
      return "CUSOLVER_STATUS_IRS_PARAMS_INVALID_MAXITER";
    case CUSOLVER_STATUS_IRS_INTERNAL_ERROR:
      return "CUSOLVER_STATUS_IRS_INTERNAL_ERROR";
    case CUSOLVER_STATUS_IRS_NOT_SUPPORTED:
      return "CUSOLVER_STATUS_IRS_NOT_SUPPORTED";
    case CUSOLVER_STATUS_IRS_OUT_OF_RANGE:
      return "CUSOLVER_STATUS_IRS_OUT_OF_RANGE";
    case CUSOLVER_STATUS_IRS_NRHS_NOT_SUPPORTED_FOR_REFINE_GMRES:
      return "CUSOLVER_STATUS_IRS_NRHS_NOT_SUPPORTED_FOR_REFINE_GMRES";
    case CUSOLVER_STATUS_IRS_INFOS_NOT_INITIALIZED:
      return "CUSOLVER_STATUS_IRS_INFOS_NOT_INITIALIZED";
    case CUSOLVER_STATUS_IRS_INFOS_NOT_DESTROYED:
      return "CUSOLVER_STATUS_IRS_INFOS_NOT_DESTROYED";
    case CUSOLVER_STATUS_IRS_MATRIX_SINGULAR:
      return "CUSOLVER_STATUS_IRS_MATRIX_SINGULAR";
    case CUSOLVER_STATUS_INVALID_WORKSPACE:
      return "CUSOLVER_STATUS_INVALID_WORKSPACE";
  }
  return "CUSOLVER_STATUS_UNKNOWN";
}

void checkCusolver(cusolverStatus_t status, const char* expression) {
  if (status == CUSOLVER_STATUS_SUCCESS) return;
  std::ostringstream os;
  os << "cuSOLVER call failed: " << expression << " returned "
     << cusolverStatusName(status) << " (" << static_cast<int>(status) << ")";
  throw std::runtime_error(os.str());
}

#define GTSAM_CUSOLVER_CHECK(expr) checkCusolver((expr), #expr)

void checkDeviceInfo(const DeviceArray<int>& info, cudaStream_t stream,
                     const char* operation, bool factorization = false) {
  std::vector<int> hostInfo;
  info.download(&hostInfo, stream);
  GTSAM_CUDA_CHECK(cudaStreamSynchronize(stream));
  if (!hostInfo.empty() && hostInfo[0] != 0) {
    if (factorization && hostInfo[0] > 0) throw gtsam::CholeskyFailed();
    std::ostringstream os;
    os << operation << " failed with device info " << hostInfo[0];
    throw std::runtime_error(os.str());
  }
}

double elapsed(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      start)
      .count();
}

}  // namespace

struct DenseCholeskySolver::Impl {
  cusolverDnHandle_t handle = nullptr;
  DeviceArray<double> workspace;
  DeviceArray<int> info;
  DeviceArray<double> referenceDiagonal;
  DeviceArray<double*> batchMatrices, batchRhs;
  int analyzedDimension = 0;

  Impl() { GTSAM_CUSOLVER_CHECK(cusolverDnCreate(&handle)); }
  ~Impl() {
    if (handle) cusolverDnDestroy(handle);
  }
};

DenseCholeskySolver::DenseCholeskySolver()
    : impl_(std::make_unique<Impl>()) {}
DenseCholeskySolver::~DenseCholeskySolver() = default;
DenseCholeskySolver::DenseCholeskySolver(
    DenseCholeskySolver&&) noexcept = default;
DenseCholeskySolver& DenseCholeskySolver::operator=(
    DenseCholeskySolver&&) noexcept = default;

void DenseCholeskySolver::analyze(int maximumDimension,
                                      cudaStream_t stream) {
  if (maximumDimension < 0) {
    throw std::invalid_argument(
        "DenseCholeskySolver dimension must be nonnegative");
  }
  GTSAM_CUSOLVER_CHECK(cusolverDnSetStream(impl_->handle, stream));
  impl_->analyzedDimension = maximumDimension;
}

void DenseCholeskySolver::solveInPlace(DenseSpdSystemView system,
                                           cudaStream_t stream,
                                           LinearSolveStats* stats) {
  if (system.dimension <= 0 || system.leadingDimension < system.dimension ||
      !system.values || !system.rhs) {
    throw std::invalid_argument(
        "DenseCholeskySolver requires a nonempty valid dense system");
  }
  GTSAM_CUSOLVER_CHECK(cusolverDnSetStream(impl_->handle, stream));
  int workspaceSize = 0;
  GTSAM_CUSOLVER_CHECK(cusolverDnDpotrf_bufferSize(
      impl_->handle, CUBLAS_FILL_MODE_LOWER, system.dimension, system.values,
      system.leadingDimension, &workspaceSize));
  impl_->workspace.resize(static_cast<size_t>(workspaceSize));
  impl_->info.resize(1);

  const double* reference = system.referenceDiagonal;
  if (!reference) {
    impl_->referenceDiagonal.resize(static_cast<size_t>(system.dimension));
    internal::saveCholeskyDiagonal(system.values, system.dimension,
        system.leadingDimension, impl_->referenceDiagonal.data(), stream);
    reference = impl_->referenceDiagonal.data();
  }

  const auto factorizationStart = std::chrono::steady_clock::now();
  GTSAM_CUSOLVER_CHECK(cusolverDnDpotrf(
      impl_->handle, CUBLAS_FILL_MODE_LOWER, system.dimension, system.values,
      system.leadingDimension, impl_->workspace.data(), workspaceSize,
      impl_->info.data()));
  internal::checkCholeskyPivots(system.values, system.dimension,
      system.leadingDimension, reference, impl_->info.data(), stream);
  checkDeviceInfo(impl_->info, stream, "cusolverDnDpotrf / Cholesky pivot check", true);
  const double factorizationSeconds = elapsed(factorizationStart);

  const auto solveStart = std::chrono::steady_clock::now();
  GTSAM_CUSOLVER_CHECK(cusolverDnDpotrs(
      impl_->handle, CUBLAS_FILL_MODE_LOWER, system.dimension, 1,
      system.values, system.leadingDimension, system.rhs, system.dimension,
      impl_->info.data()));
  checkDeviceInfo(impl_->info, stream, "cusolverDnDpotrs");
  const double solveSeconds = elapsed(solveStart);

  impl_->analyzedDimension =
      std::max(impl_->analyzedDimension, system.dimension);
  if (stats) {
    stats->backend = LinearSolverType::DenseCholesky;
    ++stats->factorizationCount;
    ++stats->solveCount;
    stats->factorizationSeconds += factorizationSeconds;
    stats->solveSeconds += solveSeconds;
  }
}

void DenseCholeskySolver::solveBatch(
    const std::vector<DenseSpdSystemView>& systems, cudaStream_t stream,
    LinearSolveStats* stats) {
  if (systems.empty() ||
      systems.size() > static_cast<size_t>(std::numeric_limits<int>::max()))
    throw std::invalid_argument("dense Cholesky requires a nonempty batch");
  const int count = static_cast<int>(systems.size());
  const int n = systems.front().dimension,
            ld = systems.front().leadingDimension;
  if (n <= 0 || ld < n)
    throw std::invalid_argument("invalid dense batch dimensions");
  std::vector<double*> matrices, rhs;
  for (const auto& system : systems) {
    if (system.dimension != n || system.leadingDimension != ld ||
        !system.values || !system.rhs)
      throw std::invalid_argument("dense Cholesky requires compatible systems");
    matrices.push_back(system.values);
    rhs.push_back(system.rhs);
  }
  impl_->batchMatrices.upload(matrices, stream);
  impl_->batchRhs.upload(rhs, stream);
  impl_->referenceDiagonal.resize(size_t(n) * count);
  impl_->info.resize(count);
  for (int i = 0; i < count; ++i) {
    if (!systems[i].referenceDiagonal)
      internal::saveCholeskyDiagonal(
          matrices[i], n, ld, impl_->referenceDiagonal.data() + size_t(i) * n,
          stream);
  }
  GTSAM_CUSOLVER_CHECK(cusolverDnSetStream(impl_->handle, stream));
  const auto factorizationStart = std::chrono::steady_clock::now();
  GTSAM_CUSOLVER_CHECK(cusolverDnDpotrfBatched(
      impl_->handle, CUBLAS_FILL_MODE_LOWER, n, impl_->batchMatrices.data(), ld,
      impl_->info.data(), count));
  for (int i = 0; i < count; ++i) {
    const auto reference = systems[i].referenceDiagonal;
    internal::checkCholeskyPivots(
        matrices[i], n, ld,
        reference ? reference : impl_->referenceDiagonal.data() + size_t(i) * n,
        impl_->info.data() + i, stream);
  }
  std::vector<int> info;
  impl_->info.download(&info, stream);
  GTSAM_CUDA_CHECK(cudaStreamSynchronize(stream));
  for (const int status : info) {
    if (status > 0) throw gtsam::CholeskyFailed();
    if (status < 0)
      throw std::runtime_error("invalid batched Cholesky argument");
  }
  stats->factorizationSeconds += elapsed(factorizationStart);
  ++stats->factorizationCount;
  const auto solveStart = std::chrono::steady_clock::now();
  GTSAM_CUSOLVER_CHECK(cusolverDnDpotrsBatched(
      impl_->handle, CUBLAS_FILL_MODE_LOWER, n, 1, impl_->batchMatrices.data(),
      ld, impl_->batchRhs.data(), n, impl_->info.data(), count));
  checkDeviceInfo(impl_->info, stream, "cusolverDnDpotrsBatched");
  stats->solveSeconds += elapsed(solveStart);
  ++stats->solveCount;
}

void DenseCholeskySolver::solve(DenseSpdSystemView system,
                                    DeviceArray<double>* solution,
                                    cudaStream_t stream,
                                    LinearSolveStats* stats) {
  if (!solution) {
    throw std::invalid_argument(
        "DenseCholeskySolver requires solution output");
  }
  solveInPlace(system, stream, stats);
  solution->resize(static_cast<size_t>(system.dimension));
  GTSAM_CUDA_CHECK(cudaMemcpyAsync(
      solution->data(), system.rhs,
      sizeof(double) * static_cast<size_t>(system.dimension),
      cudaMemcpyDeviceToDevice, stream));
}

}  // namespace gtsam::cuda
