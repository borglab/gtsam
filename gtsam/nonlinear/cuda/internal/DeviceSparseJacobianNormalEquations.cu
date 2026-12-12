/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    DeviceSparseJacobianNormalEquations.cu
 * @brief   Device pipeline from a packed sparse Jacobian to normal equations
 * @author  Ruogu Li
 * @author  Frank Dellaert
 * @date    Jul 14, 2026
 */

#include <cusparse.h>
#include <gtsam/base/cuda/DeviceArray.h>
#include <gtsam/base/cuda/PinnedHostArray.h>
#include <gtsam/nonlinear/cuda/internal/DeviceSparseJacobianNormalEquations.h>
#include <gtsam/nonlinear/cuda/internal/PcgOperatorBuilder.h>

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cub/block/block_reduce.cuh>
#include <cub/device/device_reduce.cuh>
#include <limits>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#ifndef GTSAM_CUSPARSE_HAS_SPGEMM_REUSE
#if defined(CUSPARSE_VERSION) && CUSPARSE_VERSION >= 11600
#define GTSAM_CUSPARSE_HAS_SPGEMM_REUSE 1
#else
#define GTSAM_CUSPARSE_HAS_SPGEMM_REUSE 0
#endif
#endif

namespace gtsam::cuda {
namespace {

constexpr cusparseOperation_t kNoTranspose = CUSPARSE_OPERATION_NON_TRANSPOSE;
constexpr cusparseSpGEMMAlg_t kSpGemmAlgorithm = CUSPARSE_SPGEMM_DEFAULT;
constexpr cusparseSpMVAlg_t kSpMvAlgorithm = CUSPARSE_SPMV_ALG_DEFAULT;
constexpr cusparseCsr2CscAlg_t kCsr2CscAlgorithm = CUSPARSE_CSR2CSC_ALG_DEFAULT;
constexpr double kAlpha = 1.0;
constexpr double kBeta = 0.0;
constexpr int kKernelBlockSize = 256;

// Each scalar column has one span per incident factor. Its Jacobian entries
// have the same stride through all residual rows of that factor.
struct ColumnSpan {
  int row, count, firstValue, stride;
};

struct AssemblyLane {
  const double *jacobian, *residual;
  double *h, *g, *diagonal, *damping, *oldError;
};

// One thread owns H(left,right) for one graph. The intersection of the two
// columns' factor lists gives exactly the residual rows in their dot product.
// Diagonal entries also accumulate the corresponding component of J^T b.
__global__ void assembleGroupKernel(const int* hRows, const int* hColumns,
                                    int columns, int nonzeros,
                                    const int* offsets, const ColumnSpan* spans,
                                    const AssemblyLane* lanes, size_t count,
                                    bool diagonalDamping, double minDiagonal,
                                    double maxDiagonal) {
  const int entry = blockIdx.x * blockDim.x + threadIdx.x;
  if (entry >= nonzeros) return;
  int left = 0, end = columns;
  while (left + 1 < end) {
    const int middle = left + (end - left) / 2;
    if (hRows[middle] <= entry)
      left = middle;
    else
      end = middle;
  }
  const int right = hColumns[entry];
  for (size_t lane = blockIdx.y; lane < count; lane += gridDim.y) {
    const AssemblyLane output = lanes[lane];
    double h = 0.0, g = 0.0;
    int i = offsets[left], j = offsets[right];
    while (i < offsets[left + 1] && j < offsets[right + 1]) {
      const ColumnSpan a = spans[i], b = spans[j];
      if (a.row == b.row) {
        for (int k = 0; k < a.count; ++k) {
          const double v = output.jacobian[a.firstValue + k * a.stride];
          h += v * output.jacobian[b.firstValue + k * b.stride];
          if (left == right) g += v * output.residual[a.row + k];
        }
      }
      if (a.row <= b.row) ++i;
      if (b.row <= a.row) ++j;
    }
    output.h[entry] = h;
    if (left == right) {
      output.g[left] = g;
      output.diagonal[left] = h;
      output.damping[left] =
          diagonalDamping ? fmin(maxDiagonal, fmax(minDiagonal, h)) : 1.0;
    }
  }
}

__global__ void groupOldErrorKernel(const AssemblyLane* lanes, size_t count,
                                    int rows) {
  using Reduce = cub::BlockReduce<double, kKernelBlockSize>;
  __shared__ typename Reduce::TempStorage storage;
  for (size_t lane = blockIdx.x; lane < count; lane += gridDim.x) {
    double error = 0.0;
    for (size_t row = threadIdx.x; row < static_cast<size_t>(rows);
         row += blockDim.x) {
      const double b = lanes[lane].residual[row];
      error += 0.5 * b * b;
    }
    const double sum = Reduce(storage).Sum(error);
    if (threadIdx.x == 0) *lanes[lane].oldError = sum;
    __syncthreads();
  }
}

void checkRuntimeStatus(cudaError_t status, const char* stage) {
  if (status == cudaSuccess) return;
  std::ostringstream message;
  message << "CUDA failure during " << stage << ": " << cudaGetErrorName(status)
          << " (" << cudaGetErrorString(status) << ")";
  throw std::runtime_error(message.str());
}

void checkCusparse(cusparseStatus_t status, const char* stage) {
  if (status == CUSPARSE_STATUS_SUCCESS) return;
  const char* name = cusparseGetErrorName(status);
  const char* detail = cusparseGetErrorString(status);
  std::ostringstream message;
  message << "cuSPARSE failure during " << stage << ": "
          << (name ? name : "unknown status") << " ("
          << (detail ? detail : "no detail") << ")";
  throw std::runtime_error(message.str());
}

void validatePositivePlan(const SparseJacobianPlan& plan) {
  if (plan.rows() <= 0 || plan.columns() <= 0 || plan.nonzeros() <= 0) {
    throw std::invalid_argument(
        "DeviceSparseJacobianNormalEquations positive rows, columns, and "
        "nonzeros are required");
  }
}

void validateDiscoveredPattern(int rows, int expectedNonzeros,
                               const std::vector<int>& rowPointers,
                               const std::vector<int>& columnIndices,
                               std::vector<int>* diagonalOffsets) {
  if (rowPointers.size() != static_cast<size_t>(rows) + 1 ||
      columnIndices.size() != static_cast<size_t>(expectedNonzeros) ||
      rowPointers.front() != 0 || rowPointers.back() != expectedNonzeros) {
    throw std::runtime_error(
        "cuSPARSE SpGEMM discovery returned an invalid CSR size");
  }

  diagonalOffsets->assign(static_cast<size_t>(rows), -1);
  for (int row = 0; row < rows; ++row) {
    const int begin = rowPointers[static_cast<size_t>(row)];
    const int end = rowPointers[static_cast<size_t>(row + 1)];
    if (begin < 0 || end < begin || end > expectedNonzeros) {
      throw std::runtime_error(
          "cuSPARSE SpGEMM discovery returned invalid row offsets");
    }

    int previousColumn = -1;
    for (int index = begin; index < end; ++index) {
      const int column = columnIndices[static_cast<size_t>(index)];
      if (column < 0 || column >= rows || column <= previousColumn) {
        throw std::runtime_error(
            "cuSPARSE SpGEMM discovery returned an unsorted or invalid CSR "
            "column");
      }
      previousColumn = column;
      if (column == row) {
        (*diagonalOffsets)[static_cast<size_t>(row)] = index;
      }
    }
    if ((*diagonalOffsets)[static_cast<size_t>(row)] < 0) {
      throw std::runtime_error(
          "cuSPARSE SpGEMM discovery omitted a scalar diagonal entry");
    }
  }
}

__global__ void gatherDiagonalKernel(const double* values,
                                     const int* diagonalOffsets, int rows,
                                     double* diagonal) {
  const int row = blockIdx.x * blockDim.x + threadIdx.x;
  if (row < rows) {
    diagonal[row] = values[diagonalOffsets[row]];
  }
}

// PCG mode: diag(JᵀJ) is the vector of squared Jᵀ row norms, computed
// without forming H.
__global__ void columnSquaredNormsKernel(const int* jtRowPointers,
                                         const double* jtValues, int columns,
                                         double* diagonal) {
  const int column = blockIdx.x * blockDim.x + threadIdx.x;
  if (column >= columns) return;
  double sum = 0.0;
  for (int index = jtRowPointers[column]; index < jtRowPointers[column + 1];
       ++index) {
    const double value = jtValues[index];
    sum += value * value;
  }
  diagonal[column] = sum;
}

__global__ void prepareDampingKernel(const double* undampedDiagonal, int rows,
                                     bool diagonalDamping, double minDiagonal,
                                     double maxDiagonal,
                                     double* dampingDiagonal) {
  const int row = blockIdx.x * blockDim.x + threadIdx.x;
  if (row < rows) {
    dampingDiagonal[row] =
        diagonalDamping
            ? fmin(maxDiagonal, fmax(minDiagonal, undampedDiagonal[row]))
            : 1.0;
  }
}

__global__ void gatherTranspose(const double* values, const int* offsets,
                                int count, double* transposed) {
  const int index = blockIdx.x * blockDim.x + threadIdx.x;
  if (index < count) transposed[index] = values[offsets[index]];
}

__global__ void applyDampingKernel(double* values, const int* diagonalOffsets,
                                   const double* undampedDiagonal,
                                   const double* dampingDiagonal, int rows,
                                   double lambda) {
  const int row = blockIdx.x * blockDim.x + threadIdx.x;
  if (row < rows) {
    values[diagonalOffsets[row]] =
        undampedDiagonal[row] + lambda * dampingDiagonal[row];
  }
}

__global__ void oldErrorTermsKernel(const double* rhs, int rows,
                                    double* terms) {
  const int row = blockIdx.x * blockDim.x + threadIdx.x;
  if (row < rows) {
    terms[row] = 0.5 * rhs[row] * rhs[row];
  }
}

__global__ void newErrorTermsKernel(const double* jDelta, const double* rhs,
                                    int rows, double* terms,
                                    const double* delta, int columns,
                                    const double* oldError, double* packed) {
  const int row = blockIdx.x * blockDim.x + threadIdx.x;
  if (row < rows) {
    const double residual = jDelta[row] - rhs[row];
    terms[row] = 0.5 * residual * residual;
  }
  if (packed) {
    if (row < columns) packed[row] = delta[row];
    if (row == 0) packed[columns] = *oldError;
  }
}

int kernelGridSize(int count) {
  return count / kKernelBlockSize + (count % kKernelBlockSize != 0);
}

DeviceSparseJacobianAttemptResult makeAttemptResult(
    const double* delta, int columns, const double* errors,
    DeviceSparseJacobianProfile* timedProfile) {
  std::chrono::steady_clock::time_point start;
  if (timedProfile) start = std::chrono::steady_clock::now();
  DeviceSparseJacobianAttemptResult result;
  result.delta = Eigen::Map<const Vector>(delta, columns);
  result.model = {errors[0], errors[1]};
  if (timedProfile) {
    timedProfile->attemptHostBuild +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
  }
  return result;
}

struct DiscoveredPattern {
  std::vector<int> rowPointers;
  std::vector<int> columnIndices;
  std::vector<int> diagonalOffsets;
};

struct DiscoveryResources {
  cusparseSpMatDescr_t h = nullptr;
  cusparseSpGEMMDescr_t reuse = nullptr;
  DeviceArray<int> rowPointers;
  DeviceArray<int> columnIndices;
  DeviceArray<double> values;
  DeviceArray<unsigned char> buffer1;
  DeviceArray<unsigned char> buffer2;
  DeviceArray<unsigned char> buffer3;
  DeviceArray<unsigned char> buffer4;
  DeviceArray<unsigned char> buffer5;

  ~DiscoveryResources() {
    if (reuse) cusparseSpGEMM_destroyDescr(reuse);
    if (h) cusparseDestroySpMat(h);
  }
};

}  // namespace

struct DeviceSparseJacobianNormalEquations::Impl {
  static constexpr size_t kNoEventSpan = std::numeric_limits<size_t>::max();

  struct PendingEventSpan {
    cudaEvent_t begin = nullptr;
    cudaEvent_t end = nullptr;
    double* accumulator = nullptr;
    bool ended = false;
  };

  cudaStream_t stream = nullptr;
  bool collectProfile = false;
  DeviceSparseJacobianProfile setupProfile;
  DeviceSparseJacobianProfile* profile = &setupProfile;
  std::vector<PendingEventSpan> pendingEventSpans;
  int jacobianRows = 0;
  int jacobianColumns = 0;
  int jacobianNonzeros = 0;
  uint64_t jacobianStructuralFingerprint = 0;

  cusparseHandle_t handle = nullptr;
  cusparseSpMatDescr_t jDescriptor = nullptr;
  cusparseSpMatDescr_t jtDescriptor = nullptr;
  cusparseSpMatDescr_t hDescriptor = nullptr;
  cusparseDnVecDescr_t bDescriptor = nullptr;
  cusparseDnVecDescr_t gDescriptor = nullptr;
  cusparseDnVecDescr_t deltaDescriptor = nullptr;
  cusparseDnVecDescr_t jDeltaDescriptor = nullptr;
  cusparseSpGEMMDescr_t reuseDescriptor = nullptr;

  DeviceNormalSolverBackend backend = DeviceNormalSolverBackend::Cudss;
  DeviceNormalSolverOptions solverOptions;

  struct JacobianPattern {
    DeviceArray<int> rows, columns, transposeRows, transposeColumns, gather;
  };
  std::shared_ptr<JacobianPattern> pattern;
  DeviceArray<int>& jRowPointers;
  DeviceArray<int>& jColumnIndices;
  DeviceArray<double> jValues;
  DeviceArray<double> b;
  DeviceArray<int>& jtRowPointers;
  DeviceArray<int>& jtColumnIndices;
  DeviceArray<double> jtValues;
  DeviceSparseSpdSystem normalEquations;
  DeviceArray<int> hDiagonalOffsets;
  DeviceArray<double> undampedDiagonal;
  DeviceArray<double> dampingDiagonal;
  DeviceArray<double> delta;
  DeviceArray<double> jDelta;
  DeviceArray<double> squaredTerms;
  DeviceArray<double> oldError;
  DeviceArray<double> newError;
  std::optional<PcgOperatorBuilder> pcgSolver;
  // PCG mode stores g = Jᵀb here; cuDSS mode keeps it in
  // normalEquations.rhs().
  DeviceArray<double> gradient;

  DeviceArray<unsigned char> csr2cscBuffer;
  DeviceArray<unsigned char> spmvBuffer;
  DeviceArray<unsigned char> cubReductionBuffer;
  DeviceArray<unsigned char> reuseBuffer1;
  DeviceArray<unsigned char> reuseBuffer2;
  DeviceArray<unsigned char> reuseBuffer3;
  DeviceArray<unsigned char> reuseBuffer4;
  DeviceArray<unsigned char> reuseBuffer5;
  PinnedHostArray<double> downloadedDelta;
  PinnedHostArray<double> downloadedErrors;
  DeviceArray<double> packedBatch;
  PinnedHostArray<double> downloadedBatch;
  double batchTransferSeconds = 0.0;
  DeviceArray<int> spanOffsets;
  DeviceArray<ColumnSpan> columnSpans;
  DeviceArray<AssemblyLane> assemblyLanes;
  PinnedHostArray<AssemblyLane> hostAssemblyLanes;
  double batchAssemblySeconds = 0.0, batchOldErrorSeconds = 0.0;
  std::vector<DeviceSparseJacobianProfile*> freshProfiles;

  bool numericsUploaded = false;
  bool formed = false;
  bool dampingPrepared = false;
  bool attemptReady = false;

  struct PersistentPointers {
    const int* jRowPointers = nullptr;
    const int* jColumnIndices = nullptr;
    const double* jValues = nullptr;
    const double* b = nullptr;
    const int* jtRowPointers = nullptr;
    const int* jtColumnIndices = nullptr;
    const double* jtValues = nullptr;
    const int* hRowPointers = nullptr;
    const int* hColumnIndices = nullptr;
    const double* hValues = nullptr;
    const double* g = nullptr;
    const int* hDiagonalOffsets = nullptr;
    const double* undampedDiagonal = nullptr;
    const double* dampingDiagonal = nullptr;
    const double* delta = nullptr;
    const double* jDelta = nullptr;
    const double* squaredTerms = nullptr;
    const double* oldError = nullptr;
    const double* newError = nullptr;
    const unsigned char* csr2cscBuffer = nullptr;
    const unsigned char* spmvBuffer = nullptr;
    const unsigned char* cubReductionBuffer = nullptr;
    const unsigned char* reuseBuffer4 = nullptr;
    const unsigned char* reuseBuffer5 = nullptr;
    const double* downloadedDelta = nullptr;
    const double* downloadedErrors = nullptr;
  } pointers;

  Impl(cudaStream_t fixedStream, bool shouldCollectProfile,
       const Impl* source = nullptr)
      : stream(fixedStream),
        collectProfile(shouldCollectProfile),
        pattern(source ? source->pattern : std::make_shared<JacobianPattern>()),
        jRowPointers(pattern->rows),
        jColumnIndices(pattern->columns),
        jtRowPointers(pattern->transposeRows),
        jtColumnIndices(pattern->transposeColumns) {}

  ~Impl() {
    // cuSPARSE work is asynchronous. Keep every descriptor, workspace, and
    // backing allocation alive until the fixed stream has stopped using it.
    cudaStreamSynchronize(stream);
    destroyPendingEventsNoThrow();
    if (reuseDescriptor) cusparseSpGEMM_destroyDescr(reuseDescriptor);
    if (jDeltaDescriptor) cusparseDestroyDnVec(jDeltaDescriptor);
    if (deltaDescriptor) cusparseDestroyDnVec(deltaDescriptor);
    if (gDescriptor) cusparseDestroyDnVec(gDescriptor);
    if (bDescriptor) cusparseDestroyDnVec(bDescriptor);
    if (hDescriptor) cusparseDestroySpMat(hDescriptor);
    if (jtDescriptor) cusparseDestroySpMat(jtDescriptor);
    if (jDescriptor) cusparseDestroySpMat(jDescriptor);
    if (handle) cusparseDestroy(handle);
  }

  void synchronizeNoThrow() const noexcept { cudaStreamSynchronize(stream); }

  void destroyPendingEventsNoThrow() noexcept {
    for (PendingEventSpan& span : pendingEventSpans) {
      if (span.end) cudaEventDestroy(span.end);
      if (span.begin) cudaEventDestroy(span.begin);
    }
    pendingEventSpans.clear();
  }

  size_t createUnrecordedEventSpan(double* accumulator) {
    if (!collectProfile) return kNoEventSpan;

    PendingEventSpan span;
    span.accumulator = accumulator;
    checkRuntimeStatus(cudaEventCreate(&span.begin), "profile start-event creation");
    const cudaError_t endStatus = cudaEventCreate(&span.end);
    if (endStatus != cudaSuccess) {
      cudaEventDestroy(span.begin);
      checkRuntimeStatus(endStatus, "profile end-event creation");
    }
    try {
      pendingEventSpans.push_back(span);
    } catch (...) {
      cudaEventDestroy(span.end);
      cudaEventDestroy(span.begin);
      throw;
    }
    return pendingEventSpans.size() - 1;
  }

  size_t beginEventSpan(double* accumulator) {
    const size_t index = createUnrecordedEventSpan(accumulator);
    if (index == kNoEventSpan) return index;
    const cudaError_t recordStatus =
        cudaEventRecord(pendingEventSpans[index].begin, stream);
    if (recordStatus != cudaSuccess) {
      cudaEventDestroy(pendingEventSpans[index].end);
      cudaEventDestroy(pendingEventSpans[index].begin);
      pendingEventSpans.pop_back();
      checkRuntimeStatus(recordStatus, "profile start-event record");
    }
    return index;
  }

  void markEventSpanEnded(size_t index) {
    if (index == kNoEventSpan) return;
    if (index >= pendingEventSpans.size() || pendingEventSpans[index].ended) {
      throw std::logic_error(
          "DeviceSparseJacobianNormalEquations invalid profile event span");
    }
    pendingEventSpans[index].ended = true;
  }

  void endEventSpan(size_t index) {
    if (index == kNoEventSpan) return;
    if (index >= pendingEventSpans.size() || pendingEventSpans[index].ended) {
      throw std::logic_error(
          "DeviceSparseJacobianNormalEquations invalid profile event span");
    }
    checkRuntimeStatus(cudaEventRecord(pendingEventSpans[index].end, stream),
              "profile end-event record");
    pendingEventSpans[index].ended = true;
  }

  void harvestPendingEvents() {
    cudaError_t firstFailure = cudaSuccess;
    const char* failureStage = nullptr;
    for (PendingEventSpan& span : pendingEventSpans) {
      if (span.ended && firstFailure == cudaSuccess) {
        float milliseconds = 0.0f;
        const cudaError_t elapsedStatus =
            cudaEventElapsedTime(&milliseconds, span.begin, span.end);
        if (elapsedStatus == cudaSuccess) {
          *span.accumulator += static_cast<double>(milliseconds) * 1e-3;
        } else {
          firstFailure = elapsedStatus;
          failureStage = "profile event elapsed-time query";
        }
      }
      const cudaError_t endDestroyStatus = cudaEventDestroy(span.end);
      if (firstFailure == cudaSuccess && endDestroyStatus != cudaSuccess) {
        firstFailure = endDestroyStatus;
        failureStage = "profile end-event destruction";
      }
      const cudaError_t beginDestroyStatus = cudaEventDestroy(span.begin);
      if (firstFailure == cudaSuccess && beginDestroyStatus != cudaSuccess) {
        firstFailure = beginDestroyStatus;
        failureStage = "profile start-event destruction";
      }
      span.begin = nullptr;
      span.end = nullptr;
    }
    pendingEventSpans.clear();
    if (firstFailure != cudaSuccess) {
      checkRuntimeStatus(firstFailure, failureStage);
    }
  }

  void validateStream(cudaStream_t supplied) const {
    if (supplied != stream) {
      throw std::invalid_argument(
          "DeviceSparseJacobianNormalEquations stream differs from the "
          "initialization stream");
    }
  }

  void capturePointers() {
    pointers.jRowPointers = jRowPointers.data();
    pointers.jColumnIndices = jColumnIndices.data();
    pointers.jValues = jValues.data();
    pointers.b = b.data();
    pointers.jtRowPointers = jtRowPointers.data();
    pointers.jtColumnIndices = jtColumnIndices.data();
    pointers.jtValues = jtValues.data();
    pointers.hRowPointers = normalEquations.rowPointers().data();
    pointers.hColumnIndices = normalEquations.colIndices().data();
    pointers.hValues = normalEquations.values().data();
    pointers.g = backend == DeviceNormalSolverBackend::Cudss
                     ? normalEquations.rhs().data()
                     : gradient.data();
    pointers.hDiagonalOffsets = hDiagonalOffsets.data();
    pointers.undampedDiagonal = undampedDiagonal.data();
    pointers.dampingDiagonal = dampingDiagonal.data();
    pointers.delta = delta.data();
    pointers.jDelta = jDelta.data();
    pointers.squaredTerms = squaredTerms.data();
    pointers.oldError = oldError.data();
    pointers.newError = newError.data();
    pointers.csr2cscBuffer = csr2cscBuffer.data();
    pointers.spmvBuffer = spmvBuffer.data();
    pointers.cubReductionBuffer = cubReductionBuffer.data();
    pointers.reuseBuffer4 = reuseBuffer4.data();
    pointers.reuseBuffer5 = reuseBuffer5.data();
    pointers.downloadedDelta = downloadedDelta.data();
    pointers.downloadedErrors = downloadedErrors.data();
  }

  void validatePointers() const {
    const bool cudssMode = backend == DeviceNormalSolverBackend::Cudss;
    const bool sharedSizesMatch =
        jRowPointers.size() == static_cast<size_t>(jacobianRows) + 1 &&
        jColumnIndices.size() == static_cast<size_t>(jacobianNonzeros) &&
        jValues.size() == static_cast<size_t>(jacobianNonzeros) &&
        b.size() == static_cast<size_t>(jacobianRows) &&
        jtRowPointers.size() == static_cast<size_t>(jacobianColumns) + 1 &&
        jtColumnIndices.size() == static_cast<size_t>(jacobianNonzeros) &&
        jtValues.size() == static_cast<size_t>(jacobianNonzeros) &&
        undampedDiagonal.size() == static_cast<size_t>(jacobianColumns) &&
        dampingDiagonal.size() == static_cast<size_t>(jacobianColumns) &&
        delta.size() == static_cast<size_t>(jacobianColumns) &&
        jDelta.size() == static_cast<size_t>(jacobianRows) &&
        squaredTerms.size() == static_cast<size_t>(jacobianRows) &&
        oldError.size() == 1 && newError.size() == 1 &&
        downloadedDelta.size() == static_cast<size_t>(jacobianColumns) &&
        downloadedErrors.size() == 2;
    const bool backendSizesMatch =
        cudssMode
            ? normalEquations.rows() == jacobianColumns &&
                  hDiagonalOffsets.size() ==
                      static_cast<size_t>(jacobianColumns)
            : gradient.size() == static_cast<size_t>(jacobianColumns);
    const bool sharedPointersMatch =
        pointers.jRowPointers == jRowPointers.data() &&
        pointers.jColumnIndices == jColumnIndices.data() &&
        pointers.jValues == jValues.data() && pointers.b == b.data() &&
        pointers.jtRowPointers == jtRowPointers.data() &&
        pointers.jtColumnIndices == jtColumnIndices.data() &&
        pointers.jtValues == jtValues.data() &&
        pointers.undampedDiagonal == undampedDiagonal.data() &&
        pointers.dampingDiagonal == dampingDiagonal.data() &&
        pointers.delta == delta.data() && pointers.jDelta == jDelta.data() &&
        pointers.squaredTerms == squaredTerms.data() &&
        pointers.oldError == oldError.data() &&
        pointers.newError == newError.data() &&
        pointers.csr2cscBuffer == csr2cscBuffer.data() &&
        pointers.spmvBuffer == spmvBuffer.data() &&
        pointers.cubReductionBuffer == cubReductionBuffer.data() &&
        pointers.downloadedDelta == downloadedDelta.data() &&
        pointers.downloadedErrors == downloadedErrors.data();
    const bool backendPointersMatch =
        cudssMode
            ? pointers.hRowPointers == normalEquations.rowPointers().data() &&
                  pointers.hColumnIndices ==
                      normalEquations.colIndices().data() &&
                  pointers.hValues == normalEquations.values().data() &&
                  pointers.g == normalEquations.rhs().data() &&
                  pointers.hDiagonalOffsets == hDiagonalOffsets.data() &&
                  pointers.reuseBuffer4 == reuseBuffer4.data() &&
                  pointers.reuseBuffer5 == reuseBuffer5.data()
            : pointers.g == gradient.data();
    const bool sharedDescriptorsValid = handle && jDescriptor &&
                                        jtDescriptor && bDescriptor &&
                                        gDescriptor && deltaDescriptor &&
                                        jDeltaDescriptor;
    const bool backendDescriptorsValid =
        cudssMode
            ? (solverOptions.groupAssembly ? !spanOffsets.empty()
                                           : hDescriptor && reuseDescriptor)
            : pcgSolver.has_value();
    if (!sharedSizesMatch || !backendSizesMatch || !sharedPointersMatch ||
        !backendPointersMatch || !sharedDescriptorsValid ||
        !backendDescriptorsValid) {
      throw std::runtime_error(
          "DeviceSparseJacobianNormalEquations persistent storage changed");
    }
  }

  void createBatchTranspose(const SparseJacobianPlan& plan) {
    // Record the CSR transpose permutation once. Each lane subsequently
    // gathers only values, so independent streams can read the same indices.
    std::vector<int> rows(jacobianColumns + 1, 0), columns(jacobianNonzeros),
        gather(jacobianNonzeros);
    for (int column : plan.columnIndices()) ++rows[column + 1];
    std::partial_sum(rows.begin(), rows.end(), rows.begin());
    auto next = rows;
    for (int r = 0; r < jacobianRows; ++r) {
      for (int k = plan.rowPointers()[r]; k < plan.rowPointers()[r + 1]; ++k) {
        int dest = next[plan.columnIndices()[k]]++;
        columns[dest] = r;
        gather[dest] = k;
      }
    }
    // All three upload sources are local, including during exception unwinding.
    try {
      jtRowPointers.upload(rows, stream);
      jtColumnIndices.upload(columns, stream);
      pattern->gather.upload(gather, stream);
      checkRuntimeStatus(cudaStreamSynchronize(stream), "batch transpose upload");
    } catch (...) {
      synchronizeNoThrow();
      throw;
    }
    profile->patternH2dBytes +=
        sizeof(int) * (rows.size() + columns.size() + gather.size());
  }

  void createJacobianStorage(const SparseJacobianPlan& plan, bool batchPcg) {
    jacobianRows = plan.rows();
    jacobianColumns = plan.columns();
    jacobianNonzeros = plan.nonzeros();
    jacobianStructuralFingerprint = plan.structuralFingerprint();

    jValues.resize(jacobianNonzeros);
    jValues.zero(stream);
    jtValues.resize(jacobianNonzeros);
    b.resize(jacobianRows);
    b.zero(stream);
    const size_t structureSpan = beginEventSpan(&profile->structureSetup);
    if (jRowPointers.empty()) {
      jRowPointers.resize(plan.rowPointers().size());
      jColumnIndices.resize(plan.columnIndices().size());
      const size_t patternSpan = beginEventSpan(&profile->patternH2d);
      checkRuntimeStatus(
          cudaMemcpyAsync(jRowPointers.data(), plan.rowPointers().data(),
                          sizeof(int) * plan.rowPointers().size(),
                          cudaMemcpyHostToDevice, stream),
          "J row-pointer upload");
      checkRuntimeStatus(
          cudaMemcpyAsync(jColumnIndices.data(), plan.columnIndices().data(),
                          sizeof(int) * plan.columnIndices().size(),
                          cudaMemcpyHostToDevice, stream),
          "J column-index upload");
      profile->patternH2dBytes += sizeof(int) * (plan.rowPointers().size() +
                                                 plan.columnIndices().size());
      endEventSpan(patternSpan);

      jtRowPointers.resize(static_cast<size_t>(jacobianColumns) + 1);
      jtColumnIndices.resize(static_cast<size_t>(jacobianNonzeros));

      if (batchPcg) {
        createBatchTranspose(plan);
      } else {
        size_t csr2cscBytes = 0;
        checkCusparse(
            cusparseCsr2cscEx2_bufferSize(
                handle, jacobianRows, jacobianColumns, jacobianNonzeros,
                jValues.data(), jRowPointers.data(), jColumnIndices.data(),
                jtValues.data(), jtRowPointers.data(), jtColumnIndices.data(),
                CUDA_R_64F, CUSPARSE_ACTION_NUMERIC, CUSPARSE_INDEX_BASE_ZERO,
                kCsr2CscAlgorithm, &csr2cscBytes),
            "CSR-to-CSC workspace query");
        csr2cscBuffer.resize(csr2cscBytes);
        transposeJacobian();
      }
    }
    checkCusparse(cusparseCreateCsr(&jDescriptor, jacobianRows, jacobianColumns,
                                    jacobianNonzeros, jRowPointers.data(),
                                    jColumnIndices.data(), jValues.data(),
                                    CUSPARSE_INDEX_32I, CUSPARSE_INDEX_32I,
                                    CUSPARSE_INDEX_BASE_ZERO, CUDA_R_64F),
                  "J descriptor creation");
    checkCusparse(
        cusparseCreateCsr(&jtDescriptor, jacobianColumns, jacobianRows,
                          jacobianNonzeros, jtRowPointers.data(),
                          jtColumnIndices.data(), jtValues.data(),
                          CUSPARSE_INDEX_32I, CUSPARSE_INDEX_32I,
                          CUSPARSE_INDEX_BASE_ZERO, CUDA_R_64F),
        "JT descriptor creation");
    endEventSpan(structureSpan);
  }

  void transposeJacobian() {
    if (!pattern->gather.empty()) {
      gatherTranspose<<<kernelGridSize(jacobianNonzeros), kKernelBlockSize, 0,
                        stream>>>(jValues.data(), pattern->gather.data(),
                                  jacobianNonzeros, jtValues.data());
      checkRuntimeStatus(cudaGetLastError(), "transpose gather");
      return;
    }
    checkCusparse(
        cusparseCsr2cscEx2(
            handle, jacobianRows, jacobianColumns, jacobianNonzeros,
            jValues.data(), jRowPointers.data(), jColumnIndices.data(),
            jtValues.data(), jtRowPointers.data(), jtColumnIndices.data(),
            CUDA_R_64F, CUSPARSE_ACTION_NUMERIC, CUSPARSE_INDEX_BASE_ZERO,
            kCsr2CscAlgorithm, csr2cscBuffer.data()),
        "numeric CSR-to-CSC transpose");
  }

  DiscoveredPattern discoverNormalPattern();
  void prepareBatchAssembly(const SparseJacobianPlan& plan);
  void createStableNormalStorage(const DiscoveredPattern& discovered);
  void createSpmvResources();
  void setup(const SparseJacobianPlan& plan, bool batchPcg, const Impl* source);
  void setupPcgStorage(const Impl* source);
  void upload(const HostSparseJacobian& host, cudaStream_t suppliedStream);
  void validateHost(const HostSparseJacobian& host) const;
  void uploadInto(const HostSparseJacobian& host, DeviceArray<double>& values,
                  DeviceArray<double>& rhs, DeviceSparseJacobianProfile& lane);
  void form(cudaStream_t suppliedStream);
  void prepare(bool diagonalDamping, double minDiagonal, double maxDiagonal,
               cudaStream_t suppliedStream);
  void applyExplicitDamping(double lambda, cudaStream_t suppliedStream);
  void evaluateSolvedDelta(cudaStream_t suppliedStream,
                           double* packed = nullptr,
                           const double* savedOldError = nullptr);
  DeviceSparseJacobianAttemptResult downloadAttempt(
      cudaStream_t suppliedStream);
};

DiscoveredPattern
DeviceSparseJacobianNormalEquations::Impl::discoverNormalPattern() {
#if GTSAM_CUSPARSE_HAS_SPGEMM_REUSE
  DiscoveryResources discovery;
  DiscoveredPattern pattern;
  try {
    const size_t structureSpan = beginEventSpan(&profile->structureSetup);
    discovery.rowPointers.resize(static_cast<size_t>(jacobianColumns) + 1);
    discovery.rowPointers.zero(stream);
    checkCusparse(
        cusparseCreateCsr(&discovery.h, jacobianColumns, jacobianColumns, 0,
                          discovery.rowPointers.data(), nullptr, nullptr,
                          CUSPARSE_INDEX_32I, CUSPARSE_INDEX_32I,
                          CUSPARSE_INDEX_BASE_ZERO, CUDA_R_64F),
        "discovery H descriptor creation");
    checkCusparse(cusparseSpGEMM_createDescr(&discovery.reuse),
                  "discovery reuse descriptor creation");

    size_t bufferSize1 = 0;
    checkCusparse(cusparseSpGEMMreuse_workEstimation(
                      handle, kNoTranspose, kNoTranspose, jtDescriptor,
                      jDescriptor, discovery.h, kSpGemmAlgorithm,
                      discovery.reuse, &bufferSize1, nullptr),
                  "discovery reuse work-estimation query");
    discovery.buffer1.resize(bufferSize1);
    checkCusparse(cusparseSpGEMMreuse_workEstimation(
                      handle, kNoTranspose, kNoTranspose, jtDescriptor,
                      jDescriptor, discovery.h, kSpGemmAlgorithm,
                      discovery.reuse, &bufferSize1, discovery.buffer1.data()),
                  "discovery reuse work-estimation execute");

    size_t bufferSize2 = 0;
    size_t bufferSize3 = 0;
    size_t bufferSize4 = 0;
    checkCusparse(
        cusparseSpGEMMreuse_nnz(
            handle, kNoTranspose, kNoTranspose, jtDescriptor, jDescriptor,
            discovery.h, kSpGemmAlgorithm, discovery.reuse, &bufferSize2,
            nullptr, &bufferSize3, nullptr, &bufferSize4, nullptr),
        "discovery reuse-nnz workspace query");
    discovery.buffer2.resize(bufferSize2);
    discovery.buffer3.resize(bufferSize3);
    discovery.buffer4.resize(bufferSize4);
    checkCusparse(
        cusparseSpGEMMreuse_nnz(
            handle, kNoTranspose, kNoTranspose, jtDescriptor, jDescriptor,
            discovery.h, kSpGemmAlgorithm, discovery.reuse, &bufferSize2,
            discovery.buffer2.data(), &bufferSize3, discovery.buffer3.data(),
            &bufferSize4, discovery.buffer4.data()),
        "discovery reuse-nnz execute");

    int64_t discoveredRows = 0;
    int64_t discoveredColumns = 0;
    int64_t discoveredNonzeros = 0;
    checkCusparse(cusparseSpMatGetSize(discovery.h, &discoveredRows,
                                       &discoveredColumns, &discoveredNonzeros),
                  "discovery H size query");
    if (discoveredRows != jacobianColumns ||
        discoveredColumns != jacobianColumns) {
      throw std::runtime_error(
          "cuSPARSE SpGEMM discovery returned a nonsquare H");
    }
    if (discoveredNonzeros <= 0 || discoveredNonzeros > INT_MAX) {
      throw std::runtime_error(
          "cuSPARSE SpGEMM discovery returned an invalid H nonzero count");
    }

    const int hNonzeros = static_cast<int>(discoveredNonzeros);
    discovery.columnIndices.resize(static_cast<size_t>(hNonzeros));
    discovery.values.resize(static_cast<size_t>(hNonzeros));
    discovery.values.zero(stream);
    checkCusparse(cusparseCsrSetPointers(
                      discovery.h, discovery.rowPointers.data(),
                      discovery.columnIndices.data(), discovery.values.data()),
                  "discovery H pointer binding before reuse-copy");

    size_t bufferSize5 = 0;
    checkCusparse(cusparseSpGEMMreuse_copy(
                      handle, kNoTranspose, kNoTranspose, jtDescriptor,
                      jDescriptor, discovery.h, kSpGemmAlgorithm,
                      discovery.reuse, &bufferSize5, nullptr),
                  "discovery reuse-copy workspace query");
    discovery.buffer5.resize(bufferSize5);
    checkCusparse(cusparseSpGEMMreuse_copy(
                      handle, kNoTranspose, kNoTranspose, jtDescriptor,
                      jDescriptor, discovery.h, kSpGemmAlgorithm,
                      discovery.reuse, &bufferSize5, discovery.buffer5.data()),
                  "discovery reuse-copy execute");
    endEventSpan(structureSpan);

    pattern.rowPointers.resize(static_cast<size_t>(jacobianColumns) + 1);
    pattern.columnIndices.resize(static_cast<size_t>(hNonzeros));
    const size_t setupDownloadSpan = beginEventSpan(&profile->setupD2h);
    checkRuntimeStatus(cudaMemcpyAsync(pattern.rowPointers.data(),
                              discovery.rowPointers.data(),
                              sizeof(int) * pattern.rowPointers.size(),
                              cudaMemcpyDeviceToHost, stream),
              "discovery H row-offset download");
    checkRuntimeStatus(cudaMemcpyAsync(pattern.columnIndices.data(),
                              discovery.columnIndices.data(),
                              sizeof(int) * pattern.columnIndices.size(),
                              cudaMemcpyDeviceToHost, stream),
              "discovery H column-index download");
    profile->setupD2hBytes += sizeof(int) * (pattern.rowPointers.size() +
                                             pattern.columnIndices.size());
    endEventSpan(setupDownloadSpan);
    checkRuntimeStatus(cudaStreamSynchronize(stream),
              "discovery H pattern download synchronization");
    validateDiscoveredPattern(jacobianColumns, hNonzeros, pattern.rowPointers,
                              pattern.columnIndices, &pattern.diagonalOffsets);
    return pattern;
  } catch (...) {
    // Locals are declared outside the try and remain alive for this sync.
    synchronizeNoThrow();
    throw;
  }
#else
  throw std::runtime_error("cuSPARSE SpGEMMreuse support was not configured");
#endif
}

void DeviceSparseJacobianNormalEquations::Impl::createStableNormalStorage(
    const DiscoveredPattern& discovered) {
#if GTSAM_CUSPARSE_HAS_SPGEMM_REUSE
  const size_t normalPatternSpan =
      createUnrecordedEventSpan(&profile->patternH2d);
  if (normalPatternSpan == kNoEventSpan) {
    normalEquations.uploadPattern(jacobianColumns, discovered.rowPointers,
                                  discovered.columnIndices, stream);
  } else {
    normalEquations.uploadPattern(jacobianColumns, discovered.rowPointers,
                                  discovered.columnIndices, stream, nullptr,
                                  pendingEventSpans[normalPatternSpan].begin,
                                  pendingEventSpans[normalPatternSpan].end);
    markEventSpanEnded(normalPatternSpan);
  }

  hDiagonalOffsets.resize(discovered.diagonalOffsets.size());
  const size_t diagonalPatternSpan = beginEventSpan(&profile->patternH2d);
  checkRuntimeStatus(cudaMemcpyAsync(hDiagonalOffsets.data(),
                            discovered.diagonalOffsets.data(),
                            sizeof(int) * discovered.diagonalOffsets.size(),
                            cudaMemcpyHostToDevice, stream),
            "H diagonal-offset upload");
  profile->patternH2dBytes += sizeof(int) * (discovered.rowPointers.size() +
                                             discovered.columnIndices.size() +
                                             discovered.diagonalOffsets.size());
  endEventSpan(diagonalPatternSpan);

  const size_t structureSpan = beginEventSpan(&profile->structureSetup);
  undampedDiagonal.resize(static_cast<size_t>(jacobianColumns));
  dampingDiagonal.resize(static_cast<size_t>(jacobianColumns));
  undampedDiagonal.zero(stream);
  dampingDiagonal.zero(stream);
  // beta is zero, but NVIDIA's reuse sample initializes C before binding it.
  normalEquations.zero(stream);
  if (solverOptions.groupAssembly) {
    endEventSpan(structureSpan);
    return;
  }

  checkCusparse(cusparseCreateCsr(
                    &hDescriptor, jacobianColumns, jacobianColumns, 0,
                    const_cast<int*>(normalEquations.rowPointers().data()),
                    nullptr, nullptr, CUSPARSE_INDEX_32I, CUSPARSE_INDEX_32I,
                    CUSPARSE_INDEX_BASE_ZERO, CUDA_R_64F),
                "stable H descriptor creation");
  checkCusparse(cusparseSpGEMM_createDescr(&reuseDescriptor),
                "stable reuse descriptor creation");

  size_t bufferSize1 = 0;
  checkCusparse(cusparseSpGEMMreuse_workEstimation(
                    handle, kNoTranspose, kNoTranspose, jtDescriptor,
                    jDescriptor, hDescriptor, kSpGemmAlgorithm, reuseDescriptor,
                    &bufferSize1, nullptr),
                "stable reuse work-estimation query");
  reuseBuffer1.resize(bufferSize1);
  checkCusparse(cusparseSpGEMMreuse_workEstimation(
                    handle, kNoTranspose, kNoTranspose, jtDescriptor,
                    jDescriptor, hDescriptor, kSpGemmAlgorithm, reuseDescriptor,
                    &bufferSize1, reuseBuffer1.data()),
                "stable reuse work-estimation execute");

  size_t bufferSize2 = 0;
  size_t bufferSize3 = 0;
  size_t bufferSize4 = 0;
  checkCusparse(
      cusparseSpGEMMreuse_nnz(handle, kNoTranspose, kNoTranspose, jtDescriptor,
                              jDescriptor, hDescriptor, kSpGemmAlgorithm,
                              reuseDescriptor, &bufferSize2, nullptr,
                              &bufferSize3, nullptr, &bufferSize4, nullptr),
      "stable reuse-nnz workspace query");
  reuseBuffer2.resize(bufferSize2);
  reuseBuffer3.resize(bufferSize3);
  reuseBuffer4.resize(bufferSize4);
  checkCusparse(cusparseSpGEMMreuse_nnz(
                    handle, kNoTranspose, kNoTranspose, jtDescriptor,
                    jDescriptor, hDescriptor, kSpGemmAlgorithm, reuseDescriptor,
                    &bufferSize2, reuseBuffer2.data(), &bufferSize3,
                    reuseBuffer3.data(), &bufferSize4, reuseBuffer4.data()),
                "stable reuse-nnz execute");

  int64_t stableRows = 0;
  int64_t stableColumns = 0;
  int64_t stableNonzeros = 0;
  checkCusparse(cusparseSpMatGetSize(hDescriptor, &stableRows, &stableColumns,
                                     &stableNonzeros),
                "stable H size query");
  if (stableRows != jacobianColumns || stableColumns != jacobianColumns ||
      stableNonzeros != normalEquations.nonzeros()) {
    throw std::runtime_error(
        "stable cuSPARSE SpGEMM discovery disagrees with the discovered H "
        "pattern");
  }

  // This is the final H descriptor's only post-creation pointer binding. It
  // occurs before reuse-copy and is never changed afterward.
  checkCusparse(
      cusparseCsrSetPointers(
          hDescriptor, const_cast<int*>(normalEquations.rowPointers().data()),
          const_cast<int*>(normalEquations.colIndices().data()),
          normalEquations.values().data()),
      "stable H pointer binding before reuse-copy");

  size_t bufferSize5 = 0;
  checkCusparse(
      cusparseSpGEMMreuse_copy(handle, kNoTranspose, kNoTranspose, jtDescriptor,
                               jDescriptor, hDescriptor, kSpGemmAlgorithm,
                               reuseDescriptor, &bufferSize5, nullptr),
      "stable reuse-copy workspace query");
  reuseBuffer5.resize(bufferSize5);
  checkCusparse(cusparseSpGEMMreuse_copy(handle, kNoTranspose, kNoTranspose,
                                         jtDescriptor, jDescriptor, hDescriptor,
                                         kSpGemmAlgorithm, reuseDescriptor,
                                         &bufferSize5, reuseBuffer5.data()),
                "stable reuse-copy execute");
  endEventSpan(structureSpan);

  std::vector<int> stableRowPointers;
  std::vector<int> stableColumnIndices;
  stableRowPointers.resize(static_cast<size_t>(jacobianColumns) + 1);
  stableColumnIndices.resize(discovered.columnIndices.size());
  try {
    const size_t setupDownloadSpan = beginEventSpan(&profile->setupD2h);
    checkRuntimeStatus(cudaMemcpyAsync(stableRowPointers.data(),
                              normalEquations.rowPointers().data(),
                              sizeof(int) * stableRowPointers.size(),
                              cudaMemcpyDeviceToHost, stream),
              "stable H row-offset download");
    checkRuntimeStatus(cudaMemcpyAsync(stableColumnIndices.data(),
                              normalEquations.colIndices().data(),
                              sizeof(int) * stableColumnIndices.size(),
                              cudaMemcpyDeviceToHost, stream),
              "stable H column-index download");
    profile->setupD2hBytes +=
        sizeof(int) * (stableRowPointers.size() + stableColumnIndices.size());
    endEventSpan(setupDownloadSpan);
    checkRuntimeStatus(cudaStreamSynchronize(stream),
              "stable H pattern download synchronization");
  } catch (...) {
    // Keep the host destinations alive until any successful first copy ends.
    synchronizeNoThrow();
    throw;
  }
  if (stableRowPointers != discovered.rowPointers ||
      stableColumnIndices != discovered.columnIndices) {
    throw std::runtime_error(
        "stable cuSPARSE SpGEMM pattern differs from discovery");
  }

  // NVIDIA documents buffers 4 and 5 as the two workspaces retained for
  // reuse-compute. Release 1-3 only after all setup work is synchronized.
  reuseBuffer1.reset();
  reuseBuffer2.reset();
  reuseBuffer3.reset();
#else
  (void)discovered;
  throw std::runtime_error("cuSPARSE SpGEMMreuse support was not configured");
#endif
}

void DeviceSparseJacobianNormalEquations::Impl::createSpmvResources() {
  const size_t structureSpan = beginEventSpan(&profile->structureSetup);
  delta.resize(static_cast<size_t>(jacobianColumns));
  jDelta.resize(static_cast<size_t>(jacobianRows));
  squaredTerms.resize(static_cast<size_t>(jacobianRows));
  oldError.resize(1);
  newError.resize(1);
  delta.zero(stream);
  jDelta.zero(stream);
  squaredTerms.zero(stream);
  oldError.zero(stream);
  newError.zero(stream);

  checkCusparse(
      cusparseCreateDnVec(&bDescriptor, jacobianRows, b.data(), CUDA_R_64F),
      "b dense-vector descriptor creation");
  double* gStorage = backend == DeviceNormalSolverBackend::Cudss
                         ? normalEquations.rhs().data()
                         : gradient.data();
  checkCusparse(cusparseCreateDnVec(&gDescriptor, jacobianColumns, gStorage,
                                    CUDA_R_64F),
                "g dense-vector descriptor creation");
  checkCusparse(cusparseCreateDnVec(&deltaDescriptor, jacobianColumns,
                                    delta.data(), CUDA_R_64F),
                "delta dense-vector descriptor creation");
  checkCusparse(cusparseCreateDnVec(&jDeltaDescriptor, jacobianRows,
                                    jDelta.data(), CUDA_R_64F),
                "J*delta dense-vector descriptor creation");

  size_t transposeMultiplyBytes = 0;
  checkCusparse(
      cusparseSpMV_bufferSize(handle, kNoTranspose, &kAlpha, jtDescriptor,
                              bDescriptor, &kBeta, gDescriptor, CUDA_R_64F,
                              kSpMvAlgorithm, &transposeMultiplyBytes),
      "JT*b SpMV workspace query");
  size_t forwardMultiplyBytes = 0;
  checkCusparse(cusparseSpMV_bufferSize(handle, kNoTranspose, &kAlpha,
                                        jDescriptor, deltaDescriptor, &kBeta,
                                        jDeltaDescriptor, CUDA_R_64F,
                                        kSpMvAlgorithm, &forwardMultiplyBytes),
                "J*delta SpMV workspace query");
  spmvBuffer.resize(std::max(transposeMultiplyBytes, forwardMultiplyBytes));

  size_t cubReductionBytes = 0;
  checkRuntimeStatus(
      cub::DeviceReduce::Sum(nullptr, cubReductionBytes, squaredTerms.data(),
                             oldError.data(), jacobianRows, stream),
      "CUB model-error reduction workspace query");
  cubReductionBuffer.resize(cubReductionBytes);
  endEventSpan(structureSpan);
  downloadedDelta.resize(static_cast<size_t>(jacobianColumns));
  downloadedErrors.resize(2);
}

void DeviceSparseJacobianNormalEquations::Impl::setupPcgStorage(
    const Impl* source) {
  const size_t structureSpan = beginEventSpan(&profile->structureSetup);
  gradient.resize(static_cast<size_t>(jacobianColumns));
  gradient.zero(stream);
  undampedDiagonal.resize(static_cast<size_t>(jacobianColumns));
  dampingDiagonal.resize(static_cast<size_t>(jacobianColumns));
  undampedDiagonal.zero(stream);
  dampingDiagonal.zero(stream);
  endEventSpan(structureSpan);

  pcgSolver.emplace();
  pcgSolver->initialize(
      handle, jacobianRows, jacobianColumns, jDescriptor, jtDescriptor,
      jtRowPointers, solverOptions.columnBlockOffsets, solverOptions.pcg,
      stream, collectProfile, source ? &*source->pcgSolver : nullptr);
}

void DeviceSparseJacobianNormalEquations::Impl::setup(
    const SparseJacobianPlan& plan, bool batchPcg, const Impl* source) {
  DiscoveredPattern discovered;
  try {
    checkCusparse(cusparseCreate(&handle), "handle creation");
    checkCusparse(cusparseSetStream(handle, stream), "fixed stream binding");
    checkCusparse(cusparseSetPointerMode(handle, CUSPARSE_POINTER_MODE_HOST),
                  "host pointer-mode selection");

    createJacobianStorage(plan, batchPcg);
    if (backend == DeviceNormalSolverBackend::Cudss) {
      discovered = discoverNormalPattern();
      createStableNormalStorage(discovered);
      if (solverOptions.groupAssembly) prepareBatchAssembly(plan);
    } else {
      setupPcgStorage(source);
    }
    createSpmvResources();
    capturePointers();
    validatePointers();
    if (collectProfile) {
      checkRuntimeStatus(cudaStreamSynchronize(stream),
                "profiled persistent setup synchronization");
      harvestPendingEvents();
    }
  } catch (...) {
    // The candidate Impl still owns all persistent resources here.
    synchronizeNoThrow();
    throw;
  }
}

void DeviceSparseJacobianNormalEquations::Impl::upload(
    const HostSparseJacobian& host, cudaStream_t suppliedStream) {
  validateStream(suppliedStream);
  validatePointers();
  validateHost(host);
  numericsUploaded = false;
  formed = false;
  dampingPrepared = false;
  attemptReady = false;
  uploadInto(host, jValues, b, *profile);
  numericsUploaded = true;
}

void DeviceSparseJacobianNormalEquations::Impl::validateHost(
    const HostSparseJacobian& host) const {
  if (host.structuralFingerprint() != jacobianStructuralFingerprint) {
    throw std::invalid_argument(
        "DeviceSparseJacobianNormalEquations host structural fingerprint "
        "does not match the initialized plan");
  }
  if (host.valuesSize() != static_cast<size_t>(jacobianNonzeros) ||
      host.rhsSize() != static_cast<size_t>(jacobianRows)) {
    throw std::invalid_argument(
        "DeviceSparseJacobianNormalEquations host numerical sizes do not "
        "match the initialized plan");
  }
}

void DeviceSparseJacobianNormalEquations::Impl::uploadInto(
    const HostSparseJacobian& host, DeviceArray<double>& values,
    DeviceArray<double>& rhs, DeviceSparseJacobianProfile& lane) {
  try {
    const size_t numericUploadSpan = beginEventSpan(&lane.numericH2d);
    checkRuntimeStatus(cudaMemcpyAsync(values.data(), host.valuesData(),
                                       sizeof(double) * host.valuesSize(),
                                       cudaMemcpyHostToDevice, stream),
                       "J values upload");
    checkRuntimeStatus(cudaMemcpyAsync(rhs.data(), host.rhsData(),
                                       sizeof(double) * host.rhsSize(),
                                       cudaMemcpyHostToDevice, stream),
                       "b upload");
    lane.numericH2dBytes +=
        sizeof(double) * (host.valuesSize() + host.rhsSize());
    endEventSpan(numericUploadSpan);
  } catch (...) {
    // A successful first copy still references the caller's pinned storage.
    synchronizeNoThrow();
    throw;
  }
}

void DeviceSparseJacobianNormalEquations::Impl::form(
    cudaStream_t suppliedStream) {
  validateStream(suppliedStream);
  validatePointers();
  if (solverOptions.groupAssembly)
    throw std::logic_error("grouped cuDSS requires batched assembly");
  if (!numericsUploaded) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations form requires uploaded "
        "numerics");
  }
  formed = false;
  dampingPrepared = false;
  attemptReady = false;
  try {
    size_t stageSpan = beginEventSpan(&profile->transposeUpdate);
    transposeJacobian();
    endEventSpan(stageSpan);

    if (backend == DeviceNormalSolverBackend::Cudss) {
      stageSpan = beginEventSpan(&profile->normalJtJ);
#if GTSAM_CUSPARSE_HAS_SPGEMM_REUSE
      checkCusparse(
          cusparseSpGEMMreuse_compute(handle, kNoTranspose, kNoTranspose,
                                      &kAlpha, jtDescriptor, jDescriptor,
                                      &kBeta, hDescriptor, CUDA_R_64F,
                                      kSpGemmAlgorithm, reuseDescriptor),
          "stable H reuse-compute");
#else
      throw std::runtime_error(
          "cuSPARSE SpGEMMreuse support was not configured");
#endif
      endEventSpan(stageSpan);
    }

    stageSpan = beginEventSpan(&profile->normalJtb);
    checkCusparse(cusparseSpMV(handle, kNoTranspose, &kAlpha, jtDescriptor,
                               bDescriptor, &kBeta, gDescriptor, CUDA_R_64F,
                               kSpMvAlgorithm, spmvBuffer.data()),
                  "JT*b SpMV");
    endEventSpan(stageSpan);

    if (backend == DeviceNormalSolverBackend::Cudss) {
      stageSpan = beginEventSpan(&profile->diagonalExtraction);
      gatherDiagonalKernel<<<kernelGridSize(jacobianColumns), kKernelBlockSize,
                             0, stream>>>(
          normalEquations.values().data(), hDiagonalOffsets.data(),
          jacobianColumns, undampedDiagonal.data());
      checkRuntimeStatus(cudaGetLastError(), "undamped H diagonal gather launch");
      endEventSpan(stageSpan);
    } else {
      stageSpan = beginEventSpan(&profile->diagonalExtraction);
      columnSquaredNormsKernel<<<kernelGridSize(jacobianColumns),
                                 kKernelBlockSize, 0, stream>>>(
          jtRowPointers.data(), jtValues.data(), jacobianColumns,
          undampedDiagonal.data());
      checkRuntimeStatus(cudaGetLastError(), "undamped diagonal column-norm launch");
      endEventSpan(stageSpan);
      const double priorBuildTime = pcgSolver->preconditionerBuildSeconds();
      pcgSolver->buildPreconditioner(jtValues, stream);
      if (collectProfile) {
        profile->pcgPreconditionerBuild +=
            pcgSolver->preconditionerBuildSeconds() - priorBuildTime;
      }
    }

    stageSpan = beginEventSpan(&profile->oldModelError);
    oldErrorTermsKernel<<<kernelGridSize(jacobianRows), kKernelBlockSize, 0,
                          stream>>>(b.data(), jacobianRows,
                                    squaredTerms.data());
    checkRuntimeStatus(cudaGetLastError(), "old model-error terms launch");
    size_t reductionBytes = cubReductionBuffer.size();
    checkRuntimeStatus(cub::DeviceReduce::Sum(cubReductionBuffer.data(), reductionBytes,
                                     squaredTerms.data(), oldError.data(),
                                     jacobianRows, stream),
              "old model-error reduction");
    endEventSpan(stageSpan);
    formed = true;
  } catch (...) {
    synchronizeNoThrow();
    throw;
  }
}

void DeviceSparseJacobianNormalEquations::Impl::prepare(
    bool diagonalDamping, double minDiagonal, double maxDiagonal,
    cudaStream_t suppliedStream) {
  validateStream(suppliedStream);
  validatePointers();
  if (!std::isfinite(minDiagonal) || !std::isfinite(maxDiagonal) ||
      minDiagonal < 0.0 || minDiagonal > maxDiagonal) {
    throw std::invalid_argument(
        "DeviceSparseJacobianNormalEquations damping limits must be finite, "
        "nonnegative, and ordered");
  }
  if (!formed) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations damping requires a formed "
        "undamped system");
  }

  dampingPrepared = false;
  attemptReady = false;
  try {
    const size_t dampingSpan = beginEventSpan(&profile->dampingPreparation);
    prepareDampingKernel<<<kernelGridSize(jacobianColumns), kKernelBlockSize, 0,
                           stream>>>(undampedDiagonal.data(), jacobianColumns,
                                     diagonalDamping, minDiagonal, maxDiagonal,
                                     dampingDiagonal.data());
    checkRuntimeStatus(cudaGetLastError(), "damping diagonal preparation launch");
    endEventSpan(dampingSpan);
    dampingPrepared = true;
  } catch (...) {
    synchronizeNoThrow();
    throw;
  }
}

void DeviceSparseJacobianNormalEquations::Impl::applyExplicitDamping(
    double lambda, cudaStream_t suppliedStream) {
  validateStream(suppliedStream);
  validatePointers();
  if (backend != DeviceNormalSolverBackend::Cudss) {
    throw std::logic_error(
        "explicit damping requires the materialized cuDSS system");
  }
  if (!std::isfinite(lambda) || lambda < 0.0) {
    throw std::invalid_argument(
        "explicit damping lambda must be finite and nonnegative");
  }
  if (!formed || !dampingPrepared) {
    throw std::logic_error(
        "explicit damping requires a formed system and prepared damping");
  }
  const size_t stageSpan = beginEventSpan(&profile->dampingApplication);
  applyDampingKernel<<<kernelGridSize(jacobianColumns), kKernelBlockSize, 0,
                       stream>>>(
      normalEquations.values().data(), hDiagonalOffsets.data(),
      undampedDiagonal.data(), dampingDiagonal.data(), jacobianColumns,
      lambda);
  checkRuntimeStatus(cudaGetLastError(), "damped H diagonal write launch");
  endEventSpan(stageSpan);
  attemptReady = false;
}

void DeviceSparseJacobianNormalEquations::Impl::evaluateSolvedDelta(
    cudaStream_t suppliedStream, double* packed, const double* savedOldError) {
  validateStream(suppliedStream);
  validatePointers();
  const size_t newErrorSpan = beginEventSpan(&profile->newModelError);
  checkCusparse(cusparseSpMV(handle, kNoTranspose, &kAlpha, jDescriptor,
                             deltaDescriptor, &kBeta, jDeltaDescriptor,
                             CUDA_R_64F, kSpMvAlgorithm, spmvBuffer.data()),
                "J*delta SpMV");
  // A direct batch stores [delta, old error, new error] for each active graph.
  // Cover all delta entries even when the Jacobian has fewer rows than columns.
  const int work =
      packed ? std::max(jacobianRows, jacobianColumns) : jacobianRows;
  newErrorTermsKernel<<<kernelGridSize(work), kKernelBlockSize, 0, stream>>>(
      jDelta.data(), b.data(), jacobianRows, squaredTerms.data(), delta.data(),
      jacobianColumns, savedOldError, packed);
  checkRuntimeStatus(cudaGetLastError(), "new model-error terms launch");
  size_t reductionBytes = cubReductionBuffer.size();
  double* trialError = packed ? packed + jacobianColumns + 1 : newError.data();
  checkRuntimeStatus(cub::DeviceReduce::Sum(cubReductionBuffer.data(),
                                            reductionBytes, squaredTerms.data(),
                                            trialError, jacobianRows, stream),
                     "new model-error reduction");
  endEventSpan(newErrorSpan);
  attemptReady = !packed;
}

DeviceSparseJacobianAttemptResult
DeviceSparseJacobianNormalEquations::Impl::downloadAttempt(
    cudaStream_t suppliedStream) {
  validateStream(suppliedStream);
  validatePointers();
  if (!attemptReady) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations has no successful attempt to "
        "download");
  }

  try {
    const size_t attemptDownloadSpan = beginEventSpan(&profile->attemptD2h);
    checkRuntimeStatus(
        cudaMemcpyAsync(downloadedDelta.data(), delta.data(),
                        sizeof(double) * static_cast<size_t>(jacobianColumns),
                        cudaMemcpyDeviceToHost, stream),
        "attempt delta download");
    checkRuntimeStatus(cudaMemcpyAsync(downloadedErrors.data(), oldError.data(),
                              sizeof(double), cudaMemcpyDeviceToHost, stream),
              "old model-error download");
    checkRuntimeStatus(cudaMemcpyAsync(downloadedErrors.data() + 1, newError.data(),
                              sizeof(double), cudaMemcpyDeviceToHost, stream),
              "new model-error download");
    profile->attemptD2hBytes +=
        sizeof(double) * (static_cast<size_t>(jacobianColumns) + 2);
    endEventSpan(attemptDownloadSpan);
    checkRuntimeStatus(cudaStreamSynchronize(stream),
              "attempt result download synchronization");
    if (collectProfile) harvestPendingEvents();
  } catch (...) {
    // Keep all pinned destinations alive until any successful copy completes.
    synchronizeNoThrow();
    throw;
  }

  return makeAttemptResult(downloadedDelta.data(), jacobianColumns,
                           downloadedErrors.data(),
                           collectProfile ? profile : nullptr);
}

DeviceSparseJacobianNormalEquations::DeviceSparseJacobianNormalEquations() =
    default;

DeviceSparseJacobianNormalEquations::~DeviceSparseJacobianNormalEquations() =
    default;

DeviceSparseJacobianNormalEquations::DeviceSparseJacobianNormalEquations(
    DeviceSparseJacobianNormalEquations&&) noexcept = default;

DeviceSparseJacobianNormalEquations&
DeviceSparseJacobianNormalEquations::operator=(
    DeviceSparseJacobianNormalEquations&&) noexcept = default;

DeviceSparseJacobianCapability
DeviceSparseJacobianNormalEquations::preflightCapability() {
  return preflightCapability(DeviceNormalSolverBackend::Cudss);
}

DeviceSparseJacobianCapability
DeviceSparseJacobianNormalEquations::preflightCapability(
    DeviceNormalSolverBackend backend) {
  if (backend == DeviceNormalSolverBackend::Pcg) {
    return {true,
            "matrix-free PCG requires only cuSPARSE SpMV and csr2csc"};
  }
#if GTSAM_CUSPARSE_HAS_SPGEMM_REUSE
  return {true, "configured cuSPARSE provides persistent SpGEMMreuse support"};
#else
  return {false,
          "configured cuSPARSE headers and library do not expose "
          "cusparseSpGEMMreuse_workEstimation"};
#endif
}

void DeviceSparseJacobianNormalEquations::initialize(
    const SparseJacobianPlan& plan, cudaStream_t stream, bool collectProfile,
    const DeviceNormalSolverOptions& solverOptions) {
  initializeImpl(plan, stream, collectProfile, solverOptions, nullptr, false);
}

void DeviceSparseJacobianNormalEquations::initializeBatch(
    const SparseJacobianPlan& plan, cudaStream_t stream, bool collectProfile,
    const DeviceNormalSolverOptions& solverOptions,
    const DeviceSparseJacobianNormalEquations* patternSource) {
  if (patternSource &&
      (!patternSource->impl_ || patternSource->impl_->pattern->gather.empty() ||
       patternSource->impl_->jacobianStructuralFingerprint !=
           plan.structuralFingerprint() ||
       solverOptions.backend != DeviceNormalSolverBackend::Pcg))
    throw std::invalid_argument(
        "batch PCG requires the shared Jacobian layout");
  initializeImpl(plan, stream, collectProfile, solverOptions, patternSource,
                 true);
}

void DeviceSparseJacobianNormalEquations::initializeImpl(
    const SparseJacobianPlan& plan, cudaStream_t stream, bool collectProfile,
    const DeviceNormalSolverOptions& solverOptions,
    const DeviceSparseJacobianNormalEquations* patternSource, bool batch) {
  // validate the host plan before capability checks or any CUDA call.
  validatePositivePlan(plan);
  const DeviceSparseJacobianCapability capability =
      preflightCapability(solverOptions.backend);
  if (!capability.supported) {
    throw std::runtime_error(capability.detail);
  }

  std::chrono::steady_clock::time_point initializeStart;
  if (collectProfile) initializeStart = std::chrono::steady_clock::now();
  const Impl* source = patternSource ? patternSource->impl_.get() : nullptr;
  auto replacement = std::make_unique<Impl>(stream, collectProfile, source);
  replacement->backend = solverOptions.backend;
  replacement->solverOptions = solverOptions;
  replacement->setup(
      plan, batch && solverOptions.backend == DeviceNormalSolverBackend::Pcg,
      source);
  if (batch && !source &&
      solverOptions.backend == DeviceNormalSolverBackend::Pcg)
    GTSAM_CUDA_CHECK(cudaStreamSynchronize(stream));
  if (collectProfile) {
    replacement->profile->initializeWall +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      initializeStart)
            .count();
  }
  impl_ = std::move(replacement);
}

void DeviceSparseJacobianNormalEquations::uploadNumerics(
    const HostSparseJacobian& host, cudaStream_t stream) {
  if (!impl_) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations is not initialized");
  }
  impl_->upload(host, stream);
}

void DeviceSparseJacobianNormalEquations::formUndampedSystem(
    cudaStream_t stream) {
  if (!impl_) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations is not initialized");
  }
  impl_->form(stream);
}

void DeviceSparseJacobianNormalEquations::prepareDamping(bool diagonalDamping,
                                                         double minDiagonal,
                                                         double maxDiagonal,
                                                         cudaStream_t stream) {
  if (!impl_) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations is not initialized");
  }
  impl_->prepare(diagonalDamping, minDiagonal, maxDiagonal, stream);
}

void DeviceSparseJacobianNormalEquations::setLaneProfile(
    DeviceSparseJacobianProfile& profile) {
  impl_->profile = &profile;
}

void DeviceSparseJacobianNormalEquations::saveLinearization(
    DeviceDirectLmSlot& slot) {
  auto& p = *impl_;
  if (!p.dampingPrepared)
    throw std::logic_error("batch slot requires a prepared linearization");
  if (!slot.system.rows()) slot.system.sharePattern(p.normalEquations);
  slot.system.values().copyFrom(p.normalEquations.values(), p.stream);
  slot.system.rhs().copyFrom(p.normalEquations.rhs(), p.stream);
  slot.jacobian.copyFrom(p.jValues, p.stream);
  slot.residual.copyFrom(p.b, p.stream);
  slot.oldError.copyFrom(p.oldError, p.stream);
  slot.undampedDiagonal.copyFrom(p.undampedDiagonal, p.stream);
  slot.dampingDiagonal.copyFrom(p.dampingDiagonal, p.stream);
}

void DeviceSparseJacobianNormalEquations::Impl::prepareBatchAssembly(
    const SparseJacobianPlan& plan) {
  std::vector<std::vector<ColumnSpan>> columns(plan.columns());
  for (const auto& factor : plan.factors()) {
    if (!factor.rowCount) continue;
    const int first = plan.rowPointers()[factor.rowBegin];
    for (const auto& block : factor.blocks) {
      for (int k = 0; k < block.width; ++k)
        columns[block.globalColumnBegin + k].push_back(
            {factor.rowBegin, factor.rowCount,
             first + block.valueOffsetWithinRow + k, factor.nonzerosPerRow});
    }
  }
  std::vector<int> offsets{0};
  std::vector<ColumnSpan> spans;
  for (const auto& column : columns) {
    spans.insert(spans.end(), column.begin(), column.end());
    offsets.push_back(static_cast<int>(spans.size()));
  }
  try {
    const auto span = beginEventSpan(&profile->patternH2d);
    spanOffsets.upload(offsets, stream);
    columnSpans.upload(spans, stream);
    profile->patternH2dBytes +=
        sizeof(int) * offsets.size() + sizeof(ColumnSpan) * spans.size();
    endEventSpan(span);
    checkRuntimeStatus(cudaStreamSynchronize(stream),
                       "batch column spans upload");
  } catch (...) {
    synchronizeNoThrow();
    throw;
  }
}

void DeviceSparseJacobianNormalEquations::assembleBatch(
    const std::vector<DirectLmLinearization>& fresh,
    const LMDampingParams& damping) {
  if (fresh.empty()) return;
  auto& p = *impl_;
  if (!p.solverOptions.groupAssembly)
    throw std::logic_error(
        "batched assembly requires a grouped cuDSS producer");
  if (!std::isfinite(damping.minDiagonal) ||
      !std::isfinite(damping.maxDiagonal) || damping.minDiagonal < 0 ||
      damping.minDiagonal > damping.maxDiagonal)
    throw std::invalid_argument(
        "batch damping limits must be finite, nonnegative, and ordered");
  if (fresh.size() > p.assemblyLanes.size()) {
    p.hostAssemblyLanes.resize(fresh.size());
    p.assemblyLanes.resize(fresh.size());
  }
  try {
    for (size_t i = 0; i < fresh.size(); ++i) {
      const auto& [host, slot, profile] = fresh[i];
      p.validateHost(host);
      if (!slot.system.rows()) {
        slot.system.sharePattern(p.normalEquations);
        slot.jacobian.resize(p.jacobianNonzeros);
        slot.residual.resize(p.jacobianRows);
        slot.oldError.resize(1);
        slot.undampedDiagonal.resize(p.jacobianColumns);
        slot.dampingDiagonal.resize(p.jacobianColumns);
      }
      p.uploadInto(host, slot.jacobian, slot.residual, profile);
      p.hostAssemblyLanes.data()[i] = {
          slot.jacobian.data(),         slot.residual.data(),
          slot.system.values().data(),  slot.system.rhs().data(),
          slot.undampedDiagonal.data(), slot.dampingDiagonal.data(),
          slot.oldError.data()};
      if (p.collectProfile) p.freshProfiles.push_back(&profile);
    }
    p.batchAssemblySeconds = p.batchOldErrorSeconds = 0;
    const auto assembly = p.beginEventSpan(&p.batchAssemblySeconds);
    checkRuntimeStatus(
        cudaMemcpyAsync(p.assemblyLanes.data(), p.hostAssemblyLanes.data(),
                        fresh.size() * sizeof(AssemblyLane),
                        cudaMemcpyHostToDevice, p.stream),
        "batch assembly pointers");
    const unsigned lanes =
        static_cast<unsigned>(std::min<size_t>(fresh.size(), 65535));
    const auto& system = p.normalEquations;
    const dim3 grid(kernelGridSize(system.nonzeros()), lanes);
    assembleGroupKernel<<<grid, kKernelBlockSize, 0, p.stream>>>(
        system.rowPointers().data(), system.colIndices().data(), system.rows(),
        system.nonzeros(), p.spanOffsets.data(), p.columnSpans.data(),
        p.assemblyLanes.data(), fresh.size(), damping.diagonalDamping,
        damping.minDiagonal, damping.maxDiagonal);
    checkRuntimeStatus(cudaGetLastError(), "batch normal-equation assembly");
    p.endEventSpan(assembly);
    const auto error = p.beginEventSpan(&p.batchOldErrorSeconds);
    groupOldErrorKernel<<<lanes, kKernelBlockSize, 0, p.stream>>>(
        p.assemblyLanes.data(), fresh.size(), p.jacobianRows);
    checkRuntimeStatus(cudaGetLastError(), "batch old model error");
    p.endEventSpan(error);
  } catch (...) {
    p.synchronizeNoThrow();
    throw;
  }
}

void DeviceSparseJacobianNormalEquations::dampSlot(DeviceDirectLmSlot& slot,
                                                   double lambda) {
  auto& p = *impl_;
  if (!std::isfinite(lambda) || lambda < 0)
    throw std::invalid_argument("invalid batch damping lambda");
  const auto span = p.beginEventSpan(&p.profile->dampingApplication);
  applyDampingKernel<<<kernelGridSize(p.jacobianColumns), kKernelBlockSize, 0,
                       p.stream>>>(
      slot.system.values().data(), p.hDiagonalOffsets.data(),
      slot.undampedDiagonal.data(), slot.dampingDiagonal.data(),
      p.jacobianColumns, lambda);
  checkRuntimeStatus(cudaGetLastError(), "batch damping");
  p.endEventSpan(span);
}

std::vector<DeviceSparseJacobianAttemptResult>
DeviceSparseJacobianNormalEquations::downloadDirectBatch(
    const std::vector<DirectLmDownload>& active) {
  if (active.empty()) return {};
  auto& p = *impl_;
  const size_t stride = static_cast<size_t>(p.jacobianColumns) + 2;
  if (active.size() >
      std::numeric_limits<size_t>::max() / sizeof(double) / stride)
    throw std::overflow_error("direct batch result size overflow");
  const size_t count = active.size() * stride;
  if (count > p.packedBatch.size()) {
    p.downloadedBatch.resize(count);
    p.packedBatch.resize(count);
  }
  for (size_t i = 0; i < active.size(); ++i) {
    const auto& [slot, profile] = active[i];
    p.profile = &profile;
    p.jValues.copyFrom(slot.jacobian, p.stream);
    p.b.copyFrom(slot.residual, p.stream);
    p.delta.copyFrom(slot.delta, p.stream);
    p.evaluateSolvedDelta(p.stream, p.packedBatch.data() + i * stride,
                          slot.oldError.data());
  }
  // Like the direct solve, the transfer is one shared operation. Keep its
  // timing once and charge each equal-sized result its share.
  p.batchTransferSeconds = 0.0;
  const size_t span = p.beginEventSpan(&p.batchTransferSeconds);
  checkRuntimeStatus(
      cudaMemcpyAsync(p.downloadedBatch.data(), p.packedBatch.data(),
                      count * sizeof(double), cudaMemcpyDeviceToHost, p.stream),
      "batch result download");
  p.endEventSpan(span);
  checkRuntimeStatus(cudaStreamSynchronize(p.stream),
                     "batch result download synchronization");
  if (p.collectProfile) p.harvestPendingEvents();

  for (auto* profile : p.freshProfiles) {
    profile->normalJtJ += p.batchAssemblySeconds / p.freshProfiles.size();
    profile->oldModelError += p.batchOldErrorSeconds / p.freshProfiles.size();
  }
  p.freshProfiles.clear();
  std::vector<DeviceSparseJacobianAttemptResult> results;
  results.reserve(active.size());
  for (size_t i = 0; i < active.size(); ++i) {
    auto& profile = active[i].profile;
    profile.attemptD2hBytes += stride * sizeof(double);
    profile.attemptD2h += p.batchTransferSeconds / active.size();
    const double* values = p.downloadedBatch.data() + i * stride;
    results.push_back(makeAttemptResult(values, p.jacobianColumns,
                                        values + p.jacobianColumns,
                                        p.collectProfile ? &profile : nullptr));
  }
  return results;
}

void DeviceSparseJacobianNormalEquations::applyExplicitDamping(
    double lambda, cudaStream_t stream) {
  if (!impl_) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations is not initialized");
  }
  impl_->applyExplicitDamping(lambda, stream);
}

void DeviceSparseJacobianNormalEquations::prepareOperatorSystem(
    double lambda, cudaStream_t stream) {
  if (!impl_ || impl_->backend != DeviceNormalSolverBackend::Pcg ||
      !impl_->pcgSolver) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations has no PCG operator system");
  }
  impl_->validateStream(stream);
  if (!impl_->formed || !impl_->dampingPrepared) {
    throw std::logic_error(
        "PCG operator preparation requires a formed system and damping");
  }
  impl_->pcgSolver->prepare(lambda, impl_->dampingDiagonal, stream);
  impl_->attemptReady = false;
}

const LinearOperator&
DeviceSparseJacobianNormalEquations::linearOperator() const {
  if (!impl_ || impl_->backend != DeviceNormalSolverBackend::Pcg ||
      !impl_->pcgSolver) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations has no PCG linear operator");
  }
  return impl_->pcgSolver->linearOperator();
}

const Preconditioner&
DeviceSparseJacobianNormalEquations::preconditioner() const {
  if (!impl_ || impl_->backend != DeviceNormalSolverBackend::Pcg ||
      !impl_->pcgSolver) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations has no PCG preconditioner");
  }
  return impl_->pcgSolver->preconditioner();
}

const double* DeviceSparseJacobianNormalEquations::deviceRhs() const {
  if (!impl_ || impl_->backend != DeviceNormalSolverBackend::Pcg) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations has no PCG right-hand side");
  }
  return impl_->gradient.data();
}

void DeviceSparseJacobianNormalEquations::evaluateSolvedDelta(
    cudaStream_t stream) {
  if (!impl_) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations is not initialized");
  }
  impl_->evaluateSolvedDelta(stream);
}

DeviceSparseJacobianAttemptResult
DeviceSparseJacobianNormalEquations::downloadAttemptResult(
    cudaStream_t stream) const {
  if (!impl_) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations is not initialized");
  }
  return impl_->downloadAttempt(stream);
}

const DeviceSparseJacobianProfile&
DeviceSparseJacobianNormalEquations::profile() const {
  static const DeviceSparseJacobianProfile emptyProfile;
  return impl_ ? *impl_->profile : emptyProfile;
}

bool DeviceSparseJacobianNormalEquations::hasNormalMatrix() const {
  return impl_ && impl_->backend == DeviceNormalSolverBackend::Cudss;
}

DeviceSparseSpdSystem&
DeviceSparseJacobianNormalEquations::mutableSystem() {
  if (!impl_ || impl_->backend != DeviceNormalSolverBackend::Cudss) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations has no explicit normal system");
  }
  return impl_->normalEquations;
}

DeviceArray<double>& DeviceSparseJacobianNormalEquations::deviceDelta() {
  if (!impl_) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations is not initialized");
  }
  return impl_->delta;
}

const DeviceSparseSpdSystem& DeviceSparseJacobianNormalEquations::system()
    const {
  if (!impl_) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations is not initialized");
  }
  if (impl_->backend != DeviceNormalSolverBackend::Cudss) {
    throw std::logic_error(
        "DeviceSparseJacobianNormalEquations does not materialize the normal "
        "matrix in PCG mode");
  }
  return impl_->normalEquations;
}

}  // namespace gtsam::cuda
