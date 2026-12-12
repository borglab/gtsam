/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    CudssSpdSolver.h
 * @brief   Reusable cuDSS analysis, factorization, and solve for one pattern
 * @author  Ruogu Li
 * @author  Frank Dellaert
 * @date    Jun 17, 2026
 */

#pragma once

#include <gtsam/base/cuda/DeviceArray.h>
#include <gtsam/linear/cuda/LinearSolver.h>
#include <gtsam/linear/cuda/DeviceSparseSpdSystem.h>

#include <memory>
#include <vector>

namespace gtsam::cuda {

/// Reusable cuDSS analysis, factorization, and solve state for one CSR pattern.
class CudssSpdSolver {
 public:
  CudssSpdSolver();
  ~CudssSpdSolver();

  CudssSpdSolver(const CudssSpdSolver&) = delete;
  CudssSpdSolver& operator=(const CudssSpdSolver&) = delete;
  CudssSpdSolver(CudssSpdSolver&&) noexcept;
  CudssSpdSolver& operator=(CudssSpdSolver&&) noexcept;

  /**
   * Analyze a sparse pattern with cuDSS automatic ordering.
   * @param system Upper-triangular, zero-based SPD CSR matrix and one device RHS.
   * @param[out] solution Device output resized to the scalar row count. Keep
   *   its allocation and the system allocations in place for subsequent solves.
   * @param stream CUDA stream on which the input is ready and analysis runs.
   */
  void analyze(const DeviceSparseSpdSystem& system,
               DeviceArray<double>* solution,
               cudaStream_t stream = nullptr);
  /**
   * Analyze a sparse pattern with a user ordering.
   * @param system Upper-triangular, zero-based SPD CSR matrix and one device RHS.
   * @param[out] solution Device output resized and bound as in analyze().
   * @param scalarPermutation Original scalar indices in elimination order,
   *   containing every index from zero through system.rows() - 1 exactly once.
   * @param stream CUDA stream on which the input is ready and analysis runs.
   */
  void analyze(const DeviceSparseSpdSystem& system,
               DeviceArray<double>* solution,
               const std::vector<int>& scalarPermutation,
               cudaStream_t stream = nullptr);
  /**
   * Numerically factor and solve the analyzed SPD system.
   *
   * @param system Analyzed CSR and RHS allocations, with updated values.
   * @param[out] solution Same device allocation bound by analyze().
   * @param stream Stream on which inputs are ready and the solution is queued.
   * @throws std::runtime_error if cuDSS reports a non-positive minor.
   */
  void solve(const DeviceSparseSpdSystem& system,
             DeviceArray<double>* solution, cudaStream_t stream = nullptr);

  /**
   * Factor and solve independent systems using one uniform cuDSS batch.
   * @param systems Nonempty list of device systems with identical CSR row
   *   offsets, column indices and scalar ordering. Each supplies one RHS.
   * @param[out] solutions One distinct device output per system, in input
   *   order. Each is resized to the scalar row count.
   * @param scalarPermutation Pass an empty vector for cuDSS ordering, a full
   *   scalar permutation for user ordering, or nullptr to reuse the preceding
   *   batch analysis with its ordering and capacity.
   * @param stream Stream on which inputs are ready and all copies and solves
   *   are ordered. Keep device buffers alive until the stream completes.
   * @param batchCapacity Number of systems reserved by the analysis. Zero uses
   *   systems.size(). A smaller active group masks the unused positions.
   */
  void solveBatch(const std::vector<const DeviceSparseSpdSystem*>& systems,
                  const std::vector<DeviceArray<double>*>& solutions,
                  const std::vector<int>* scalarPermutation,
                  cudaStream_t stream, size_t batchCapacity);

  /// Returns cumulative analysis, factorization, solve, and boundary timings.
  const LinearSolveStats& stats() const;
  /// Returns the scalar permutation retained by cuDSS analysis.
  const std::vector<int>& appliedPermutation() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace gtsam::cuda
