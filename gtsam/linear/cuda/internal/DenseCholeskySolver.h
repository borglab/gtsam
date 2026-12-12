/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    DenseCholeskySolver.h
 * @brief   Persistent cuSOLVER DN Cholesky backend for dense SPD systems
 * @author  Ruogu Li
 * @author  Frank Dellaert
 * @date    Aug 18, 2026
 */

#pragma once

#include <gtsam/base/cuda/DeviceArray.h>
#include <gtsam/linear/cuda/LinearSolver.h>

#include <memory>

namespace gtsam::cuda {

/**
 * Dense Cholesky backend: cuSOLVER DN potrf then potrs, on the lower triangle
 * of a column-major matrix with one right-hand side.
 *
 * The reason this is a class rather than two free calls is state that is
 * expensive to build and cheap to keep. A cusolverDnHandle_t is expensive to
 * create, and the factorization workspace is a device allocation whose size
 * depends only on the dimension. Both are created once and reused across the
 * many solves a Levenberg-Marquardt run performs, so a repeated solve at fixed
 * dimension does no allocation at all.
 *
 * There is no symbolic phase to speak of: dense Cholesky has no fill-in to
 * predict and no ordering to choose. analyze() therefore only binds the stream
 * and records a dimension, and exists so that this backend presents the same
 * analyze/solve lifecycle as the sparse ones and LinearSolverSession can select
 * between them uniformly. The workspace is sized in solveInPlace() from what
 * cuSOLVER asks for, so analyze() may be skipped.
 *
 * Dense storage costs O(n²) memory and O(n³) work, so this is for small systems
 * and as the straightforward reference the sparse backends are checked against;
 * anything of graph size belongs on CudssSpdSolver or PcgSolver.
 *
 * Both solve entry points detect a matrix that is not positive definite through
 * cuSOLVER's device info value and throw. That check reads the value back to the
 * host, so each factorization synchronizes the stream once.
 */
class DenseCholeskySolver {
 public:
  /// Creates the cuSOLVER handle; allocates no workspace yet.
  DenseCholeskySolver();
  ~DenseCholeskySolver();

  DenseCholeskySolver(const DenseCholeskySolver&) = delete;
  DenseCholeskySolver& operator=(const DenseCholeskySolver&) = delete;
  DenseCholeskySolver(DenseCholeskySolver&&) noexcept;
  DenseCholeskySolver& operator=(DenseCholeskySolver&&) noexcept;

  /**
   * Bind the cuSOLVER handle and record the dimension for subsequent solves.
   * @param maximumDimension Nonnegative scalar dimension to record.
   * @param stream CUDA stream to bind to the handle.
   */
  void analyze(int maximumDimension, cudaStream_t stream = nullptr);

  /**
   * Factor a dense SPD matrix and solve for one right-hand side.
   * @param[in,out] system Column-major device matrix and RHS. The lower
   *   triangle receives the factor and the RHS receives the solution. An
   *   optional reference diagonal supplies the original scale for pivot checks.
   * @param stream CUDA stream on which the inputs are ready and the solve runs.
   * @param[in,out] stats Optional accumulator for factorization and solve counts
   *   and elapsed times.
   * @throws std::invalid_argument for an empty or malformed view.
   * @throws gtsam::CholeskyFailed if the factorization or pivot check fails
   *   on a non-positive or numerically weak pivot.
   */
  void solveInPlace(DenseSpdSystemView system,
                    cudaStream_t stream = nullptr,
                    LinearSolveStats* stats = nullptr);

  /**
   * Solve in place and copy the resulting vector to a separate device array.
   * @param[in,out] system Dense SPD matrix and RHS, overwritten as in solveInPlace().
   * @param[out] solution Device array resized to the matrix dimension.
   * @param stream CUDA stream used for the solve and the queued output copy.
   * @param[in,out] stats Optional accumulator for solveInPlace() statistics.
   */
  void solve(DenseSpdSystemView system,
             DeviceArray<double>* solution,
             cudaStream_t stream = nullptr,
             LinearSolveStats* stats = nullptr);

  /**
   * Factor and solve a uniform batch with one RHS per matrix.
   * @param[in,out] systems Nonempty list of distinct device systems with a
   *   common dimension and leading dimension. Each lower triangle receives its
   *   factor and each RHS receives its solution, as in solveInPlace().
   * @param stream CUDA stream on which all inputs are ready and the batch runs.
   * @param[in,out] stats Optional accumulator. A successful batch contributes
   *   one factorization and one solve, regardless of the number of systems.
   */
  void solveBatch(const std::vector<DenseSpdSystemView>& systems,
                  cudaStream_t stream, LinearSolveStats* stats);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace gtsam::cuda
