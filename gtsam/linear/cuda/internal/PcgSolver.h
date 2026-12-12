/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    PcgSolver.h
 * @brief   Device-resident preconditioned conjugate gradient (PCG) recurrence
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
 * Preconditioned conjugate gradient (PCG) run entirely on the device.
 *
 * Solves Hx = b for symmetric positive definite H without ever seeing H: the
 * matrix arrives only as a LinearOperator computing Hp, and the preconditioner
 * only as a Preconditioner computing M⁻¹r, both supplied by the frontend. This
 * class owns the recurrence, its device vectors and scalars, and the warm-start
 * state; see PcgSolver.cu for the algorithm and the reasons it differs from the
 * textbook form.
 *
 * All work is issued on the caller's stream. The only synchronization is at a
 * convergence check, and solve() synchronizes once before returning so that
 * stats() is current. Call initialize() once per dimension, then solve()
 * repeatedly.
 */
class PcgSolver {
 public:
  /// Constructs an uninitialized solver that allocates nothing.
  PcgSolver();
  /// Release the recurrence workspace and profiling events.
  ~PcgSolver();

  /// Copy construction is disabled because the workspace has a single owner.
  PcgSolver(const PcgSolver&) = delete;
  /// Copy assignment is disabled for the same ownership reason.
  PcgSolver& operator=(const PcgSolver&) = delete;
  /// Transfer the workspace, warm start validity and statistics.
  PcgSolver(PcgSolver&&) noexcept;
  /// Replace this solver with the moved solver state.
  PcgSolver& operator=(PcgSolver&&) noexcept;

  /**
   * Allocates the workspace for a fixed system dimension and fixes the
   * convergence and warm-start policy for every later solve().
   *
   * @param dimension Positive scalar dimension of the linear system.
   * @param options Iteration limit, relative tolerance, convergence-check
   *   interval and warm-start policy. Initialization clears the warm start.
   * @param stream CUDA stream used to initialize the device workspace.
   * @param collectProfile Record device time for convergence-check transfers.
   */
  void initialize(int dimension, const PcgOptions& options,
                  cudaStream_t stream = nullptr,
                  bool collectProfile = false);

  /**
   * Solves for x in place, starting from the previous solution when warm
   * starting is enabled and still valid, and from zero otherwise.
   *
   * @param linearOperator Device operation computing H times a vector.
   * @param preconditioner Device operation applying the approximate inverse.
   * @param rhs Device RHS vector of the initialized dimension.
   * @param[in,out] solution Device vector of that same dimension. A warm start
   *   uses its current contents. On return it holds the best iterate, including
   *   when stats() reports breakdown or the iteration limit.
   * @param stream CUDA stream ordered after initialization and input production.
   * @throws std::logic_error if initialize() has not run.
   * @throws std::invalid_argument for a null RHS or output, or if the output,
   *   operator or preconditioner dimensions disagree with initialization.
   */
  void solve(const LinearOperator& linearOperator,
             const Preconditioner& preconditioner, const double* rhs,
             DeviceArray<double>* solution,
             cudaStream_t stream = nullptr);

  /// Returns cumulative counts and timings, plus the last solve's outcome.
  const LinearSolveStats& stats() const;
  /// Forces the next solve() to cold start, after the numerics of H change.
  void invalidateWarmStart();
  /// Begin another system of the initialized dimension. Reuse the workspace
  /// and options, clear the warm start and reset all counts and timings.
  void startIndependentSystem();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace gtsam::cuda
