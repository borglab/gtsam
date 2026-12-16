/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415. See LICENSE for the license information.
 * -------------------------------------------------------------------------- */

#pragma once

#include <limits>

#ifdef __CUDACC__
#define GTSAM_CHOLESKY_HOST_DEVICE __host__ __device__
#else
#define GTSAM_CHOLESKY_HOST_DEVICE
#endif

namespace gtsam::internal {

/// Shared, dimensionless pivot safeguards for Cholesky and QR elimination.
struct CholeskyCheck {
  // Empirical safeguard shared by Cholesky kernels. The ratio depends on
  // elimination order, and roundoff in singular systems with widely varying
  // weights can exceed this threshold. Passing does not establish full rank.
  // iSAM2 also checks new frontals globally when original rows are available.
  // Batch Gauss-Newton, Dogleg and LM solves also estimate the smallest
  // eigenvalue of the scaled system, which catches some of these cases
  // (internal::ScaledEigenvalueCheck).
  static constexpr double minimumNormalizedPivotSquared = 0x1p-36;

  // Local roundoff safeguard for whitened QR pivots |R(i,i)| / sqrt(D(i)).
  static constexpr double qrMinimumNormalizedPivot =
      64.0 * std::numeric_limits<double>::epsilon();

  // Squared QR safeguard for comparisons against Hessian diagonal entries D(i).
  static constexpr double qrMinimumNormalizedPivotSquared =
      qrMinimumNormalizedPivot * qrMinimumNormalizedPivot;

  /// Test a squared pivot against its diagonal at entry to this factorization.
  GTSAM_CHOLESKY_HOST_DEVICE static bool acceptSquared(
      double pivotSquared, double referenceDiagonal,
      double tolerance = minimumNormalizedPivotSquared) {
    return positiveFinite(referenceDiagonal) && positiveFinite(pivotSquared) &&
           pivotSquared >= tolerance * referenceDiagonal;
  }

  /// Test a positive Cholesky diagonal without overflowing when squaring it.
  GTSAM_CHOLESKY_HOST_DEVICE static bool accept(
      double pivot, double referenceDiagonal,
      double tolerance = minimumNormalizedPivotSquared) {
    if (!positiveFinite(pivot) || !positiveFinite(referenceDiagonal))
      return false;
    // Division before multiplication also handles very small valid systems.
    return (pivot / referenceDiagonal) * pivot >= tolerance;
  }

 private:
  GTSAM_CHOLESKY_HOST_DEVICE static bool positiveFinite(double value) {
    return value > 0.0 && value <= std::numeric_limits<double>::max();
  }
};

}  // namespace gtsam::internal

#undef GTSAM_CHOLESKY_HOST_DEVICE
