/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    SO2.h
 * @brief   Functions shared by the exponential maps of SE(2) and Sim(2)
 * @author  Frank Dellaert, Eaindray Iscoding
 * @date    January 2027
 */

#pragma once

#include <gtsam/base/Matrix.h>

#include <cmath>
#include <complex>

namespace gtsam {

/**
 * The matrices x * I + y * J, with J = [0 -1; 1 0], commute and multiply like
 * the complex numbers x + i * y. This reduces the exponential maps of SE(2) and
 * Sim(2) and their Jacobians to two complex functions, see doc/Jacobians.md.
 */
namespace so2 {

using Complex = std::complex<double>;

/// The matrix x * I + y * J for z = x + i * y.
inline Matrix2 toMatrix(const Complex& z) {
  Matrix2 M;  // GCC compiles this to faster code than Matrix2{{...}, {...}}
  M << z.real(), -z.imag(), z.imag(), z.real();
  return M;
}

/// phi1(z) = (exp(z) - 1) / z and phi2(z) = (exp(z) - 1 - z) / z^2.
struct Coefficients {
  Complex phi1, phi2;
};

/// Coefficients for any z, used by Similarity2 with z = lambda + i * theta.
inline Coefficients coefficients(const Complex& z) {
  Complex phi2;
  if (std::norm(z) > 1e-2) {
    phi2 = (std::exp(z) - 1.0 - z) / (z * z);
  } else {
    // Near zero the quotient amplifies roundoff: sum the series up to z^8/10!.
    phi2 = 1.0;
    for (int k = 10; k > 2; --k) phi2 = 1.0 + phi2 * z / static_cast<double>(k);
    phi2 *= 0.5;
  }
  return {1.0 + z * phi2, phi2};
}

/// Evaluate a[0] + a[1] * x + ... + a[6] * x^6, in pairs for speed.
inline double polynomial(const double (&a)[7], double x) {
  const double x2 = x * x, x4 = x2 * x2;
  return (a[0] + a[1] * x) + x2 * (a[2] + a[3] * x) +
         x4 * (a[4] + a[5] * x + x2 * a[6]);
}

/**
 * Coefficients for z = i * theta, used by Pose2. The cosine and sine of theta
 * are arguments because the rotation already has them.
 */
inline Coefficients coefficients(double theta, double cosTheta,
                                 double sinTheta) {
  const double theta2 = theta * theta;
  double real, imag;  // parts of phi2
  if (theta2 > 0.25) {
    real = (1.0 - cosTheta) / theta2;
    imag = (theta - sinTheta) / theta2;
  } else {
    // Series 1/2! - theta2/4! + ... and theta * (1/3! - theta2/5! + ...)
    static constexpr double a[] = {
        1.0 / 2,       -1.0 / 24,        1.0 / 720,        -1.0 / 40320,
        1.0 / 3628800, -1.0 / 479001600, 1.0 / 87178291200};
    static constexpr double b[] = {
        1.0 / 6,        -1.0 / 120,        1.0 / 5040,         -1.0 / 362880,
        1.0 / 39916800, -1.0 / 6227020800, 1.0 / 1307674368000};
    real = polynomial(a, theta2);
    imag = theta * polynomial(b, theta2);
  }
  return {{1.0 - theta * imag, theta * real}, {real, imag}};
}

/**
 * The inverse coefficients 1 / phi1 and -phi2 / phi1 for z = i * theta, used by
 * Pose2 for the logarithm and the inverse Jacobian.
 */
inline Coefficients inverseCoefficients(double theta, double cosTheta,
                                        double sinTheta) {
  const double theta2 = theta * theta, half = 0.5 * theta;
  double D;  // (1 - half * cot(half)) / theta2, as in so3::DexpFunctor
  if (theta2 > 0.25) {
    // Two formulas for cot(half), to avoid cancellation in 1 +/- cosTheta.
    const double cotHalf = cosTheta > 0.0 ? (1.0 + cosTheta) / sinTheta
                                          : sinTheta / (1.0 - cosTheta);
    D = (1.0 - half * cotHalf) / theta2;
  } else {
    static constexpr double d[] = {1.0 / 12,         1.0 / 720,
                                   1.0 / 30240,      1.0 / 1209600,
                                   1.0 / 47900160,   691.0 / 1307674368000,
                                   1.0 / 74724249600};
    D = polynomial(d, theta2);
  }
  return {{1.0 - theta2 * D, -half}, {-0.5, theta * D}};
}

}  // namespace so2
}  // namespace gtsam
