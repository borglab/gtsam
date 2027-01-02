/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file Fourier.h
 * @brief Fourier decomposition, see e.g.
 *        http://mathworld.wolfram.com/FourierSeries.html
 * @author Varun Agrawal, Frank Dellaert
 * @date July 4, 2020
 */

#pragma once

#include <gtsam/basis/Basis.h>

#include <cmath>
#include <stdexcept>

namespace gtsam {

/// Fourier basis
class FourierBasis : public Basis<FourierBasis> {
 public:
  using Parameters = Eigen::Matrix<double, /*Nx1*/ -1, 1>;
  using DiffMatrix = Eigen::Matrix<double, /*NxN*/ -1, -1>;

  /**
   * @brief Evaluate Real Fourier Weights of size N in interval [a, b],
   *        e.g. N=5 yields bases: 1, cos(x), sin(x), cos(2*x), sin(2*x)
   *
   * @param N The degree of the polynomial to use.
   * @param x The point at which to compute the derivaive weights.
   * @return Weights
   */
  static Weights CalculateWeights(size_t N, double x) {
    Weights b(N);
    b[0] = 1;
    for (size_t i = 1, n = 1; i < N; i++) {
      if (i % 2 == 1) {
        b[i] = cos(n * x);
      } else {
        b[i] = sin(n * x);
        n++;
      }
    }
    return b;
  }

  /**
   * @brief Evaluate Real Fourier Weights of size N, with one full period
   * mapped onto the interval [a, b], starting at phase zero at a.
   *
   * @param N The degree of the polynomial to use.
   * @param x The point at which to compute the weights.
   * @param a Lower bound of interval.
   * @param b Upper bound of interval.
   * @return Weights
   * @throws std::invalid_argument if a and b are equal.
   */
  static Weights CalculateWeights(size_t N, double x, double a, double b) {
    return CalculateWeights(N, AngularScale(a, b) * (x - a));
  }

  /**
   * Compute D = differentiation matrix.
   * Given coefficients c of a Fourier series c, D*c are the values of c'.
   *
   * N must be odd, so that every cosine has its sine: the derivative of a last,
   * unpaired cosine is not in the basis. Use DerivativeWeights for even N.
   *
   * @throws std::invalid_argument if N is even.
   */
  static DiffMatrix DifferentiationMatrix(size_t N) {
    if (N % 2 == 0) {
      throw std::invalid_argument(
          "FourierBasis::DifferentiationMatrix requires odd N");
    }
    DiffMatrix D = DiffMatrix::Zero(N, N);
    double k = 1;
    for (size_t i = 1; i < N; i += 2) {
      D(i, i + 1) = k;   // sin'(k*x) = k*cos(k*x)
      D(i + 1, i) = -k;  // cos'(k*x) = -k*sin(k*x)
      k += 1;
    }

    return D;
  }

  /**
   * @brief Get weights at a given x that calculate the derivative.
   *
   * @param N The degree of the polynomial to use.
   * @param x The point at which to compute the derivaive weights.
   * @return Weights
   */
  static Weights DerivativeWeights(size_t N, double x) {
    Weights d = Weights::Zero(N);
    for (size_t i = 1; i < N; i += 2) {
      const size_t harmonic = (i + 1) / 2;
      const double k = static_cast<double>(harmonic);
      d[i] = -k * std::sin(k * x);
      if (i + 1 < N) d[i + 1] = k * std::cos(k * x);
    }
    return d;
  }

  /**
   * @brief Get weights at a given x that calculate the derivative with respect
   * to x, with one full period mapped onto the interval [a, b].
   *
   * @param N The degree of the polynomial to use.
   * @param x The point at which to compute the derivative weights.
   * @param a Lower bound of interval.
   * @param b Upper bound of interval.
   * @return Weights
   * @throws std::invalid_argument if a and b are equal.
   */
  static Weights DerivativeWeights(size_t N, double x, double a, double b) {
    const double scale = AngularScale(a, b);
    return scale * DerivativeWeights(N, scale * (x - a));
  }

 private:
  /// Radians per unit of x when one period spans [a, b].
  static double AngularScale(double a, double b) {
    if (a == b) {
      throw std::invalid_argument(
          "FourierBasis: interval bounds must be different");
    }
    return 2.0 * std::acos(-1.0) / (b - a);
  }

};  // FourierBasis

}  // namespace gtsam
