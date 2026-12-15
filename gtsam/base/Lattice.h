/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   Lattice.h
 *  @brief  General lattice basis reduction (LLL, KZ, MLAMBDA) and
 *          Schnorr-Euchner closest-point / K-closest / shortest-vector search.
 *  @date   December 12, 2026
 *
 *  The row-generator convention and closest-point decoder follow
 *  E. Agrell, T. Eriksson, A. Vardy and K. Zeger, "Closest Point Search in
 *  Lattices," IEEE Trans. Information Theory 48, 2201-2214 (2002).
 *  https://doi.org/10.1109/TIT.2002.800499
 *
 *  MLAMBDA and integer ambiguity resolution
 *  - X.-W. Chang, X. Yang and T. Zhou, "MLAMBDA: a modified LAMBDA method for
 *    integer least-squares estimation," J. Geodesy 79, 552-565 (2005).
 *    Algorithms 3.1 and 3.2. https://doi.org/10.1007/s00190-005-0004-x
 *  - M. Al Borno, X.-W. Chang and X. H. Xie, "On 'decorrelation' in solving
 *    integer least-squares problems for ambiguity determination," Survey
 *    Review 46, 37-49 (2014). Algorithm 3 motivates the column updates.
 *    https://doi.org/10.1179/1752270612Y.0000000029
 *  - P. J. G. Teunissen, "The least-squares ambiguity decorrelation
 *    adjustment: a method for fast GPS integer ambiguity estimation,"
 *    J. Geodesy 70, 65-82 (1995). https://doi.org/10.1007/BF00863419
 *
 *  Enumeration and basis reduction
 *  - C. P. Schnorr and M. Euchner, "Lattice basis reduction: Improved
 *    practical algorithms and solving subset sum problems," Mathematical
 *    Programming 66, 181-199 (1994). https://doi.org/10.1007/BF01581144
 *  - A. K. Lenstra, H. W. Lenstra Jr. and L. Lovász, "Factoring polynomials
 *    with rational coefficients," Math. Ann. 261, 515-534 (1982).
 *    https://doi.org/10.1007/BF01457454
 *  - A. Korkine and G. Zolotareff, "Sur les formes quadratiques,"
 *    Math. Ann. 6, 366-389 (1873). https://doi.org/10.1007/BF01442795
 **/
#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/Vector.h>
#include <gtsam/dllexport.h>

#include <cstddef>
#include <string>

namespace gtsam {

/**
 * Basis reduction strategy applied when preprocessing a lattice generator
 * matrix prior to Schnorr-Euchner search (Agrell et al., 2002, Section IV).
 */
enum class LatticeReduction {
  None,    ///< No integer basis reduction (W = I).
  LLL,     ///< Lenstra-Lenstra-Lovasz polynomial-time reduction.
  KZ,      ///< Korkine-Zolotareff exact recursive shortest-vector reduction.
  MLAMBDA  ///< Modified LAMBDA with greedy swaps and lazy Gauss steps.
};

/**
 * Result of a single closest-point or shortest-vector lattice query.
 */
struct GTSAM_EXPORT LatticePoint {
  Vector coordinates;      ///< Integer coordinates u in Z^n (original basis G).
  Vector point;            ///< Lattice point G^T * u in R^m.
  double squaredDistance = 0.0;  ///< Squared Euclidean distance ||x - G^T u||^2.

  /// Print the lattice point.
  void print(const std::string& s = "") const;

  /// Check equality up to a tolerance.
  bool equals(const LatticePoint& other, double tol = 1e-9) const;
};

template <>
struct traits<LatticePoint> : public Testable<LatticePoint> {};

/**
 * Result of a K-closest lattice point search, sorted by ascending squared
 * distance.
 */
struct GTSAM_EXPORT KClosestPointsResult {
  Matrix coordinates;       ///< (K x n) integer coordinate vectors in basis G.
  Matrix points;            ///< (K x m) lattice points G^T * u in R^m.
  Vector squaredDistances;  ///< (K) squared Euclidean distances ||x - G^T u||^2.
  Vector weights;           ///< (K) normalized Gaussian weights ~ exp(-0.5*d^2).

  /// Number of returned lattice candidates K.
  size_t size() const { return static_cast<size_t>(squaredDistances.size()); }

  /// Print the K-closest result.
  void print(const std::string& s = "") const;

  /// Check equality up to a tolerance.
  bool equals(const KClosestPointsResult& other, double tol = 1e-9) const;
};

template <>
struct traits<KClosestPointsResult> : public Testable<KClosestPointsResult> {};

/**
 * General n-dimensional lattice in R^m (n <= m) with LLL / KZ / MLAMBDA reduction
 * and Schnorr-Euchner closest-point, K-closest, and shortest-vector search.
 *
 * Following Agrell et al. (2002), the rows of the n x m generator matrix G are
 * the basis vectors of the lattice:
 *   Lambda(G) = { G^T * u : u in Z^n }.
 *
 * On construction, G is preprocessed once:
 *   1. Basis reduction: G_2 = W * G, with unimodular W in GL_n(Z), |det W| = 1.
 *   2. Lower-triangular QR: G_2 = G_3 * Q, with G_3 lower-triangular (positive
 *      diagonal) and Q * Q^T = I_n.
 *   3. Cached inverse: H_3 = G_3^{-1}.
 *
 * Subsequent queries (closestPoint, kClosestPoints, closestInteger,
 * kClosestIntegers, shortestVector) reuse (W, G_3, Q, H_3) with no additional
 * matrix factorizations.
 *
 * For integer least squares (ILS) min_{u in Z^n} (u - uHat)^T Q^{-1} (u - uHat)
 * (such as GNSS carrier-phase ambiguity resolution), construct the lattice via
 * Lattice::FromCovariance(Q) or Lattice::FromInformation(Lambda) and query with
 * closestInteger(uHat) or kClosestIntegers(uHat, k).
 */
class GTSAM_EXPORT Lattice {
 private:
  LatticeReduction reduction_ = LatticeReduction::MLAMBDA;
  Matrix generator_;             ///< Original n x m generator matrix G.
  Matrix reducedGenerator_;      ///< Reduced n x m generator matrix G_2 = W G.
  Matrix unimodularTransform_;   ///< Unimodular n x n integer matrix W.
  Matrix lowerTriangular_;       ///< Lower-triangular n x n matrix G_3.
  Matrix rotation_;              ///< Orthonormal n x m matrix Q (G_2 = G_3 Q).
  Matrix inverseLowerTriangular_;  ///< Cached n x n inverse H_3 = G_3^{-1}.

  Lattice() = default;

  /// Reuse an available inverse generator for MLAMBDA, or pass an empty matrix.
  Lattice(const Matrix& generator, LatticeReduction reduction,
          Matrix inverseGenerator);

 public:
  /**
   * Construct a Lattice from an n x m generator matrix G (rows = basis
   * vectors, n <= m) and preprocess using the specified reduction strategy.
   *
   * @param generator n x m real generator matrix with linearly independent
   * rows.
   * @param reduction Basis reduction strategy (default: MLAMBDA).
   */
  explicit Lattice(const Matrix& generator,
                   LatticeReduction reduction = LatticeReduction::MLAMBDA);

  /**
   * Construct a Lattice for integer least squares with covariance matrix Q:
   *   min_{u in Z^n} (u - uHat)^T Q^{-1} (u - uHat).
   *
   * Factors Q = R^T R and sets G = R^{-1} so that G G^T = Q^{-1}.
   * MLAMBDA reduces R directly. For z = Z^T u the row transformation is
   * W = Z^{-1}, so all queries return coordinates u = W^T z as usual.
   *
   * @param covariance n x n symmetric positive-definite covariance matrix Q.
   * @param reduction Basis reduction strategy (default: MLAMBDA).
   */
  static Lattice FromCovariance(
      const Matrix& covariance,
      LatticeReduction reduction = LatticeReduction::MLAMBDA);

  /**
   * Construct a Lattice for integer least squares with information (precision)
   * matrix Lambda:
   *   min_{u in Z^n} (u - uHat)^T Lambda (u - uHat).
   *
   * Factors Lambda = L L^T and sets G = L so that G G^T = Lambda.
   *
   * @param information n x n symmetric positive-definite precision matrix.
   * @param reduction Basis reduction strategy (default: MLAMBDA).
   */
  static Lattice FromInformation(
      const Matrix& information,
      LatticeReduction reduction = LatticeReduction::MLAMBDA);

  /**
   * Find the lattice point in Lambda(G) closest to x in R^m using the
   * Schnorr-Euchner DECODE algorithm (Agrell et al., 2002, Section III-B).
   *
   * @param x Target vector in R^m.
   * @return Closest lattice point, its integer coordinates u in basis G, and
   *         squared Euclidean distance ||x - G^T u||^2.
   */
  LatticePoint closestPoint(const Vector& x) const;

  /**
   * Find the K closest lattice points in Lambda(G) to x in R^m using an exact
   * K-best Schnorr-Euchner branch-and-bound search.
   *
   * @param x Target vector in R^m.
   * @param k Number of closest lattice points to return (k >= 1).
   * @return K candidates sorted by ascending squared distance, together with
   *         normalized Gaussian weights w_h proportional to exp(-0.5 * d_h^2).
   */
  KClosestPointsResult kClosestPoints(const Vector& x, size_t k) const;

  /**
   * Solve the integer least-squares problem
   *   min_{u in Z^n} || G^T (u - uHat) ||^2
   * directly for a continuous float vector uHat in R^n.
   *
   * Equivalent to closestPoint(G^T * uHat).
   *
   * @param uHat Continuous float target vector in R^n.
   * @return Optimal integer vector u in Z^n and its squared Mahalanobis norm.
   */
  LatticePoint closestInteger(const Vector& uHat) const;

  /**
   * Find the K best integer vectors u in Z^n minimizing
   *   || G^T (u - uHat) ||^2
   * for a continuous float vector uHat in R^n.
   *
   * Equivalent to kClosestPoints(G^T * uHat, k).
   *
   * @param uHat Continuous float target vector in R^n.
   * @param k Number of top integer candidates to return (k >= 1).
   * @return K candidates sorted by ascending squared norm with Bayesian weights.
   */
  KClosestPointsResult kClosestIntegers(const Vector& uHat, size_t k) const;

  /**
   * Find a shortest nonzero vector in Lambda(G) using Algorithm SHORTESTVECTOR
   * (Agrell et al., 2002, Section VI-A).
   *
   * @return Shortest nonzero lattice vector, its integer coordinates in basis G,
   *         and its squared Euclidean norm.
   */
  LatticePoint shortestVector() const;

  /// Lattice dimension n (number of basis vectors).
  size_t dimension() const { return static_cast<size_t>(generator_.rows()); }

  /// Ambient space dimension m (length of each basis vector).
  size_t ambientDimension() const {
    return static_cast<size_t>(generator_.cols());
  }

  /// Reduction method used during preprocessing.
  LatticeReduction reduction() const { return reduction_; }

  /// Original n x m generator matrix G.
  const Matrix& generator() const { return generator_; }

  /// Reduced n x m generator matrix G_2 = W G.
  const Matrix& reducedGenerator() const { return reducedGenerator_; }

  /// Unimodular n x n integer transformation matrix W (|det W| = 1).
  const Matrix& unimodularTransform() const { return unimodularTransform_; }

  /// Lower-triangular n x n representation G_3 with positive diagonal.
  const Matrix& lowerTriangular() const { return lowerTriangular_; }

  /// Orthonormal n x m matrix Q satisfying G_2 = G_3 Q.
  const Matrix& rotation() const { return rotation_; }

  /// Inverse lower-triangular matrix H_3 = G_3^{-1} used by DECODE.
  const Matrix& inverseLowerTriangular() const {
    return inverseLowerTriangular_;
  }

  /**
   * Bootstrapped integer success rate lower bound (Teunissen, 1998) for the
   * reduced Z-space suffix z[startIndex .. n-1]:
   *   P_BS(startIndex) = prod_{i = startIndex}^{n-1} erf(G_3(i, i) / (2 sqrt(2))).
   *
   * Because Q_z = H_3^T H_3 with lower-triangular H_3 = G_3^{-1}, the
   * conditional standard deviation of z_i given z_{i+1..n-1} is H_3(i, i) =
   * 1 / G_3(i, i).
   *
   * @param startIndex First reduced component included (0 <= startIndex <= n).
   * @return Bootstrapped success probability in [0, 1].
   */
  double bootstrappedSuccessRate(size_t startIndex = 0) const;

  /**
   * Return the reduced Z-space suffix sub-lattice on components
   * `z[startIndex .. n-1]`, reusing the trailing lower-triangular blocks
   * `G_3[k:, k:]` and `H_3[k:, k:]` directly without QR or matrix inversion.
   *
   * Equivalent to `Lattice(lowerTriangular().bottomRightCorner(m, m),
   * LatticeReduction::None)` where `m = n - startIndex`.
   *
   * @param startIndex First reduced component included (0 <= startIndex < n).
   */
  Lattice reducedSuffix(size_t startIndex) const;

  /**
   * Verify whether the preprocessed basis G_3 satisfies the LLL reduction
   * criteria (Agrell et al., 2002, eqs. (8)-(9)) with Lovasz parameter delta.
   */
  bool isLllReduced(double delta = 0.75, double tol = 1e-9) const;

  /**
   * Verify whether the preprocessed basis G_3 satisfies the Korkine-Zolotareff
   * reduction criteria (Agrell et al., 2002, eqs. (5)-(7)).
   */
  bool isKzReduced(double tol = 1e-9) const;

  /// Print a summary of the lattice.
  void print(const std::string& s = "") const;

  /// Check equality up to a tolerance.
  bool equals(const Lattice& other, double tol = 1e-9) const;
};

template <>
struct traits<Lattice> : public Testable<Lattice> {};

namespace internal {

/// Count partial distances evaluated (including pruned nodes) for benchmarking.
GTSAM_EXPORT size_t latticeSearchNodes(const Lattice& lattice,
                                       const Vector& uHat, size_t k);

}  // namespace internal
}  // namespace gtsam
