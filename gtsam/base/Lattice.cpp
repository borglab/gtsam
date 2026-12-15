/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   Lattice.cpp
 *  @brief  Implementation of Lattice (Schnorr-Euchner DECODE, LLL, KZ, MLAMBDA).
 *  @date   December 12, 2026
 **/

#include <gtsam/base/Lattice.h>

#include <Eigen/Cholesky>
#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gtsam {

namespace {

using MatrixInt = Eigen::Matrix<int64_t, Eigen::Dynamic, Eigen::Dynamic>;
using VectorInt = Eigen::Matrix<int64_t, Eigen::Dynamic, 1>;

/// Agrell et al. (2002), Section III-B: sgn*(z) = -1 if z <= 0, else +1.
inline double sgnStar(double z) { return (z <= 0.0) ? -1.0 : 1.0; }

/**
 * Compute lower-triangular QR representation G_2 = G_3 * Q with G_3 n x n
 * lower-triangular (strictly positive diagonal) and Q n x m with Q Q^T = I_n.
 * Pass nullptr for Q when only the triangular factor is needed.
 * (Agrell et al., 2002, Section IV, Step 2.)
 */
void lowerTriangularQR(const Matrix& G2, Matrix* G3, Matrix* Q) {
  const Eigen::Index n = G2.rows();
  const Eigen::Index m = G2.cols();
  // Thin QR of G2^T (m x n) = Q_t (m x n) * R_t (n x n)
  Eigen::HouseholderQR<Matrix> qr(G2.transpose());
  if (Q) *Q = (qr.householderQ() * Matrix::Identity(m, n)).transpose();
  Matrix Rt = qr.matrixQR().topRows(n).triangularView<Eigen::Upper>();

  *G3 = Rt.transpose();  // n x n lower-triangular

  // Enforce positive diagonal elements on G3 (Agrell Section IV)
  for (Eigen::Index i = 0; i < n; ++i) {
    if ((*G3)(i, i) < 0.0) {
      G3->col(i) = -G3->col(i);
      if (Q) Q->row(i) = -Q->row(i);
    }
    const double tolerance = std::numeric_limits<double>::epsilon() *
                             static_cast<double>(m) * G2.row(i).norm();
    if (!std::isfinite((*G3)(i, i)) || (*G3)(i, i) <= tolerance) {
      throw std::invalid_argument(
          "Lattice: generator matrix rows are linearly dependent");
    }
  }
}

/**
 * Algorithm DECODE(H, x) from Agrell et al. (2002), Section III-B (p. 2205).
 * Input: n x n lower-triangular H with positive diagonal, x in R^n.
 * Output: (u_hat, bestdist) where u_hat in Z^n minimizes ||x - H^{-T} u||^2.
 */
std::pair<Vector, double> decodeSingle(const Matrix& H, const Vector& x3,
                                       size_t* nodes = nullptr) {
  const Eigen::Index n = H.rows();
  double bestdist = std::numeric_limits<double>::infinity();
  Eigen::Index k = n - 1;

  Vector dist = Vector::Zero(n);
  Matrix e(n, n);
  const Matrix columns = H.transpose();  // Contiguous updates on descent.
  const Vector lengths = H.diagonal().cwiseInverse();
  Vector u = Vector::Zero(n);
  Vector uBest = Vector::Zero(n);
  Vector step = Vector::Zero(n);

  // Store the partial coordinates of each level in a column.
  e.col(n - 1).noalias() = columns * x3;
  u(k) = std::round(e(k, k));
  double y = (e(k, k) - u(k)) * lengths(k);
  step(k) = sgnStar(y);

  size_t visited = 0;
  for (;;) {
    ++visited;
    const double newdist = dist(k) + y * y;
    if (newdist < bestdist) {
      if (k != 0) {
        // Case A: move down to (k - 1)-dimensional sublayer
        e.col(k - 1).head(k) = e.col(k).head(k) - y * columns.col(k).head(k);
        --k;
        dist(k) = newdist;
        u(k) = std::round(e(k, k));
        y = (e(k, k) - u(k)) * lengths(k);
        step(k) = sgnStar(y);
      } else {
        // Case B: found improved lattice point at leaf k == 0
        uBest = u;
        bestdist = newdist;
        if (n == 1) {
          if (nodes) *nodes = visited;
          return {uBest, bestdist};
        }
        ++k;
        u(k) += step(k);
        y = (e(k, k) - u(k)) * lengths(k);
        step(k) = -step(k) - sgnStar(step(k));
      }
    } else {
      // Case C: prune and move up
      if (k == n - 1) {
        if (nodes) *nodes = visited;
        return {uBest, bestdist};
      }
      ++k;
      u(k) += step(k);
      y = (e(k, k) - u(k)) * lengths(k);
      step(k) = -step(k) - sgnStar(step(k));
    }
  }
}

struct Candidates {
  Matrix coordinates;  // Reduced coordinates, one column per candidate.
  Vector distances;
};

/**
 * Exact K-best generalization of Agrell et al. (2002) Algorithm DECODE(H, x).
 * Unlike 1-closest, at leaf k == 0 we advance along u(0) += step(0) rather
 * than jumping immediately to k == 1 so adjacent points on the same 1-D line
 * are never missed.
 */
Candidates decodeKBest(const Matrix& H, const Vector& x3, size_t kBest,
                       size_t* nodes = nullptr) {
  const Eigen::Index n = H.rows();
  if (kBest == 1) {
    auto [uBest, distSq] = decodeSingle(H, x3, nodes);
    return {uBest, Vector::Constant(1, distSq)};
  }

  double bestdist = std::numeric_limits<double>::infinity();
  Eigen::Index k = n - 1;

  Vector dist = Vector::Zero(n);
  Matrix e(n, n);
  const Matrix columns = H.transpose();  // Contiguous updates on descent.
  const Vector lengths = H.diagonal().cwiseInverse();
  Vector u = Vector::Zero(n);
  Vector step = Vector::Zero(n);

  // Keep candidate vectors in fixed slots and move only distance/index pairs.
  struct Entry {
    double distance;
    Eigen::Index slot;
  };
  std::vector<Entry> best;
  best.reserve(kBest);
  const auto count = static_cast<Eigen::Index>(kBest);
  Matrix candidates(n, count);

  e.col(n - 1).noalias() = columns * x3;
  u(k) = std::round(e(k, k));
  double y = (e(k, k) - u(k)) * lengths(k);
  step(k) = sgnStar(y);

  size_t visited = 0;
  for (;;) {
    ++visited;
    const double newdist = dist(k) + y * y;
    if (newdist < bestdist) {
      if (k != 0) {
        // Case A: descend
        e.col(k - 1).head(k) = e.col(k).head(k) - y * columns.col(k).head(k);
        --k;
        dist(k) = newdist;
        u(k) = std::round(e(k, k));
        y = (e(k, k) - u(k)) * lengths(k);
        step(k) = sgnStar(y);
      } else {
        // Case B: record candidate and stay on leaf level k == 0
        Eigen::Index slot = static_cast<Eigen::Index>(best.size());
        if (best.size() == kBest) {
          slot = best.back().slot;
          best.pop_back();
        }
        candidates.col(slot) = u;
        const auto it = std::lower_bound(
            best.begin(), best.end(), newdist,
            [](const Entry& entry, double d) { return entry.distance < d; });
        best.insert(it, Entry{newdist, slot});
        if (best.size() == kBest) bestdist = best.back().distance;
        u(0) += step(0);
        y = (e(0, 0) - u(0)) * lengths(0);
        step(0) = -step(0) - sgnStar(step(0));
      }
    } else {
      // Case C: prune and ascend
      if (k == n - 1) {
        if (best.size() != kBest) {
          throw std::runtime_error("Lattice: non-finite search distance");
        }
        Candidates result{Matrix(n, count), Vector(count)};
        for (Eigen::Index i = 0; i < count; ++i) {
          result.coordinates.col(i) = candidates.col(best[i].slot);
          result.distances(i) = best[i].distance;
        }
        if (nodes) *nodes = visited;
        return result;
      }
      ++k;
      u(k) += step(k);
      y = (e(k, k) - u(k)) * lengths(k);
      step(k) = -step(k) - sgnStar(step(k));
    }
  }
}

/**
 * Algorithm SHORTESTVECTOR from Agrell et al. (2002), Section VI-A (p. 2208).
 * Finds a shortest nonzero integer coordinate vector u in Z^n minimizing
 * ||H^{-T} u||^2 > 0.
 */
std::pair<Vector, double> decodeShortestNonzero(const Matrix& H) {
  const Eigen::Index n = H.rows();
  // The first basis vector provides a nonzero candidate at every scale.
  const double length = 1.0 / H(0, 0);
  double bestdist = length * length;
  Vector uBest = Vector::Unit(n, 0);

  Eigen::Index k = n - 1;
  Vector dist = Vector::Zero(n);
  Matrix e = Matrix::Zero(n, n);
  Vector u = Vector::Zero(n);
  Vector step = Vector::Zero(n);

  // e(n - 1, :) = 0
  u(k) = 0.0;
  double y = 0.0;
  step(k) = sgnStar(y);  // -1.0

  for (;;) {
    const double newdist = dist(k) + y * y;
    if (newdist < bestdist) {
      if (k != 0) {
        for (Eigen::Index i = 0; i < k; ++i) {
          e(k - 1, i) = e(k, i) - y * H(k, i);
        }
        --k;
        dist(k) = newdist;
        u(k) = std::round(e(k, k));
        y = (e(k, k) - u(k)) / H(k, k);
        step(k) = sgnStar(y);
      } else {
        if (!u.isZero(0.0)) {
          uBest = u;
          bestdist = newdist;
          if (n == 1) {
            return {uBest, bestdist};
          }
          ++k;
          u(k) += step(k);
          y = (e(k, k) - u(k)) / H(k, k);
          step(k) = -step(k) - sgnStar(step(k));
        } else {
          // Skip the zero vector u == 0 and advance to next integer on k == 0
          u(0) += step(0);
          y = (e(0, 0) - u(0)) / H(0, 0);
          step(0) = -step(0) - sgnStar(step(0));
        }
      }
    } else {
      if (k == n - 1) {
        return {uBest, bestdist};
      }
      ++k;
      u(k) += step(k);
      y = (e(k, k) - u(k)) / H(k, k);
      step(k) = -step(k) - sgnStar(step(k));
    }
  }
}

/// Subtract a multiple of row j while keeping both representations in sync.
void sizeReduce(Matrix* basis, MatrixInt* transform, Matrix* lower,
                Eigen::Index k, Eigen::Index j) {
  const double ratio = (*lower)(k, j) / (*lower)(j, j);
  if (std::abs(ratio) <= 0.5) return;
  if (!std::isfinite(ratio) || std::abs(ratio) >= 0x1p63) {
    throw std::overflow_error("Lattice: reduction coefficient out of range");
  }
  const int64_t q = std::llround(ratio);
  const double scale = static_cast<double>(q);
  lower->row(k).head(j + 1) -= scale * lower->row(j).head(j + 1);
  basis->row(k) -= scale * basis->row(j);
  transform->row(k) -= q * transform->row(j);
}

/**
 * LLL reduction of row-basis generator matrix G2, updating unimodular W such
 * that G2 = W * G is preserved. Uses delta = 0.99 (standard strong LLL).
 */
void reduceLLL(Matrix* G2, MatrixInt* W, double delta = 0.99) {
  const Eigen::Index n = G2->rows();
  if (n <= 1) {
    return;
  }
  // Maintain the triangular factor of the row basis. Size reduction
  // changes only one row. A swap requires one orthogonal transformation.
  Matrix lower;
  lowerTriangularQR(*G2, &lower, nullptr);

  Eigen::Index k = 1;
  while (k < n) {
    const Eigen::Index p = k - 1;
    sizeReduce(G2, W, &lower, k, p);
    const double a = lower(p, p), b = lower(k, p), c = lower(k, k);
    if (b * b + c * c >= delta * a * a) {
      // Earlier columns cannot affect the Lovasz test.
      for (Eigen::Index j = p - 1; j >= 0; --j) {
        sizeReduce(G2, W, &lower, k, j);
      }
      ++k;
      continue;
    }

    G2->row(k).swap(G2->row(p));
    W->row(k).swap(W->row(p));
    lower.row(k).head(p).swap(lower.row(p).head(p));

    // Reflect [b, c] to [r, 0] and [a, 0] to [a*b/r, a*c/r].
    const double r = std::hypot(b, c);
    const double x = b / r, y = c / r;
    lower(p, p) = r;
    lower(k, p) = a * x;
    lower(k, k) = a * y;
    for (Eigen::Index i = k + 1; i < n; ++i) {
      const double left = lower(i, p), right = lower(i, k);
      lower(i, p) = x * left + y * right;
      lower(i, k) = y * left - x * right;
    }
    k = std::max<Eigen::Index>(p, 1);
  }
}

/**
 * Square-root version of Chang, Yang & Zhou (2005), Algorithm 3.1.
 * Maintain H W G = rotation, so the transformed covariance is H^T H.
 * The remaining column norms squared are the diagonal of the Schur
 * complement. Pivot the minimum to the last position and eliminate above
 * it by a Householder reflection, without forming the covariance.
 */
void pivotCovarianceRoot(Matrix& H, MatrixInt& W, Matrix& rotation) {
  const Eigen::Index n = H.rows();
  Vector workspace(rotation.cols());
  for (Eigen::Index k = n - 1; k >= 0; --k) {
    Eigen::Index pivot;
    H.topLeftCorner(k + 1, k + 1).colwise().squaredNorm().minCoeff(&pivot);
    H.col(k).swap(H.col(pivot));
    W.row(k).swap(W.row(pivot));

    // Eigen's Householder puts the nonzero entry first. Reverse the rows
    // of the active block so it lands on the diagonal instead.
    auto column = H.col(k).head(k + 1).reverse();
    double tau, diagonal;
    column.makeHouseholderInPlace(tau, diagonal);
    if (!std::isfinite(diagonal) || diagonal == 0.0) {
      throw std::invalid_argument("Lattice: invalid MLAMBDA pivot");
    }
    if (tau != 0.0) {
      H.topLeftCorner(k + 1, k).colwise().reverse().applyHouseholderOnTheLeft(
          column.tail(k), tau, workspace.data());
      rotation.topRows(k + 1).colwise().reverse().applyHouseholderOnTheLeft(
          column.tail(k), tau, workspace.data());
    }
    H.col(k).head(k).setZero();
    H(k, k) = diagonal;
    if (diagonal < 0.0) {
      H.row(k).head(k + 1) *= -1.0;
      rotation.row(k) *= -1.0;
    }
  }
}

/// H = sqrt(D) L. A Gauss step H <- H Z requires W <- Z^{-1} W.
void integerGauss(Matrix& H, MatrixInt& W, Eigen::Index i, Eigen::Index j) {
  const double ratio = H(i, j) / H(i, i);
  if (std::abs(ratio) <= 0.5) return;
  // Lazy updates can produce large intermediate coefficients. Keep W exact
  // both in int64_t arithmetic and when exposed as a double matrix.
  constexpr int64_t limit = int64_t{1} << 53;
  if (!std::isfinite(ratio) || std::abs(ratio) > limit) {
    throw std::overflow_error("Lattice: MLAMBDA coefficient out of range");
  }
  const int64_t q = std::llround(ratio);
  // A product beyond twice the limit cannot be cancelled by W(i,k).
  // Divide first to keep the check exact and avoid overflowing the product.
  const int64_t maxFactor = (2 * limit) / std::abs(q);
  for (Eigen::Index k = 0; k < W.cols(); ++k) {
    if (std::abs(W(j, k)) > maxFactor) {
      throw std::overflow_error("Lattice: MLAMBDA transform out of range");
    }
    W(i, k) += q * W(j, k);
    if (std::abs(W(i, k)) > limit) {
      throw std::overflow_error("Lattice: MLAMBDA transform out of range");
    }
  }
  const Eigen::Index length = H.rows() - i;
  H.col(j).tail(length) -= static_cast<double>(q) * H.col(i).tail(length);
}

/// Swap adjacent coordinates and restore triangular form with one reflection.
void permuteMLambda(Matrix& H, MatrixInt& W, Matrix& rotation, Eigen::Index j) {
  const Eigen::Index i = j + 1;
  const double a = H(j, j), b = H(i, j);
  const double r = std::hypot(a, b);
  H.col(j).swap(H.col(i));
  W.row(j).swap(W.row(i));
  // Map the new column [a, b] at i to [0, r], keeping H(j,j) positive.
  const Eigen::JacobiRotation<double> givens(b / r, -a / r);
  H.leftCols(i).applyOnTheLeft(j, i, givens);
  H.row(j).head(i) *= -1.0;
  H(j, i) = 0.0;
  H(i, i) = r;
  rotation.applyOnTheLeft(j, i, givens);
  rotation.row(j) *= -1.0;
}

/**
 * MLAMBDA greedy permutations and lazy integer Gauss transformations
 * (Chang, Yang & Zhou, Algorithm 3.2). Only three adjacent swap scores
 * can change after a permutation. Defer all other Gauss steps to the end.
 */
void reduceMLambda(Matrix& H, MatrixInt& W, Matrix& rotation) {
  pivotCovarianceRoot(H, W, rotation);
  const Eigen::Index n = H.rows();
  if (n == 1) return;
  // Al Borno, Chang & Xie (2014), Algorithm 3: when an adjacent
  // Gauss step is actually needed, finish its column to prevent growth
  // below the subdiagonal. Other columns wait until swaps are over.
  const auto reduceColumn = [&](Eigen::Index j) {
    for (Eigen::Index i = j + 1; i < n; ++i) {
      integerGauss(H, W, i, j);
    }
  };
  Vector scores(n - 1);
  Eigen::Index first = 0, last = n - 2;
  for (;;) {
    for (Eigen::Index j = first; j <= last; ++j) {
      const Eigen::Index i = j + 1;
      scores(j) = 1.0;
      if (H(j, j) < H(i, i)) {
        // Evaluate the Gauss step without touching H or W. The ratio
        // new d_i / old d_i is d_j / d_i + reduced L(i,j)^2.
        const double scale = H(j, j) / H(i, i);
        const double entry = H(i, j) / H(i, i);
        const double reduced = entry - std::round(entry);
        scores(j) = scale * scale + reduced * reduced;
      }
    }
    Eigen::Index best;
    // Avoid cycling on a swap whose gain is just roundoff.
    constexpr double threshold =
        1.0 - 8 * std::numeric_limits<double>::epsilon();
    if (scores.minCoeff(&best) >= threshold) break;
    if (std::abs(H(best + 1, best)) > 0.5 * H(best + 1, best + 1)) {
      reduceColumn(best);
    }
    permuteMLambda(H, W, rotation, best);
    first = std::max<Eigen::Index>(0, best - 1);
    last = std::min(n - 2, best + 1);
  }
  for (Eigen::Index j = 0; j < n - 1; ++j) reduceColumn(j);
}

/**
 * Construct an exact unimodular integer matrix U in GL_d(Z) (|det U| = 1)
 * whose first row equals the primitive integer vector uRow^T.
 *
 * Uses extended Euclidean column reductions on uRow^T while accumulating the
 * inverse row operations directly into U.
 */
MatrixInt unimodularCompletion(const VectorInt& uRow) {
  const Eigen::Index d = uRow.size();
  VectorInt a = uRow;
  MatrixInt U = MatrixInt::Identity(d, d);

  // Move any nonzero entry to position 0 if a(0) == 0
  if (a(0) == 0) {
    for (Eigen::Index j = 1; j < d; ++j) {
      if (a(j) != 0) {
        std::swap(a(0), a(j));
        U.row(0).swap(U.row(j));
        break;
      }
    }
  }

  // Eliminate a(1..d-1) via Euclidean steps; each column op on a^T corresponds
  // to the inverse row op on U so that e_0^T * U == uRow^T is maintained.
  // Specifically:
  //   a_j <- a_j - q * a_0   (col j -= q * col 0)  <=>  row 0 += q * row j in U
  //   swap(a_0, a_j)         (swap col 0, col j)   <=>  swap(row 0, row j) in U
  for (Eigen::Index j = 1; j < d; ++j) {
    while (a(j) != 0) {
      const int64_t q = a(0) / a(j);
      const int64_t r = a(0) - q * a(j);
      // a_0 <- a_0 - q * a_j  <=>  row j += q * row 0 in U
      a(0) = r;
      U.row(j) += q * U.row(0);
      // Swap 0 and j
      std::swap(a(0), a(j));
      U.row(0).swap(U.row(j));
    }
  }

  if (a(0) == -1) {
    U.row(0) = -U.row(0);
  } else if (a(0) != 1) {
    throw std::runtime_error(
        "Lattice::KZ: shortest vector is not primitive (gcd != 1)");
  }
  return U;
}

/**
 * Korkine-Zolotareff (KZ) reduction (Agrell et al., 2002, Section II eqs. (5)-(7)
 * and Section VI-D). Starts from an LLL-reduced basis, then recursively places
 * an exact shortest nonzero vector in each projected sublattice and size-reduces
 * that row against its predecessors.
 */
void reduceKZ(Matrix* G2, MatrixInt* W) {
  const Eigen::Index n = G2->rows();
  if (n <= 1) {
    return;
  }

  // Step 0: LLL-reduce first so SHORTESTVECTOR is fast (Agrell p. 2210-2211)
  reduceLLL(G2, W, 0.99);

  Matrix G3;
  for (Eigen::Index i = 0; i < n; ++i) {
    lowerTriangularQR(*G2, &G3, nullptr);
    const Eigen::Index d = n - i;

    if (d > 1) {
      // Projected sublattice generator (d x d lower-triangular)
      Matrix Gsub = G3.bottomRightCorner(d, d);
      MatrixInt Wsub = MatrixInt::Identity(d, d);
      // LLL-reduce projected sublattice for fast SHORTESTVECTOR
      reduceLLL(&Gsub, &Wsub, 0.99);
      Matrix Gsub3;
      lowerTriangularQR(Gsub, &Gsub3, nullptr);
      Matrix Hsub = Gsub3.triangularView<Eigen::Lower>().solve(
          Matrix::Identity(d, d));

      auto [uSubRed, distSq] = decodeShortestNonzero(Hsub);
      (void)distSq;
      // Map shortest vector back to sublattice coordinates before Wsub:
      // u_orig = Wsub^T * u_red
      VectorInt uSub(d);
      for (Eigen::Index r = 0; r < d; ++r) {
        int64_t val = 0;
        for (Eigen::Index c = 0; c < d; ++c) {
          val += Wsub(c, r) * static_cast<int64_t>(std::llround(uSubRed(c)));
        }
        uSub(r) = val;
      }

      // Check if uSub is already +/- e_0
      bool isUnit0 = (std::abs(uSub(0)) == 1);
      for (Eigen::Index r = 1; r < d && isUnit0; ++r) {
        if (uSub(r) != 0) isUnit0 = false;
      }

      if (!isUnit0) {
        MatrixInt U = unimodularCompletion(uSub);
        Matrix G2Block = G2->bottomRows(d);
        MatrixInt WBlock = W->bottomRows(d);
        G2->bottomRows(d) = U.cast<double>() * G2Block;
        W->bottomRows(d) = U * WBlock;
        lowerTriangularQR(*G2, &G3, nullptr);
      }
    }

    // Once the projected vector is fixed, reduce its earlier components in
    // reverse order. Subtracting row j can only change columns 0 through j.
    for (Eigen::Index j = i - 1; j >= 0; --j) {
      sizeReduce(G2, W, &G3, i, j);
    }
  }
}

}  // namespace

/* ************************************************************************* */
// LatticePoint
/* ************************************************************************* */
void LatticePoint::print(const std::string& s) const {
  std::cout << (s.empty() ? "" : s + " ") << "LatticePoint(\n"
            << "  coordinates: " << coordinates.transpose() << "\n"
            << "  point:       " << point.transpose() << "\n"
            << "  sqDist:      " << squaredDistance << "\n)\n";
}

bool LatticePoint::equals(const LatticePoint& other, double tol) const {
  return equal_with_abs_tol(coordinates, other.coordinates, tol) &&
         equal_with_abs_tol(point, other.point, tol) &&
         std::abs(squaredDistance - other.squaredDistance) <= tol;
}

/* ************************************************************************* */
// KClosestPointsResult
/* ************************************************************************* */
void KClosestPointsResult::print(const std::string& s) const {
  std::cout << (s.empty() ? "" : s + " ") << "KClosestPointsResult(K=" << size()
            << ")\n";
  for (Eigen::Index i = 0; i < squaredDistances.size(); ++i) {
    std::cout << "  [" << i << "] sqDist=" << squaredDistances(i)
              << " w=" << weights(i) << " u=" << coordinates.row(i) << "\n";
  }
}

bool KClosestPointsResult::equals(const KClosestPointsResult& other,
                                  double tol) const {
  return equal_with_abs_tol(coordinates, other.coordinates, tol) &&
         equal_with_abs_tol(points, other.points, tol) &&
         equal_with_abs_tol(squaredDistances, other.squaredDistances, tol) &&
         equal_with_abs_tol(weights, other.weights, tol);
}

/* ************************************************************************* */
// Lattice
/* ************************************************************************* */
Lattice::Lattice(const Matrix& generator, LatticeReduction reduction)
    : Lattice(generator, reduction, Matrix()) {}

Lattice::Lattice(const Matrix& generator, LatticeReduction reduction,
                 Matrix inverseGenerator)
    : reduction_(reduction), generator_(generator) {
  const Eigen::Index n = generator_.rows();
  const Eigen::Index m = generator_.cols();
  if (n == 0 || m == 0 || n > m) {
    throw std::invalid_argument(
        "Lattice: generator matrix must be n x m with 1 <= n <= m");
  }

  MatrixInt W = MatrixInt::Identity(n, n);
  if (reduction == LatticeReduction::MLAMBDA) {
    if (inverseGenerator.size() == 0) {
      lowerTriangularQR(generator_, &lowerTriangular_, &rotation_);
      inverseLowerTriangular_ =
          lowerTriangular_.triangularView<Eigen::Lower>().solve(
              Matrix::Identity(n, n));
    } else {
      inverseLowerTriangular_ = std::move(inverseGenerator);
      rotation_ = Matrix::Identity(n, n);
    }
    reduceMLambda(inverseLowerTriangular_, W, rotation_);
    unimodularTransform_ = W.cast<double>();
    reducedGenerator_.noalias() = unimodularTransform_ * generator_;
    lowerTriangular_ =
        inverseLowerTriangular_.triangularView<Eigen::Lower>().solve(
            Matrix::Identity(n, n));
    return;
  }

  reducedGenerator_ = generator_;

  if (reduction_ == LatticeReduction::LLL) {
    reduceLLL(&reducedGenerator_, &W, 0.99);
  } else if (reduction_ == LatticeReduction::KZ) {
    reduceKZ(&reducedGenerator_, &W);
  }

  unimodularTransform_ = W.cast<double>();
  lowerTriangularQR(reducedGenerator_, &lowerTriangular_, &rotation_);
  inverseLowerTriangular_ =
      lowerTriangular_.triangularView<Eigen::Lower>().solve(
          Matrix::Identity(n, n));
}

Lattice Lattice::FromCovariance(const Matrix& covariance,
                                LatticeReduction reduction) {
  const Eigen::Index n = covariance.rows();
  if (n == 0 || covariance.cols() != n) {
    throw std::invalid_argument(
        "Lattice::FromCovariance: covariance must be a non-empty square "
        "matrix");
  }
  const Matrix Qsym = 0.5 * (covariance + covariance.transpose());
  Eigen::LLT<Matrix> llt(Qsym);
  if (llt.info() != Eigen::Success) {
    throw std::invalid_argument(
        "Lattice::FromCovariance: covariance must be positive definite");
  }
  // Q = L * L^T = R^T * R with R = L^T upper-triangular.
  // G = R^{-1} satisfies G * G^T = R^{-1} * R^{-T} = Q^{-1}.
  Matrix R = llt.matrixU();
  const Matrix G = R.triangularView<Eigen::Upper>().solve(Matrix::Identity(n, n));
  if (reduction == LatticeReduction::MLAMBDA) {
    return Lattice(G, reduction, std::move(R));
  }
  return Lattice(G, reduction);
}

Lattice Lattice::FromInformation(const Matrix& information,
                                 LatticeReduction reduction) {
  const Eigen::Index n = information.rows();
  if (n == 0 || information.cols() != n) {
    throw std::invalid_argument(
        "Lattice::FromInformation: information must be a non-empty square "
        "matrix");
  }
  const Matrix Lsym = 0.5 * (information + information.transpose());
  Eigen::LLT<Matrix> llt(Lsym);
  if (llt.info() != Eigen::Success) {
    throw std::invalid_argument(
        "Lattice::FromInformation: information must be positive definite");
  }
  // Lambda = L * L^T => G = L satisfies G * G^T = Lambda.
  const Matrix G = llt.matrixL();
  if (reduction == LatticeReduction::MLAMBDA) {
    return Lattice(G, reduction, llt.matrixL().solve(Matrix::Identity(n, n)));
  }
  return Lattice(G, reduction);
}

size_t internal::latticeSearchNodes(const Lattice& lattice, const Vector& uHat,
                                    size_t k) {
  if (k == 0 || uHat.size() != lattice.generator().rows() ||
      !uHat.allFinite()) {
    throw std::invalid_argument("Lattice: invalid benchmark query");
  }
  const Vector x = lattice.generator().transpose() * uHat;
  size_t nodes = 0;
  decodeKBest(lattice.inverseLowerTriangular(), lattice.rotation() * x, k,
              &nodes);
  return nodes;
}

LatticePoint Lattice::closestPoint(const Vector& x) const {
  if (x.size() != generator_.cols()) {
    throw std::invalid_argument(
        "Lattice::closestPoint: target vector dimension mismatch");
  }
  if (!x.allFinite()) {
    throw std::invalid_argument("Lattice: target vector must be finite");
  }
  const Vector x3 = rotation_ * x;

  const Vector u3 = decodeSingle(inverseLowerTriangular_, x3).first;

  // Both W and u3 are integer-valued, so their product needs no rounding.
  const Vector uOrig = unimodularTransform_.transpose() * u3;
  const Vector pt = generator_.transpose() * uOrig;
  const double sqDist = (x - pt).squaredNorm();
  return LatticePoint{uOrig, pt, sqDist};
}

KClosestPointsResult Lattice::kClosestPoints(const Vector& x, size_t k) const {
  if (x.size() != generator_.cols()) {
    throw std::invalid_argument(
        "Lattice::kClosestPoints: target vector dimension mismatch");
  }
  if (k == 0) {
    throw std::invalid_argument("Lattice::kClosestPoints: k must be >= 1");
  }

  if (!x.allFinite()) {
    throw std::invalid_argument("Lattice: target vector must be finite");
  }
  const Vector x3 = rotation_ * x;
  const auto raw = decodeKBest(inverseLowerTriangular_, x3, k);
  // Transform all columns together. The common orthogonal residual cancels
  // when normalizing the weights, so use the in-span search distances.
  const Matrix coordinates = unimodularTransform_.transpose() * raw.coordinates;
  const Matrix points = generator_.transpose() * coordinates;
  Vector distances = (points.colwise() - x).colwise().squaredNorm().transpose();
  Vector weights = (-0.5 * (raw.distances.array() - raw.distances(0))).exp();
  weights /= weights.sum();
  return {coordinates.transpose(), points.transpose(), std::move(distances),
          std::move(weights)};
}

LatticePoint Lattice::closestInteger(const Vector& uHat) const {
  if (uHat.size() != generator_.rows()) {
    throw std::invalid_argument(
        "Lattice::closestInteger: uHat dimension mismatch");
  }
  return closestPoint(generator_.transpose() * uHat);
}

KClosestPointsResult Lattice::kClosestIntegers(const Vector& uHat,
                                               size_t k) const {
  if (uHat.size() != generator_.rows()) {
    throw std::invalid_argument(
        "Lattice::kClosestIntegers: uHat dimension mismatch");
  }
  return kClosestPoints(generator_.transpose() * uHat, k);
}

LatticePoint Lattice::shortestVector() const {
  const Vector u3 = decodeShortestNonzero(inverseLowerTriangular_).first;
  const Vector uOrig = unimodularTransform_.transpose() * u3;
  const Vector pt = generator_.transpose() * uOrig;
  return LatticePoint{uOrig, pt, pt.squaredNorm()};
}

double Lattice::bootstrappedSuccessRate(size_t startIndex) const {
  const size_t n = dimension();
  if (startIndex > n) {
    throw std::out_of_range(
        "Lattice::bootstrappedSuccessRate: startIndex exceeds dimension");
  }
  // 1 / (2 * sqrt(2)) for 2*Phi(1/(2*sigma)) - 1 = erf(G3(i,i) / (2*sqrt(2))).
  constexpr double kInv2Sqrt2 = 0.35355339059327376220042218105242452;
  double prob = 1.0;
  for (size_t i = startIndex; i < n; ++i) {
    prob *= std::erf(lowerTriangular_(static_cast<Eigen::Index>(i),
                                      static_cast<Eigen::Index>(i)) *
                     kInv2Sqrt2);
  }
  return prob;
}

Lattice Lattice::reducedSuffix(size_t startIndex) const {
  const size_t n = dimension();
  if (startIndex >= n) {
    throw std::out_of_range(
        "Lattice::reducedSuffix: startIndex must be less than dimension");
  }
  const auto m = static_cast<Eigen::Index>(n - startIndex);
  Lattice suffix;
  suffix.reduction_ = LatticeReduction::None;
  suffix.lowerTriangular_ = lowerTriangular_.bottomRightCorner(m, m);
  suffix.generator_ = suffix.lowerTriangular_;
  suffix.reducedGenerator_ = suffix.lowerTriangular_;
  suffix.unimodularTransform_ = Matrix::Identity(m, m);
  suffix.rotation_ = Matrix::Identity(m, m);
  // The trailing block of H_3 = G_3^{-1} is exactly G_{3,22}^{-1} because G_3
  // is lower triangular.
  suffix.inverseLowerTriangular_ =
      inverseLowerTriangular_.bottomRightCorner(m, m);
  return suffix;
}

bool Lattice::isLllReduced(double delta, double tol) const {
  const Eigen::Index n = lowerTriangular_.rows();
  // Condition (9): |v_{k, i}| <= |v_{i, i}| / 2 for all k > i
  for (Eigen::Index i = 0; i < n; ++i) {
    const double vii = lowerTriangular_(i, i);
    for (Eigen::Index k = i + 1; k < n; ++k) {
      if (std::abs(lowerTriangular_(k, i)) > 0.5 * vii + tol) {
        return false;
      }
    }
  }
  // Lovasz condition (8): delta * v_{i,i}^2 <= v_{i+1,i}^2 + v_{i+1,i+1}^2
  for (Eigen::Index i = 0; i + 1 < n; ++i) {
    const double lhs = delta * lowerTriangular_(i, i) * lowerTriangular_(i, i);
    const double rhs =
        lowerTriangular_(i + 1, i) * lowerTriangular_(i + 1, i) +
        lowerTriangular_(i + 1, i + 1) * lowerTriangular_(i + 1, i + 1);
    if (rhs + tol < lhs) {
      return false;
    }
  }
  return true;
}

bool Lattice::isKzReduced(double tol) const {
  const Eigen::Index n = lowerTriangular_.rows();
  // Condition (6): |v_{k, i}| <= |v_{i, i}| / 2 for all k > i
  for (Eigen::Index i = 0; i < n; ++i) {
    const double vii = lowerTriangular_(i, i);
    for (Eigen::Index k = i + 1; k < n; ++k) {
      if (std::abs(lowerTriangular_(k, i)) > 0.5 * vii + tol) {
        return false;
      }
    }
  }
  // Conditions (5) and (7): for each projected submatrix G_3(i:n, i:n),
  // v_{i,i} must achieve the shortest nonzero vector norm.
  for (Eigen::Index i = 0; i < n; ++i) {
    const Eigen::Index d = n - i;
    const Matrix Gsub = lowerTriangular_.bottomRightCorner(d, d);
    const Matrix Hsub =
        Gsub.triangularView<Eigen::Lower>().solve(Matrix::Identity(d, d));
    auto [uSub, minSq] = decodeShortestNonzero(Hsub);
    (void)uSub;
    const double viiSq = lowerTriangular_(i, i) * lowerTriangular_(i, i);
    if (viiSq > minSq + tol * std::max(1.0, minSq)) {
      return false;
    }
  }
  return true;
}

void Lattice::print(const std::string& s) const {
  const char* redName = "None";
  switch (reduction_) {
    case LatticeReduction::None:
      break;
    case LatticeReduction::LLL:
      redName = "LLL";
      break;
    case LatticeReduction::KZ:
      redName = "KZ";
      break;
    case LatticeReduction::MLAMBDA:
      redName = "MLAMBDA";
      break;
  }
  std::cout << (s.empty() ? "" : s + " ") << "Lattice(n=" << dimension()
            << ", m=" << ambientDimension() << ", reduction=" << redName
            << ")\n";
}

bool Lattice::equals(const Lattice& other, double tol) const {
  return reduction_ == other.reduction_ &&
         equal_with_abs_tol(generator_, other.generator_, tol) &&
         equal_with_abs_tol(lowerTriangular_, other.lowerTriangular_, tol);
}

}  // namespace gtsam
