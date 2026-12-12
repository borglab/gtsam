/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   Lattice.cpp
 *  @brief  Implementation of Lattice (Schnorr-Euchner DECODE, LLL, KZ).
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
 * (Agrell et al., 2002, Section IV, Step 2.)
 */
void lowerTriangularQR(const Matrix& G2, Matrix* G3, Matrix* Q) {
  const Eigen::Index n = G2.rows();
  const Eigen::Index m = G2.cols();
  // Thin QR of G2^T (m x n) = Q_t (m x n) * R_t (n x n)
  Eigen::HouseholderQR<Matrix> qr(G2.transpose());
  Matrix Qt = qr.householderQ() * Matrix::Identity(m, n);
  Matrix Rt = qr.matrixQR().topRows(n).triangularView<Eigen::Upper>();

  *G3 = Rt.transpose();  // n x n lower-triangular
  *Q = Qt.transpose();   // n x m orthonormal rows

  // Enforce positive diagonal elements on G3 (Agrell Section IV)
  for (Eigen::Index i = 0; i < n; ++i) {
    if ((*G3)(i, i) < 0.0) {
      G3->col(i) = -G3->col(i);
      Q->row(i) = -Q->row(i);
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
std::pair<Vector, double> decodeSingle(const Matrix& H, const Vector& x3) {
  const Eigen::Index n = H.rows();
  double bestdist = std::numeric_limits<double>::infinity();
  Eigen::Index k = n - 1;

  Vector dist = Vector::Zero(n);
  Matrix e = Matrix::Zero(n, n);
  Vector u = Vector::Zero(n);
  Vector uBest = Vector::Zero(n);
  Vector step = Vector::Zero(n);

  // Line 5: e_n = x3 * H (row vector) => (H^T * x3)
  e.row(n - 1) = (H.transpose() * x3).transpose();
  u(k) = std::round(e(k, k));
  double y = (e(k, k) - u(k)) / H(k, k);
  step(k) = sgnStar(y);

  for (;;) {
    const double newdist = dist(k) + y * y;
    if (newdist < bestdist) {
      if (k != 0) {
        // Case A: move down to (k - 1)-dimensional sublayer
        for (Eigen::Index i = 0; i < k; ++i) {
          e(k - 1, i) = e(k, i) - y * H(k, i);
        }
        --k;
        dist(k) = newdist;
        u(k) = std::round(e(k, k));
        y = (e(k, k) - u(k)) / H(k, k);
        step(k) = sgnStar(y);
      } else {
        // Case B: found improved lattice point at leaf k == 0
        uBest = u;
        bestdist = newdist;
        if (n == 1) {
          return {uBest, bestdist};
        }
        ++k;
        u(k) += step(k);
        y = (e(k, k) - u(k)) / H(k, k);
        step(k) = -step(k) - sgnStar(step(k));
      }
    } else {
      // Case C: prune and move up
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

/**
 * Exact K-best generalization of Agrell et al. (2002) Algorithm DECODE(H, x).
 * Unlike 1-closest, at leaf k == 0 we advance along u(0) += step(0) rather
 * than jumping immediately to k == 1 so adjacent points on the same 1-D line
 * are never missed.
 */
std::vector<std::pair<double, Vector>> decodeKBest(const Matrix& H,
                                                   const Vector& x3,
                                                   size_t kBest) {
  const Eigen::Index n = H.rows();
  if (kBest == 1) {
    auto [uBest, distSq] = decodeSingle(H, x3);
    return {{distSq, uBest}};
  }

  double bestdist = std::numeric_limits<double>::infinity();
  Eigen::Index k = n - 1;

  Vector dist = Vector::Zero(n);
  Matrix e = Matrix::Zero(n, n);
  Vector u = Vector::Zero(n);
  Vector step = Vector::Zero(n);

  std::vector<std::pair<double, Vector>> best;
  best.reserve(kBest + 1);

  e.row(n - 1) = (H.transpose() * x3).transpose();
  u(k) = std::round(e(k, k));
  double y = (e(k, k) - u(k)) / H(k, k);
  step(k) = sgnStar(y);

  for (;;) {
    const double newdist = dist(k) + y * y;
    if (newdist < bestdist) {
      if (k != 0) {
        // Case A: descend
        for (Eigen::Index i = 0; i < k; ++i) {
          e(k - 1, i) = e(k, i) - y * H(k, i);
        }
        --k;
        dist(k) = newdist;
        u(k) = std::round(e(k, k));
        y = (e(k, k) - u(k)) / H(k, k);
        step(k) = sgnStar(y);
      } else {
        // Case B: record candidate and stay on leaf level k == 0
        auto it = std::lower_bound(
            best.begin(), best.end(), newdist,
            [](const std::pair<double, Vector>& a, double val) {
              return a.first < val;
            });
        best.insert(it, {newdist, u});
        if (best.size() > kBest) {
          best.pop_back();
        }
        if (best.size() == kBest) {
          bestdist = best.back().first;
        }
        u(0) += step(0);
        y = (e(0, 0) - u(0)) / H(0, 0);
        step(0) = -step(0) - sgnStar(step(0));
      }
    } else {
      // Case C: prune and ascend
      if (k == n - 1) {
        return best;
      }
      ++k;
      u(k) += step(k);
      y = (e(k, k) - u(k)) / H(k, k);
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
  const Eigen::Index m = G2->cols();

  Matrix ortho(n, m);
  Matrix mu = Matrix::Zero(n, n);
  Vector normSq(n);

  auto computeGS = [&]() {
    for (Eigen::Index i = 0; i < n; ++i) {
      Vector v = G2->row(i).transpose();
      for (Eigen::Index j = 0; j < i; ++j) {
        mu(i, j) = G2->row(i).dot(ortho.row(j)) / normSq(j);
        v -= mu(i, j) * ortho.row(j).transpose();
      }
      ortho.row(i) = v.transpose();
      normSq(i) = v.squaredNorm();
      const double tolerance = std::numeric_limits<double>::epsilon() *
                               static_cast<double>(m) * G2->row(i).norm();
      if (!std::isfinite(normSq(i)) || normSq(i) <= tolerance * tolerance) {
        throw std::invalid_argument(
            "Lattice: generator matrix rows are linearly dependent");
      }
    }
  };

  computeGS();
  Eigen::Index k = 1;
  while (k < n) {
    for (Eigen::Index j = k - 1; j >= 0; --j) {
      if (std::abs(mu(k, j)) > 0.5) {
        const int64_t q = static_cast<int64_t>(std::llround(mu(k, j)));
        G2->row(k) -= static_cast<double>(q) * G2->row(j);
        W->row(k) -= q * W->row(j);
        computeGS();
      }
    }
    if (normSq(k) >= (delta - mu(k, k - 1) * mu(k, k - 1)) * normSq(k - 1)) {
      ++k;
    } else {
      G2->row(k).swap(G2->row(k - 1));
      W->row(k).swap(W->row(k - 1));
      computeGS();
      k = std::max<Eigen::Index>(k - 1, 1);
    }
  }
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

  Matrix G3, Q;
  for (Eigen::Index i = 0; i < n; ++i) {
    lowerTriangularQR(*G2, &G3, &Q);
    const Eigen::Index d = n - i;

    if (d > 1) {
      // Projected sublattice generator (d x d lower-triangular)
      Matrix Gsub = G3.bottomRightCorner(d, d);
      MatrixInt Wsub = MatrixInt::Identity(d, d);
      // LLL-reduce projected sublattice for fast SHORTESTVECTOR
      reduceLLL(&Gsub, &Wsub, 0.99);
      Matrix Gsub3, Qsub;
      lowerTriangularQR(Gsub, &Gsub3, &Qsub);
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
        lowerTriangularQR(*G2, &G3, &Q);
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
    : reduction_(reduction), generator_(generator) {
  const Eigen::Index n = generator_.rows();
  const Eigen::Index m = generator_.cols();
  if (n == 0 || m == 0 || n > m) {
    throw std::invalid_argument(
        "Lattice: generator matrix must be n x m with 1 <= n <= m");
  }

  reducedGenerator_ = generator_;
  MatrixInt W = MatrixInt::Identity(n, n);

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
  const Matrix R = llt.matrixU();
  const Matrix G = R.triangularView<Eigen::Upper>().solve(Matrix::Identity(n, n));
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
  return Lattice(G, reduction);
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
  // Orthogonal component residual outside span(rows(G)) (zero when n == m)
  const Vector xProj = rotation_.transpose() * x3;
  const double orthSq = (x - xProj).squaredNorm();

  // Step 5: DECODE(H3, x3)
  auto [u3, distSqInSpan] = decodeSingle(inverseLowerTriangular_, x3);
  (void)distSqInSpan;

  // Step 6: map back to original basis u = W^T * u3 and point = G^T * u
  const Vector uOrig =
      (unimodularTransform_.transpose() * u3).array().round().matrix();
  const Vector pt = generator_.transpose() * uOrig;
  const double sqDist = (x - pt).squaredNorm();
  (void)orthSq;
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
  const Eigen::Index K = static_cast<Eigen::Index>(raw.size());
  const Eigen::Index n = generator_.rows();
  const Eigen::Index m = generator_.cols();

  Matrix coords(K, n);
  Matrix pts(K, m);
  Vector sqDists(K);

  for (Eigen::Index i = 0; i < K; ++i) {
    const Vector uOrig =
        (unimodularTransform_.transpose() * raw[i].second)
            .array()
            .round()
            .matrix();
    const Vector pt = generator_.transpose() * uOrig;
    coords.row(i) = uOrig.transpose();
    pts.row(i) = pt.transpose();
    sqDists(i) = (x - pt).squaredNorm();
  }

  // A large common residual orthogonal to the lattice can erase the
  // differences between full distances. It cancels in normalized weights.
  if (raw.size() != k) {
    throw std::runtime_error("Lattice: non-finite search distance");
  }
  Vector weights(K);
  const double minDist = raw.front().first;
  double sumW = 0.0;
  for (Eigen::Index i = 0; i < K; ++i) {
    weights(i) = std::exp(-0.5 * (raw[i].first - minDist));
    sumW += weights(i);
  }
  weights /= sumW;

  return KClosestPointsResult{coords, pts, sqDists, weights};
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
  auto [u3, distSq] = decodeShortestNonzero(inverseLowerTriangular_);
  (void)distSq;
  const Vector uOrig =
      (unimodularTransform_.transpose() * u3).array().round().matrix();
  const Vector pt = generator_.transpose() * uOrig;
  return LatticePoint{uOrig, pt, pt.squaredNorm()};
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
  const char* redName = (reduction_ == LatticeReduction::None)
                            ? "None"
                            : (reduction_ == LatticeReduction::LLL ? "LLL"
                                                                   : "KZ");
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
