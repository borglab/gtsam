/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   testLattice.cpp
 *  @brief  Unit tests for gtsam::Lattice (Schnorr-Euchner DECODE, LLL, KZ, MLAMBDA).
 *  @date   December 12, 2026
 **/

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Lattice.h>
#include <gtsam/base/tests/LatticeScenarios.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace gtsam;

/* ************************************************************************* */
namespace lattice_fixture {

constexpr LatticeReduction reductions[] = {
    LatticeReduction::None, LatticeReduction::LLL, LatticeReduction::KZ,
    LatticeReduction::MLAMBDA};

Matrix randomGenerator(Eigen::Index n, Eigen::Index m, uint64_t seed) {
  std::mt19937_64 rng(seed);
  std::normal_distribution<double> dist(0.0, 1.0);
  Matrix G(n, m);
  for (Eigen::Index r = 0; r < n; ++r) {
    for (Eigen::Index c = 0; c < m; ++c) {
      G(r, c) = dist(rng);
    }
  }
  return G;
}

// All three construction paths default to MLAMBDA and keep LLL available.
TEST(Lattice, DefaultReduction) {
  const Matrix2 matrix{{4.0, 1.0}, {1.0, 2.0}};
  EXPECT(Lattice(matrix).reduction() == LatticeReduction::MLAMBDA);
  EXPECT(Lattice::FromCovariance(matrix).reduction() ==
         LatticeReduction::MLAMBDA);
  EXPECT(Lattice::FromInformation(matrix).reduction() ==
         LatticeReduction::MLAMBDA);
  EXPECT(Lattice(matrix, LatticeReduction::LLL).reduction() ==
         LatticeReduction::LLL);
}

// Dependent rows must fail before a zero pivot can stall reduction.
TEST(Lattice, RejectDependentRows) {
  for (const auto reduction : reductions) {
    CHECK_EXCEPTION(Lattice(Matrix2::Ones(), reduction), std::invalid_argument);
    CHECK_EXCEPTION(Lattice(Matrix2::Zero(), reduction), std::invalid_argument);
  }
}

// Non-finite targets cannot produce a valid candidate list.
TEST(Lattice, RejectNonfiniteTarget) {
  const Lattice lattice(Matrix2::Identity());
  const Vector2 x{0.0, std::numeric_limits<double>::quiet_NaN()};
  CHECK_EXCEPTION(lattice.closestPoint(x), std::invalid_argument);
  CHECK_EXCEPTION(lattice.kClosestPoints(x, 2), std::invalid_argument);
}

// A projected basis change must preserve size reduction in earlier columns.
TEST(Lattice, KzSizeReduction) {
  const Matrix3 generator{{1.0, 0.0, 0.0},
                          {0.4, 1.0, 0.0},
                          {-0.4, 0.499, 0.865}};
  const Lattice lattice(generator, LatticeReduction::KZ);
  EXPECT(lattice.isKzReduced());
  EXPECT(lattice.reducedGenerator().isApprox(
      lattice.unimodularTransform() * generator, 1e-12));
}

// Rescaling the generator must not turn a shortest vector into the origin.
TEST(Lattice, SmallShortestVector) {
  const Matrix2 generator = Vector2{2e-9, 6e-10}.asDiagonal();
  const Lattice lattice(generator, LatticeReduction::None);
  const auto shortest = lattice.shortestVector();
  EXPECT_DOUBLES_EQUAL(0.0, shortest.coordinates(0), 0.0);
  EXPECT_DOUBLES_EQUAL(1.0, std::abs(shortest.coordinates(1)), 0.0);
  EXPECT_DOUBLES_EQUAL(3.6e-19, shortest.squaredDistance, 1e-30);
}

// Orthogonal offsets change full distances but cancel in normalized weights.
TEST(Lattice, OrthogonalResidualWeights) {
  const Lattice lattice(Matrix12{{1.0, 0.0}});
  const auto inSpan = lattice.kClosestPoints(Vector2{0.1, 0.0}, 3);
  const auto offset = lattice.kClosestPoints(Vector2{0.1, 1e9}, 3);
  EXPECT(equal_with_abs_tol(inSpan.coordinates, offset.coordinates, 1e-12));
  EXPECT(equal_with_abs_tol(inSpan.weights, offset.weights, 1e-12));
  EXPECT(inSpan.weights(0) > inSpan.weights(1));
  EXPECT_DOUBLES_EQUAL(1e18, offset.squaredDistances(0), 1.0);
}

// Verifies unimodularity, QR factorization identities, and reduction predicates
// for all strategies on both square and rectangular (n < m) lattices.
TEST(Lattice, BasisReductionIdentities) {
  for (const auto& dims : std::vector<std::pair<int, int>>{{4, 4}, {5, 7}, {8, 8}}) {
    const Matrix G = randomGenerator(dims.first, dims.second, 100 + dims.first);
    for (const LatticeReduction red : reductions) {
      const Lattice lat(G, red);
      const Matrix& W = lat.unimodularTransform();
      const Matrix& G2 = lat.reducedGenerator();
      const Matrix& G3 = lat.lowerTriangular();
      const Matrix& Q = lat.rotation();
      const Matrix& H3 = lat.inverseLowerTriangular();

      // W is exact integer unimodular (|det W| == 1)
      EXPECT(assert_equal(Matrix(W.array().round().matrix()), W, 1e-12));
      EXPECT_DOUBLES_EQUAL(1.0, std::abs(W.determinant()), 1e-9);

      // G_2 == W * G == G_3 * Q, Q * Q^T == I_n, H_3 * G_3 == I_n
      const Matrix identity = Matrix::Identity(dims.first, dims.first);
      EXPECT(assert_equal(Matrix(W * G), G2, 1e-9));
      EXPECT(assert_equal(Matrix(G3 * Q), G2, 1e-9));
      EXPECT(assert_equal(identity, Matrix(Q * Q.transpose()), 1e-9));
      EXPECT(assert_equal(identity, Matrix(H3 * G3), 1e-9));

      // Diagonal of G_3 is strictly positive
      for (int i = 0; i < dims.first; ++i) {
        EXPECT(G3(i, i) > 0.0);
      }

      if (red == LatticeReduction::LLL) {
        EXPECT(lat.isLllReduced(0.99, 1e-8));
      } else if (red == LatticeReduction::KZ) {
        EXPECT(lat.isLllReduced(0.75, 1e-8));
        EXPECT(lat.isKzReduced(1e-7));
      }
    }
  }
}

// Verifies closestPoint and kClosestPoints against brute-force enumeration on
// a sheared 3D lattice, and checks exact agreement across all strategies.
TEST(Lattice, ClosestAndKClosestVsBruteForce) {
  Matrix G(3, 3);
  G << 1.0, 0.0, 0.0,
       2.3, 0.35, 0.0,
      -1.7, 0.8, 0.25;

  Vector x(3);
  x << 1.42, -0.37, 0.61;

  // Brute-force enumeration centered around continuous solution G^{-T} x
  const Vector uCenter =
      (G.transpose().inverse() * x).array().round().matrix();
  std::vector<std::pair<double, Vector>> bf;
  for (int d0 = -20; d0 <= 20; ++d0) {
    for (int d1 = -20; d1 <= 20; ++d1) {
      for (int d2 = -20; d2 <= 20; ++d2) {
        Vector u(3);
        u << uCenter(0) + d0, uCenter(1) + d1, uCenter(2) + d2;
        const double d2val = (x - G.transpose() * u).squaredNorm();
        bf.emplace_back(d2val, u);
      }
    }
  }
  std::sort(bf.begin(), bf.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  const size_t K = 12;
  for (const LatticeReduction red : reductions) {
    const Lattice lat(G, red);
    const LatticePoint best = lat.closestPoint(x);
    EXPECT_DOUBLES_EQUAL(bf[0].first, best.squaredDistance, 1e-10);
    EXPECT(equal_with_abs_tol(bf[0].second, best.coordinates, 1e-12));

    const KClosestPointsResult kres = lat.kClosestPoints(x, K);
    EXPECT_LONGS_EQUAL(static_cast<long>(K), static_cast<long>(kres.size()));
    EXPECT_DOUBLES_EQUAL(1.0, kres.weights.sum(), 1e-12);
    for (size_t i = 0; i < K; ++i) {
      EXPECT_DOUBLES_EQUAL(bf[i].first, kres.squaredDistances(i), 1e-10);
      EXPECT(equal_with_abs_tol(bf[i].second,
                                kres.coordinates.row(i).transpose(), 1e-12));
    }
  }
}

// The single-candidate path returns the origin with unit weight. Keep
// distinct tied neighbors when a better candidate replaces the worst slot.
TEST(Lattice, SingleAndTiedCandidates) {
  const Lattice lattice(Matrix2::Identity());
  const auto single = lattice.kClosestPoints(Vector2::Zero(), 1);
  EXPECT_LONGS_EQUAL(1, static_cast<long>(single.size()));
  EXPECT_DOUBLES_EQUAL(1.0, single.weights(0), 0.0);
  EXPECT(single.coordinates.isZero());

  const auto result = lattice.kClosestPoints(Vector2::Zero(), 5);
  EXPECT_LONGS_EQUAL(5, static_cast<long>(result.size()));
  EXPECT(result.coordinates.isApprox(result.points));
  EXPECT_DOUBLES_EQUAL(0.0, result.squaredDistances(0), 0.0);
  for (Eigen::Index i = 1; i < 5; ++i) {
    EXPECT_DOUBLES_EQUAL(1.0, result.squaredDistances(i), 0.0);
    EXPECT_DOUBLES_EQUAL(result.weights(1), result.weights(i), 1e-14);
    for (Eigen::Index j = 0; j < i; ++j) {
      EXPECT(!result.coordinates.row(i).isApprox(result.coordinates.row(j)));
    }
  }
}

// Verifies 1-D edge case and rectangular (n < m) closest-point search.
TEST(Lattice, OneDimensionalAndRectangular) {
  Matrix G1(1, 1);
  G1 << 2.5;
  const Lattice lat1(G1, LatticeReduction::KZ);
  Vector x1(1);
  x1 << 6.4;
  const KClosestPointsResult r1 = lat1.kClosestPoints(x1, 3);
  // Closest multiples of 2.5 to 6.4 are 7.5 (u=3), 5.0 (u=2), 10.0 (u=4)
  EXPECT_DOUBLES_EQUAL(3.0, r1.coordinates(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(2.0, r1.coordinates(1, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(4.0, r1.coordinates(2, 0), 1e-12);

  // Rectangular 3 x 5 lattice: LLL and KZ must give identical K-closest points
  const Matrix Grect = randomGenerator(3, 5, 77);
  Vector x5(5);
  x5 << 0.4, -1.2, 2.1, -0.7, 0.9;
  const Lattice latLll(Grect, LatticeReduction::LLL);
  const Lattice latKz(Grect, LatticeReduction::KZ);
  const auto kLll = latLll.kClosestPoints(x5, 8);
  const auto kKz = latKz.kClosestPoints(x5, 8);
  const Lattice mlambda(Grect, LatticeReduction::MLAMBDA);
  EXPECT(kLll.equals(mlambda.kClosestPoints(x5, 8), 1e-10));
  EXPECT(equal_with_abs_tol(kLll.squaredDistances, kKz.squaredDistances, 1e-10));
}

// Verifies shortestVector on the hexagonal A2 lattice and checks that KZ's
// first basis vector achieves the exact shortest vector norm.
TEST(Lattice, ShortestVectorAndKzMinimality) {
  // Sheared basis for the hexagonal A2 lattice (true shortest norm^2 = 1.0)
  Matrix Ghex(2, 2);
  Ghex << 1.0, 0.0,
          0.5, std::sqrt(3.0) / 2.0;
  Matrix shear(2, 2);
  shear << 3.0, 2.0,
           1.0, 1.0;  // det = 1
  const Matrix Gsheared = shear * Ghex;

  const Lattice latNone(Gsheared, LatticeReduction::None);
  const Lattice latKz(Gsheared, LatticeReduction::KZ);

  const LatticePoint svNone = latNone.shortestVector();
  const LatticePoint svKz = latKz.shortestVector();
  EXPECT_DOUBLES_EQUAL(1.0, svNone.squaredDistance, 1e-10);
  EXPECT_DOUBLES_EQUAL(1.0, svKz.squaredDistance, 1e-10);
  // First diagonal of KZ lower-triangular G_3 equals shortest vector length
  EXPECT_DOUBLES_EQUAL(1.0, latKz.lowerTriangular()(0, 0), 1e-10);
}

// Verifies FromCovariance and FromInformation solve identical integer least
// squares problems min_{u in Z^n} (u - uHat)^T Q^{-1} (u - uHat).
TEST(Lattice, FromCovarianceAndInformationILS) {
  const Matrix A = randomGenerator(6, 6, 42);
  const Matrix Q = A * A.transpose() + 0.05 * Matrix::Identity(6, 6);
  const Matrix Lambda = Q.inverse();

  Vector uHat(6);
  uHat << 1.3, -2.7, 0.45, 4.1, -0.85, 2.2;

  const Lattice latCovLll = Lattice::FromCovariance(Q, LatticeReduction::LLL);
  const Lattice latCovKz = Lattice::FromCovariance(Q, LatticeReduction::KZ);
  const Lattice latInfoKz = Lattice::FromInformation(Lambda, LatticeReduction::KZ);

  const auto r1 = latCovLll.kClosestIntegers(uHat, 10);
  const auto r2 = latCovKz.kClosestIntegers(uHat, 10);
  const auto r3 = latInfoKz.kClosestIntegers(uHat, 10);
  const auto mlambda =
      Lattice::FromInformation(Lambda, LatticeReduction::MLAMBDA);
  EXPECT(r3.equals(mlambda.kClosestIntegers(uHat, 10), 1e-9));

  EXPECT(equal_with_abs_tol(r1.squaredDistances, r2.squaredDistances, 1e-9));
  EXPECT(equal_with_abs_tol(r2.squaredDistances, r3.squaredDistances, 1e-9));
  EXPECT(equal_with_abs_tol(r1.coordinates, r2.coordinates, 1e-12));

  // Verify squared distance matches exact Mahalanobis quadratic form
  for (int i = 0; i < 10; ++i) {
    const Vector du = r2.coordinates.row(i).transpose() - uHat;
    const double expectedSq = du.transpose() * Lambda * du;
    EXPECT_DOUBLES_EQUAL(expectedSq, r2.squaredDistances(i), 1e-9);
  }
}

// A direct L^T D L reference gives pivot order (3,0,2,1). Swaps at 0 and
// 2 have ratios 0.865 and 0.210. Greedy selection swaps at 2, 1, 0, then 1.
TEST(Lattice, MLambdaGreedyReduction) {
  const Matrix4 covariance{{147, 26, -20, 122},
                           {26, 138, 157, -44},
                           {-20, 157, 205, -81},
                           {122, -44, -81, 188}};
  const Matrix4 expectedW{
      {0, 1, 1, -1}, {1, 1, 1, 1}, {-1, -1, -1, 0}, {-2, 0, 1, -1}};
  const auto lattice =
      Lattice::FromCovariance(covariance, LatticeReduction::MLAMBDA);
  EXPECT(lattice.unimodularTransform().isApprox(expectedW, 0.0));
  const Matrix& H = lattice.inverseLowerTriangular();
  const Matrix4 originalRoot = H * expectedW;
  EXPECT(covariance.isApprox(originalRoot.transpose() * originalRoot, 1e-12));
  EXPECT(lattice.reducedGenerator().isApprox(
      lattice.lowerTriangular() * lattice.rotation(), 1e-12));
  // The final lazy pass bounds every entry of the unit lower factor L.
  for (Eigen::Index i = 1; i < H.rows(); ++i) {
    EXPECT(H.row(i).head(i).cwiseAbs().maxCoeff() <= 0.5 * H(i, i) + 1e-12);
  }
}

// Reject an integer shear outside the exact range of the public transform.
TEST(Lattice, MLambdaTransformOverflow) {
  const Matrix2 covariance{{2e34, 1e17}, {1e17, 1.0}};
  CHECK_EXCEPTION(
      Lattice::FromCovariance(covariance, LatticeReduction::MLAMBDA),
      std::overflow_error);
}

// A sharp variance contrast tests coordinate recovery and repeated searches.
TEST(Lattice, CorrelatedAmbiguities) {
  for (const auto n : {6, 10, 16}) {
    const auto [covariance, estimate] =
        lattice_scenarios::gnssLike(n, 41 + n, 1e6);
    const auto baseline =
        Lattice::FromCovariance(covariance, LatticeReduction::LLL);
    const auto expected = baseline.kClosestIntegers(estimate, 5);
    const auto shortest = baseline.shortestVector();
    for (const auto reduction : reductions) {
      if (reduction == LatticeReduction::None && n > 6) continue;
      const auto lattice = Lattice::FromCovariance(covariance, reduction);
      const auto result = lattice.kClosestIntegers(estimate, 5);
      EXPECT(expected.equals(result, 1e-8));
      EXPECT(lattice.closestInteger(estimate).coordinates.isApprox(
          expected.coordinates.row(0).transpose(), 0.0));
      EXPECT_DOUBLES_EQUAL(shortest.squaredDistance,
                           lattice.shortestVector().squaredDistance, 1e-8);
      const Matrix& W = lattice.unimodularTransform();
      EXPECT_DOUBLES_EQUAL(1.0, std::abs(W.determinant()), 1e-8);
      const Matrix root = lattice.inverseLowerTriangular() * W;
      EXPECT(covariance.isApprox(root.transpose() * root, 1e-9));
      EXPECT(lattice.reducedGenerator().isApprox(
          lattice.lowerTriangular() * lattice.rotation(), 1e-9));
    }
  }
}

// A single ambiguity still has a valid pivot and no swap candidates.
TEST(Lattice, MLambdaSingleAmbiguity) {
  const auto lattice = Lattice::FromCovariance(4.0 * Matrix1::Identity(),
                                               LatticeReduction::MLAMBDA);
  const Vector1 estimate{-1.2};
  const auto result = lattice.kClosestIntegers(estimate, 2);
  // K=1 stops at the leaf. K=2 tries two candidates and prunes the third.
  EXPECT_LONGS_EQUAL(1, internal::latticeSearchNodes(lattice, estimate, 1));
  EXPECT_LONGS_EQUAL(3, internal::latticeSearchNodes(lattice, estimate, 2));
  EXPECT_DOUBLES_EQUAL(-1.0, result.coordinates(0, 0), 0.0);
  EXPECT_DOUBLES_EQUAL(0.16, result.squaredDistances(1), 1e-12);
}

// Verify Teunissen's bootstrapped success rate on diagonal and reduced bases.
TEST(Lattice, BootstrappedSuccessRate) {
  Matrix3 cov = Matrix3::Zero();
  cov(0, 0) = 1.0;     // sigma = 1.0
  cov(1, 1) = 0.04;    // sigma = 0.2
  cov(2, 2) = 0.0025;  // sigma = 0.05
  const auto lattice = Lattice::FromCovariance(cov, LatticeReduction::None);

  const double p0 = std::erf(1.0 / (2.0 * std::sqrt(2.0) * 1.0));
  const double p1 = std::erf(1.0 / (2.0 * std::sqrt(2.0) * 0.2));
  const double p2 = std::erf(1.0 / (2.0 * std::sqrt(2.0) * 0.05));

  EXPECT_DOUBLES_EQUAL(p0 * p1 * p2, lattice.bootstrappedSuccessRate(0), 1e-12);
  EXPECT_DOUBLES_EQUAL(p1 * p2, lattice.bootstrappedSuccessRate(1), 1e-12);
  EXPECT_DOUBLES_EQUAL(p2, lattice.bootstrappedSuccessRate(2), 1e-12);
  EXPECT_DOUBLES_EQUAL(1.0, lattice.bootstrappedSuccessRate(3), 1e-12);
  CHECK_EXCEPTION(lattice.bootstrappedSuccessRate(4), std::out_of_range);

  // Reduced basis maintains monotonicity across suffixes.
  const auto reduced = Lattice::FromCovariance(cov, LatticeReduction::MLAMBDA);
  EXPECT(reduced.bootstrappedSuccessRate(0) <=
         reduced.bootstrappedSuccessRate(1) + 1e-15);
  EXPECT(reduced.bootstrappedSuccessRate(1) <=
         reduced.bootstrappedSuccessRate(2) + 1e-15);
  EXPECT_DOUBLES_EQUAL(1.0, reduced.bootstrappedSuccessRate(3), 1e-12);
}

/* ************************************************************************* */
// Verify cached suffixes match rebuilt lattices in factors and search results.
TEST(Lattice, ReducedSuffixMatchesRebuiltSubLattice) {
  Matrix3 cov;
  cov << 1.5, 0.9, -0.4,
         0.9, 0.8, -0.2,
        -0.4, -0.2, 0.25;
  const auto reduced = Lattice::FromCovariance(cov, LatticeReduction::MLAMBDA);
  const Matrix& G3 = reduced.lowerTriangular();
  Vector3 zHat;
  zHat << 1.37, -2.42, 0.18;

  for (size_t k = 0; k < 3; ++k) {
    const auto m = static_cast<Eigen::Index>(3 - k);
    const Lattice suffix = reduced.reducedSuffix(k);
    const Lattice rebuilt(G3.bottomRightCorner(m, m), LatticeReduction::None);
    EXPECT(assert_equal(rebuilt.lowerTriangular(), suffix.lowerTriangular(),
                        1e-12));
    EXPECT(assert_equal(rebuilt.inverseLowerTriangular(),
                        suffix.inverseLowerTriangular(), 1e-12));
    const Vector zTail = zHat.tail(m);
    const auto kSuffix = suffix.kClosestIntegers(zTail, 2);
    const auto kRebuilt = rebuilt.kClosestIntegers(zTail, 2);
    EXPECT(assert_equal(kRebuilt.coordinates, kSuffix.coordinates, 1e-12));
    EXPECT(assert_equal(kRebuilt.squaredDistances, kSuffix.squaredDistances,
                        1e-12));
  }
  CHECK_EXCEPTION(reduced.reducedSuffix(3), std::out_of_range);
}

}  // namespace lattice_fixture
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
