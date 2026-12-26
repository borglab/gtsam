/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testCholesky.cpp
 * @author  Richard Roberts
 * @date    Nov 5, 2010
 */

#include <gtsam/base/debug.h>
#include <gtsam/base/cholesky.h>
#include <CppUnitLite/TestHarness.h>

#include <Eigen/Cholesky>
#include <cmath>
#include <limits>

using namespace gtsam;
using namespace std;

/* ************************************************************************* */
TEST(cholesky, choleskyPartial0) {

  // choleskyPartial should only use the upper triangle, so this represents a
  // symmetric matrix.
  Matrix ABC{//
             {4.0375, 3.4584, 3.5735},
             {0., 4.7267, 3.8423},
             {0., 0., 5.1600}};

  // Test passing 0 frontals to partialCholesky
  Matrix RSL(ABC);
  choleskyPartial(RSL, 0);
  EXPECT(assert_equal(ABC, RSL, 1e-9));
}

/* ************************************************************************* */
TEST(cholesky, choleskyPartial) {
  // clang-format off
  Matrix ABC{{4.0375,   3.4584,   3.5735,   2.4815,   2.1471,   2.7400,   2.2063},
                 {0.,   4.7267,   3.8423,   2.3624,   2.8091,   2.9579,   2.5914},
                 {0.,       0.,   5.1600,   2.0797,   3.4690,   3.2419,   2.9992},
                 {0.,       0.,       0.,   1.8786,   1.0535,   1.4250,   1.3347},
                 {0.,       0.,       0.,       0.,   3.0788,   2.6283,   2.3791},
                 {0.,       0.,       0.,       0.,       0.,   2.9227,   2.4056},
                 {0.,       0.,       0.,       0.,       0.,       0.,   2.5776}};
  // clang-format on

  // Do partial Cholesky on 3 frontal scalar variables
  Matrix RSL(ABC);
  choleskyPartial(RSL, 3);

  // See the function comment for choleskyPartial, this decomposition should hold.
  Matrix R1 = RSL.transpose();
  Matrix R2 = RSL;
  R1.block(3, 3, 4, 4).setIdentity();

  R2.block(3, 3, 4, 4) = R2.block(3, 3, 4, 4).selfadjointView<Eigen::Upper>();

  Matrix actual = R1 * R2;

  Matrix expected = ABC.selfadjointView<Eigen::Upper>();
  EXPECT(assert_equal(expected, actual, 1e-9));
}

/* ************************************************************************* */
// Verifies that every pivot is checked, including a weak non-final pivot, in
// representative variable orders, while usable ill-conditioned pivots pass.
TEST(cholesky, NearRankDeficientCholesky) {
  constexpr double usableCorrelation = 1.0 - 1e-10;
  Matrix usable{{1.0, usableCorrelation, 0.0},
                {usableCorrelation, 1.0, 0.0},
                {0.0, 0.0, 1.0}};
  EXPECT(choleskyPartial(usable, 3));

  constexpr double correlation = 1.0 - 1e-13;
  Matrix matrix{{1.0, correlation, 0.0},
                {correlation, 1.0, 0.0},
                {0.0, 0.0, 1.0}};
  Matrix factor = matrix;
  EXPECT(!choleskyPartial(factor, 3));

  Matrix permutation{{0.0, 0.0, 1.0},
                     {0.0, 1.0, 0.0},
                     {1.0, 0.0, 0.0}};
  Matrix permuted = permutation * matrix * permutation.transpose();
  EXPECT(!choleskyPartial(permuted, 3));
}

/* ************************************************************************* */
// Verifies that diagonal variable scaling does not cause a false rejection.
TEST(cholesky, choleskyPartialScaleInvariant) {
  Matrix matrix{{2.0, 0.5}, {0.5, 1.0}};
  Matrix diagonalScale{{1e-5, 0.0}, {0.0, 1.0}};
  Matrix scaled = diagonalScale * matrix * diagonalScale;

  Eigen::LLT<Matrix, Eigen::Upper> rawCholesky(scaled);
  CHECK(rawCholesky.info() == Eigen::Success);
  EXPECT(rawCholesky.rcond() <
         std::sqrt(std::numeric_limits<double>::epsilon()));

  EXPECT(choleskyPartial(matrix, 2));
  const Matrix expectedScaled = scaled;
  EXPECT(choleskyPartial(scaled, 2));
  const Matrix scaledR = scaled.triangularView<Eigen::Upper>();
  EXPECT(assert_equal(expectedScaled, scaledR.transpose() * scaledR, 1e-9));

  Matrix scaledDown{{1e-40}};
  Matrix scaledUp{{1e40}};
  EXPECT(choleskyPartial(scaledDown, 1));
  EXPECT(choleskyPartial(scaledUp, 1));
}

/* ************************************************************************* */
TEST(cholesky, BadScalingSVD) {
  Matrix A{{1.0, 0.0}, {0.0, 1e-40}};

  Matrix U, V;
  Vector S;
  gtsam::svd(A, U, S, V);

  double expectedCondition = 1e40;
  double actualCondition = S(0) / S(1);

  DOUBLES_EQUAL(expectedCondition, actualCondition, 1e30);
}

/* ************************************************************************* */
TEST(cholesky, underconstrained) {
  Matrix L(6,6); L <<
    1,  0,  0,  0,  0,  0,
    1.11177808157954,  1.06204809504665,  0.507342638873381,  1.34953401829486,  1,  0,
    0.155864888199928,  1.10933048588373,  0.501255576961674,  1,  0,  0,
    1.12108665967793,  1.01584408366945,  1,  0,  0,  0,
    0.776164062474843,  0.117617236580373,  -0.0236628691347294,  0.814118199972143,  0.694309975328922,  1,
    0.1197220685104,  1,  0,  0,  0,  0;
  Matrix D1(6,6); D1 <<
    0.814723686393179,  0,  0,  0,  0,  0,
    0,  0.811780089277421,  0,  0,  0,  0,
    0,  0,  1.82596950680844,  0,  0,  0,
    0,  0,  0,  0.240287537694585,  0,  0,
    0,  0,  0,  0,  1.34342584865901,  0,
    0,  0,  0,  0,  0,  1e-14;
  Matrix D2(6,6); D2 <<
    0.814723686393179,  0,  0,  0,  0,  0,
    0,  0.811780089277421,  0,  0,  0,  0,
    0,  0,  1.82596950680844,  0,  0,  0,
    0,  0,  0,  0.240287537694585,  0,  0,
    0,  0,  0,  0,  0,  0,
    0,  0,  0,  0,  0,  0;
  Matrix D3(6,6); D3 <<
    0.814723686393179,  0,  0,  0,  0,  0,
    0,  0.811780089277421,  0,  0,  0,  0,
    0,  0,  1.82596950680844,  0,  0,  0,
    0,  0,  0,  0.240287537694585,  0,  0,
    0,  0,  0,  0,  -0.5,  0,
    0,  0,  0,  0,  0,  -0.6;

  Matrix A1 = L * D1 * L.transpose();
  Matrix A2 = L * D2 * L.transpose();
  Matrix A3 = L * D3 * L.transpose();

  LONGS_EQUAL(long(false), long(choleskyPartial(A1, 6)));
  LONGS_EQUAL(long(false), long(choleskyPartial(A2, 6)));
  LONGS_EQUAL(long(false), long(choleskyPartial(A3, 6)));
}

/* ************************************************************************* */
// Returns whether careful Cholesky accepts A = J' * J and gives rows R with
// R' * R = A, in upper trapezoidal form with a positive diagonal. Entries may
// differ by roundoff relative to their variables.
static bool carefulSquareRoot(const Matrix& J, size_t* rank) {
  const Matrix A = J.transpose() * J;
  Matrix R = A;
  const auto [rows, success] = choleskyCareful(R);
  *rank = rows;
  const Matrix top = R.topRows(rows).triangularView<Eigen::Upper>();
  const Vector scale = A.diagonal().cwiseSqrt();
  const Matrix difference = top.transpose() * top - A;
  return success && (top.diagonal().array() >= 0.0).all() &&
         (difference.array().abs() <=
          1e-10 * (scale * scale.transpose()).array())
             .all();
}

/* ************************************************************************* */
// Two rows with information about twelve variables. The roundoff that is left
// after two pivots is well above 1e-12 and must not count as more rows, nor
// show that the matrix is indefinite, in any unit.
TEST(cholesky, choleskyCarefulLowRank) {
  Matrix J(2, 12);
  for (int j = 0; j < J.cols(); ++j) {
    J.col(j) = Vector2(std::cos(1.0), std::cos(2.0 + j));
  }
  for (const double unit : {1e2, 1e5, 1e8}) {
    size_t rank;
    EXPECT(carefulSquareRoot(unit * J, &rank));
    LONGS_EQUAL(2, rank);
  }
}

/* ************************************************************************* */
// Some variables have much more information than others, about 1e15 instead of
// 1e8. The matrix is semidefinite with rank 4, but taking the pivots in order
// leaves a clearly negative one.
TEST(cholesky, choleskyCarefulLargeRange) {
  Matrix J(4, 12);
  for (int j = 0; j < J.cols(); ++j) {
    const double size = std::pow(10.0, 4.0 + j / 3.0);
    for (int i = 0; i < J.rows(); ++i)
      J(i, j) = size * std::cos(1.0 + i * (1.0 + j));
  }
  size_t rank;
  EXPECT(carefulSquareRoot(J, &rank));
  LONGS_EQUAL(4, rank);
}

/* ************************************************************************* */
// Information that is weak next to that of other variables still counts, and so
// does a weak difference between two variables.
TEST(cholesky, choleskyCarefulMixedScales) {
  const Matrix J{{1e6, 1e6, 0.0, 0.0}, {0.0, 0.0, 1e-3, 1e-3}};
  size_t rank;
  EXPECT(carefulSquareRoot(J, &rank));
  LONGS_EQUAL(2, rank);

  Matrix difference{{1e4, 1e4}, {1e4, 1e4 + 1e-8}};
  EXPECT(choleskyCareful(difference) == std::make_pair(size_t(2), true));
}

/* ************************************************************************* */
// A positive definite matrix keeps all of its information if the smallest pivot
// is well above roundoff, also if the entries are small or large.
TEST(cholesky, choleskyCarefulPositiveDefinite) {
  const Matrix small{{1e-2, 1e3}, {0.0, 1e-3}};
  const Matrix large{{1e8, 1e8}, {0.0, 1e2}};
  for (const Matrix& J : {small, large}) {
    size_t rank;
    EXPECT(carefulSquareRoot(J, &rank));
    LONGS_EQUAL(2, rank);
  }
}

/* ************************************************************************* */
// A pivot is roundoff if it is tiny, or if using it would take much more from
// another variable than that has left.
TEST(cholesky, choleskyCarefulRoundoff) {
  Matrix tiny{{1e-13, 0.0}, {0.0, 0.0}};
  EXPECT(choleskyCareful(tiny) == std::make_pair(size_t(0), true));

  // Next to 1e14, an entry of 1e-2 is roundoff, too
  Matrix amplified{{1e14, 0.0, 0.0}, {0.0, 1e-9, 1e-2}, {0.0, 1e-2, 0.0}};
  EXPECT(choleskyCareful(amplified) == std::make_pair(size_t(1), true));

  // Here, 1e-5 is roundoff of the second variable, but the last pivot is not
  Matrix weak{{1e14, 1e14, 0.0}, {1e14, 1e14, 1e-5}, {0.0, 1e-5, 4e-6}};
  EXPECT(choleskyCareful(weak) == std::make_pair(size_t(2), true));
  EXPECT_DOUBLES_EQUAL(2e-3, weak(1, 2), 1e-9);
}

/* ************************************************************************* */
// Roundoff in variables that had their pivot is not lost information, however
// large it is. Here, it is about 1, and the second pivot is close to roundoff.
TEST(cholesky, choleskyCarefulRoundoffOfPivots) {
  const double a = 1e16 / 3.0, b = 1e16 / 7.0, c = b * b / a;
  Matrix A{{a, b, 0.0}, {b, c * (1.0 + 0x1p-47), 0.0}, {0.0, 0.0, 0.0}};
  EXPECT(choleskyCareful(A) == std::make_pair(size_t(2), true));
}

/* ************************************************************************* */
// Indefinite matrices are reported, whichever entries show it.
TEST(cholesky, choleskyCarefulIndefinite) {
  Matrix negative{{1.0, 0.0}, {0.0, -1.0}};
  EXPECT(!choleskyCareful(negative).second);

  // Only the off-diagonal entries show that this one is indefinite
  Matrix product{{0.0, 5.0}, {5.0, 0.0}};
  EXPECT(!choleskyCareful(product).second);

  // A negative pivot down to -0.1 counts as roundoff
  Matrix roundoff{{1.0, 0.0}, {0.0, -1e-9}};
  EXPECT(choleskyCareful(roundoff) == std::make_pair(size_t(1), true));
}

/* ************************************************************************* */
// Small entries also show that a matrix is indefinite, if its diagonal is too
// small for them. Other variables with more information do not hide that.
TEST(cholesky, choleskyCarefulSmallIndefinite) {
  for (const double scale : {1.0, 10.0}) {
    for (const double other : {0.0, 1.0, 1e10}) {
      Matrix A = Matrix::Zero(3, 3);
      A.topLeftCorner(2, 2) = scale * Matrix2{{0.02, 0.09}, {0.09, 0.02}};
      A(2, 2) = other;
      EXPECT(!choleskyCareful(A).second);
    }
  }
}

/* ************************************************************************* */
// Next to entries of 1e16, a rest of -18 is roundoff. But if a pivot is close
// to roundoff as well, here 1000, the rest can hide lost information.
TEST(cholesky, choleskyCarefulLargeRoundoff) {
  for (const double pivot : {0.0, 1000.0}) {
    Matrix A = Matrix::Zero(4, 4);
    A.topLeftCorner(2, 2) = Matrix{{1e16, 1e16}, {1e16, 1e16 + pivot}};
    A.bottomRightCorner(2, 2) = Matrix{{1e16, 1e16}, {1e16, 1e16 - 18.0}};
    EXPECT(choleskyCareful(A).second == (pivot == 0.0));
  }
}

/* ************************************************************************* */
// No pivot at all, for sizes with and without blocking in Eigen.
TEST(cholesky, choleskyCarefulZero) {
  for (const int n : {3, 100}) {
    Matrix zero = Matrix::Zero(n, n);
    EXPECT(choleskyCareful(zero) == std::make_pair(size_t(0), true));
    EXPECT(zero.isZero(0.0));
  }
}

/* ************************************************************************* */
// Factoring only the upper-left submatrix, here of rank 1, updates the rest.
TEST(cholesky, choleskyCarefulOrder) {
  const Matrix RS{{1.0, 2.0, 3.0, 4.0}};
  const Matrix L{{5.0, 1.0}, {1.0, 7.0}};
  Matrix ABC = RS.transpose() * RS;
  ABC.bottomRightCorner(2, 2) += L;

  EXPECT(choleskyCareful(ABC, 2) == std::make_pair(size_t(1), true));
  Matrix expected = Matrix::Zero(4, 4);
  expected.topRows(1) = RS;
  expected.bottomRightCorner(2, 2) = L;
  const Matrix actual = ABC.selfadjointView<Eigen::Upper>();
  const Matrix symmetric = expected.selfadjointView<Eigen::Upper>();
  EXPECT(assert_equal(symmetric, actual, 1e-9));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
