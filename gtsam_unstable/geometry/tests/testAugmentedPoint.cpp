/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)
 *
 * See LICENSE for the license information
 *
 * -------------------------------------------------------------------------- */

/**
 * @file testAugmentedPoint.cpp
 * @brief Tests for AugmentedPoint vector-space operations and QCQP traits.
 * @author Oluwatodimu Afolayan
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/constrained/QcqpProblem.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam_unstable/geometry/AugmentedPoint.h>

#include <Eigen/Core>
#include <stdexcept>
#include <tuple>

using namespace gtsam;

/* ************************************************************************* */
namespace augmented_point3_fixture {

using Point = AugmentedPoint<3>;
using Traits = traits<Point>;

// Dynamic wrapper inputs must be validated before conversion to fixed storage.
TEST(AugmentedPoint, DynamicCoordinates) {
  const Vector coordinates = (Vector(3) << 1.0, -2.0, 3.0).finished();
  EXPECT(Point(coordinates).vector().isApprox(coordinates));
  CHECK_EXCEPTION(Point(Vector::Zero(2)), std::invalid_argument);
  CHECK_EXCEPTION(Point(Vector::Zero(4)), std::invalid_argument);
  CHECK_EXCEPTION(Point(Matrix::Zero(1, 3)), std::invalid_argument);
}

// Verifies the additive group operations and vector-space traits.
TEST(AugmentedPoint, VectorSpace) {
  const Point origin = Point::Identity();
  const Point point(Eigen::Vector3d(1.0, -2.0, 3.0));
  const Point other(Eigen::Vector3d(4.0, 5.0, 6.0));

  // Compare Eigen vectors directly: avoids ambiguity between GTSAM's
  // assert_equal(Vector, Vector) and assert_equal(Matrix, Matrix) overloads.
  EXPECT(origin.vector().isZero(1e-12));
  EXPECT((point + other)
             .vector()
             .isApprox(point.vector() + other.vector(), 1e-12));
  EXPECT((point - other)
             .vector()
             .isApprox(point.vector() - other.vector(), 1e-12));
  EXPECT((-point).vector().isApprox(-point.vector(), 1e-12));
  EXPECT((2.0 * point).vector().isApprox(2.0 * point.vector(), 1e-12));
  EXPECT((point * 2.0).vector().isApprox(2.0 * point.vector(), 1e-12));

  const Vector tangent = Vector::Ones(3);
  const Point shifted = point + tangent;
  EXPECT(shifted.vector().isApprox(point.vector() + tangent, 1e-12));
  EXPECT(Traits::Local(point, shifted).isApprox(tangent, 1e-12));
  EXPECT(Traits::Retract(point, tangent).equals(shifted));

  CHECK_EXCEPTION(point + Vector::Zero(2), std::invalid_argument);
}

// Verifies the lifted coordinates [x, u] and the single lift equality.
TEST(AugmentedPoint, QcqpLiftAndConstraint3D) {
  const Point point(Eigen::Vector3d(1.0, -2.0, 3.0));
  const Matrix X = Traits::QcqpValue<1>(point);

  EXPECT_LONGS_EQUAL(4, Traits::QcqpVectorDim);
  EXPECT_LONGS_EQUAL(4, X.rows());
  EXPECT_LONGS_EQUAL(1, X.cols());
  const Vector expected = (Vector(4) << 1.0, -2.0, 3.0, 14.0).finished();
  EXPECT(assert_equal(expected, Vector(X.col(0)), 1e-12));

  const auto constraints = Traits::QcqpConstraints<1>();
  EXPECT_LONGS_EQUAL(1, constraints.size());
  if (constraints.size() != 1) return;

  // The tuple (A, a, b) represents X^T A X + 2 a^T X = b, i.e. x^T x - u = 0.
  const auto& [A, a, b] = constraints.front();
  Matrix expectedA = Matrix::Zero(4, 4);
  expectedA.topLeftCorner<3, 3>().setIdentity();
  const Vector expectedLinear = (Vector(4) << 0.0, 0.0, 0.0, -0.5).finished();
  EXPECT(assert_equal(expectedA, A));
  EXPECT(assert_equal(expectedLinear, a));
  EXPECT_DOUBLES_EQUAL(0.0, b, 0.0);

  // On any column, the constraint function evaluates to x^T x - u.
  auto constraintValue = [&A = A, &a = a](const Matrix& Y) {
    return (Y.transpose() * A * Y)(0, 0) + 2.0 * a.dot(Y.col(0));
  };
  EXPECT_DOUBLES_EQUAL(0.0, constraintValue(X), 1e-12);
  const Matrix arbitrary = (Matrix(4, 1) << 0.5, 2.0, -1.0, 7.0).finished();
  EXPECT_DOUBLES_EQUAL(5.25 - 7.0, constraintValue(arbitrary), 1e-12);

  // An inconsistent u, or x changed without updating u, violates it.
  Matrix inconsistentU = X;
  inconsistentU(3, 0) += 1.0;
  EXPECT_DOUBLES_EQUAL(-1.0, constraintValue(inconsistentU), 1e-12);
  Matrix staleU = X;
  staleU(0, 0) += 1.0;
  EXPECT_DOUBLES_EQUAL(3.0, constraintValue(staleU), 1e-12);

  // The same violation is reported by the collected equality factor.
  QcqpVariableConstraints variableConstraints;
  variableConstraints.add(1, Traits::QcqpConstraints<1>);
  Values lifted;
  lifted.insert(1, X);
  EXPECT_DOUBLES_EQUAL(
      0.0, variableConstraints.constraints().violationNorm(lifted), 1e-12);
  lifted.update(1, inconsistentU);
  EXPECT_DOUBLES_EQUAL(
      1.0, variableConstraints.constraints().violationNorm(lifted), 1e-12);
}

// Verifies direct recovery of x and rejection of invalid dimensions.
TEST(AugmentedPoint, QcqpRoundTripAndDimensions) {
  const Point point(Eigen::Vector3d(1.0, -2.0, 3.0));
  const Matrix X = qcqpValue<3>(point);
  EXPECT(point.equals(fromQcqpValue<3>(X)));

  // Recovery reads x directly: it neither projects u nor removes a sign, so a
  // negated lift recovers the negated point.
  Matrix otherU = X;
  otherU(3, 0) = -5.0;
  EXPECT(point.equals(Traits::FromQcqpValue<1>(otherU)));
  EXPECT(Traits::FromQcqpValue<1>(-X).equals(Point(-point.vector())));

  // The zero column is the canonical lift of the origin.
  EXPECT(
      Traits::FromQcqpValue<1>(Matrix::Zero(4, 1)).equals(Point::Identity()));
  EXPECT(assert_equal(Matrix(Matrix::Zero(4, 1)),
                      Traits::QcqpValue<1>(Point::Identity())));

  // Only 4-by-1 columns are accepted; the former 5-by-1 [h, x, u] is rejected.
  CHECK_EXCEPTION(Traits::FromQcqpValue<1>(Matrix::Zero(3, 1)),
                  std::invalid_argument);
  CHECK_EXCEPTION(Traits::FromQcqpValue<1>(Matrix::Zero(5, 1)),
                  std::invalid_argument);
  CHECK_EXCEPTION(Traits::FromQcqpValue<1>(Matrix::Zero(4, 2)),
                  std::invalid_argument);
  CHECK_EXCEPTION(Traits::FromQcqpValue<1>(Matrix::Zero(1, 4)),
                  std::invalid_argument);
}

// Every feasible column is the canonical lift of its recovered point, so the
// negated lift, which h = 1 used to exclude, is now excluded by x^T x = u.
TEST(AugmentedPoint, FeasibleColumnsAreCanonicalLifts) {
  QcqpVariableConstraints variableConstraints;
  variableConstraints.add(1, Traits::QcqpConstraints<1>);
  const auto& constraints = variableConstraints.constraints();

  for (const Eigen::Vector3d& x :
       {Eigen::Vector3d(1.0, -2.0, 3.0), Eigen::Vector3d(-0.25, 0.0, 4.0),
        Eigen::Vector3d(Eigen::Vector3d::Zero())}) {
    const Matrix X = Traits::QcqpValue<1>(Point(x));
    Values lifted;
    lifted.insert(1, X);
    EXPECT_DOUBLES_EQUAL(0.0, constraints.violationNorm(lifted), 1e-12);
    EXPECT(assert_equal(X, Traits::QcqpValue<1>(Traits::FromQcqpValue<1>(X)),
                        1e-12));

    // (-x)^T (-x) - (-u) = 2 u, which vanishes only at the origin.
    lifted.update(1, Matrix(-X));
    EXPECT_DOUBLES_EQUAL(2.0 * x.squaredNorm(),
                         constraints.violationNorm(lifted), 1e-12);
  }
}

// A cost on the raw lifted coordinates of two points, here the relative
// position x2 - x1 = delta, agrees with the recovered points on every feasible
// lift. With [h, x, u], this needed h = 1 in addition to h^2 = 1.
TEST(AugmentedPoint, RawCoordinateCostMatchesRecoveredPoints) {
  const Key key1 = 1, key2 = 2;
  const Eigen::Vector3d delta(0.5, 0.25, -1.0);

  QcqpVariableConstraints variableConstraints;
  variableConstraints.add(key1, Traits::QcqpConstraints<1>);
  variableConstraints.add(key2, Traits::QcqpConstraints<1>);
  variableConstraints.add(key1, Traits::QcqpConstraints<1>);
  EXPECT_LONGS_EQUAL(2, variableConstraints.constraints().size());

  // QCQP cost 0.5 |x2 - x1 - delta|^2, with S selecting rows 0..2.
  Matrix S = Matrix::Zero(3, 4);
  S.leftCols<3>().setIdentity();
  NonlinearFactorGraph costs;
  costs.emplace_shared<QpCost>(
      JacobianFactor(key1, -S, key2, S, delta, noiseModel::Unit::Create(3)));

  const Point p1(Eigen::Vector3d(1.0, -2.0, 3.0));
  for (const Eigen::Vector3d& x2 : {Eigen::Vector3d(p1.vector() + delta),
                                    Eigen::Vector3d(-1.0, 2.0, 0.5)}) {
    Values lifted;
    lifted.insert(key1, Traits::QcqpValue<1>(p1));
    lifted.insert(key2, Traits::QcqpValue<1>(Point(x2)));
    EXPECT_DOUBLES_EQUAL(
        0.0, variableConstraints.constraints().violationNorm(lifted), 1e-12);
    const Eigen::Vector3d recovered1 =
        Traits::FromQcqpValue<1>(lifted.at<Matrix>(key1)).vector();
    const Eigen::Vector3d recovered2 =
        Traits::FromQcqpValue<1>(lifted.at<Matrix>(key2)).vector();
    EXPECT_DOUBLES_EQUAL(0.5 * (recovered2 - recovered1 - delta).squaredNorm(),
                         costs.error(lifted), 1e-12);
  }
}

// Verifies unsupported multi-column QCQP conversions are rejected.
TEST(AugmentedPoint, RejectsUnsupportedQcqpColumns) {
  const Point point(Eigen::Vector3d(1.0, 2.0, 3.0));

  CHECK_EXCEPTION(Traits::QcqpValue<2>(point), std::invalid_argument);
  CHECK_EXCEPTION(Traits::QcqpConstraints<2>(), std::invalid_argument);
  CHECK_EXCEPTION(Traits::FromQcqpValue<2>(Matrix::Zero(4, 1)),
                  std::invalid_argument);
  CHECK_EXCEPTION(Traits::FromQcqpValue<2>(Matrix::Zero(4, 2)),
                  std::invalid_argument);
}

// Shape-based extraction from a mixed container. AugmentedPoint3 lifts have
// four rows, so they are told apart from 3-by-1 velocities. An AugmentedPoint2
// lift has three rows, the same shape as a Vector3, so extraction cannot tell
// them apart, as documented for extractQcqpValues; recover those by key.
TEST(AugmentedPoint, ShapeBasedExtractionInMixedValues) {
  const Point point(Eigen::Vector3d(1.0, -2.0, 3.0));
  const AugmentedPoint<2> planar(Eigen::Vector2d(0.5, -1.5));
  const Vector3 velocity(0.25, 0.5, -0.75);

  Values lifted;
  insertQcqpValue(1, point, lifted);
  insertQcqpValue(2, velocity, lifted);
  insertQcqpValue(3, planar, lifted);

  const Values points = extractQcqpValues<3>(lifted);
  EXPECT_LONGS_EQUAL(1, points.size());
  EXPECT(points.at<Point>(1).equals(point));

  const Values planarPoints = extractQcqpValues<2>(lifted);
  EXPECT_LONGS_EQUAL(2, planarPoints.size());
  EXPECT(planarPoints.at<AugmentedPoint<2>>(3).equals(planar));
  EXPECT(planarPoints.exists(2));  // The velocity matches by shape only.

  const Values velocities = extractQcqpValues<Vector3>(lifted);
  EXPECT_LONGS_EQUAL(2, velocities.size());
  EXPECT(assert_equal(velocity, velocities.at<Vector3>(2)));
  EXPECT(!velocities.exists(1));

  EXPECT(fromQcqpValue<2>(lifted.at<Matrix>(3)).equals(planar));
}

}  // namespace augmented_point3_fixture
/* ************************************************************************* */

/* ************************************************************************* */
namespace augmented_point5_fixture {

// Dimensions beyond the explicit instantiations remain usable in C++.
TEST(AugmentedPoint, ArbitraryDimension) {
  const AugmentedPoint<5> point(Vector::Ones(5));
  const Matrix lifted = qcqpValue(point);
  EXPECT_LONGS_EQUAL(5, traits<AugmentedPoint<5>>::dimension);
  EXPECT_LONGS_EQUAL(6, lifted.rows());
  EXPECT_DOUBLES_EQUAL(5.0, lifted(5, 0), 1e-12);
  EXPECT(point.equals(fromQcqpValue<5>(lifted)));
  EXPECT(fromQcqpValue<5>(-lifted).equals(AugmentedPoint<5>(-Vector::Ones(5))));
  CHECK_EXCEPTION(fromQcqpValue<5>(Matrix::Zero(7, 1)), std::invalid_argument);
}

// The smallest dimension has the lift [x, x^2] and one equality.
TEST(AugmentedPoint, OneDimensionalLift) {
  using Point1 = AugmentedPoint<1>;
  const Point1 point(Vector1(-3.0));
  const Matrix lifted = qcqpValue(point);
  EXPECT(assert_equal(Matrix((Matrix(2, 1) << -3.0, 9.0).finished()), lifted));
  EXPECT_LONGS_EQUAL(1, traits<Point1>::QcqpConstraints<1>().size());
  EXPECT(point.equals(fromQcqpValue<1>(lifted)));
}

}  // namespace augmented_point5_fixture
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
