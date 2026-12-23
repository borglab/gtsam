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
 * @file testKnownLandmarkSquaredRangeFactor.cpp
 * @brief Tests for KnownLandmarkSquaredRangeFactor, including QCQP conversion.
 * @author Oluwatodimu Afolayan
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/constrained/QcqpProblem.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/factorTesting.h>
#include <gtsam_unstable/slam/KnownLandmarkSquaredRangeFactor.h>

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>

using namespace gtsam;

/* ************************************************************************* */
namespace point2_fixture {

using Point = Eigen::Matrix<double, 2, 1>;
using Factor = KnownLandmarkSquaredRangeFactor<Point>;

const Key kKey = 3;

// Verifies the 2D residual, analytic Jacobian, and zero-residual case.
TEST(KnownLandmarkSquaredRangeFactor, Point2) {
  const Point wX(1.0, 2.0);
  const Point wL(4.0, 6.0);
  const double measuredRange = 4.0;
  const auto model = noiseModel::Unit::Create(1);

  const Factor factor(kKey, wL, measuredRange, model);

  Matrix H;
  const Vector actual = factor.evaluateError(wX, H);
  const Vector expected = Vector1(9.0);

  EXPECT(assert_equal(expected, actual));
  EXPECT_LONGS_EQUAL(1, H.rows());
  EXPECT_LONGS_EQUAL(2, H.cols());

  Matrix expectedH(1, 2);
  expectedH << -6.0, -8.0;
  EXPECT(assert_equal(expectedH, H));

  const Factor exactFactor(kKey, wL, 5.0, model);
  EXPECT(assert_equal(Vector1::Zero(), exactFactor.evaluateError(wX)));

  Values values;
  values.insert(kKey, wX);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-7, 1e-5);
}

// Verifies that dynamically sized 2D landmarks are accepted after validation.
TEST(KnownLandmarkSquaredRangeFactor, AcceptsDynamicLandmark2D) {
  Vector wL(2);
  wL << 4.0, 6.0;
  const Point wX(1.0, 2.0);
  const auto model = noiseModel::Unit::Create(1);

  const Factor factor(kKey, wL, 4.0, model);
  EXPECT(assert_equal(Vector1(9.0), factor.evaluateError(wX)));
  const Factor expression(kKey, Point::Zero(), 1.0, model);
  EXPECT(assert_equal(Vector1(4.0), expression.evaluateError(wX)));
}

// Verifies that short and long 2D landmark vectors throw before Eigen
// conversion.
TEST(KnownLandmarkSquaredRangeFactor, RejectsWrongLandmarkDimension2D) {
  const auto model = noiseModel::Unit::Create(1);
  const Vector tooShort = Vector::Zero(1);
  const Vector tooLong = Vector::Zero(3);

  CHECK_EXCEPTION(Factor(kKey, tooShort, 4.0, model), std::invalid_argument);
  CHECK_EXCEPTION(Factor(kKey, tooLong, 4.0, model), std::invalid_argument);
  CHECK_EXCEPTION(Factor(kKey, Matrix::Zero(1, 2), 4.0, model),
                  std::invalid_argument);
}

}  // namespace point2_fixture
/* ************************************************************************* */

/* ************************************************************************* */
namespace point3_fixture {

using Point = Eigen::Matrix<double, 3, 1>;
using Factor = KnownLandmarkSquaredRangeFactor<Point>;

const Key kKey = 4;

// Verifies the 3D residual, analytic Jacobian, and zero-residual case.
TEST(KnownLandmarkSquaredRangeFactor, Point3) {
  const Point wX(1.0, 2.0, 3.0);
  const Point wL(3.0, 5.0, 9.0);
  const double measuredRange = 5.0;
  const auto model = noiseModel::Unit::Create(1);

  const Factor factor(kKey, wL, measuredRange, model);

  Matrix H;
  const Vector actual = factor.evaluateError(wX, H);
  const Vector expected = Vector1(24.0);

  EXPECT(assert_equal(expected, actual));
  EXPECT_LONGS_EQUAL(1, H.rows());
  EXPECT_LONGS_EQUAL(3, H.cols());

  Matrix expectedH(1, 3);
  expectedH << -4.0, -6.0, -12.0;
  EXPECT(assert_equal(expectedH, H));

  const Factor exactFactor(kKey, wL, 7.0, model);
  EXPECT(assert_equal(Vector1::Zero(), exactFactor.evaluateError(wX)));

  Values values;
  values.insert(kKey, wX);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-7, 1e-5);
}

// Verifies cloning preserves factor data and equality detects changed data.
TEST(KnownLandmarkSquaredRangeFactor, CloneAndEquals) {
  const Point wL(3.0, 5.0, 9.0);
  const auto model = noiseModel::Unit::Create(1);

  const Factor factor(kKey, wL, 5.0, model);
  const auto clone = factor.clone();

  EXPECT(factor.equals(*clone));

  Point shiftedLandmark = wL;
  shiftedLandmark(0) += 0.1;
  EXPECT(!factor.equals(Factor(kKey, shiftedLandmark, 5.0, model)));

  EXPECT(!factor.equals(Factor(kKey, wL, 5.1, model)));

  NonlinearFactorGraph graph;
  graph.push_back(clone);
  const NonlinearFactorGraph graphClone = graph.clone();
  EXPECT(std::dynamic_pointer_cast<Factor>(graphClone.at(0)) != nullptr);
}

}  // namespace point3_fixture
/* ************************************************************************* */

/* ************************************************************************* */
namespace augmented_factor1_fixture {

using VectorType = Eigen::Matrix<double, 1, 1>;
using Point = AugmentedPoint<1>;
using Factor = KnownLandmarkSquaredRangeFactor<Point>;

const Key kKey = 11;

// C++ dimensions remain unrestricted by the 2D/3D wrapper specializations.
TEST(KnownLandmarkSquaredRangeFactor, AugmentedPoint1D) {
  VectorType coordinates;
  coordinates << 2.0;
  VectorType landmark;
  landmark << 5.0;
  const Point point(coordinates);
  const auto model = noiseModel::Unit::Create(1);
  const Factor factor(kKey, landmark, 2.0, model);

  Matrix H;
  EXPECT(assert_equal(Vector1(5.0), factor.evaluateError(point, H)));
  EXPECT_LONGS_EQUAL(1, H.rows());
  EXPECT_LONGS_EQUAL(1, H.cols());
  EXPECT_DOUBLES_EQUAL(-6.0, H(0, 0), 1e-12);

  NonlinearFactorGraph graph;
  graph.push_back(std::make_shared<Factor>(factor));
  Values values;
  values.insert(kKey, point);

  const QcqpProblem qcqp(graph);
  Values lifted;
  insertQcqpValue<1>(kKey, point, lifted);
  EXPECT_LONGS_EQUAL(1, qcqp.costs().size());
  EXPECT_LONGS_EQUAL(1, qcqp.eConstraints().size());
  EXPECT_LONGS_EQUAL(2, lifted.at<Matrix>(kKey).rows());
  EXPECT_DOUBLES_EQUAL(graph.error(values), qcqp.costs().error(lifted), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.0, qcqp.eConstraints().violationNorm(lifted), 1e-12);
}

}  // namespace augmented_factor1_fixture
/* ************************************************************************* */

/* ************************************************************************* */
namespace augmented_factor2_fixture {

using VectorType = Eigen::Vector2d;
using Point = AugmentedPoint<2>;
using Factor = KnownLandmarkSquaredRangeFactor<Point>;
using EigenFactor = KnownLandmarkSquaredRangeFactor<VectorType>;

const Key kKey = 12;

// Verifies that both state types give the same residual and tangent Jacobian.
TEST(KnownLandmarkSquaredRangeFactor, AugmentedPoint2DResidualAndJacobian) {
  const VectorType coordinates(1.0, 2.0);
  const VectorType landmark(4.0, 6.0);
  const Point point(coordinates);
  const auto model = noiseModel::Unit::Create(1);

  const Factor augmented(kKey, landmark, 4.0, model);
  const EigenFactor eigen(kKey, landmark, 4.0, model);

  Matrix augmentedH, eigenH;
  const Vector augmentedError = augmented.evaluateError(point, augmentedH);
  const Vector eigenError = eigen.evaluateError(coordinates, eigenH);

  EXPECT(assert_equal(Vector1(9.0), augmentedError));
  EXPECT(assert_equal(eigenError, augmentedError));
  EXPECT(assert_equal(eigenH, augmentedH));
  EXPECT_LONGS_EQUAL(1, augmentedH.rows());
  EXPECT_LONGS_EQUAL(2, augmentedH.cols());

  Values values;
  values.insert(kKey, point);
  EXPECT_CORRECT_FACTOR_JACOBIANS(augmented, values, 1e-7, 1e-5);
}

// An AugmentedPoint supplied as the fixed landmark must produce the same
// factor as one constructed with ordinary Eigen coordinates.
TEST(KnownLandmarkSquaredRangeFactor, AugmentedLandmarkConstructor2D) {
  const VectorType landmark(4.0, 6.0);
  const Point point(VectorType(1.0, 2.0));
  const auto model = noiseModel::Unit::Create(1);
  const Factor fromVector(kKey, landmark, 4.0, model);
  const Factor fromAugmented(kKey, Point(landmark), 4.0, model);

  EXPECT(fromVector.equals(fromAugmented));
  EXPECT(assert_equal(fromVector.evaluateError(point),
                      fromAugmented.evaluateError(point)));
}

// The whitened lifted cost must match the nonlinear information-weighted
// least-squares cost when the measurement constant C = d^2 - |L|^2 is
// negative, zero, or positive, at the canonical lifts of several points.
TEST(KnownLandmarkSquaredRangeFactor, AugmentedPoint2DWeightedQcqpCost) {
  const VectorType landmark(4.0, 6.0);  // |L|^2 = 52.
  Matrix information(1, 1);
  information << 4.0;
  const auto model = noiseModel::Gaussian::Information(information);

  for (const double measuredRange : {4.0, std::sqrt(52.0), 9.0}) {
    NonlinearFactorGraph graph;
    graph.emplace_shared<Factor>(kKey, landmark, measuredRange, model);
    const QcqpProblem qcqp(graph);
    EXPECT_LONGS_EQUAL(1, qcqp.costs().size());
    EXPECT_LONGS_EQUAL(1, qcqp.eConstraints().size());

    for (const VectorType& coordinates :
         {VectorType(1.0, 2.0), VectorType(-3.0, 0.5), VectorType(4.0, 6.0)}) {
      const Point point(coordinates);
      Values nonlinearValues, liftedValues;
      nonlinearValues.insert(kKey, point);
      insertQcqpValue<2>(kKey, point, liftedValues);
      const double expected = graph.error(nonlinearValues);
      EXPECT_DOUBLES_EQUAL(expected, qcqp.costs().error(liftedValues),
                           1e-10 * std::max(1.0, expected));
      EXPECT_DOUBLES_EQUAL(0.0, qcqp.eConstraints().violationNorm(liftedValues),
                           1e-12);
    }
  }

  // Value from the original fixture: 0.5 * 4 * (25 - 16)^2.
  NonlinearFactorGraph graph;
  graph.emplace_shared<Factor>(kKey, landmark, 4.0, model);
  Values nonlinearValues;
  nonlinearValues.insert(kKey, Point(VectorType(1.0, 2.0)));
  EXPECT_DOUBLES_EQUAL(162.0, graph.error(nonlinearValues), 1e-12);
}

// The cost is affine-quadratic in X = [x, u] with HessianFactor terms
// G = A^T A, g = A^T c, f = c^2 for the whitened row A = [-2 L^T, 1] / sigma
// and c = (d^2 - |L|^2) / sigma, so that 0.5 (X^T G X - 2 X^T g + f) equals
// 0.5 (A X - c)^2 for every X, not only on the lift manifold.
TEST(KnownLandmarkSquaredRangeFactor, AugmentedPoint2DAffineCostTerms) {
  const VectorType landmark(4.0, 6.0);
  const double sigma = 0.5, measuredRange = 4.0;
  NonlinearFactorGraph graph;
  graph.emplace_shared<Factor>(kKey, landmark, measuredRange,
                               noiseModel::Isotropic::Sigma(1, sigma));
  const QcqpProblem qcqp(graph);
  const auto cost = std::dynamic_pointer_cast<QpCost>(qcqp.costs().at(0));
  CHECK(cost);

  const Vector A = (Vector(3) << -16.0, -24.0, 2.0).finished();  // Row / sigma.
  const double c = (16.0 - 52.0) / sigma;                        // -72.
  const HessianFactor& hessian = cost->hessianFactor();
  EXPECT(assert_equal(Matrix(A * A.transpose()), hessian.information(), 1e-12));
  EXPECT(assert_equal(Vector(c * A), Vector(hessian.linearTerm()), 1e-12));
  EXPECT_DOUBLES_EQUAL(c * c, hessian.constantTerm(), 1e-12);

  // An infeasible column: its u is not x^T x.
  const Vector X = (Vector(3) << 0.5, -1.0, 3.0).finished();
  Values lifted;
  lifted.insert(kKey, Matrix(X));
  EXPECT_DOUBLES_EQUAL(0.5 * std::pow(A.dot(X) - c, 2), cost->error(lifted),
                       1e-9);
  EXPECT_DOUBLES_EQUAL(std::abs(X.head<2>().squaredNorm() - X(2)),
                       qcqp.eConstraints().violationNorm(lifted), 1e-12);
}

// The Eigen-state factor remains usable for nonlinear optimization, while
// conversion to QCQP requires the opt-in AugmentedPoint state.
TEST(KnownLandmarkSquaredRangeFactor, RejectsEigenStateQcqpConversion) {
  const VectorType landmark(4.0, 6.0);
  const auto model = noiseModel::Unit::Create(1);
  const EigenFactor factor(kKey, landmark, 4.0, model);
  NonlinearFactorGraph costs;
  NonlinearEqualityConstraints constraints;
  QcqpVariableConstraints variableConstraints;
  CHECK_EXCEPTION(factor.qcqpFactors(costs, constraints, variableConstraints),
                  std::runtime_error);
}

}  // namespace augmented_factor2_fixture
/* ************************************************************************* */

/* ************************************************************************* */
namespace augmented_factor3_fixture {

using VectorType = Eigen::Vector3d;
using Point = AugmentedPoint<3>;
using Factor = KnownLandmarkSquaredRangeFactor<Point>;

const Key kKey = 13;

// Checks the 3D tangent Jacobian and the factor's nonlinear graph interface.
TEST(KnownLandmarkSquaredRangeFactor, AugmentedPoint3DResidualAndJacobian) {
  const Point point(VectorType(1.0, 2.0, 3.0));
  const VectorType landmark(3.0, 5.0, 9.0);
  const auto model = noiseModel::Unit::Create(1);
  const Factor factor(kKey, landmark, 5.0, model);

  Matrix H;
  EXPECT(assert_equal(Vector1(24.0), factor.evaluateError(point, H)));
  Matrix expectedH(1, 3);
  expectedH << -4.0, -6.0, -12.0;
  EXPECT(assert_equal(expectedH, H));

  Values values;
  values.insert(kKey, point);
  EXPECT_DOUBLES_EQUAL(0.5 * 24.0 * 24.0, factor.error(values), 1e-12);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-7, 1e-5);
}

// Multiple measurements on the same state must contribute separate costs but
// must not duplicate the shared point-lift constraint, with or without
// redundant constraints enabled.
TEST(KnownLandmarkSquaredRangeFactor, MultipleAugmentedQcqpFactors3D) {
  const Point point(VectorType(1.0, 2.0, 3.0));
  const auto model = noiseModel::Unit::Create(1);

  NonlinearFactorGraph graph;
  graph.emplace_shared<Factor>(kKey, VectorType(3.0, 5.0, 9.0), 5.0, model);
  graph.emplace_shared<Factor>(kKey, VectorType(-1.0, 2.0, 4.0), 3.0, model);

  Values nonlinearValues;
  nonlinearValues.insert(kKey, point);
  Values qcqpValues;
  insertQcqpValue<Point, 1>(kKey, point, &qcqpValues);

  for (const bool useRedundantConstraints : {false, true}) {
    const QcqpProblem qcqp(graph, 1, useRedundantConstraints);
    EXPECT_LONGS_EQUAL(2, qcqp.costs().size());
    EXPECT_LONGS_EQUAL(1, qcqp.eConstraints().size());
    EXPECT_DOUBLES_EQUAL(graph.error(nonlinearValues),
                         qcqp.costs().error(qcqpValues), 1e-10);
    EXPECT_DOUBLES_EQUAL(0.0, qcqp.eConstraints().violationNorm(qcqpValues),
                         1e-12);
  }
}

// Virtual dispatch must keep variable equalities separate from factor-specific
// constraints and collect them once per key, including distinct point keys.
TEST(KnownLandmarkSquaredRangeFactor, CollectsVariableConstraintsByKey) {
  const Point point(VectorType(1.0, 2.0, 3.0));
  const auto model = noiseModel::Unit::Create(1);
  NonlinearFactorGraph graph;
  graph.emplace_shared<Factor>(kKey, VectorType(3.0, 5.0, 9.0), 5.0, model);
  graph.emplace_shared<Factor>(kKey, VectorType(-1.0, 2.0, 4.0), 3.0, model);
  graph.emplace_shared<Factor>(kKey + 1, VectorType(3.0, 5.0, 9.0), 5.0, model);

  NonlinearFactorGraph costs;
  NonlinearEqualityConstraints constraints;
  QcqpVariableConstraints variableConstraints;
  for (const auto& factor : graph) {
    factor->qcqpFactors(costs, constraints, variableConstraints);
  }
  EXPECT_LONGS_EQUAL(3, costs.size());
  EXPECT_LONGS_EQUAL(0, constraints.size());
  EXPECT_LONGS_EQUAL(2, variableConstraints.constraints().size());
  for (const auto& constraint : variableConstraints.constraints()) {
    EXPECT_LONGS_EQUAL(1, constraint->size());
  }

  Values nonlinearValues, liftedValues;
  for (const Key key : {kKey, kKey + 1}) {
    nonlinearValues.insert(key, point);
    insertQcqpValue(key, point, liftedValues);
  }
  EXPECT_DOUBLES_EQUAL(graph.error(nonlinearValues), costs.error(liftedValues),
                       1e-10);
  EXPECT_DOUBLES_EQUAL(
      0.0, variableConstraints.constraints().violationNorm(liftedValues), 1e-12);

  // Changing u on one key violates only that key's x^T x - u = 0.
  Matrix invalidLift = liftedValues.at<Matrix>(kKey + 1);
  EXPECT_LONGS_EQUAL(4, invalidLift.rows());
  invalidLift(3, 0) += 1.0;
  liftedValues.update(kKey + 1, invalidLift);
  EXPECT_DOUBLES_EQUAL(
      1.0, variableConstraints.constraints().violationNorm(liftedValues),
      1e-12);
}

// Validate qcqpFactors error handling without an SDP solve.
TEST(KnownLandmarkSquaredRangeFactor, AugmentedQcqpRejectsInvalidInputs) {
  const VectorType landmark(3.0, 5.0, 9.0);
  const auto model = noiseModel::Unit::Create(1);
  const Factor factor(kKey, landmark, 5.0, model);

  NonlinearFactorGraph costs;
  NonlinearEqualityConstraints constraints;
  QcqpVariableConstraints variableConstraints;
  CHECK_EXCEPTION(factor.qcqpFactors(costs, constraints, variableConstraints, 2),
                  std::invalid_argument);

  const Factor missingNoise(kKey, landmark, 5.0, SharedNoiseModel());
  CHECK_EXCEPTION(missingNoise.qcqpFactors(costs, constraints, variableConstraints),
                  std::runtime_error);
  const Factor wrongNoiseDimension(kKey, landmark, 5.0,
                                   noiseModel::Isotropic::Sigma(2, 1.0));
  CHECK_EXCEPTION(
      wrongNoiseDimension.qcqpFactors(costs, constraints, variableConstraints),
      std::invalid_argument);
  const Factor constrainedNoise(kKey, landmark, 5.0,
                                noiseModel::Constrained::All(1));
  CHECK_EXCEPTION(constrainedNoise.qcqpFactors(costs, constraints,
                                             variableConstraints),
                  std::runtime_error);
  const Factor robustNoise(
      kKey, landmark, 5.0,
      noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.345),
                                 model));
  CHECK_EXCEPTION(robustNoise.qcqpFactors(costs, constraints, variableConstraints),
                  std::runtime_error);
  CHECK_EXCEPTION(Factor(kKey, landmark, -1.0, model), std::invalid_argument);
  CHECK_EXCEPTION(
      Factor(kKey, landmark, std::numeric_limits<double>::infinity(), model),
      std::invalid_argument);
  EXPECT_LONGS_EQUAL(0, costs.size());
  EXPECT_LONGS_EQUAL(0, constraints.size());
  EXPECT_LONGS_EQUAL(0, variableConstraints.constraints().size());
}

}  // namespace augmented_factor3_fixture
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
