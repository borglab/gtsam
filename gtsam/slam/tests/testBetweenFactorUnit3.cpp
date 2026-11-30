/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file testBetweenFactorUnit3.cpp
 * @brief Tests for BetweenFactorUnit3
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/slam/BetweenFactorUnit3.h>

using namespace gtsam;
using namespace gtsam::noiseModel;
using namespace gtsam::symbol_shorthand;

/* ************************************************************************* */
TEST(BetweenFactorUnit3, ErrorZeroWhenEqual) {
  const Unit3 p1(Point3(1, 0, 0));
  const Unit3 measured(Point3(1, 0, 0));
  BetweenFactorUnit3 factor(R(1), R(2), measured, Isotropic::Sigma(2, 0.1));
  const Vector2 actual = factor.evaluateError(p1, p1);
  EXPECT(assert_equal(Vector(Vector2::Zero()), Vector(actual), 1e-9));
}

/* ************************************************************************* */
TEST(BetweenFactorUnit3, ErrorNonZero) {
  const Unit3 p1(Point3(1, 0, 0));
  const Unit3 p2(Point3(0, 1, 0));
  const Unit3 measured(Point3(1, 0, 0));
  BetweenFactorUnit3 factor(R(1), R(2), measured, Isotropic::Sigma(2, 0.1));
  const Vector2 actual = factor.evaluateError(p1, p2);
  // p2 is +90deg about z from p1; errorVector is the tangent projection, norm 1.
  EXPECT_DOUBLES_EQUAL(1.0, actual.norm(), 1e-5);
}

/* ************************************************************************* */
TEST(BetweenFactorUnit3, Jacobians) {
  const Unit3 p1(0.1, -0.2, 0.8);
  const Unit3 p2 = p1.retract(Vector2(0.2, -0.1));
  const Unit3 measured(Point3(1, 0, 0));
  BetweenFactorUnit3 factor(R(1), R(2), measured, Isotropic::Sigma(2, 0.1));

  Matrix actualH1, actualH2;
  factor.evaluateError(p1, p2, actualH1, actualH2);

  const Matrix numericalH1 = numericalDerivative21<Vector2, Unit3, Unit3>(
      [&factor](const Unit3& a, const Unit3& b) {
        return factor.evaluateError(a, b);
      },
      p1, p2, 1e-5);
  EXPECT(assert_equal(numericalH1, actualH1, 1e-5));

  const Matrix numericalH2 = numericalDerivative22<Vector2, Unit3, Unit3>(
      [&factor](const Unit3& a, const Unit3& b) {
        return factor.evaluateError(a, b);
      },
      p1, p2, 1e-5);
  EXPECT(assert_equal(numericalH2, actualH2, 1e-5));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
