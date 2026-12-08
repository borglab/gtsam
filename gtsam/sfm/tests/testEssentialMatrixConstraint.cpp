/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file  TestEssentialMatrixConstraint.cpp
 *  @brief Unit tests for EssentialMatrixConstraint Class
 *  @author Frank Dellaert
 *  @author Pablo Alcantarilla
 *  @date Jan 5, 2014
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/VectorConstants.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/Symbol.h>
#include <gtsam/nonlinear/factorTesting.h>
#include <gtsam/sfm/EssentialMatrixConstraint.h>

using namespace std::placeholders;
using namespace std;
using namespace gtsam;

/* ************************************************************************* */
TEST( EssentialMatrixConstraint, test ) {
  // Create a factor
  Key poseKey1(1);
  Key poseKey2(2);
  Rot3 trueRotation = Rot3::RzRyRx(0.15, 0.15, -0.20);
  Point3 trueTranslation(+0.5, -1.0, +1.0);
  Unit3 trueDirection(trueTranslation);
  EssentialMatrix measurement(trueRotation, trueDirection);
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(5, 0.25);
  EssentialMatrixConstraint factor(poseKey1, poseKey2, measurement, model);

  // The rounded pose coordinates give a residual within 1e-8 of zero.
  Pose3 pose1(Rot3::RzRyRx(0.00, -0.15, 0.30), Point3(-4.0, 7.0, -10.0));
  Pose3 pose2(
      Rot3::RzRyRx(0.179693265735950, 0.002945368776519, 0.102274823253840),
      Point3(-3.37493895, 6.14660244, -8.93650986));

  Vector expected = Z_5x1;
  Vector actual = factor.evaluateError(pose1,pose2);
  CHECK(assert_equal(expected, actual, 1e-8));

  // Calculate numerical derivatives
  Matrix expectedH1 = numericalDerivative11<Vector5, Pose3>(
		[&factor, &pose2](const Pose3& p1) {return factor.evaluateError(p1, pose2);},
		pose1);

  Matrix expectedH2 = numericalDerivative11<Vector5, Pose3>(
		[&factor, &pose1](const Pose3& p2) {return factor.evaluateError(pose1, p2);},
      pose2);

  // Use the factor to calculate the derivative
  Matrix actualH1;
  Matrix actualH2;
  factor.evaluateError(pose1, pose2, actualH1, actualH2);

  // Compare both pose Jacobians with central differences.
  CHECK(assert_equal(expectedH1, actualH1, 1e-5));
  CHECK(assert_equal(expectedH2, actualH2, 1e-5));

  // The five-dimensional essential-matrix error between two Pose3 variables
  // has compile-time dimensions <5, 6, 6>, so linearization is specialized.
  // Compare the whitened system with the one from the generic linearization.
  const Values values{{poseKey1, genericValue(pose1)},
                      {poseKey2, genericValue(pose2)}};
  const auto generic = factor.NoiseModelFactor::linearize(values);
  const auto specialized = factor.linearize(values);
  const bool isBinary = static_cast<bool>(
      std::dynamic_pointer_cast<FixedJacobianFactor<5, 6, 6>>(specialized));
  CHECK(isBinary);
  EXPECT(assert_equal(*generic, *specialized, 1e-9));
}

/* ************************************************************************* */
// Check both pose Jacobians against finite differences at nonzero error.
TEST(EssentialMatrixConstraint, NonzeroErrorJacobians) {
  struct Case {
    Unit3 measuredDirection;
    Point3 translation;
    Vector3 rotationError = Vector3::Zero();
  };
  const Case cases[] = {
      // The y component is smallest for both directions, so Unit3 uses the same
      // axis.
      {{1, 0.02, 0.05}, {1, 0.03, 0.05}},
      // Reducing y from 0.055 to 0.045 switches the Unit3 basis axis from z to
      // y.
      {{1, 0.055, 0.05}, {1, 0.045, 0.05}},
      // Increasing y from 0.045 to 0.055 switches the Unit3 basis axis from y
      // to z.
      {{1, 0.045, 0.05}, {1, 0.055, 0.05}},
      // The directions coincide. Only the relative rotation has a nonzero
      // residual.
      {{1, 2, 3}, {1, 2, 3}, {0.003, -0.004, 0.006}},
      // Rounded inputs from a simulated loop closure give a 231 m baseline,
      // 7.8 degrees of direction error, and 0.4 degrees of rotation error.
      {{0.118, -0.073, 0.990}, {-3.4, -10, 231}, {-0.0047, -0.0036, -0.0043}},
  };

  const Rot3 measuredRotation = Rot3::RzRyRx(0.15, 0.15, -0.20);
  const Pose3 pose1(Rot3::RzRyRx(0.0, -0.15, 0.30), Point3(-4, 7, -10));
  const auto model = noiseModel::Isotropic::Sigma(5, 0.25);

  for (const Case& testCase : cases) {

    const EssentialMatrix measurement(measuredRotation,
                                      testCase.measuredDirection);
    const EssentialMatrixConstraint factor(1, 2, measurement, model);

    // Set pose2 = pose1 * relativePose so the expected prediction is known.
    const Pose3 relativePose(measuredRotation.retract(testCase.rotationError),
                             testCase.translation);
    const Pose3 pose2 = pose1 * relativePose;
    const Values values{{1, genericValue(pose1)}, {2, genericValue(pose2)}};

    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);

    // Check the residual for every combination of outputs. Compare H1 and H2
    // requested separately with the matrices returned together.
    const EssentialMatrix predicted(relativePose.rotation(),
                                    Unit3(testCase.translation));
    const Vector5 expected = measurement.localCoordinates(predicted);

    Matrix H1, H2, H1alone, H2alone;
    EXPECT(assert_equal(expected, factor.evaluateError(pose1, pose2), 1e-12));
    EXPECT(assert_equal(expected, factor.evaluateError(pose1, pose2, H1, H2),
                        1e-12));
    EXPECT(assert_equal(expected,
                        factor.evaluateError(pose1, pose2, &H1alone, nullptr),
                        1e-12));
    EXPECT(assert_equal(expected,
                        factor.evaluateError(pose1, pose2, nullptr, &H2alone),
                        1e-12));
    EXPECT(assert_equal(H1, H1alone, 1e-12));
    EXPECT(assert_equal(H2, H2alone, 1e-12));
  }
}
/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
