/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file  testProjectionFactor.cpp
 *  @brief Unit tests for ProjectionFactorPPP Class
 *  @author Chris Beall
 *  @date July 2014
 */

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam_unstable/slam/ProjectionFactorPPP.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/FixedJacobianFactor.h>
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Point2.h>

#include <CppUnitLite/TestHarness.h>

using namespace std::placeholders;
using namespace std;
using namespace gtsam;

// make a realistic calibration matrix
static double fov = 60; // degrees
constexpr int w = 640, h = 480;
static Cal3_S2::shared_ptr K(new Cal3_S2(fov,w,h));

// Create a noise model for the pixel error
static SharedNoiseModel model(noiseModel::Unit::Create(2));

// Convenience for named keys
using symbol_shorthand::X;
using symbol_shorthand::L;
using symbol_shorthand::T;

typedef ProjectionFactorPPP<Pose3, Point3> TestProjectionFactor;

/// traits
namespace gtsam {
template<>
struct traits<TestProjectionFactor> : public Testable<TestProjectionFactor> {
};
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, nonStandard ) {
  ProjectionFactorPPP<Pose3, Point3, Cal3DS2> f;
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, Constructor) {
  Key poseKey(X(1));
  Key transformKey(T(1));
  Key pointKey(L(1));

  Point2 measurement(323.0, 240.0);

  TestProjectionFactor factor(measurement, model, poseKey, transformKey, pointKey, K);
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, ConstructorWithTransform) {
  Key poseKey(X(1));
  Key transformKey(T(1));
  Key pointKey(L(1));

  Point2 measurement(323.0, 240.0);
  TestProjectionFactor factor(measurement, model, poseKey, transformKey, pointKey, K);
}

// Requesting one view must not read or write either missing block.
TEST(ProjectionFactorPPP, PartialJacobians) {
  const TestProjectionFactor factor(Point2(323.0, 240.0), model, X(1), T(1),
                                    L(1), K);
  const Pose3 pose(Rot3(), Point3(0, 0, -6)), transform;
  const Point3 point(0.2, 0.3, 0.1);
  Matrix26 A, B;
  Matrix23 C;
  factor.evaluateError(pose, transform, point, A, B, C);
  Matrix only;
  factor.evaluateError(pose, transform, point, &only, nullptr, nullptr);
  EXPECT(assert_equal(A, only));
  factor.evaluateError(pose, transform, point, nullptr, &only, nullptr);
  EXPECT(assert_equal(B, only));
  factor.evaluateError(pose, transform, point, nullptr, nullptr, &only);
  EXPECT(assert_equal(C, only));
}

// Linearizing all three variables produces the expected augmented system.
TEST(ProjectionFactorPPP, TernaryLinearization) {
  const TestProjectionFactor factor(Point2(323.0, 240.0), model, X(1), T(1),
                                    L(1), K);
  const Values values{{X(1), genericValue(Pose3(Rot3(), Point3(0, 0, -6)))},
                      {T(1), genericValue(Pose3())},
                      {L(1), genericValue(Point3(0, 0, 0))}};

  const auto generic = factor.NoiseModelFactor::linearize(values);
  const auto optimized = factor.linearize(values);
  const bool isTernary = static_cast<bool>(
      std::dynamic_pointer_cast<FixedJacobianFactor<2, 6, 6, 3>>(
          optimized));
  CHECK(isTernary);
  EXPECT(assert_equal(*generic, *optimized, 1e-12));
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, Equals ) {
  // Create two identical factors and make sure they're equal
  Point2 measurement(323.0, 240.0);

  TestProjectionFactor factor1(measurement, model, X(1), T(1), L(1), K);
  TestProjectionFactor factor2(measurement, model, X(1), T(1), L(1), K);

  CHECK(assert_equal(factor1, factor2));
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, EqualsWithTransform ) {
  // Create two identical factors and make sure they're equal
  Point2 measurement(323.0, 240.0);
  Pose3 body_P_sensor(Rot3::RzRyRx(-M_PI_2, 0.0, -M_PI_2), Point3(0.25, -0.10, 1.0));

  TestProjectionFactor factor1(measurement, model, X(1), T(1), L(1), K);
  TestProjectionFactor factor2(measurement, model, X(1), T(1), L(1), K);

  CHECK(assert_equal(factor1, factor2));
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, Error ) {
  // Create the factor with a measurement that is 3 pixels off in x
  Key poseKey(X(1));
  Key transformKey(T(1));
  Key pointKey(L(1));
  Point2 measurement(323.0, 240.0);
  TestProjectionFactor factor(measurement, model, poseKey, transformKey, pointKey, K);

  // Set the linearization point
  Pose3 pose(Rot3(), Point3(0,0,-6));
  Point3 point(0.0, 0.0, 0.0);

  // Use the factor to calculate the error
  Vector actualError(factor.evaluateError(pose, Pose3(), point));

  // The expected error is (-3.0, 0.0) pixels / UnitCovariance
  Vector expectedError = Vector2(-3.0, 0.0);

  // Verify we get the expected error
  CHECK(assert_equal(expectedError, actualError, 1e-9));
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, ErrorWithTransform ) {
  // Create the factor with a measurement that is 3 pixels off in x
  Key poseKey(X(1));
  Key transformKey(T(1));
  Key pointKey(L(1));
  Point2 measurement(323.0, 240.0);
  Pose3 transform(Rot3::RzRyRx(-M_PI_2, 0.0, -M_PI_2), Point3(0.25, -0.10, 1.0));
  TestProjectionFactor factor(measurement, model, poseKey,transformKey, pointKey, K);

  // Set the linearization point. The vehicle pose has been selected to put the camera at (-6, 0, 0)
  Pose3 pose(Rot3(), Point3(-6.25, 0.10 , -1.0));
  Point3 point(0.0, 0.0, 0.0);

  // Use the factor to calculate the error
  Vector actualError(factor.evaluateError(pose, transform, point));

  // The expected error is (-3.0, 0.0) pixels / UnitCovariance
  Vector expectedError = Vector2(-3.0, 0.0);

  // Verify we get the expected error
  CHECK(assert_equal(expectedError, actualError, 1e-9));
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, Jacobian ) {
  // Create the factor with a measurement that is 3 pixels off in x
  Key poseKey(X(1));
  Key transformKey(T(1));
  Key pointKey(L(1));
  Point2 measurement(323.0, 240.0);
  TestProjectionFactor factor(measurement, model, poseKey, transformKey, pointKey, K);

  // Set the linearization point
  Pose3 pose(Rot3(), Point3(0,0,-6));
  Point3 point(0.0, 0.0, 0.0);

  // Use the factor to calculate the Jacobians
  Matrix H1Actual, H2Actual, H3Actual;
  factor.evaluateError(pose, Pose3(), point, H1Actual, H2Actual, H3Actual);

  // The expected Jacobians
  Matrix H1Expected{{0., -554.256, 0., -92.376, 0., 0.},
                    {554.256, 0., 0., 0., -92.376, 0.}};
  Matrix H3Expected{{92.376, 0., 0.}, {0., 92.376, 0.}};

  // Verify the Jacobians are correct
  CHECK(assert_equal(H1Expected, H1Actual, 1e-3));
  CHECK(assert_equal(H3Expected, H3Actual, 1e-3));

  // Verify H2 with numerical derivative
  Matrix H2Expected = numericalDerivative32<Vector, Pose3, Pose3, Point3>(
      [&factor](const Pose3& pose, const Pose3& transform, const Point3& point) {
        return factor.evaluateError(pose, transform, point);
      },
      pose, Pose3(), point);

  CHECK(assert_equal(H2Expected, H2Actual, 1e-5));
}

/* ************************************************************************* */
TEST( ProjectionFactorPPP, JacobianWithTransform ) {
  // Create the factor with a measurement that is 3 pixels off in x
  Key poseKey(X(1));
  Key transformKey(T(1));
  Key pointKey(L(1));
  Point2 measurement(323.0, 240.0);
  Pose3 body_P_sensor(Rot3::RzRyRx(-M_PI_2, 0.0, -M_PI_2), Point3(0.25, -0.10, 1.0));
  TestProjectionFactor factor(measurement, model, poseKey, transformKey, pointKey, K);

  // Set the linearization point. The vehicle pose has been selected to put the camera at (-6, 0, 0)
  Pose3 pose(Rot3(), Point3(-6.25, 0.10 , -1.0));
  Point3 point(0.0, 0.0, 0.0);

  // Use the factor to calculate the Jacobians
  Matrix H1Actual, H2Actual, H3Actual;
  factor.evaluateError(pose, body_P_sensor, point, H1Actual, H2Actual, H3Actual);

  // The expected Jacobians
  Matrix H1Expected{{-92.376, 0., 577.350, 0., 92.376, 0.},
                    {-9.2376, -577.350, 0., 0., 0., 92.376}};
  Matrix H3Expected{{0., -92.376, 0.}, {0., 0., -92.376}};

  // Verify the Jacobians are correct
  CHECK(assert_equal(H1Expected, H1Actual, 1e-3));
  CHECK(assert_equal(H3Expected, H3Actual, 1e-3));

  // Verify H2 with numerical derivative
  Matrix H2Expected = numericalDerivative32<Vector, Pose3, Pose3, Point3>(
      [&factor](const Pose3& pose, const Pose3& transform, const Point3& point) {
        return factor.evaluateError(pose, transform, point);
      },
      pose, body_P_sensor, point);

  CHECK(assert_equal(H2Expected, H2Actual, 1e-5));


}

/* ************************************************************************* */
// Each Jacobian should be the same whether or not the others are requested.
TEST(ProjectionFactorPPP, SingleJacobian) {
  const TestProjectionFactor factor(Point2(323.0, 240.0), model, X(1), T(1),
                                    L(1), K);
  const Pose3 pose(Rot3(), Point3(-6.25, 0.10, -1.0));
  const Pose3 transform(Rot3::RzRyRx(-M_PI_2, 0.0, -M_PI_2),
                        Point3(0.25, -0.10, 1.0));
  const Point3 point(0.0, 0.0, 0.0);

  Matrix H1, H2, H3, H1Only, H2Only, H3Only;
  factor.evaluateError(pose, transform, point, H1, H2, H3);
  factor.evaluateError(pose, transform, point, &H1Only, nullptr, nullptr);
  factor.evaluateError(pose, transform, point, nullptr, &H2Only, nullptr);
  factor.evaluateError(pose, transform, point, nullptr, nullptr, &H3Only);
  EXPECT(assert_equal(H1, H1Only, 1e-9));
  EXPECT(assert_equal(H2, H2Only, 1e-9));
  EXPECT(assert_equal(H3, H3Only, 1e-9));
}

/* ************************************************************************* */
int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
/* ************************************************************************* */
