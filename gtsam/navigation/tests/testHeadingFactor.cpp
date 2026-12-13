/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testHeadingFactor.cpp
 * @brief   Unit tests for HeadingFactor
 * @date    October 2026
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/ExtendedPose3.h>
#include <gtsam/geometry/Gal3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/HeadingFactor.h>
#include <gtsam/navigation/NavState.h>

#include <cmath>
#include <stdexcept>

using namespace gtsam;

namespace {
/// One-dimensional noise model shared by the heading tests.
SharedNoiseModel headingModel() { return noiseModel::Isotropic::Sigma(1, 0.1); }
}  // namespace

/* ************************************************************************* */
namespace compass_ned {

// A pure yaw about the NED down axis is the compass heading of the body x-axis.
TEST(HeadingFactor, YawIsCompassHeading) {
  const HeadingFactor<Rot3> factor(0, 0.0, headingModel());
  for (const double yaw : {-3.1, -2.0, -0.5, 0.0, 0.7, 2.5, 3.1}) {
    EXPECT_DOUBLES_EQUAL(yaw, factor.heading(Rot3::Yaw(yaw)), 1e-12);
    const HeadingFactor<Rot3> measuredFactor(0, yaw, headingModel());
    EXPECT(assert_equal(Vector1(0.0),
                        measuredFactor.evaluateError(Rot3::Yaw(yaw)), 1e-12));
  }
}

// Roll and pitch do not change the heading of the forward axis.
TEST(HeadingFactor, TiltDoesNotChangeHeading) {
  const HeadingFactor<Rot3> factor(0, 0.0, headingModel());
  for (const double pitch : {-1.2, -0.3, 0.0, 0.4, 1.4}) {
    for (const double roll : {-2.5, 0.0, 0.8, 3.0}) {
      EXPECT_DOUBLES_EQUAL(0.9, factor.heading(Rot3::Ypr(0.9, pitch, roll)),
                           1e-12);
    }
  }
}

// The error is the shorter signed angle from the measured heading.
TEST(HeadingFactor, ErrorIsWrapped) {
  const HeadingFactor<Rot3> factor(0, M_PI - 0.01, headingModel());
  EXPECT(assert_equal(Vector1(0.02),
                      factor.evaluateError(Rot3::Yaw(-M_PI + 0.01)), 1e-12));
  EXPECT(assert_equal(Vector1(-0.02),
                      factor.evaluateError(Rot3::Yaw(M_PI - 0.03)), 1e-12));
}

// Rotating the body about the measured direction leaves the heading unchanged,
// so the Jacobian has no component along that direction.
TEST(HeadingFactor, RotationAboutDirectionIsUnobserved) {
  const Unit3 bDirection(0.3, -0.5, 0.8);
  const HeadingFactor<Rot3> factor(0, 0.0, headingModel(), bDirection);
  const Rot3 nRb = Rot3::Ypr(0.4, -0.2, 0.6);
  Matrix13 H;
  const double heading = factor.heading(nRb, H);
  EXPECT_DOUBLES_EQUAL(
      heading, factor.heading(nRb * Rot3::AxisAngle(bDirection, 0.7)), 1e-12);
  const Vector1 alongDirection = H * bDirection.point3();
  EXPECT_DOUBLES_EQUAL(0.0, alongDirection(0), 1e-12);
}

}  // namespace compass_ned
/* ************************************************************************* */

/* ************************************************************************* */
namespace compass_enu {

// In ENU, the compass heading is measured clockwise from north about the down
// axis, so a counter-clockwise yaw from east gives heading pi/2 - yaw.
TEST(HeadingFactor, EnuCompassHeading) {
  const HeadingFactor<Rot3> factor(0, 0.0, headingModel(), Unit3(1, 0, 0),
                                   Unit3(0, 1, 0), Unit3(0, 0, -1));
  for (const double yaw : {-2.0, 0.0, 0.6, 2.9}) {
    for (const double pitch : {-0.7, 0.0, 0.5}) {
      EXPECT_DOUBLES_EQUAL(std::remainder(M_PI / 2 - yaw, 2 * M_PI),
                           factor.heading(Rot3::Ypr(yaw, pitch, -0.4)), 1e-12);
    }
  }
}

}  // namespace compass_enu
/* ************************************************************************* */

/* ************************************************************************* */
namespace jacobians {

/// Compare the analytic Jacobian of a heading factor on `value` with
/// numerical derivatives, for a direction that is neither horizontal nor
/// vertical.
template <class VALUE, int N = traits<VALUE>::dimension>
bool jacobianMatches(const VALUE& value) {
  // Measure a heading close to the prediction to stay away from the wrap.
  const HeadingFactor<VALUE> factor(0, 1.0, headingModel(),
                                    Unit3(0.9, 0.2, -0.4));
  Matrix actual;
  factor.evaluateError(value, actual);
  const Matrix expected = numericalDerivative11<Vector, VALUE, N>(
      [&factor](const VALUE& candidate) {
        return factor.evaluateError(candidate, OptionalNone);
      },
      value);
  return assert_equal(expected, actual, 1e-7);
}

// Analytic Jacobians match numerical derivatives for each wrapped value type.
TEST(HeadingFactor, JacobiansMatchNumericalDerivatives) {
  const Rot3 nRb = Rot3::Ypr(0.8, -0.35, 0.5);
  const Point3 position(1, -2, 3);
  const Velocity3 velocity(0.4, 0.5, -0.6);
  EXPECT(jacobianMatches(nRb));
  EXPECT(jacobianMatches(Pose3(nRb, position)));
  EXPECT(jacobianMatches(NavState(nRb, position, velocity)));
  EXPECT(jacobianMatches(Gal3(nRb, position, velocity, 1.5)));
  EXPECT(jacobianMatches(Se23(nRb, Matrix32{{1, 0.4}, {-2, 0.5}, {3, -0.6}})));
  EXPECT((jacobianMatches<ExtendedPose3d, 9>(
      ExtendedPose3d(nRb, Matrix{{1, 0.4}, {-2, 0.5}, {3, -0.6}}))));
}

// Jacobians in an ENU frame match numerical derivatives too.
TEST(HeadingFactor, EnuJacobianMatchesNumericalDerivative) {
  const HeadingFactor<Pose3> factor(0, 1.0, headingModel(),
                                    Unit3(0.9, 0.2, -0.4), Unit3(0, 1, 0),
                                    Unit3(0, 0, -1));
  const Pose3 pose(Rot3::Ypr(0.8, -0.35, 0.5), Point3(1, -2, 3));
  Matrix actual;
  factor.evaluateError(pose, actual);
  const Matrix expected = numericalDerivative11<Vector, Pose3>(
      [&factor](const Pose3& candidate) {
        return factor.evaluateError(candidate, OptionalNone);
      },
      pose);
  EXPECT(assert_equal(expected, actual, 1e-7));
}

// Close to the vertical the heading is ill-conditioned but its Jacobian is
// still exact: it grows like 1 / cos(pitch) and matches numerical derivatives.
TEST(HeadingFactor, NearVerticalJacobianMatchesNumericalDerivative) {
  const HeadingFactor<Rot3> factor(0, 0.3, headingModel());
  const double offset = 1e-3;
  const Rot3 nRb = Rot3::Ypr(0.4, M_PI / 2 - offset, 0.2);
  Matrix actual;
  factor.evaluateError(nRb, actual);
  const Matrix expected = numericalDerivative11<Vector, Rot3>(
      [&factor](const Rot3& candidate) {
        return factor.evaluateError(candidate, OptionalNone);
      },
      nRb, 1e-8);
  EXPECT(assert_equal(expected, actual, 1e-5));
  EXPECT_DOUBLES_EQUAL(1.0 / offset, actual.norm(), 1e-3);
}

}  // namespace jacobians
/* ************************************************************************* */

/* ************************************************************************* */
namespace degenerate {

// A vertical body direction has no heading; the error stays finite and the
// Jacobian is zero instead of infinite.
TEST(HeadingFactor, VerticalDirectionHasZeroJacobian) {
  const HeadingFactor<Rot3> factor(0, 0.3, headingModel());
  Matrix H;
  const Vector error = factor.evaluateError(Rot3::Pitch(M_PI / 2), H);
  EXPECT(std::isfinite(error(0)));
  EXPECT(assert_equal(Matrix13::Zero().eval(), Matrix13(H)));
}

// The zero-heading reference must be perpendicular to the heading axis.
TEST(HeadingFactor, RejectsReferenceAlongAxis) {
  CHECK_EXCEPTION(HeadingFactor<Rot3>(0, 0.0, headingModel(), Unit3(1, 0, 0),
                                      Unit3(1, 0, 1), Unit3(0, 0, 1)),
                  std::invalid_argument);
}

}  // namespace degenerate
/* ************************************************************************* */

/* ************************************************************************* */
namespace equality {

// Clones are equal, and factors differing in any measurement field are not.
TEST(HeadingFactor, EqualsAndClone) {
  const HeadingFactor<Pose3> factor(0, 0.5, headingModel());
  EXPECT(factor.equals(*factor.clone()));
  EXPECT(!factor.equals(HeadingFactor<Pose3>(0, 0.6, headingModel())));
  EXPECT(!factor.equals(
      HeadingFactor<Pose3>(0, 0.5, headingModel(), Unit3(0, 1, 0))));
  EXPECT(!factor.equals(HeadingFactor<Pose3>(0, 0.5, headingModel(),
                                             Unit3(1, 0, 0), Unit3(0, 1, 0),
                                             Unit3(0, 0, -1))));
}

// Measured headings that differ by a full turn describe the same measurement.
TEST(HeadingFactor, EqualsWrapsMeasuredHeading) {
  const HeadingFactor<Rot3> nearPi(0, M_PI - 0.1, headingModel());
  EXPECT(nearPi.equals(HeadingFactor<Rot3>(0, -M_PI - 0.1, headingModel())));
  EXPECT(nearPi.equals(HeadingFactor<Rot3>(0, 3 * M_PI - 0.1, headingModel())));
  EXPECT(!nearPi.equals(HeadingFactor<Rot3>(0, -M_PI + 0.1, headingModel())));
}

}  // namespace equality
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
