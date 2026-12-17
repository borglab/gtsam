/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testGnssCommon.cpp
 * @brief   Unit tests for shared GNSS utilities (gnss::geometricRange).
 * @date   April 16, 2026
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/PseudorangeFactor.h>

#include <cmath>
#include <type_traits>

using namespace gtsam;

// Representative ECEF positions for an Earth-surface receiver and a satellite.
static const Point3 kReceiverEcef(-3961900.0, 3349000.0, 3698215.0);
static const Point3 kSatelliteEcef(15525000.0, 12000000.0, 19050000.0);

// Check the range against the explicit Earth rotation correction.
TEST(TestGnssGeometricRange, RangeMatchesEuclideanPlusSagnac) {
  const double r = gnss::geometricRange(kSatelliteEcef, kReceiverEcef);

  const double euclidean = (kSatelliteEcef - kReceiverEcef).norm();
  const double sagnac =
      gnss::OMGE *
      (kSatelliteEcef.x() * kReceiverEcef.y() -
       kSatelliteEcef.y() * kReceiverEcef.x()) /
      gnss::C_LIGHT;
  EXPECT_DOUBLES_EQUAL(euclidean + sagnac, r, 1e-6);
}

// Check the direction from receiver to satellite.
TEST(TestGnssGeometricRange, UnitVectorIsNormalized) {
  Point3 e;
  gnss::geometricRange(kSatelliteEcef, kReceiverEcef, {}, &e);
  EXPECT_DOUBLES_EQUAL(1.0, e.norm(), 1e-9);

  const Point3 expected =
      (kSatelliteEcef - kReceiverEcef) / (kSatelliteEcef - kReceiverEcef).norm();
  EXPECT(assert_equal(expected, e, 1e-9));
}

// Coincident points must yield finite outputs without division by zero.
TEST(TestGnssGeometricRange, CoincidentPointsDoNotProduceNaN) {
  Point3 e(1.0, 1.0, 1.0);  // Sentinel to ensure it gets overwritten.
  Matrix13 H;
  const double r = gnss::geometricRange(kReceiverEcef, kReceiverEcef, H, &e);

  EXPECT(!std::isnan(r));
  EXPECT(!(e.array() != e.array()).any());  // no NaNs
  EXPECT(!(H.array() != H.array()).any());  // no NaNs
  EXPECT(assert_equal(Point3(Point3::Zero()), e, 1e-9));
  EXPECT_DOUBLES_EQUAL(H.norm(), 0.0, 1e-9);
}

// Differentiate the range with respect to the receiver position.
TEST(TestGnssGeometricRange, AnalyticJacobianMatchesNumerical) {
  std::function<Vector1(const Point3&)> range_of = [](const Point3& rcv) {
    return Vector1(gnss::geometricRange(kSatelliteEcef, rcv));
  };

  const Matrix expectedH =
      numericalDerivative11<Vector1, Point3>(range_of, kReceiverEcef);

  Matrix13 actualH;
  gnss::geometricRange(kSatelliteEcef, kReceiverEcef, actualH);

  EXPECT(assert_equal(expectedH, Matrix(actualH), 1e-3));
}

// Check the Earth rotation term separately from the Euclidean gradient.
TEST(TestGnssGeometricRange, JacobianIncludesSagnacContribution) {
  // The Jacobian has both the geometric part (-e^T) and the Sagnac part.
  // Verify the Sagnac term is actually contributing to the Jacobian by
  // comparing against the pure Euclidean Jacobian.
  Point3 e;
  Matrix13 H_with_sagnac;
  gnss::geometricRange(kSatelliteEcef, kReceiverEcef, H_with_sagnac, &e);

  // Pure Euclidean-only Jacobian (no Sagnac).
  const Matrix13 H_euclidean = -e.transpose();

  // Expected Sagnac derivative w.r.t. receiver position.
  Matrix13 H_sagnac_expected;
  H_sagnac_expected(0, 0) = -gnss::OMGE * kSatelliteEcef.y() / gnss::C_LIGHT;
  H_sagnac_expected(0, 1) = gnss::OMGE * kSatelliteEcef.x() / gnss::C_LIGHT;
  H_sagnac_expected(0, 2) = 0.0;

  EXPECT(assert_equal(Matrix(H_euclidean + H_sagnac_expected),
                      Matrix(H_with_sagnac), 1e-9));
}

// Direct factors have no antenna geometry, while Arm factors store it once.
static_assert(std::is_empty_v<gnss::ArmStorage<false>>);
static_assert(sizeof(gnss::ArmStorage<true>) == sizeof(gnss::LeverArm));

// Compare the position overload with explicit composition in ECEF.
TEST(TestGnssCommon, LeverArmPosition) {
  const Pose3 nav(Rot3::Rz(-0.4), Point3(1, 3, 5));
  const Pose3 pose(Rot3::Rx(0.2), Point3(3, 2, 1));
  const gnss::LeverArm arm(Point3(0.3, 0.2, 0.1), nav);
  const auto position = [&](const Pose3& p) {
    return nav.compose(p).transformFrom(arm.b);
  };
  Matrix36 H;
  EXPECT(assert_equal(position(pose), arm(pose, H), 1e-12));
  Matrix dynamic;
  EXPECT(assert_equal(position(pose), arm(pose, dynamic), 1e-12));
  EXPECT(assert_equal(Matrix(H), dynamic, 1e-12));
  EXPECT(assert_equal(numericalDerivative11<Point3, Pose3>(position, pose), H,
                      1e-9));
}

// The rotation Jacobian and prepared gradients use navigation coordinates.
TEST(TestGnssCommon, LeverArmVelocity) {
  const Pose3 nav(Rot3::Rz(-0.4), Point3(1, 3, 5));
  const Pose3 pose(Rot3::Rx(0.2), Point3(3, 2, 1));
  const Vector3 velocity(1, 2, 3), omega(0.4, 0.5, 0.6),
      gradient(0.2, 0.4, 0.1);
  const gnss::LeverArm arm(Point3(0.3, 0.2, 0.1), omega, nav);
  const auto antenna = [&](const Rot3& R) -> Vector3 {
    return velocity + R.rotate(omega.cross(arm.b));
  };
  Matrix3 H;
  const Vector3 v = arm(pose, velocity, H);
  EXPECT(assert_equal(v, arm(pose, velocity), 1e-12));
  EXPECT(assert_equal(antenna(pose.rotation()), v, 1e-12));
  EXPECT(assert_equal(
      numericalDerivative11<Vector3, Rot3>(antenna, pose.rotation()), H, 1e-9));
  EXPECT_DOUBLES_EQUAL(gradient.dot(nav.rotation().rotate(v)),
                       arm.velocityGradient(gradient).dot(v), 1e-12);
  EXPECT(!arm.equals(gnss::LeverArm(arm.b, nav), 1e-12));
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
// The 4.3 two-step API agrees with the direct derivative in both frames.
TEST(TestGnssCommon, LegacyLeverArm) {
  const Pose3 nav(Rot3::Rz(-0.4), Point3(1, 3, 5));
  const Pose3 pose(Rot3::Rx(0.2), Point3(3, 2, 1));
  const Point3 b(0.3, 0.2, 0.1);
  const Matrix13 gradient(0.2, 0.4, 0.1);
  for (const auto& arm : {gnss::LeverArm(b), gnss::LeverArm(b, nav)}) {
    gnss::LeverArm::PoseFrame frame;
    Matrix36 H;
    const Point3 position = arm(pose, H);
    EXPECT(assert_equal(position, arm.antennaPosition(pose), 1e-12));
    EXPECT(assert_equal(position, arm.antennaPosition(pose, &frame), 1e-12));
    EXPECT(frame.has_nav == arm.ecef_T_nav.has_value());
    EXPECT(assert_equal(Matrix16(gradient * H),
                        arm.antennaPoseJacobian(gradient, frame), 1e-12));
  }
}

// The legacy argument order returns the same range, direction and Jacobian.
TEST(TestGnssGeometricRange, LegacyGeodist) {
  Point3 direction, legacyDirection;
  Matrix13 H, legacyH;
  const double range =
      gnss::geometricRange(kSatelliteEcef, kReceiverEcef, H, &direction);
  const double legacyRange =
      gnss::geodist(kSatelliteEcef, kReceiverEcef, legacyDirection, legacyH);
  EXPECT_DOUBLES_EQUAL(range, legacyRange, 1e-9);
  EXPECT(assert_equal(direction, legacyDirection, 1e-12));
  EXPECT(assert_equal(H, legacyH, 1e-12));
}

// The 4.3 aliases and double difference use the same physical inputs.
TEST(TestGnssCommon, LegacyObservations) {
  const PseudorangeBase code{10.0, kSatelliteEcef, 0.0};
  const CarrierPhaseBase phase = code;
  const gnss::DoubleDifferenceData data{
      code.measurement_, 3.0, phase.measurement_, 4.0, code.satPos_,
      phase.satPos_, code.satPos_, phase.satPos_, kReceiverEcef};
  EXPECT_DOUBLES_EQUAL(1.0, data.observed(), 1e-12);
  Matrix13 H;
  EXPECT_DOUBLES_EQUAL(0.0, data.model(kReceiverEcef, H), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.0, H.norm(), 1e-12);
  EXPECT(data.equals(data, 1e-12));
}
#endif

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
