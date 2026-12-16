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

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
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

// Compare the 4.3 row projection with the full antenna derivative.
TEST(TestGnssCommon, LegacyPoseFrame) {
  const Pose3 pose(Rot3::Rx(0.2), Point3(3, 2, 1));
  const Pose3 nav(Rot3::Rz(-0.4), kReceiverEcef);
  const gnss::LeverArm arm(Point3(0.3, 0.2, 0.1), nav);
  gnss::LeverArm::PoseFrame frame;
  const Point3 antenna = arm.antennaPosition(pose, &frame);
  Matrix36 H;
  EXPECT(assert_equal(antenna, gnss::PoseReceiver{arm}(pose, H), 1e-8));
  const Matrix13 gradient = (Matrix13() << 0.3, 0.4, 0.5).finished();
  EXPECT(assert_equal(Matrix16(gradient * H),
                      arm.antennaPoseJacobian(gradient, frame), 1e-12));
}
#endif

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
