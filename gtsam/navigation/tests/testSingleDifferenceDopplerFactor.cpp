/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file testSingleDifferenceDopplerFactor.cpp
 * @brief Unit tests for SingleDifferenceDopplerFactor and its Arm variant
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/navigation/DopplerFactor.h>
#include <gtsam/navigation/tests/gnssTestHelpers.h>
#include <gtsam/nonlinear/factorTesting.h>

using namespace gtsam;
using namespace gtsam::gnss_test;

namespace {
const Point3 kSatPosTarget = dd::kSatTargetRov;
const Point3 kSatPosRef = dd::kSatRefRov;
const Point3 kSatVelTarget(-1200.0, 2400.0, 800.0);
const Point3 kSatVelRef(-1300.0, 2500.0, 900.0);
const Point3 kReceiverPos = dd::kTruePos;
const double kDopplerTarget = -1500.0;
const double kDopplerRef = -1400.0;
const double kSatClkDriftTarget = 1.2e-9;
const double kSatClkDriftRef = 0.8e-9;
const Point3 kVelocity(0.3, -0.1, 0.05);
const Point3 kAngularVelocity(0.01, -0.02, 0.05);
const Point3 kLeverArm(0.5, 0.1, -0.3);
const SharedNoiseModel kModel = noiseModel::Isotropic::Sigma(1, 0.05);

struct Geometry {
  double offset;
  Point3 velCoeff;
};

Geometry expectedGeometry() {
  Point3 eTarget, eRef;
  gnss::geodist(kSatPosTarget, kReceiverPos, eTarget);
  gnss::geodist(kSatPosRef, kReceiverPos, eRef);

  const double k = gnss::OMGE / gnss::C_LIGHT;
  const double sagnacTarget =
      k * (kSatVelTarget.x() * kReceiverPos.y() -
           kSatVelTarget.y() * kReceiverPos.x());
  const double sagnacRef =
      k * (kSatVelRef.x() * kReceiverPos.y() -
           kSatVelRef.y() * kReceiverPos.x());
  const Point3 velSagnacTarget(-k * kSatPosTarget.y(), k * kSatPosTarget.x(), 0);
  const Point3 velSagnacRef(-k * kSatPosRef.y(), k * kSatPosRef.x(), 0);

  const double measDiff =
      -kLambdaL1 * kDopplerTarget + kLambdaL1 * kDopplerRef;
  Geometry g;
  g.offset = eTarget.dot(kSatVelTarget) - eRef.dot(kSatVelRef) + sagnacTarget -
             sagnacRef -
             gnss::C_LIGHT * (kSatClkDriftTarget - kSatClkDriftRef) - measDiff;
  g.velCoeff = (velSagnacTarget - velSagnacRef) - (eTarget - eRef);
  return g;
}
}  // namespace

// *************************************************************************
TEST(SingleDifferenceDopplerFactor, Model) {
  const auto factor = SingleDifferenceDopplerFactor(
      Key(0), kDopplerTarget, kDopplerRef, kLambdaL1, kLambdaL1,
      kSatPosTarget, kSatVelTarget, kSatPosRef, kSatVelRef, kReceiverPos,
      kSatClkDriftTarget, kSatClkDriftRef, kModel);

  const Geometry g = expectedGeometry();
  const double expected = g.offset + g.velCoeff.dot(kVelocity);
  EXPECT_DOUBLES_EQUAL(expected, factor.evaluateError(kVelocity)[0], 1e-6);

  Values values;
  values.insert(Key(0), kVelocity);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-4, 1e-5);

  EXPECT_DOUBLES_EQUAL(g.offset, factor.offset(), 1e-9);
  EXPECT(assert_equal(Vector(g.velCoeff), Vector(factor.velocityCoefficient()),
                      1e-9));
}

// *************************************************************************
TEST(SingleDifferenceDopplerFactorArm, ReducesWithoutRotation) {
  const auto arm = SingleDifferenceDopplerFactorArm(
      Key(1), Key(2), kDopplerTarget, kDopplerRef, kLambdaL1, kLambdaL1,
      kSatPosTarget, kSatVelTarget, kSatPosRef, kSatVelRef, kReceiverPos,
      kLeverArm, Point3(0, 0, 0), 0.0, 0.0, kModel);

  const auto plain = SingleDifferenceDopplerFactor(
      Key(2), kDopplerTarget, kDopplerRef, kLambdaL1, kLambdaL1, kSatPosTarget,
      kSatVelTarget, kSatPosRef, kSatVelRef, kReceiverPos, 0.0, 0.0, kModel);

  const Pose3 pose;
  EXPECT_DOUBLES_EQUAL(plain.evaluateError(kVelocity)[0],
                       arm.evaluateError(pose, kVelocity)[0], 1e-9);
}

// *************************************************************************
TEST(SingleDifferenceDopplerFactorArm, ModelAndJacobiansEcef) {
  const Pose3 pose(Rot3::Ypr(0.1, -0.2, 0.3), Point3(1, 2, 3));
  const auto factor = SingleDifferenceDopplerFactorArm(
      Key(1), Key(2), kDopplerTarget, kDopplerRef, kLambdaL1, kLambdaL1,
      kSatPosTarget, kSatVelTarget, kSatPosRef, kSatVelRef, kReceiverPos,
      kLeverArm, kAngularVelocity, kSatClkDriftTarget, kSatClkDriftRef, kModel);

  const Geometry g = expectedGeometry();
  const Point3 leverVel = kAngularVelocity.cross(kLeverArm);
  const Point3 leverVelEcef = pose.rotation().rotate(leverVel);
  const Vector3 vAntenna = kVelocity + Vector3(leverVelEcef);
  const double expected = g.offset + g.velCoeff.dot(vAntenna);
  EXPECT_DOUBLES_EQUAL(expected, factor.evaluateError(pose, kVelocity)[0],
                       1e-6);

  Values values;
  values.insert(Key(1), pose);
  values.insert(Key(2), kVelocity);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-4, 1e-5);
}

// *************************************************************************
TEST(SingleDifferenceDopplerFactorArm, ModelAndJacobiansNav) {
  const Pose3 ecefTnav = tokyo::ecefTnav();
  const Pose3 pose(Rot3::Ypr(0.1, -0.2, 0.3), Point3(1, 2, 3));
  const auto factor = SingleDifferenceDopplerFactorArm(
      Key(1), Key(2), kDopplerTarget, kDopplerRef, kLambdaL1, kLambdaL1,
      kSatPosTarget, kSatVelTarget, kSatPosRef, kSatVelRef, kReceiverPos,
      kLeverArm, ecefTnav, kAngularVelocity, kSatClkDriftTarget,
      kSatClkDriftRef, kModel);

  const Geometry g = expectedGeometry();
  const Point3 leverVel = kAngularVelocity.cross(kLeverArm);
  const Point3 leverVelNav = pose.rotation().rotate(leverVel);
  const Point3 leverVelEcef = ecefTnav.rotation().rotate(leverVelNav);
  const Vector3 vAntenna =
      ecefTnav.rotation().matrix() * kVelocity + Vector3(leverVelEcef);
  const double expected = g.offset + g.velCoeff.dot(vAntenna);
  EXPECT_DOUBLES_EQUAL(expected, factor.evaluateError(pose, kVelocity)[0],
                       1e-6);

  Values values;
  values.insert(Key(1), pose);
  values.insert(Key(2), kVelocity);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-4, 1e-5);
}

// *************************************************************************
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
// *************************************************************************
