/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   testNhcFactor.cpp
 *  @author inuex35
 *  @brief  Unit tests for the non-holonomic constraint (NHC) factors
 *  @date   July 4, 2026
 **/

#include <CppUnitLite/TestHarness.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/NhcFactor.h>
#include <gtsam/navigation/Scenario.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/factorTesting.h>

using namespace gtsam;
using symbol_shorthand::M;
using symbol_shorthand::V;
using symbol_shorthand::X;

/* ************************************************************************* */
namespace generic_state {

const Vector3 kAngularVelocity(0.01, -0.02, 0.05);
const Vector3 kLeverArm(-1.3, 0.1, 0.2);
const SharedNoiseModel kModel = noiseModel::Diagonal::Sigmas(Vector2(0.05, 0.05));
const Pose3 kPose(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3(1, 2, 3));
const Vector3 kVelocity(2.0, 0.3, -0.1);
const Rot3 kMountRotation = Rot3::RzRyRx(0.02, -0.01, 0.03);

// Pure forward motion of the body has zero error at any speed.
TEST(NhcFactor, ZeroErrorForForwardMotion) {
  const NhcFactor factor(X(0), V(0), Vector3::Zero(), Vector3::Zero(), kModel);
  const Vector3 forwardVelocity = kPose.rotation().rotate(Vector3(7.0, 0, 0));
  EXPECT(assert_equal(Vector(Vector2::Zero()),
                      factor.evaluateError(kPose, forwardVelocity), 1e-9));
}

// The error is the lateral and vertical body velocity when frames are aligned.
TEST(NhcFactor, ErrorIsLateralAndVerticalVelocity) {
  const NhcFactor factor(X(0), V(0), Vector3::Zero(), Vector3::Zero(), kModel);
  const Vector3 worldVelocity = kPose.rotation().rotate(Vector3(5.0, 0.2, -0.3));
  EXPECT(assert_equal(Vector(Vector2(0.2, -0.3)),
                      factor.evaluateError(kPose, worldVelocity), 1e-9));
}

// Analytic Jacobians of NhcFactor match numerical derivatives.
TEST(NhcFactor, Jacobians) {
  const NhcFactor factor(X(0), V(0), kAngularVelocity, kLeverArm, kModel,
                         kMountRotation);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// Keyed calibration must reproduce the fixed residual and its derivatives.
TEST(NhcFactor, CalibrationKeys) {
  const Key arm = symbol_shorthand::L(0);
  const Vector2 angles(-0.13, 0.24);
  const Rot3 mount = NhcFactorCalib::MountRotation(angles, kMountRotation);
  const NhcFactor fixed(X(0), V(0), kAngularVelocity, kLeverArm, kModel, mount);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(arm, kLeverArm);
  values.insert(M(0), angles);
  for (const auto& factor : {
           NhcFactor(X(0), V(0), kAngularVelocity, arm, mount, kModel),
           NhcFactor(X(0), V(0), kAngularVelocity, kLeverArm, M(0),
                     kMountRotation, kModel),
           NhcFactor(X(0), V(0), kAngularVelocity, arm, M(0), kMountRotation,
                     kModel)}) {
    EXPECT(assert_equal(fixed.unwhitenedError(values),
                        factor.unwhitenedError(values), 1e-12));
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
  }
}

// A rekeyed factor must read both calibration inputs from the new keys.
TEST(NhcFactor, RekeyCalibration) {
  const NhcFactor original(X(0), V(0), kAngularVelocity, symbol_shorthand::L(0),
                           M(0), kMountRotation, kModel);
  const auto copy = original.rekey(
      KeyVector{X(1), V(1), symbol_shorthand::L(1), M(1)});
  Values values;
  values.insert(X(1), kPose);
  values.insert(V(1), kVelocity);
  values.insert(symbol_shorthand::L(1), kLeverArm);
  values.insert(M(1), Vector2(0.2, -0.1));
  const auto& factor = dynamic_cast<const NhcFactor&>(*copy);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// Analytic Jacobians of NhcFactorCalib match numerical derivatives (both
// default identity and non-trivial reference mountRotation).
TEST(NhcFactorCalib, Jacobians) {
  const Vector2 mountAngles(-0.01, 0.03);  // [pitch, yaw]
  const NhcFactorCalib factor(X(0), V(0), M(0), kAngularVelocity, kLeverArm,
                              kModel);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(M(0), mountAngles);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);

  const Rot3 rolledBase = Rot3::Rx(M_PI / 2.0) * Rot3::RzRyRx(0.05, -0.04, 0.03);
  const NhcFactorCalib rolledFactor(X(0), V(0), M(0), kAngularVelocity,
                                    kLeverArm, kModel, rolledBase);
  EXPECT_CORRECT_FACTOR_JACOBIANS(rolledFactor, values, 1e-5, 1e-5);
}

// NhcFactor with a fixed mounting rotation gives the same error as
// NhcFactorCalib evaluated at the corresponding [pitch, yaw] correction.
TEST(NhcFactor, MatchesCalibAtFixedMounting) {
  const Vector2 mountAngles(-0.01, 0.03);  // [pitch, yaw]
  const Rot3 baseMount = Rot3::Rx(M_PI / 2.0);
  const Rot3 totalMount = NhcFactorCalib::MountRotation(mountAngles, baseMount);
  const NhcFactor fixedFactor(X(0), V(0), kAngularVelocity, kLeverArm, kModel,
                              totalMount);
  const NhcFactorCalib calibFactor(X(0), V(0), M(0), kAngularVelocity,
                                   kLeverArm, kModel, baseMount);
  EXPECT(assert_equal(fixedFactor.evaluateError(kPose, kVelocity),
                      calibFactor.evaluateError(kPose, kVelocity, mountAngles),
                      1e-12));
}

// With non-zero forward speed, both mounting angles [pitch, yaw] are
// observable: the 2x2 mounting Jacobian has full rank.
TEST(NhcFactorCalib, MountJacobianFullRank) {
  const NhcFactorCalib factor(X(0), V(0), M(0), Vector3::Zero(),
                              Vector3::Zero(), kModel);
  const Vector3 forwardVelocity = kPose.rotation().rotate(Vector3(7.0, 0, 0));
  Matrix H_pose, H_velocity, H_mountAngles;
  factor.evaluateError(kPose, forwardVelocity, Vector2::Zero(), H_pose,
                       H_velocity, H_mountAngles);
  EXPECT(assert_equal(Matrix((Matrix22() << 0.0, -7.0, 7.0, 0.0).finished()),
                      H_mountAngles, 1e-9));
}

}  // namespace generic_state
/* ************************************************************************* */
namespace turning_vehicle {

// A vehicle whose reference point drives forward at 8 m/s while turning left.
const double kSpeed = 8.0;
const ConstantTwistScenario kScenario(Vector3(0.0, 0.0, 0.15),
                                      Vector3(kSpeed, 0.0, 0.0));
// The IMU sits ahead of, beside, and above the reference point, so the lever
// arm from the IMU to the reference point is the negation of this offset.
const Vector3 kImuOffset(1.3, 0.4, 0.5);

// With the IMU offset from the reference point, the IMU itself moves sideways
// during the turn, but the lever-arm correction makes the error vanish.
TEST(NhcFactor, LeverArmCompensatesTurn) {
  for (int tick = 0; tick < 8; ++tick) {
    const double t = 0.5 * tick;
    const Vector3 omega = kScenario.omega_b(t);
    const NhcFactor factor(X(0), V(0), omega, -kImuOffset,
                           noiseModel::Isotropic::Sigma(2, 0.05));
    const Pose3 vehiclePose = kScenario.pose(t);
    const Pose3 imuPose = vehiclePose * Pose3(Rot3(), kImuOffset);
    const Vector3 imuVelocity = vehiclePose.rotation().rotate(
        Vector3(kSpeed, 0.0, 0.0) + omega.cross(kImuOffset));
    EXPECT(assert_equal(Vector(Vector2::Zero()),
                        factor.evaluateError(imuPose, imuVelocity), 1e-9));
  }
}

// A roof-mounted IMU sits well above the reference point, so rolling the body
// moves it sideways. Only the vertical lever arm compensates that motion.
TEST(NhcFactor, VerticalLeverArmCompensatesRoll) {
  const double rollRate = 0.3;
  const ConstantTwistScenario rollingScenario(Vector3(rollRate, 0.0, 0.15),
                                              Vector3(kSpeed, 0.0, 0.0));
  const Vector3 roofImuOffset(1.3, 0.4, 1.2);
  const Vector3 horizontalImuOffset(1.3, 0.4, 0.0);
  const SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.05);
  for (int tick = 0; tick < 8; ++tick) {
    const double t = 0.5 * tick;
    const Vector3 omega = rollingScenario.omega_b(t);
    const Pose3 vehiclePose = rollingScenario.pose(t);
    const Pose3 imuPose = vehiclePose * Pose3(Rot3(), roofImuOffset);
    const Vector3 imuVelocity = vehiclePose.rotation().rotate(
        Vector3(kSpeed, 0.0, 0.0) + omega.cross(roofImuOffset));

    const NhcFactor factor(X(0), V(0), omega, -roofImuOffset, model);
    EXPECT(assert_equal(Vector(Vector2::Zero()),
                        factor.evaluateError(imuPose, imuVelocity), 1e-9));

    // Dropping the vertical lever arm leaves the roll-induced lateral velocity
    // omega_x * height of the IMU above the reference point.
    const NhcFactor horizontalOnly(X(0), V(0), omega, -horizontalImuOffset,
                                   model);
    EXPECT(assert_equal(Vector(Vector2(-rollRate * roofImuOffset.z(), 0.0)),
                        horizontalOnly.evaluateError(imuPose, imuVelocity),
                        1e-9));
  }
}

}  // namespace turning_vehicle
/* ************************************************************************* */
namespace optimization {

// With a fixed pose and a loose velocity prior, the NHC removes the lateral and
// vertical velocity while keeping the forward speed from the prior.
TEST(NhcFactor, ProjectsVelocityOntoForwardAxis) {
  const Rot3 wRb = Rot3::Yaw(30.0 * M_PI / 180.0);
  const Pose3 pose(wRb, Point3(10, 20, 0));
  const Vector3 measuredVelocity = wRb.rotate(Vector3(5.0, 1.0, 0.5));

  NonlinearFactorGraph graph;
  graph.addPrior(X(0), pose, noiseModel::Isotropic::Sigma(6, 1e-6));
  graph.addPrior(V(0), measuredVelocity, noiseModel::Isotropic::Sigma(3, 1.0));
  graph.emplace_shared<NhcFactor>(X(0), V(0), Vector3::Zero(), Vector3::Zero(),
                                  noiseModel::Isotropic::Sigma(2, 1e-3));

  Values initial;
  initial.insert(X(0), pose);
  initial.insert(V(0), measuredVelocity);
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();

  EXPECT(assert_equal(Vector3(wRb.rotate(Vector3(5.0, 0, 0))),
                      result.at<Vector3>(V(0)), 1e-4));
}

// Yaw constrains the longitudinal offset; roll constrains the other two.
TEST(NhcFactor, RecoverSharedLeverArm) {
  const Key arm = symbol_shorthand::L(0);
  const Vector3 offset(-1.3, 0.1, -0.8);
  const Vector3 rates[] = {Vector3(0, 0, 0.3), Vector3(0.2, 0, 0)};
  NonlinearFactorGraph graph;
  Values initial;
  initial.insert(arm, Vector3(0, 0, 0));
  for (size_t i = 0; i < 2; ++i) {
    const Pose3 pose(Rot3::Yaw(0.5 * i), Point3::Zero());
    const Vector3 velocity =
        pose.rotation().rotate(Vector3(5, 0, 0) - rates[i].cross(offset));
    initial.insert(X(i), pose);
    initial.insert(V(i), velocity);
    graph.addPrior(X(i), pose, noiseModel::Isotropic::Sigma(6, 1e-6));
    graph.addPrior(V(i), velocity, noiseModel::Isotropic::Sigma(3, 1e-6));
    graph.emplace_shared<NhcFactor>(X(i), V(i), rates[i], arm,
                                    noiseModel::Isotropic::Sigma(2, 0.01));
  }
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(offset, result.at<Vector3>(arm), 1e-6));
}

// Epochs at several headings recover the mounting [pitch, yaw] without any
// prior on the mounting angles (no unobservable roll DoF).
TEST(NhcFactorCalib, RecoverMountAngles) {
  const double speed = 4.0;
  const Vector2 trueMountAngles(-0.05, 0.08);
  const Rot3 trueMountRotation = NhcFactorCalib::MountRotation(trueMountAngles);

  NonlinearFactorGraph graph;
  Values initial;
  initial.insert(M(0), Vector2(0.0, 0.0));

  const double headings[] = {0.0, 0.5, 1.0, -0.7, 2.0};
  for (size_t i = 0; i < 5; ++i) {
    const Pose3 pose(Rot3::Yaw(headings[i]), Point3::Zero());
    const Vector3 bodyVelocity = trueMountRotation.rotate(Vector3(speed, 0, 0));
    const Vector3 worldVelocity = pose.rotation().rotate(bodyVelocity);

    graph.addPrior(X(i), pose, noiseModel::Isotropic::Sigma(6, 1e-6));
    graph.addPrior(V(i), worldVelocity, noiseModel::Isotropic::Sigma(3, 1e-6));
    graph.emplace_shared<NhcFactorCalib>(
        X(i), V(i), M(0), Vector3::Zero(), Vector3::Zero(),
        noiseModel::Diagonal::Sigmas(Vector2(0.03, 0.02)));
    initial.insert(X(i), pose);
    initial.insert(V(i), worldVelocity);
  }

  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(trueMountAngles, result.at<Vector2>(M(0)), 1e-3));
}

// A mounting that differs in both pitch and yaw has its forward axis recovered.
// Initializing rotated by pi in yaw converges to the flipped forward axis
// [-pitch, yaw + pi], since the NHC cannot tell forward from backward.
TEST(NhcFactorCalib, RecoverPitchAndYawMountingUpToForwardSign) {
  const double speed = 4.0;
  const Vector2 trueMountAngles(-0.05, 0.08);
  const Rot3 trueMountRotation = NhcFactorCalib::MountRotation(trueMountAngles);
  const Unit3 trueForwardAxis(trueMountRotation.rotate(Vector3::UnitX()));

  NonlinearFactorGraph graph;
  Values initial;
  const double headings[] = {0.0, 0.5, 1.0, -0.7, 2.0};
  for (size_t i = 0; i < 5; ++i) {
    const Pose3 pose(Rot3::Yaw(headings[i]), Point3::Zero());
    const Vector3 worldVelocity =
        pose.rotation().rotate(trueMountRotation.rotate(Vector3(speed, 0, 0)));
    graph.addPrior(X(i), pose, noiseModel::Isotropic::Sigma(6, 1e-6));
    graph.addPrior(V(i), worldVelocity, noiseModel::Isotropic::Sigma(3, 1e-6));
    graph.emplace_shared<NhcFactorCalib>(
        X(i), V(i), M(0), Vector3::Zero(), Vector3::Zero(),
        noiseModel::Isotropic::Sigma(2, 1e-2));
    initial.insert(X(i), pose);
    initial.insert(V(i), worldVelocity);
  }

  const auto estimatedForwardAxis = [&](const Vector2& initialMountAngles) {
    Values values = initial;
    values.insert(M(0), initialMountAngles);
    const Values result =
        LevenbergMarquardtOptimizer(graph, values).optimize();
    const Rot3 estRot = NhcFactorCalib::MountRotation(result.at<Vector2>(M(0)));
    return Unit3(estRot.rotate(Vector3::UnitX()));
  };

  EXPECT(assert_equal(trueForwardAxis, estimatedForwardAxis(Vector2(0.0, 0.0)),
                      1e-3));
  EXPECT(assert_equal(Unit3(-trueForwardAxis.unitVector()),
                      estimatedForwardAxis(Vector2(0.0, M_PI)), 1e-3));
}

}  // namespace optimization
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
