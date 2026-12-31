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
#include <gtsam/slam/BetweenFactor.h>

using namespace gtsam;
using symbol_shorthand::M;
using symbol_shorthand::V;
using symbol_shorthand::X;

/* ************************************************************************* */
namespace generic_state {

const Vector3 kAngularVelocity(0.01, -0.02, 0.05);
const Vector3 kLeverArm(-1.3, 0.1, 0.2);
const SharedNoiseModel kModel =
    noiseModel::Diagonal::Sigmas(Vector2(0.05, 0.05));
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
  const Vector3 worldVelocity =
      kPose.rotation().rotate(Vector3(5.0, 0.2, -0.3));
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

// A keyed Pose3 has exactly the same measurement model as a fixed Pose3.
TEST(NhcFactor, KeyedFrame) {
  const Pose3 frame(kMountRotation, kLeverArm);
  const NhcFactor fixed(X(0), V(0), kAngularVelocity, frame, kModel);
  const NhcFactor estimated(X(0), V(0), kAngularVelocity, M(0), kModel);
  EXPECT(assert_equal(frame, fixed.body_P_vehicle()));
  EXPECT(estimated.keys() == KeyVector({X(0), V(0), M(0)}));
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(M(0), frame);
  EXPECT(assert_equal(fixed.evaluateError(kPose, kVelocity),
                      estimated.unwhitenedError(values), 1e-12));
  EXPECT(assert_equal(fixed.evaluateError(kPose, kVelocity),
                      estimated.evaluateError(kPose, kVelocity, frame), 1e-12));
  EXPECT_CORRECT_FACTOR_JACOBIANS(estimated, values, 1e-5, 1e-5);
  CHECK_EXCEPTION(estimated.evaluateError(kPose, kVelocity), std::logic_error);
  CHECK_EXCEPTION(fixed.evaluateError(kPose, kVelocity, frame),
                  std::logic_error);
  CHECK_EXCEPTION(estimated.body_P_vehicle(), std::logic_error);
  CHECK_EXCEPTION(estimated.leverArm(), std::logic_error);
  CHECK_EXCEPTION(estimated.mountRotation(), std::logic_error);
  values.update(
      M(0), frame.retract((Vector6() << .1, .2, -.1, .3, .1, -.2).finished()));
  EXPECT((estimated.unwhitenedError(values) - fixed.unwhitenedError(values))
             .norm() > 1e-4);
}

// Calibration keys must be independent of both body state keys.
TEST(NhcFactor, DuplicateCalibrationKey) {
  for (const Key key : {X(0), V(0)}) {
    CHECK_EXCEPTION(NhcFactor(X(0), V(0), kAngularVelocity, key, kModel),
                    std::invalid_argument);
  }
  CHECK_EXCEPTION(NhcFactor(X(0), X(0), kAngularVelocity, Pose3(), kModel),
                  std::invalid_argument);
}

// Calibration lookup uses the factor's keys; cloning preserves them.
TEST(NhcFactor, CloneCalibration) {
  const Pose3 frame(kMountRotation, kLeverArm);
  const NhcFactor factor(X(0), V(0), kAngularVelocity, M(0), kModel);
  const auto copy = factor.clone();
  EXPECT(factor.equals(*copy));
  EXPECT(!factor.equals(NhcFactor(X(0), V(0), kAngularVelocity, M(1), kModel)));
  const NhcFactor other(X(1), V(1), kAngularVelocity, M(1), kModel);
  Values original, updated;
  original.insert(X(0), kPose);
  original.insert(V(0), kVelocity);
  original.insert(M(0), frame);
  updated.insert(X(1), kPose);
  updated.insert(V(1), kVelocity);
  updated.insert(M(1), frame);
  EXPECT(assert_equal(*factor.linearize(original), *copy->linearize(original)));
  EXPECT(assert_equal(factor.unwhitenedError(original),
                      other.unwhitenedError(updated)));
  EXPECT(other.keys() == KeyVector({X(1), V(1), M(1)}));
}

// A rolled nonidentity extrinsic still has the standard right-local Pose3
// Jacobian, including the translation block.
TEST(NhcFactor, RolledFrameJacobian) {
  const Rot3 rotation = Rot3::Rx(M_PI / 2.0) * Rot3::RzRyRx(0.05, -0.04, 0.03);
  const NhcFactor factor(X(0), V(0), kAngularVelocity, M(0), kModel);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(M(0), Pose3(rotation, kLeverArm));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// Roll around the forward axis leaves an isotropic lateral/vertical cost
// unchanged and is unobservable at zero residual. A prior is needed.
TEST(NhcFactor, ForwardAxisRoll) {
  const Pose3 frame(kMountRotation, kLeverArm);
  const Pose3 rolled(frame.rotation() * Rot3::Rx(0.7), frame.translation());
  const NhcFactor factor(X(0), V(0), kAngularVelocity, M(0), kModel);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(M(0), frame);
  const double before = factor.error(values);
  values.update(M(0), rolled);
  DOUBLES_EQUAL(before, factor.error(values), 1e-9);
  const Vector3 forward =
      kPose.rotation().rotate(frame.rotation().rotate(Vector3(7, 0, 0)) -
                              kAngularVelocity.cross(frame.translation()));
  values.update(V(0), forward);
  values.update(M(0), frame);
  std::vector<Matrix> H(factor.size());
  EXPECT(assert_equal(Vector(Vector2::Zero()),
                      factor.unwhitenedError(values, &H)));
  EXPECT(assert_equal(Vector(Vector2::Zero()), Vector(H.at(2).col(0))));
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
// An orientation prior keeps the unobserved rotation close to identity.
TEST(NhcFactor, RecoverSharedLeverArm) {
  const Key frameKey = M(0);
  const Vector3 offset(-1.3, 0.1, -0.8);
  const Vector3 rates[] = {Vector3(0, 0, 0.3), Vector3(0.2, 0, 0)};
  NonlinearFactorGraph graph;
  Values initial;
  initial.insert(frameKey, Pose3());
  graph.addPrior(
      frameKey, Pose3(),
      noiseModel::Diagonal::Sigmas(
          (Vector6() << 1e-6, 1e-6, 1e-6, 100, 100, 100).finished()));
  for (size_t i = 0; i < 2; ++i) {
    const Pose3 pose(Rot3::Yaw(0.5 * i), Point3::Zero());
    const Vector3 velocity =
        pose.rotation().rotate(Vector3(5, 0, 0) - rates[i].cross(offset));
    initial.insert(X(i), pose);
    initial.insert(V(i), velocity);
    graph.addPrior(X(i), pose, noiseModel::Isotropic::Sigma(6, 1e-6));
    graph.addPrior(V(i), velocity, noiseModel::Isotropic::Sigma(3, 1e-6));
    graph.emplace_shared<NhcFactor>(X(i), V(i), rates[i], frameKey,
                                    noiseModel::Isotropic::Sigma(2, 0.01));
  }
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(offset, result.at<Pose3>(frameKey).translation(), 1e-5));
}

// Several forward-motion measurements recover the frame direction with a prior.
TEST(NhcFactor, RecoverSharedOrientation) {
  const Rot3 truth = Rot3::Ypr(0.08, -0.05, 0.0);
  const Pose3 reference;
  NonlinearFactorGraph graph;
  Values initial;
  initial.insert(M(0), reference);
  graph.addPrior(
      M(0), reference,
      noiseModel::Diagonal::Sigmas(
          (Vector6() << 1e-3, 1.0, 1.0, 1e-3, 1e-3, 1e-3).finished()));
  for (size_t i = 0; i < 5; ++i) {
    const Pose3 pose(Rot3::Yaw(0.5 * i), Point3::Zero());
    const Vector3 velocity =
        pose.rotation().rotate(truth.rotate(Vector3(4, 0, 0)));
    initial.insert(X(i), pose);
    initial.insert(V(i), velocity);
    graph.addPrior(X(i), pose, noiseModel::Isotropic::Sigma(6, 1e-6));
    graph.addPrior(V(i), velocity, noiseModel::Isotropic::Sigma(3, 1e-6));
    graph.emplace_shared<NhcFactor>(X(i), V(i), Vector3::Zero(), M(0),
                                    noiseModel::Isotropic::Sigma(2, 0.02));
  }
  const auto result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  const auto recovered = result.at<Pose3>(M(0));
  EXPECT(assert_equal(Unit3(truth.rotate(Vector3::UnitX())),
                      Unit3(recovered.rotation().rotate(Vector3::UnitX())),
                      1e-3));
}

// The same factor accepts one Pose3 per epoch with a standard BetweenFactor.
TEST(NhcFactor, Pose3RandomWalk) {
  using generic_state::kAngularVelocity;
  using generic_state::kLeverArm;
  using generic_state::kPose;
  const Pose3 reference(Rot3(), kLeverArm);
  NonlinearFactorGraph graph;
  Values initial;
  const auto posePrior = noiseModel::Isotropic::Sigma(6, 1e-6);
  const auto velocityPrior = noiseModel::Isotropic::Sigma(3, 1e-6);
  const auto nhcNoise = noiseModel::Isotropic::Sigma(2, 0.01);
  const auto framePrior = noiseModel::Diagonal::Sigmas(
      (Vector6() << 1e-3, 1, 1, 1e-3, 1e-3, 1e-3).finished());
  const auto rw = noiseModel::Isotropic::Sigma(6, 0.1);
  for (size_t i = 0; i < 3; ++i) {
    const Rot3 truth = Rot3::Ypr(0.03 + 0.01 * i, -0.02, 0);
    const Vector3 velocity = kPose.rotation().rotate(
        truth.rotate(Vector3(8, 0, 0)) - kAngularVelocity.cross(kLeverArm));
    initial.insert(X(i), kPose);
    initial.insert(V(i), velocity);
    initial.insert(M(i), reference);
    graph.addPrior(X(i), kPose, posePrior);
    graph.addPrior(V(i), velocity, velocityPrior);
    graph.addPrior(M(i), reference, framePrior);
    graph.emplace_shared<NhcFactor>(X(i), V(i), kAngularVelocity, M(i),
                                    nhcNoise);
    if (i > 0) graph.add(BetweenFactor<Pose3>(M(i - 1), M(i), Pose3(), rw));
  }
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  for (size_t i = 0; i < 3; ++i) {
    const NhcFactor factor(X(i), V(i), kAngularVelocity, M(i), nhcNoise);
    EXPECT(factor.unwhitenedError(result).norm() < 1e-3);
  }
}

}  // namespace optimization
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
