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
using Calib = Pose3Calibration;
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

// A turn makes lever x observable while forward motion constrains pitch.
// The other four corrections must remain zero after every optimizer step.
TEST(NhcFactor, PitchAndLeverX) {
  const Pose3 reference(kMountRotation, kLeverArm);
  const Calib calibration(M(0), reference, {Calib::Pitch, Calib::Tx});
  const Vector2 truth{0.12, -0.35};
  const Rot3 rotation = kMountRotation * Rot3::Ry(truth[0]);
  const Vector3 arm = kLeverArm + truth[1] * Vector3::UnitX();
  const Vector3 omega{0, 0, 0.4};
  const Vector3 velocity = kPose.rotation().rotate(
      rotation.rotate(Vector3{8, 0, 0}) - omega.cross(arm));
  NonlinearFactorGraph graph;
  graph.addPrior(X(0), kPose, noiseModel::Isotropic::Sigma(6, 0.001));
  graph.addPrior(V(0), velocity, noiseModel::Isotropic::Sigma(3, 0.001));
  const NhcFactor factor(X(0), V(0), omega, calibration, kModel);
  graph.add(factor);
  Values initial;
  initial.insert(X(0), kPose);
  initial.insert(V(0), velocity);
  initial.insert(M(0), Vector2{0, 0});
  EXPECT(assert_equal(reference, calibration.resolve(initial)));
  LevenbergMarquardtOptimizer optimizer(graph, initial);
  for (int i = 0; i < 8; ++i) {
    optimizer.iterate();
    const Pose3 frame = calibration.resolve(optimizer.values());
    EXPECT(frame.translation().y() == kLeverArm.y());
    EXPECT(frame.translation().z() == kLeverArm.z());
    const Rot3 delta = kMountRotation.between(frame.rotation());
    DOUBLES_EQUAL(0.0, delta.roll(), 1e-12);
    DOUBLES_EQUAL(0.0, delta.yaw(), 1e-12);
  }
  EXPECT(assert_equal(truth, optimizer.values().at<Vector2>(M(0)), 1e-6));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, optimizer.values(), 1e-5, 1e-6);
  CHECK_EXCEPTION(factor.leverArm(), std::logic_error);
}

// Reuse the same configuration with a random walk on angles and one
// longitudinal correction shared by all four turning measurements.
TEST(NhcFactor, SharedArmAndDriftingAngles) {
  using symbol_shorthand::E;
  using symbol_shorthand::L;
  const Pose3 reference(kMountRotation, kLeverArm);
  Calib calib(reference);
  calib.add({Calib::Pitch, Calib::Yaw});
  calib.add({Calib::Tx});
  const double dx = -0.25;
  const Vector3 arm = kLeverArm + dx * Vector3::UnitX();
  const auto rw = noiseModel::Isotropic::Sigma(2, 0.05);
  const auto noise = noiseModel::Isotropic::Sigma(2, 1e-4);
  NonlinearFactorGraph graph;
  Values initial;
  initial.insert(L(0), 0.0);
  const Vector2 angles[] = {{0.02, 0.03}, {0.025, 0.04},
                            {0.03, 0.035}, {0.026, 0.029}};
  graph.addPrior(E(0), angles[0], noiseModel::Isotropic::Sigma(2, 1e-5));
  for (size_t i = 0; i < 4; ++i) {
    const Vector3 omega{0, 0, i % 2 ? -0.4 : 0.4};
    const Rot3 rotation = NhcFactor::MountRotation(angles[i], kMountRotation);
    const Vector3 velocity = kPose.rotation().rotate(
        rotation.rotate(Vector3{8, 0, 0}) - omega.cross(arm));
    initial.insert(X(i), kPose);
    initial.insert(V(i), velocity);
    initial.insert(E(i), Vector2{0, 0});
    graph.addPrior(X(i), kPose, noiseModel::Isotropic::Sigma(6, 1e-5));
    graph.addPrior(V(i), velocity, noiseModel::Isotropic::Sigma(3, 1e-5));
    if (i > 0) {
      graph.add(BetweenFactor<Vector2>(E(i - 1), E(i), Vector2::Zero(), rw));
    }
    const NhcFactor factor(X(i), V(i), {E(i), L(0)}, omega, calib, noise);
    EXPECT(factor.keys() == KeyVector({X(i), V(i), E(i), L(0)}));
    graph.add(factor);
  }
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  DOUBLES_EQUAL(dx, result.at<double>(L(0)), 1e-5);
  for (size_t i = 0; i < 4; ++i) {
    EXPECT(assert_equal(angles[i], result.at<Vector2>(E(i)), 1e-5));
    const Pose3 frame = calib.resolve(result, {E(i), L(0)});
    EXPECT(assert_equal(arm, frame.translation(), 1e-5));
  }
}

// Check the order and derivatives of a scalar block followed by a vector.
TEST(NhcFactor, MixedCalibrationJacobians) {
  Calib calibration(Pose3(kMountRotation, kLeverArm));
  calibration.add(M(1), {Calib::Tx});
  calibration.add(M(0), {Calib::Yaw, Calib::Pitch});
  const NhcFactor factor(X(0), V(0), kAngularVelocity, calibration, kModel);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(M(0), Vector2{0.05, -0.12});
  values.insert(M(1), -0.15);
  EXPECT(factor.keys() == KeyVector({X(0), V(0), M(1), M(0)}));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);
  Calib config(calibration.reference());
  config.add({Calib::Tx});
  config.add({Calib::Yaw, Calib::Pitch});
  const NhcFactor other(X(0), V(0), {M(1), M(0)}, kAngularVelocity, config, kModel);
  EXPECT(assert_equal(*factor.linearize(values), *other.linearize(values)));
  CHECK_EXCEPTION(NhcFactor(X(0), V(0), kAngularVelocity, config, kModel),
                  std::invalid_argument);
  CHECK_EXCEPTION(NhcFactor(X(0), V(0), {M(0), M(0)}, kAngularVelocity, config,
                            kModel), std::invalid_argument);
  CHECK_EXCEPTION(NhcFactor(X(0), V(0), {M(0), V(0)}, kAngularVelocity, config,
                            kModel), std::invalid_argument);
}

// A nonidentity reference keeps its lever arm and zero correction roll
// throughout optimization, without a calibration prior.
TEST(NhcFactor, ExactMountConstraints) {
  const Pose3 reference(Rot3::Rx(0.7), kLeverArm);
  const Calib calibration(M(0), reference, {Calib::Pitch, Calib::Yaw});
  const Vector2 truth{0.24, -0.35};
  const Rot3 rotation = reference.rotation() * Rot3::Ypr(truth.y(), truth.x(), 0);
  const Vector3 velocity = kPose.rotation().rotate(
      rotation.rotate(Vector3{8, 0, 0}) - kAngularVelocity.cross(kLeverArm));
  NonlinearFactorGraph graph;
  graph.addPrior(X(0), kPose, noiseModel::Isotropic::Sigma(6, 0.001));
  graph.addPrior(V(0), velocity, noiseModel::Isotropic::Sigma(3, 0.001));
  graph.emplace_shared<NhcFactor>(X(0), V(0), kAngularVelocity, calibration,
                                  kModel);
  Values initial;
  initial.insert(X(0), kPose);
  initial.insert(V(0), velocity);
  initial.insert(M(0), Vector2{0, 0});
  LevenbergMarquardtOptimizer optimizer(graph, initial);
  for (int i = 0; i < 5; ++i) {
    optimizer.iterate();
    const Pose3 frame = calibration.resolve(optimizer.values());
    EXPECT((frame.translation().array() == kLeverArm.array()).all());
    DOUBLES_EQUAL(0.0, reference.rotation().between(frame.rotation()).roll(),
                  1e-12);
  }
  EXPECT(assert_equal(truth, optimizer.values().at<Vector2>(M(0)), 1e-6));
}

// Calibration keys must be independent of both body state keys.
TEST(NhcFactor, DuplicateCalibrationKey) {
  for (const Key key : {X(0), V(0)}) {
    const Calib calibration(key, Pose3(), {Calib::Tx});
    CHECK_EXCEPTION(NhcFactor(X(0), V(0), kAngularVelocity, calibration, kModel),
                    std::invalid_argument);
  }
}

// A clone keeps the axis order, which distinguishes otherwise identical factors.
TEST(NhcFactor, CloneCalibration) {
  const Pose3 reference(kMountRotation, kLeverArm);
  const Calib a(M(0), reference, {Calib::Tx, Calib::Pitch});
  const Calib b(M(0), reference, {Calib::Pitch, Calib::Tx});
  const NhcFactor factor(X(0), V(0), kAngularVelocity, a, kModel);
  EXPECT(!factor.equals(NhcFactor(X(0), V(0), kAngularVelocity, b, kModel)));
  EXPECT(factor.keys() == KeyVector({X(0), V(0), M(0)}));
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(M(0), Vector2(-0.13, 0.24));
  const auto copy = factor.clone();
  EXPECT(factor.equals(*copy));
  EXPECT(assert_equal(*factor.linearize(values), *copy->linearize(values)));
}

// A rolled reference mount must preserve the pitch/yaw chain rule.
TEST(NhcFactor, RolledMountJacobian) {
  const Rot3 base = Rot3::Rx(M_PI / 2.0) * Rot3::RzRyRx(0.05, -0.04, 0.03);
  const Calib calibration(M(0), Pose3(base, kLeverArm),
                          {Calib::Pitch, Calib::Yaw});
  const NhcFactor factor(X(0), V(0), kAngularVelocity, calibration, kModel);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(M(0), Vector2(-0.01, 0.03));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// Forward motion makes both mounting angles observable.
TEST(NhcFactor, MountJacobianFullRank) {
  const Calib calibration(M(0), Pose3(), {Calib::Pitch, Calib::Yaw});
  const NhcFactor factor(X(0), V(0), Vector3::Zero(), calibration, kModel);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kPose.rotation().rotate(Vector3(7.0, 0, 0)));
  values.insert(M(0), Vector2(0, 0));
  std::vector<Matrix> H(factor.size());
  factor.unwhitenedError(values, &H);
  EXPECT(assert_equal(Matrix((Matrix22() << 0.0, -7.0, 7.0, 0.0).finished()),
                      H.at(2), 1e-9));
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
    const Calib calibration(arm, Pose3(), {Calib::Tx, Calib::Ty, Calib::Tz});
    graph.emplace_shared<NhcFactor>(X(i), V(i), rates[i], calibration,
                                    noiseModel::Isotropic::Sigma(2, 0.01));
  }
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(offset, result.at<Vector3>(arm), 1e-6));
}

// Recover pitch and yaw without a mounting prior. A reversed initial heading
// selects the opposite forward axis under diagonal noise.
TEST(NhcFactor, RecoverMountAngles) {
  const double speed = 4.0;
  const Vector2 trueMountAngles(-0.05, 0.08);
  const Rot3 trueMountRotation = NhcFactor::MountRotation(trueMountAngles);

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
    graph.emplace_shared<NhcFactor>(
        X(i), V(i), Vector3::Zero(),
        Pose3Calibration(M(0), Pose3(), {Calib::Pitch, Calib::Yaw}),
        noiseModel::Diagonal::Sigmas(Vector2(0.03, 0.02)));
    initial.insert(X(i), pose);
    initial.insert(V(i), worldVelocity);
  }

  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(trueMountAngles, result.at<Vector2>(M(0)), 1e-3));

  initial.update(M(0), Vector2(0.0, M_PI));
  const Values flipped = LevenbergMarquardtOptimizer(graph, initial).optimize();
  const Rot3 rotation = NhcFactor::MountRotation(flipped.at<Vector2>(M(0)));
  EXPECT(assert_equal(Unit3(-trueMountRotation.rotate(Vector3::UnitX())),
                      Unit3(rotation.rotate(Vector3::UnitX())), 1e-3));
}

}  // namespace optimization
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
