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
  const Rot3 mount = NhcFactor::MountRotation(angles, kMountRotation);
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

// All parameterizations describe the same nontrivial frame.
TEST(NhcFactor, Pose3CalibrationModes) {
  const Key arm = M(1), angles = M(2), yaw = M(3), rot = M(4), full = M(5);
  const Vector2 correction{-0.2, 0.3};
  const Pose3 reference(kMountRotation, kLeverArm);
  const Rot3 rotation = kMountRotation * Rot3::Rz(correction.y()) *
                        Rot3::Ry(correction.x());
  const Pose3 frame(rotation, kLeverArm);
  const Pose3 yawReference(rotation * Rot3::Rz(-correction.y()), kLeverArm);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(arm, kLeverArm);
  values.insert(angles, correction);
  values.insert(yaw, correction.y());
  values.insert(rot, rotation);
  values.insert(full, frame);
  const NhcFactor fixed(X(0), V(0), kAngularVelocity, frame, kModel);
  for (const auto& calibration : {
           Pose3Calibration::Fixed(frame), Pose3Calibration::Full(full),
           Pose3Calibration::Yaw(yaw, yawReference),
           Pose3Calibration::PitchYaw(angles, reference),
           Pose3Calibration::Rotation(rot, kLeverArm),
           Pose3Calibration::Translation(arm, rotation),
           Pose3Calibration::TranslationPitchYaw(arm, angles, kMountRotation)}) {
    const NhcFactor factor(X(0), V(0), kAngularVelocity, calibration, kModel);
    EXPECT(assert_equal(frame, calibration.resolve(values), 1e-12));
    EXPECT(assert_equal(fixed.unwhitenedError(values),
                        factor.unwhitenedError(values), 1e-12));
    size_t dimension = 0;
    for (Key key : calibration.keys()) dimension += values.at(key).dim();
    EXPECT(dimension == calibration.dim());
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);
  }
}

// A nonidentity reference keeps its lever arm and zero correction roll
// throughout optimization, without a calibration prior.
TEST(NhcFactor, ExactMountConstraints) {
  const Pose3 reference(Rot3::Rx(0.7), kLeverArm);
  const auto calibration = Pose3Calibration::PitchYaw(M(0), reference);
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

// Velocity and arm are both Vector3 but must occupy distinct key slots.
TEST(NhcFactor, DuplicateCalibrationKey) {
  CHECK_EXCEPTION(NhcFactor(X(0), V(0), kAngularVelocity, V(0), kModel),
                  std::invalid_argument);
  CHECK_EXCEPTION(NhcFactor(X(0), V(0), kAngularVelocity, M(0), M(0), kModel),
                  std::invalid_argument);
}

// Cloning preserves calibration keys and the shared analytic model.
TEST(NhcFactor, CloneCalibration) {
  const Key arm = symbol_shorthand::L(0);
  const NhcFactor factor(X(0), V(0), kAngularVelocity, arm, M(0),
                         kMountRotation, kModel);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(arm, kLeverArm);
  values.insert(M(0), Vector2(-0.13, 0.24));
  const auto copy = factor.clone();
  EXPECT(dynamic_cast<const NhcFactor*>(copy.get()) != nullptr);
  EXPECT(factor.equals(*copy));
  EXPECT(assert_equal(*factor.linearize(values), *copy->linearize(values)));
}

// The single calibration slot distinguishes arm-only and angle-only factors,
// even if they use the same key and the same fixed member values.
TEST(NhcFactor, CalibrationModes) {
  const Key c = M(0), arm = symbol_shorthand::L(0);
  const NhcFactor armOnly(X(0), V(0), kAngularVelocity, c,
                          kMountRotation, kModel);
  const NhcFactor anglesOnly(X(0), V(0), kAngularVelocity, Vector3::Zero(),
                             c, kMountRotation, kModel);
  EXPECT(!armOnly.equals(anglesOnly));
  EXPECT(armOnly.keys() == KeyVector({X(0), V(0), c}));
  EXPECT(anglesOnly.keys() == KeyVector({X(0), V(0), c}));
  const NhcFactor both(X(0), V(0), kAngularVelocity, arm, c,
                       kMountRotation, kModel);
  EXPECT(both.keys() == KeyVector({X(0), V(0), arm, c}));
  EXPECT(assert_equal(Vector(kLeverArm), Vector(
      NhcFactor(X(0), V(0), kAngularVelocity, kLeverArm, c, kModel).leverArm())));
  CHECK_EXCEPTION(armOnly.leverArm(), std::logic_error);
}

// A rolled reference mount must preserve the pitch/yaw chain rule.
TEST(NhcFactor, RolledMountJacobian) {
  const Rot3 base = Rot3::Rx(M_PI / 2.0) * Rot3::RzRyRx(0.05, -0.04, 0.03);
  const NhcFactor factor(X(0), V(0), kAngularVelocity, kLeverArm, M(0), base,
                         kModel);
  Values values;
  values.insert(X(0), kPose);
  values.insert(V(0), kVelocity);
  values.insert(M(0), Vector2(-0.01, 0.03));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// Forward motion makes both mounting angles observable.
TEST(NhcFactor, MountJacobianFullRank) {
  const NhcFactor factor(X(0), V(0), Vector3::Zero(), Vector3::Zero(), M(0),
                         kModel);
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
    graph.emplace_shared<NhcFactor>(X(i), V(i), rates[i], arm,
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
        X(i), V(i), Vector3::Zero(), Vector3::Zero(), M(0),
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
