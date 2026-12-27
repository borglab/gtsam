/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 *  testBodyVelocityFactor.cpp
 *  Unit tests for BodyVelocityFactor and BodyVelocityFactorCalib
 *  Author: DLuminary, December 2026
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/navigation/BodyVelocityFactor.h>
#include <gtsam/navigation/NhcFactor.h>
#include <gtsam/navigation/Scenario.h>
#include <gtsam/navigation/VelocityAtFrame.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <cmath>
#include <vector>

using namespace gtsam;
using symbol_shorthand::P;
using symbol_shorthand::S;
using symbol_shorthand::V;
using symbol_shorthand::X;

namespace {
SharedNoiseModel unitModel() { return noiseModel::Unit::Create(3); }

// A sensor ahead of and below the body origin that looks down and to the side.
Pose3 bodyPoseOfSensor() {
  return Pose3(Rot3::Ypr(0.4, -0.7, 0.2), Point3(1.5, -0.3, 0.6));
}

// Quadratic form that a factor adds to the graph, without its constant term.
Matrix quadraticForm(const GaussianFactor& factor) {
  Matrix information = HessianFactor(factor).augmentedInformation();
  information.bottomRightCorner<1, 1>().setZero();
  return information;
}
}  // namespace

/* ************************************************************************* */
namespace body_velocity_motion {

ConstantTwistScenario scenario() {
  return ConstantTwistScenario(Vector3{0.1, -0.2, 0.3},
                               Vector3{8.0, 0.5, -1.0});
}

// Velocity of the sensor in its own axes, from differences of its position,
// which uses neither the lever-arm formula nor any code under test.
Vector3 differencedSensorVelocity(double t) {
  const double h = 1e-4;
  const Pose3 before = scenario().pose(t - h).compose(bodyPoseOfSensor());
  const Pose3 after = scenario().pose(t + h).compose(bodyPoseOfSensor());
  const Vector3 velocity =
      (after.translation() - before.translation()) / (2.0 * h);
  const Pose3 now = scenario().pose(t).compose(bodyPoseOfSensor());
  return now.rotation().unrotate(velocity);
}

// The shared operation is independent of either factor and its derivatives
// agree with numerical derivatives in the corresponding local coordinates.
TEST(VelocityAtFrame, ValueAndJacobians) {
  const double t = 1.0;
  const Pose3 pose = scenario().pose(t), frame = bodyPoseOfSensor();
  const Vector3 velocity = scenario().velocity_n(t), omega = scenario().omega_b(t);
  Matrix36 H_pose, H_frame;
  Matrix3 H_velocity;
  const Vector3 predicted = VelocityAtFrame(pose, velocity, omega, frame,
                                             H_pose, H_velocity, H_frame);
  EXPECT(assert_equal(differencedSensorVelocity(t), predicted, 1e-6));
  EXPECT(assert_equal(
      numericalDerivative11<Vector3, Pose3>(
          [&](const Pose3& p) {
            return VelocityAtFrame(p, velocity, omega, frame);
          }, pose),
      H_pose, 1e-6));
  EXPECT(assert_equal(
      numericalDerivative11<Vector3, Vector3>(
          [&](const Vector3& v) {
            return VelocityAtFrame(pose, v, omega, frame);
          }, velocity),
      H_velocity, 1e-6));
  EXPECT(assert_equal(
      numericalDerivative11<Vector3, Pose3>(
          [&](const Pose3& f) {
            return VelocityAtFrame(pose, velocity, omega, f);
          }, frame),
      H_frame, 1e-6));
  Matrix36 H_sensor_pose, H_sensor_frame;
  Matrix3 H_sensor_velocity;
  EXPECT(assert_equal(
      predicted,
      BodyVelocityFactor::SensorVelocity(pose, velocity, omega, frame,
                                         H_sensor_pose, H_sensor_velocity,
                                         H_sensor_frame),
      1e-12));
  EXPECT(assert_equal(H_pose, H_sensor_pose, 1e-12));
  EXPECT(assert_equal(H_velocity, H_sensor_velocity, 1e-12));
  EXPECT(assert_equal(H_frame, H_sensor_frame, 1e-12));
}

// The error is zero for the velocity with which the sensor really moves, and
// otherwise the difference from it, in the axes of the sensor.
TEST(BodyVelocityFactor, ErrorIsSensorVelocityMinusMeasured) {
  for (const double t : {0.0, 1.0, 2.5}) {
    const Vector3 measured = differencedSensorVelocity(t);
    const Vector3 offset{0.3, -0.2, 0.1};
    const BodyVelocityFactor factor(X(0), V(0), measured - offset, unitModel(),
                                    scenario().omega_b(t), bodyPoseOfSensor());
    EXPECT(assert_equal(
        offset,
        factor.evaluateError(scenario().pose(t), scenario().velocity_n(t)),
        1e-6));
  }
}

// A sensor at the body origin with the axes of the body measures the body
// velocity, and needs neither the angular velocity nor the sensor pose.
TEST(BodyVelocityFactor, MeasuresTheBodyVelocity) {
  const Pose3 pose = scenario().pose(1.0);
  const Vector3 bodyVelocity{8.0, 0.5, -1.0};
  const BodyVelocityFactor factor(X(0), V(0), bodyVelocity, unitModel());
  EXPECT(assert_equal(
      Vector3::Zero().eval(),
      factor.evaluateError(pose, pose.rotation() * bodyVelocity), 1e-12));

  Values values;
  values.insert(X(0), pose);
  values.insert(V(0), Vector3(pose.rotation() * Vector3{8.0, 0.5, 1.0}));
  EXPECT_DOUBLES_EQUAL(2.0, factor.error(values), 1e-12);
}

// The calibrating factor scales the prediction, and a unit scale reproduces
// the factor with a fixed sensor pose.
TEST(BodyVelocityFactorCalib, ScalesThePrediction) {
  const Pose3 pose = scenario().pose(1.0);
  const Vector3 velocity = scenario().velocity_n(1.0);
  const Vector3 omega = scenario().omega_b(1.0);
  const Vector3 measured{7.0, -3.0, 2.0};
  const BodyVelocityFactor fixed(X(0), V(0), measured, unitModel(), omega,
                                 bodyPoseOfSensor());
  const BodyVelocityFactorCalib calib(X(0), V(0), P(0), S(0), measured,
                                      unitModel(), omega);
  const Vector3 fixedError = fixed.evaluateError(pose, velocity);
  EXPECT(assert_equal(
      fixedError, calib.evaluateError(pose, velocity, bodyPoseOfSensor(), 1.0),
      1e-12));
  EXPECT(assert_equal(
      Vector3(1.1 * (fixedError + measured) - measured),
      calib.evaluateError(pose, velocity, bodyPoseOfSensor(), 1.1), 1e-12));
}

// Analytic Jacobians match numerical derivatives for all variables.
TEST(BodyVelocityFactor, Jacobians) {
  const Vector3 omega{0.4, -0.3, 0.5}, measured{7.0, -3.0, 2.0};
  Values values;
  values.insert(X(0), Pose3(Rot3::Ypr(0.8, -0.35, 0.5), Point3(1, -2, 3)));
  values.insert(V(0), Vector3{14.0, -11.5, 3.7});
  const BodyVelocityFactor fixed(X(0), V(0), measured, unitModel(), omega,
                                 bodyPoseOfSensor());
  EXPECT_CORRECT_FACTOR_JACOBIANS(fixed, values, 1e-5, 1e-6);

  values.insert(P(0), bodyPoseOfSensor());
  values.insert(S(0), 0.95);
  const BodyVelocityFactorCalib calib(X(0), V(0), P(0), S(0), measured,
                                      unitModel(), omega);
  EXPECT_CORRECT_FACTOR_JACOBIANS(calib, values, 1e-5, 1e-6);
}

}  // namespace body_velocity_motion
/* ************************************************************************* */

/* ************************************************************************* */
namespace body_velocity_special_cases {

Values values() {
  Values values;
  values.insert(X(0), Pose3(Rot3::Ypr(0.8, -0.35, 0.5), Point3(1, -2, 3)));
  values.insert(V(0), Vector3{14.0, -11.5, 3.7});
  return values;
}

// Measuring zero lateral and vertical velocity, and leaving the forward
// component unmeasured, is the non-holonomic constraint.
TEST(BodyVelocityFactor, ZeroForwardPrecisionIsNhcFactor) {
  const Vector3 omega{0.4, -0.3, 0.5};
  const Pose3 mounting = bodyPoseOfSensor();
  // Velocity of the sensor, written out independently of both factors.
  const Vector3 velocity = mounting.rotation().unrotate(
      values().at<Pose3>(X(0)).rotation().unrotate(values().at<Vector3>(V(0))) +
      omega.cross(mounting.translation()));
  const double expectedError = 0.5 * (100.0 * velocity.y() * velocity.y() +
                                      25.0 * velocity.z() * velocity.z());
  const NhcFactor nhc(X(0), V(0), omega, mounting.translation(),
                      noiseModel::Diagonal::Sigmas(Vector2{0.1, 0.2}),
                      mounting.rotation());
  const BodyVelocityFactor factor(
      X(0), V(0), Vector3::Zero(),
      noiseModel::Diagonal::Precisions(Vector3{0.0, 100.0, 25.0}), omega,
      mounting);
  EXPECT(assert_equal(quadraticForm(*nhc.linearize(values())),
                      quadraticForm(*factor.linearize(values())), 1e-6));
  EXPECT_DOUBLES_EQUAL(expectedError, factor.error(values()), 1e-6);
  EXPECT_DOUBLES_EQUAL(expectedError, nhc.error(values()), 1e-6);
}

// Velocities along four beams give the same quadratic form as one factor whose
// noise model holds the beam directions, and as one factor per beam.
TEST(BodyVelocityFactor, BeamsAsOneFactorOrOnePerBeam) {
  const Matrix43 beams{{0.5, 0.0, 0.866},
                       {-0.5, 0.0, 0.866},
                       {0.0, 0.5, 0.866},
                       {0.0, -0.5, 0.866}};
  const Vector4 beamVelocities{12.0, -7.0, 3.0, 4.5};
  const Vector4 invSigmas{20.0, 50.0, 40.0, 25.0};
  const Vector3 omega{0.4, -0.3, 0.5};

  // One row per beam.
  Matrix36 D_pose;
  Matrix3 D_velocity;
  const Vector3 sensorVelocity = BodyVelocityFactor::SensorVelocity(
      values().at<Pose3>(X(0)), values().at<Vector3>(V(0)), omega,
      bodyPoseOfSensor(), D_pose, D_velocity);
  const Matrix43 whitened = invSigmas.asDiagonal() * beams;
  const JacobianFactor perBeam(
      X(0), whitened * D_pose, V(0), whitened * D_velocity,
      invSigmas.asDiagonal() * (beamVelocities - beams * sensorVelocity));

  // The same measurement as a velocity with an information matrix.
  const Matrix3 information = whitened.transpose() * whitened;
  const Vector3 measured = information.llt().solve(
      whitened.transpose() * invSigmas.asDiagonal() * beamVelocities);
  const BodyVelocityFactor factor(
      X(0), V(0), measured, noiseModel::Gaussian::Information(information),
      omega, bodyPoseOfSensor());
  EXPECT(assert_equal(quadraticForm(perBeam),
                      quadraticForm(*factor.linearize(values())), 1e-5));

  // One factor per beam, for a sensor whose x-axis points along the beam.
  Matrix sum = Matrix::Zero(10, 10);
  for (int i = 0; i < 4; ++i) {
    const Point3 beam = beams.row(i).transpose();
    const Unit3 direction(beam);
    const Matrix32 across = direction.basis();
    const Pose3 beamPose(
        Rot3(direction.unitVector(), across.col(0), across.col(1)),
        Point3(0, 0, 0));
    const double invSigma = beam.norm() * invSigmas(i);
    const BodyVelocityFactor along(
        X(0), V(0), Vector3{beamVelocities(i) / beam.norm(), 0.0, 0.0},
        noiseModel::Diagonal::Precisions(
            Vector3{invSigma * invSigma, 0.0, 0.0}),
        omega, bodyPoseOfSensor() * beamPose);
    sum += quadraticForm(*along.linearize(values()));
  }
  EXPECT(assert_equal(quadraticForm(perBeam), sum, 1e-5));
}

}  // namespace body_velocity_special_cases
/* ************************************************************************* */

/* ************************************************************************* */
namespace body_velocity_calibration {

// Jacobian of all errors with respect to the angles of the mounting and the
// scale, for a level body that moves with each of the given velocities.
Matrix anglesAndScaleJacobian(const std::vector<Vector3>& velocities) {
  Matrix jacobian(3 * velocities.size(), 4);
  for (size_t i = 0; i < velocities.size(); ++i) {
    const BodyVelocityFactorCalib factor(
        X(0), V(0), P(0), S(0), Vector3::Zero(), unitModel(), Vector3::Zero());
    Matrix H_pose, H_velocity, H_sensorPose, H_scale;
    factor.evaluateError(Pose3(), velocities[i], Pose3(), 1.0, H_pose,
                         H_velocity, H_sensorPose, H_scale);
    jacobian.middleRows<3>(3 * i) << H_sensorPose.leftCols<3>(), H_scale;
  }
  return jacobian;
}

// If all three components are measured, known motion in one direction gives the
// scale and two mounting angles, but not the angle about that direction. A
// second direction gives all four, for a positive scale.
TEST(BodyVelocityFactorCalib, OneDirectionLeavesOneAngleFree) {
  const Vector3 forward{20.0, 0.0, 0.0}, sideways{0.0, 5.0, 0.0};
  const auto rank = [](const Matrix& jacobian) {
    return Eigen::FullPivLU<Matrix>(jacobian).rank();
  };
  const Matrix forwardOnly =
      anglesAndScaleJacobian({forward, 0.5 * forward, 1.5 * forward});
  EXPECT_LONGS_EQUAL(3, rank(forwardOnly));
  EXPECT(assert_equal(Vector(Vector::Zero(9)), Vector(forwardOnly.col(0))));
  EXPECT_LONGS_EQUAL(4, rank(anglesAndScaleJacobian({forward, sideways})));
}

// In forward motion, a forward speed alone only determines the product
// scale * speed * cos(yaw). A yawed sensor with a larger scale then fits as
// well as an aligned one, unless the lateral velocity is measured too.
TEST(BodyVelocityFactorCalib, ForwardSpeedLeavesScaleAndYawAmbiguous) {
  const auto cost = [](double yaw, double scale, double lateralPrecision) {
    const auto model =
        noiseModel::Diagonal::Precisions(Vector3{100.0, lateralPrecision, 0.0});
    double sum = 0.0;
    for (const double speed : {5.0, 10.0, 20.0}) {
      const BodyVelocityFactorCalib factor(X(0), V(0), P(0), S(0),
                                           Vector3{1.02 * speed, 0.0, 0.0},
                                           model, Vector3::Zero());
      Values values;
      values.insert(X(0), Pose3());
      values.insert(V(0), Vector3{speed, 0.0, 0.0});
      values.insert(P(0), Pose3(Rot3::Yaw(yaw), Point3::Zero()));
      values.insert(S(0), scale);
      sum += factor.error(values);
    }
    return sum;
  };
  const double yaw = M_PI / 6.0, scale = 1.0 / std::cos(yaw);
  EXPECT_DOUBLES_EQUAL(cost(0.0, 1.0, 0.0), cost(yaw, scale, 0.0), 1e-9);
  // The yawed sensor should have measured a lateral speed of speed * tan(yaw).
  const double lateralCost =
      50.0 * (25.0 + 100.0 + 400.0) * std::pow(std::tan(yaw), 2);
  EXPECT_DOUBLES_EQUAL(cost(0.0, 1.0, 100.0) + lateralCost,
                       cost(yaw, scale, 100.0), 1e-6);
}

// Measurements during known motion that turns and accelerates about all axes.
NonlinearFactorGraph measurementsOfKnownMotion(double scale, Values& initial) {
  NonlinearFactorGraph graph;
  size_t i = 0;
  for (const Vector3& omega :
       {Vector3{0.6, 0.0, 0.0}, Vector3{0.0, -0.5, 0.0}, Vector3{0.0, 0.0, 0.7},
        Vector3{0.3, 0.4, -0.2}}) {
    const Pose3 pose(Rot3::Ypr(0.9 * i, 0.1, -0.2), Point3(1.0 * i, 0, 0));
    const Vector3 velocity{10.0, 4.0 - 3.0 * i, 0.5 * i};
    const Vector3 measured =
        scale * BodyVelocityFactor::SensorVelocity(pose, velocity, omega,
                                                   bodyPoseOfSensor());
    graph.addPrior(X(i), pose, noiseModel::Isotropic::Sigma(6, 1e-4));
    graph.addPrior(V(i), velocity, noiseModel::Isotropic::Sigma(3, 1e-4));
    graph.emplace_shared<BodyVelocityFactorCalib>(
        X(i), V(i), P(0), S(0), measured, noiseModel::Isotropic::Sigma(3, 0.01),
        omega);
    initial.insert(X(i), pose);
    initial.insert(V(i), velocity);
    ++i;
  }
  return graph;
}

// Known motion about all axes determines the sensor pose and the scale.
TEST(BodyVelocityFactorCalib, RecoversSensorPoseAndScale) {
  Values initial;
  const NonlinearFactorGraph graph = measurementsOfKnownMotion(1.03, initial);
  initial.insert(P(0),
                 bodyPoseOfSensor().retract(
                     (Vector6() << 0.1, -0.1, 0.1, 0.2, 0.1, -0.2).finished()));
  initial.insert(S(0), 1.0);
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(bodyPoseOfSensor(), result.at<Pose3>(P(0)), 1e-3));
  EXPECT_DOUBLES_EQUAL(1.03, result.at<double>(S(0)), 1e-4);
}

// Small sigmas in the priors hold the lever arm and the scale at their prior
// values, even if the measurements disagree with them.
TEST(BodyVelocityFactorCalib, SmallSigmasHoldParts) {
  Values initial;
  NonlinearFactorGraph graph = measurementsOfKnownMotion(1.03, initial);
  const Pose3 nominal(
      bodyPoseOfSensor().rotation(),
      bodyPoseOfSensor().translation() + Point3(0.3, -0.2, 0.1));
  graph.addPrior(
      P(0), nominal,
      noiseModel::Diagonal::Sigmas(
          (Vector6() << 1.0, 1.0, 1.0, 1e-6, 1e-6, 1e-6).finished()));
  graph.addPrior(S(0), 1.0, noiseModel::Isotropic::Sigma(1, 1e-6));
  initial.insert(P(0), nominal);
  initial.insert(S(0), 1.0);
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(nominal.translation(),
                      result.at<Pose3>(P(0)).translation(), 1e-6));
  EXPECT_DOUBLES_EQUAL(1.0, result.at<double>(S(0)), 1e-6);
}

}  // namespace body_velocity_calibration
/* ************************************************************************* */

// Clones are equal, and factors that differ in a key, the noise model, or any
// field are not.
TEST(BodyVelocityFactor, EqualsAndClone) {
  const Vector3 measured{1.0, 2.0, 3.0}, omega{0.1, 0.2, 0.3};
  const Vector3 other{4.0, 5.0, 6.0};
  const auto otherModel = noiseModel::Isotropic::Sigma(3, 2.0);
  const BodyVelocityFactor factor(X(0), V(0), measured, unitModel(), omega,
                                  bodyPoseOfSensor());
  EXPECT(factor.equals(*factor.clone()));
  EXPECT(!factor.equals(BodyVelocityFactor(X(0), V(0), other, unitModel(),
                                           omega, bodyPoseOfSensor())));
  EXPECT(!factor.equals(BodyVelocityFactor(X(0), V(0), measured, unitModel(),
                                           other, bodyPoseOfSensor())));
  EXPECT(!factor.equals(
      BodyVelocityFactor(X(0), V(0), measured, unitModel(), omega, Pose3())));
  EXPECT(!factor.equals(BodyVelocityFactor(X(0), V(1), measured, unitModel(),
                                           omega, bodyPoseOfSensor())));
  EXPECT(!factor.equals(BodyVelocityFactor(X(0), V(0), measured, otherModel,
                                           omega, bodyPoseOfSensor())));

  const BodyVelocityFactorCalib calib(X(0), V(0), P(0), S(0), measured,
                                      unitModel(), omega);
  EXPECT(calib.equals(*calib.clone()));
  EXPECT(!calib.equals(BodyVelocityFactorCalib(X(0), V(0), P(0), S(0), other,
                                               unitModel(), omega)));
  EXPECT(!calib.equals(BodyVelocityFactorCalib(X(0), V(0), P(0), S(0), measured,
                                               unitModel(), other)));
  EXPECT(!calib.equals(BodyVelocityFactorCalib(X(0), V(0), P(0), S(1), measured,
                                               unitModel(), omega)));
  EXPECT(!calib.equals(BodyVelocityFactorCalib(X(0), V(0), P(0), S(0), measured,
                                               otherModel, omega)));
  EXPECT(!calib.equals(factor));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
