/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testScenarioRunner.cpp
 * @brief   test ImuFacor with ScenarioRunner class
 * @author  Frank Dellaert
 */

// #define ENABLE_TIMING // uncomment for timing results

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/VectorConstants.h>
#include <gtsam/base/timing.h>
#include <gtsam/navigation/ChebyshevScenario.h>
#include <gtsam/navigation/ScenarioRunner.h>

#include <cmath>

using namespace std;
using namespace gtsam;

static const double kDegree = M_PI / 180.0;
static const double kDt = 1e-2;

// realistic white noise strengths are 0.5 deg/sqrt(hr) and 0.1 (m/s)/sqrt(h)
static const double kGyroSigma = 0.5 * kDegree / 60;
static const double kAccelSigma = 0.1 / 60.0;

static const Vector3 kAccBias(0.2, 0, 0), kRotBias(0.1, 0, 0.3);
static const imuBias::ConstantBias kNonZeroBias(kAccBias, kRotBias);

// Create default parameters with Z-up and above noise parameters
static std::shared_ptr<PreintegrationParams> defaultParams() {
  auto p = PreintegrationParams::MakeSharedU(10);
  p->gyroscopeCovariance = kGyroSigma * kGyroSigma * I_3x3;
  p->accelerometerCovariance = kAccelSigma * kAccelSigma * I_3x3;
  p->integrationCovariance = 0.0000001 * I_3x3;
  return p;
}

#define EXPECT_NEAR(a, b, c) EXPECT(assert_equal(Vector(a), Vector(b), c));

/* ************************************************************************* */
TEST(ScenarioRunner, FreefallSpecificForce) {
  auto params = defaultParams();
  const AcceleratingScenario scenario(Rot3(), Point3::Zero(), Vector3::Zero(),
                                      params->n_gravity);
  const ScenarioRunner runner(scenario, params, kDt);
  EXPECT(assert_equal(Vector(Vector3::Zero()),
                      Vector(runner.actualSpecificForce(0.0))));
}

/* ************************************************************************* */
TEST(ScenarioRunner, RotatedSensorFrame) {
  const Vector3 omega_b(0.2, -0.3, 0.4);
  const ConstantTwistScenario scenario(omega_b, Vector3::Zero());
  auto params = defaultParams();
  const Rot3 body_R_sensor = Rot3::RzRyRx(0.2, -0.4, 0.7);
  params->body_P_sensor = Pose3(body_R_sensor, Point3::Zero());
  const ScenarioRunner runner(scenario, params, kDt);

  EXPECT(assert_equal(body_R_sensor.unrotate(omega_b),
                      runner.actualAngularVelocity(0.0)));
  EXPECT(assert_equal(body_R_sensor.unrotate(Vector3(0.0, 0.0, 10.0)),
                      runner.actualSpecificForce(0.0)));
}

/* ************************************************************************* */
TEST(ScenarioRunner, LeverArmCentripetalAcceleration) {
  const Vector3 omega_b(0.0, 0.0, 2.0);
  const ConstantTwistScenario scenario(omega_b, Vector3::Zero());
  auto params = defaultParams();
  params->body_P_sensor = Pose3(Rot3(), Point3(1.0, 0.0, 0.0));
  const ScenarioRunner runner(scenario, params, kDt);

  EXPECT(assert_equal(Vector3(-4.0, 0.0, 10.0),
                      runner.actualSpecificForce(0.0)));
  EXPECT(assert_equal(Vector3(0, 0, 0), scenario.alpha_b(0.0)));
  EXPECT(assert_equal(scenario.navState(0.5),
                      runner.predict(runner.integrate(0.5)), 1e-9));
}

/* ************************************************************************* */
namespace angular_acceleration {
// A quadratic yaw trajectory exercises the inherited finite difference.
class ChangingYaw : public Scenario {
 public:
  Pose3 pose(double t) const override {
    return Pose3(Rot3::Yaw(t * t), Point3::Zero());
  }
  Vector3 omega_b(double t) const override { return Vector3(0, 0, 2 * t); }
  Vector3 velocity_n(double t) const override { return Vector3::Zero(); }
  Vector3 acceleration_n(double t) const override { return Vector3::Zero(); }
};

// The slope of omega_z = 2t is independent of the clock's time origin.
TEST(Scenario, AngularAccelerationAtLargeTimestamps) {
  const ChangingYaw motion;
  // At Unix epoch scale the requested step rounds to a different interval.
  const double unixTime = 1.7e9;
  EXPECT(assert_equal(Vector3(0, 0, 2), motion.alpha_b(unixTime), 1e-12));

  // Here both 10 microsecond perturbations round back to the query time.
  const double largeTime = 1e12;
  EXPECT(assert_equal(Vector3(0, 0, 2), motion.alpha_b(largeTime), 1e-12));
}

// Quadratic yaw gives constant tangential acceleration at a one-meter offset.
TEST(ScenarioRunner, ChebyshevLeverArmNearNodes) {
  const ChangingYaw yaw;
  const ChebyshevScenario motion(NavStateSequence{{0.0, yaw.navState(0.0)},
                                                  {0.4, yaw.navState(0.4)},
                                                  {1.0, yaw.navState(1.0)}});
  auto params = defaultParams();
  params->body_P_sensor = Pose3(Rot3(), Point3(1, 0, 0));
  const ScenarioRunner runner(motion, params, kDt);
  for (double t : {0.0, 1e-11, 0.5 - 1e-11, 0.5, 0.5 + 1e-11,
                   std::nextafter(1.0, 0.0), 1.0}) {
    EXPECT(assert_equal(Vector3(0, 0, 2), motion.alpha_b(t), 1e-12));
    EXPECT(assert_equal(Vector3(-4 * t * t, 2, 10),
                        runner.actualSpecificForce(t), 1e-12));
  }
}

// Differentiate the sensor position independently and check both IMU frames.
TEST(ScenarioRunner, TangentialAcceleration) {
  const ChangingYaw motion;
  auto params = defaultParams();
  const Rot3 body_R_sensor = Rot3::RzRyRx(0.3, -0.4, 0.5);
  const Point3 arm(1, 0, 0);
  params->body_P_sensor = Pose3(body_R_sensor, arm);
  const ScenarioRunner runner(motion, params, kDt);
  const double t = 0.5;
  const Pose3 sensorPose = motion.pose(t) * *params->body_P_sensor;
  const auto position = [&](double time) {
    return motion.pose(time).transformFrom(arm);
  };
  const double h = 1e-4;
  const Vector3 acceleration =
      (position(t + h) - 2 * position(t) + position(t - h)) / (h * h);
  EXPECT(assert_equal(Vector3(0, 0, 2), motion.alpha_b(t), 1e-9));
  EXPECT(assert_equal(sensorPose.rotation().unrotate(acceleration -
                      params->n_gravity), runner.actualSpecificForce(t), 1e-7));
  EXPECT(assert_equal(body_R_sensor.unrotate(Vector3(0, 0, 1)),
                      runner.actualAngularVelocity(t)));

  // The estimator removes centripetal acceleration; the tangential term
  // remains because angular acceleration is unavailable to a single sample.
  const PreintegratedImuMeasurements pim(params);
  const auto [acc, omega] = pim.correctMeasurementsBySensorPose(
      runner.actualSpecificForce(t), runner.actualAngularVelocity(t));
  EXPECT(assert_equal(Vector3(0, 2, 10), acc, 1e-9));
  EXPECT(assert_equal(Vector3(0, 0, 1), omega));
}

// Estimating the sensor origin directly preserves the full acceleration even
// when the lever arm's tangential contribution cannot be removed.
TEST(ScenarioRunner, ChangingRateSensorTrajectory) {
  const ChangingYaw motion;
  auto params = defaultParams();
  const Pose3 body_P_sensor(Rot3::Rx(0.3), Point3(1, 0, 0));
  params->body_P_sensor = body_P_sensor;
  const ScenarioRunner runner(motion, params, kDt);
  const auto sensorParams = defaultParams();
  const NavState initial(body_P_sensor, Vector3::Zero());
  const Pose3 expectedPose = motion.pose(1) * body_P_sensor;
  const Vector3 expectedVelocity =
      motion.rotation(1).rotate(Vector3(0, 2, 0));
  const NavState expected(expectedPose, expectedVelocity);
  const auto error = [&](size_t steps) {
    const double dt = 1.0 / steps;
    PreintegratedImuMeasurements pim(sensorParams);
    for (size_t i = 0; i < steps; ++i) {
      const double t = i * dt;
      pim.integrateMeasurement(runner.actualSpecificForce(t),
                               runner.actualAngularVelocity(t), dt);
    }
    return expected.localCoordinates(pim.predict(initial, {})).norm();
  };
  const double coarseError = error(8), fineError = error(128);
  EXPECT(fineError < coarseError / 4);
  EXPECT(fineError < 0.04);
}
}  // namespace angular_acceleration

/* ************************************************************************* */
namespace rotating_earth {

// A stationary receiver has nonzero gyro and position-dependent specific force.
TEST(ScenarioRunner, StationaryEarth) {
  constexpr double rate = 7.292115e-5;
  auto params = defaultParams();
  params->omegaCoriolis = Vector3(0, 0, rate);
  const Point3 position(6378137, 0, 0);
  const Rot3 attitude = Rot3::Ry(0.4);
  const AcceleratingScenario motion(attitude, position, Vector3::Zero(),
                                    Vector3::Zero());
  const ScenarioRunner runner(motion, params, 0.125);
  EXPECT(assert_equal(attitude.unrotate(Vector3(0, 0, rate)),
                      runner.actualAngularVelocity(0)));
  EXPECT(assert_equal(attitude.unrotate(Vector3(-rate * rate * position.x(),
                                               0, 10)),
                      runner.actualSpecificForce(0)));
  EXPECT(assert_equal(motion.navState(1), runner.predict(runner.integrate(1)),
                      1e-5));
}

// Coriolis and centrifugal terms have independently known Cartesian components.
TEST(ScenarioRunner, MovingEarth) {
  constexpr double rate = 0.2;  // Exaggerated rate to resolve both terms.
  const AcceleratingScenario motion(Rot3(), Point3(5, 3, 2),
                                    Vector3(4, 2, 1), Vector3(1, 0, 0));
  auto params = defaultParams();
  params->omegaCoriolis = Vector3(0, 0, rate);
  const ScenarioRunner coarse(motion, params, 0.125);
  const ScenarioRunner fine(motion, params, 0.015625);
  EXPECT(assert_equal(Vector3(1 - 2 * rate * 2 - rate * rate * 5,
                              2 * rate * 4 - rate * rate * 3, 10),
                      fine.actualSpecificForce(0)));
  EXPECT(assert_equal(Vector3(0, 0, rate), fine.actualAngularVelocity(0)));
  const NavState expected = motion.navState(1);
  const double coarseError =
      expected.localCoordinates(coarse.predict(coarse.integrate(1))).norm();
  const double fineError =
      expected.localCoordinates(fine.predict(fine.integrate(1))).norm();
  EXPECT(fineError < coarseError / 4);
  EXPECT(fineError < 0.04);
}

// Transform an independently specified inertial trajectory to navigation
// coordinates. The inertial acceleration and gyro are known directly.
class InertialTrajectory : public Scenario {
 public:
  const Vector3 earthRate{0, 0, 0.2};
  const Vector3 inertialRate{0.3, -0.4, 0.1};
  const Vector3 acceleration{0.5, -0.8, 0.7};
  const Point3 position0{5, -2, 1};
  const Vector3 velocity0{2, 3, -1};
  const Rot3 attitude0 = Rot3::RzRyRx(0.2, -0.3, 0.4);

  Rot3 inertialAttitude(double t) const {
    return attitude0 * Rot3::Expmap(inertialRate * t);
  }

  Rot3 nav_R_inertial(double t) const {
    return Rot3::Yaw(-earthRate.z() * t);
  }

  Pose3 pose(double t) const override {
    return Pose3(nav_R_inertial(t) * inertialAttitude(t),
                 nav_R_inertial(t).rotate(position0 + velocity0 * t +
                                          0.5 * acceleration * t * t));
  }

  Vector3 velocity_n(double t) const override {
    return nav_R_inertial(t).rotate(velocity0 + acceleration * t) -
           earthRate.cross(pose(t).translation());
  }

  Vector3 acceleration_n(double t) const override {
    return nav_R_inertial(t).rotate(acceleration) -
           2 * earthRate.cross(velocity_n(t)) -
           earthRate.cross(earthRate.cross(pose(t).translation()));
  }

  Vector3 omega_b(double t) const override {
    return inertialRate - rotation(t).unrotate(earthRate);
  }

  Vector3 alpha_b(double t) const override {
    return inertialRate.cross(rotation(t).unrotate(earthRate));
  }
};

// Inertial measurements stay the same upon expressing the trajectory in
// rotating coordinates, including a displaced, rotated sensor.
TEST(ScenarioRunner, TransformedInertialTrajectory) {
  const InertialTrajectory motion;
  auto params = defaultParams();
  params->omegaCoriolis = motion.earthRate;
  const Rot3 body_R_sensor = Rot3::RzRyRx(-0.3, 0.5, 0.1);
  for (const Point3& arm : {Point3(0, 0, 0), Point3(1, -0.4, 0.2)}) {
    params->body_P_sensor = Pose3(body_R_sensor, arm);
    const ScenarioRunner coarse(motion, params, 0.125);
    const ScenarioRunner fine(motion, params, 0.015625);
    for (double t : {0.0, 0.5, 1.0}) {
      const Vector3 expectedForce =
          motion.inertialAttitude(t).unrotate(motion.acceleration -
                                             params->n_gravity) +
          motion.inertialRate.cross(motion.inertialRate.cross(arm));
      EXPECT(assert_equal(body_R_sensor.unrotate(expectedForce),
                          fine.actualSpecificForce(t), 1e-9));
      EXPECT(assert_equal(body_R_sensor.unrotate(motion.inertialRate),
                          fine.actualAngularVelocity(t), 1e-9));
    }
    const NavState expected = motion.navState(1);
    const double coarseError =
        expected.localCoordinates(coarse.predict(coarse.integrate(1))).norm();
    const double fineError =
        expected.localCoordinates(fine.predict(fine.integrate(1))).norm();
    EXPECT(fineError < coarseError / 4 || fineError < 1e-9);
    EXPECT(fineError < 0.05);
    // The shared measurement generator also drives combined preintegration.
    auto combinedParams = PreintegrationCombinedParams::MakeSharedU(10);
    combinedParams->omegaCoriolis = motion.earthRate;
    combinedParams->body_P_sensor = params->body_P_sensor;
    const CombinedScenarioRunner combined(motion, combinedParams, 0.015625);
    EXPECT(assert_equal(fine.predict(fine.integrate(1)),
                        combined.predict(combined.integrate(1)), 1e-9));
  }
}

// A zero Earth rate and identity sensor pose retain the inertial behavior.
TEST(ScenarioRunner, ZeroRateAndOffset) {
  const ConstantTwistScenario motion(Vector3(0.1, 0.2, -0.3),
                                     Vector3(2, 3, 4));
  auto params = defaultParams();
  const ScenarioRunner runner(motion, params, 0.125);
  const Vector3 gyro = runner.actualAngularVelocity(0.5);
  const Vector3 acc = runner.actualSpecificForce(0.5);
  const NavState predicted = runner.predict(runner.integrate(1));
  params->omegaCoriolis = Vector3::Zero();
  params->body_P_sensor = Pose3();
  EXPECT(assert_equal(gyro, runner.actualAngularVelocity(0.5)));
  EXPECT(assert_equal(acc, runner.actualSpecificForce(0.5)));
  EXPECT(assert_equal(predicted, runner.predict(runner.integrate(1))));
}

// Preserve the position NEES experiment using the physical rotating-frame
// covariance, computed at a known nominal initial state.
TEST(ScenarioRunner, RotatingEarthPositionNEES) {
  const InertialTrajectory motion;
  auto params = defaultParams();
  params->omegaCoriolis = motion.earthRate;
  params->integrationCovariance = Matrix3::Zero();
  const ScenarioRunner runner(motion, params, 0.03125);
  const auto pim = runner.integrate(1);
  const NavState nominal = runner.predict(pim);
  const Matrix3 covariance =
      pim.residualCovarianceAt(nominal.attitude()).block<3, 3>(3, 3);
  const Matrix3 empirical = runner.estimateCovariance(1, 1000).block<3, 3>(3, 3);
  const double positionNEES = covariance.ldlt().solve(empirical).trace();
  DOUBLES_EQUAL(3.0, positionNEES, 0.3);
}
}  // namespace rotating_earth

/* ************************************************************************* */
TEST(ScenarioRunner, SensorFrameBiasHandling) {
  const Vector3 omega_b(0.0, 0.0, 0.5);
  const ConstantTwistScenario scenario(omega_b, Vector3::Zero());
  auto params = defaultParams();
  params->body_P_sensor =
      Pose3(Rot3::Yaw(M_PI_2), Point3(0.2, 0.0, 0.0));
  const ScenarioRunner runner(scenario, params, kDt);
  const imuBias::ConstantBias sensorBias(Vector3(0.1, -0.2, 0.3),
                                         Vector3(-0.1, 0.2, -0.3));
  PreintegratedImuMeasurements pim(params, sensorBias);

  const Vector3 measuredAcc =
      runner.actualSpecificForce(0.0) + sensorBias.accelerometer();
  const Vector3 measuredOmega =
      runner.actualAngularVelocity(0.0) + sensorBias.gyroscope();
  pim.integrateMeasurement(measuredAcc, measuredOmega, kDt);

  const NavState initial(scenario.pose(0.0), scenario.velocity_n(0.0));
  EXPECT(assert_equal(scenario.pose(kDt), pim.predict(initial, sensorBias).pose(),
                      1e-9));
}

/* ************************************************************************* */
TEST(ScenarioRunner, Spin) {
  gttic(Spin);
  //  angular velocity 6 degree/sec
  const double w = 6 * kDegree;
  const Vector3 W(0, 0, w), V(0, 0, 0);
  const ConstantTwistScenario scenario(W, V);

  auto p = defaultParams();
  ScenarioRunner runner(scenario, p, kDt);
  const double T = 2 * kDt;  // seconds

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

#if 0
  // Check sampled noise is kosher
  Matrix6 expected;
  expected << p->accelerometerCovariance / kDt, Z_3x3,  //
      Z_3x3, p->gyroscopeCovariance / kDt;
  Matrix6 actual = runner.estimateNoiseCovariance(1000);
  EXPECT(assert_equal(expected, actual, 1e-2));
#endif

  // Check calculated covariance against Monte Carlo estimate
  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 1e-5));
}

/* ************************************************************************* */
namespace forward {
const double v = 2;  // m/s
ConstantTwistScenario scenario(Z_3x1, Vector3(v, 0, 0));
}
/* ************************************************************************* */
TEST(ScenarioRunner, Forward) {
  gttic(Forward);
  using namespace forward;
  ScenarioRunner runner(scenario, defaultParams(), kDt);
  const double T = 0.1;  // seconds

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 1e-5));
}

/* ************************************************************************* */
TEST(ScenarioRunner, ForwardWithBias) {
  gttic(ForwardWithBias);
  using namespace forward;
  ScenarioRunner runner(scenario, defaultParams(), kDt);
  const double T = 0.1;  // seconds

  auto pim = runner.integrate(T, kNonZeroBias);
  Matrix9 estimatedCov = runner.estimateCovariance(T, 100, kNonZeroBias);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, Circle) {
  gttic(Circle);
  // Forward velocity 2m/s, angular velocity 6 degree/sec
  const double v = 2, w = 6 * kDegree;
  ConstantTwistScenario scenario(Vector3(0, 0, w), Vector3(v, 0, 0));

  ScenarioRunner runner(scenario, defaultParams(), kDt);
  const double T = 0.1;  // seconds

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 0.1));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 1e-5));
}

/* ************************************************************************* */
TEST(ScenarioRunner, Loop) {
  gttic(Loop);
  // Forward velocity 2m/s
  // Pitch up with angular velocity 6 degree/sec (negative in FLU)
  const double v = 2, w = 6 * kDegree;
  ConstantTwistScenario scenario(Vector3(0, -w, 0), Vector3(v, 0, 0));

  ScenarioRunner runner(scenario, defaultParams(), kDt);
  const double T = 0.1;  // seconds

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 0.1));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 1e-5));
}

/* ************************************************************************* */
namespace initial {
const Rot3 nRb;
const Point3 P0(0,0,0);
const Vector3 V0(0, 0, 0);
}

/* ************************************************************************* */
namespace accelerating {
using namespace initial;
const double a = 0.2;  // m/s^2
const Vector3 A(0, a, 0);
const AcceleratingScenario scenario(nRb, P0, V0, A);

const double T = 3;  // seconds
}

/* ************************************************************************* */
TEST(ScenarioRunner, Accelerating) {
  gttic(Accelerating);
  using namespace accelerating;
  ScenarioRunner runner(scenario, defaultParams(), T / 10);

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, AcceleratingWithBias) {
  gttic(AcceleratingWithBias);
  using namespace accelerating;
  ScenarioRunner runner(scenario, defaultParams(), T / 10, kNonZeroBias);

  auto pim = runner.integrate(T, kNonZeroBias);
  Matrix9 estimatedCov = runner.estimateCovariance(T, 100, kNonZeroBias);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, AcceleratingAndRotating) {
  gttic(AcceleratingAndRotating);
  using namespace initial;
  const double a = 0.2;  // m/s^2
  const Vector3 A(0, a, 0), W(0, 0.1, 0);
  const AcceleratingScenario scenario(nRb, P0, V0, A, W);

  const double T = 10;  // seconds
  ScenarioRunner runner(scenario, defaultParams(), T / 10);

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
namespace initial2 {
// No rotation, but non-zero position and velocities
const Rot3 nRb;
const Point3 P0(10, 20, 0);
const Vector3 V0(50, 0, 0);
}

/* ************************************************************************* */
namespace accelerating2 {
using namespace initial2;
const double a = 0.2;  // m/s^2
const Vector3 A(0, a, 0);
const AcceleratingScenario scenario(nRb, P0, V0, A);

const double T = 3;  // seconds
}

/* ************************************************************************* */
TEST(ScenarioRunner, Accelerating2) {
  gttic(Accelerating2);
  using namespace accelerating2;
  ScenarioRunner runner(scenario, defaultParams(), T / 10);

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, AcceleratingWithBias2) {
  gttic(AcceleratingWithBias2);
  using namespace accelerating2;
  ScenarioRunner runner(scenario, defaultParams(), T / 10, kNonZeroBias);

  auto pim = runner.integrate(T, kNonZeroBias);
  Matrix9 estimatedCov = runner.estimateCovariance(T, 100, kNonZeroBias);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, AcceleratingAndRotating2) {
  gttic(AcceleratingAndRotating2);
  using namespace initial2;
  const double a = 0.2;  // m/s^2
  const Vector3 A(0, a, 0), W(0, 0.1, 0);
  const AcceleratingScenario scenario(nRb, P0, V0, A, W);

  const double T = 10;  // seconds
  ScenarioRunner runner(scenario, defaultParams(), T / 10);

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
namespace initial3 {
// Rotation only
// Set up body pointing towards y axis. The body itself has Z axis pointing down
const Rot3 nRb(Point3(0, 1, 0), Point3(1, 0, 0), Point3(0, 0, -1));
const Point3 P0(0,0,0);
const Vector3 V0(0, 0, 0);
}

/* ************************************************************************* */
namespace accelerating3 {
using namespace initial3;
const double a = 0.2;  // m/s^2
const Vector3 A(0, a, 0);
const AcceleratingScenario scenario(nRb, P0, V0, A);

const double T = 3;  // seconds
}

/* ************************************************************************* */
TEST(ScenarioRunner, Accelerating3) {
  gttic(Accelerating3);
  using namespace accelerating3;
  ScenarioRunner runner(scenario, defaultParams(), T / 10);

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, AcceleratingWithBias3) {
  gttic(AcceleratingWithBias3);
  using namespace accelerating3;
  ScenarioRunner runner(scenario, defaultParams(), T / 10, kNonZeroBias);

  auto pim = runner.integrate(T, kNonZeroBias);
  Matrix9 estimatedCov = runner.estimateCovariance(T, 100, kNonZeroBias);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, AcceleratingAndRotating3) {
  gttic(AcceleratingAndRotating3);
  using namespace initial3;
  const double a = 0.2;  // m/s^2
  const Vector3 A(0, a, 0), W(0, 0.1, 0);
  const AcceleratingScenario scenario(nRb, P0, V0, A, W);

  const double T = 10;  // seconds
  ScenarioRunner runner(scenario, defaultParams(), T / 10);

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
namespace initial4 {
// Both rotation and translation
// Set up body pointing towards y axis, and start at 10,20,0 with velocity
// going in X. The body itself has Z axis pointing down
const Rot3 nRb(Point3(0, 1, 0), Point3(1, 0, 0), Point3(0, 0, -1));
const Point3 P0(10, 20, 0);
const Vector3 V0(50, 0, 0);
}

/* ************************************************************************* */
namespace accelerating4 {
using namespace initial4;
const double a = 0.2;  // m/s^2
const Vector3 A(0, a, 0);
const AcceleratingScenario scenario(nRb, P0, V0, A);

const double T = 3;  // seconds
}

/* ************************************************************************* */
TEST(ScenarioRunner, Accelerating4) {
  gttic(Accelerating4);
  using namespace accelerating4;
  ScenarioRunner runner(scenario, defaultParams(), T / 10);

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, AcceleratingWithBias4) {
  gttic(AcceleratingWithBias4);
  using namespace accelerating4;
  ScenarioRunner runner(scenario, defaultParams(), T / 10, kNonZeroBias);

  auto pim = runner.integrate(T, kNonZeroBias);
  Matrix9 estimatedCov = runner.estimateCovariance(T, 100, kNonZeroBias);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
TEST(ScenarioRunner, AcceleratingAndRotating4) {
  gttic(AcceleratingAndRotating4);
  using namespace initial4;
  const double a = 0.2;  // m/s^2
  const Vector3 A(0, a, 0), W(0, 0.1, 0);
  const AcceleratingScenario scenario(nRb, P0, V0, A, W);

  const double T = 10;  // seconds
  ScenarioRunner runner(scenario, defaultParams(), T / 10);

  auto pim = runner.integrate(T);
  EXPECT(assert_equal(scenario.pose(T), runner.predict(pim).pose(), 1e-9));

  Matrix9 estimatedCov = runner.estimateCovariance(T, 100);
  EXPECT_NEAR(estimatedCov.diagonal(), pim.preintMeasCov().diagonal(), 0.1);
  EXPECT(assert_equal(estimatedCov, pim.preintMeasCov(), 0.1));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  auto result = TestRegistry::runAllTests(tr);
#ifdef ENABLE_TIMING
  tictoc_print_();
#endif
  return result;
}
/* ************************************************************************* */
