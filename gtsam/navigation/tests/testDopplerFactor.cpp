/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testDopplerFactor.cpp
 * @brief   Unit tests for DopplerFactor and DopplerFactorArm
 * @date    June 17, 2026
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/navigation/DopplerFactor.h>
#include <gtsam/navigation/tests/gnssTestHelpers.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>

#include <cmath>
#include <limits>
#include <type_traits>

using namespace gtsam;
using namespace gtsam::gnss_test;

// Changing the measured value leaves the range-rate prediction unchanged.
TEST(RangeRateObservation, PredictionAndStorage) {
  const gnss::Epoch<gnss::ClockDifference<gnss::RangeRate>> epoch{1.0};
  static_assert(!std::is_invocable_v<gnss::Observation<gnss::RangeRate>,
                                     Vector3, double>);
  const Vector3 satelliteVelocity(-1200.0, 2400.0, 800.0);
  const Vector3 velocity(0.3, -0.1, 0.05);
  const double drift = 4.5e-9;
  const gnss::RangeRate geometry(sample::kSatPos, satelliteVelocity, 1.2e-9,
                                 sample::kReceiverPos);
  const gnss::Observation<gnss::RangeRate> first(
      sample::kSatPos, satelliteVelocity, 1.2e-9, sample::kReceiverPos,
      kLambdaL1 * 1500.0);
  auto second = first;
  second.measured += 2.0;
  const double prediction = geometry(velocity, drift);
  EXPECT_DOUBLES_EQUAL(prediction - first.measured,
                       epoch.observation(first).residual(velocity, 0.0, drift),
                       1e-10);
  EXPECT_DOUBLES_EQUAL(prediction - second.measured,
                       epoch.observation(second).residual(velocity, 0.0, drift),
                       1e-10);
}

// *************************************************************************
TEST(TestDopplerFactor, Model) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);     // sat ECEF velocity [m/s]
  const Point3 rcvVel(0.3, -0.1, 0.05);            // rover velocity [m/s]
  const double measDoppler = -1500.0;              // [Hz]
  const double satClkDrift = 1.2e-9;               // [s/s]
  const double rcvClkDrift = 4.5e-9;               // [s/s]
  const double dt = 0.2;                           // epoch interval [s]
  const double biasPrev = 1.0e-6;                  // [s]
  const double biasCurr = biasPrev + rcvClkDrift * dt;

  const auto factor = DopplerFactor(
      Key(0), Key(1), Key(2), measDoppler, kLambdaL1, sample::kSatPos, satVel,
      sample::kReceiverPos, dt, satClkDrift);

  const double error =
      factor.evaluateError((Vector3)rcvVel, biasPrev, biasCurr)[0];

  // Reference: range rate via Sagnac-aware LOS, plus the earth-rotation
  // (Sagnac) rate term, minus the measured range rate.  The receiver clock
  // drift is the time-differenced bias, (biasCurr - biasPrev)/dt = rcvClkDrift.
  Point3 e;
  gnss::geometricRange(sample::kSatPos, sample::kReceiverPos, {}, &e);
  const double kSag = gnss::OMGE / kCLight;
  const double sagnacRate =
      kSag * (satVel.x() * sample::kReceiverPos.y() +
              sample::kSatPos.x() * rcvVel.y() -
              satVel.y() * sample::kReceiverPos.x() -
              sample::kSatPos.y() * rcvVel.x());
  const double rangeRate = e.dot(satVel - rcvVel) +
                           kCLight * (rcvClkDrift - satClkDrift) + sagnacRate;
  const double expected = rangeRate - (-kLambdaL1 * measDoppler);
  EXPECT_DOUBLES_EQUAL(expected, error, 1e-6);
  const auto& row = factor.observations().front();
  EXPECT_DOUBLES_EQUAL(error, row.residual(rcvVel, biasPrev, biasCurr), 1e-6);

  Matrix Hvel, Hprev, Hcurr;
  factor.evaluateError((Vector3)rcvVel, biasPrev, biasCurr, &Hvel, &Hprev,
                       &Hcurr);
  const auto fEval = [&factor](const Vector3& v, const double& bp,
                               const double& bc) -> Vector {
    return factor.evaluateError(v, bp, bc);
  };
  EXPECT(assert_equal(numericalDerivative31<Vector, Vector3, double, double>(
                          fEval, (Vector3)rcvVel, biasPrev, biasCurr, 1e-3),
                      Hvel, 1e-5));
  EXPECT(assert_equal(
      Matrix(numericalDerivative32<Vector, Vector3, double, double>(
          fEval, (Vector3)rcvVel, biasPrev, biasCurr, 1e-3)),
      Hprev, 1e-5));
  EXPECT(assert_equal(
      Matrix(numericalDerivative33<Vector, Vector3, double, double>(
          fEval, (Vector3)rcvVel, biasPrev, biasCurr, 1e-3)),
      Hcurr, 1e-5));
}

// *************************************************************************
// Verifies DopplerFactor linearizes to a whitened JacobianFactor.
TEST(TestDopplerFactor, Linearization) {
  const Vector3 velocity(0.3, -0.1, 0.05);
  const double biasPrev = 1.0e-6, biasCurr = 1.0045e-6;
  const DopplerFactor factor(0, 1, 2, -1500.0, kLambdaL1, sample::kSatPos,
                             Point3(-1200.0, 2400.0, 800.0),
                             sample::kReceiverPos, 1.0, 1.2e-9);
  const Values values{{0, genericValue(velocity)},
                      {1, genericValue(biasPrev)},
                      {2, genericValue(biasCurr)}};

  const auto linearized = factor.linearize(values);
  CHECK((std::dynamic_pointer_cast<JacobianFactor>(linearized) != nullptr));
}

// *************************************************************************
// The clock term must depend only on the bias difference: shifting both bias
// states by a common offset leaves the error unchanged (Doppler cannot
// observe the absolute bias, only its rate).
TEST(TestDopplerFactor, CommonBiasOffsetInvariance) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);
  const Vector3 rcvVel(0.3, -0.1, 0.05);
  const double dt = 1.0, biasPrev = 1.0e-6, biasCurr = 1.0045e-6;

  const auto factor = DopplerFactor(0, 1, 2, -1500.0, kLambdaL1,
                                    sample::kSatPos, satVel,
                                    sample::kReceiverPos, dt, 1.2e-9);
  const double e1 = factor.evaluateError(rcvVel, biasPrev, biasCurr)[0];
  const double offset = 3.7e-4;  // common clock offset [s]
  const double e2 =
      factor.evaluateError(rcvVel, biasPrev + offset, biasCurr + offset)[0];
  EXPECT_DOUBLES_EQUAL(e1, e2, 1e-6);
}

// *************************************************************************
// The batch owns the interval used to convert clock bias to drift.
TEST(TestDopplerFactor, InvalidDtThrows) {
  const Point3 satVel(100, 200, 300);
  for (double dt : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::quiet_NaN()}) {
    CHECK_EXCEPTION(DopplerFactor(0, 1, 2, 10.0, kLambdaL1, sample::kSatPos,
                                  satVel, sample::kReceiverPos, dt),
                    std::invalid_argument);
  }
}

// *************************************************************************
TEST(TestDopplerFactor, equals) {
  const Point3 satVel(100, 200, 300);
  const auto f1 = DopplerFactor(0, 1, 2, 10.0, kLambdaL1, sample::kSatPos,
                                satVel, sample::kReceiverPos, 1.0, 0.0);
  const auto f2 = DopplerFactor(0, 1, 2, 10.0, kLambdaL1, sample::kSatPos,
                                satVel, sample::kReceiverPos, 1.0, 0.0);
  const auto f3 = DopplerFactor(0, 1, 2, 99.0, kLambdaL1, sample::kSatPos,
                                satVel, sample::kReceiverPos, 1.0, 0.0);
  const auto f4 = DopplerFactor(0, 1, 2, 10.0, kLambdaL1, sample::kSatPos,
                                satVel, sample::kReceiverPos, 0.5, 0.0);
  CHECK(f1.equals(f2));
  CHECK(!f1.equals(f3));
  CHECK(!f1.equals(f4));  // differs only in dt
  f1.print("doppler ");
}

// *************************************************************************
// DopplerFactorArm: with omega = 0 it must reduce to DopplerFactor at the same
// velocity, independent of the pose attitude (lever velocity omega x b = 0).
TEST(TestDopplerFactorArm, ReducesToBaseWhenNoRotationRate) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);
  const Vector3 rcvVel(0.3, -0.1, 0.05);
  const double measDoppler = -1500.0, satClkDrift = 1.2e-9;
  const double dt = 0.2, biasPrev = 1.0e-6, biasCurr = 1.0e-6 + 4.5e-9 * dt;
  const Point3 lever(0.5, -0.3, 1.0), omega(0.0, 0.0, 0.0);
  const Pose3 pose(Rot3::RzRyRx(0.3, -0.2, 0.5), sample::kReceiverPos);

  const auto arm = DopplerFactorArm(
      0, 1, 2, 3, measDoppler, kLambdaL1, sample::kSatPos, satVel,
      sample::kReceiverPos, gnss::LeverArm(lever, omega), dt, satClkDrift);
  const auto base = DopplerFactor(1, 2, 3, measDoppler, kLambdaL1,
                                  sample::kSatPos, satVel,
                                  sample::kReceiverPos, dt, satClkDrift);
  EXPECT_DOUBLES_EQUAL(
      base.evaluateError((Vector3)rcvVel, biasPrev, biasCurr)[0],
      arm.evaluateError(pose, (Vector3)rcvVel, biasPrev, biasCurr)[0], 1e-9);
}

// *************************************************************************
TEST(TestDopplerFactorArm, Model) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);
  const Vector3 rcvVel(0.3, -0.1, 0.05);
  const double measDoppler = -1500.0, satClkDrift = 1.2e-9, rcvClkDrift = 4.5e-9;
  const double dt = 0.2, biasPrev = 1.0e-6;
  const double biasCurr = biasPrev + rcvClkDrift * dt;
  const Point3 lever(0.5, -0.3, 1.0), omega(0.02, -0.05, 0.1);
  const Pose3 pose(Rot3::RzRyRx(0.3, -0.2, 0.5), sample::kReceiverPos);

  const auto factor = DopplerFactorArm(
      0, 1, 2, 3, measDoppler, kLambdaL1, sample::kSatPos, satVel,
      sample::kReceiverPos, gnss::LeverArm(lever, omega), dt, satClkDrift);

  // Independent reference: antenna velocity v_ant = v + R*(omega x lever),
  // then the same range-rate model (incl. Sagnac) as DopplerFactor at v_ant.
  Point3 e;
  gnss::geometricRange(sample::kSatPos, sample::kReceiverPos, {}, &e);
  const Vector3 vAnt = (Vector3)rcvVel + pose.rotation().rotate(omega.cross(lever));
  const double kSag = gnss::OMGE / kCLight;
  const double sagnac =
      kSag * (satVel.x() * sample::kReceiverPos.y() +
              sample::kSatPos.x() * vAnt.y() -
              satVel.y() * sample::kReceiverPos.x() -
              sample::kSatPos.y() * vAnt.x());
  const double rangeRate = e.dot(satVel - Point3(vAnt)) +
                           kCLight * (rcvClkDrift - satClkDrift) + sagnac;
  const double expected = rangeRate - (-kLambdaL1 * measDoppler);
  EXPECT_DOUBLES_EQUAL(
      expected,
      factor.evaluateError(pose, (Vector3)rcvVel, biasPrev, biasCurr)[0],
      1e-6);

  Matrix Hpose, Hvel, Hprev, Hcurr;
  factor.evaluateError(pose, (Vector3)rcvVel, biasPrev, biasCurr, &Hpose, &Hvel,
                       &Hprev, &Hcurr);
  const auto fEval = [&factor](const Pose3& p, const Vector3& v,
                               const double& bp, const double& bc) -> Vector {
    return factor.evaluateError(p, v, bp, bc);
  };
  EXPECT(
      assert_equal(numericalDerivative41<Vector, Pose3, Vector3, double, double>(
                       fEval, pose, (Vector3)rcvVel, biasPrev, biasCurr, 1e-5),
                   Hpose, 1e-6));
  EXPECT(
      assert_equal(numericalDerivative42<Vector, Pose3, Vector3, double, double>(
                       fEval, pose, (Vector3)rcvVel, biasPrev, biasCurr, 1e-5),
                   Hvel, 1e-6));
  EXPECT(assert_equal(
      Matrix(numericalDerivative43<Vector, Pose3, Vector3, double, double>(
          fEval, pose, (Vector3)rcvVel, biasPrev, biasCurr, 1e-5)),
      Hprev, 1e-6));
  EXPECT(assert_equal(
      Matrix(numericalDerivative44<Vector, Pose3, Vector3, double, double>(
          fEval, pose, (Vector3)rcvVel, biasPrev, biasCurr, 1e-5)),
      Hcurr, 1e-6));
}

// *************************************************************************
// Nav-frame overload (ecef_T_nav): value + Jacobians, with a nav-frame velocity.
TEST(TestDopplerFactorArm, NavFrame) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);
  const Vector3 navVel(0.3, -0.1, 0.05);  // receiver velocity in the nav frame
  const double measDoppler = -1500.0, satClkDrift = 1.2e-9, rcvClkDrift = 4.5e-9;
  const double dt = 0.2, biasPrev = 1.0e-6;
  const double biasCurr = biasPrev + rcvClkDrift * dt;
  const Point3 lever(0.5, -0.3, 1.0), omega(0.02, -0.05, 0.1);
  const Pose3 ecef_T_nav(Rot3::RzRyRx(0.1, 0.4, -0.7), sample::kReceiverPos);
  const Pose3 navPose(Rot3::RzRyRx(0.3, -0.2, 0.5), Point3(0.0, 0.0, 0.0));

  const auto factor = DopplerFactorArm(
      0, 1, 2, 3, measDoppler, kLambdaL1, sample::kSatPos, satVel,
      sample::kReceiverPos, gnss::LeverArm(lever, omega, ecef_T_nav), dt,
      satClkDrift);

  // Antenna velocity: (nav vel + nav_R_body*(omega x lever)) rotated to ECEF.
  Point3 e;
  gnss::geometricRange(sample::kSatPos, sample::kReceiverPos, {}, &e);
  const Vector3 vAntNav =
      navVel + Vector3(navPose.rotation().rotate(omega.cross(lever)));
  const Vector3 vAnt = ecef_T_nav.rotation().rotate(Point3(vAntNav));
  const double kSag = gnss::OMGE / kCLight;
  const double sagnac =
      kSag * (satVel.x() * sample::kReceiverPos.y() +
              sample::kSatPos.x() * vAnt.y() -
              satVel.y() * sample::kReceiverPos.x() -
              sample::kSatPos.y() * vAnt.x());
  const double rangeRate = e.dot(satVel - Point3(vAnt)) +
                           kCLight * (rcvClkDrift - satClkDrift) + sagnac;
  const double expected = rangeRate - (-kLambdaL1 * measDoppler);
  EXPECT_DOUBLES_EQUAL(
      expected,
      factor.evaluateError(navPose, navVel, biasPrev, biasCurr)[0], 1e-6);

  Matrix Hpose, Hvel, Hprev, Hcurr;
  factor.evaluateError(navPose, navVel, biasPrev, biasCurr, &Hpose, &Hvel,
                       &Hprev, &Hcurr);
  const auto fEval = [&factor](const Pose3& p, const Vector3& v,
                               const double& bp, const double& bc) -> Vector {
    return factor.evaluateError(p, v, bp, bc);
  };
  EXPECT(
      assert_equal(numericalDerivative41<Vector, Pose3, Vector3, double, double>(
                       fEval, navPose, navVel, biasPrev, biasCurr, 1e-5),
                   Hpose, 1e-6));
  EXPECT(
      assert_equal(numericalDerivative42<Vector, Pose3, Vector3, double, double>(
                       fEval, navPose, navVel, biasPrev, biasCurr, 1e-5),
                   Hvel, 1e-6));
  EXPECT(assert_equal(
      Matrix(numericalDerivative43<Vector, Pose3, Vector3, double, double>(
          fEval, navPose, navVel, biasPrev, biasCurr, 1e-5)),
      Hprev, 1e-6));
  EXPECT(assert_equal(
      Matrix(numericalDerivative44<Vector, Pose3, Vector3, double, double>(
          fEval, navPose, navVel, biasPrev, biasCurr, 1e-5)),
      Hcurr, 1e-6));
}

// *************************************************************************
TEST(TestDopplerFactorArm, equals) {
  const Point3 satVel(100, 200, 300), lever(0.5, -0.3, 1.0), omega(0.02, 0, 0.1);
  const auto f1 = DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos,
                                   satVel, sample::kReceiverPos,
                                   gnss::LeverArm(lever, omega), 1.0, 0.0);
  const auto f2 = DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos,
                                   satVel, sample::kReceiverPos,
                                   gnss::LeverArm(lever, omega), 1.0, 0.0);
  const auto f3 =
      DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos, satVel,
                       sample::kReceiverPos,
                       gnss::LeverArm(Point3(1.0, 0.0, 0.0), omega), 1.0, 0.0);
  CHECK(f1.equals(f2));
  CHECK(!f1.equals(f3));  // differs only in the lever arm
  f1.print("dopplerArm ");
}

// *************************************************************************
TEST(TestDopplerFactorArm, InvalidDtThrows) {
  const Point3 satVel(100, 200, 300), lever(0.5, -0.3, 1.0), omega(0.02, 0, 0.1);
  CHECK_EXCEPTION(
      DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos, satVel,
                       sample::kReceiverPos, gnss::LeverArm(lever, omega), 0.0),
      std::invalid_argument);
  CHECK_EXCEPTION(DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos,
                                   satVel, sample::kReceiverPos,
                                   gnss::LeverArm(lever, omega), -1.0),
                  std::invalid_argument);
}

/* ************************************************************************* */
namespace sagnac_rate {

// Compare Doppler with a central difference of the Sagnac-corrected range.
TEST(TestDopplerFactor, SagnacRateMatchesGeometricRangeDerivative) {
  const Point3 satVel(-1500.0, 900.0, 2300.0);
  const Point3 rcvVel(7.0, -5.0, 3.0);

  // Zero Doppler and equal clock biases, so the error is the modelled rate.
  DopplerFactor factor(0, 1, 2, /*measuredDoppler=*/0.0, kLambdaL1,
                       sample::kSatPos, satVel, sample::kReceiverPos,
                       /*dt=*/1.0);
  const double modelled = factor.evaluateError((Vector3)rcvVel, 0.0, 0.0)[0];

  const double h = 0.1;
  const double rangePlus = gnss::geometricRange(
      sample::kSatPos + satVel * h, sample::kReceiverPos + rcvVel * h);
  const double rangeMinus = gnss::geometricRange(
      sample::kSatPos - satVel * h, sample::kReceiverPos - rcvVel * h);
  EXPECT_DOUBLES_EQUAL((rangePlus - rangeMinus) / (2.0 * h), modelled, 1e-6);
}

TEST(TestDopplerFactor, SagnacRateSignMatchesRangeDomain) {
  const Point3 satVel(-1500.0, 900.0, 2300.0);
  const Point3 rcvVel(7.0, -5.0, 3.0);
  const double kSag = gnss::OMGE / kCLight;

  DopplerFactor factor(0, 1, 2, 0.0, kLambdaL1, sample::kSatPos, satVel,
                       sample::kReceiverPos, 1.0);
  Point3 e;
  gnss::geometricRange(sample::kSatPos, sample::kReceiverPos, {}, &e);
  const double applied =
      factor.evaluateError((Vector3)rcvVel, 0.0, 0.0)[0] - e.dot(satVel - rcvVel);

  const double expected =
      kSag * (satVel.x() * sample::kReceiverPos.y() +
              sample::kSatPos.x() * rcvVel.y() -
              satVel.y() * sample::kReceiverPos.x() -
              sample::kSatPos.y() * rcvVel.x());

  EXPECT_DOUBLES_EQUAL(expected, applied, 1e-9);
  CHECK(expected * applied > 0.0);
}

}  // namespace sagnac_rate
/* ************************************************************************* */

/* ************************************************************************* */
namespace batched_doppler {

struct SatDopplerData {
  Point3 satPos;
  Point3 satVel;
  double satClkDrift;
  double measDoppler;
  double sigma;
};

std::vector<SatDopplerData> sampleDopplerData(const Point3& rcvPos,
                                              const Vector3& trueAntVelEcef,
                                              double trueClkDrift,
                                              double outlierHz = 0.0) {
  const Point3 satPositions[5] = {
      Point3(-22000000.0, 12000000.0, 11000000.0),
      Point3(-15000000.0, 21000000.0, 8000000.0),
      Point3(-25000000.0, -6000000.0, 10000000.0),
      Point3(-11000000.0, 14000000.0, 20000000.0),
      Point3(-19000000.0, 2000000.0, 18000000.0),
  };
  const Point3 satVelocities[5] = {
      Point3(-1200.0, 2400.0, 800.0),
      Point3(1800.0, -900.0, 1500.0),
      Point3(-600.0, -2100.0, 1200.0),
      Point3(2200.0, 1100.0, -700.0),
      Point3(-1500.0, 900.0, 2300.0),
  };
  const double satDrifts[5] = {1.2e-9, -0.8e-9, 2.1e-9, -1.5e-9, 0.6e-9};
  const double sigmas[5] = {0.05, 0.08, 0.04, 0.10, 0.06};
  const double noiseMs[5] = {0.01, -0.02, 0.015, -0.01, 0.005};

  std::vector<SatDopplerData> data;
  data.reserve(5);
  const double kSag = gnss::OMGE / kCLight;
  for (int i = 0; i < 5; ++i) {
    Point3 e;
    gnss::geometricRange(satPositions[i], rcvPos, {}, &e);
    const double sagnacRate =
        kSag * (satVelocities[i].x() * rcvPos.y() +
                satPositions[i].x() * trueAntVelEcef.y() -
                satVelocities[i].y() * rcvPos.x() -
                satPositions[i].y() * trueAntVelEcef.x());
    const double rangeRate = e.dot(satVelocities[i] - Point3(trueAntVelEcef)) +
                             kCLight * (trueClkDrift - satDrifts[i]) +
                             sagnacRate + noiseMs[i];
    double dopplerHz = -rangeRate / kLambdaL1;
    if (i == 4) dopplerHz += outlierHz;
    data.push_back(
        {satPositions[i], satVelocities[i], satDrifts[i], dopplerHz, sigmas[i]});
  }
  return data;
}

// Verifies a single batched DopplerFactor matches multiple scalar
// DopplerFactors on the same keys in error, Hessian, and optimization.
TEST(TestDopplerFactor, BatchedMatchesMultipleScalarFactors) {
  const Point3 rcvPos = sample::kReceiverPos;
  const Vector3 trueVel(5.2, -3.4, 1.1);
  const double dt = 0.5;
  const double biasPrev = 1.0e-6;
  const double trueDrift = 4.5e-9;
  const double biasCurr = biasPrev + trueDrift * dt;
  const auto data = sampleDopplerData(rcvPos, trueVel, trueDrift, 25.0);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);

  DopplerFactor batched(Key(0), Key(1), Key(2), dt, {}, huber);
  NonlinearFactorGraph individualGraph;
  for (const auto& d : data) {
    batched.add({d.satPos, d.satVel, d.satClkDrift, rcvPos,
                 -kLambdaL1 * d.measDoppler, d.sigma});
    const auto model = noiseModel::Robust::Create(
        huber, noiseModel::Diagonal::Sigmas(Vector1(d.sigma)));
    individualGraph.emplace_shared<DopplerFactor>(
        Key(0), Key(1), Key(2), d.measDoppler, kLambdaL1, d.satPos, d.satVel,
        rcvPos, dt, d.satClkDrift, model);
  }
  EXPECT_LONGS_EQUAL(3, static_cast<long>(batched.size()));
  EXPECT_LONGS_EQUAL(5, static_cast<long>(batched.dim()));

  Values initial;
  initial.insert(Key(0), Vector3(trueVel + Vector3(1.0, -0.8, 0.5)));
  initial.insert(Key(1), biasPrev);
  initial.insert(Key(2), biasCurr + 1.0e-9);

  EXPECT_DOUBLES_EQUAL(individualGraph.error(initial), batched.error(initial),
                       1e-10);
  NonlinearFactorGraph batchedGraph;
  batchedGraph.add(batched);
  const auto [H_indiv, g_indiv] = individualGraph.linearize(initial)->hessian();
  const auto [H_batch, g_batch] = batchedGraph.linearize(initial)->hessian();
  EXPECT(matricesRelativelyClose(H_indiv, H_batch));
  EXPECT(matricesRelativelyClose(g_indiv, g_batch));

  const auto priorPrev = noiseModel::Isotropic::Sigma(1, 1e-12);
  individualGraph.emplace_shared<PriorFactor<double>>(Key(1), biasPrev,
                                                      priorPrev);
  batchedGraph.emplace_shared<PriorFactor<double>>(Key(1), biasPrev, priorPrev);

  const Values solIndiv =
      LevenbergMarquardtOptimizer(individualGraph, initial).optimize();
  const Values solBatch =
      LevenbergMarquardtOptimizer(batchedGraph, initial).optimize();
  EXPECT(assert_equal(solIndiv.at<Vector3>(Key(0)),
                      solBatch.at<Vector3>(Key(0)), 1e-6));
  EXPECT_DOUBLES_EQUAL(solIndiv.at<double>(Key(2)), solBatch.at<double>(Key(2)),
                       1e-13);
}

// Verifies batched DopplerFactorArm matches multiple scalar DopplerFactorArm
// instances in both ECEF and local nav frames.
TEST(TestDopplerFactorArm, BatchedEquivalenceEcefAndNav) {
  const Point3 rcvPos = sample::kReceiverPos;
  const Point3 leverArm(0.3, -0.2, 0.6);
  const Point3 omega(0.05, -0.04, 0.12);
  const double dt = 0.25;
  const double biasPrev = 2.0e-6;
  const double trueDrift = -3.0e-9;
  const double biasCurr = biasPrev + trueDrift * dt;
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 navPose(Rot3::RzRyRx(0.15, -0.08, 0.5), Point3(0.0, 0.0, 0.0));
  const Pose3 ecefPose = ecef_T_nav * navPose;
  const Vector3 navVel(8.0, -2.5, 0.4);
  const Vector3 ecefVel = ecef_T_nav.rotation().matrix() * navVel;
  const Vector3 antVelEcef =
      ecefVel + Vector3(ecefPose.rotation().rotate(omega.cross(leverArm)));
  const auto data = sampleDopplerData(rcvPos, antVelEcef, trueDrift, 15.0);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.5);

  std::vector<gnss::Observation<gnss::RangeRate>> measurements;
  measurements.reserve(data.size());
  for (const auto& d : data) {
    measurements.emplace_back(d.satPos, d.satVel, d.satClkDrift, rcvPos,
                              -kLambdaL1 * d.measDoppler, d.sigma);
  }

  // ECEF frame (via struct vector constructor).
  DopplerFactorArm batchedEcef(Key{0}, Key{1}, Key{2}, Key{3},
                               gnss::LeverArm(leverArm, omega), dt,
                               measurements, huber);
  NonlinearFactorGraph indivEcef;
  for (const auto& d : data) {
    const auto model = noiseModel::Robust::Create(
        huber, noiseModel::Diagonal::Sigmas(Vector1(d.sigma)));
    indivEcef.emplace_shared<DopplerFactorArm>(
        Key(0), Key(1), Key(2), Key(3), d.measDoppler, kLambdaL1, d.satPos,
        d.satVel, rcvPos, gnss::LeverArm(leverArm, omega), dt, d.satClkDrift,
        model);
  }
  Values valEcef;
  valEcef.insert(Key(0), ecefPose * Pose3(Rot3::RzRyRx(0.03, -0.02, 0.04),
                                          Point3(0, 0, 0)));
  valEcef.insert(Key(1), Vector3(ecefVel + Vector3(0.5, -0.4, 0.2)));
  valEcef.insert(Key(2), biasPrev);
  valEcef.insert(Key(3), biasCurr + 2.0e-10);

  EXPECT_DOUBLES_EQUAL(indivEcef.error(valEcef), batchedEcef.error(valEcef),
                       1e-10);
  NonlinearFactorGraph batchEcefGraph;
  batchEcefGraph.add(batchedEcef);
  const auto [H_ie, g_ie] = indivEcef.linearize(valEcef)->hessian();
  const auto [H_be, g_be] = batchEcefGraph.linearize(valEcef)->hessian();
  EXPECT(matricesRelativelyClose(H_ie, H_be));
  EXPECT(matricesRelativelyClose(g_ie, g_be));

  // Local nav frame with ecef_T_nav (via struct vector constructor).
  DopplerFactorArm batchedNav(Key{0}, Key{1}, Key{2}, Key{3},
                              gnss::LeverArm(leverArm, omega, ecef_T_nav), dt,
                              measurements, huber);
  NonlinearFactorGraph indivNav;
  for (const auto& d : data) {
    const auto model = noiseModel::Robust::Create(
        huber, noiseModel::Diagonal::Sigmas(Vector1(d.sigma)));
    indivNav.emplace_shared<DopplerFactorArm>(
        Key(0), Key(1), Key(2), Key(3), d.measDoppler, kLambdaL1, d.satPos,
        d.satVel, rcvPos, gnss::LeverArm(leverArm, omega, ecef_T_nav), dt,
        d.satClkDrift, model);
  }
  Values valNav;
  valNav.insert(Key(0), navPose * Pose3(Rot3::RzRyRx(0.03, -0.02, 0.04),
                                        Point3(0, 0, 0)));
  valNav.insert(Key(1), Vector3(navVel + Vector3(0.5, -0.4, 0.2)));
  valNav.insert(Key(2), biasPrev);
  valNav.insert(Key(3), biasCurr + 2.0e-10);

  EXPECT_DOUBLES_EQUAL(indivNav.error(valNav), batchedNav.error(valNav), 1e-10);
  NonlinearFactorGraph batchNavGraph;
  batchNavGraph.add(batchedNav);
  const auto [H_in, g_in] = indivNav.linearize(valNav)->hessian();
  const auto [H_bn, g_bn] = batchNavGraph.linearize(valNav)->hessian();
  EXPECT(matricesRelativelyClose(H_in, H_bn));
  EXPECT(matricesRelativelyClose(g_in, g_bn));
}

// Request nonadjacent Jacobian blocks, then remove both clock keys by
// differencing the same observations. The receiver blocks keep their order.
TEST(TestDopplerFactorArm, SelectiveJacobiansAcrossClockModels) {
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3(4, 5, 6));
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Point3 lever(1, 0, 0), omega(0, 0, 0.5);
  const Vector3 velocity(1.0, 2.0, -1.0);
  const double dt = 0.2;
  const gnss::LeverArm arm(lever, omega, ecef_T_nav);
  DopplerFactorArm raw(0, 1, 2, 3, arm, dt);
  SingleDifferenceDopplerFactorArm differences(0, 1, raw.arm());
  EXPECT(differences.arm().equals(arm, 1e-12));
  std::vector<gnss::Observation<gnss::RangeRate>> rows;
  const auto data = sampleDopplerData(sample::kReceiverPos, velocity, 0.0);
  const auto& ref = data.front();
  for (const auto& d : data) {
    rows.emplace_back(d.satPos, d.satVel, d.satClkDrift, sample::kReceiverPos,
                      -kLambdaL1 * d.measDoppler, d.sigma);
    raw.add(rows.back());
    if (raw.dim() > 1) {
      differences.add({d.satPos, d.satVel, d.satClkDrift, ref.satPos,
                       ref.satVel, ref.satClkDrift, sample::kReceiverPos,
                       rows.back().measured - rows.front().measured,
                       std::hypot(d.sigma, ref.sigma)});
    }
  }

  Matrix Hvelocity, Hcurrent, Hpose;
  const Vector errors = raw.evaluateError(pose, velocity, 1e-6, 1.1e-6, nullptr,
                                          &Hvelocity, nullptr, &Hcurrent);
  const Vector pairs = differences.evaluateError(pose, velocity, &Hpose);
  EXPECT(assert_equal(Vector::Constant(errors.size(), gnss::C_LIGHT / dt),
                      Vector(Hcurrent)));
  for (Eigen::Index i = 0; i < errors.size(); ++i) {
    const Matrix13 expected = rows[i].model.velocityGradient.transpose() *
                              ecef_T_nav.rotation().matrix();
    EXPECT(assert_equal(expected, Matrix13(Hvelocity.row(i)), 1e-12));
  }
  EXPECT(assert_equal(Vector(errors.tail(pairs.size()).array() - errors(0)),
                      pairs, 1e-10));
  EXPECT(
      assert_equal(Matrix::Zero(pairs.size(), 3), Matrix(Hpose.rightCols(3))));
}

// Check the packed blocks against the separately evaluated Jacobians. Include
// both clock columns, the zero pose translation columns and the RHS.
TEST(TestDopplerFactorArm, WhitenedNavigationJacobian) {
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3::Zero());
  const Vector3 velocity(1.0, 2.0, -1.0);
  const Values values{{0, genericValue(pose)},
                      {1, genericValue(velocity)},
                      {2, genericValue(0.0)},
                      {3, genericValue(1e-9)}};
  DopplerFactorArm factor(
      0, 1, 2, 3,
      gnss::LeverArm(Point3(1, 0, 0), Point3(0, 0, 0.5), tokyo::ecefTnav()),
      0.2);
  for (const auto& d : sampleDopplerData(sample::kReceiverPos, velocity, 0.0)) {
    factor.add({d.satPos, d.satVel, d.satClkDrift, sample::kReceiverPos,
                -kLambdaL1 * d.measDoppler, d.sigma});
  }
  Matrix Hpose, Hvel, Hprev, Hcurr;
  const Vector errors = factor.evaluateError(pose, velocity, 0.0, 1e-9, &Hpose,
                                             &Hvel, &Hprev, &Hcurr);
  Matrix expected(errors.size(), 12);
  expected << Hpose, Hvel, Hprev, Hcurr, -errors;
  for (Eigen::Index i = 0; i < expected.rows(); ++i)
    expected.row(i) /= factor.observations()[i].sigma;
  EXPECT(matricesRelativelyClose(
      expected, factor.linearize(values)->augmentedJacobian()));
}

// Verifies empty batched factor behavior and invalid dt / sigma rejection.
TEST(TestDopplerFactor, EmptyAndValidation) {
  DopplerFactor empty(Key(0), Key(1), Key(2), 1.0);
  Values values;
  values.insert(Key(0), Vector3(0.0, 0.0, 0.0));
  values.insert(Key(1), 0.0);
  values.insert(Key(2), 0.0);
  EXPECT_LONGS_EQUAL(0, static_cast<long>(empty.dim()));
  EXPECT_DOUBLES_EQUAL(0.0, empty.error(values), 1e-12);
  CHECK(empty.linearize(values) != nullptr);

  THROWS_EXCEPTION(DopplerFactor(Key(0), Key(1), Key(2), 0.0));
  THROWS_EXCEPTION(DopplerFactor(Key{0}, Key{1}, Key{2}, -0.5));
  THROWS_EXCEPTION(
      DopplerFactorArm(Key{0}, Key{1}, Key{2}, Key{3},
                       gnss::LeverArm(Point3::Zero(), Point3::Zero()), -0.5));
  THROWS_EXCEPTION(gnss::Observation<gnss::RangeRate>(
      sample::kSatPos, Point3(1, 2, 3), 0.0, sample::kReceiverPos,
      -kLambdaL1 * 100.0, 0.0));
}

}  // namespace batched_doppler
/* ************************************************************************* */

/* ************************************************************************* */
namespace single_difference_doppler {

const double kDopplerTarget = -1500.0;
const double kDopplerRef = -1400.0;
const double kSatClkDriftTarget = 1.2e-9;
const double kSatClkDriftRef = 0.8e-9;

struct Geometry {
  double offset;
  Point3 velCoeff;
};

struct SingleDiffTestFixture {
  const Point3 kSatPosTarget = dd::kSatTargetRov;
  const Point3 kSatPosRef = dd::kSatRefRov;
  const Point3 kSatVelTarget{-1200.0, 2400.0, 800.0};
  const Point3 kSatVelRef{-1300.0, 2500.0, 900.0};
  const Point3 kReceiverPos = dd::kTruePos;
  const Point3 kVelocity{0.3, -0.1, 0.05};
  const Point3 kAngularVelocity{0.01, -0.02, 0.05};
  const Point3 kLeverArm{0.5, 0.1, -0.3};
  const SharedNoiseModel kModel = noiseModel::Isotropic::Sigma(1, 0.05);

  Geometry expectedGeometry() const {
    Point3 eTarget, eRef;
    gnss::geometricRange(kSatPosTarget, kReceiverPos, {}, &eTarget);
    gnss::geometricRange(kSatPosRef, kReceiverPos, {}, &eRef);

    const double k = gnss::OMGE / gnss::C_LIGHT;
    const double sagnacTarget =
        k * (kSatVelTarget.x() * kReceiverPos.y() -
             kSatVelTarget.y() * kReceiverPos.x());
    const double sagnacRef =
        k * (kSatVelRef.x() * kReceiverPos.y() -
             kSatVelRef.y() * kReceiverPos.x());
    const Point3 velSagnacTarget(-k * kSatPosTarget.y(), k * kSatPosTarget.x(),
                                 0);
    const Point3 velSagnacRef(-k * kSatPosRef.y(), k * kSatPosRef.x(), 0);

    const double measDiff =
        -kLambdaL1 * kDopplerRef + kLambdaL1 * kDopplerTarget;
    Geometry g;
    g.offset = eRef.dot(kSatVelRef) - eTarget.dot(kSatVelTarget) + sagnacRef -
               sagnacTarget -
               gnss::C_LIGHT * (kSatClkDriftRef - kSatClkDriftTarget) -
               measDiff;
    g.velCoeff = (velSagnacRef - velSagnacTarget) - (eRef - eTarget);
    return g;
  }
};

struct SyntheticSdPair {
  double dopplerRef;
  double dopplerTarget;
  double wavelengthRef;
  double wavelengthTarget;
  Point3 satPosRef;
  Point3 satVelRef;
  Point3 satPosTarget;
  Point3 satVelTarget;
  double satClkDriftRef;
  double satClkDriftTarget;
  double sigma;
};

auto difference(const SyntheticSdPair& p, const Point3& receiver) {
  const double reference = -p.wavelengthRef * p.dopplerRef;
  const double target = -p.wavelengthTarget * p.dopplerTarget;
  return gnss::Observation<gnss::InterSat<gnss::RangeRate>>(
      p.satPosRef, p.satVelRef, p.satClkDriftRef, p.satPosTarget,
      p.satVelTarget, p.satClkDriftTarget, receiver, reference - target,
      p.sigma);
}

std::vector<SyntheticSdPair> sampleSingleDiffPairs(
    const Point3& rcvPos, const Vector3& trueVelEcef,
    double outlierRangeRate = 0.0) {
  const auto raw =
      batched_doppler::sampleDopplerData(rcvPos, trueVelEcef, 3.0e-9, 0.0);
  std::vector<SyntheticSdPair> pairs;
  const auto& ref = raw.front();
  for (size_t i = 1; i < raw.size(); ++i) {
    const auto& t = raw[i];
    const double extra = (i == 1) ? outlierRangeRate : 0.0;
    const double wavelengthT = (i % 2 == 0) ? kLambdaL5 : kLambdaL1;
    const double dopplerT = (t.measDoppler * kLambdaL1 - extra) / wavelengthT;
    pairs.push_back({ref.measDoppler, dopplerT, kLambdaL1, wavelengthT,
                     ref.satPos, ref.satVel, t.satPos, t.satVel,
                     ref.satClkDrift, t.satClkDrift,
                     std::hypot(ref.sigma, t.sigma)});
  }
  return pairs;
}

// Verifies the scalar SingleDifferenceDopplerFactor model and Jacobian.
TEST(SingleDifferenceDopplerFactor, Model) {
  const SingleDiffTestFixture f;
  const auto factor = SingleDifferenceDopplerFactor(
      Key{0}, kDopplerRef, kDopplerTarget, kLambdaL1, kLambdaL1, f.kSatPosRef,
      f.kSatVelRef, f.kSatPosTarget, f.kSatVelTarget, f.kReceiverPos,
      kSatClkDriftRef, kSatClkDriftTarget, f.kModel);

  const Geometry g = f.expectedGeometry();
  const double expected = g.offset + g.velCoeff.dot(f.kVelocity);
  Matrix Hvel;
  const Vector err = factor.evaluateError(f.kVelocity, &Hvel);
  EXPECT_DOUBLES_EQUAL(expected, err(0), 1e-6);

  const Matrix Hnum = numericalDerivative11<Vector, Vector3>(
      [&](const Vector3& v) { return factor.evaluateError(v); }, f.kVelocity,
      1e-5);
  EXPECT(assert_equal(Hnum, Hvel, 1e-5));

  EXPECT_DOUBLES_EQUAL(g.offset, factor.offset(), 1e-9);
  EXPECT(assert_equal(Vector(g.velCoeff), Vector(factor.velocityCoefficient()),
                      1e-9));
}

// Verifies SingleDifferenceDopplerFactor equals reference minus target
// DopplerFactor across different wavelengths (L1 vs L5).
TEST(SingleDifferenceDopplerFactor, CrossCheckWithUndifferencedDoppler) {
  const SingleDiffTestFixture f;
  const double measDopplerTarget = -1500.0;
  const double measDopplerRef = -1400.0;
  const double satClkDriftTarget = 1.2e-9;
  const double satClkDriftRef = 0.8e-9;
  const double dt = 1.0;
  const double biasPrev = 1.0e-6;
  const double biasCurr = biasPrev + 4.5e-9 * dt;
  const Vector3 velocity(0.3, -0.1, 0.05);

  const auto targetFactor = DopplerFactor(
      Key{0}, Key{1}, Key{2}, measDopplerTarget, kLambdaL1, f.kSatPosTarget,
      f.kSatVelTarget, f.kReceiverPos, dt, satClkDriftTarget);
  const auto refFactor = DopplerFactor(Key{0}, Key{1}, Key{2}, measDopplerRef,
                                       kLambdaL5, f.kSatPosRef, f.kSatVelRef,
                                       f.kReceiverPos, dt, satClkDriftRef);

  const Vector targetError =
      targetFactor.evaluateError(velocity, biasPrev, biasCurr);
  const Vector refError = refFactor.evaluateError(velocity, biasPrev, biasCurr);
  const double expectedSD = refError(0) - targetError(0);

  const SharedNoiseModel model = noiseModel::Isotropic::Sigma(1, 0.05);
  const SingleDifferenceDopplerFactor sdFactor(
      Key{0}, measDopplerRef, measDopplerTarget, kLambdaL5, kLambdaL1,
      f.kSatPosRef, f.kSatVelRef, f.kSatPosTarget, f.kSatVelTarget,
      f.kReceiverPos, satClkDriftRef, satClkDriftTarget, model);

  const Vector sdError = sdFactor.evaluateError(velocity);
  EXPECT_DOUBLES_EQUAL(expectedSD, sdError(0), 1e-9);
}

// Reusing the reference preserves the geometry and combines independent noise.
TEST(InterSatObservation, SharedReference) {
  const SingleDiffTestFixture f;
  const gnss::Observation<gnss::RangeRate> reference(
      f.kSatPosRef, f.kSatVelRef, kSatClkDriftRef, f.kReceiverPos,
      -kLambdaL1 * kDopplerRef, 0.04);
  for (double wavelength : {kLambdaL1, kLambdaL5}) {
    const gnss::Observation<gnss::RangeRate> target(
        f.kSatPosTarget, f.kSatVelTarget, kSatClkDriftTarget, f.kReceiverPos,
        -wavelength * kDopplerTarget, 0.03);
    const double measured = reference.measured - target.measured;
    const double sigma = std::hypot(reference.sigma, target.sigma);
    using Pair = gnss::Observation<gnss::InterSat<gnss::RangeRate>>;
    const Pair pair(reference.model, f.kSatPosTarget, f.kSatVelTarget,
                    kSatClkDriftTarget, f.kReceiverPos, measured, sigma);
    const Pair flat(f.kSatPosRef, f.kSatVelRef, kSatClkDriftRef,
                    f.kSatPosTarget, f.kSatVelTarget, kSatClkDriftTarget,
                    f.kReceiverPos, measured, sigma);
    const Vector3 velocity(3.0, -1.0, 2.0);
    Matrix13 Href, Htarget, Hpair, Hflat;
    const double expected = reference.residual(velocity, 0.0, Href) -
                            target.residual(velocity, 0.0, Htarget);
    EXPECT_DOUBLES_EQUAL(expected, pair.residual(velocity, Hpair), 1e-12);
    EXPECT_DOUBLES_EQUAL(expected, flat.residual(velocity, Hflat), 1e-12);
    EXPECT(assert_equal(Matrix13(Href - Htarget), Hpair, 1e-12));
    EXPECT(assert_equal(Hpair, Hflat, 1e-12));
    THROWS_EXCEPTION(Pair(reference.model, f.kSatPosTarget, f.kSatVelTarget,
                          kSatClkDriftTarget, f.kReceiverPos, measured, 0.0));
    EXPECT_DOUBLES_EQUAL(0.05, pair.sigma, 1e-12);
  }
}

// Verifies SingleDifferenceDopplerFactorArm reduces to plain with zero omega.
TEST(SingleDifferenceDopplerFactorArm, ReducesWithoutRotation) {
  const SingleDiffTestFixture f;
  const auto arm = SingleDifferenceDopplerFactorArm(
      Key{1}, Key{2}, kDopplerRef, kDopplerTarget, kLambdaL1, kLambdaL1,
      f.kSatPosRef, f.kSatVelRef, f.kSatPosTarget, f.kSatVelTarget,
      f.kReceiverPos, gnss::LeverArm(f.kLeverArm, Point3(0, 0, 0)), 0.0, 0.0,
      f.kModel);

  const auto plain = SingleDifferenceDopplerFactor(
      Key{2}, kDopplerRef, kDopplerTarget, kLambdaL1, kLambdaL1, f.kSatPosRef,
      f.kSatVelRef, f.kSatPosTarget, f.kSatVelTarget, f.kReceiverPos, 0.0, 0.0,
      f.kModel);

  const Pose3 pose;
  EXPECT_DOUBLES_EQUAL(plain.evaluateError(f.kVelocity)(0),
                       arm.evaluateError(pose, f.kVelocity)(0), 1e-9);
}

// Verifies SingleDifferenceDopplerFactorArm model and Jacobians in ECEF frame.
TEST(SingleDifferenceDopplerFactorArm, ModelAndJacobiansEcef) {
  const SingleDiffTestFixture f;
  const Pose3 pose(Rot3::Ypr(0.1, -0.2, 0.3), Point3(1, 2, 3));
  const auto factor = SingleDifferenceDopplerFactorArm(
      Key{1}, Key{2}, kDopplerRef, kDopplerTarget, kLambdaL1, kLambdaL1,
      f.kSatPosRef, f.kSatVelRef, f.kSatPosTarget, f.kSatVelTarget,
      f.kReceiverPos, gnss::LeverArm(f.kLeverArm, f.kAngularVelocity),
      kSatClkDriftRef, kSatClkDriftTarget, f.kModel);

  const Geometry g = f.expectedGeometry();
  const Point3 leverVel = f.kAngularVelocity.cross(f.kLeverArm);
  const Point3 leverVelEcef = pose.rotation().rotate(leverVel);
  const Vector3 vAntenna = f.kVelocity + Vector3(leverVelEcef);
  const double expected = g.offset + g.velCoeff.dot(vAntenna);
  Matrix Hpose, Hvel;
  const Vector err = factor.evaluateError(pose, f.kVelocity, &Hpose, &Hvel);
  EXPECT_DOUBLES_EQUAL(expected, err(0), 1e-6);

  const Matrix HposeNum = numericalDerivative21<Vector, Pose3, Vector3>(
      [&](const Pose3& p, const Vector3& v) {
        return factor.evaluateError(p, v);
      },
      pose, f.kVelocity, 1e-5);
  const Matrix HvelNum = numericalDerivative22<Vector, Pose3, Vector3>(
      [&](const Pose3& p, const Vector3& v) {
        return factor.evaluateError(p, v);
      },
      pose, f.kVelocity, 1e-5);
  EXPECT(assert_equal(HposeNum, Hpose, 1e-5));
  EXPECT(assert_equal(HvelNum, Hvel, 1e-5));
}

// Verifies SingleDifferenceDopplerFactorArm model and Jacobians in nav frame.
TEST(SingleDifferenceDopplerFactorArm, ModelAndJacobiansNav) {
  const SingleDiffTestFixture f;
  const Pose3 ecefTnav = tokyo::ecefTnav();
  const Pose3 pose(Rot3::Ypr(0.1, -0.2, 0.3), Point3(1, 2, 3));
  const auto factor = SingleDifferenceDopplerFactorArm(
      Key{1}, Key{2}, kDopplerRef, kDopplerTarget, kLambdaL1, kLambdaL1,
      f.kSatPosRef, f.kSatVelRef, f.kSatPosTarget, f.kSatVelTarget,
      f.kReceiverPos, gnss::LeverArm(f.kLeverArm, f.kAngularVelocity, ecefTnav),
      kSatClkDriftRef, kSatClkDriftTarget, f.kModel);

  const Geometry g = f.expectedGeometry();
  const Point3 leverVel = f.kAngularVelocity.cross(f.kLeverArm);
  const Point3 leverVelNav = pose.rotation().rotate(leverVel);
  const Point3 leverVelEcef = ecefTnav.rotation().rotate(leverVelNav);
  const Vector3 vAntenna =
      ecefTnav.rotation().matrix() * f.kVelocity + Vector3(leverVelEcef);
  const double expected = g.offset + g.velCoeff.dot(vAntenna);
  Matrix Hpose, Hvel;
  const Vector err = factor.evaluateError(pose, f.kVelocity, &Hpose, &Hvel);
  EXPECT_DOUBLES_EQUAL(expected, err(0), 1e-6);

  const Matrix HposeNum = numericalDerivative21<Vector, Pose3, Vector3>(
      [&](const Pose3& p, const Vector3& v) {
        return factor.evaluateError(p, v);
      },
      pose, f.kVelocity, 1e-5);
  const Matrix HvelNum = numericalDerivative22<Vector, Pose3, Vector3>(
      [&](const Pose3& p, const Vector3& v) {
        return factor.evaluateError(p, v);
      },
      pose, f.kVelocity, 1e-5);
  EXPECT(assert_equal(HposeNum, Hpose, 1e-5));
  EXPECT(assert_equal(HvelNum, Hvel, 1e-5));
}

// Verifies batched SingleDifferenceDopplerFactor matches multiple scalar
// factors in error, Hessian/gradient, and LM optimization with Huber loss.
TEST(SingleDifferenceDopplerFactor, BatchedEquivalenceWithHuber) {
  const Point3 rcvPos = sample::kReceiverPos;
  const Vector3 trueVel(4.5, -2.1, 1.2);
  const auto pairs = sampleSingleDiffPairs(rcvPos, trueVel, 20.0);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);

  NonlinearFactorGraph individualGraph;
  SingleDifferenceDopplerFactor batchedAdd(Key{0}, {}, huber);
  std::vector<gnss::Observation<gnss::InterSat<gnss::RangeRate>>> measurements;
  measurements.reserve(pairs.size());
  for (const auto& p : pairs) {
    const auto model = noiseModel::Robust::Create(
        huber, noiseModel::Diagonal::Sigmas(Vector1(p.sigma)));
    individualGraph.emplace_shared<SingleDifferenceDopplerFactor>(
        Key{0}, p.dopplerRef, p.dopplerTarget, p.wavelengthRef,
        p.wavelengthTarget, p.satPosRef, p.satVelRef, p.satPosTarget,
        p.satVelTarget, rcvPos, p.satClkDriftRef, p.satClkDriftTarget, model);
    const auto meas = difference(p, rcvPos);
    batchedAdd.add(meas);
    measurements.push_back(meas);
  }
  const SingleDifferenceDopplerFactor batchedVec(Key{0}, measurements, huber);
  EXPECT(batchedAdd.equals(batchedVec, 1e-12));
  EXPECT_LONGS_EQUAL(static_cast<long>(pairs.size()),
                     static_cast<long>(batchedVec.dim()));

  Values initial;
  initial.insert(Key{0}, Vector3(trueVel + Vector3(1.0, -0.8, 0.5)));

  NonlinearFactorGraph batchedGraph;
  batchedGraph.add(batchedVec);

  EXPECT_DOUBLES_EQUAL(individualGraph.error(initial),
                       batchedGraph.error(initial), 1e-10);
  const auto [H_indiv, g_indiv] = individualGraph.linearize(initial)->hessian();
  const auto [H_batch, g_batch] = batchedGraph.linearize(initial)->hessian();
  EXPECT(matricesRelativelyClose(H_indiv, H_batch));
  EXPECT(matricesRelativelyClose(g_indiv, g_batch));

  const Values solIndiv =
      LevenbergMarquardtOptimizer(individualGraph, initial).optimize();
  const Values solBatch =
      LevenbergMarquardtOptimizer(batchedGraph, initial).optimize();
  EXPECT(assert_equal(solIndiv.at<Vector3>(Key{0}),
                      solBatch.at<Vector3>(Key{0}), 1e-6));
}

// Verifies batched SingleDifferenceDopplerFactorArm matches multiple scalar
// factors in both ECEF and local nav frames with Huber loss.
TEST(SingleDifferenceDopplerFactorArm, BatchedEquivalenceEcefAndNav) {
  const Point3 rcvPos = sample::kReceiverPos;
  const Point3 leverArm(0.3, -0.2, 0.6);
  const Point3 omega(0.05, -0.04, 0.12);
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 navPose(Rot3::RzRyRx(0.15, -0.08, 0.5), Point3(0.0, 0.0, 0.0));
  const Pose3 ecefPose = ecef_T_nav * navPose;
  const Vector3 navVel(8.0, -2.5, 0.4);
  const Vector3 ecefVel = ecef_T_nav.rotation().matrix() * navVel;
  const Vector3 antVelEcef =
      ecefVel + Vector3(ecefPose.rotation().rotate(omega.cross(leverArm)));
  const auto pairs = sampleSingleDiffPairs(rcvPos, antVelEcef, 15.0);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.5);

  std::vector<gnss::Observation<gnss::InterSat<gnss::RangeRate>>> measurements;
  measurements.reserve(pairs.size());
  for (const auto& p : pairs) {
    measurements.push_back(difference(p, rcvPos));
  }

  // ECEF frame.
  SingleDifferenceDopplerFactorArm batchedEcef(
      Key{0}, Key{1}, gnss::LeverArm(leverArm, omega), measurements, huber);
  NonlinearFactorGraph indivEcef;
  for (const auto& p : pairs) {
    const auto model = noiseModel::Robust::Create(
        huber, noiseModel::Diagonal::Sigmas(Vector1(p.sigma)));
    indivEcef.emplace_shared<SingleDifferenceDopplerFactorArm>(
        Key{0}, Key{1}, p.dopplerRef, p.dopplerTarget, p.wavelengthRef,
        p.wavelengthTarget, p.satPosRef, p.satVelRef, p.satPosTarget,
        p.satVelTarget, rcvPos, gnss::LeverArm(leverArm, omega),
        p.satClkDriftRef, p.satClkDriftTarget, model);
  }
  Values valEcef;
  valEcef.insert(Key{0}, ecefPose * Pose3(Rot3::RzRyRx(0.03, -0.02, 0.04),
                                          Point3(0, 0, 0)));
  valEcef.insert(Key{1}, Vector3(ecefVel + Vector3(0.5, -0.4, 0.2)));

  EXPECT_DOUBLES_EQUAL(indivEcef.error(valEcef), batchedEcef.error(valEcef),
                       1e-10);
  NonlinearFactorGraph batchEcefGraph;
  batchEcefGraph.add(batchedEcef);
  const auto [H_ie, g_ie] = indivEcef.linearize(valEcef)->hessian();
  const auto [H_be, g_be] = batchEcefGraph.linearize(valEcef)->hessian();
  EXPECT(matricesRelativelyClose(H_ie, H_be));
  EXPECT(matricesRelativelyClose(g_ie, g_be));

  // Local nav frame with ecef_T_nav.
  SingleDifferenceDopplerFactorArm batchedNav(
      Key{0}, Key{1}, gnss::LeverArm(leverArm, omega, ecef_T_nav), measurements,
      huber);
  NonlinearFactorGraph indivNav;
  for (const auto& p : pairs) {
    const auto model = noiseModel::Robust::Create(
        huber, noiseModel::Diagonal::Sigmas(Vector1(p.sigma)));
    indivNav.emplace_shared<SingleDifferenceDopplerFactorArm>(
        Key{0}, Key{1}, p.dopplerRef, p.dopplerTarget, p.wavelengthRef,
        p.wavelengthTarget, p.satPosRef, p.satVelRef, p.satPosTarget,
        p.satVelTarget, rcvPos, gnss::LeverArm(leverArm, omega, ecef_T_nav),
        p.satClkDriftRef, p.satClkDriftTarget, model);
  }
  Values valNav;
  valNav.insert(Key{0}, navPose * Pose3(Rot3::RzRyRx(0.03, -0.02, 0.04),
                                        Point3(0, 0, 0)));
  valNav.insert(Key{1}, Vector3(navVel + Vector3(0.5, -0.4, 0.2)));

  EXPECT_DOUBLES_EQUAL(indivNav.error(valNav), batchedNav.error(valNav), 1e-10);
  NonlinearFactorGraph batchNavGraph;
  batchNavGraph.add(batchedNav);
  const auto [H_in, g_in] = indivNav.linearize(valNav)->hessian();
  const auto [H_bn, g_bn] = batchNavGraph.linearize(valNav)->hessian();
  EXPECT(matricesRelativelyClose(H_in, H_bn));
  EXPECT(matricesRelativelyClose(g_in, g_bn));
}

// Verifies packed Jacobian blocks match evaluateError Jacobians for nav arm.
TEST(SingleDifferenceDopplerFactorArm, WhitenedNavigationJacobian) {
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3::Zero());
  const Vector3 velocity(1.0, 2.0, -1.0);
  const Values values{{0, genericValue(pose)}, {1, genericValue(velocity)}};
  SingleDifferenceDopplerFactorArm factor(
      0, 1,
      gnss::LeverArm(Point3(1, 0, 0), Point3(0, 0, 0.5), tokyo::ecefTnav()));
  for (const auto& p : sampleSingleDiffPairs(sample::kReceiverPos, velocity)) {
    factor.add(difference(p, sample::kReceiverPos));
  }
  Matrix Hpose, Hvel;
  const Vector errors = factor.evaluateError(pose, velocity, &Hpose, &Hvel);
  Matrix expected(errors.size(), 10);
  expected << Hpose, Hvel, -errors;
  for (Eigen::Index i = 0; i < expected.rows(); ++i) {
    expected.row(i) /= factor.observations()[static_cast<size_t>(i)].sigma;
  }
  EXPECT(matricesRelativelyClose(
      expected, factor.linearize(values)->augmentedJacobian()));
}

// Verifies empty batched SD Doppler factor behavior and invalid sigma check.
TEST(SingleDifferenceDopplerFactor, EmptyAndValidation) {
  SingleDifferenceDopplerFactor empty(Key{0});
  Values values;
  values.insert(Key{0}, Vector3(0.0, 0.0, 0.0));
  EXPECT_LONGS_EQUAL(0, static_cast<long>(empty.dim()));
  EXPECT_DOUBLES_EQUAL(0.0, empty.error(values), 1e-12);
  CHECK(empty.linearize(values) != nullptr);
  THROWS_EXCEPTION(empty.offset());
  THROWS_EXCEPTION(empty.velocityCoefficient());

  const SingleDiffTestFixture f;
  THROWS_EXCEPTION(gnss::Observation<gnss::InterSat<gnss::RangeRate>>(
      f.kSatPosRef, f.kSatVelRef, 0, f.kSatPosTarget, f.kSatVelTarget, 0,
      f.kReceiverPos, 0, 0));
}

}  // namespace single_difference_doppler
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
// *************************************************************************
