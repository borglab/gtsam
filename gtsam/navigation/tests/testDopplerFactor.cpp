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

using namespace gtsam;
using namespace gtsam::gnss_test;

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
  gnss::geodist(sample::kSatPos, sample::kReceiverPos, e);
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
TEST(TestDopplerFactor, InvalidDtThrows) {
  const Point3 satVel(100, 200, 300);
  CHECK_EXCEPTION(DopplerFactor(0, 1, 2, 10.0, kLambdaL1, sample::kSatPos,
                                satVel, sample::kReceiverPos, 0.0),
                  std::invalid_argument);
  CHECK_EXCEPTION(DopplerFactor(0, 1, 2, 10.0, kLambdaL1, sample::kSatPos,
                                satVel, sample::kReceiverPos, -1.0),
                  std::invalid_argument);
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

  const auto arm = DopplerFactorArm(0, 1, 2, 3, measDoppler, kLambdaL1,
                                    sample::kSatPos, satVel,
                                    sample::kReceiverPos, lever, omega, dt,
                                    satClkDrift);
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

  const auto factor = DopplerFactorArm(0, 1, 2, 3, measDoppler, kLambdaL1,
                                       sample::kSatPos, satVel,
                                       sample::kReceiverPos, lever, omega, dt,
                                       satClkDrift);

  // Independent reference: antenna velocity v_ant = v + R*(omega x lever),
  // then the same range-rate model (incl. Sagnac) as DopplerFactor at v_ant.
  Point3 e;
  gnss::geodist(sample::kSatPos, sample::kReceiverPos, e);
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

  const auto factor = DopplerFactorArm(0, 1, 2, 3, measDoppler, kLambdaL1,
                                       sample::kSatPos, satVel,
                                       sample::kReceiverPos, lever, ecef_T_nav,
                                       omega, dt, satClkDrift);

  // Antenna velocity: (nav vel + nav_R_body*(omega x lever)) rotated to ECEF.
  Point3 e;
  gnss::geodist(sample::kSatPos, sample::kReceiverPos, e);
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
                                   satVel, sample::kReceiverPos, lever, omega,
                                   1.0, 0.0);
  const auto f2 = DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos,
                                   satVel, sample::kReceiverPos, lever, omega,
                                   1.0, 0.0);
  const auto f3 = DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos,
                                   satVel, sample::kReceiverPos,
                                   Point3(1.0, 0.0, 0.0), omega, 1.0, 0.0);
  CHECK(f1.equals(f2));
  CHECK(!f1.equals(f3));  // differs only in the lever arm
  f1.print("dopplerArm ");
}

// *************************************************************************
TEST(TestDopplerFactorArm, InvalidDtThrows) {
  const Point3 satVel(100, 200, 300), lever(0.5, -0.3, 1.0), omega(0.02, 0, 0.1);
  CHECK_EXCEPTION(
      DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos, satVel,
                       sample::kReceiverPos, lever, omega, 0.0),
      std::invalid_argument);
  CHECK_EXCEPTION(
      DopplerFactorArm(0, 1, 2, 3, 10.0, kLambdaL1, sample::kSatPos, satVel,
                       sample::kReceiverPos, lever, omega, -1.0),
      std::invalid_argument);
}

/* ************************************************************************* */
namespace sagnac_rate {

TEST(TestDopplerFactor, SagnacRateMatchesGeodistDerivative) {
  const Point3 satVel(-1500.0, 900.0, 2300.0);
  const Point3 rcvVel(7.0, -5.0, 3.0);

  // Zero Doppler and equal clock biases, so the error is the modelled rate.
  DopplerFactor factor(0, 1, 2, /*measuredDoppler=*/0.0, kLambdaL1,
                       sample::kSatPos, satVel, sample::kReceiverPos,
                       /*dt=*/1.0);
  const double modelled = factor.evaluateError((Vector3)rcvVel, 0.0, 0.0)[0];

  const double h = 0.1;
  Point3 e;
  const double rangePlus = gnss::geodist(sample::kSatPos + satVel * h,
                                         sample::kReceiverPos + rcvVel * h, e);
  const double rangeMinus = gnss::geodist(sample::kSatPos - satVel * h,
                                          sample::kReceiverPos - rcvVel * h, e);
  EXPECT_DOUBLES_EQUAL((rangePlus - rangeMinus) / (2.0 * h), modelled, 1e-6);
}

TEST(TestDopplerFactor, SagnacRateSignMatchesRangeDomain) {
  const Point3 satVel(-1500.0, 900.0, 2300.0);
  const Point3 rcvVel(7.0, -5.0, 3.0);
  const double kSag = gnss::OMGE / kCLight;

  DopplerFactor factor(0, 1, 2, 0.0, kLambdaL1, sample::kSatPos, satVel,
                       sample::kReceiverPos, 1.0);
  Point3 e;
  gnss::geodist(sample::kSatPos, sample::kReceiverPos, e);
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
    gnss::geodist(satPositions[i], rcvPos, e);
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
    batched.add({d.measDoppler, kLambdaL1, d.satPos, d.satVel, rcvPos,
                 d.satClkDrift, d.sigma});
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

  std::vector<DopplerMeasurement> measurements;
  measurements.reserve(data.size());
  for (const auto& d : data) {
    measurements.emplace_back(d.measDoppler, kLambdaL1, d.satPos, d.satVel,
                              rcvPos, d.satClkDrift, d.sigma);
  }

  // ECEF frame (via struct vector constructor).
  DopplerFactorArm batchedEcef(Key(0), Key(1), Key(2), Key(3), leverArm, omega,
                               dt, measurements, huber);
  NonlinearFactorGraph indivEcef;
  for (const auto& d : data) {
    const auto model = noiseModel::Robust::Create(
        huber, noiseModel::Diagonal::Sigmas(Vector1(d.sigma)));
    indivEcef.emplace_shared<DopplerFactorArm>(
        Key(0), Key(1), Key(2), Key(3), d.measDoppler, kLambdaL1, d.satPos,
        d.satVel, rcvPos, leverArm, omega, dt, d.satClkDrift, model);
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
  DopplerFactorArm batchedNav(Key(0), Key(1), Key(2), Key(3), leverArm,
                              ecef_T_nav, omega, dt, measurements, huber);
  NonlinearFactorGraph indivNav;
  for (const auto& d : data) {
    const auto model = noiseModel::Robust::Create(
        huber, noiseModel::Diagonal::Sigmas(Vector1(d.sigma)));
    indivNav.emplace_shared<DopplerFactorArm>(
        Key(0), Key(1), Key(2), Key(3), d.measDoppler, kLambdaL1, d.satPos,
        d.satVel, rcvPos, leverArm, ecef_T_nav, omega, dt, d.satClkDrift,
        model);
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

// Check the packed blocks against the separately evaluated Jacobians. Include
// both clock columns, the zero pose translation columns and the RHS.
TEST(TestDopplerFactorArm, WhitenedNavigationJacobian) {
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3::Zero());
  const Vector3 velocity(1.0, 2.0, -1.0);
  const Values values{{0, genericValue(pose)},
                      {1, genericValue(velocity)},
                      {2, genericValue(0.0)},
                      {3, genericValue(1e-9)}};
  DopplerFactorArm factor(0, 1, 2, 3, Point3(1, 0, 0), tokyo::ecefTnav(),
                          Point3(0, 0, 0.5), 0.2);
  for (const auto& d : sampleDopplerData(sample::kReceiverPos, velocity, 0.0)) {
    factor.add({d.measDoppler, kLambdaL1, d.satPos, d.satVel,
                sample::kReceiverPos, d.satClkDrift, d.sigma});
  }
  Matrix Hpose, Hvel, Hprev, Hcurr;
  const Vector errors = factor.evaluateError(pose, velocity, 0.0, 1e-9, &Hpose,
                                             &Hvel, &Hprev, &Hcurr);
  Matrix expected(errors.size(), 12);
  expected << Hpose, Hvel, Hprev, Hcurr, -errors;
  for (Eigen::Index i = 0; i < expected.rows(); ++i)
    expected.row(i) /= factor.measurements()[i].sigma;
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
  THROWS_EXCEPTION(DopplerFactorArm(Key(0), Key(1), Key(2), Key(3),
                                    Point3::Zero(), Point3::Zero(), -0.5));
  THROWS_EXCEPTION(DopplerMeasurement(100.0, kLambdaL1, sample::kSatPos,
                                      Point3(1, 2, 3), sample::kReceiverPos,
                                      0.0, 0.0));
}

}  // namespace batched_doppler
/* ************************************************************************* */

// *************************************************************************
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
// *************************************************************************
