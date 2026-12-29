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
#include <gtsam/gnss/DopplerFactor.h>
#include <gtsam/gnss/tests/gnssTestHelpers.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/BatchFixedLagSmoother.h>
#include <gtsam/nonlinear/DoglegOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <cmath>
#include <limits>

using namespace gtsam;
using namespace gtsam::gnss_test;

// Changing the measured value leaves the range-rate prediction unchanged.
TEST(RangeRateObservation, PredictionAndStorage) {
  const gnss::EpochPolicy<gnss::RangeRate> policy{1.0};
  const Vector3 satelliteVelocity(-1200.0, 2400.0, 800.0);
  const Vector3 velocity(0.3, -0.1, 0.05);
  const double drift = 4.5e-9;
  const gnss::RangeRate geometry(sample::kSatPos, satelliteVelocity,
                                 sample::kReceiverPos, 1.2e-9);
  gnss::Epoch<gnss::RangeRate> epoch;
  epoch.push(geometry, kLambdaL1 * 1500.0, 1.0);
  epoch.push(geometry, kLambdaL1 * 1500.0 + 2.0, 1.0);
  const double prediction = geometry(velocity, drift);
  const double clockDrift = policy.sharedValues(0.0, drift).first;
  EXPECT_DOUBLES_EQUAL(prediction - epoch.measured(0),
                       epoch.model(0)(velocity, clockDrift) - epoch.measured(0),
                       1e-10);
  EXPECT_DOUBLES_EQUAL(prediction - epoch.measured(1),
                       epoch.model(1)(velocity, clockDrift) - epoch.measured(1),
                       1e-10);
}

// *************************************************************************
// Verifies the DopplerFactor range-rate model, Sagnac rate, and Jacobians.
TEST(TestDopplerFactor, Model) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);     // sat ECEF velocity [m/s]
  const Point3 rcvVel(0.3, -0.1, 0.05);            // rover velocity [m/s]
  const double measDoppler = -1500.0;              // [Hz]
  const double satClkDrift = 1.2e-9;               // [s/s]
  const double rcvClkDrift = 4.5e-9;               // [s/s]
  const double dt = 0.2;                           // epoch interval [s]
  const double biasPrev = 1.0e-6;                  // [s]
  const double biasCurr = biasPrev + rcvClkDrift * dt;

  DopplerFactor factor(Key{0}, Key{1}, Key{2}, dt);
  factor.add({sample::kSatPos, satVel, sample::kReceiverPos, satClkDrift},
             -kLambdaL1 * measDoppler);

  Values values;
  values.insert(0, rcvVel);
  values.insert(1, biasPrev);
  values.insert(2, biasCurr);
  const double error = factor.unwhitenedError(values)[0];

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
  const auto& epoch = factor.epoch();
  EXPECT_DOUBLES_EQUAL(
      error,
      epoch.model(0)(rcvVel, (biasCurr - biasPrev) / dt) - epoch.measured(0),
      1e-6);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
// Rotate the antenna velocity once, leaving it free of translation.
TEST(TestDopplerFactor, LocalVelocity) {
  const Pose3 nav = tokyo::ecefTnav();
  const Vector3 velocity(3, -2, 0.5);
  const Vector3 globalVelocity = nav.rotation().rotate(velocity);
  DopplerFactor local(0, 1, 2, 0.5, nav), ecef(0, 1, 2, 0.5);
  SingleDifferenceDopplerFactor differences(0, nav), globalDifferences(0);
  for (const auto& satellite : {sample::kSatPos, dd::kSatTargetRov}) {
    const gnss::RangeRate model(satellite, Vector3(-1200, 2400, 800),
                                sample::kReceiverPos, 1.2e-9);
    local.add(model, 120.0);
    ecef.add(model, 120.0);
    differences.add(model, 120.0);
    globalDifferences.add(model, 120.0);
  }
  Values values;
  values.insert(0, velocity);
  values.insert(1, 0.0);
  values.insert(2, 2e-9);
  Values global = values;
  global.update(0, globalVelocity);
  std::vector<Matrix> H, G;
  const Vector expected = ecef.unwhitenedError(global, G);
  EXPECT(assert_equal(expected, local.unwhitenedError(values), 1e-10));
  EXPECT(assert_equal(expected, local.unwhitenedError(values, H), 1e-10));
  EXPECT(assert_equal(Matrix(G[0] * nav.rotation().matrix()), H[0]));
  EXPECT(assert_equal(globalDifferences.unwhitenedError(global),
                      differences.unwhitenedError(values), 1e-10));
  EXPECT_CORRECT_FACTOR_JACOBIANS(local, values, 1e-3, 1e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(differences, values, 1e-3, 1e-5);
}

// *************************************************************************
// Reusing local observations in another frame preserves the original ECEF
// model.
TEST(TestDopplerFactor, ReuseEpochModels) {
  const Pose3 frame = tokyo::ecefTnav();
  const Vector3 velocity(3, -2, 0.5);
  DopplerFactor original(0, 1, 2, 0.5, frame), rebuilt(0, 1, 2, 0.5, frame);
  DopplerFactor global(0, 1, 2, 0.5);
  for (const auto& satellite : {sample::kSatPos, dd::kSatTargetRov}) {
    const gnss::RangeRate model(satellite, Vector3(-1200, 2400, 800),
                                sample::kReceiverPos, 1.2e-9);
    original.add(model, 120.0, 0.5);
    const auto& epoch = original.epoch();
    const size_t i = epoch.size() - 1;
    EXPECT(model.equals(epoch.model(i)));
    rebuilt.add(epoch.model(i), epoch.measured(i), epoch.sigma(i));
    global.add(epoch.model(i), epoch.measured(i), epoch.sigma(i));
  }
  Values values;
  values.insert(0, velocity);
  values.insert(1, 0.0);
  values.insert(2, 2e-9);
  EXPECT(original.equals(rebuilt));
  EXPECT(assert_equal(original.linearize(values)->augmentedJacobian(),
                      rebuilt.linearize(values)->augmentedJacobian()));
  const Vector expected = original.unwhitenedError(values);
  values.update(0, frame.rotation().rotate(velocity));
  EXPECT(assert_equal(expected, global.unwhitenedError(values), 1e-10));
}

// *************************************************************************
// Verifies DopplerFactor linearizes to a whitened JacobianFactor.
TEST(TestDopplerFactor, Linearization) {
  const Vector3 velocity(0.3, -0.1, 0.05);
  const double biasPrev = 1.0e-6, biasCurr = 1.0045e-6;
  DopplerFactor factor(0, 1, 2, 1.0);
  factor.add({sample::kSatPos, Point3(-1200.0, 2400.0, 800.0),
              sample::kReceiverPos, 1.2e-9},
             -kLambdaL1 * (-1500.0));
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

  DopplerFactor factor(0, 1, 2, dt);
  factor.add({sample::kSatPos, satVel, sample::kReceiverPos, 1.2e-9},
             -kLambdaL1 * (-1500.0));
  Values values;
  values.insert(0, rcvVel);
  values.insert(1, biasPrev);
  values.insert(2, biasCurr);
  const double e1 = factor.unwhitenedError(values)[0];
  const double offset = 3.7e-4;  // common clock offset [s]
  values.update(1, biasPrev + offset);
  values.update(2, biasCurr + offset);
  const double e2 = factor.unwhitenedError(values)[0];
  EXPECT_DOUBLES_EQUAL(e1, e2, 1e-6);
}

// *************************************************************************
// The batch owns the interval used to convert clock bias to drift.
TEST(TestDopplerFactor, InvalidDtThrows) {
  for (double dt : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::quiet_NaN()}) {
    CHECK_EXCEPTION(DopplerFactor(0, 1, 2, dt), std::invalid_argument);
  }
}

// *************************************************************************
// Verifies DopplerFactor equality and printing.
TEST(TestDopplerFactor, equals) {
  const Point3 satVel(100, 200, 300);
  const gnss::RangeRate rate(sample::kSatPos, satVel, sample::kReceiverPos);
  DopplerFactor f1(0, 1, 2, 1.0);
  f1.add(rate, -kLambdaL1 * 10.0);
  DopplerFactor f2(0, 1, 2, 1.0);
  f2.add(rate, -kLambdaL1 * 10.0);
  DopplerFactor f3(0, 1, 2, 1.0);
  f3.add(rate, -kLambdaL1 * 99.0);
  DopplerFactor f4(0, 1, 2, 0.5);
  f4.add(rate, -kLambdaL1 * 10.0);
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

  const gnss::RangeRate model(sample::kSatPos, satVel, sample::kReceiverPos,
                              satClkDrift);
  const double measured = -kLambdaL1 * measDoppler;
  DopplerFactorArm arm(0, 1, 2, 3, gnss::LeverArm(lever, omega), dt);
  arm.add(model, measured);
  DopplerFactor base(1, 2, 3, dt);
  base.add(model, measured);
  Values values;
  values.insert(0, pose);
  values.insert(1, rcvVel);
  values.insert(2, biasPrev);
  values.insert(3, biasCurr);
  EXPECT_DOUBLES_EQUAL(base.unwhitenedError(values)[0],
                       arm.unwhitenedError(values)[0], 1e-9);
}

// *************************************************************************
// Verifies the DopplerFactorArm model and Jacobians in ECEF.
TEST(TestDopplerFactorArm, Model) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);
  const Vector3 rcvVel(0.3, -0.1, 0.05);
  const double measDoppler = -1500.0, satClkDrift = 1.2e-9, rcvClkDrift = 4.5e-9;
  const double dt = 0.2, biasPrev = 1.0e-6;
  const double biasCurr = biasPrev + rcvClkDrift * dt;
  const Point3 lever(0.5, -0.3, 1.0), omega(0.02, -0.05, 0.1);
  const Pose3 pose(Rot3::RzRyRx(0.3, -0.2, 0.5), sample::kReceiverPos);

  DopplerFactorArm factor(0, 1, 2, 3, gnss::LeverArm(lever, omega), dt);
  factor.add({sample::kSatPos, satVel, sample::kReceiverPos, satClkDrift},
             -kLambdaL1 * measDoppler);

  // Independent reference: antenna velocity v_ant = v + R*(omega x lever),
  // then the same range-rate model (incl. Sagnac) as DopplerFactor at v_ant.
  Point3 e;
  gnss::geometricRange(sample::kSatPos, sample::kReceiverPos, {}, &e);
  const Vector3 vAnt = rcvVel + pose.rotation().rotate(omega.cross(lever));
  const double kSag = gnss::OMGE / kCLight;
  const double sagnac =
      kSag * (satVel.x() * sample::kReceiverPos.y() +
              sample::kSatPos.x() * vAnt.y() -
              satVel.y() * sample::kReceiverPos.x() -
              sample::kSatPos.y() * vAnt.x());
  const double rangeRate = e.dot(satVel - Point3(vAnt)) +
                           kCLight * (rcvClkDrift - satClkDrift) + sagnac;
  const double expected = rangeRate - (-kLambdaL1 * measDoppler);
  Values values;
  values.insert(0, pose);
  values.insert(1, rcvVel);
  values.insert(2, biasPrev);
  values.insert(3, biasCurr);
  EXPECT_DOUBLES_EQUAL(expected, factor.unwhitenedError(values)[0], 1e-6);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);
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

  DopplerFactorArm factor(0, 1, 2, 3, gnss::LeverArm(lever, omega), dt,
                          ecef_T_nav);
  factor.add({sample::kSatPos, satVel, sample::kReceiverPos, satClkDrift},
             -kLambdaL1 * measDoppler);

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
  Values values;
  values.insert(0, navPose);
  values.insert(1, navVel);
  values.insert(2, biasPrev);
  values.insert(3, biasCurr);
  EXPECT_DOUBLES_EQUAL(expected, factor.unwhitenedError(values)[0], 1e-6);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);
}

// *************************************************************************
// Verifies DopplerFactorArm equality and printing.
TEST(TestDopplerFactorArm, equals) {
  const Point3 satVel(100, 200, 300), lever(0.5, -0.3, 1.0), omega(0.02, 0, 0.1);
  const gnss::RangeRate model(sample::kSatPos, satVel, sample::kReceiverPos);
  const double measured = -kLambdaL1 * 10.0;
  DopplerFactorArm f1(0, 1, 2, 3, gnss::LeverArm(lever, omega), 1.0);
  f1.add(model, measured);
  DopplerFactorArm f2(0, 1, 2, 3, gnss::LeverArm(lever, omega), 1.0);
  f2.add(model, measured);
  DopplerFactorArm f3(0, 1, 2, 3,
                      gnss::LeverArm(Point3(1.0, 0.0, 0.0), omega), 1.0);
  f3.add(model, measured);
  CHECK(f1.equals(f2));
  CHECK(!f1.equals(f3));  // differs only in the lever arm
  f1.print("dopplerArm ");
}

// *************************************************************************
// Verifies DopplerFactorArm rejects non-positive dt.
TEST(TestDopplerFactorArm, InvalidDtThrows) {
  const Point3 lever(0.5, -0.3, 1.0), omega(0.02, 0, 0.1);
  CHECK_EXCEPTION(
      DopplerFactorArm(0, 1, 2, 3, gnss::LeverArm(lever, omega), 0.0),
      std::invalid_argument);
  CHECK_EXCEPTION(
      DopplerFactorArm(0, 1, 2, 3, gnss::LeverArm(lever, omega), -1.0),
      std::invalid_argument);
}

/* ************************************************************************* */
namespace sagnac_rate {

// Compare Doppler with a central difference of the Sagnac-corrected range.
TEST(TestDopplerFactor, SagnacRateMatchesGeometricRangeDerivative) {
  const Point3 satVel(-1500.0, 900.0, 2300.0);
  const Point3 rcvVel(7.0, -5.0, 3.0);

  // Zero Doppler and equal clock biases, so the error is the modelled rate.
  DopplerFactor factor(0, 1, 2, /*dt=*/1.0);
  factor.add({sample::kSatPos, satVel, sample::kReceiverPos}, 0.0);
  Values values;
  values.insert(0, Vector3(rcvVel));
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  const double modelled = factor.unwhitenedError(values)[0];

  const double h = 0.1;
  const double rangePlus = gnss::geometricRange(
      sample::kSatPos + satVel * h, sample::kReceiverPos + rcvVel * h);
  const double rangeMinus = gnss::geometricRange(
      sample::kSatPos - satVel * h, sample::kReceiverPos - rcvVel * h);
  EXPECT_DOUBLES_EQUAL((rangePlus - rangeMinus) / (2.0 * h), modelled, 1e-6);
}

// Verifies the Sagnac rate sign matches the geometric range derivative.
TEST(TestDopplerFactor, SagnacRateSignMatchesRangeDomain) {
  const Point3 satVel(-1500.0, 900.0, 2300.0);
  const Point3 rcvVel(7.0, -5.0, 3.0);
  const double kSag = gnss::OMGE / kCLight;

  DopplerFactor factor(0, 1, 2, 1.0);
  factor.add({sample::kSatPos, satVel, sample::kReceiverPos}, 0.0);
  Point3 e;
  gnss::geometricRange(sample::kSatPos, sample::kReceiverPos, {}, &e);
  Values values;
  values.insert(0, Vector3(rcvVel));
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  const double applied =
      factor.unwhitenedError(values)[0] - e.dot(satVel - rcvVel);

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

struct RateSample {
  gnss::RangeRate model;
  double measured;
  double sigma;
};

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

// Verifies a single batched DopplerFactor matches multiple single-observation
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

  DopplerFactor batched(Key{0}, Key{1}, Key{2}, dt, huber);
  NonlinearFactorGraph individualGraph;
  for (const auto& d : data) {
    const gnss::RangeRate model(d.satPos, d.satVel, rcvPos, d.satClkDrift);
    const double measured = -kLambdaL1 * d.measDoppler;
    batched.add(model, measured, d.sigma);
    auto single =
        std::make_shared<DopplerFactor>(Key{0}, Key{1}, Key{2}, dt, huber);
    single->add(model, measured, d.sigma);
    individualGraph.add(single);
  }
  EXPECT_LONGS_EQUAL(3, static_cast<long>(batched.size()));
  EXPECT_LONGS_EQUAL(5, static_cast<long>(batched.dim()));

  Values initial;
  initial.insert(Key{0}, Vector3(trueVel + Vector3(1.0, -0.8, 0.5)));
  initial.insert(Key{1}, biasPrev);
  initial.insert(Key{2}, biasCurr + 1.0e-9);

  EXPECT_DOUBLES_EQUAL(individualGraph.error(initial), batched.error(initial),
                       1e-10);
  NonlinearFactorGraph batchedGraph;
  batchedGraph.add(batched);
  const auto [H_indiv, g_indiv] = individualGraph.linearize(initial)->hessian();
  const auto [H_batch, g_batch] = batchedGraph.linearize(initial)->hessian();
  EXPECT(matricesRelativelyClose(H_indiv, H_batch));
  EXPECT(matricesRelativelyClose(g_indiv, g_batch));

  const auto priorPrev = noiseModel::Isotropic::Sigma(1, 1e-12);
  individualGraph.emplace_shared<PriorFactor<double>>(Key{1}, biasPrev,
                                                      priorPrev);
  batchedGraph.emplace_shared<PriorFactor<double>>(Key{1}, biasPrev, priorPrev);

  const Values solIndiv =
      LevenbergMarquardtOptimizer(individualGraph, initial).optimize();
  const Values solBatch =
      LevenbergMarquardtOptimizer(batchedGraph, initial).optimize();
  EXPECT(assert_equal(solIndiv.at<Vector3>(Key{0}),
                      solBatch.at<Vector3>(Key{0}), 1e-6));
  EXPECT_DOUBLES_EQUAL(solIndiv.at<double>(Key{2}), solBatch.at<double>(Key{2}),
                       1e-13);
}

// Verifies batched DopplerFactorArm matches multiple single-observation
// DopplerFactorArm instances in both ECEF and local nav frames.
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

  std::vector<RateSample> measurements;
  measurements.reserve(data.size());
  for (const auto& d : data) {
    measurements.push_back({{d.satPos, d.satVel, rcvPos, d.satClkDrift},
                            -kLambdaL1 * d.measDoppler,
                            d.sigma});
  }

  // ECEF frame.
  const gnss::LeverArm arm(leverArm, omega);
  DopplerFactorArm batchedEcef(Key{0}, Key{1}, Key{2}, Key{3}, arm, dt, huber);
  NonlinearFactorGraph indivEcef;
  for (const auto& obs : measurements) {
    batchedEcef.add(obs.model, obs.measured, obs.sigma);
    auto single = std::make_shared<DopplerFactorArm>(Key{0}, Key{1}, Key{2},
                                                     Key{3}, arm, dt, huber);
    single->add(obs.model, obs.measured, obs.sigma);
    indivEcef.add(single);
  }
  Values valEcef;
  valEcef.insert(Key{0}, ecefPose * Pose3(Rot3::RzRyRx(0.03, -0.02, 0.04),
                                          Point3(0, 0, 0)));
  valEcef.insert(Key{1}, Vector3(ecefVel + Vector3(0.5, -0.4, 0.2)));
  valEcef.insert(Key{2}, biasPrev);
  valEcef.insert(Key{3}, biasCurr + 2.0e-10);

  EXPECT_DOUBLES_EQUAL(indivEcef.error(valEcef), batchedEcef.error(valEcef),
                       1e-10);
  NonlinearFactorGraph batchEcefGraph;
  batchEcefGraph.add(batchedEcef);
  const auto [H_ie, g_ie] = indivEcef.linearize(valEcef)->hessian();
  const auto [H_be, g_be] = batchEcefGraph.linearize(valEcef)->hessian();
  EXPECT(matricesRelativelyClose(H_ie, H_be));
  EXPECT(matricesRelativelyClose(g_ie, g_be));

  // Local nav frame with ecef_T_nav.
  DopplerFactorArm batchedNav(Key{0}, Key{1}, Key{2}, Key{3}, arm, dt,
                              ecef_T_nav, huber);
  NonlinearFactorGraph indivNav;
  for (const auto& obs : measurements) {
    batchedNav.add(obs.model, obs.measured, obs.sigma);
    auto single = std::make_shared<DopplerFactorArm>(
        Key{0}, Key{1}, Key{2}, Key{3}, arm, dt, ecef_T_nav, huber);
    single->add(obs.model, obs.measured, obs.sigma);
    indivNav.add(single);
  }
  Values valNav;
  valNav.insert(Key{0}, navPose * Pose3(Rot3::RzRyRx(0.03, -0.02, 0.04),
                                        Point3(0, 0, 0)));
  valNav.insert(Key{1}, Vector3(navVel + Vector3(0.5, -0.4, 0.2)));
  valNav.insert(Key{2}, biasPrev);
  valNav.insert(Key{3}, biasCurr + 2.0e-10);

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
  const gnss::LeverArm arm(lever, omega);
  DopplerFactorArm raw(0, 1, 2, 3, arm, dt, ecef_T_nav);
  SingleDifferenceDopplerFactorArm differences(
      0, 1, raw.arm(), ecef_T_nav);
  EXPECT(differences.arm().equals(arm, 1e-12));
  std::vector<RateSample> rows;
  const auto data = sampleDopplerData(sample::kReceiverPos, velocity, 0.0);
  for (const auto& d : data) {
    rows.push_back({{d.satPos, d.satVel, sample::kReceiverPos, d.satClkDrift},
                    -kLambdaL1 * d.measDoppler,
                    d.sigma});
    raw.add(rows.back().model, rows.back().measured, rows.back().sigma);
    differences.add(rows.back().model, rows.back().measured, rows.back().sigma);
  }

  Values values;
  values.insert(0, pose);
  values.insert(1, velocity);
  values.insert(2, 1e-6);
  values.insert(3, 1.1e-6);
  std::vector<Matrix> Hraw(4), Hdiff(2);
  const Vector errors = raw.unwhitenedError(values, Hraw);
  const Vector pairs = differences.unwhitenedError(values, Hdiff);
  EXPECT(assert_equal(Vector::Constant(errors.size(), gnss::C_LIGHT / dt),
                      Vector(Hraw[3])));
  for (Eigen::Index i = 0; i < errors.size(); ++i) {
    const Matrix13 expected = rows[i].model.velocityGradient.transpose() *
                              ecef_T_nav.rotation().matrix();
    EXPECT(assert_equal(expected, Matrix13(Hraw[1].row(i)), 1e-12));
  }
  EXPECT(assert_equal(Vector(errors(0) - errors.tail(pairs.size()).array()),
                      pairs, 1e-10));
  EXPECT(
      assert_equal(Matrix::Zero(pairs.size(), 3), Matrix(Hdiff[0].rightCols(3))));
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
  DopplerFactorArm factor(0, 1, 2, 3,
                          gnss::LeverArm(Point3(1, 0, 0), Point3(0, 0, 0.5)),
                          0.2, tokyo::ecefTnav());
  for (const auto& d : sampleDopplerData(sample::kReceiverPos, velocity, 0.0)) {
    factor.add({d.satPos, d.satVel, sample::kReceiverPos, d.satClkDrift},
               -kLambdaL1 * d.measDoppler, d.sigma);
  }
  std::vector<Matrix> H(4);
  const Vector errors = factor.unwhitenedError(values, H);
  Matrix expected(errors.size(), 12);
  expected << H[0], H[1], H[2], H[3], -errors;
  for (Eigen::Index i = 0; i < expected.rows(); ++i)
    expected.row(i) /= factor.epoch().sigma(static_cast<size_t>(i));
  EXPECT(matricesRelativelyClose(
      expected, factor.linearize(values)->augmentedJacobian()));
}

// Verifies empty batched factor behavior and invalid dt / sigma rejection.
TEST(TestDopplerFactor, EmptyAndValidation) {
  DopplerFactor empty(Key{0}, Key{1}, Key{2}, 1.0);
  Values values;
  values.insert(Key{0}, Vector3(0.0, 0.0, 0.0));
  values.insert(Key{1}, 0.0);
  values.insert(Key{2}, 0.0);
  EXPECT_LONGS_EQUAL(0, static_cast<long>(empty.dim()));
  EXPECT_DOUBLES_EQUAL(0.0, empty.error(values), 1e-12);
  CHECK(empty.linearize(values) != nullptr);

  THROWS_EXCEPTION(DopplerFactor(Key{0}, Key{1}, Key{2}, 0.0));
  THROWS_EXCEPTION(DopplerFactor(Key{0}, Key{1}, Key{2}, -0.5));
  THROWS_EXCEPTION(
      DopplerFactorArm(Key{0}, Key{1}, Key{2}, Key{3},
                       gnss::LeverArm(Point3::Zero(), Point3::Zero()), -0.5));
  const gnss::RangeRate invalidModel(sample::kSatPos, Point3(1, 2, 3),
                                     sample::kReceiverPos, 0.0);
  CHECK_EXCEPTION(empty.add(invalidModel, -kLambdaL1 * 100.0, 0.0),
                  std::invalid_argument);
}

// Differencing removes a common drift and preserves shared-reference
// information.
TEST(TestDopplerFactor, CommonDrift) {
  const Vector3 velocity(1.0, 2.0, -1.0);
  const Values values{{0, genericValue(velocity)}};
  SingleDifferenceDopplerFactor differenced(0), shifted(0);
  const auto data = sampleDopplerData(sample::kReceiverPos, velocity, 2e-8);
  for (const auto& d : data) {
    const gnss::RangeRate model(d.satPos, d.satVel, sample::kReceiverPos,
                                d.satClkDrift);
    const double measured = -kLambdaL1 * d.measDoppler;
    differenced.add(model, measured, d.sigma);
    EXPECT(differenced.epoch().model(differenced.dim()).equals(model));
  }
  // Change both the reference and the common drift.
  for (auto it = data.rbegin(); it != data.rend(); ++it) {
    shifted.add({it->satPos, it->satVel, sample::kReceiverPos, it->satClkDrift},
                -kLambdaL1 * it->measDoppler + 15.0, it->sigma);
  }
  CHECK_EXCEPTION(differenced.add(gnss::RangeRate{}, 0.0, 0.0),
                  std::invalid_argument);
  EXPECT(differenced.dim() == data.size() - 1);
  EXPECT(differenced.error(values) > 0.0);
  DOUBLES_EQUAL(differenced.error(values), shifted.error(values), 1e-9);
  EXPECT(matricesRelativelyClose(
      differenced.linearize(values)->augmentedInformation(),
      shifted.linearize(values)->augmentedInformation()));
  EXPECT_CORRECT_FACTOR_JACOBIANS(differenced, values, 1e-3, 1e-5);
}

// Gaussian hypotheses must pay for scaling all n - 1 difference coordinates.
TEST(TestDopplerFactor, SharedReferenceNormalization) {
  SingleDifferenceDopplerFactor precise(0), broad(0);
  for (int i = 0; i < 4; ++i) {
    precise.add(gnss::RangeRate{}, 0.0, 1.0);
    broad.add(gnss::RangeRate{}, 0.0, 20.0);
  }
  const auto narrowNoise =
      std::dynamic_pointer_cast<noiseModel::Gaussian>(precise.noiseModel());
  const auto broadNoise =
      std::dynamic_pointer_cast<noiseModel::Gaussian>(broad.noiseModel());
  CHECK(narrowNoise && broadNoise);
  EXPECT_LONGS_EQUAL(3, precise.dim());
  DOUBLES_EQUAL(3.0 * std::log(20.0),
                broadNoise->negLogConstant() - narrowNoise->negLogConstant(),
                1e-12);
}

// A rejected satellite must not bias the velocity update.
TEST(TestDopplerFactor, RobustRejectsOutlier) {
  const Vector3 velocity(1.0, 2.0, -1.0);
  const Values values{{0, genericValue(velocity)}};
  const auto tukey = noiseModel::mEstimator::Tukey::Create(
      4.685, noiseModel::mEstimator::Base::Scalar);
  SingleDifferenceDopplerFactor clean(0, tukey), noisy(0, tukey);
  const auto data = sampleDopplerData(sample::kReceiverPos, velocity, 2e-8);
  for (size_t i = 0; i < data.size(); ++i) {
    const auto& d = data[i];
    const gnss::RangeRate model(d.satPos, d.satVel, sample::kReceiverPos,
                                d.satClkDrift);
    const double rate = -kLambdaL1 * d.measDoppler;
    if (i) clean.add(model, rate, d.sigma);
    noisy.add(model, rate + (i == 0 ? 20.0 : 0.0), d.sigma);
  }
  EXPECT(matricesRelativelyClose(
      clean.linearize(values)->augmentedInformation(),
      noisy.linearize(values)->augmentedInformation()));
}

// Check the pose and velocity derivatives in a navigation frame.
TEST(TestDopplerFactorArm, CommonDrift) {
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3::Zero());
  const Vector3 velocity(1.0, 2.0, -1.0);
  const Values values{{0, genericValue(pose)}, {1, genericValue(velocity)}};
  SingleDifferenceDopplerFactorArm factor(
      0, 1, gnss::LeverArm(Point3(1, 0, 0), Point3(0, 0, 0.5)),
      tokyo::ecefTnav());
  for (const auto& d : sampleDopplerData(sample::kReceiverPos, velocity, 0.0)) {
    factor.add({d.satPos, d.satVel, sample::kReceiverPos, d.satClkDrift},
               -kLambdaL1 * d.measDoppler, d.sigma);
  }
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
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

struct Sample {
  gnss::RangeRate reference, target;
  double refRate, targetRate, sigma;

  // A noiseless reference reproduces independent pair noise.
  template <class Factor>
  void appendTo(Factor& factor) const {
    if (factor.epoch().empty()) factor.add(reference, refRate, 0.0);
    factor.add(target, targetRate, sigma);
  }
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
  const double kSigma = 0.05;

  Sample sampleObservation(double clkDriftRef = kSatClkDriftRef,
                           double clkDriftTarget = kSatClkDriftTarget) const {
    return {{kSatPosRef, kSatVelRef, kReceiverPos, clkDriftRef},
             {kSatPosTarget, kSatVelTarget, kReceiverPos, clkDriftTarget},
            -kLambdaL1 * kDopplerRef, -kLambdaL1 * kDopplerTarget,
            kSigma};
  }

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

Sample difference(const SyntheticSdPair& p, const Point3& receiver) {
  const double reference = -p.wavelengthRef * p.dopplerRef;
  const double target = -p.wavelengthTarget * p.dopplerTarget;
  return {{p.satPosRef, p.satVelRef, receiver, p.satClkDriftRef},
           {p.satPosTarget, p.satVelTarget, receiver, p.satClkDriftTarget},
          reference, target, p.sigma};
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

// Verifies the SingleDifferenceDopplerFactor model and Jacobian.
TEST(SingleDifferenceDopplerFactor, Model) {
  const SingleDiffTestFixture f;
  const auto obs = f.sampleObservation();
  SingleDifferenceDopplerFactor factor(Key{0});
  obs.appendTo(factor);

  const Geometry g = f.expectedGeometry();
  const double expected = g.offset + g.velCoeff.dot(f.kVelocity);
  Values values;
  values.insert(0, f.kVelocity);
  const Vector err = factor.unwhitenedError(values);
  EXPECT_DOUBLES_EQUAL(expected, err(0), 1e-6);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);

  const auto& epoch = factor.epoch();
  EXPECT_DOUBLES_EQUAL(g.offset,
                       (epoch.model(0).satelliteRate - epoch.measured(0)) -
                           (epoch.model(1).satelliteRate - epoch.measured(1)), 1e-9);
  EXPECT(assert_equal(Vector(g.velCoeff),
                      Vector(epoch.model(0).velocityGradient - epoch.model(1).velocityGradient), 1e-9));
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

  const gnss::RangeRate targetRate(f.kSatPosTarget, f.kSatVelTarget,
                                   f.kReceiverPos, satClkDriftTarget);
  const gnss::RangeRate refRate(f.kSatPosRef, f.kSatVelRef, f.kReceiverPos,
                                satClkDriftRef);
  DopplerFactor targetFactor(Key{0}, Key{1}, Key{2}, dt);
  targetFactor.add(targetRate, -kLambdaL1 * measDopplerTarget);
  DopplerFactor refFactor(Key{0}, Key{1}, Key{2}, dt);
  refFactor.add(refRate, -kLambdaL5 * measDopplerRef);

  Values values;
  values.insert(0, velocity);
  values.insert(1, biasPrev);
  values.insert(2, biasCurr);
  const Vector targetError = targetFactor.unwhitenedError(values);
  const Vector refError = refFactor.unwhitenedError(values);
  const double expectedSD = refError(0) - targetError(0);

  SingleDifferenceDopplerFactor sdFactor(Key{0});
  sdFactor.add(refRate, -kLambdaL5 * measDopplerRef, f.kSigma);
  sdFactor.add(targetRate, -kLambdaL1 * measDopplerTarget, f.kSigma);

  const Vector sdError = sdFactor.unwhitenedError(values);
  EXPECT_DOUBLES_EQUAL(expectedSD, sdError(0), 1e-9);
}

// Reusing the reference preserves the geometry and combines independent noise.
TEST(InterSatObservation, SharedReference) {
  const SingleDiffTestFixture f;
  const gnss::RangeRate reference(f.kSatPosRef, f.kSatVelRef, f.kReceiverPos,
                                  kSatClkDriftRef);
  const double referenceMeasured = -kLambdaL1 * kDopplerRef;
  const double referenceSigma = 0.04;
  for (double wavelength : {kLambdaL1, kLambdaL5}) {
    const gnss::RangeRate target(f.kSatPosTarget, f.kSatVelTarget,
                                 f.kReceiverPos, kSatClkDriftTarget);
    const double targetMeasured = -wavelength * kDopplerTarget;
    const double targetSigma = 0.03;
    SingleDifferenceDopplerFactor factor(0);
    factor.add(reference, referenceMeasured, referenceSigma);
    factor.add(target, targetMeasured, targetSigma);
    const Vector3 velocity(3.0, -1.0, 2.0);
    const Values values{{0, genericValue(velocity)}};
    Matrix13 Href, Htarget;
    const double expected = (reference(velocity, 1e-8, Href) - referenceMeasured) -
                            (target(velocity, 1e-8, Htarget) - targetMeasured);
    std::vector<Matrix> H(1);
    EXPECT_DOUBLES_EQUAL(expected, factor.unwhitenedError(values, H)(0), 1e-10);
    EXPECT(assert_equal(Matrix13(Href - Htarget), Matrix13(H[0]), 1e-12));
    EXPECT_DOUBLES_EQUAL(expected / std::hypot(referenceSigma, targetSigma),
                         factor.whitenedError(values)(0), 1e-9);
  }
}

// Verifies SingleDifferenceDopplerFactorArm reduces to plain with zero omega.
TEST(SingleDifferenceDopplerFactorArm, ReducesWithoutRotation) {
  const SingleDiffTestFixture f;
  const auto obs = f.sampleObservation(0.0, 0.0);
  SingleDifferenceDopplerFactorArm arm(
      Key{1}, Key{2}, gnss::LeverArm(f.kLeverArm, Point3(0, 0, 0)));
  obs.appendTo(arm);

  SingleDifferenceDopplerFactor plain(Key{2});
  obs.appendTo(plain);

  Values values;
  values.insert(1, Pose3());
  values.insert(2, f.kVelocity);
  EXPECT_DOUBLES_EQUAL(plain.unwhitenedError(values)(0),
                       arm.unwhitenedError(values)(0), 1e-9);
}

// Verifies SingleDifferenceDopplerFactorArm model and Jacobians in ECEF frame.
TEST(SingleDifferenceDopplerFactorArm, ModelAndJacobiansEcef) {
  const SingleDiffTestFixture f;
  const auto obs = f.sampleObservation();
  const Pose3 pose(Rot3::Ypr(0.1, -0.2, 0.3), Point3(1, 2, 3));
  SingleDifferenceDopplerFactorArm factor(
      Key{1}, Key{2}, gnss::LeverArm(f.kLeverArm, f.kAngularVelocity));
  obs.appendTo(factor);

  const Geometry g = f.expectedGeometry();
  const Point3 leverVel = f.kAngularVelocity.cross(f.kLeverArm);
  const Point3 leverVelEcef = pose.rotation().rotate(leverVel);
  const Vector3 vAntenna = f.kVelocity + Vector3(leverVelEcef);
  const double expected = g.offset + g.velCoeff.dot(vAntenna);
  Values values;
  values.insert(1, pose);
  values.insert(2, f.kVelocity);
  const Vector err = factor.unwhitenedError(values);
  EXPECT_DOUBLES_EQUAL(expected, err(0), 1e-6);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// Verifies SingleDifferenceDopplerFactorArm model and Jacobians in nav frame.
TEST(SingleDifferenceDopplerFactorArm, ModelAndJacobiansNav) {
  const SingleDiffTestFixture f;
  const auto obs = f.sampleObservation();
  const Pose3 ecefTnav = tokyo::ecefTnav();
  const Pose3 pose(Rot3::Ypr(0.1, -0.2, 0.3), Point3(1, 2, 3));
  SingleDifferenceDopplerFactorArm factor(
      Key{1}, Key{2}, gnss::LeverArm(f.kLeverArm, f.kAngularVelocity), ecefTnav);
  obs.appendTo(factor);

  const Geometry g = f.expectedGeometry();
  const Point3 leverVel = f.kAngularVelocity.cross(f.kLeverArm);
  const Point3 leverVelNav = pose.rotation().rotate(leverVel);
  const Point3 leverVelEcef = ecefTnav.rotation().rotate(leverVelNav);
  const Vector3 vAntenna =
      ecefTnav.rotation().matrix() * f.kVelocity + Vector3(leverVelEcef);
  const double expected = g.offset + g.velCoeff.dot(vAntenna);
  Values values;
  values.insert(1, pose);
  values.insert(2, f.kVelocity);
  const Vector err = factor.unwhitenedError(values);
  EXPECT_DOUBLES_EQUAL(expected, err(0), 1e-6);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// Verifies batched SingleDifferenceDopplerFactor matches multiple
// single-observation factors in error, Hessian/gradient, and LM optimization
// with Huber loss.
TEST(SingleDifferenceDopplerFactor, BatchedEquivalenceWithHuber) {
  const Point3 rcvPos = sample::kReceiverPos;
  const Vector3 trueVel(4.5, -2.1, 1.2);
  const auto pairs = sampleSingleDiffPairs(rcvPos, trueVel, 20.0);
  const auto huber = noiseModel::mEstimator::Huber::Create(
      1.345, noiseModel::mEstimator::Base::Scalar);

  NonlinearFactorGraph individualGraph;
  SingleDifferenceDopplerFactor batched(Key{0}, huber);
  for (const auto& p : pairs) {
    const auto meas = difference(p, rcvPos);
    meas.appendTo(batched);
    auto single =
        std::make_shared<SingleDifferenceDopplerFactor>(Key{0}, huber);
    meas.appendTo(*single);
    individualGraph.add(single);
  }
  EXPECT_LONGS_EQUAL(static_cast<long>(pairs.size()),
                     static_cast<long>(batched.dim()));

  Values initial;
  initial.insert(Key{0}, Vector3(trueVel + Vector3(1.0, -0.8, 0.5)));

  NonlinearFactorGraph batchedGraph;
  batchedGraph.add(batched);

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

// Verifies batched SingleDifferenceDopplerFactorArm matches multiple
// single-observation factors in both ECEF and local nav frames with Huber loss.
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
  const auto huber = noiseModel::mEstimator::Huber::Create(
      1.5, noiseModel::mEstimator::Base::Scalar);

  std::vector<Sample> measurements;
  measurements.reserve(pairs.size());
  for (const auto& p : pairs) {
    measurements.push_back(difference(p, rcvPos));
  }

  // ECEF frame.
  const gnss::LeverArm arm(leverArm, omega);
  SingleDifferenceDopplerFactorArm batchedEcef(Key{0}, Key{1}, arm,
                                               huber);
  NonlinearFactorGraph indivEcef;
  for (const auto& obs : measurements) {
    obs.appendTo(batchedEcef);
    auto single = std::make_shared<SingleDifferenceDopplerFactorArm>(
        Key{0}, Key{1}, arm, huber);
    obs.appendTo(*single);
    indivEcef.add(single);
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
  SingleDifferenceDopplerFactorArm batchedNav(Key{0}, Key{1}, arm, ecef_T_nav, huber);
  NonlinearFactorGraph indivNav;
  for (const auto& obs : measurements) {
    obs.appendTo(batchedNav);
    auto single = std::make_shared<SingleDifferenceDopplerFactorArm>(
        Key{0}, Key{1}, arm, ecef_T_nav, huber);
    obs.appendTo(*single);
    indivNav.add(single);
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
      0, 1, gnss::LeverArm(Point3(1, 0, 0), Point3(0, 0, 0.5)),
      tokyo::ecefTnav());
  for (const auto& p : sampleSingleDiffPairs(sample::kReceiverPos, velocity)) {
    const auto obs = difference(p, sample::kReceiverPos);
    obs.appendTo(factor);
  }
  std::vector<Matrix> H(2);
  const Vector errors = factor.unwhitenedError(values, H);
  Matrix expected(errors.size(), 10);
  expected << H[0], H[1], -errors;
  for (Eigen::Index i = 0; i < expected.rows(); ++i) {
    expected.row(i) /= factor.epoch().sigma(static_cast<size_t>(i + 1));
  }
  EXPECT(matricesRelativelyClose(
      expected, factor.linearize(values)->augmentedJacobian()));
}

// A single range rate is entirely absorbed by the unknown receiver drift.
TEST(SingleDifferenceDopplerFactor, OneSatelliteHasNoVelocityInformation) {
  const SingleDiffTestFixture f;
  const auto sample = f.sampleObservation();
  const Values values{{0, genericValue(f.kVelocity)}};
  SingleDifferenceDopplerFactor factor(0);
  factor.add(sample.reference, sample.refRate + 5.0, f.kSigma);
  EXPECT_LONGS_EQUAL(0, factor.dim());
  EXPECT_LONGS_EQUAL(0, factor.unwhitenedError(values).size());
  EXPECT_DOUBLES_EQUAL(0.0, factor.error(values), 1e-12);
  EXPECT(factor.linearize(values)->augmentedJacobian().isZero(1e-10));
}

// Empty batches and single satellites must preserve the variable index.
TEST(SingleDifferenceDopplerFactor, ZeroRowElimination) {
  const SingleDiffTestFixture fixture;
  const auto sample = fixture.sampleObservation();
  SingleDifferenceDopplerFactor singleton(0);
  singleton.add(sample.reference, sample.refRate, fixture.kSigma);
  NonlinearFactorGraph graph;
  graph.add(singleton);
  graph.add(DopplerFactor(0, 1, 2, 1.0));
  graph.addPrior<Vector3>(0, Vector3::Zero(), noiseModel::Unit::Create(3));
  graph.addPrior<double>(1, 0.0, noiseModel::Unit::Create(1));
  graph.addPrior<double>(2, 0.0, noiseModel::Unit::Create(1));
  Values initial;
  initial.insert(0, fixture.kVelocity);
  initial.insert(1, 0.0);
  initial.insert(2, 0.0);
  const Marginals marginals(graph, initial);
  EXPECT(assert_equal(Matrix3::Identity(), marginals.marginalCovariance(0)));
  EXPECT(
      DoglegOptimizer(graph, initial).optimize().at<Vector3>(0).isZero(1e-8));
  BatchFixedLagSmoother smoother(2.0);
  smoother.update(graph, initial, {{0, 0.0}, {1, 0.0}, {2, 0.0}});
  EXPECT(smoother.calculateEstimate().at<Vector3>(0).isZero(1e-6));
}

// Verifies empty batched SD Doppler factor behavior and invalid sigma check.
TEST(SingleDifferenceDopplerFactor, EmptyAndValidation) {
  SingleDifferenceDopplerFactor empty(Key{0});
  Values values;
  values.insert(Key{0}, Vector3(0.0, 0.0, 0.0));
  EXPECT_LONGS_EQUAL(0, static_cast<long>(empty.dim()));
  EXPECT_DOUBLES_EQUAL(0.0, empty.error(values), 1e-12);
  CHECK(empty.linearize(values) != nullptr);

  const SingleDiffTestFixture f;
  const auto sample = f.sampleObservation();
  empty.add(sample.reference, sample.refRate, 0.0);
  CHECK_EXCEPTION(empty.add(sample.target, sample.targetRate, 0.0),
                  std::invalid_argument);
}

}  // namespace single_difference_doppler
/* ************************************************************************* */

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/* ************************************************************************* */
namespace deprecated_v43 {

// Verifies the deprecated 4.3 DopplerFactor scalar constructor and getters.
TEST(TestDopplerFactor, DeprecatedV43ScalarApi) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);
  const double measDoppler = -1500.0;
  const double satClkDrift = 1.2e-9;
  const double dt = 0.2;
  const double sigma = 0.05;
  const auto model = noiseModel::Isotropic::Sigma(1, sigma);

  const DopplerFactor legacy(Key{0}, Key{1}, Key{2}, measDoppler, kLambdaL1,
                             sample::kSatPos, satVel, sample::kReceiverPos, dt,
                             satClkDrift, model);
  DopplerFactor batched(Key{0}, Key{1}, Key{2}, dt);
  batched.add({sample::kSatPos, satVel, sample::kReceiverPos, satClkDrift},
              -kLambdaL1 * measDoppler, sigma);

  EXPECT(batched.equals(legacy, 1e-12));
  EXPECT_DOUBLES_EQUAL(-kLambdaL1 * measDoppler, legacy.measuredRangeRate(),
                       1e-12);
  Point3 expectedLos;
  gnss::geometricRange(sample::kSatPos, sample::kReceiverPos, {}, &expectedLos);
  EXPECT(assert_equal(expectedLos, legacy.lineOfSight(), 1e-12));

  const DopplerFactor empty(Key{0}, Key{1}, Key{2}, dt);
  THROWS_EXCEPTION(empty.measuredRangeRate());
  THROWS_EXCEPTION(empty.lineOfSight());
}

// Verifies the deprecated 4.3 DopplerFactorArm scalar constructors and getters.
TEST(TestDopplerFactorArm, DeprecatedV43ScalarApi) {
  const Point3 satVel(-1200.0, 2400.0, 800.0);
  const Point3 lever(0.5, -0.3, 1.0);
  const Point3 omega(0.02, -0.05, 0.1);
  const Pose3 ecefTnav = tokyo::ecefTnav();
  const double measDoppler = -1500.0;
  const double satClkDrift = 1.2e-9;
  const double dt = 0.2;
  const double sigma = 0.05;
  const auto model = noiseModel::Isotropic::Sigma(1, sigma);

  const gnss::RangeRate obsModel(sample::kSatPos, satVel, sample::kReceiverPos,
                                 satClkDrift);
  const double obsMeasured = -kLambdaL1 * measDoppler;

  const DopplerFactorArm legacyArm(Key{0}, Key{1}, Key{2}, Key{3}, measDoppler,
                                   kLambdaL1, sample::kSatPos, satVel,
                                   sample::kReceiverPos,
                                   gnss::LeverArm(lever, omega), dt,
                                   satClkDrift, model);
  const DopplerFactorArm legacyEcef(Key{0}, Key{1}, Key{2}, Key{3}, measDoppler,
                                    kLambdaL1, sample::kSatPos, satVel,
                                    sample::kReceiverPos, lever, omega, dt,
                                    satClkDrift, model);
  DopplerFactorArm batchedEcef(Key{0}, Key{1}, Key{2}, Key{3},
                               gnss::LeverArm(lever, omega), dt);
  batchedEcef.add(obsModel, obsMeasured, sigma);
  EXPECT(batchedEcef.equals(legacyArm, 1e-12));
  EXPECT(batchedEcef.equals(legacyEcef, 1e-12));
  EXPECT_DOUBLES_EQUAL(-kLambdaL1 * measDoppler, legacyArm.measuredRangeRate(),
                       1e-12);
  Point3 expectedLos;
  gnss::geometricRange(sample::kSatPos, sample::kReceiverPos, {}, &expectedLos);
  EXPECT(assert_equal(expectedLos, legacyArm.lineOfSight(), 1e-12));
  EXPECT(assert_equal(lever, legacyArm.leverArm(), 1e-12));
  CHECK(!legacyArm.ecefTnav().has_value());

  const DopplerFactorArm legacyNav(Key{0}, Key{1}, Key{2}, Key{3}, measDoppler,
                                   kLambdaL1, sample::kSatPos, satVel,
                                   sample::kReceiverPos, lever, ecefTnav, omega,
                                   dt, satClkDrift, model);
  DopplerFactorArm batchedNav(Key{0}, Key{1}, Key{2}, Key{3},
                              gnss::LeverArm(lever, omega), dt, ecefTnav);
  batchedNav.add(obsModel, obsMeasured, sigma);
  EXPECT(batchedNav.equals(legacyNav, 1e-12));
  CHECK(legacyNav.ecefTnav().has_value());
  EXPECT(assert_equal(ecefTnav, *legacyNav.ecefTnav(), 1e-12));

  const DopplerFactorArm empty(Key{0}, Key{1}, Key{2}, Key{3},
                               gnss::LeverArm(lever, omega), dt);
  THROWS_EXCEPTION(empty.measuredRangeRate());
  THROWS_EXCEPTION(empty.lineOfSight());
}

}  // namespace deprecated_v43
/* ************************************************************************* */
#endif

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
// *************************************************************************
