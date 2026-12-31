/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testGPSFactor.cpp
 * @brief   Unit test for GPSFactor
 * @author  Frank Dellaert
 * @date   January 22, 2014
 */

#include <CppUnitLite/TestHarness.h>
#include <GeographicLib/Config.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/VectorConstants.h>
#include <gtsam/base/utilities.h>
#include <gtsam/gnss/GPSFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <GeographicLib/LocalCartesian.hpp>

using namespace std;
using namespace gtsam;
using namespace GeographicLib;

#if GEOGRAPHICLIB_VERSION_MAJOR < 2 && GEOGRAPHICLIB_VERSION_MINOR < 37
static const auto& kWGS84 = Geocentric::WGS84;
#else
static const auto& kWGS84 = Geocentric::WGS84();
#endif

// *************************************************************************
namespace example {
// ENU Origin is where the plane was in hold next to runway
static constexpr double lat0 = 33.86998, lon0 = -84.30626, h0 = 274;

// Convert from GPS to ENU
static const LocalCartesian origin_ENU(lat0, lon0, h0, kWGS84);

// Dekalb-Peachtree Airport runway 2L
static constexpr double lat = 33.87071, lon = -84.30482, h = 274;

// Random lever arm
static const Point3 leverArm(0.1, 0.2, 0.3);
}  // namespace example

// Check all three constructors on nonidentity states and compare both
// Jacobians.
TEST(GPSFactor, AntennaPosition) {
  using namespace example;
  double E, N, U;
  origin_ENU.Forward(lat, lon, h, E, N, U);
  EXPECT_DOUBLES_EQUAL(133.24, E, 1e-2);
  EXPECT_DOUBLES_EQUAL(80.98, N, 1e-2);
  EXPECT_DOUBLES_EQUAL(0, U, 1e-2);

  const Point3 measured{E, N, U};
  const Pose3 pose(Rot3::RzRyRx(0.15, -0.30, 0.45), measured - Point3(1, 2, 3));
  const auto model = noiseModel::Isotropic::Sigma(3, 0.25);
  auto check = [&](const auto& state, const auto& zero, const auto& fixed,
                   const auto& keyed) {
    Values values;
    values.insert(1, state);
    values.insert(2, leverArm);
    EXPECT(zero.keys() == KeyVector{1});
    EXPECT(fixed.keys() == KeyVector{1});
    EXPECT(keyed.keys() == KeyVector({1, 2}));
    EXPECT(keyed.key1() == 1 && keyed.key2() == 2);
    EXPECT(assert_equal(leverArm, fixed.leverArm()));
    EXPECT(assert_equal(Vector3(-1, -2, -3), zero.evaluateError(state)));
    const Vector3 expected = pose.transformFrom(leverArm) - measured;
    Matrix H, H1, H2;
    EXPECT(assert_equal(expected, fixed.evaluateError(state, H)));
    EXPECT(
        assert_equal(expected, keyed.evaluateError(state, leverArm, H1, H2)));
    EXPECT(assert_equal(H, H1));
    Matrix Hstate;
    EXPECT(
        assert_equal(expected, keyed.evaluateError(state, leverArm, Hstate)));
    EXPECT(assert_equal(H1, Hstate));
    Matrix Hpointer, HarmOnly;
    EXPECT(assert_equal(expected, fixed.evaluateError(state, &Hpointer)));
    EXPECT(assert_equal(H, Hpointer));
    EXPECT(assert_equal(expected,
                        keyed.evaluateError(state, leverArm, nullptr, HarmOnly)));
    EXPECT(assert_equal(H2, HarmOnly));
    typename std::decay_t<decltype(fixed)>::StateJacobian::Jacobian Hfixed;
    Matrix3 HfixedArm;
    EXPECT(assert_equal(expected, fixed.evaluateError(state, Hfixed)));
    EXPECT(assert_equal(H, Matrix(Hfixed)));
    EXPECT(assert_equal(expected,
                        keyed.evaluateError(state, leverArm, Hfixed, HfixedArm)));
    EXPECT(assert_equal(H1, Matrix(Hfixed)));
    EXPECT(assert_equal(H2, Matrix(HfixedArm)));
    EXPECT(assert_equal(pose.rotation().matrix(), H2));
    EXPECT(assert_equal(expected, keyed.unwhitenedError(values)));
    EXPECT_CORRECT_FACTOR_JACOBIANS(zero, values, 1e-5, 1e-6);
    EXPECT_CORRECT_FACTOR_JACOBIANS(fixed, values, 1e-5, 1e-6);
    EXPECT_CORRECT_FACTOR_JACOBIANS(keyed, values, 1e-5, 1e-6);
    CHECK_EXCEPTION(keyed.evaluateError(state), std::logic_error);
    CHECK_EXCEPTION(keyed.leverArm(), std::logic_error);
  };
  check(pose, GPSFactor(1, measured, model),
        GPSFactor(1, measured, leverArm, model),
        GPSFactor(1, measured, 2, model));
  check(NavState(pose, Vector3(4, 5, 6)), GPSFactor2(1, measured, model),
        GPSFactor2(1, measured, leverArm, model),
        GPSFactor2(1, measured, 2, model));
  CHECK_EXCEPTION(GPSFactor(1, measured, 1, model), std::invalid_argument);
  CHECK_EXCEPTION(GPSFactor2(1, measured, 1, model), std::invalid_argument);
}

/* ************************************************************************* */
// The custom formatter must print both keys, including the estimated arm.
TEST(GPSFactor, PrintKeys) {
  const auto model = noiseModel::Isotropic::Sigma(3, 0.1);
  const Point3 gps(1, 2, 3);
  const KeyFormatter formatter = [](Key key) {
    return "K" + std::to_string(key);
  };
  const auto check = [&](const NonlinearFactor& factor, Key armKey) {
    RedirectCout capture;
    factor.print("", formatter);
    const std::string output = capture.str();
    EXPECT(output.find(" K7") != std::string::npos);
    EXPECT((output.find(" K42") != std::string::npos) == (armKey == 42));
    EXPECT((output.find(" K63") != std::string::npos) == (armKey == 63));
    if (armKey != 0)
      EXPECT(output.find(" K7 K" + std::to_string(armKey)) != std::string::npos);
  };
  check(GPSFactor(7, gps, model), 0);
  check(GPSFactor(7, gps, example::leverArm, model), 0);
  check(GPSFactor(7, gps, 42, model), 42);
  check(GPSFactor(7, gps, 63, model), 63);
  check(GPSFactor2(7, gps, model), 0);
  check(GPSFactor2(7, gps, example::leverArm, model), 0);
  check(GPSFactor2(7, gps, 42, model), 42);
  check(GPSFactor2(7, gps, 63, model), 63);
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  check(GPSFactorArm(7, gps, example::leverArm, model), 0);
  check(GPSFactor2Arm(7, gps, example::leverArm, model), 0);
  check(GPSFactorArmCalib(7, 42, gps, model), 42);
  check(GPSFactor2ArmCalib(7, 63, gps, model), 63);
#endif  // GTSAM_ALLOW_DEPRECATED_SINCE_V43
}

/* ************************************************************************* */
// Estimate a single body-frame antenna offset from two independently known
// poses.
TEST(GPSFactor, SharedLeverArm) {
  NonlinearFactorGraph graph;
  Values initial;
  const Key armKey = 2;
  const auto model = noiseModel::Isotropic::Sigma(3, 0.1);
  for (Key i : {0, 1}) {
    const Pose3 pose(Rot3::Yaw(i), Point3(1, i, 3));
    graph.addPrior(i, pose, noiseModel::Isotropic::Sigma(6, 0.01));
    graph.emplace_shared<GPSFactor>(i, pose.transformFrom(example::leverArm),
                                    armKey, model);
    initial.insert(i, pose);
  }
  initial.insert(armKey, Point3(0, 0, 0));
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(example::leverArm, result.at<Point3>(armKey), 1e-6));
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
// The old constructors keep the state and lever arm key before the measurement.
TEST(GPSFactor, LegacyConstructors) {
  const auto model = noiseModel::Isotropic::Sigma(3, 0.1);
  const Point3 gps(1, 2, 3);
  EXPECT(GPSFactorArm(1, gps, example::leverArm, model)
             .equals(GPSFactor(1, gps, example::leverArm, model)));
  EXPECT(GPSFactor2Arm(1, gps, example::leverArm, model)
             .equals(GPSFactor2(1, gps, example::leverArm, model)));
  EXPECT(
      GPSFactorArmCalib(1, 2, gps, model).equals(GPSFactor(1, gps, 2, model)));
  EXPECT(GPSFactor2ArmCalib(1, 2, gps, model)
             .equals(GPSFactor2(1, gps, 2, model)));
}
#endif

// Interpolate a position and estimate heading and pitch from two GPS fixes.
TEST(GPSData, init) {
  // GPS Reading 1 will be ENU origin
  double t1 = 84831;
  Point3 NED1(0, 0, 0);
  LocalCartesian enu(35.4393283333333, -119.062986666667, 275.54, kWGS84);

  // GPS Readin 2
  double t2 = 84831.5;
  double E, N, U;
  enu.Forward(35.4394633333333, -119.063146666667, 276.52, E, N, U);
  Point3 NED2(N, E, -U);

  // Estimate initial state
  const auto [T, nV] = GPSFactor::EstimateState(t1, NED1, t2, NED2, 84831.0796);

  // Check values values
  EXPECT(assert_equal((Vector)Vector3(29.9575, -29.0564, -1.95993), nV, 1e-4));
  EXPECT(assert_equal(Rot3::Ypr(-0.770131, 0.046928, 0), T.rotation(), 1e-5));
  Point3 expectedT(2.38461, -2.31289, -0.156011);
  EXPECT(assert_equal(expectedT, T.translation(), 1e-5));
}

// *************************************************************************
// EstimateState divides by dt = t2 - t1; identical timestamps must throw
// instead of producing NaN/inf velocity.
TEST(GPSData, EstimateStateZeroDt) {
  Point3 NED1(0, 0, 0);
  Point3 NED2(1, 2, 3);
  CHECK_EXCEPTION(
      GPSFactor::EstimateState(84831.0, NED1, 84831.0, NED2, 84831.0),
      std::invalid_argument);
}

// *************************************************************************
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
// *************************************************************************