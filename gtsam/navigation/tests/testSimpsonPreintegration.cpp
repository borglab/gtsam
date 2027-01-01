/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testSimpsonPreintegration.cpp
// Mean, derivative and covariance checks for point-sampled IMU integration.
// Author: Scott Baker

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/navigation/SimpsonPreintegration.h>

#include <cmath>
#include <limits>

using namespace gtsam;

// The velocity and position integrals are exact for linear specific force.
TEST(SimpsonPreintegration, LinearForce) {
  const auto params = PreintegrationParams::MakeSharedD();
  const Matrix3 forces{{0.0, 1.0, 2.0}, {1.0, 1.0, 1.0}, {0.0, 0.0, 0.0}};
  const Matrix3 rates = Matrix3::Zero();
  const SimpsonPreintegration pim(params, forces, rates, 0.5);
  DOUBLES_EQUAL(1.0, pim.deltaTij(), 1e-12);
  EXPECT(assert_equal(Vector3{1, 1, 0}, pim.deltaVij(), 1e-12));
  EXPECT(assert_equal(Vector3{1.0 / 3.0, 0.5, 0}, pim.deltaPij(), 1e-12));
  const GalileanImuFactor2 factor(1, 2, 3, pim);
  EXPECT(assert_equal(pim.deltaPij(),
                      factor.preintegratedMeasurements().deltaPij()));
}

// Rz(phi) Rx(tilt) Rz(-phi) returns to its initial orientation after 12 cycles.
// The specific force is vertical in the fixed frame, with sinusoidal magnitude.
TEST(SimpsonPreintegration, ConingAndSculling) {
  constexpr int rate = 1000;
  constexpr double tilt = 0.035;
  const double speed = 24.0 * std::acos(-1.0);
  Matrix forces(3, rate + 1), rates(3, rate + 1);
  for (int i = 0; i <= rate; ++i) {
    const double phase = speed * i / rate;
    const Vector3 vertical{-std::sin(tilt) * std::sin(phase),
                           std::sin(tilt) * std::cos(phase), std::cos(tilt)};
    forces.col(i) = (9.81 + 3.0 * std::sin(phase)) * vertical;
    rates.col(i) = speed * (vertical - Vector3::UnitZ());
  }
  const auto params = PreintegrationParams::MakeSharedD();
  const SimpsonPreintegration pim(params, forces, rates, 1.0 / rate);
  const Vector3 initialVertical{0, std::sin(tilt), std::cos(tilt)};
  const Vector3 velocity = 9.81 * initialVertical;
  const Vector3 position = (9.81 / 2.0 + 3.0 / speed) * initialVertical;
  EXPECT(assert_equal(Rot3(), pim.deltaRij(), 1e-6));
  EXPECT(assert_equal(velocity, pim.deltaVij(), 1e-6));
  EXPECT(assert_equal(position, pim.deltaPij(), 1e-6));
  const AHRSFactor factor(1, 2, 3, pim.ahrs());
  EXPECT(factor.evaluateError(Rot3(), Rot3(), Vector3::Zero()).norm() < 1e-6);
}

// A component alternating at the Nyquist frequency must not accumulate
// a spurious rotation proportional to the length of the recording.
TEST(SimpsonPreintegration, AlternatingSamples) {
  const auto params = PreintegrationParams::MakeSharedD();
  for (int count : {100, 101}) {
    const Matrix forces = Matrix::Zero(3, count);
    Matrix rates = Matrix::Zero(3, count);
    for (int i = 0; i < count; ++i) rates(0, i) = (i % 2 == 0) ? 1 : -1;
    const SimpsonPreintegration pim(params, forces, rates, 0.001);
    EXPECT(Rot3::Logmap(pim.deltaRij()).norm() < 0.001);
  }
}

// Differentiate every unique sample, including the shared center endpoint,
// in the final right-local chart with a translated and rotated sensor.
TEST(SimpsonPreintegration, CovarianceAndBias) {
  const auto params = PreintegrationParams::MakeSharedU();
  params->body_P_sensor = Pose3(Rot3::Pitch(0.3), Point3{0.2, 0.1, -0.3});
  params->integrationCovariance.setZero();
  params->accelerometerCovariance = Vector3{0.2, 0.3, 0.4}.asDiagonal();
  params->gyroscopeCovariance = Vector3{0.05, 0.02, 0.03}.asDiagonal();
  const Matrix forces{{1, 2, 3, 4, 5}, {1, -1, 2, 3, 0}, {9, 8, 7, 9, 8}};
  const Matrix rates{{1, 0, 2, -1, 1}, {0, 0, 1, 2, 0}, {1, 1, 1, 2, 2}};
  const imuBias::ConstantBias bias(Vector3{0.1, 0.2, 0.1},
                                   Vector3{0.01, 0, 0.03});
  constexpr double dt = 0.04;
  const SimpsonPreintegration pim(params, forces, rates, dt, bias);
  Matrix96 actual;
  pim.biasCorrectedDelta(bias, actual);
  const auto reintegrate = [&](const imuBias::ConstantBias& value) {
    return SimpsonPreintegration(params, forces, rates, dt, value)
        .preintegrated();
  };
  const Matrix96 expected =
      numericalDerivative11<Vector9, imuBias::ConstantBias>(reintegrate, bias);
  EXPECT(assert_equal(expected, actual, 1e-8));

  const auto rotation = [&](const Vector3& gyroBias) {
    return SimpsonPreintegration(
               params, forces, rates, dt,
               imuBias::ConstantBias(bias.accelerometer(), gyroBias))
        .deltaRij();
  };
  const auto ahrs = pim.ahrs();
  const Matrix3 gyroDerivative =
      numericalDerivative11<Rot3, Vector3>(rotation, bias.gyroscope());
  EXPECT(assert_equal(gyroDerivative, ahrs.delRdelBiasOmega(), 1e-8));

  Matrix6 noise = Matrix6::Zero();
  noise.topLeftCorner<3, 3>() = params->accelerometerCovariance / dt;
  noise.bottomRightCorner<3, 3>() = params->gyroscopeCovariance / dt;
  Matrix9 covariance = Matrix9::Zero();
  for (Eigen::Index i = 0; i < forces.cols(); ++i) {
    const auto perturb = [&](const Vector6& delta) {
      Matrix acc = forces, omega = rates;
      acc.col(i) += delta.head<3>();
      omega.col(i) += delta.tail<3>();
      return SimpsonPreintegration(params, acc, omega, dt, bias).deltaXij();
    };
    const Matrix96 jacobian =
        numericalDerivative11<NavState, Vector6>(perturb, Vector6::Zero());
    covariance += jacobian * noise * jacobian.transpose();
  }
  EXPECT(assert_equal(covariance, pim.preintMeasCov(), 1e-9));
  const Matrix3 angular = covariance.topLeftCorner<3, 3>();
  EXPECT(assert_equal(angular, ahrs.preintMeasCov(), 1e-9));
}

// Reject missing parameters, incomplete panels and invalid data.
TEST(SimpsonPreintegration, InvalidInput) {
  const auto params = PreintegrationParams::MakeSharedD();
  const Matrix3 data = Matrix3::Zero();
  const Matrix shortBatch = Matrix::Zero(3, 2);
  CHECK_EXCEPTION(SimpsonPreintegration(nullptr, data, data, 1),
                  std::invalid_argument);
  CHECK_EXCEPTION(SimpsonPreintegration(params, shortBatch, shortBatch, 1),
                  std::invalid_argument);
  CHECK_EXCEPTION(SimpsonPreintegration(params, data, shortBatch, 1),
                  std::invalid_argument);
  CHECK_EXCEPTION(SimpsonPreintegration(params, data, data, 0),
                  std::invalid_argument);
  Matrix3 invalid = data;
  invalid(0, 1) = std::numeric_limits<double>::quiet_NaN();
  CHECK_EXCEPTION(SimpsonPreintegration(params, invalid, data, 1),
                  std::invalid_argument);
}

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
