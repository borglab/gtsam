/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testManifoldPreintegration.cpp
 * @brief   Unit test for the ManifoldPreintegration
 * @author  Luca Carlone
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/VectorConstants.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/navigation/LieGroupPreintegration.h>
#include <gtsam/navigation/ManifoldPreintegration.h>
#include <gtsam/nonlinear/ExpressionFactor.h>
#include <gtsam/nonlinear/expressionTesting.h>
#include <gtsam/nonlinear/expressions.h>

#include "imuFactorTesting.h"

using namespace std::placeholders;

/* ************************************************************************* */
TEST(ManifoldPreintegration, BiasCorrectionJacobians) {
  testing::SomeMeasurements measurements;

  auto deltaRij = [&](const Vector3& a, const Vector3& w) {
        ManifoldPreintegration pim(testing::Params(), Bias(a, w));
        testing::integrateMeasurements(measurements, &pim);
        return pim.deltaRij();
      };

  auto deltaPij = [&](const Vector3& a, const Vector3& w) {
        ManifoldPreintegration pim(testing::Params(), Bias(a, w));
        testing::integrateMeasurements(measurements, &pim);
        return pim.deltaPij();
      };

  auto deltaVij = [&](const Vector3& a, const Vector3& w) {
        ManifoldPreintegration pim(testing::Params(), Bias(a, w));
        testing::integrateMeasurements(measurements, &pim);
        return pim.deltaVij();
      };

  // Actual pre-integrated values
  ManifoldPreintegration pim(testing::Params());
  testing::integrateMeasurements(measurements, &pim);

  EXPECT(assert_equal(pim.biasCorrectedDelta(pim.biasHat()),
                      pim.preintegrated()));

  EXPECT(
      assert_equal(numericalDerivative21(deltaRij, kZero, kZero),
          Matrix3(Z_3x3)));
  EXPECT(
      assert_equal(numericalDerivative22(deltaRij, kZero, kZero),
          pim.delRdelBiasOmega(), 1e-3));

  EXPECT(
      assert_equal(numericalDerivative21(deltaPij, kZero, kZero),
          pim.delPdelBiasAcc()));
  EXPECT(
      assert_equal(numericalDerivative22(deltaPij, kZero, kZero),
          pim.delPdelBiasOmega(), 1e-3));

  EXPECT(
      assert_equal(numericalDerivative21(deltaVij, kZero, kZero),
          pim.delVdelBiasAcc()));
  EXPECT(
      assert_equal(numericalDerivative22(deltaVij, kZero, kZero),
          pim.delVdelBiasOmega(), 1e-3));
}

/* ************************************************************************* */
// Perturb the sensor-frame bias before integration, not the correction itself.
template <class PIM>
bool sensorPoseBiasJacobianMatchesReintegration() {
  const testing::SomeMeasurements measurements;
  const Bias biasHat(Vector3(0.02, -0.01, 0.03), Vector3(0.01, 0.02, -0.01));
  auto params = testing::Params();
  params->body_P_sensor =
      Pose3(Rot3::RzRyRx(0.3, -0.2, 0.4), Vector3(0.25, -0.1, 0.15));
  PIM nominal(params, biasHat);
  testing::integrateMeasurements(measurements, &nominal);
  Matrix96 actual;
  nominal.biasCorrectedDelta(biasHat, actual);

  auto reintegrate = [&](const Bias& bias) {
    PIM pim(params, bias);
    testing::integrateMeasurements(measurements, &pim);
    Vector9 delta;
    delta << Rot3::Logmap(pim.deltaRij()), pim.deltaPij(), pim.deltaVij();
    return delta;
  };
  const Matrix96 expected =
      numericalDerivative11<Vector9, Bias>(reintegrate, biasHat);
  return assert_equal(expected, actual, 1e-7);
}

// Bias Jacobians of a rotated, offset IMU match numerical reintegration.
TEST(ManifoldPreintegration, SensorPoseBiasJacobianMatchesReintegration) {
  EXPECT(sensorPoseBiasJacobianMatchesReintegration<ManifoldPreintegration>());
  EXPECT(sensorPoseBiasJacobianMatchesReintegration<LieGroupPreintegration>());
}

/* ************************************************************************* */
TEST(ManifoldPreintegration, CompareWithPreintegratedRotation) {
  // Create a PreintegratedRotation object
  auto p = std::make_shared<PreintegratedRotationParams>();
  PreintegratedRotation pim(p);

  // Integrate a single measurement
  const double omega = 0.1;
  const Vector3 trueOmega(omega, 0, 0);
  const Vector3 biasOmega(1, 2, 3); 
  const Vector3 measuredOmega = trueOmega + biasOmega;
  const double deltaT = 0.5;

  // Check the accumulated rotation.
  Rot3 expected = Rot3::Roll(omega * deltaT);
  const Vector biasOmegaHat = biasOmega;
  pim.integrateGyroMeasurement(measuredOmega, biasOmegaHat, deltaT);
  EXPECT(assert_equal(expected, pim.deltaRij(), 1e-9));

  // Now do the same for a ManifoldPreintegration object
  imuBias::ConstantBias biasHat {Z_3x1, biasOmega};
  ManifoldPreintegration manifoldPim(testing::Params(), biasHat);
  manifoldPim.integrateMeasurement(Z_3x1, measuredOmega, deltaT);
  EXPECT(assert_equal(expected, manifoldPim.deltaRij(), 1e-9));

  // Check their internal Jacobians are the same:
  EXPECT(assert_equal(pim.delRdelBiasOmega(), manifoldPim.delRdelBiasOmega()));

  // Let's check the derivatives a delta away from the bias hat
  const double delta = 0.05;
  const Vector3 biasOmegaIncr(delta, 0, 0);
  imuBias::ConstantBias bias_i {Z_3x1, biasOmegaHat + biasOmegaIncr};

  // Check PreintegratedRotation::biascorrectedDeltaRij.
  // Note that biascorrectedDeltaRij expects the biasHat to be subtracted already
  Matrix3 H;
  Rot3 corrected = pim.biascorrectedDeltaRij(biasOmegaIncr, H);
  EQUALITY(Vector3(-deltaT * delta, 0, 0), expected.logmap(corrected));
  const Rot3 expected2 = Rot3::Roll((omega - delta) * deltaT);
  EXPECT(assert_equal(expected2, corrected, 1e-9));

  // Check ManifoldPreintegration::biasCorrectedDelta.
  // Note that, confusingly, biasCorrectedDelta will subtract biasHat inside 
  Matrix96 H2;
  Vector9 biasCorrected = manifoldPim.biasCorrectedDelta(bias_i, H2);
  Vector9 expected3;
  expected3 << Rot3::Logmap(expected2), Z_3x1, Z_3x1;
  EXPECT(assert_equal(expected3, biasCorrected, 1e-9));
  
  // Check that this one is sane:
  auto g = [&](const Vector3& b) {
    return manifoldPim.biasCorrectedDelta({Z_3x1, b}, {});
  };
  EXPECT(assert_equal<Matrix>(numericalDerivative11<Vector9, Vector3>(g, bias_i.gyroscope()),
                              H2.rightCols<3>()));                      
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
