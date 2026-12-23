/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testPseudorangeFactor.cpp
 * @brief   Unit test for PseudorangeFactor
 * @author  Sammy Guo
 * @date   January 18, 2026
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/navigation/tests/gnssTestHelpers.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <cmath>
#include <limits>

using namespace gtsam;
using namespace gtsam::gnss_test;

// *************************************************************************
TEST(TestPseudorangeFactor, Constructor) {
  PseudorangeFactor factor(0, 1);
  factor.add({Point3::Zero(), 0.0}, 0.0, 1.0);

  Values values;
  values.insert(0, Point3(0.0, 0.0, 0.0));
  values.insert(1, 0.0);
  std::vector<Matrix> H(2);
  const double error = factor.unwhitenedError(values, H)[0];
  EXPECT_DOUBLES_EQUAL(0.0, error, 1e-9);

  // Derivatives are technically undefined if the receiver and satellite
  // positions are the same (hopefully that's never the case in reality). But
  // for all intents and purposes, zero-valued derivatives can substitute for
  // undefined gradient at that singularity. So make sure this corner-case does
  // not numerically explode:
  EXPECT(!H[0].array().isNaN().any());
  EXPECT(!H[1].array().isNaN().any());
  EXPECT_DOUBLES_EQUAL(H[0].norm(), 0.0, 1e-9);
  // Clock bias derivative should always be speed-of-light in vacuum:
  EXPECT_DOUBLES_EQUAL(H[1](0, 0), kCLight, 1e-9);
}

// *************************************************************************
TEST(TestPseudorangeFactor, Jacobians1) {
  // Synthetic example with exact error/derivatives:
  PseudorangeFactor factor(0, 1);
  factor.add({Vector3(0.0, 0.0, 3.0), 0.0}, 4.0);
  Values zeroValues;
  zeroValues.insert(0, Point3(0.0, 0.0, 0.0));
  zeroValues.insert(1, 0.0);
  EXPECT_DOUBLES_EQUAL(-1.0, factor.unwhitenedError(zeroValues)[0], 1e-6);

  Values values;
  values.insert(0, Point3(1.0, 2.0, 3.0));
  values.insert(1, 0.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestPseudorangeFactor, Jacobians2) {
  // Realistic values borrowed from `SinglePointPositioningExample.ipynb`:
  PseudorangeFactor factor(0, 1);
  factor.add({sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);

  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, sample::kReceiverClock);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
// Undifferenced PPP pseudorange factor: residual matches the model and all four
// Jacobians (position, clock, ZTD, slant-iono) are correct.
TEST(TestUndifferencedPseudorangeFactor, Model) {
  const double m_w = 3.2;     // tropo wet mapping at the predicted elevation
  const double mu_f = 1.55;   // first-order iono coefficient (e.g. L2)
  UndifferencedPseudorangeFactor factor(0, 1, 2);
  factor.add(3,
             gnss::AtmosphericPseudorange({sample::kSatPos, sample::kSatClkBias},
                                          m_w, mu_f),
             sample::kPseudorange);

  const double ztd = 0.12;    // zenith wet delay [m]
  const double iono = 4.7;    // slant iono [m]
  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, sample::kReceiverClock);
  values.insert(2, ztd);
  values.insert(3, iono);
  const double error = factor.unwhitenedError(values)[0];

  const double range =
      gnss::geometricRange(sample::kSatPos, sample::kReceiverPos);
  const double expected =
      range + kCLight * (sample::kReceiverClock - sample::kSatClkBias) +
      m_w * ztd + mu_f * iono - sample::kPseudorange;
  EXPECT_DOUBLES_EQUAL(expected, error, 1e-6);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
// Undifferenced PPP pseudorange factor with lever arm: all five Jacobians
// (pose, clock, ZTD, slant-iono) are correct.
TEST(TestUndifferencedPseudorangeFactorArm, Jacobians) {
  const Point3 leverArm(0.31, 0.0, 0.55);
  const double m_w = 2.8, mu_f = 1.0;
  UndifferencedPseudorangeFactorArm factor(0, 1, 2, gnss::LeverArm(leverArm));
  factor.add(3,
             gnss::AtmosphericPseudorange({sample::kSatPos, sample::kSatClkBias},
                                          m_w, mu_f),
             sample::kPseudorange);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, -0.2, 0.3), sample::kReceiverPos));
  values.insert(1, sample::kReceiverClock);
  values.insert(2, 0.1);
  values.insert(3, 3.5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
// The residual differs from the Euclidean prediction by the Sagnac term
// included in gnss::geometricRange.
TEST(TestPseudorangeFactor, SagnacCorrection) {
  PseudorangeFactor factor(0, 1);
  factor.add({sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);
  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, sample::kReceiverClock);
  const double error = factor.unwhitenedError(values)[0];

  // Reference residual built from the Sagnac-corrected range.
  const double range =
      gnss::geometricRange(sample::kSatPos, sample::kReceiverPos);
  const double expected =
      range + kCLight * (sample::kReceiverClock - sample::kSatClkBias) -
      sample::kPseudorange;
  EXPECT_DOUBLES_EQUAL(expected, error, 1e-6);

  // A plain-Euclidean model would give a measurably different residual.
  const double euclid = (sample::kReceiverPos - sample::kSatPos).norm();
  EXPECT(std::abs(range - euclid) > 1e-3);
}

// *************************************************************************
TEST(TestPseudorangeFactor, print) {
  // Just make sure `print()` doesn't throw errors
  // since there's no elegant way to check stdout.
  const auto factor = PseudorangeFactor();
  factor.print();
}

// *************************************************************************
TEST(TestPseudorangeFactor, equals) {
  const auto factor1 = PseudorangeFactor();
  PseudorangeFactor factor2(1, 2);
  factor2.add({Point3::Zero(), 0.0}, 0.0);
  PseudorangeFactor factor3(1, 2);
  factor3.add({Point3(1.0, 2.0, 3.0), 20.0}, 10.0);

  CHECK(factor1.equals(factor1));
  CHECK(factor2.equals(factor2));
  CHECK(!factor1.equals(factor2));
  CHECK(factor2.equals(factor3, 1e99));

  // Test print:
  factor2.print("factor2");
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactor, Constructor) {
  DifferentialPseudorangeFactor factor(0, 1);
  factor.add(2, {Point3::Zero(), 0.0}, 0.0, 1.0);

  Values values;
  values.insert(0, Point3(0.0, 0.0, 0.0));
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  std::vector<Matrix> H(3);
  const double error = factor.unwhitenedError(values, H)[0];
  EXPECT_DOUBLES_EQUAL(0.0, error, 1e-9);

  EXPECT(!H[0].array().isNaN().any());
  EXPECT(!H[1].array().isNaN().any());
  EXPECT(!H[2].array().isNaN().any());
  EXPECT_DOUBLES_EQUAL(H[0].norm(), 0.0, 1e-9);
  EXPECT_DOUBLES_EQUAL(H[1](0, 0), kCLight, 1e-9);
  // Correction derivative should be constant -1:
  EXPECT_DOUBLES_EQUAL(H[2](0, 0), -1.0, 1e-9);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
// *************************************************************************
// Preserve the 4.3 typed interface, partial Jacobians and scalar noise model.
TEST(TestDifferentialPseudorangeFactor, ScalarCompatibility) {
  const auto model = noiseModel::Isotropic::Sigma(1, 2.0);
  const Point3 satellite{0, 0, 10};
  const Point3 origin = Point3::Zero();
  const DifferentialPseudorangeFactor factor(1, 2, 3, 6, satellite, 0, model);
  const NoiseModelFactor& typed = factor;
  EXPECT(typed.noiseModel() == model);
  EXPECT(factor.keys() == KeyVector({1, 2, 3}));
  const DifferentialPseudorangeFactorArm arm(1, 2, 3, 6, satellite,
                                             gnss::LeverArm(origin), 0, model);
  Values values;
  values.insert(1, origin);
  values.insert(2, 0.0);
  values.insert(3, 2.0);
  Values poseValues;
  poseValues.insert(1, Pose3());
  poseValues.insert(2, 0.0);
  poseValues.insert(3, 2.0);
  std::vector<Matrix> H(3), Harm(3);
  const Vector residual = factor.unwhitenedError(values, H);
  EXPECT_DOUBLES_EQUAL(2, residual(0), 1e-9);
  EXPECT_DOUBLES_EQUAL(kCLight, H[1](0, 0), 1e-9);
  EXPECT(assert_equal(residual, arm.unwhitenedError(poseValues, Harm)));
  EXPECT_LONGS_EQUAL(6, Harm[0].cols());
  EXPECT_DOUBLES_EQUAL(1, typed.whitenedError(values)(0), 1e-9);
  const auto linear = factor.linearize(values);
  EXPECT(assert_equal(
      factor.NoiseModelFactor::linearize(values)->augmentedJacobian(),
      linear->augmentedJacobian()));
  const auto armLinear = arm.linearize(poseValues);
  EXPECT(assert_equal(
      arm.NoiseModelFactor::linearize(poseValues)->augmentedJacobian(),
      armLinear->augmentedJacobian()));
  const auto unit = typed.cloneWithNewNoiseModel(noiseModel::Unit::Create(1));
  EXPECT_DOUBLES_EQUAL(2, unit->error(values), 1e-9);
  const auto constraint = noiseModel::Constrained::All(1);
  DifferentialPseudorangeFactor hard(1, 2, 3, 6, satellite, 0, constraint);
  EXPECT(hard.noiseModel() == constraint);
  EXPECT(hard.linearize(values) != nullptr);
  CHECK_EXCEPTION(hard.add(4, {satellite, 0}, 7), std::invalid_argument);
  EXPECT_LONGS_EQUAL(1, hard.dim());
}

// Appending preserves the scalar row and carries its robust loss to the batch.
TEST(TestDifferentialPseudorangeFactor, AppendRobustScalar) {
  const Point3 satellite(0, 0, 10);
  const auto huber = noiseModel::mEstimator::Huber::Create(0.5);
  const auto model =
      noiseModel::Robust::Create(huber, noiseModel::Isotropic::Sigma(1, 2));
  DifferentialPseudorangeFactor factor(1, 2, 3, 6, satellite, 0, model);
  CHECK_EXCEPTION(factor.add(2, {satellite, 0}, 7), std::invalid_argument);
  EXPECT(factor.noiseModel() == model);
  EXPECT_LONGS_EQUAL(1, factor.dim());
  factor.add(4, {satellite, 0}, 7, 3);
  EXPECT_DOUBLES_EQUAL(2.0, factor.epoch().sigma(0), 1e-12);
  EXPECT(factor.robust() == huber);
  Values values;
  values.insert(1, Point3::Zero().eval());
  values.insert(2, 0.0);
  values.insert(3, 2.0);
  values.insert(4, 0.0);
  EXPECT_DOUBLES_EQUAL(0.75, factor.error(values), 1e-12);
}
#endif

// A repeated correction key shares one column across the corresponding rows.
TEST(TestDifferentialPseudorangeFactor, BatchedJacobians) {
  const Point3 satellite{0, 0, 10};
  DifferentialPseudorangeFactor factor(1, 2);
  factor.add(3, {satellite, 0}, 6, 2);
  factor.add(4, {satellite, 0}, 7, 3);
  factor.add(3, {satellite, 0}, 8, 1);
  Values values;
  values.insert(1, Point3(0, 0, 0));
  values.insert(2, 0.0);
  values.insert(3, 2.0);
  values.insert(4, 0.0);
  std::vector<Matrix> jacobians;
  EXPECT(assert_equal(Vector(Vector3{2, 3, 0}),
                      factor.unwhitenedError(values, jacobians)));
  EXPECT_LONGS_EQUAL(4, jacobians.size());
  EXPECT(assert_equal(Matrix(Vector3{-1, 0, -1}), jacobians.at(2)));
  EXPECT(assert_equal(Matrix(Vector3{0, -1, 0}), jacobians.at(3)));
  EXPECT_DOUBLES_EQUAL(1.0, factor.error(values), 1e-9);
  EXPECT_LONGS_EQUAL(4, factor.linearize(values)->size());
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
  const auto huber = noiseModel::mEstimator::Huber::Create(0.5);
  DifferentialPseudorangeFactor robust(1, 2, huber);
  const auto& epoch = factor.epoch();
  robust.add(3, epoch.model(0), epoch.measured(0), epoch.sigma(0));
  robust.add(4, epoch.model(1), epoch.measured(1), epoch.sigma(1));
  robust.add(3, epoch.model(2), epoch.measured(2), epoch.sigma(2));
  EXPECT_DOUBLES_EQUAL(0.75, robust.error(values), 1e-9);
  EXPECT_LONGS_EQUAL(4, robust.linearize(values)->size());
}

// Check zero and nonzero corrections and the analytical Jacobians.
TEST(TestDifferentialPseudorangeFactor, Jacobians) {
  DifferentialPseudorangeFactor factor(0, 1);
  factor.add(2, {Vector3(0.0, 0.0, 3.0), 0.0}, 4.0);

  // Zero differential correction case:
  {
    Values values;
    values.insert(0, Point3(0.0, 0.0, 0.0));
    values.insert(1, 0.0);
    values.insert(2, 0.0);
    EXPECT_DOUBLES_EQUAL(-1.0, factor.unwhitenedError(values)[0], 1e-6);
  }

  // Nontrivial differential correction:
  {
    Values values;
    values.insert(0, Point3(0.0, 0.0, 0.0));
    values.insert(1, 0.0);
    values.insert(2, 123.0);
    EXPECT_DOUBLES_EQUAL(-124.0, factor.unwhitenedError(values)[0], 1e-6);
  }

  Values values;
  values.insert(0, Vector3(1.0, 2.0, 3.0));
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactor, print) {
  const auto factor = DifferentialPseudorangeFactor();
  factor.print();
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactor, equals) {
  const auto factor1 = DifferentialPseudorangeFactor();
  DifferentialPseudorangeFactor factor2(1, 2);
  factor2.add(3, {Point3::Zero(), 0.0}, 0.0);
  DifferentialPseudorangeFactor factorCorr(1, 2);
  factorCorr.add(7, {Point3::Zero(), 0.0}, 0.0);
  DifferentialPseudorangeFactor factor3(1, 2);
  factor3.add(3, {Point3(1.0, 2.0, 3.0), 20.0}, 10.0);

  CHECK(factor1.equals(factor1));
  CHECK(factor2.equals(factor2));
  CHECK(!factor1.equals(factor2));
  CHECK(factor2.equals(factor3, 1e99));
  CHECK(!factor2.equals(factorCorr));

  factor2.print("factor2");
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, Constructor) {
  const Point3 leverArm(0.1, 0.2, 0.3);
  PseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add({Point3::Zero(), 0.0}, 0.0, 1.0);

  Values values;
  values.insert(0, Pose3::Identity());
  values.insert(1, 0.0);
  std::vector<Matrix> H(2);
  const double error = factor.unwhitenedError(values, H)[0];

  // With identity pose and zero satellite position, the antenna is at the
  // lever arm position, so range = ||leverArm|| = sqrt(0.01+0.04+0.09)
  EXPECT_DOUBLES_EQUAL(leverArm.norm(), error, 1e-9);

  EXPECT(!H[0].array().isNaN().any());
  EXPECT(!H[1].array().isNaN().any());
  EXPECT_DOUBLES_EQUAL(H[1](0, 0), kCLight, 1e-9);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, Jacobians1) {
  const Point3 leverArm(0.5, -0.3, 1.0);
  PseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add({Vector3(0.0, 0.0, 3.0), 0.0}, 4.0);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1.0, 2.0, 3.0)));
  values.insert(1, 0.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, Jacobians2) {
  const Point3 leverArm(0.1, 0.0, -0.5);
  PseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add({sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.05, -0.03, 0.1), sample::kReceiverPos));
  values.insert(1, sample::kReceiverClock);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, LeverArmZeroError) {
  // If the body position is set so that antenna_pos = body_pos + ecef_R_body * leverArm
  // gives the correct range, the error should be zero.
  // This mirrors the GPSFactorArm test pattern.
  const Point3 leverArm(0.5, -0.3, 1.0);
  const Rot3 ecef_R_body = Rot3::RzRyRx(0.15, -0.30, 0.45);
  const Point3 satPos(1000.0, 2000.0, 3000.0);

  const Point3 antennaPos(10.0, 20.0, 30.0);
  const Point3 bodyPos = antennaPos - ecef_R_body.matrix() * leverArm;
  const Pose3 ecef_T_body(ecef_R_body, bodyPos);

  const double trueRange = (antennaPos - satPos).norm();
  const double clockBias = 1e-7;
  const double satClkBias = 2e-8;
  const double pseudorange = trueRange + kCLight * (clockBias - satClkBias);

  PseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add({satPos, satClkBias}, pseudorange);

  Values values;
  values.insert(0, ecef_T_body);
  values.insert(1, clockBias);
  EXPECT_DOUBLES_EQUAL(0.0, factor.unwhitenedError(values)[0], 1e-6);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, ZeroLeverArm) {
  // With zero lever arm, PseudorangeFactorArm should produce the same error
  // as PseudorangeFactor at the same position:
  const Point3 satPos(100.0, 200.0, 300.0);
  const Point3 receiverPos(1.0, 2.0, 3.0);
  const double pseudorange = 350.0;
  const double clockBias = 1e-8;
  const double satClkBias = 1e-9;

  PseudorangeFactor factorPoint(0, 1);
  factorPoint.add({satPos, satClkBias}, pseudorange);
  PseudorangeFactorArm factorArm(0, 1, gnss::LeverArm(Point3::Zero()));
  factorArm.add({satPos, satClkBias}, pseudorange);

  Values valuesPoint, valuesArm;
  valuesPoint.insert(0, receiverPos);
  valuesPoint.insert(1, clockBias);
  valuesArm.insert(0, Pose3(Rot3::Identity(), receiverPos));
  valuesArm.insert(1, clockBias);
  const double errorPoint = factorPoint.unwhitenedError(valuesPoint)[0];
  const double errorArm = factorArm.unwhitenedError(valuesArm)[0];
  EXPECT_DOUBLES_EQUAL(errorPoint, errorArm, 1e-9);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, print) {
  const auto factor = PseudorangeFactorArm();
  factor.print();
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, equals) {
  const Point3 leverArm(0.1, 0.2, 0.3);
  const auto factor1 = PseudorangeFactorArm();
  PseudorangeFactorArm factor2(1, 2, gnss::LeverArm(leverArm));
  factor2.add({Point3::Zero(), 0.0}, 0.0);
  PseudorangeFactorArm factor3(1, 2, gnss::LeverArm(leverArm));
  factor3.add({Point3(1.0, 2.0, 3.0), 20.0}, 10.0);

  CHECK(factor1.equals(factor1));
  CHECK(factor2.equals(factor2));
  CHECK(!factor1.equals(factor2));
  CHECK(factor2.equals(factor3, 1e99));

  // Different lever arm should not be equal:
  PseudorangeFactorArm factor4(1, 2, gnss::LeverArm(Point3(9.0, 8.0, 7.0)));
  factor4.add({Point3::Zero(), 0.0}, 0.0);
  CHECK(!factor2.equals(factor4));

  factor2.print("factor2");
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, Constructor) {
  const Point3 leverArm(0.1, 0.2, 0.3);
  DifferentialPseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add(2, {Point3::Zero(), 0.0}, 0.0, 1.0);

  Values values;
  values.insert(0, Pose3::Identity());
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  std::vector<Matrix> H(3);
  const double error = factor.unwhitenedError(values, H)[0];

  EXPECT_DOUBLES_EQUAL(leverArm.norm(), error, 1e-9);
  EXPECT(!H[0].array().isNaN().any());
  EXPECT(!H[1].array().isNaN().any());
  EXPECT(!H[2].array().isNaN().any());
  EXPECT_DOUBLES_EQUAL(H[1](0, 0), kCLight, 1e-9);
  EXPECT_DOUBLES_EQUAL(H[2](0, 0), -1.0, 1e-9);
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, Jacobians1) {
  const Point3 leverArm(0.5, -0.3, 1.0);
  DifferentialPseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add(2, {Vector3(0.0, 0.0, 3.0), 0.0}, 4.0);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1.0, 2.0, 3.0)));
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, Jacobians2) {
  const Point3 leverArm(0.1, 0.0, -0.5);
  DifferentialPseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add(2, {sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.05, -0.03, 0.1), sample::kReceiverPos));
  values.insert(1, sample::kReceiverClock);
  values.insert(2, 10.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, LeverArmZeroError) {
  const Point3 leverArm(0.5, -0.3, 1.0);
  const Rot3 ecef_R_body = Rot3::RzRyRx(0.15, -0.30, 0.45);
  const Point3 satPos(1000.0, 2000.0, 3000.0);

  const Point3 antennaPos(10.0, 20.0, 30.0);
  const Point3 bodyPos = antennaPos - ecef_R_body.matrix() * leverArm;
  const Pose3 ecef_T_body(ecef_R_body, bodyPos);

  const double trueRange = (antennaPos - satPos).norm();
  const double clockBias = 1e-7;
  const double satClkBias = 2e-8;
  const double correction = 5.0;
  // pseudorange = trueRange + c*(clockBias - satClkBias) - correction
  // so that error = 0.
  const double pseudorange =
      trueRange + kCLight * (clockBias - satClkBias) - correction;

  DifferentialPseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add(2, {satPos, satClkBias}, pseudorange);

  Values values;
  values.insert(0, ecef_T_body);
  values.insert(1, clockBias);
  values.insert(2, correction);
  EXPECT_DOUBLES_EQUAL(0.0, factor.unwhitenedError(values)[0], 1e-6);
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, ZeroLeverArm) {
  const Point3 satPos(100.0, 200.0, 300.0);
  const Point3 receiverPos(1.0, 2.0, 3.0);
  const double pseudorange = 350.0;
  const double clockBias = 1e-8;
  const double satClkBias = 1e-9;
  const double correction = 5.0;

  DifferentialPseudorangeFactor factorPoint(0, 1);
  factorPoint.add(2, {satPos, satClkBias}, pseudorange);
  DifferentialPseudorangeFactorArm factorArm(0, 1,
                                             gnss::LeverArm(Point3::Zero()));
  factorArm.add(2, {satPos, satClkBias}, pseudorange);

  Values valuesPoint, valuesArm;
  valuesPoint.insert(0, receiverPos);
  valuesPoint.insert(1, clockBias);
  valuesPoint.insert(2, correction);
  valuesArm.insert(0, Pose3(Rot3::Identity(), receiverPos));
  valuesArm.insert(1, clockBias);
  valuesArm.insert(2, correction);
  const double errorPoint = factorPoint.unwhitenedError(valuesPoint)[0];
  const double errorArm = factorArm.unwhitenedError(valuesArm)[0];
  EXPECT_DOUBLES_EQUAL(errorPoint, errorArm, 1e-9);
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, print) {
  const auto factor = DifferentialPseudorangeFactorArm();
  factor.print();
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, equals) {
  const Point3 leverArm(0.1, 0.2, 0.3);
  const auto factor1 = DifferentialPseudorangeFactorArm();
  DifferentialPseudorangeFactorArm factor2(1, 2, gnss::LeverArm(leverArm));
  factor2.add(3, {Point3::Zero(), 0.0}, 0.0);
  DifferentialPseudorangeFactorArm factor3(1, 2, gnss::LeverArm(leverArm));
  factor3.add(3, {Point3(1.0, 2.0, 3.0), 20.0}, 10.0);

  CHECK(factor1.equals(factor1));
  CHECK(factor2.equals(factor2));
  CHECK(!factor1.equals(factor2));
  CHECK(factor2.equals(factor3, 1e99));

  DifferentialPseudorangeFactorArm factor4(
      1, 2, gnss::LeverArm(Point3(9.0, 8.0, 7.0)));
  factor4.add(3, {Point3::Zero(), 0.0}, 0.0);
  CHECK(!factor2.equals(factor4));

  factor2.print("factor2");
}

// *************************************************************************
// ecef_T_nav tests for PseudorangeFactorArm
// *************************************************************************
TEST(TestPseudorangeFactorArm, EcefTnavIdentity) {
  // With ecef_T_nav = identity, should produce the same result as without it.
  const Point3 leverArm(0.5, -0.3, 1.0);
  const Point3 satPos(0.0, 0.0, 3.0);
  const double pseudorange = 4.0;

  PseudorangeFactorArm factorEcef(0, 1, gnss::LeverArm(leverArm));
  factorEcef.add({satPos, 0.0}, pseudorange);
  PseudorangeFactorArm factorNav(0, 1,
                                 gnss::LeverArm(leverArm, Pose3::Identity()));
  factorNav.add({satPos, 0.0}, pseudorange);

  const Pose3 pose(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1.0, 2.0, 3.0));
  const double clockBias = 1e-8;

  Values values;
  values.insert(0, pose);
  values.insert(1, clockBias);
  const double errorEcef = factorEcef.unwhitenedError(values)[0];
  const double errorNav = factorNav.unwhitenedError(values)[0];
  EXPECT_DOUBLES_EQUAL(errorEcef, errorNav, 1e-9);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, EcefTnavIdentityJacobians) {
  const Point3 leverArm(0.5, -0.3, 1.0);
  PseudorangeFactorArm factor(0, 1,
                              gnss::LeverArm(leverArm, Pose3::Identity()));
  factor.add({Vector3(0.0, 0.0, 3.0), 0.0}, 4.0);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1.0, 2.0, 3.0)));
  values.insert(1, 0.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-5);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, EcefTnavENUJacobians) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Point3 leverArm(0.1, 0.0, -0.5);
  PseudorangeFactorArm factor(0, 1, gnss::LeverArm(leverArm, ecef_T_nav));
  factor.add({sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.05, -0.03, 0.1),
                         Point3(10.0, 20.0, 5.0)));
  values.insert(1, sample::kReceiverClock);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, EcefTnavConsistency) {
  // Verify: factor with ecef_T_nav and nav_T_body should give the same error
  // as factor without ecef_T_nav using ecef_T_body = ecef_T_nav * nav_T_body.
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 nav_T_body(Rot3::RzRyRx(0.05, -0.03, 0.1),
                          Point3(10.0, 20.0, 5.0));
  const Pose3 ecef_T_body = ecef_T_nav.compose(nav_T_body);

  const Point3 leverArm(0.1, 0.0, -0.5);

  PseudorangeFactorArm factorEcef(0, 1, gnss::LeverArm(leverArm));
  factorEcef.add({sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);
  PseudorangeFactorArm factorNav(0, 1, gnss::LeverArm(leverArm, ecef_T_nav));
  factorNav.add({sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);

  Values valuesEcef, valuesNav;
  valuesEcef.insert(0, ecef_T_body);
  valuesEcef.insert(1, sample::kReceiverClock);
  valuesNav.insert(0, nav_T_body);
  valuesNav.insert(1, sample::kReceiverClock);
  const double errorEcef = factorEcef.unwhitenedError(valuesEcef)[0];
  const double errorNav = factorNav.unwhitenedError(valuesNav)[0];
  EXPECT_DOUBLES_EQUAL(errorEcef, errorNav, 1e-6);
}

// *************************************************************************
TEST(TestPseudorangeFactorArm, EcefTnavEquals) {
  const Point3 leverArm(0.1, 0.2, 0.3);
  const Pose3 ecef_T_nav = tokyo::ecefTnav();

  PseudorangeFactorArm factor1(1, 2, gnss::LeverArm(leverArm));
  factor1.add({Point3::Zero(), 0.0}, 0.0);
  PseudorangeFactorArm factor2(1, 2, gnss::LeverArm(leverArm, ecef_T_nav));
  factor2.add({Point3::Zero(), 0.0}, 0.0);

  CHECK(!factor1.equals(factor2));
  CHECK(factor2.equals(factor2));
}

// *************************************************************************
// ecef_T_nav tests for DifferentialPseudorangeFactorArm
// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, EcefTnavIdentity) {
  const Point3 leverArm(0.5, -0.3, 1.0);
  const Point3 satPos(0.0, 0.0, 3.0);
  const double pseudorange = 4.0;

  DifferentialPseudorangeFactorArm factorEcef(0, 1, gnss::LeverArm(leverArm));
  factorEcef.add(2, {satPos, 0.0}, pseudorange);
  DifferentialPseudorangeFactorArm factorNav(
      0, 1, gnss::LeverArm(leverArm, Pose3::Identity()));
  factorNav.add(2, {satPos, 0.0}, pseudorange);

  const Pose3 pose(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1.0, 2.0, 3.0));
  const double clockBias = 1e-8;
  const double correction = 5.0;

  Values values;
  values.insert(0, pose);
  values.insert(1, clockBias);
  values.insert(2, correction);
  const double errorEcef = factorEcef.unwhitenedError(values)[0];
  const double errorNav = factorNav.unwhitenedError(values)[0];
  EXPECT_DOUBLES_EQUAL(errorEcef, errorNav, 1e-9);
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, EcefTnavENUJacobians) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Point3 leverArm(0.1, 0.0, -0.5);

  DifferentialPseudorangeFactorArm factor(0, 1,
                                          gnss::LeverArm(leverArm, ecef_T_nav));
  factor.add(2, {sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);

  Values values;
  values.insert(0,
                Pose3(Rot3::RzRyRx(0.05, -0.03, 0.1), Point3(10.0, 20.0, 5.0)));
  values.insert(1, sample::kReceiverClock);
  values.insert(2, 10.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestDifferentialPseudorangeFactorArm, EcefTnavConsistency) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 nav_T_body(Rot3::RzRyRx(0.05, -0.03, 0.1),
                          Point3(10.0, 20.0, 5.0));
  const Pose3 ecef_T_body = ecef_T_nav.compose(nav_T_body);

  const Point3 leverArm(0.1, 0.0, -0.5);
  const double correction = 10.0;

  DifferentialPseudorangeFactorArm factorEcef(0, 1, gnss::LeverArm(leverArm));
  factorEcef.add(2, {sample::kSatPos, sample::kSatClkBias},
                 sample::kPseudorange);
  DifferentialPseudorangeFactorArm factorNav(
      0, 1, gnss::LeverArm(leverArm, ecef_T_nav));
  factorNav.add(2, {sample::kSatPos, sample::kSatClkBias},
                sample::kPseudorange);

  Values valuesEcef, valuesNav;
  valuesEcef.insert(0, ecef_T_body);
  valuesEcef.insert(1, sample::kReceiverClock);
  valuesEcef.insert(2, correction);
  valuesNav.insert(0, nav_T_body);
  valuesNav.insert(1, sample::kReceiverClock);
  valuesNav.insert(2, correction);
  const double errorEcef = factorEcef.unwhitenedError(valuesEcef)[0];
  const double errorNav = factorNav.unwhitenedError(valuesNav)[0];
  EXPECT_DOUBLES_EQUAL(errorEcef, errorNav, 1e-6);
}

// *************************************************************************
// DoubleDifferencePseudorangeFactor tests
// *************************************************************************

TEST(TestDoubleDifferencePseudorangeFactor, ZeroError) {
  const double rRovRef = gnss::geometricRange(dd::kSatRefRov, dd::kTruePos);
  const double rRovTarget =
      gnss::geometricRange(dd::kSatTargetRov, dd::kTruePos);
  const double rBaseRef = gnss::geometricRange(dd::kSatRefBase, dd::kBasePos);
  const double rBaseTarget =
      gnss::geometricRange(dd::kSatTargetBase, dd::kBasePos);

  const double ddModel = (rRovRef - rBaseRef) - (rRovTarget - rBaseTarget);
  // Set DD obs = DD model so error = 0.
  const double prRovRef = ddModel / 2.0 + 1000.0;
  const double prBaseRef = -ddModel / 2.0 + 1000.0;
  const double prRovTarget = 500.0;
  const double prBaseTarget = 500.0;

  DoubleDifferencePseudorangeFactor factor(0);
  factor.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
             prRovRef - prBaseRef);
  factor.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
             prRovTarget - prBaseTarget);

  Values values;
  values.insert(0, dd::kTruePos);
  EXPECT_DOUBLES_EQUAL(0.0, factor.unwhitenedError(values)[0], 1e-4);
}

// *************************************************************************
TEST(TestDoubleDifferencePseudorangeFactor, Jacobians) {
  DoubleDifferencePseudorangeFactor factor(0);
  factor.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
             25000000.0 - 24999500.0);
  factor.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
             22000000.0 - 21999800.0);

  Values values;
  values.insert(0, dd::kTruePos);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestDoubleDifferencePseudorangeFactor, equals) {
  DoubleDifferencePseudorangeFactor f1(0);
  f1.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 1.0);
  f1.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 1.0);
  DoubleDifferencePseudorangeFactor f2(0);
  f2.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 1.0);
  f2.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 1.0);
  DoubleDifferencePseudorangeFactor f3(0);
  f3.add({Point3(0, 0, 0), dd::kSatRefBase, dd::kSatRefRov}, 1.0);
  f3.add({Point3(0, 0, 0), dd::kSatTargetBase, dd::kSatTargetRov}, 1.0);

  CHECK(f1.equals(f2));
  CHECK(!f1.equals(f3));
}

// *************************************************************************
TEST(TestDoubleDifferencePseudorangeFactor, print) {
  DoubleDifferencePseudorangeFactor factor(0);
  factor.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 1.0);
  factor.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 1.0);
  factor.print("test ");
}

// *************************************************************************
// DoubleDifferencePseudorangeFactorArm tests
// *************************************************************************
TEST(TestDoubleDifferencePseudorangeFactorArm, Jacobians) {
  const Point3 leverArm(0.1, 0.0, -0.5);
  DoubleDifferencePseudorangeFactorArm factor(0, gnss::LeverArm(leverArm));
  factor.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
             25000000.0 - 24999500.0);
  factor.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
             22000000.0 - 21999800.0);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), dd::kTruePos));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestDoubleDifferencePseudorangeFactorArm, EcefTnavJacobians) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Point3 leverArm(0.1, 0.0, -0.5);
  DoubleDifferencePseudorangeFactorArm factor(
      0, gnss::LeverArm(leverArm, ecef_T_nav));
  factor.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
             25000000.0 - 24999500.0);
  factor.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
             22000000.0 - 21999800.0);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.05, -0.03, 0.1),
                         Point3(10.0, 20.0, 5.0)));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestDoubleDifferencePseudorangeFactorArm, ZeroLeverArm) {
  DoubleDifferencePseudorangeFactor factorPt(0);
  factorPt.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
               25000000.0 - 24999500.0);
  factorPt.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
               22000000.0 - 21999800.0);
  DoubleDifferencePseudorangeFactorArm factorArm(
      0, gnss::LeverArm(Point3::Zero()));
  factorArm.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                25000000.0 - 24999500.0);
  factorArm.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
                22000000.0 - 21999800.0);

  Values valuesPt, valuesArm;
  valuesPt.insert(0, dd::kTruePos);
  valuesArm.insert(0, Pose3(Rot3::Identity(), dd::kTruePos));
  const double errorPt = factorPt.unwhitenedError(valuesPt)[0];
  const double errorArm = factorArm.unwhitenedError(valuesArm)[0];
  EXPECT_DOUBLES_EQUAL(errorPt, errorArm, 1e-9);
}

// *************************************************************************
TEST(TestDoubleDifferencePseudorangeFactorArm, EcefTnavConsistency) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 nav_T_body(Rot3::RzRyRx(0.05, -0.03, 0.1),
                          Point3(10.0, 20.0, 5.0));
  const Pose3 ecef_T_body = ecef_T_nav.compose(nav_T_body);
  const Point3 leverArm(0.1, 0.0, -0.5);

  DoubleDifferencePseudorangeFactorArm factorEcef(0, gnss::LeverArm(leverArm));
  factorEcef.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                 25000000.0 - 24999500.0);
  factorEcef.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
                 22000000.0 - 21999800.0);
  DoubleDifferencePseudorangeFactorArm factorNav(
      0, gnss::LeverArm(leverArm, ecef_T_nav));
  factorNav.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                25000000.0 - 24999500.0);
  factorNav.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
                22000000.0 - 21999800.0);

  Values valuesEcef, valuesNav;
  valuesEcef.insert(0, ecef_T_body);
  valuesNav.insert(0, nav_T_body);
  const double errorEcef = factorEcef.unwhitenedError(valuesEcef)[0];
  const double errorNav = factorNav.unwhitenedError(valuesNav)[0];
  EXPECT_DOUBLES_EQUAL(errorEcef, errorNav, 1e-6);
}

// *************************************************************************
TEST(TestDoubleDifferencePseudorangeFactorArm, equals) {
  const Point3 leverArm(0.1, 0.0, -0.5);
  const Pose3 ecef_T_nav = tokyo::ecefTnav();

  DoubleDifferencePseudorangeFactorArm f1(0, gnss::LeverArm(leverArm));
  f1.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 1.0);
  f1.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 1.0);
  DoubleDifferencePseudorangeFactorArm f2(
      0, gnss::LeverArm(leverArm, ecef_T_nav));
  f2.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 1.0);
  f2.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 1.0);

  CHECK(!f1.equals(f2));
  CHECK(f1.equals(f1));
  CHECK(f2.equals(f2));
}

/* ************************************************************************* */
namespace batched_dd {

struct Row {
  gnss::DifferencedPseudorange model;
  double measured = 0.0;
  double sigma = 1.0;
};

struct Observations {
  Row reference;
  Row first;
  Row second;

  Observations()
      : reference{{dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 1, 0.5},
        first{{dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 1},
        second{
            {dd::kBasePos, Point3(2e7, 1e7, 1e7 + 50), Point3(2e7, 1e7, 1e7)},
            10, 2} {}
};

// Compare the full correlated cost and normal equations to a dense reference.
TEST(DoubleDifferencePseudorangeFactor, SharedReference) {
  const auto [reference, first, second] = Observations{};
  DoubleDifferencePseudorangeFactor factor(0);
  CHECK(factor.dim() == 0);
  factor.add(reference.model, reference.measured, reference.sigma);
  CHECK(factor.dim() == 0);
  Values values;
  values.insert(0, dd::kTruePos);
  std::vector<Matrix> empty(1);
  CHECK(factor.unwhitenedError(values, empty).size() == 0);
  CHECK(empty[0].rows() == 0 && empty[0].cols() == 3);
  factor.add(first.model, first.measured, first.sigma);
  factor.add(second.model, second.measured, second.sigma);
  CHECK(factor.size() == 1 && factor.dim() == 2);

  std::vector<Matrix> Hs(1);
  const Vector residual = factor.unwhitenedError(values, Hs);
  const Matrix& H = Hs[0];
  const Matrix2 covariance{{1.25, 0.25}, {0.25, 4.25}};
  const Matrix2 precision = covariance.inverse();
  EXPECT_DOUBLES_EQUAL(0.5 * residual.dot(precision * residual),
                       factor.error(values), 1e-9);
  const auto [A, b] = factor.linearize(values)->jacobian();
  EXPECT(assert_equal(Matrix(H.transpose() * precision * H),
                      Matrix(A.transpose() * A), 1e-10));
  EXPECT(assert_equal(Vector(-H.transpose() * precision * residual),
                      Vector(A.transpose() * b), 1e-10));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// Opposite residuals cancel the common noise even with a very weak reference.
TEST(DoubleDifferencePseudorangeFactor, WeakReference) {
  const Point3 satellite(0, 0, 10), origin(0, 0, 0);
  DoubleDifferencePseudorangeFactor factor(0);
  factor.add({origin, satellite, satellite}, 0, 1e9);
  factor.add({origin, satellite, satellite}, 1);
  factor.add({origin, satellite, satellite}, -1);
  Values values;
  values.insert(0, origin);
  EXPECT_DOUBLES_EQUAL(1.0, factor.error(values), 1e-12);
}

// Independent weights reproduce two separate single-target factors, including
// IRLS.
TEST(DoubleDifferencePseudorangeFactor, IndependentTargets) {
  auto [fixed, first, second] = Observations{};
  fixed.sigma = 0.0;
  const auto huber = noiseModel::mEstimator::Huber::Create(
      1.345, noiseModel::mEstimator::Base::Scalar);
  DoubleDifferencePseudorangeFactor batch(
      0, gnss::ClockElimination::DoubleDifference, huber);
  batch.add(fixed.model, fixed.measured, fixed.sigma);
  batch.add(first.model, first.measured, first.sigma);
  batch.add(second.model, second.measured, second.sigma);
  Values values;
  values.insert(0, dd::kTruePos);
  const auto [A, b] = batch.linearize(values)->jacobian();
  const Vector errors = batch.unwhitenedError(values);
  double cost = 0;
  int i = 0;
  for (const auto& target : {first, second}) {
    DoubleDifferencePseudorangeFactor scalar(
        0, gnss::ClockElimination::DoubleDifference, huber);
    scalar.add(fixed.model, fixed.measured, fixed.sigma);
    scalar.add(target.model, target.measured, target.sigma);
    const auto [Ai, bi] = scalar.linearize(values)->jacobian();
    EXPECT_DOUBLES_EQUAL(scalar.unwhitenedError(values)(0), errors(i), 1e-10);
    EXPECT(assert_equal(Ai, Matrix(A.row(i)), 1e-10));
    EXPECT_DOUBLES_EQUAL(bi(0), b(i), 1e-10);
    cost += scalar.error(values);
    ++i;
  }
  EXPECT_DOUBLES_EQUAL(cost, batch.error(values), 1e-10);
}

// Check both pose frames with a nonzero arm and distinct satellite epochs.
TEST(DoubleDifferencePseudorangeFactorArm, BatchedJacobians) {
  const auto [reference, first, second] = Observations{};
  const Point3 lever(0.1, 0.2, -0.5);
  const Pose3 local(Rot3::RzRyRx(0.05, -0.03, 0.1), Point3(10, 20, 5));
  const Pose3 nav = tokyo::ecefTnav();
  const Pose3 body = nav.compose(local);
  DoubleDifferencePseudorangeFactorArm ecefFactor(0, gnss::LeverArm(lever));
  ecefFactor.add(reference.model, reference.measured, reference.sigma);
  ecefFactor.add(first.model, first.measured, first.sigma);
  ecefFactor.add(second.model, second.measured, second.sigma);
  DoubleDifferencePseudorangeFactorArm localFactor(
      1, gnss::LeverArm(lever, nav));
  localFactor.add(reference.model, reference.measured, reference.sigma);
  localFactor.add(first.model, first.measured, first.sigma);
  localFactor.add(second.model, second.measured, second.sigma);
  Values values;
  values.insert(0, body);
  values.insert(1, local);
  CHECK(localFactor.dim() == 2 && localFactor.size() == 1);
  EXPECT(assert_equal(ecefFactor.unwhitenedError(values),
                      localFactor.unwhitenedError(values), 1e-8));
  EXPECT_CORRECT_FACTOR_JACOBIANS(ecefFactor, values, 1e-3, 1e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(localFactor, values, 1e-3, 1e-5);
}

// A default-constructed factor has no reference to extend.
TEST(DoubleDifferencePseudorangeFactor, MissingReference) {
  DoubleDifferencePseudorangeFactor factor;
  CHECK_EXCEPTION(factor.add(gnss::DifferencedPseudorange{}, 0.0),
                  std::logic_error);
  CHECK(factor.dim() == 0);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
// Rejecting a target must leave the scalar noise and observations unchanged.
TEST(DoubleDifferencePseudorangeFactor, RejectedScalarExtension) {
  const auto scalar = noiseModel::Isotropic::Sigma(1, 3.0);
  DoubleDifferencePseudorangeFactor factor(
      0, 1.0, 2.0, 3.0, 4.0, dd::kSatRefRov, dd::kSatTargetRov, dd::kSatRefBase,
      dd::kSatTargetBase, dd::kBasePos, scalar);
  Values values;
  values.insert(0, dd::kTruePos);
  const auto before = factor.unwhitenedError(values);
  Row second{{dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, -1, 2};
  auto invalid = second;
  invalid.sigma = 0.0;
  CHECK_EXCEPTION(factor.add(invalid.model, invalid.measured, invalid.sigma),
                  std::invalid_argument);
  CHECK(factor.noiseModel() == scalar);
  EXPECT(assert_equal(before, factor.unwhitenedError(values)));
  factor.add(second.model, second.measured, second.sigma);
  EXPECT(
      assert_equal(Vector2(3.0, second.sigma), factor.noiseModel()->sigmas()));
}
#endif

// Only the reference can have zero variance.
TEST(DoubleDifferencePseudorangeFactor, InvalidWeights) {
  auto [reference, first, invalid] = Observations{};
  DoubleDifferencePseudorangeFactor factor(0);
  CHECK_EXCEPTION(factor.add(reference.model, reference.measured, -1.0),
                  std::invalid_argument);
  factor.add(reference.model, reference.measured, reference.sigma);
  factor.add(first.model, first.measured, first.sigma);
  invalid.sigma = 0;
  CHECK_EXCEPTION(factor.add(invalid.model, invalid.measured, invalid.sigma),
                  std::invalid_argument);
  CHECK(factor.dim() == 1);
  invalid.sigma = std::numeric_limits<double>::quiet_NaN();
  CHECK_EXCEPTION(factor.add(invalid.model, invalid.measured, invalid.sigma),
                  std::invalid_argument);
}

}  // namespace batched_dd
/* ************************************************************************* */
namespace batched_pseudorange {

struct Row {
  gnss::Pseudorange model;
  double measured;
  double sigma = 1.0;
};

std::vector<Row> sampleMeasurements(const Point3& trueAntennaPos,
                                    double trueClockBias,
                                    double outlierOffset = 0.0) {
  const Point3 sats[6] = {
      Point3(-22000000.0, 12000000.0, 11000000.0),
      Point3(-15000000.0, 21000000.0, 8000000.0),
      Point3(-25000000.0, -6000000.0, 10000000.0),
      Point3(-11000000.0, 14000000.0, 20000000.0),
      Point3(-19000000.0, 2000000.0, 18000000.0),
      Point3(-13000000.0, 19000000.0, -5000000.0),
  };
  const double satClks[6] = {1.1e-4, -2.3e-4, 0.5e-4, -1.7e-4, 2.0e-4, -0.8e-4};
  const double sigmas[6] = {1.2, 1.8, 0.9, 2.4, 1.5, 2.0};
  const double noise[6] = {0.35, -0.42, 0.21, -0.60, 0.18, -0.25};

  std::vector<Row> measurements;
  measurements.reserve(6);
  for (int i = 0; i < 6; ++i) {
    const double range = gnss::geometricRange(sats[i], trueAntennaPos);
    double pr = range + kCLight * (trueClockBias - satClks[i]) + noise[i];
    if (i == 5) pr += outlierOffset;
    measurements.push_back({{sats[i], satClks[i]}, pr, sigmas[i]});
  }
  return measurements;
}

// Compare against the original one-dimensional noise model, including the
// sign convention for asymmetric scalar and block estimators.
TEST(TestPseudorangeFactor, AsymmetricNoiseMatchesNoiseModel) {
  using namespace noiseModel::mEstimator;
  const Point3 receiver = Point3::Zero();
  const Point3 satellite(0, 0, 10);
  Values values;
  values.insert(0, receiver);
  values.insert(1, 0.0);
  values.insert(2, 0.0);

  for (const auto scheme : {Base::Scalar, Base::Block}) {
    const auto tukey = AsymmetricTukey::Create(2.0, scheme);
    const auto model =
        noiseModel::Robust::Create(tukey, noiseModel::Unit::Create(1));
    PseudorangeFactor factor(0, 1, tukey);
    factor.add({satellite, 0.0}, 7.0);
    factor.add({satellite, 0.0}, 13.0);
    factor.add({satellite, 0.0}, 9.0);
    const Vector errors = factor.unwhitenedError(values);
    const Matrix actual = factor.linearize(values)->augmentedJacobian();
    double expected = 0;
    for (Eigen::Index i = 0; i < errors.size(); ++i) {
      expected += model->loss(Vector1(errors(i)));
      Matrix A = Matrix14{{0, 0, -1, gnss::C_LIGHT}};
      Vector b = Vector1(-errors(i));
      model->WhitenSystem(A, b);
      EXPECT(assert_equal(A, Matrix(actual.row(i).head<4>()), 1e-9));
      EXPECT_DOUBLES_EQUAL(b(0), actual(i, 4), 1e-12);
    }
    EXPECT_DOUBLES_EQUAL(expected, factor.error(values), 1e-12);

    // Exercise one-row differential factors with opposite residual signs.
    for (const double measured : {8.5, 11.5}) {
      DifferentialPseudorangeFactor scalar(0, 1, tukey);
      scalar.add(2, {satellite, 0.0}, measured, 0.8);
      EXPECT_DOUBLES_EQUAL(scalar.NoiseModelFactor::error(values),
                           scalar.error(values), 1e-12);
      const auto linear = scalar.linearize(values);
      EXPECT(assert_equal(
          scalar.NoiseModelFactor::linearize(values)->augmentedJacobian(),
          linear->augmentedJacobian()));
    }
  }
}

// Verifies a single batched PseudorangeFactor matches multiple single-row
// PseudorangeFactors on the same keys in error, Hessian, and optimization.
TEST(TestPseudorangeFactor, BatchedMatchesMultipleScalarFactors) {
  const Point3 truePos = sample::kReceiverPos;
  const double trueClk = 1.2e-5;
  const auto measurements = sampleMeasurements(truePos, trueClk);

  PseudorangeFactor batched(0, 1);
  NonlinearFactorGraph individualGraph;
  for (const auto& m : measurements) {
    batched.add(m.model, m.measured, m.sigma);
    PseudorangeFactor single(0, 1);
    single.add(m.model, m.measured, m.sigma);
    individualGraph.add(single);
  }
  EXPECT_LONGS_EQUAL(2, static_cast<long>(batched.size()));
  EXPECT_LONGS_EQUAL(6, static_cast<long>(batched.dim()));

  Values initial;
  initial.insert(0, Point3(truePos + Point3(15.0, -10.0, 8.0)));
  initial.insert(1, trueClk + 2.0e-7);

  EXPECT_DOUBLES_EQUAL(individualGraph.error(initial), batched.error(initial),
                       1e-10);

  NonlinearFactorGraph batchedGraph;
  batchedGraph.add(batched);
  const auto [H_indiv, g_indiv] = individualGraph.linearize(initial)->hessian();
  const auto [H_batch, g_batch] = batchedGraph.linearize(initial)->hessian();
  EXPECT(matricesRelativelyClose(H_indiv, H_batch));
  EXPECT(matricesRelativelyClose(g_indiv, g_batch));

  const Values solIndiv =
      LevenbergMarquardtOptimizer(individualGraph, initial).optimize();
  const Values solBatch =
      LevenbergMarquardtOptimizer(batchedGraph, initial).optimize();
  EXPECT(assert_equal(solIndiv.at<Point3>(0), solBatch.at<Point3>(0), 1e-6));
  EXPECT_DOUBLES_EQUAL(solIndiv.at<double>(1), solBatch.at<double>(1), 1e-12);
}

// Observations added to the factor are stored and evaluated consistently.
TEST(TestPseudorangeFactor, ObservationStorage) {
  const auto rows = sampleMeasurements(sample::kReceiverPos, 1.2e-5, 150.0);
  PseudorangeFactor factor(0, 1);
  for (const auto& row : rows)
    factor.add(row.model, row.measured, row.sigma);
  const auto& epoch = factor.epoch();
  EXPECT_LONGS_EQUAL(static_cast<long>(rows.size()),
                     static_cast<long>(epoch.size()));
  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, 1.2e-5);
  EXPECT_DOUBLES_EQUAL(
      epoch.model(0)(sample::kReceiverPos, 1.2e-5) - epoch.measured(0),
      factor.unwhitenedError(values)[0], 1e-9);
}

// Compare independent one-row factors with the batch path for different
// standard deviations and a robustly downweighted satellite.
TEST(TestPseudorangeFactor, BatchMatchesTypedMeasurements) {
  const auto rows = sampleMeasurements(sample::kReceiverPos, 1.2e-5, 150.0);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);
  PseudorangeFactor batch(0, 1, huber);
  for (const auto& row : rows) batch.add(row.model, row.measured, row.sigma);
  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, 1.2e-5);
  const Matrix actual = batch.linearize(values)->augmentedJacobian();
  double expected = 0.0;
  for (size_t i = 0; i < rows.size(); ++i) {
    PseudorangeFactor scalar(0, 1, huber);
    scalar.add(rows[i].model, rows[i].measured, rows[i].sigma);
    expected += scalar.error(values);
    EXPECT(matricesRelativelyClose(scalar.linearize(values)->augmentedJacobian(),
                                   actual.row(i)));
  }
  EXPECT_DOUBLES_EQUAL(expected, batch.error(values), 1e-10);
}

// Verifies per-satellite Huber weighting in batched PseudorangeFactor matches
// multiple single-row robust PseudorangeFactors and isolates a multipath
// outlier.
TEST(TestPseudorangeFactor, BatchedPerSatelliteRobustEquivalence) {
  const Point3 truePos = sample::kReceiverPos;
  const double trueClk = 1.2e-5;
  const auto measurements = sampleMeasurements(truePos, trueClk, 150.0);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);

  PseudorangeFactor batched(0, 1, huber);
  NonlinearFactorGraph individualGraph;
  for (const auto& m : measurements) {
    batched.add(m.model, m.measured, m.sigma);
    PseudorangeFactor single(0, 1, huber);
    single.add(m.model, m.measured, m.sigma);
    individualGraph.add(single);
  }

  Values initial;
  initial.insert(0, Point3(truePos + Point3(5.0, -4.0, 3.0)));
  initial.insert(1, trueClk + 1.0e-7);

  EXPECT_DOUBLES_EQUAL(individualGraph.error(initial), batched.error(initial),
                       1e-10);
  NonlinearFactorGraph batchedGraph;
  batchedGraph.add(batched);
  const auto [H_indiv, g_indiv] = individualGraph.linearize(initial)->hessian();
  const auto [H_batch, g_batch] = batchedGraph.linearize(initial)->hessian();
  EXPECT(matricesRelativelyClose(H_indiv, H_batch));
  EXPECT(matricesRelativelyClose(g_indiv, g_batch));
}

// Verifies batched PseudorangeFactorArm matches multiple single-row
// PseudorangeFactorArm instances in both ECEF and local nav frames.
TEST(TestPseudorangeFactorArm, BatchedEquivalenceEcefAndNav) {
  const Point3 leverArm(0.25, -0.15, 0.85);
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 navPose(Rot3::RzRyRx(0.1, -0.05, 0.4), Point3(12.0, -7.0, 3.0));
  const Pose3 ecefPose = ecef_T_nav * navPose;
  const Point3 trueAntennaPos =
      ecefPose.translation() + ecefPose.rotation().matrix() * leverArm;
  const double trueClk = -3.5e-6;
  const auto measurements = sampleMeasurements(trueAntennaPos, trueClk, 80.0);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.5);

  // ECEF pose frame.
  PseudorangeFactorArm batchedEcef(0, 1, gnss::LeverArm(leverArm), huber);
  NonlinearFactorGraph indivEcef;
  for (const auto& m : measurements) {
    batchedEcef.add(m.model, m.measured, m.sigma);
    PseudorangeFactorArm single(0, 1, gnss::LeverArm(leverArm), huber);
    single.add(m.model, m.measured, m.sigma);
    indivEcef.add(single);
  }
  Values valEcef;
  valEcef.insert(0, ecefPose * Pose3(Rot3::RzRyRx(0.02, -0.01, 0.03),
                                     Point3(3.0, -2.0, 1.0)));
  valEcef.insert(1, trueClk + 5.0e-8);

  EXPECT_DOUBLES_EQUAL(indivEcef.error(valEcef), batchedEcef.error(valEcef),
                       1e-10);
  NonlinearFactorGraph batchEcefGraph;
  batchEcefGraph.add(batchedEcef);
  const auto [H_ie, g_ie] = indivEcef.linearize(valEcef)->hessian();
  const auto [H_be, g_be] = batchEcefGraph.linearize(valEcef)->hessian();
  EXPECT(matricesRelativelyClose(H_ie, H_be));
  EXPECT(matricesRelativelyClose(g_ie, g_be));

  // Local nav pose frame with ecef_T_nav.
  PseudorangeFactorArm batchedNav(0, 1, gnss::LeverArm(leverArm, ecef_T_nav),
                                  huber);
  NonlinearFactorGraph indivNav;
  for (const auto& m : measurements) {
    batchedNav.add(m.model, m.measured, m.sigma);
    PseudorangeFactorArm single(0, 1, gnss::LeverArm(leverArm, ecef_T_nav),
                                huber);
    single.add(m.model, m.measured, m.sigma);
    indivNav.add(single);
  }
  Values valNav;
  valNav.insert(0, navPose * Pose3(Rot3::RzRyRx(0.02, -0.01, 0.03),
                                   Point3(3.0, -2.0, 1.0)));
  valNav.insert(1, trueClk + 5.0e-8);

  EXPECT_DOUBLES_EQUAL(indivNav.error(valNav), batchedNav.error(valNav), 1e-10);
  NonlinearFactorGraph batchNavGraph;
  batchNavGraph.add(batchedNav);
  const auto [H_in, g_in] = indivNav.linearize(valNav)->hessian();
  const auto [H_bn, g_bn] = batchNavGraph.linearize(valNav)->hessian();
  EXPECT(matricesRelativelyClose(H_in, H_bn));
  EXPECT(matricesRelativelyClose(g_in, g_bn));
}

// Verifies empty batched factor behavior and invalid sigma rejection.
TEST(TestPseudorangeFactor, EmptyAndValidation) {
  PseudorangeFactor empty(0, 1);
  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, 0.0);
  EXPECT_LONGS_EQUAL(0, static_cast<long>(empty.dim()));
  EXPECT_DOUBLES_EQUAL(0.0, empty.error(values), 1e-12);
  CHECK(empty.linearize(values) != nullptr);

  CHECK_EXCEPTION(empty.add({sample::kSatPos, 0.0}, 2.0e7, 0.0),
                  std::invalid_argument);
  CHECK_EXCEPTION(empty.add({sample::kSatPos, 0.0}, 2.0e7, -1.0),
                  std::invalid_argument);
  CHECK_EXCEPTION(PseudorangeFactor().add({sample::kSatPos, 0.0}, 1.0),
                  std::logic_error);
  CHECK_EXCEPTION(PseudorangeFactor(0, 0), std::invalid_argument);
}

}  // namespace batched_pseudorange
/* ************************************************************************* */

/* ************************************************************************* */
namespace glonass_ifb {

// Verifies GLONASS FDMA IFB residual and Jacobians in DoubleDifference mode.
TEST(TestDoubleDifferencePseudorangeFactor, LinearBiasJacobians) {
  const Key posKey = 0;
  const Key ifbKey = 10;
  const double chRef = 3.0;
  const double chTarget = -4.0;
  const double trueIfb = 0.45;  // m/ch

  const gnss::DifferencedPseudorange refModel(dd::kBasePos, dd::kSatRefBase,
                                              dd::kSatRefRov);
  const gnss::DifferencedPseudorange targetModel(
      dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov);
  const double refMeas = refModel(dd::kTruePos) + chRef * trueIfb;
  const double targetMeas = targetModel(dd::kTruePos) + chTarget * trueIfb;

  DoubleDifferencePseudorangeFactor factor(posKey);
  factor.add(refModel, refMeas, 0.5, gnss::LinearBias(ifbKey, chRef));
  factor.add(targetModel, targetMeas, 0.5, gnss::LinearBias(ifbKey, chTarget));

  Values values;
  values.insert(posKey, dd::kTruePos);
  values.insert(ifbKey, trueIfb);
  EXPECT_DOUBLES_EQUAL(0.0, factor.unwhitenedError(values)[0], 1e-9);

  values.update(ifbKey, trueIfb + 0.2);
  EXPECT_DOUBLES_EQUAL((chRef - chTarget) * 0.2,
                       factor.unwhitenedError(values)[0], 1e-9);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// Verifies linear bias in Projection mode and mixed biased/unbiased rows.
TEST(TestDoubleDifferencePseudorangeFactor, LinearBiasProjectionAndMixed) {
  const Key posKey = 0;
  const Key ifbKey = 10;
  const gnss::DifferencedPseudorange m0(dd::kBasePos, dd::kSatRefBase,
                                        dd::kSatRefRov);
  const gnss::DifferencedPseudorange m1(dd::kBasePos, dd::kSatTargetBase,
                                        dd::kSatTargetRov);
  const gnss::DifferencedPseudorange m2(dd::kBasePos, Point3(2e7, 1e7, 1e7 + 50),
                                        Point3(2e7, 1e7, 1e7));

  DoubleDifferencePseudorangeFactor factor(posKey,
                                           gnss::ClockElimination::Projection);
  factor.add(m0, m0(dd::kTruePos), 1.0);
  factor.add(m1, m1(dd::kTruePos) + 2.0 * 0.3, 1.0,
             gnss::LinearBias(ifbKey, 2.0));
  factor.add(m2, m2(dd::kTruePos) - 3.0 * 0.3, 1.5,
             gnss::LinearBias(ifbKey, -3.0));

  Values values;
  values.insert(posKey, dd::kTruePos + Point3(1.0, -2.0, 0.5));
  values.insert(ifbKey, 0.1);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// Verifies linear bias support in PseudorangeFactor, ReceiverDifference, and
// SatelliteDifference factors.
TEST(TestPseudorangeFactor, LinearBiasAcrossFamilies) {
  const Key posKey = 0;
  const Key clkKey = 1;
  const Key corrKey = 2;
  const Key biasKey = 3;

  PseudorangeFactor pr(posKey, clkKey);
  pr.add({sample::kSatPos, 0.0}, 2.0e7, 1.0, gnss::LinearBias(biasKey, 4.0));
  pr.add({dd::kSatTargetRov, 0.0}, 2.2e7, 1.0);

  ReceiverDifferencePseudorangeFactor rd(posKey, clkKey);
  rd.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 500.0, 1.0,
         gnss::LinearBias(biasKey, -2.0));
  rd.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 200.0, 1.0,
         gnss::LinearBias(biasKey, 5.0));

  SatelliteDifferencePseudorangeFactor sd(posKey);
  sd.add(corrKey, {sample::kSatPos, 0.0}, 2.0e7, 0.5,
         gnss::LinearBias(biasKey, 3.0));
  sd.add(4, {dd::kSatTargetRov, 0.0}, 2.2e7, 0.5,
         gnss::LinearBias(biasKey, -1.0));

  Values values;
  values.insert(posKey, dd::kTruePos);
  values.insert(clkKey, 1e-6);
  values.insert(corrKey, 1.2);
  values.insert(4, -0.8);
  values.insert(biasKey, 0.5);

  EXPECT_CORRECT_FACTOR_JACOBIANS(pr, values, 1e-3, 1e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(rd, values, 1e-3, 1e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(sd, values, 1e-3, 1e-5);

  // Multiple distinct bias keys (e.g., ISB and IFB) in the same factor.
  const Key isbKey = 11;
  DoubleDifferencePseudorangeFactor multiBias(posKey);
  multiBias.add({dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 500.0, 0.5,
                gnss::LinearBias(biasKey, 3.0));
  multiBias.add({dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 200.0,
                0.5, gnss::LinearBias(isbKey, 1.0));
  values.insert(isbKey, -0.3);
  EXPECT_CORRECT_FACTOR_JACOBIANS(multiBias, values, 1e-3, 1e-5);

  // Invalid bias scale and key collision checks.
  CHECK_EXCEPTION(
      pr.add({sample::kSatPos, 0.0}, 2.0e7, 1.0,
             gnss::LinearBias(biasKey,
                              std::numeric_limits<double>::quiet_NaN())),
      std::invalid_argument);
  CHECK_EXCEPTION(
      pr.add({sample::kSatPos, 0.0}, 2.0e7, 1.0, gnss::LinearBias(posKey, 1.0)),
      std::invalid_argument);
}

}  // namespace glonass_ifb
/* ************************************************************************* */

// *************************************************************************
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
// *************************************************************************
