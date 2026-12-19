/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   testCarrierPhaseFactor.cpp
 *  @brief  Unit tests for CarrierPhaseFactor and CarrierPhaseFactorArm
 *  @date   March 23, 2026
 **/

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/navigation/tests/gnssTestHelpers.h>
#include <gtsam/nonlinear/GncOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <array>
#include <cmath>
#include <type_traits>

using namespace gtsam;
using namespace gtsam::gnss_test;

// *************************************************************************
// CarrierPhaseFactor tests (phase in meters, ambiguity in cycles)
// *************************************************************************
TEST(TestCarrierPhaseFactor, Constructor) {
  // All zeros: error = 0 + 0 - 0 + 0 - 0 = 0
  CarrierPhaseFactor factor(0, 1);
  factor.add(2, {{kLambdaL1, Point3::Zero(), 0.0}, 0.0});
  Values values;
  values.insert(0, Point3(0.0, 0.0, 0.0));
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  EXPECT_DOUBLES_EQUAL(0.0, factor.unwhitenedError(values)[0], 1e-9);
}

// *************************************************************************
TEST(TestCarrierPhaseFactor, AmbiguityEffect) {
  // error = range + clock - sat_clock + wavelength * N - measurement
  // With range = measurement and clock = sat_clock = 0:
  //   error = wavelength * N
  const Point3 satPos(0.0, 0.0, 20200000.0);
  const Point3 recvPos(0.0, 0.0, 0.0);
  const double range = 20200000.0;

  CarrierPhaseFactor factor(0, 1);
  factor.add(2, {{kLambdaL1, satPos, 0.0}, range});

  Values values;
  values.insert(0, recvPos);
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  const double e0 = factor.unwhitenedError(values)[0];
  EXPECT_DOUBLES_EQUAL(0.0, e0, 1e-9);

  // One cycle increases the residual by the signal wavelength.
  values.update(2, 1.0);
  std::vector<Matrix> H(3);
  const double e1 = factor.unwhitenedError(values, H)[0];
  EXPECT_DOUBLES_EQUAL(kLambdaL1, e1, 1e-8);
  EXPECT_DOUBLES_EQUAL(kLambdaL1, H[2](0, 0), 1e-12);
  CHECK_EXCEPTION(gnss::CarrierPhase(0.0, satPos, 0.0), std::invalid_argument);
}

// GNC's zero weight must remove a known-outlier batch from the objective.
TEST(TestCarrierPhaseFactor, GncRejectsBatch) {
  const Point3 origin = Point3::Zero();
  Values values;
  values.insert(0, origin);
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  NonlinearFactorGraph graph;
  graph.emplace_shared<PriorFactor<Point3>>(
      0, origin, noiseModel::Isotropic::Sigma(3, 0.01));
  graph.emplace_shared<PriorFactor<double>>(
      1, 0.0, noiseModel::Isotropic::Sigma(1, 1e-12));
  graph.emplace_shared<PriorFactor<double>>(2, 0.0,
                                            noiseModel::Unit::Create(1));
  using Robust = noiseModel::mEstimator::Base;
  const std::array<Robust::shared_ptr, 2> estimators{
      nullptr, noiseModel::mEstimator::Huber::Create(1.0)};
  for (const auto& robust : estimators) {
    CarrierPhaseFactor batch(0, 1, robust);
    for (double z : {10.0, -10.0})
      batch.add(2, {{0.25, Point3(0, 0, z), 0.0}, 12.0, 0.25});
    auto weighted = batch.cloneWithNewNoiseModel(noiseModel::Unit::Create(2));
    EXPECT_DOUBLES_EQUAL(4.0, weighted->error(values), 1e-12);
    EXPECT(assert_equal(Vector2(-2.0, -2.0), weighted->whitenedError(values)));
    if (robust) {
      EXPECT(assert_equal(Vector2(-std::sqrt(8.0), -std::sqrt(8.0)),
                          batch.whitenedError(values), 1e-12));
      EXPECT(std::dynamic_pointer_cast<noiseModel::Robust>(
                 batch.noiseModel()) != nullptr);
    }
    NonlinearFactorGraph current = graph;
    current.add(batch);
    GncParams<LevenbergMarquardtParams> params;
    params.setKnownInliers({0, 1, 2});
    params.setKnownOutliers({3});
    GncOptimizer<GncParams<LevenbergMarquardtParams>> optimizer(current, values,
                                                                params);
    const Values result = optimizer.optimize();
    EXPECT_DOUBLES_EQUAL(0.0, result.at<double>(2), 1e-9);
    EXPECT_DOUBLES_EQUAL(0.0, optimizer.getWeights()(3), 1e-12);
  }
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
// Direct assembly and typed fallback must agree with GTSAM's noise handling.
TEST(TestCarrierPhaseFactor, ScalarNoiseModels) {
  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, sample::kReceiverClock);
  values.insert(2, 42.0);
  const auto gaussian = noiseModel::Isotropic::Sigma(1, 0.4);
  const auto robust = noiseModel::Robust::Create(
      noiseModel::mEstimator::Huber::Create(1.5), gaussian);
  const auto constrained = noiseModel::Constrained::All(1);
  for (const auto& model :
       std::array<SharedNoiseModel, 3>{gaussian, robust, constrained}) {
    const CarrierPhaseFactor factor(0, 1, 2, sample::kPseudorange,
                                    sample::kSatPos, sample::kSatClkBias,
                                    kLambdaL1, model);
    EXPECT_DOUBLES_EQUAL(factor.NoiseModelFactor::error(values),
                         factor.error(values), 1e-9);
    const auto expected = factor.NoiseModelFactor::linearize(values);
    const auto actual = factor.linearize(values);
    EXPECT(assert_equal(expected->augmentedJacobian(),
                        actual->augmentedJacobian()));
    const auto jacobian = std::dynamic_pointer_cast<JacobianFactor>(actual);
    CHECK(jacobian);
    EXPECT(jacobian->isConstrained() == model->isConstrained());
  }
}

// The original overloads keep the ambiguity in meters and its derivative at
// one.
TEST(TestCarrierPhaseFactor, LegacyMeterAmbiguity) {
  const Point3 origin = Point3::Zero();
  const CarrierPhaseFactor factor(0, 1, 2, 0.0, origin);
  const CarrierPhaseFactorArm arm(0, 1, 2, 0.0, origin, origin);
  const CarrierPhaseFactorArm local(0, 1, 2, 0.0, origin, origin, Pose3());
  EXPECT(assert_equal(arm.leverArm(), arm.arm().b));
  EXPECT(!arm.ecefTnav());
  EXPECT(local.ecefTnav()->equals(Pose3()));
  Values values, poseValues;
  values.insert(0, origin);
  values.insert(1, 0.0);
  values.insert(2, 2.5);
  poseValues.insert(0, Pose3());
  poseValues.insert(1, 0.0);
  poseValues.insert(2, 2.5);
  std::vector<Matrix> H(3);
  EXPECT_DOUBLES_EQUAL(2.5, factor.unwhitenedError(values, H)[0], 1e-12);
  EXPECT_DOUBLES_EQUAL(1.0, H[2](0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(2.5, arm.unwhitenedError(poseValues)[0], 1e-12);
  EXPECT_DOUBLES_EQUAL(2.5, local.unwhitenedError(poseValues)[0], 1e-12);
}
#endif

// *************************************************************************
TEST(TestCarrierPhaseFactor, Jacobians) {
  CarrierPhaseFactor factor(0, 1);
  factor.add(2, {{kLambdaL1, sample::kSatPos, sample::kSatClkBias},
                 sample::kPseudorange});

  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, sample::kReceiverClock);
  values.insert(2, 1000.0);  // ambiguity in cycles
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestCarrierPhaseFactor, print) {
  CarrierPhaseFactor factor(0, 1);
  factor.add(2, {{kLambdaL1, Point3::Zero(), 0.0}, 0.0});
  factor.print("test ");
}

// *************************************************************************
TEST(TestCarrierPhaseFactor, equals) {
  const auto makeFactor = [](double measured, double wavelength) {
    CarrierPhaseFactor factor(1, 2);
    factor.add(3, {{wavelength, Point3(1, 2, 3), 0.0}, measured});
    return factor;
  };
  const auto f1 = makeFactor(100.0, kLambdaL1);
  const auto f2 = makeFactor(100.0, kLambdaL1);
  const auto f3 = makeFactor(200.0, kLambdaL1);

  CHECK(f1.equals(f2));
  CHECK(!f1.equals(f3));
  CHECK(!f1.equals(makeFactor(100.0, kLambdaL1 * 2.0)));
}

// *************************************************************************
// CarrierPhaseFactorArm tests
// *************************************************************************
TEST(TestCarrierPhaseFactorArm, Constructor) {
  const Point3 leverArm(0.5, -0.3, 1.0);
  CarrierPhaseFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add(2, {{kLambdaL1, Point3::Zero(), 0.0}, 0.0});

  Values values;
  values.insert(0, Pose3(Rot3::Identity(), Point3::Zero()));
  values.insert(1, 0.0);
  values.insert(2, 0.0);
  const double error = factor.unwhitenedError(values)[0];
  // Error should be range from lever arm to origin = ||leverArm||.
  EXPECT_DOUBLES_EQUAL(leverArm.norm(), error, 1e-9);
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, Jacobians) {
  const Point3 leverArm(0.1, 0.0, -0.5);
  CarrierPhaseFactorArm factor(0, 1, gnss::LeverArm(leverArm));
  factor.add(2, {{kLambdaL1, sample::kSatPos, sample::kSatClkBias},
                 sample::kPseudorange});

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), sample::kReceiverPos));
  values.insert(1, sample::kReceiverClock);
  values.insert(2, 1000.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, ZeroLeverArm) {
  const double clock = 1e-7;
  const double cycles = 500.0;
  const gnss::Observation<gnss::CarrierPhase> obs(
      {kLambdaL1, sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);

  CarrierPhaseFactor factorPt(0, 1);
  factorPt.add(2, obs);
  CarrierPhaseFactorArm factorArm(0, 1, gnss::LeverArm(Point3::Zero()));
  factorArm.add(2, obs);

  Values valuesPt, valuesArm;
  valuesPt.insert(0, sample::kReceiverPos);
  valuesPt.insert(1, clock);
  valuesPt.insert(2, cycles);
  valuesArm.insert(0, Pose3(Rot3::Identity(), sample::kReceiverPos));
  valuesArm.insert(1, clock);
  valuesArm.insert(2, cycles);
  const double errorPt = factorPt.unwhitenedError(valuesPt)[0];
  const double errorArm = factorArm.unwhitenedError(valuesArm)[0];
  EXPECT_DOUBLES_EQUAL(errorPt, errorArm, 1e-9);
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, EcefTnavIdentity) {
  const Point3 leverArm(0.5, -0.3, 1.0);
  const Point3 satPos(0.0, 0.0, 3.0);
  const double phi = 4.0;
  const gnss::Observation<gnss::CarrierPhase> obs({kLambdaL1, satPos, 0.0},
                                                  phi);

  CarrierPhaseFactorArm factorEcef(0, 1, gnss::LeverArm(leverArm));
  factorEcef.add(2, obs);
  CarrierPhaseFactorArm factorNav(
      0, 1, gnss::LeverArm(leverArm, Pose3::Identity()));
  factorNav.add(2, obs);

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1.0, 2.0, 3.0)));
  values.insert(1, 1.0);
  values.insert(2, 10.0);
  const double errorEcef = factorEcef.unwhitenedError(values)[0];
  const double errorNav = factorNav.unwhitenedError(values)[0];
  EXPECT_DOUBLES_EQUAL(errorEcef, errorNav, 1e-9);
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, EcefTnavIdentityJacobians) {
  const Point3 leverArm(0.5, -0.3, 1.0);
  CarrierPhaseFactorArm factor(0, 1,
                               gnss::LeverArm(leverArm, Pose3::Identity()));
  factor.add(2, {{kLambdaL1, Vector3(0.0, 0.0, 3.0), 0.0}, 4.0});

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1.0, 2.0, 3.0)));
  values.insert(1, 0.0);
  values.insert(2, 10.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, EcefTnavENUJacobians) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Point3 leverArm(0.1, 0.0, -0.5);

  CarrierPhaseFactorArm factor(0, 1, gnss::LeverArm(leverArm, ecef_T_nav));
  factor.add(2, {{kLambdaL1, sample::kSatPos, sample::kSatClkBias},
                 sample::kPseudorange});

  Values values;
  values.insert(0,
                Pose3(Rot3::RzRyRx(0.05, -0.03, 0.1), Point3(10.0, 20.0, 5.0)));
  values.insert(1, sample::kReceiverClock);
  values.insert(2, 1000.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, EcefTnavConsistency) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 nav_T_body(Rot3::RzRyRx(0.05, -0.03, 0.1),
                          Point3(10.0, 20.0, 5.0));
  const Pose3 ecef_T_body = ecef_T_nav.compose(nav_T_body);

  const Point3 leverArm(0.1, 0.0, -0.5);
  const double cycles = 1000.0;
  const gnss::Observation<gnss::CarrierPhase> obs(
      {kLambdaL1, sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange);

  CarrierPhaseFactorArm factorEcef(0, 1, gnss::LeverArm(leverArm));
  factorEcef.add(2, obs);
  CarrierPhaseFactorArm factorNav(0, 1, gnss::LeverArm(leverArm, ecef_T_nav));
  factorNav.add(2, obs);

  Values valuesEcef, valuesNav;
  valuesEcef.insert(0, ecef_T_body);
  valuesEcef.insert(1, sample::kReceiverClock);
  valuesEcef.insert(2, cycles);
  valuesNav.insert(0, nav_T_body);
  valuesNav.insert(1, sample::kReceiverClock);
  valuesNav.insert(2, cycles);
  const double errorEcef = factorEcef.unwhitenedError(valuesEcef)[0];
  const double errorNav = factorNav.unwhitenedError(valuesNav)[0];
  EXPECT_DOUBLES_EQUAL(errorEcef, errorNav, 1e-6);
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, EcefTnavEquals) {
  const Point3 leverArm(0.1, 0.2, 0.3);
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const gnss::Observation<gnss::CarrierPhase> obs(
      {kLambdaL1, Point3::Zero(), 0.0}, 0.0);

  CarrierPhaseFactorArm f1(1, 2, gnss::LeverArm(leverArm));
  f1.add(3, obs);
  CarrierPhaseFactorArm f2(1, 2, gnss::LeverArm(leverArm, ecef_T_nav));
  f2.add(3, obs);

  CHECK(!f1.equals(f2));
  CHECK(f2.equals(f2));
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, print) {
  const gnss::Observation<gnss::CarrierPhase> obs(
      {kLambdaL1, Point3::Zero(), 0.0}, 0.0);
  CarrierPhaseFactorArm factor(0, 1, gnss::LeverArm(Point3(0.1, 0.2, 0.3)));
  factor.add(2, obs);
  factor.print("test ");

  CarrierPhaseFactorArm factorNav(
      0, 1, gnss::LeverArm(Point3(0.1, 0.2, 0.3), Pose3::Identity()));
  factorNav.add(2, obs);
  factorNav.print("test nav ");
}

// *************************************************************************
TEST(TestCarrierPhaseFactorArm, equals) {
  const Point3 leverArm(0.1, 0.2, 0.3);
  const auto makeFactor = [&](double satClockBias) {
    CarrierPhaseFactorArm factor(1, 2, gnss::LeverArm(leverArm));
    factor.add(3, {{kLambdaL1, Point3(1, 2, 3), satClockBias}, 100.0});
    return factor;
  };
  const auto f1 = makeFactor(0.0);
  const auto f2 = makeFactor(0.0);
  const auto f3 = makeFactor(999.0);

  CHECK(f1.equals(f2));
  CHECK(!f1.equals(f3));  // different sat clock bias
}

// *************************************************************************
// UndifferencedCarrierPhaseFactor (PPP) tests
// *************************************************************************
TEST(TestUndifferencedCarrierPhaseFactor, Model) {
  const double m_w = 3.0, mu_f = 1.28, lam = kLambdaL1;
  UndifferencedCarrierPhaseFactor factor(0, 1, 2);
  factor.add(3, 4,
             {gnss::AtmosphericCarrierPhase(
                  {lam, sample::kSatPos, sample::kSatClkBias}, m_w, mu_f),
              sample::kPseudorange});

  const double ztd = 0.15, iono = 5.3, amb = 1234.0;  // amb in cycles
  Values values;
  values.insert(0, sample::kReceiverPos);
  values.insert(1, sample::kReceiverClock);
  values.insert(2, ztd);
  values.insert(3, iono);
  values.insert(4, amb);
  const double error = factor.unwhitenedError(values)[0];

  const double range =
      gnss::geometricRange(sample::kSatPos, sample::kReceiverPos);
  const double expected =
      range + kCLight * (sample::kReceiverClock - sample::kSatClkBias) +
      m_w * ztd - mu_f * iono + lam * amb - sample::kPseudorange;
  EXPECT_DOUBLES_EQUAL(expected, error, 1e-6);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestUndifferencedCarrierPhaseFactorArm, Jacobians) {
  const Point3 leverArm(0.31, 0.0, 0.55);
  const double m_w = 2.9, mu_f = 1.0, lam = kLambdaL1;
  UndifferencedCarrierPhaseFactorArm factor(0, 1, 2, gnss::LeverArm(leverArm));
  factor.add(3, 4,
             {gnss::AtmosphericCarrierPhase(
                  {lam, sample::kSatPos, sample::kSatClkBias}, m_w, mu_f),
              sample::kPseudorange});

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), sample::kReceiverPos));
  values.insert(1, sample::kReceiverClock);
  values.insert(2, 0.12);
  values.insert(3, 4.1);
  values.insert(4, 800.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
// ecef_T_nav consistency: ECEF pose vs local-nav pose give the same residual.
TEST(TestUndifferencedCarrierPhaseFactorArm, EcefTnavConsistency) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 nav_T_body(Rot3::RzRyRx(0.05, -0.03, 0.1), Point3(10, 20, 5));
  const Pose3 ecef_T_body = ecef_T_nav.compose(nav_T_body);
  const Point3 leverArm(0.1, 0.0, -0.5);
  const double m_w = 2.7, mu_f = 1.0, lam = kLambdaL1;
  const gnss::Observation<gnss::AtmosphericCarrierPhase> obs(
      gnss::AtmosphericCarrierPhase({lam, sample::kSatPos, sample::kSatClkBias},
                                    m_w, mu_f),
      sample::kPseudorange);

  UndifferencedCarrierPhaseFactorArm fEcef(0, 1, 2, gnss::LeverArm(leverArm));
  fEcef.add(3, 4, obs);
  UndifferencedCarrierPhaseFactorArm fNav(
      0, 1, 2, gnss::LeverArm(leverArm, ecef_T_nav));
  fNav.add(3, 4, obs);

  Values valuesEcef, valuesNav;
  valuesEcef.insert(0, ecef_T_body);
  valuesEcef.insert(1, sample::kReceiverClock);
  valuesEcef.insert(2, 0.1);
  valuesEcef.insert(3, 3.0);
  valuesEcef.insert(4, 100.0);
  valuesNav.insert(0, nav_T_body);
  valuesNav.insert(1, sample::kReceiverClock);
  valuesNav.insert(2, 0.1);
  valuesNav.insert(3, 3.0);
  valuesNav.insert(4, 100.0);
  const double eEcef = fEcef.unwhitenedError(valuesEcef)[0];
  const double eNav = fNav.unwhitenedError(valuesNav)[0];
  EXPECT_DOUBLES_EQUAL(eEcef, eNav, 1e-6);
}

// *************************************************************************
// Both standalone observables use the same range and clock derivatives.
// The standalone phase model scales the ambiguity to meters.
TEST(StandaloneGnss, CodeAndPhase) {
  const gnss::Observation<gnss::Pseudorange> code{
      {sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange};
  const gnss::Observation<gnss::CarrierPhase> phase{
      {kLambdaL1, sample::kSatPos, sample::kSatClkBias}, sample::kPseudorange};
  Matrix13 Hcode, Hphase;
  Matrix1 Hclock, Hambiguity;
  const double c = code.residual(sample::kReceiverPos, sample::kReceiverClock,
                                 Hcode, Hclock);
  const double p = phase.residual(sample::kReceiverPos, sample::kReceiverClock,
                                  5.25, Hphase, nullptr, Hambiguity);
  EXPECT_DOUBLES_EQUAL(kLambdaL1 * 5.25, p - c, 1e-8);
  EXPECT_DOUBLES_EQUAL(gnss::C_LIGHT, Hclock(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(kLambdaL1, Hambiguity(0, 0), 1e-12);
  EXPECT(assert_equal(Hcode, Hphase));
}

// *************************************************************************
namespace position_only {
struct Range {
  using Variables = std::tuple<>;
  double operator()(const Point3& antenna, OptionalJacobian<1, 3> H) const {
    return norm3(antenna, H);
  }
  bool equals(const Range&, double = 1e-9) const { return true; }
};

struct RangePolicy {
  static constexpr size_t rowKeyCount = 0;
  static constexpr bool rowDependentSharedJacobian = false;
  static auto clock() { return std::make_pair(0.0, std::array<double, 0>{}); }
  static void prepare(gnss::Observation<Range>&, const gnss::LeverArm&) {}
  static double residual(const gnss::Observation<Range>& row,
                         const Point3& antenna, double,
                         const std::array<double, 0>&, Matrix13* H,
                         std::array<Matrix1, 0>*) {
    return row.residual(antenna, H);
  }
};

// A clock-free model has only the receiver key and its Jacobian.
TEST(GnssMeasurementFactor, PositionOnly) {
  struct RangeFactor
      : gnss::MeasurementFactor<Range, false, std::tuple<Point3>, std::tuple<>,
                                RangePolicy> {
    RangeFactor() : MeasurementFactor({7}, nullptr) { add({{}, 4.0}); }
  };
  struct RangeFactorArm
      : gnss::MeasurementFactor<Range, true, std::tuple<Pose3>, std::tuple<>,
                                RangePolicy> {
    RangeFactorArm()
        : MeasurementFactor({8}, nullptr, {gnss::LeverArm(Point3(1, 0, 0))}) {
      add({{}, 4.0});
    }
  };

  const RangeFactor factor;
  Values values;
  values.insert(7, Point3(3, 4, 0));
  std::vector<Matrix> H(1);
  const double error = factor.unwhitenedError(values, H)[0];
  EXPECT_DOUBLES_EQUAL(1.0, error, 1e-12);
  EXPECT(assert_equal(Matrix13{0.6, 0.8, 0.0}, H[0]));
  EXPECT_DOUBLES_EQUAL(0.5, factor.error(values), 1e-12);
  EXPECT(assert_equal(
      factor.NoiseModelFactor::linearize(values)->augmentedJacobian(),
      factor.linearize(values)->augmentedJacobian()));

  const RangeFactorArm arm;
  const Pose3 pose(Rot3(), Point3(2, 4, 0));
  values.insert(8, pose);
  std::vector<Matrix> Hpose(1);
  EXPECT_DOUBLES_EQUAL(error, arm.unwhitenedError(values, Hpose)[0], 1e-12);
  EXPECT(assert_equal(Matrix16{0.0, 0.0, 0.8, 0.6, 0.8, 0.0}, Hpose[0]));
  EXPECT_DOUBLES_EQUAL(factor.error(values), arm.error(values), 1e-12);
  EXPECT(
      assert_equal(arm.NoiseModelFactor::linearize(values)->augmentedJacobian(),
                   arm.linearize(values)->augmentedJacobian()));
}
}  // namespace position_only

// *************************************************************************
// Code and phase share geometry in a local frame but have opposite ionosphere
// derivatives. Request only selected blocks to exercise optional Jacobians.
TEST(UndifferencedGnss, SharedAntenna) {
  const Pose3 nav = tokyo::ecefTnav();
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3(10, 20, 5));
  const Point3 lever(0.31, 0.0, 0.55);
  const gnss::LeverArm arm(lever, nav);
  const double mapping = 2.7, mu = 1.28;
  const gnss::Observation<gnss::AtmosphericPseudorange> codeObs(
      gnss::AtmosphericPseudorange({sample::kSatPos, sample::kSatClkBias},
                                   mapping, mu),
      sample::kPseudorange);
  const gnss::Observation<gnss::AtmosphericCarrierPhase> phaseObs(
      gnss::AtmosphericCarrierPhase(
          {kLambdaL1, sample::kSatPos, sample::kSatClkBias}, mapping, mu),
      sample::kPseudorange);
  UndifferencedPseudorangeFactorArm code(0, 1, 2, arm);
  code.add(3, codeObs);
  UndifferencedCarrierPhaseFactorArm phase(0, 1, 2, arm);
  phase.add(3, 4, phaseObs);

  EXPECT(code.arm().equals(phase.arm(), 1e-12));

  const double clock = sample::kReceiverClock, wet = 0.12, iono = 3.5;
  const double ambiguity = 42.0;
  const Point3 antenna = nav.transformFrom(pose.transformFrom(lever));
  Values values;
  values.insert(0, pose);
  values.insert(1, clock);
  values.insert(2, wet);
  values.insert(3, iono);
  values.insert(4, ambiguity);
  values.insert(5, antenna);
  std::vector<Matrix> Hcode(4), Hphase(5);
  const double pr = code.unwhitenedError(values, Hcode)[0];
  const double cp = phase.unwhitenedError(values, Hphase)[0];
  EXPECT_DOUBLES_EQUAL(kLambdaL1 * ambiguity - 2 * mu * iono, cp - pr, 1e-7);
  EXPECT_DOUBLES_EQUAL(mu, Hcode[3](0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(-mu, Hphase[3](0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(kLambdaL1, Hphase[4](0, 0), 1e-12);

  // Express the same antenna as an ECEF point using the two frame transforms.
  // Changing the receiver representation must leave each residual unchanged.
  UndifferencedPseudorangeFactor pointCode(5, 1, 2);
  pointCode.add(3, codeObs);
  UndifferencedCarrierPhaseFactor pointPhase(5, 1, 2);
  pointPhase.add(3, 4, phaseObs);
  EXPECT_DOUBLES_EQUAL(pr, pointCode.unwhitenedError(values)[0], 1e-7);
  EXPECT_DOUBLES_EQUAL(cp, pointPhase.unwhitenedError(values)[0], 1e-7);
  EXPECT_CORRECT_FACTOR_JACOBIANS(pointCode, values, 1e-3, 1e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(pointPhase, values, 1e-3, 1e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(code, values, 1e-3, 1e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(phase, values, 1e-3, 1e-5);
}

// *************************************************************************
// With zero atmospheric delays, both rows give the same residuals and
// Jacobians for receiver, clock and ambiguity.
TEST(StandaloneGnss, ZeroAtmosphere) {
  const double clock = sample::kReceiverClock;
  const double cycles = 42.0;
  const double z = sample::kPseudorange, bias = sample::kSatClkBias;
  const Point3 sat = sample::kSatPos;
  const auto compare = [&](const auto& state, const auto& code,
                           const auto& phase, const auto& pppCode,
                           const auto& pppPhase) {
    Values values;
    values.insert(0, state);
    values.insert(1, clock);
    values.insert(2, 0.0);
    values.insert(3, 0.0);
    values.insert(4, cycles);
    std::vector<Matrix> Hpr(2), HpppPr(4), Hcp(3), HpppCp(5);
    const Vector pr = code.unwhitenedError(values, Hpr);
    const Vector pppPr = pppCode.unwhitenedError(values, HpppPr);
    EXPECT(assert_equal(pr, pppPr));
    EXPECT(assert_equal(Hpr[0], HpppPr[0]));
    EXPECT(assert_equal(Hpr[1], HpppPr[1]));

    const Vector cp = phase.unwhitenedError(values, Hcp);
    const Vector pppCp = pppPhase.unwhitenedError(values, HpppCp);
    EXPECT(assert_equal(cp, pppCp));
    EXPECT(assert_equal(Hcp[0], HpppCp[0]));
    EXPECT(assert_equal(Hcp[1], HpppCp[1]));
    EXPECT_DOUBLES_EQUAL(kLambdaL1, Hcp[2](0, 0), 1e-12);
    EXPECT_DOUBLES_EQUAL(kLambdaL1, HpppCp[4](0, 0), 1e-12);
  };

  const gnss::Observation<gnss::Pseudorange> codeObs({sat, bias}, z);
  const gnss::Observation<gnss::CarrierPhase> phaseObs({kLambdaL1, sat, bias},
                                                       z);
  const gnss::Observation<gnss::AtmosphericPseudorange> pppCodeObs(
      gnss::AtmosphericPseudorange({sat, bias}, 2.7, 1.2), z);
  const gnss::Observation<gnss::AtmosphericCarrierPhase> pppPhaseObs(
      gnss::AtmosphericCarrierPhase({kLambdaL1, sat, bias}, 2.7, 1.2), z);

  PseudorangeFactor code(0, 1);
  code.add(codeObs);
  CarrierPhaseFactor phase(0, 1);
  phase.add(4, phaseObs);
  UndifferencedPseudorangeFactor pppCode(0, 1, 2);
  pppCode.add(3, pppCodeObs);
  UndifferencedCarrierPhaseFactor pppPhase(0, 1, 2);
  pppPhase.add(3, 4, pppPhaseObs);
  compare(sample::kReceiverPos, code, phase, pppCode, pppPhase);

  const Point3 lever(0.31, 0.0, 0.55);
  const Pose3 nav = tokyo::ecefTnav();
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3(10, 20, 5));
  const gnss::LeverArm arm(lever, nav);
  PseudorangeFactorArm codeArm(0, 1, arm);
  codeArm.add(codeObs);
  CarrierPhaseFactorArm phaseArm(0, 1, arm);
  phaseArm.add(4, phaseObs);
  UndifferencedPseudorangeFactorArm pppCodeArm(0, 1, 2, arm);
  pppCodeArm.add(3, pppCodeObs);
  UndifferencedCarrierPhaseFactorArm pppPhaseArm(0, 1, 2, arm);
  pppPhaseArm.add(3, 4, pppPhaseObs);
  compare(pose, codeArm, phaseArm, pppCodeArm, pppPhaseArm);
}

// *************************************************************************
// DoubleDifferenceCarrierPhaseFactor tests
// *************************************************************************
// Equality depends on the measured double difference and the wavelength.
TEST(TestDoubleDifferenceCarrierPhaseFactor, PreparedObservations) {
  const auto makeFactor = [](double ref, double base, double lambda) {
    DoubleDifferenceCarrierPhaseFactor factor(0);
    factor.add(1, {{lambda, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                   ref - base, 0.0});
    factor.add(2,
               {{lambda, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
                30.0 - 25.0, 1.0});
    return factor;
  };
  const auto factor = makeFactor(12.0, 10.0, kLambdaL1);
  EXPECT(factor.equals(makeFactor(22.0, 20.0, kLambdaL1)));
  EXPECT(!factor.equals(makeFactor(23.0, 20.0, kLambdaL1)));
  EXPECT(!factor.equals(makeFactor(12.0, 10.0, kLambdaL5)));
}

// A matching measured double difference gives zero residual.
TEST(TestDoubleDifferenceCarrierPhaseFactor, ZeroError) {
  // Build observations that give zero error at the true position.
  const double ambRef = 100.0;
  const double ambTarget = 200.0;

  const double rRovRef = gnss::geometricRange(dd::kSatRefRov, dd::kTruePos);
  const double rRovTarget =
      gnss::geometricRange(dd::kSatTargetRov, dd::kTruePos);
  const double rBaseRef = gnss::geometricRange(dd::kSatRefBase, dd::kBasePos);
  const double rBaseTarget =
      gnss::geometricRange(dd::kSatTargetBase, dd::kBasePos);

  const double ddModel = (rRovRef - rBaseRef) - (rRovTarget - rBaseTarget);
  // DD obs = ddModel + lam * (ambRef - ambTarget) => error = 0.
  const double ddObs = ddModel + kLambdaL1 * (ambRef - ambTarget);
  // Pick observations that recover this DD obs:
  //   (cpRovRef - cpBaseRef) - (cpRovTarget - cpBaseTarget) = ddObs
  const double cpRovRef = ddObs / 2.0 + 1000.0;
  const double cpBaseRef = -ddObs / 2.0 + 1000.0;
  const double cpRovTarget = 500.0;
  const double cpBaseTarget = 500.0;

  DoubleDifferenceCarrierPhaseFactor factor(0);
  factor.add(1, {{kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                 cpRovRef - cpBaseRef, 0.0});
  factor.add(2,
             {{kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
              cpRovTarget - cpBaseTarget, 1.0});

  Values values;
  values.insert(0, dd::kTruePos);
  values.insert(1, ambRef);
  values.insert(2, ambTarget);
  EXPECT_DOUBLES_EQUAL(0.0, factor.unwhitenedError(values)[0], 1e-4);
}

// *************************************************************************
TEST(TestDoubleDifferenceCarrierPhaseFactor, Jacobians) {
  DoubleDifferenceCarrierPhaseFactor factor(0);
  factor.add(1, {{kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                 25000000.0 - 24999500.0, 0.0});
  factor.add(2,
             {{kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
              22000000.0 - 21999800.0, 1.0});

  Values values;
  values.insert(0, dd::kTruePos);
  values.insert(1, 100.0);  // ambRef
  values.insert(2, 200.0);  // ambTarget
  EXPECT(assert_equal(
      factor.NoiseModelFactor::linearize(values)->augmentedJacobian(),
      factor.linearize(values)->augmentedJacobian()));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
// The released scalar interface stores ordinary observations and retains its
// caller's final double-difference noise model.
TEST(TestDoubleDifferenceCarrierPhaseFactor, ScalarNoiseAndAppend) {
  Values values;
  values.insert(0, dd::kTruePos);
  values.insert(1, 100.0);
  values.insert(2, 200.0);
  values.insert(3, 150.0);
  const auto gaussian = noiseModel::Isotropic::Sigma(1, 0.4);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.5);
  const auto robust = noiseModel::Robust::Create(huber, gaussian);
  const auto constrained = noiseModel::Constrained::All(1);
  using Row = gnss::Observation<gnss::DifferencedCarrierPhase>;
  const Row reference(
      {kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 2.0, 0.0);
  const Row target(
      {kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov}, 5.0,
      0.4);
  const Row next({kLambdaL1, dd::kBasePos, sample::kSatPos, sample::kSatPos},
                 3.0, 0.6);
  const auto makeScalar = [](const SharedNoiseModel& model) {
    return DoubleDifferenceCarrierPhaseFactor(
        0, 1, 2, 12.0, 10.0, 30.0, 25.0, dd::kSatRefRov, dd::kSatTargetRov,
        dd::kSatRefBase, dd::kSatTargetBase, dd::kBasePos, kLambdaL1, model);
  };
  for (const auto& [model, estimator] :
       std::array<std::pair<SharedNoiseModel,
                            noiseModel::mEstimator::Base::shared_ptr>,
                  2>{{{gaussian, nullptr}, {robust, huber}}}) {
    auto factor = makeScalar(model);
    EXPECT_LONGS_EQUAL(2, factor.observations().size());
    EXPECT(factor.noiseModel() == model);
    EXPECT_DOUBLES_EQUAL(factor.NoiseModelFactor::error(values),
                         factor.error(values), 1e-9);
    factor.add(3, next);
    DoubleDifferenceCarrierPhaseFactor batch(
        0, gnss::ClockElimination::DoubleDifference, estimator);
    batch.add(1, reference);
    batch.add(2, target);
    batch.add(3, next);
    EXPECT(assert_equal(batch, factor));
    EXPECT(assert_equal(batch.linearize(values)->augmentedJacobian(),
                        factor.linearize(values)->augmentedJacobian()));
  }
  auto constrainedFactor = makeScalar(constrained);
  CHECK_EXCEPTION(constrainedFactor.add(3, next), std::invalid_argument);
  EXPECT_LONGS_EQUAL(2, constrainedFactor.observations().size());
  EXPECT(constrainedFactor.noiseModel() == constrained);
}
#endif

// *************************************************************************
TEST(TestDoubleDifferenceCarrierPhaseFactor, equals) {
  const auto makeFactor = [](double wavelength) {
    DoubleDifferenceCarrierPhaseFactor factor(0);
    factor.add(1, {{wavelength, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                   100.0 - 99.0, 0.0});
    factor.add(
        2, {{wavelength, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
            80.0 - 79.0, 1.0});
    return factor;
  };
  const auto f1 = makeFactor(kLambdaL1);
  const auto f2 = makeFactor(kLambdaL1);
  const auto f3 = makeFactor(0.25);  // different wavelength

  CHECK(f1.equals(f2));
  CHECK(!f1.equals(f3));
}

// *************************************************************************
TEST(TestDoubleDifferenceCarrierPhaseFactor, print) {
  DoubleDifferenceCarrierPhaseFactor factor(0);
  factor.add(1, {{kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                 100.0 - 99.0, 0.0});
  factor.add(2,
             {{kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
              80.0 - 79.0, 1.0});
  factor.print("test ");
}

// *************************************************************************
// DoubleDifferenceCarrierPhaseFactorArm tests
// *************************************************************************
TEST(TestDoubleDifferenceCarrierPhaseFactorArm, Jacobians) {
  const Point3 leverArm(0.1, 0.0, -0.5);
  DoubleDifferenceCarrierPhaseFactorArm factor(0, gnss::LeverArm(leverArm));
  factor.add(1, {{kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                 25000000.0 - 24999500.0, 0.0});
  factor.add(2,
             {{kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
              22000000.0 - 21999800.0, 1.0});

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), dd::kTruePos));
  values.insert(1, 100.0);
  values.insert(2, 200.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestDoubleDifferenceCarrierPhaseFactorArm, EcefTnavJacobians) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Point3 leverArm(0.1, 0.0, -0.5);
  DoubleDifferenceCarrierPhaseFactorArm factor(
      0, gnss::LeverArm(leverArm, ecef_T_nav));
  factor.add(1, {{kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
                 25000000.0 - 24999500.0, 0.0});
  factor.add(2,
             {{kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
              22000000.0 - 21999800.0, 1.0});

  Values values;
  values.insert(0, Pose3(Rot3::RzRyRx(0.05, -0.03, 0.1),
                         Point3(10.0, 20.0, 5.0)));
  values.insert(1, 100.0);
  values.insert(2, 200.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-5);
}

// *************************************************************************
TEST(TestDoubleDifferenceCarrierPhaseFactorArm, ZeroLeverArm) {
  const gnss::Observation<gnss::DifferencedCarrierPhase> refObs(
      {kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
      25000000.0 - 24999500.0, 0.0);
  const gnss::Observation<gnss::DifferencedCarrierPhase> targetObs(
      {kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
      22000000.0 - 21999800.0, 1.0);
  DoubleDifferenceCarrierPhaseFactor factorPt(0);
  factorPt.add(1, refObs);
  factorPt.add(2, targetObs);
  DoubleDifferenceCarrierPhaseFactorArm factorArm(
      0, gnss::LeverArm(Point3::Zero()));
  factorArm.add(1, refObs);
  factorArm.add(2, targetObs);

  Values valuesPt, valuesArm;
  valuesPt.insert(0, dd::kTruePos);
  valuesPt.insert(1, 100.0);
  valuesPt.insert(2, 200.0);
  valuesArm.insert(0, Pose3(Rot3::Identity(), dd::kTruePos));
  valuesArm.insert(1, 100.0);
  valuesArm.insert(2, 200.0);
  const double errorPt = factorPt.unwhitenedError(valuesPt)[0];
  const double errorArm = factorArm.unwhitenedError(valuesArm)[0];
  EXPECT_DOUBLES_EQUAL(errorPt, errorArm, 1e-9);
}

// *************************************************************************
TEST(TestDoubleDifferenceCarrierPhaseFactorArm, EcefTnavConsistency) {
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const Pose3 nav_T_body(Rot3::RzRyRx(0.05, -0.03, 0.1),
                          Point3(10.0, 20.0, 5.0));
  const Pose3 ecef_T_body = ecef_T_nav.compose(nav_T_body);
  const Point3 leverArm(0.1, 0.0, -0.5);
  const gnss::Observation<gnss::DifferencedCarrierPhase> refObs(
      {kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov},
      25000000.0 - 24999500.0, 0.0);
  const gnss::Observation<gnss::DifferencedCarrierPhase> targetObs(
      {kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
      22000000.0 - 21999800.0, 1.0);

  DoubleDifferenceCarrierPhaseFactorArm factorEcef(0, gnss::LeverArm(leverArm));
  factorEcef.add(1, refObs);
  factorEcef.add(2, targetObs);
  DoubleDifferenceCarrierPhaseFactorArm factorNav(
      0, gnss::LeverArm(leverArm, ecef_T_nav));
  factorNav.add(1, refObs);
  factorNav.add(2, targetObs);

  Values valuesEcef, valuesNav;
  valuesEcef.insert(0, ecef_T_body);
  valuesEcef.insert(1, 100.0);
  valuesEcef.insert(2, 200.0);
  valuesNav.insert(0, nav_T_body);
  valuesNav.insert(1, 100.0);
  valuesNav.insert(2, 200.0);
  const double errorEcef = factorEcef.unwhitenedError(valuesEcef)[0];
  const double errorNav = factorNav.unwhitenedError(valuesNav)[0];
  EXPECT_DOUBLES_EQUAL(errorEcef, errorNav, 1e-6);
}

// *************************************************************************
TEST(TestDoubleDifferenceCarrierPhaseFactorArm, equals) {
  const Point3 leverArm(0.1, 0.0, -0.5);
  const Pose3 ecef_T_nav = tokyo::ecefTnav();
  const gnss::Observation<gnss::DifferencedCarrierPhase> refObs(
      {kLambdaL1, dd::kBasePos, dd::kSatRefBase, dd::kSatRefRov}, 100.0 - 99.0,
      0.0);
  const gnss::Observation<gnss::DifferencedCarrierPhase> targetObs(
      {kLambdaL1, dd::kBasePos, dd::kSatTargetBase, dd::kSatTargetRov},
      80.0 - 79.0, 1.0);

  DoubleDifferenceCarrierPhaseFactorArm f1(0, gnss::LeverArm(leverArm));
  f1.add(1, refObs);
  f1.add(2, targetObs);
  DoubleDifferenceCarrierPhaseFactorArm f2(
      0, gnss::LeverArm(leverArm, ecef_T_nav));
  f2.add(1, refObs);
  f2.add(2, targetObs);

  CHECK(!f1.equals(f2));
  CHECK(f1.equals(f1));
  CHECK(f2.equals(f2));
}

// *************************************************************************
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
// *************************************************************************
