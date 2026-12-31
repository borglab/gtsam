/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testGnssObservationFactor.cpp
// Joint code and carrier phase tests. Author: GTSAM contributors.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/gnss/CarrierPhaseFactor.h>
#include <gtsam/gnss/GnssObservationFactor.h>
#include <gtsam/gnss/PseudorangeFactor.h>
#include <gtsam/gnss/tests/gnssTestHelpers.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <limits>

using namespace gtsam;

/* ************************************************************************* */
namespace satellite {
constexpr double l1 = gnss::frequency(gnss::CdmaSignal::GpsL1);
constexpr double l2 = gnss::frequency(gnss::CdmaSignal::GpsL2);
constexpr double gamma = (l1 / l2) * (l1 / l2);
constexpr double clock = 1.2e-5;
const Point3 position{15600000, 7540000, 20140000};

Values receiver() {
  Values values;
  values.insert(0, Point3{1840000, -5440000, 2750000});
  values.insert(1, 3e-6);
  values.insert(2, 0.16);
  values.insert(3, 4.8);
  values.insert(4, 123.5);
  return values;
}

// Missing L2 code leaves the L2 phase intact, with the same PPP prediction.
TEST(GnssObservationFactor, PartialPpp) {
  const Values values = receiver();
  GnssObservationFactor joint(0, 1, position, clock);
  joint.setTroposphere(2, 1.4);
  joint.setIonosphere(3);
  joint.addPseudorange(l1, 2.2e7, 1.5);
  joint.addCarrierPhase(l2, 4, 2.2e7 + 15, 0.03);

  UndifferencedPseudorangeFactor code(0, 1, 2);
  code.add(3,
           gnss::AtmosphericPseudorange(gnss::Pseudorange(position, clock), 1.4,
                                        1.0),
           2.2e7, 1.5);
  UndifferencedCarrierPhaseFactor phase(0, 1, 2);
  phase.add(
      3, 4,
      gnss::AtmosphericCarrierPhase(
          gnss::CarrierPhase(gnss::C_LIGHT / l2, position, clock), 1.4, gamma),
      2.2e7 + 15, 0.03);
  const Vector2 expected{code.unwhitenedError(values)(0),
                         phase.unwhitenedError(values)(0)};
  EXPECT(assert_equal(Vector(expected), joint.unwhitenedError(values), 1e-8));
  EXPECT(joint.observationKeys(0).empty());
  EXPECT(joint.observationKeys(1) == KeyVector{4});
  EXPECT(joint.epoch().model(1).phase);
  EXPECT_DOUBLES_EQUAL(l2, joint.epoch().model(1).frequency, 0.0);
  EXPECT_CORRECT_FACTOR_JACOBIANS(joint, values, 1e-3, 1e-4);
}

// Each bias has one column even when several bands share it.
TEST(GnssObservationFactor, SharedCorrections) {
  Values values = receiver();
  values.insert(5, 2e-8);
  values.insert(6, 0.6);
  values.insert(7, -6.2);
  values.insert(8, 0.3);
  const double common =
      gnss::Pseudorange(position, clock)(values.at<Point3>(0), 3e-6 + 2e-8) +
      1.4 * 0.16 - 0.6;
  GnssObservationFactor factor(0, 1, position, clock);
  factor.setInterSystemBias(5);
  factor.setSatelliteCorrection(6);
  factor.setIonosphere(3, l2);
  factor.setTroposphere(2, 1.4);
  factor.addPseudorange(l1, common + 4.8 / gamma + 0.3);
  factor.addBias(0, 8);
  factor.addPseudorange(l2, common + 4.8 - 6.2 - 0.6, 1., 7);
  factor.addBias(1, 8, -2.0);
  factor.addCarrierPhase(l2, 4, common - 4.8 + gnss::C_LIGHT / l2 * 123.5);
  EXPECT_LONGS_EQUAL(9, factor.size());
  EXPECT_LONGS_EQUAL(3, factor.dim());
  EXPECT(factor.observationKeys(1) == KeyVector({8, 7}));
  EXPECT(factor.unwhitenedError(values).norm() < 1e-7);
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-3, 1e-4);
}

// A full covariance in row order gives the same cost as direct whitening.
TEST(GnssObservationFactor, CorrelatedCodeAndPhase) {
  const Values values = receiver();
  const double r =
      gnss::Pseudorange(position, clock)(values.at<Point3>(0), 3e-6);
  GnssObservationFactor factor(0, 1, position, clock);
  factor.addPseudorange(l1, r - 2.0);
  factor.addCarrierPhase(l1, 4, r + gnss::C_LIGHT / l1 * 123.5 + 0.03);
  const Matrix2 covariance{{4., 0.04}, {0.04, 0.0016}};
  auto correlated = factor.cloneWithNewNoiseModel(
      noiseModel::Gaussian::Covariance(covariance));
  const Vector2 e{2., -0.03};
  EXPECT_DOUBLES_EQUAL(0.5 * e.dot(covariance.inverse() * e),
                       correlated->error(values), 1e-6);
  EXPECT(!factor.equals(*correlated));
  const auto& copy = dynamic_cast<const GnssObservationFactor&>(*correlated);
  EXPECT_LONGS_EQUAL(2, copy.epoch().size());
  EXPECT_CORRECT_FACTOR_JACOBIANS(copy, values, 1e-3, 1e-4);
}

// Local and ECEF variants agree at the rotated antenna, including pose
// derivatives.
TEST(GnssObservationFactorArm, FramesAndJacobians) {
  const Pose3 frame = gnss_test::tokyo::ecefTnav();
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.3, 0.7), Point3{5., -4., 3.});
  const gnss::LeverArm arm(Point3{0.4, 0.2, -0.9});
  GnssObservationFactorArm local(5, 1, position, clock, arm, frame);
  GnssObservationFactorArm global(5, 1, position, clock, arm);
  GnssObservationFactor point(0, 1, position, clock, frame);
  Values values = receiver();
  values.update(0, arm(pose));
  values.insert(5, pose);
  for (GnssObservationFactor* f :
       std::vector<GnssObservationFactor*>{&local, &global, &point}) {
    f->setIonosphere(3);
    f->addPseudorange(l2, 2.4e7);
    f->addCarrierPhase(l1, 4, 2.4e7);
  }
  const Vector expected = point.unwhitenedError(values);
  EXPECT(assert_equal(expected, local.unwhitenedError(values), 1e-8));
  EXPECT_CORRECT_FACTOR_JACOBIANS(local, values, 1e-3, 1e-4);
  values.update(5, frame * pose);
  EXPECT(assert_equal(expected, global.unwhitenedError(values), 1e-8));
  EXPECT_CORRECT_FACTOR_JACOBIANS(global, values, 1e-3, 1e-4);
  EXPECT(global.equals(*global.clone()));
}

// Reject mistakes without inserting a row or an extra scalar key.
TEST(GnssObservationFactor, InvalidInputsAndClones) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CHECK_EXCEPTION(GnssObservationFactor(0, 0, position), std::invalid_argument);
  CHECK_EXCEPTION(GnssObservationFactor(0, 1, position, nan),
                  std::invalid_argument);
  GnssObservationFactor f(0, 1, position);
  EXPECT_LONGS_EQUAL(0, f.unwhitenedError(Values()).size());
  CHECK_EXCEPTION(f.setIonosphere(2, -1), std::invalid_argument);
  CHECK_EXCEPTION(f.setTroposphere(2, nan), std::invalid_argument);
  f.setIonosphere(2);
  CHECK_EXCEPTION(f.setIonosphere(3), std::invalid_argument);
  CHECK_EXCEPTION(f.setInterSystemBias(2), std::invalid_argument);
  CHECK_EXCEPTION(f.addPseudorange(0, 1), std::invalid_argument);
  CHECK_EXCEPTION(f.addPseudorange(l1, nan), std::invalid_argument);
  CHECK_EXCEPTION(f.addCarrierPhase(l2, 3, 1, 0), std::invalid_argument);
  CHECK_EXCEPTION(f.addCarrierPhase(l2, 2, 1), std::invalid_argument);
  f.addPseudorange(l1, 1., 2., 3);
  CHECK_EXCEPTION(f.setSatelliteCorrection(4), std::logic_error);
  CHECK_EXCEPTION(f.addCarrierPhase(l2, 3, 1), std::invalid_argument);
  CHECK_EXCEPTION(f.addBias(0, 3), std::invalid_argument);
  CHECK_EXCEPTION(f.addBias(1, 4), std::out_of_range);
  CHECK_EXCEPTION(f.addBias(0, 4, 0), std::invalid_argument);
  CHECK_EXCEPTION(f.observationKeys(1), std::out_of_range);
  EXPECT_LONGS_EQUAL(1, f.dim());
  EXPECT_LONGS_EQUAL(4, f.size());
  auto copy = std::dynamic_pointer_cast<GnssObservationFactor>(f.clone());
  EXPECT(f.equals(*copy));
  CHECK_EXCEPTION(copy->addPseudorange(l1, 1), std::logic_error);
  CHECK_EXCEPTION(copy->addBias(0, 4), std::logic_error);
}
}  // namespace satellite
/* ************************************************************************* */

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
