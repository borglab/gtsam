/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * File:    testSerializationGnss.cpp
 * Purpose: Serialization tests for GNSS
 * Author:  Luca Carlone
 * Author:  Frank Dellaert
 * Author:  Richard Roberts
 * Author:  Stephen Williams
 * Author:  Varun Agrawal
 * Date:    February 2022
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/serializationTestHelpers.h>
#include <gtsam/gnss/CarrierPhaseFactor.h>
#include <gtsam/gnss/DopplerFactor.h>
#include <gtsam/gnss/GPSFactor.h>
#include <gtsam/gnss/PseudorangeFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <sstream>
#include <vector>

using namespace gtsam;
using namespace gtsam::serializationTestHelpers;

BOOST_CLASS_EXPORT_GUID(noiseModel::Constrained, "gtsam_noiseModel_Constrained")
BOOST_CLASS_EXPORT_GUID(noiseModel::Diagonal, "gtsam_noiseModel_Diagonal")
BOOST_CLASS_EXPORT_GUID(noiseModel::Gaussian, "gtsam_noiseModel_Gaussian")
BOOST_CLASS_EXPORT_GUID(noiseModel::Unit, "gtsam_noiseModel_Unit")
BOOST_CLASS_EXPORT_GUID(noiseModel::Isotropic, "gtsam_noiseModel_Isotropic")
BOOST_CLASS_EXPORT_GUID(noiseModel::Robust, "gtsam_noiseModel_Robust")
BOOST_CLASS_EXPORT_GUID(noiseModel::mEstimator::Huber,
                        "gtsam_noiseModel_mEstimator_Huber")
BOOST_CLASS_EXPORT_GUID(SharedNoiseModel, "gtsam_SharedNoiseModel")
BOOST_CLASS_EXPORT_GUID(SharedDiagonal, "gtsam_SharedDiagonal")

/* ************************************************************************* */
// Reject both the mode-bearing and pre-frame layouts before reading any payload.
TEST(GnssMeasurementBatch, RejectsOldClockBatchArchives) {
  std::istringstream input;
  boost::archive::text_iarchive archive(input, boost::archive::no_header);
  const auto check = [&](auto factor, unsigned int modeVersion) {
    for (unsigned int oldVersion : {modeVersion, modeVersion + 1}) {
      CHECK_EXCEPTION(
          boost::serialization::access::serialize(archive, factor, oldVersion),
          std::invalid_argument);
      EXPECT(input.good());
    }
  };
  check(DoubleDifferencePseudorangeFactor(), 4);
  check(DoubleDifferencePseudorangeFactorArm(), 4);
  check(DoubleDifferenceCarrierPhaseFactor(), 7);
  check(DoubleDifferenceCarrierPhaseFactorArm(), 7);
  check(SatelliteDifferencePseudorangeFactor(), 1);
  check(SatelliteDifferencePseudorangeFactorArm(), 1);
  check(SatelliteDifferenceCarrierPhaseFactor(), 1);
  check(SatelliteDifferenceCarrierPhaseFactorArm(), 1);
  check(SingleDifferenceDopplerFactor(), 2);
  check(SingleDifferenceDopplerFactorArm(), 2);
}

/* ************************************************************************* */
// GPS lever-arm factors: verify the measurement (nT_) and lever arm (bL_)
// survive an obj/XML/binary serialization round-trip.
TEST(GPSFactorArm, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(3, 0.25);
  GPSFactorArm factor(0, Point3(1.0, 2.0, 3.0), Point3(0.1, 0.2, 0.3), model);
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));
}

/* ************************************************************************* */
// Preserves the pose and antenna calibration keys.
TEST(GPSFactorArmCalib, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(3, 0.25);
  GPSFactorArmCalib factor(0, 1, Point3(1.0, 2.0, 3.0), model);
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));
}

/* ************************************************************************* */
// Preserves the known antenna offset on a navigation state.
TEST(GPSFactor2Arm, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(3, 0.25);
  GPSFactor2Arm factor(0, Point3(1.0, 2.0, 3.0), Point3(0.1, 0.2, 0.3), model);
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));
}

/* ************************************************************************* */
// Preserves the navigation state and antenna calibration keys.
TEST(GPSFactor2ArmCalib, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(3, 0.25);
  GPSFactor2ArmCalib factor(0, 1, Point3(1.0, 2.0, 3.0), model);
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));
}

/* ************************************************************************* */
// GNSS factors: verify the measurement and geometry members survive an
// obj/XML/binary serialization round-trip. (The base object is serialized with
// a tag valid for XML archives.)
namespace {
const Point3 kSat1(1.5e7, -1.2e7, 2.0e7);
const Point3 kSat2(1.6e7, -1.1e7, 2.1e7);
const Point3 kSat3(1.4e7, -1.3e7, 1.9e7);
const Point3 kSat4(1.7e7, -1.0e7, 2.2e7);
const Point3 kBase(-2.69e6, -4.29e6, 3.86e6);
const Point3 kLever(0.10, 0.20, 0.30);
// Reusing a Doppler arm must preserve its full state on position factors.
const gnss::LeverArm kArm(kLever, Vector3(0.02, -0.05, 0.1));
const double kPr = 2.1e7, kLam = 0.19;
}  // namespace

/* ************************************************************************* */
// Restores a code observation with a satellite clock correction.
TEST(PseudorangeFactor, Serialization) {
  PseudorangeFactor f(0, 1);
  f.add({kSat1, 1e-4}, kPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Keeps the antenna geometry with the code observation.
TEST(PseudorangeFactorArm, Serialization) {
  PseudorangeFactorArm f(0, 1, kArm);
  f.add({kSat1, 1e-4}, kPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Verifies Boost serialization of Differential/ReceiverDiff/SatDiff/DD
// Pseudorange*.
TEST(DifferentialPseudorangeFactor, Serialization) {
  DifferentialPseudorangeFactor f(0, 1);
  f.add(2, {kSat1, 1e-4}, kPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
  ReceiverDifferencePseudorangeFactor sf(0, 1);
  SatelliteDifferencePseudorangeFactor satellite(0);
  DoubleDifferencePseudorangeFactor srf(0);
  const gnss::Pseudorange raw1(kSat1, 1e-4), raw2(kSat2, 1e-4);
  const gnss::DifferencedPseudorange first(kBase, kSat1, kSat1),
      second(kBase, kSat2, kSat2);
  sf.add(first, -1., 0.5);
  sf.add(second, -1., 0.6);
  satellite.add(5, raw1, kPr, 0.5);
  satellite.add(6, raw2, kPr + 2.0, 0.6);
  srf.add(first, -1., 0.5);
  srf.add(second, -1., 0.6);
  EXPECT(equalsObj(sf));
  EXPECT(equalsXML(sf));
  EXPECT(equalsBinary(sf));
  EXPECT(equalsObj(satellite));
  EXPECT(equalsXML(satellite));
  EXPECT(equalsBinary(satellite));
  EXPECT(equalsObj(srf));
  EXPECT(equalsXML(srf));
  EXPECT(equalsBinary(srf));
}

/* ************************************************************************* */
// Verifies Boost serialization of Differential/ReceiverDiff/SatDiff/DD
// Pseudorange*Arm.
TEST(DifferentialPseudorangeFactorArm, Serialization) {
  DifferentialPseudorangeFactorArm f(0, 1, kArm);
  f.add(2, {kSat1, 1e-4}, kPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
  ReceiverDifferencePseudorangeFactorArm sf(0, 1, kArm);
  SatelliteDifferencePseudorangeFactorArm satellite(0, kArm);
  DoubleDifferencePseudorangeFactorArm srf(0, kArm);
  const gnss::Pseudorange raw1(kSat1, 1e-4), raw2(kSat2, 1e-4);
  const gnss::DifferencedPseudorange first(kBase, kSat1, kSat1),
      second(kBase, kSat2, kSat2);
  sf.add(first, -1., 0.5);
  sf.add(second, -1., 0.6);
  satellite.add(5, raw1, kPr, 0.5);
  satellite.add(6, raw2, kPr + 2.0, 0.6);
  srf.add(first, -1., 0.5);
  srf.add(second, -1., 0.6);
  EXPECT(equalsObj(sf));
  EXPECT(equalsXML(sf));
  EXPECT(equalsBinary(sf));
  EXPECT(equalsObj(satellite));
  EXPECT(equalsXML(satellite));
  EXPECT(equalsBinary(satellite));
  EXPECT(equalsObj(srf));
  EXPECT(equalsXML(srf));
  EXPECT(equalsBinary(srf));
}

/* ************************************************************************* */
// Verifies Boost serialization of Differential/ReceiverDiff/SatDiff/DD
// CarrierPhase*.
TEST(DifferentialCarrierPhaseFactor, Serialization) {
  DifferentialCarrierPhaseFactor df(0, 1);
  DifferentialCarrierPhaseFactorArm dfa(0, 1, kArm);
  ReceiverDifferenceCarrierPhaseFactor sf(0, 1);
  ReceiverDifferenceCarrierPhaseFactorArm sfa(0, 1, kArm);
  SatelliteDifferenceCarrierPhaseFactor satellite(0);
  SatelliteDifferenceCarrierPhaseFactorArm satelliteArm(0, kArm);
  DoubleDifferenceCarrierPhaseFactor srf(0);
  DoubleDifferenceCarrierPhaseFactorArm srfa(0, kArm);
  for (Key i = 0; i < 2; ++i) {
    const auto& sat = i == 0 ? kSat1 : kSat2;
    const double sigma = 0.005 + 0.001 * i;
    const gnss::CarrierPhase raw(0.19, sat, 1e-4);
    df.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    dfa.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    satellite.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    satelliteArm.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    const gnss::DifferencedCarrierPhase diff(0.19, kBase, sat, sat);
    sf.add(10 + i, diff, -1., sigma);
    sfa.add(10 + i, diff, -1., sigma);
    srf.add(10 + i, diff, -1., sigma);
    srfa.add(10 + i, diff, -1., sigma);
  }
  EXPECT(equalsObj(df));
  EXPECT(equalsXML(df));
  EXPECT(equalsBinary(df));
  EXPECT(equalsObj(dfa));
  EXPECT(equalsXML(dfa));
  EXPECT(equalsBinary(dfa));
  EXPECT(equalsObj(sf));
  EXPECT(equalsXML(sf));
  EXPECT(equalsBinary(sf));
  EXPECT(equalsObj(satellite));
  EXPECT(equalsXML(satellite));
  EXPECT(equalsBinary(satellite));
  EXPECT(equalsObj(satelliteArm));
  EXPECT(equalsXML(satelliteArm));
  EXPECT(equalsBinary(satelliteArm));
  EXPECT(equalsObj(sfa));
  EXPECT(equalsXML(sfa));
  EXPECT(equalsBinary(sfa));
  EXPECT(equalsObj(srf));
  EXPECT(equalsXML(srf));
  EXPECT(equalsBinary(srf));
  EXPECT(equalsObj(srfa));
  EXPECT(equalsXML(srfa));
  EXPECT(equalsBinary(srfa));
}

/* ************************************************************************* */
// Verifies that Huber loss and an ECEF navigation frame survive serialization
// for all sixteen differential GNSS factor variants.
TEST(DifferentialGnssFactor, SerializationRoundTrip) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);
  const Pose3 ecef_T_nav(Rot3::RzRyRx(0.1, -0.2, 0.3), kBase);
  const gnss::LeverArm arm(Point3(0.3, -0.1, 0.5));

  DifferentialPseudorangeFactor diffCode(1, 2, huber);
  DifferentialPseudorangeFactorArm diffCodeArm(1, 2, arm, ecef_T_nav, huber);
  ReceiverDifferencePseudorangeFactor smartCode(1, 2, huber);
  ReceiverDifferencePseudorangeFactorArm smartCodeArm(1, 2, arm, ecef_T_nav, huber);
  SatelliteDifferencePseudorangeFactor satCode(1, huber);
  SatelliteDifferencePseudorangeFactorArm satCodeArm(1, arm, ecef_T_nav, huber);
  DoubleDifferencePseudorangeFactor smarterCode(1, huber);
  DoubleDifferencePseudorangeFactorArm smarterCodeArm(1, arm, ecef_T_nav, huber);
  DifferentialCarrierPhaseFactor diffPhase(1, 2, huber);
  DifferentialCarrierPhaseFactorArm diffPhaseArm(1, 2, arm, ecef_T_nav, huber);
  ReceiverDifferenceCarrierPhaseFactor smartPhase(1, 2, huber);
  ReceiverDifferenceCarrierPhaseFactorArm smartPhaseArm(1, 2, arm, ecef_T_nav, huber);
  SatelliteDifferenceCarrierPhaseFactor satPhase(1, huber);
  SatelliteDifferenceCarrierPhaseFactorArm satPhaseArm(1, arm, ecef_T_nav, huber);
  DoubleDifferenceCarrierPhaseFactor smarterPhase(1, huber);
  DoubleDifferenceCarrierPhaseFactorArm smarterPhaseArm(1, arm, ecef_T_nav, huber);
  for (Key i = 0; i < 2; ++i) {
    const auto& sat = i == 0 ? kSat1 : kSat2;
    const double pr = kPr + 1e6 * i;
    const double difference = i == 0 ? 12.0 : -4.0;
    const gnss::Pseudorange rawCode(sat, 0.0);
    const gnss::CarrierPhase rawPhase(kLam, sat, 0.0);
    diffCode.add(5 + i, rawCode, pr, 0.5);
    diffCodeArm.add(5 + i, rawCode, pr, 0.5);
    satCode.add(5 + i, rawCode, pr, 0.5);
    satCodeArm.add(5 + i, rawCode, pr, 0.5);
    diffPhase.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    diffPhaseArm.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    satPhase.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    satPhaseArm.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    const gnss::DifferencedPseudorange code(kBase, sat, sat);
    const gnss::DifferencedCarrierPhase phase(kLam, kBase, sat, sat);
    smartCode.add(code, difference, 0.5);
    smartCodeArm.add(code, difference, 0.5);
    smarterCode.add(code, difference, 0.5);
    smarterCodeArm.add(code, difference, 0.5);
    smartPhase.add(10 + i, phase, difference, 0.01);
    smartPhaseArm.add(10 + i, phase, difference, 0.01);
    smarterPhase.add(10 + i, phase, difference, 0.01);
    smarterPhaseArm.add(10 + i, phase, difference, 0.01);
  }
  EXPECT(equalsObj(diffCode));
  EXPECT(equalsObj(diffCodeArm));
  EXPECT(equalsObj(smartCode));
  EXPECT(equalsObj(smartCodeArm));
  EXPECT(equalsObj(satCode));
  EXPECT(equalsObj(satCodeArm));
  EXPECT(equalsObj(smarterCode));
  EXPECT(equalsObj(smarterCodeArm));
  EXPECT(equalsObj(diffPhase));
  EXPECT(equalsObj(diffPhaseArm));
  EXPECT(equalsObj(smartPhase));
  EXPECT(equalsObj(smartPhaseArm));
  EXPECT(equalsObj(satPhase));
  EXPECT(equalsObj(satPhaseArm));
  EXPECT(equalsObj(smarterPhase));
  EXPECT(equalsObj(smarterPhaseArm));
}

/* ************************************************************************* */
// Cached base geometry and correlated weights survive serialization.
TEST(DoubleDifferencePseudorangeFactor, BatchedSerialization) {
  const gnss::DifferencedPseudorange ref(kBase, kSat2, kSat1);
  const gnss::DifferencedPseudorange target(kBase, kSat4, kSat3);
  DoubleDifferencePseudorangeFactor point(0);
  point.add(ref, -1, 1.5);
  point.add(target, -2);
  point.add(ref, -1, 1.5);
  DoubleDifferencePseudorangeFactorArm arm(0, kArm);
  arm.add(ref, -1, 1.5);
  arm.add(target, -2);
  arm.add(ref, -1, 1.5);
  gnss::DifferencedPseudorange restored;
  roundtrip(ref, restored);
  EXPECT(ref.equals(restored, 1e-9));
  EXPECT(equalsObj(point));
  EXPECT(equalsXML(point));
  EXPECT(equalsBinary(point));
  EXPECT(equalsObj(arm));
  EXPECT(equalsXML(arm));
  EXPECT(equalsBinary(arm));
}

/* ************************************************************************* */
// Per-satellite weights keep the sigma of every observation.
TEST(DoubleDifferencePseudorangeFactor, SatelliteWeightsSerialization) {
  const auto huber = noiseModel::mEstimator::Huber::Create(
      1.345, noiseModel::mEstimator::Base::Scalar);
  DoubleDifferencePseudorangeFactor f(0, huber);
  f.add({kBase, kSat1, kSat1}, -1.0, 1.5);
  f.add({kBase, kSat2, kSat2}, -2.0, 0.5);
  f.add({kBase, kSat3, kSat3}, 30.0, 0.8);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Restores the reference and target code measurements.
TEST(DoubleDifferencePseudorangeFactor, Serialization) {
  DoubleDifferencePseudorangeFactor f(0);
  f.add({kBase, kSat3, kSat1}, -1.0, 0.0);
  f.add({kBase, kSat4, kSat2}, -1.0, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Keeps the antenna offset with both differenced observations.
TEST(DoubleDifferencePseudorangeFactorArm, Serialization) {
  DoubleDifferencePseudorangeFactorArm f(0, kArm);
  f.add({kBase, kSat3, kSat1}, -1.0, 0.0);
  f.add({kBase, kSat4, kSat2}, -1.0, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Restores the wavelength and ambiguity key with the phase observation.
TEST(CarrierPhaseFactor, Serialization) {
  CarrierPhaseFactor f(0, 1);
  f.add(2, {kLam, kSat1, 1e-4}, kPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Keeps the antenna geometry with the phase and ambiguity key.
TEST(CarrierPhaseFactorArm, Serialization) {
  CarrierPhaseFactorArm f(0, 1, kArm);
  f.add(2, {kLam, kSat1, 1e-4}, kPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/* ************************************************************************* */
// Round-tripping a deprecated constructor preserves its unit ambiguity slope.
TEST(CarrierPhaseFactor, LegacyMeterSerialization) {
  const CarrierPhaseFactor input(0, 1, 2, kPr, kSat1, 1e-4,
                                 noiseModel::Isotropic::Sigma(1, 0.5));
  CarrierPhaseFactor restored;
  roundtrip(input, restored);
  Values values;
  values.insert(0, Point3(0.0, 0.0, 0.0));
  values.insert(1, 0.0);
  values.insert(2, 3.0);
  std::vector<Matrix> H(3);
  restored.unwhitenedError(values, H);
  EXPECT_DOUBLES_EQUAL(1.0, H[2](0, 0), 1e-12);
}
#endif

/* ************************************************************************* */
// Restored reference and target observations give the same phase residual.
TEST(DoubleDifferenceCarrierPhaseFactor, Serialization) {
  DoubleDifferenceCarrierPhaseFactor f(0);
  f.add(1, {kLam, kBase, kSat3, kSat1}, -1.0, 0.0);
  f.add(2, {kLam, kBase, kSat4, kSat2}, -1.0, 0.5);
  DoubleDifferenceCarrierPhaseFactor restored;
  roundtrip(f, restored);
  Values values;
  values.insert(0, Point3(kBase + kLever));
  values.insert(1, 3.0);
  values.insert(2, -4.0);
  EXPECT(assert_equal(f.unwhitenedError(values),
                      restored.unwhitenedError(values)));
  EXPECT(assert_equal(f, restored));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Preserves both ambiguity keys and the fixed antenna geometry.
TEST(DoubleDifferenceCarrierPhaseFactorArm, Serialization) {
  DoubleDifferenceCarrierPhaseFactorArm f(0, kArm);
  f.add(1, {kLam, kBase, kSat3, kSat1}, -1.0, 0.0);
  f.add(2, {kLam, kBase, kSat4, kSat2}, -1.0, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Restores a range rate observation with satellite velocity and drift.
TEST(DopplerFactor, Serialization) {
  DopplerFactor f(0, 1, 2, 1.0);
  f.add({kSat1, Point3(-1200, 2400, 800), kBase, 1.2e-9}, 1500.0 * kLam, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Preserves the body rate used to compute the antenna velocity.
TEST(DopplerFactorArm, Serialization) {
  DopplerFactorArm f(0, 1, 2, 3,
                     gnss::LeverArm(kLever, Point3(0.02, -0.05, 0.1)), 1.0);
  f.add({kSat1, Point3(-1200, 2400, 800), kBase, 1.2e-9}, 1500.0 * kLam, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Restores the transform from the navigation frame to ECEF.
TEST(DopplerFactorArm, SerializationNavFrame) {
  DopplerFactorArm f(0, 1, 2, 3,
                     gnss::LeverArm(kLever, Point3(0.02, -0.05, 0.1)), 1.0,
                     Pose3(Rot3::RzRyRx(0.1, 0.4, -0.7), kBase));
  f.add({kSat1, Point3(-1200, 2400, 800), kBase, 1.2e-9}, 1500.0 * kLam, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Undifferenced (PPP) GNSS factors: verify the measurement, geometry and
// tropo/iono coefficients survive an obj/XML/binary serialization round-trip.
namespace {
const Point3 kUSat(1.5e7, -1.2e7, 2.0e7);
const double kUPr = 2.1e7, kUmw = 3.2, kUmu = 1.55, kULam = 0.19;
}  // namespace

/* ************************************************************************* */
// Keeps the atmospheric corrections with the code measurement.
TEST(UndifferencedPseudorangeFactor, Serialization) {
  UndifferencedPseudorangeFactor f(0, 1, 2);
  f.add(3, gnss::AtmosphericPseudorange{{kUSat, 1e-4}, kUmw, kUmu}, kUPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Keeps the antenna offset and atmospheric corrections together.
TEST(UndifferencedPseudorangeFactorArm, Serialization) {
  UndifferencedPseudorangeFactorArm f(0, 1, 2, kArm);
  f.add(3, gnss::AtmosphericPseudorange{{kUSat, 1e-4}, kUmw, kUmu}, kUPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Preserves the phase and atmospheric correction keys.
TEST(UndifferencedCarrierPhaseFactor, Serialization) {
  UndifferencedCarrierPhaseFactor f(0, 1, 2);
  f.add(3, 4, gnss::AtmosphericCarrierPhase{{kULam, kUSat, 1e-4}, kUmw, -kUmu},
        kUPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Restores the antenna offset with the corrected phase measurement.
TEST(UndifferencedCarrierPhaseFactorArm, Serialization) {
  UndifferencedCarrierPhaseFactorArm f(0, 1, 2, kArm);
  f.add(3, 4, gnss::AtmosphericCarrierPhase{{kULam, kUSat, 1e-4}, kUmw, -kUmu},
        kUPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Round-trip shared keys, repeated row keys and the DD reference covariance.
TEST(GnssMeasurementBatch, Serialization) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);
  CarrierPhaseFactor phase(0, 1, huber);
  CarrierPhaseFactorArm phaseArm(0, 1, kArm);
  UndifferencedPseudorangeFactor code(0, 1, 2, huber);
  UndifferencedPseudorangeFactorArm codeArm(0, 1, 2, kArm);
  UndifferencedCarrierPhaseFactor pppPhase(0, 1, 2);
  UndifferencedCarrierPhaseFactorArm pppPhaseArm(0, 1, 2, kArm);
  const gnss::DifferencedCarrierPhase reference(kLam, kBase, kSat3, kSat1);
  DoubleDifferenceCarrierPhaseFactor dd(0);
  dd.add(1, reference, 11.0, 0.5);
  DoubleDifferenceCarrierPhaseFactorArm ddArm(0, kArm);
  ddArm.add(1, reference, 11.0, 0.5);
  for (Key ambiguity : {4, 5}) {
    phase.add(ambiguity, {kLam, kSat1, 1e-4}, kPr, 0.5);
    phaseArm.add(ambiguity, {kLam, kSat1, 1e-4}, kPr, 0.5);
    code.add(3, gnss::AtmosphericPseudorange{{kSat2, 1e-4}, kUmw, kUmu}, kUPr,
             0.4);
    codeArm.add(3, gnss::AtmosphericPseudorange{{kSat2, 1e-4}, kUmw, kUmu}, kUPr,
                0.4);
    pppPhase.add(3, ambiguity,
                 gnss::AtmosphericCarrierPhase{{kLam, kSat2, 1e-4}, kUmw, kUmu},
                 kUPr, 0.3);
    pppPhaseArm.add(
        3, ambiguity,
        gnss::AtmosphericCarrierPhase{{kLam, kSat2, 1e-4}, kUmw, kUmu}, kUPr,
        0.3);
    dd.add(ambiguity, {kLam, kBase, kSat4, kSat2}, 8.0, 0.2);
    ddArm.add(ambiguity, {kLam, kBase, kSat4, kSat2}, 8.0, 0.2);
  }
  const auto roundTrips = [](const auto& factor) {
    return equalsObj(factor) && equalsXML(factor) && equalsBinary(factor);
  };
  EXPECT(roundTrips(phase));
  EXPECT(roundTrips(phaseArm));
  EXPECT(roundTrips(code));
  EXPECT(roundTrips(codeArm));
  EXPECT(roundTrips(pppPhase));
  EXPECT(roundTrips(pppPhaseArm));
  EXPECT(roundTrips(dd));
  EXPECT(roundTrips(ddArm));
}

/* ************************************************************************* */
// Round-trips batched PseudorangeFactor and PseudorangeFactorArm with Huber.
TEST(PseudorangeFactor, BatchedSerialization) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);
  PseudorangeFactor f(0, 1, huber);
  f.add({Point3(-1.5e7, 2.0e7, 1.0e7), 1.2e-4}, 2.15e7, 1.5);
  f.add({Point3(-2.1e7, 1.1e7, 1.4e7), -0.8e-4}, 2.25e7, 2.0);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));

  const Pose3 ecef_T_nav(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1e6, 2e6, 3e6));
  PseudorangeFactorArm fArm(0, 1, gnss::LeverArm(Point3(0.2, -0.1, 0.5)),
                            ecef_T_nav, huber);
  for (size_t i = 0; i < f.epoch().size(); ++i)
    fArm.add(f.epoch().model(i), f.epoch().measured(i), f.epoch().sigma(i));
  EXPECT(equalsObj(fArm));
  EXPECT(equalsXML(fArm));
  EXPECT(equalsBinary(fArm));
}

/* ************************************************************************* */
// Bindings remain in add order even when columns are shared by multiple rows.
TEST(GnssMeasurementBatch, RestoreObservationKeys) {
  const gnss::CarrierPhase model(kLam, kSat1, 0.0);
  SatelliteDifferenceCarrierPhaseFactor batch(0), restored;
  batch.add(2, 3, model, kPr);
  batch.add(4, 5, model, kPr);
  batch.add(2, 5, model, kPr);
  roundtrip(batch, restored);
  EXPECT(restored.observationKeys(0) == KeyVector({2, 3}));
  EXPECT(restored.observationKeys(1) == KeyVector({4, 5}));
  EXPECT(restored.observationKeys(2) == KeyVector({2, 5}));
}

/* ************************************************************************* */
// Restored ordinary and reweighted clones both reject additions.
TEST(GnssMeasurementBatch, CompletedCloneRoundTrip) {
  const auto check = [&](auto batch, const auto& model) {
    batch.add(model, 1.0, 0.5);
    batch.add(model, 2.0, 1.5);
    using Factor = decltype(batch);
    Factor restored;
    const auto checkClone = [&](const NonlinearFactor::shared_ptr& copy) {
      const auto clone = std::dynamic_pointer_cast<Factor>(copy);
      CHECK(clone);
      roundtrip(*clone, restored);
      EXPECT(restored.equals(*clone));
      CHECK_EXCEPTION(restored.add(model, 3.0), std::logic_error);
    };
    checkClone(batch.clone());
    checkClone(
        batch.cloneWithNewNoiseModel(noiseModel::Unit::Create(batch.dim())));
    roundtrip(batch, restored);
    restored.add(model, 3.0);
    EXPECT_LONGS_EQUAL(3, restored.epoch().size());
  };
  const gnss::RangeRate rate(kSat1, Vector3(-1200, 2400, 800), kBase);
  check(PseudorangeFactor(0, 1), gnss::Pseudorange(kSat1, 0.0));
  check(DopplerFactor(0, 1, 2, 0.5), rate);
  check(DopplerFactorArm(0, 1, 2, 3, gnss::LeverArm(kBase), 0.5), rate);
  check(SingleDifferenceDopplerFactor(0), rate);
}

// A previous archive has only the active noise and the original input sigmas.
TEST(GnssMeasurementBatch, PreviousNoiseLayout) {
  const auto restore = [](PseudorangeFactor factor) {
    std::stringstream stream;
    {
      boost::archive::text_oarchive output(stream);
      boost::serialization::access::serialize(output, factor, 1);
    }
    PseudorangeFactor restored;
    boost::archive::text_iarchive input(stream);
    boost::serialization::access::serialize(input, restored, 1);
    return restored;
  };
  const gnss::Pseudorange model(kSat1, 0.0);
  PseudorangeFactor batch(0, 1, noiseModel::mEstimator::Huber::Create(1.0));
  batch.add(model, kPr, 2.0);
  batch.add(model, kPr, 2.0);
  auto original = restore(batch);
  original.add(model, kPr);
  const auto closed = std::dynamic_pointer_cast<PseudorangeFactor>(
      batch.cloneWithNewNoiseModel(noiseModel::Unit::Create(2)));
  auto restored = restore(*closed);
  CHECK_EXCEPTION(restored.add(model, kPr), std::logic_error);
  EXPECT(restored.equals(*closed));
}

/* ************************************************************************* */
// Restoring a local batch preserves its frame and original ECEF observations.
TEST(GnssFactors, LocalFrameWithoutArm) {
  const Pose3 nav(Rot3::RzRyRx(0.1, 0.2, 0.3), kBase);
  PseudorangeFactor code(0, 1, nav);
  code.add({kSat1, 1e-4}, kPr);
  EXPECT(equalsXML(code));
  CarrierPhaseFactor phase(0, 1, nav);
  phase.add(2, {kLam, kSat1, 1e-4}, kPr);
  EXPECT(equalsBinary(phase));
  DopplerFactor factor(0, 1, 2, 0.5, nav), restored;
  const gnss::RangeRate model(kSat1, Vector3(-1200, 2400, 800), kBase, 1e-9);
  factor.add(model, 100.0);
  roundtrip(factor, restored);
  EXPECT(factor.equals(restored));
  EXPECT(restored.epoch().model(0).equals(model));
  restored.add(model, 200.0);
  EXPECT(restored.epoch().model(0).equals(restored.epoch().model(1)));
}

// *************************************************************************
// Previous local Doppler archives stored the gradient in navigation
// coordinates.
TEST(DopplerFactor, RestoreNavigationGradients) {
  const Pose3 nav(Rot3::RzRyRx(0.1, 0.2, 0.3), kBase);
  const gnss::LeverArm arm(Point3(0.2, -0.1, 0.5));
  const gnss::RangeRate original(kSat1, Vector3(-1200, 2400, 800), kBase);
  auto prepared = original;
  prepared.velocityGradient =
      nav.rotation().unrotate(original.velocityGradient);
  const auto check = [&](auto factor, unsigned int version) {
    factor.add(prepared, 100.0, 0.5);
    std::stringstream stream;
    {
      boost::archive::text_oarchive output(stream);
      boost::serialization::access::serialize(output, factor, version);
    }
    decltype(factor) restored;
    boost::archive::text_iarchive input(stream);
    boost::serialization::access::serialize(input, restored, version);
    EXPECT(restored.epoch().model(0).equals(original));
    restored.add(original, 200.0);
    EXPECT(restored.epoch().model(1).equals(original));
  };
  check(DopplerFactor(0, 1, 2, 0.5, nav), 2);
  check(DopplerFactorArm(0, 1, 2, 3, arm, 0.5, nav), 1);
  check(SingleDifferenceDopplerFactor(0, nav), 4);
  check(SingleDifferenceDopplerFactorArm(0, 1, arm, nav), 4);
}

// *************************************************************************
// A restored local rate batch keeps its ECEF reference when adding targets.
TEST(SingleDifferenceDopplerFactor, LocalReferenceRoundTrip) {
  const Pose3 nav(Rot3::RzRyRx(0.1, 0.2, 0.3), kBase);
  SingleDifferenceDopplerFactor local(0, nav), restored, global(0);
  const Vector3 velocity(3.0, -2.0, 0.5);
  const Vector3 satVelocity(-1200, 2400, 800);
  const gnss::RangeRate reference(kSat1, satVelocity, kBase, 1e-9);
  local.add(reference, 100.0, 0.5);
  global.add(reference, 100.0, 0.5);
  roundtrip(local, restored);
  CHECK(restored.ecefTnav());
  EXPECT(nav.equals(*restored.ecefTnav()));
  EXPECT(restored.epoch().model(0).equals(reference));
  for (const auto& sat : {kSat2, kSat3}) {
    const gnss::RangeRate target(sat, satVelocity, kBase, 2e-9);
    restored.add(target, 200.0, 1.5);
    global.add(target, 200.0, 1.5);
  }
  Values values, ecef;
  values.insert(0, velocity);
  ecef.insert(0, nav.rotation().rotate(velocity));
  EXPECT_LONGS_EQUAL(2, restored.dim());
  EXPECT(assert_equal(global.unwhitenedError(ecef),
                      restored.unwhitenedError(values), 1e-10));
  EXPECT_DOUBLES_EQUAL(global.error(ecef), restored.error(values), 1e-8);
}

// *************************************************************************
// A standalone lever arm retains its rotational velocity.
TEST(GnssLeverArm, Serialization) {
  const gnss::LeverArm arm(Point3(0.2, -0.1, 0.5), Vector3(0.05, -0.02, 0.1));
  gnss::LeverArm restored;
  roundtrip(arm, restored);
  EXPECT(arm.equals(restored, 1e-12));
}

/* ************************************************************************* */
// Round-trips batched DopplerFactor and DopplerFactorArm with Huber.
TEST(DopplerFactor, BatchedSerialization) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.5);
  const Point3 rcvPos(-3.9e6, 3.3e6, 3.7e6);
  DopplerFactor f(0, 1, 2, 0.5, huber);
  f.add({Point3(-1.5e7, 2e7, 1e7), Point3(-1200, 2400, 800), rcvPos, 1.2e-9},
        1200 * 0.19029367, 0.05);
  f.add({Point3(-2.1e7, 1.1e7, 1.4e7), Point3(1800, -900, 1500), rcvPos,
         -0.8e-9},
        -850 * 0.19029367, 0.08);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));

  DopplerFactor direct;
  roundtrip(f, direct);
  Values ecef;
  ecef.insert(0, Vector3(3.0, 1.0, -2.0));
  ecef.insert(1, 1.0e-6);
  ecef.insert(2, 1.1e-6);
  EXPECT(assert_equal(f.linearize(ecef)->augmentedJacobian(),
                      direct.linearize(ecef)->augmentedJacobian()));

  const Pose3 ecef_T_nav(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1e6, 2e6, 3e6));
  DopplerFactorArm fArm(0, 1, 2, 3,
                        gnss::LeverArm(Point3(0.2, -0.1, 0.5),
                                       Point3(0.05, -0.02, 0.1)),
                        0.5, ecef_T_nav, huber);
  for (size_t i = 0; i < f.epoch().size(); ++i)
    fArm.add(f.epoch().model(i), f.epoch().measured(i), f.epoch().sigma(i));
  // Preserve the navigation-frame gradients and non-unit clock interval.
  DopplerFactorArm restored;
  roundtrip(fArm, restored);
  Values values;
  values.insert(0, Pose3());
  values.insert(1, Vector3(3.0, 1.0, -2.0));
  values.insert(2, 1.0e-6);
  values.insert(3, 1.1e-6);
  EXPECT(assert_equal(fArm.linearize(values)->augmentedJacobian(),
                      restored.linearize(values)->augmentedJacobian()));
  EXPECT(equalsObj(fArm));
  EXPECT(equalsXML(fArm));
  EXPECT(equalsBinary(fArm));
}

/* ************************************************************************* */
// Round-trips batched SingleDifferenceDopplerFactor and
// SingleDifferenceDopplerFactorArm with Huber.
TEST(SingleDifferenceDopplerFactor, BatchedSerialization) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.5);
  const Point3 rcvPos(-3.9e6, 3.3e6, 3.7e6);
  const Point3 satRefPos(-5.8e6, -2.2e7, -1.2e7);
  const Point3 satRefVel(-1300.0, 2500.0, 900.0);
  SingleDifferenceDopplerFactor f(0, huber);
  f.add({satRefPos, satRefVel, rcvPos, 0.8e-9}, 1400 * 0.19029367, 0.03);
  f.add({Point3(-1.5e7, 2e7, 1e7), Point3(-1200, 2400, 800), rcvPos, 1.2e-9},
        1200 * 0.19029367, 0.04);
  f.add({Point3(-2.1e7, 1.1e7, 1.4e7), Point3(1800, -900, 1500), rcvPos,
         -0.8e-9}, -850 * 0.25482805, 0.08);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));

  const Pose3 ecef_T_nav(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1e6, 2e6, 3e6));
  SingleDifferenceDopplerFactorArm fArm(
      0, 1, gnss::LeverArm(Point3(0.2, -0.1, 0.5), Point3(0.05, -0.02, 0.1)),
      ecef_T_nav, huber);
  for (size_t i = 0; i < f.epoch().size(); ++i)
    fArm.add(f.epoch().model(i), f.epoch().measured(i), f.epoch().sigma(i));
  EXPECT(equalsObj(fArm));
  EXPECT(equalsXML(fArm));
  EXPECT(equalsBinary(fArm));
}

/* ************************************************************************* */
// Clears stale slot state when deserializing an empty archive into a factor.
TEST(DifferentialPseudorangeFactor, DeserializeEmptyIntoNonEmpty) {
  DifferentialPseudorangeFactor empty(0, 1);
  DifferentialPseudorangeFactor loaded(0, 1);
  const gnss::Pseudorange model(Point3(-1.5e7, 2.0e7, 1.0e7), 0.0);
  loaded.add(2, model, 2.5e7, 0.5);
  loaded.add(3, model, 2.6e7, 0.8);

  roundtrip(empty, loaded);
  EXPECT(assert_equal(empty, loaded));

  // Verify subsequent add() works cleanly with no stale slot state.
  loaded.add(2, model, 2.5e7, 0.5);
  EXPECT_LONGS_EQUAL(1, loaded.epoch().size());
  EXPECT_LONGS_EQUAL(3, loaded.size());
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
