/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testSerializationNavigation.cpp
 * @brief   serialization tests for navigation
 * @author  Luca Carlone
 * @author  Frank Dellaert
 * @author  Richard Roberts
 * @author  Stephen Williams
 * @author  Varun Agrawal
 * @date    February 2022
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/serializationTestHelpers.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/navigation/AHRSFactor.h>
#include <gtsam/navigation/BodyVelocityFactor.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/CombinedImuFactorWithGravity.h>
#include <gtsam/navigation/DopplerFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/navigation/GalileanImuFactor.h>
#include <gtsam/navigation/HeadingFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/ImuFactorWithGravity.h>
#include <gtsam/navigation/NhcFactor.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/navigation/TwoStateClockFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <fstream>
#include <sstream>
#include <type_traits>

using namespace std;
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
BOOST_CLASS_EXPORT_GUID(PreintegratedImuMeasurements,
                        "gtsam_PreintegratedImuMeasurements")
BOOST_CLASS_EXPORT_GUID(PreintegrationCombinedParams,
                        "gtsam_PreintegrationCombinedParams")
BOOST_CLASS_EXPORT_GUID(PreintegratedCombinedMeasurements,
                        "gtsam_PreintegratedCombinedMeasurements")
BOOST_CLASS_EXPORT_GUID(PreintegratedImuMeasurementsG,
                        "gtsam_PreintegratedImuMeasurementsG")
BOOST_CLASS_EXPORT_GUID(GalileanImuFactor, "gtsam_GalileanImuFactor")
BOOST_CLASS_EXPORT_GUID(PreintegratedCombinedMeasurementsG,
                        "gtsam_PreintegratedCombinedMeasurementsG")
BOOST_CLASS_EXPORT_GUID(GalileanCombinedImuFactor,
                        "gtsam_GalileanCombinedImuFactor")
BOOST_CLASS_EXPORT_GUID(TwoStateClockFactor, "gtsam_TwoStateClockFactor")
BOOST_CLASS_EXPORT_GUID(TwoStateClockFactorScalar,
                        "gtsam_TwoStateClockFactorScalar")

/* ************************************************************************* */
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
// Legacy archives keep the ignored flag even though it no longer affects
// equality or prediction.
TEST(PreintegrationParams, LegacySecondOrderFlagSerialization) {
  PreintegrationParams input(Vector3(0.1, -0.2, -9.8));
  input.omegaCoriolis = Vector3(1e-5, -2e-5, 7e-5);
  input.setUse2ndOrderCoriolis(true);

  PreintegrationParams output;
  roundtrip(input, output);
  EXPECT(output.getUse2ndOrderCoriolis());

  PreintegrationParams semanticallyEquivalent = input;
  semanticallyEquivalent.setUse2ndOrderCoriolis(false);
  EXPECT(input.equals(semanticallyEquivalent, 1e-9));
}
#endif

/* ************************************************************************* */
// Verifies the IMU factor-error mode participates in equality and archives.
TEST(PreintegrationParams, ImuFactorErrorModeSerialization) {
  PreintegrationParams input(Vector3(0.1, -0.2, -9.8));
  EXPECT_LONGS_EQUAL(
      static_cast<long>(ImuFactorErrorMode::Logmap),
      static_cast<long>(input.getImuFactorErrorMode()));

  PreintegrationParams legacy = input;
  legacy.setImuFactorErrorMode(ImuFactorErrorMode::Legacy);
  EXPECT(!legacy.equals(input, 1e-9));

  std::ostringstream captured;
  std::streambuf* previous = std::cout.rdbuf(captured.rdbuf());
  input.print();
  std::cout.rdbuf(previous);
  EXPECT(captured.str().find("imuFactorErrorMode = Logmap") !=
         std::string::npos);

  PreintegrationParams output;
  roundtrip(input, output);
  EXPECT(input.equals(output, 1e-9));
  EXPECT_LONGS_EQUAL(
      static_cast<long>(ImuFactorErrorMode::Logmap),
      static_cast<long>(output.getImuFactorErrorMode()));

  PreintegrationParams legacyOutput;
  roundtrip(legacy, legacyOutput);
  EXPECT(legacy.equals(legacyOutput, 1e-9));
  EXPECT_LONGS_EQUAL(
      static_cast<long>(ImuFactorErrorMode::Legacy),
      static_cast<long>(legacyOutput.getImuFactorErrorMode()));
}

namespace {

// Minimal loading archive used to exercise the version-0 compatibility path.
class VersionZeroLoadingArchive {
 public:
  using is_loading = std::true_type;

  template <class T>
  VersionZeroLoadingArchive& operator&(const T&) {
    return *this;
  }
};

}  // namespace

/* ************************************************************************* */
// Version-0 archives predate the stored mode and must retain Legacy behavior.
TEST(PreintegrationParams, VersionZeroArchiveUsesLegacyMode) {
  PreintegrationParams loaded(Vector3(0.0, 0.0, -9.81));
  EXPECT(loaded.getImuFactorErrorMode() == ImuFactorErrorMode::Logmap);

  VersionZeroLoadingArchive archive;
  boost::serialization::access::serialize(archive, loaded, 0);
  EXPECT(loaded.getImuFactorErrorMode() == ImuFactorErrorMode::Legacy);
}

/* ************************************************************************* */
TEST(AHRSFactor, Serialization) {
  auto params = std::make_shared<PreintegratedRotationParams>();
  params->gyroscopeCovariance = 1e-8 * I_3x3;
  PreintegratedAhrsMeasurements pim(params);
  pim.integrateMeasurement(Vector3(0.1, -0.2, 0.3), 0.01);

  EXPECT(equalsObj<PreintegratedAhrsMeasurements>(pim));
  EXPECT(equalsXML<PreintegratedAhrsMeasurements>(pim));
  EXPECT(equalsBinary<PreintegratedAhrsMeasurements>(pim));

  const AHRSFactor factor(1, 2, 3, pim);
  EXPECT(equalsObj<AHRSFactor>(factor));
  EXPECT(equalsXML<AHRSFactor>(factor));
  EXPECT(equalsBinary<AHRSFactor>(factor));
}

template <typename P>
P getPreintegratedMeasurements() {
  // Create default parameters with Z-down and above noise parameters
  auto p = P::Params::MakeSharedD(9.81);
  p->body_P_sensor = Pose3(Rot3::Ypr(0, 0, M_PI), Point3(0, 0, 0));
  p->accelerometerCovariance = 1e-7 * I_3x3;
  p->gyroscopeCovariance = 1e-8 * I_3x3;
  p->integrationCovariance = 1e-9 * I_3x3;

  const double deltaT = 0.005;

  // Biases (acc, rot)
  const imuBias::ConstantBias priorBias(Vector3(0, 0, 0), Vector3(0, 0.01, 0));

  P pim(p, priorBias);

  // measurements are needed for non-inf noise model, otherwise will throw error
  // when deserialize
  const Vector3 measuredOmega(0, 0.01, 0);
  const Vector3 measuredAcc(0, 0, -9.81);

  for (int j = 0; j < 200; ++j)
    pim.integrateMeasurement(measuredAcc, measuredOmega, deltaT);

  return pim;
}

/* ************************************************************************* */
TEST(ImuFactor, serialization) {
  auto pim = getPreintegratedMeasurements<PreintegratedImuMeasurements>();

  EXPECT(equalsObj<PreintegratedImuMeasurements>(pim));
  EXPECT(equalsXML<PreintegratedImuMeasurements>(pim));
  EXPECT(equalsBinary<PreintegratedImuMeasurements>(pim));

  ImuFactor factor(1, 2, 3, 4, 5, pim);

  EXPECT(equalsObj<ImuFactor>(factor));
  EXPECT(equalsXML<ImuFactor>(factor));
  EXPECT(equalsBinary<ImuFactor>(factor));
}

/* ************************************************************************* */
TEST(ImuFactor2, serialization) {
  auto pim = getPreintegratedMeasurements<PreintegratedImuMeasurements>();

  ImuFactor2 factor(1, 2, 3, pim);

  EXPECT(equalsObj<ImuFactor2>(factor));
  EXPECT(equalsXML<ImuFactor2>(factor));
  EXPECT(equalsBinary<ImuFactor2>(factor));
}

/* ************************************************************************* */
TEST(ImuFactorWithGravity, serialization) {
  auto pim = getPreintegratedMeasurements<PreintegratedImuMeasurements>();

  ImuFactorWithGravityDirection direction(1, 2, 3, 4, 5, 6, pim, 9.81);
  EXPECT(equalsObj<ImuFactorWithGravityDirection>(direction));
  EXPECT(equalsXML<ImuFactorWithGravityDirection>(direction));
  EXPECT(equalsBinary<ImuFactorWithGravityDirection>(direction));

  ImuFactorWithGravityVector vector(1, 2, 3, 4, 5, 6, pim);
  EXPECT(equalsObj<ImuFactorWithGravityVector>(vector));
  EXPECT(equalsXML<ImuFactorWithGravityVector>(vector));
  EXPECT(equalsBinary<ImuFactorWithGravityVector>(vector));
}

/* ************************************************************************* */
// Round-trips the NavState-based gravity factors; the non-default magnitude
// verifies it is restored from the archive, not recomputed from the params.
TEST(ImuFactor2WithGravity, serialization) {
  auto pim = getPreintegratedMeasurements<PreintegratedImuMeasurements>();

  ImuFactor2WithGravityDirection direction(1, 2, 3, 4, pim, 1.62);
  EXPECT(equalsObj<ImuFactor2WithGravityDirection>(direction));
  EXPECT(equalsXML<ImuFactor2WithGravityDirection>(direction));
  EXPECT(equalsBinary<ImuFactor2WithGravityDirection>(direction));

  ImuFactor2WithGravityVector vector(1, 2, 3, 4, pim);
  EXPECT(equalsObj<ImuFactor2WithGravityVector>(vector));
  EXPECT(equalsXML<ImuFactor2WithGravityVector>(vector));
  EXPECT(equalsBinary<ImuFactor2WithGravityVector>(vector));
}

/* ************************************************************************* */
TEST(CombinedImuFactor, Serialization) {
  auto pim = getPreintegratedMeasurements<PreintegratedCombinedMeasurements>();

  EXPECT(equalsObj<PreintegratedCombinedMeasurements>(pim));
  EXPECT(equalsXML<PreintegratedCombinedMeasurements>(pim));
  EXPECT(equalsBinary<PreintegratedCombinedMeasurements>(pim));

  const CombinedImuFactor factor(1, 2, 3, 4, 5, 6, pim);

  EXPECT(equalsObj<CombinedImuFactor>(factor));
  EXPECT(equalsXML<CombinedImuFactor>(factor));
  EXPECT(equalsBinary<CombinedImuFactor>(factor));
}

/* ************************************************************************* */
TEST(CombinedImuFactorWithGravity, Serialization) {
  auto pim = getPreintegratedMeasurements<PreintegratedCombinedMeasurements>();

  CombinedImuFactorWithGravityDirection direction(1, 2, 3, 4, 5, 6, 7, pim, 9.81);
  EXPECT(equalsObj<CombinedImuFactorWithGravityDirection>(direction));
  EXPECT(equalsXML<CombinedImuFactorWithGravityDirection>(direction));
  EXPECT(equalsBinary<CombinedImuFactorWithGravityDirection>(direction));

  CombinedImuFactorWithGravityVector vector(1, 2, 3, 4, 5, 6, 7, pim);
  EXPECT(equalsObj<CombinedImuFactorWithGravityVector>(vector));
  EXPECT(equalsXML<CombinedImuFactorWithGravityVector>(vector));
  EXPECT(equalsBinary<CombinedImuFactorWithGravityVector>(vector));
}

/* ************************************************************************* */
namespace lie_group_serialization {

using Pim = PreintegratedImuMeasurementsT<LieGroupPreintegration>;
using CombinedPim = PreintegratedCombinedMeasurementsT<LieGroupPreintegration>;
using StandardFactor = ImuFactorT<Pim>;
using NavStateFactor = ImuFactor2T<Pim>;
using GravityDirectionFactor = ImuFactorWithGravityT<Pim, Unit3>;
using GravityVectorFactor = ImuFactorWithGravityT<Pim, Point3>;
using NavStateGravityDirectionFactor = ImuFactor2WithGravityT<Pim, Unit3>;
using NavStateGravityVectorFactor = ImuFactor2WithGravityT<Pim, Point3>;
using CombinedFactor = CombinedImuFactorT<CombinedPim>;
using CombinedGravityDirectionFactor =
    CombinedImuFactorWithGravityT<CombinedPim, Unit3>;
using CombinedGravityVectorFactor =
    CombinedImuFactorWithGravityT<CombinedPim, Point3>;

// Verifies explicit Lie-backed measurements and every factor family round-trip.
TEST(LieGroupPreintegration, Serialization) {
  const Pim pim = getPreintegratedMeasurements<Pim>();
  EXPECT(equalsObj(pim));
  EXPECT(equalsXML(pim));
  EXPECT(equalsBinary(pim));

  const StandardFactor standard(1, 2, 3, 4, 5, pim);
  EXPECT(equalsObj(standard));
  EXPECT(equalsXML(standard));
  EXPECT(equalsBinary(standard));

  const NavStateFactor navState(1, 2, 3, pim);
  EXPECT(equalsObj(navState));
  EXPECT(equalsXML(navState));
  EXPECT(equalsBinary(navState));

  const GravityDirectionFactor gravityDirection(1, 2, 3, 4, 5, 6, pim, 9.81);
  EXPECT(equalsObj(gravityDirection));
  EXPECT(equalsXML(gravityDirection));
  EXPECT(equalsBinary(gravityDirection));

  const GravityVectorFactor gravityVector(1, 2, 3, 4, 5, 6, pim);
  EXPECT(equalsObj(gravityVector));
  EXPECT(equalsXML(gravityVector));
  EXPECT(equalsBinary(gravityVector));

  const NavStateGravityDirectionFactor navStateGravityDirection(1, 2, 3, 4,
                                                                pim, 9.81);
  EXPECT(equalsObj(navStateGravityDirection));
  EXPECT(equalsXML(navStateGravityDirection));
  EXPECT(equalsBinary(navStateGravityDirection));

  const NavStateGravityVectorFactor navStateGravityVector(1, 2, 3, 4, pim);
  EXPECT(equalsObj(navStateGravityVector));
  EXPECT(equalsXML(navStateGravityVector));
  EXPECT(equalsBinary(navStateGravityVector));

  const CombinedPim combinedPim = getPreintegratedMeasurements<CombinedPim>();
  EXPECT(equalsObj(combinedPim));
  EXPECT(equalsXML(combinedPim));
  EXPECT(equalsBinary(combinedPim));

  const CombinedFactor combined(1, 2, 3, 4, 5, 6, combinedPim);
  EXPECT(equalsObj(combined));
  EXPECT(equalsXML(combined));
  EXPECT(equalsBinary(combined));

  const CombinedGravityDirectionFactor combinedGravityDirection(
      1, 2, 3, 4, 5, 6, 7, combinedPim, 9.81);
  EXPECT(equalsObj(combinedGravityDirection));
  EXPECT(equalsXML(combinedGravityDirection));
  EXPECT(equalsBinary(combinedGravityDirection));

  const CombinedGravityVectorFactor combinedGravityVector(1, 2, 3, 4, 5, 6, 7,
                                                          combinedPim);
  EXPECT(equalsObj(combinedGravityVector));
  EXPECT(equalsXML(combinedGravityVector));
  EXPECT(equalsBinary(combinedGravityVector));
}

}  // namespace lie_group_serialization
/* ************************************************************************* */

/* ************************************************************************* */
namespace galilean_serialization {

// Verifies the Galilean PIM and its public factor round-trip through every
// supported archive format.
TEST(GalileanPreintegration, Serialization) {
  const PreintegratedImuMeasurementsG pim =
      getPreintegratedMeasurements<PreintegratedImuMeasurementsG>();
  EXPECT(equalsObj(pim));
  EXPECT(equalsXML(pim));
  EXPECT(equalsBinary(pim));

  const GalileanImuFactor factor(1, 2, 3, 4, 5, pim);
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));

  const PreintegratedCombinedMeasurementsG combinedPim =
      getPreintegratedMeasurements<PreintegratedCombinedMeasurementsG>();
  EXPECT(equalsObj(combinedPim));
  EXPECT(equalsXML(combinedPim));
  EXPECT(equalsBinary(combinedPim));

  const GalileanCombinedImuFactor combinedFactor(1, 2, 3, 4, 5, 6, combinedPim);
  EXPECT(equalsObj(combinedFactor));
  EXPECT(equalsXML(combinedFactor));
  EXPECT(equalsBinary(combinedFactor));
}

}  // namespace galilean_serialization
/* ************************************************************************* */

/* ************************************************************************* */
TEST(AttitudeFactorRot3, Serialization) {
  Unit3 nDown(0, 0, -1);
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  AttitudeFactor<Rot3> factor(0, nDown, model);

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
}

/* ************************************************************************* */
TEST(AttitudeFactorPose3, Serialization) {
  Unit3 nDown(0, 0, -1);
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  AttitudeFactor<Pose3> factor(0, nDown, model);

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
}

/* ************************************************************************* */
TEST(AttitudeFactorNavState, Serialization) {
  Unit3 nDown(0, 0, -1);
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  AttitudeFactor<NavState> factor(0, nDown, model);

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
}

/* ************************************************************************* */
TEST(AttitudeFactorGal3, Serialization) {
  Unit3 nDown(0, 0, -1);
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  AttitudeFactor<Gal3> factor(0, nDown, model);

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
}

/* ************************************************************************* */
TEST(AttitudeFactorSe23, Serialization) {
  Unit3 nDown(0, 0, -1);
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  AttitudeFactor<Se23> factor(0, nDown, model);

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
}

/* ************************************************************************* */
TEST(AttitudeFactorExtendedPose3d, Serialization) {
  Unit3 nDown(0, 0, -1);
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  AttitudeFactor<ExtendedPose3d> factor(0, nDown, model);

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
}

/* ************************************************************************* */
// The measured heading and all three directions survive a round-trip.
TEST(HeadingFactorRot3, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(1, 0.1);
  HeadingFactor<Rot3> factor(0, 0.7, model, Unit3(0, 1, 0), Unit3(0, 1, 0),
                             Unit3(0, 0, -1));

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
}

/* ************************************************************************* */
// A heading factor on a pose, with the default NED convention, survives a
// round-trip.
TEST(HeadingFactorPose3, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(1, 0.1);
  HeadingFactor<Pose3> factor(0, -2.1, model);

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
}

/* ************************************************************************* */
// A heading factor that estimates an offset keeps both keys, the measurement,
// and the directions through a round-trip.
TEST(HeadingFactorCalibPose3, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(1, 0.1);
  HeadingFactorCalib<Pose3> factor(0, 1, 0.4, model, Unit3(0, 1, 0),
                                   Unit3(0, 1, 0), Unit3(0, 0, -1));

  EXPECT(serializationTestHelpers::equalsObj(factor));
  EXPECT(serializationTestHelpers::equalsXML(factor));
  EXPECT(serializationTestHelpers::equalsBinary(factor));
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
TEST(GPSFactorArmCalib, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(3, 0.25);
  GPSFactorArmCalib factor(0, 1, Point3(1.0, 2.0, 3.0), model);
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));
}

/* ************************************************************************* */
TEST(GPSFactor2Arm, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(3, 0.25);
  GPSFactor2Arm factor(0, Point3(1.0, 2.0, 3.0), Point3(0.1, 0.2, 0.3), model);
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));
}

/* ************************************************************************* */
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
const gnss::LeverArm kArm(kLever, Vector3(0.02, -0.05, 0.1), Pose3());
const double kPr = 2.1e7, kLam = 0.19;
}  // namespace

/* ************************************************************************* */
TEST(PseudorangeFactor, Serialization) {
  PseudorangeFactor f(0, 1);
  f.add({kSat1, 1e-4}, kPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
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
  SatelliteDifferencePseudorangeFactor satProj(
      0, gnss::ClockElimination::Projection);
  SatelliteDifferencePseudorangeFactor satDd(
      0, gnss::ClockElimination::DoubleDifference);
  DoubleDifferencePseudorangeFactor srf(0, gnss::ClockElimination::Projection);
  const gnss::Pseudorange raw1(kSat1, 1e-4), raw2(kSat2, 1e-4);
  const gnss::DifferencedPseudorange first(kBase, kSat1, kSat1),
      second(kBase, kSat2, kSat2);
  sf.add(first, -1., 0.5);
  sf.add(second, -1., 0.6);
  satProj.add(5, raw1, kPr, 0.5);
  satProj.add(6, raw2, kPr + 2.0, 0.6);
  satDd.add(5, raw1, kPr, 0.5);
  satDd.add(6, raw2, kPr + 2.0, 0.6);
  srf.add(first, -1., 0.5);
  srf.add(second, -1., 0.6);
  EXPECT(equalsObj(sf));
  EXPECT(equalsXML(sf));
  EXPECT(equalsBinary(sf));
  EXPECT(equalsObj(satProj));
  EXPECT(equalsXML(satProj));
  EXPECT(equalsBinary(satProj));
  EXPECT(equalsObj(satDd));
  EXPECT(equalsXML(satDd));
  EXPECT(equalsBinary(satDd));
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
  SatelliteDifferencePseudorangeFactorArm satProj(
      0, kArm, gnss::ClockElimination::Projection);
  SatelliteDifferencePseudorangeFactorArm satDd(
      0, kArm, gnss::ClockElimination::DoubleDifference);
  DoubleDifferencePseudorangeFactorArm srf(0, kArm,
                                           gnss::ClockElimination::Projection);
  const gnss::Pseudorange raw1(kSat1, 1e-4), raw2(kSat2, 1e-4);
  const gnss::DifferencedPseudorange first(kBase, kSat1, kSat1),
      second(kBase, kSat2, kSat2);
  sf.add(first, -1., 0.5);
  sf.add(second, -1., 0.6);
  satProj.add(5, raw1, kPr, 0.5);
  satProj.add(6, raw2, kPr + 2.0, 0.6);
  satDd.add(5, raw1, kPr, 0.5);
  satDd.add(6, raw2, kPr + 2.0, 0.6);
  srf.add(first, -1., 0.5);
  srf.add(second, -1., 0.6);
  EXPECT(equalsObj(sf));
  EXPECT(equalsXML(sf));
  EXPECT(equalsBinary(sf));
  EXPECT(equalsObj(satProj));
  EXPECT(equalsXML(satProj));
  EXPECT(equalsBinary(satProj));
  EXPECT(equalsObj(satDd));
  EXPECT(equalsXML(satDd));
  EXPECT(equalsBinary(satDd));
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
  SatelliteDifferenceCarrierPhaseFactor satProj(
      0, gnss::ClockElimination::Projection);
  SatelliteDifferenceCarrierPhaseFactorArm satProjArm(
      0, kArm, gnss::ClockElimination::Projection);
  SatelliteDifferenceCarrierPhaseFactor satDd(
      0, gnss::ClockElimination::DoubleDifference);
  SatelliteDifferenceCarrierPhaseFactorArm satDdArm(
      0, kArm, gnss::ClockElimination::DoubleDifference);
  DoubleDifferenceCarrierPhaseFactor srf(0, gnss::ClockElimination::Projection);
  DoubleDifferenceCarrierPhaseFactorArm srfa(
      0, kArm, gnss::ClockElimination::Projection);
  for (Key i = 0; i < 2; ++i) {
    const auto& sat = i == 0 ? kSat1 : kSat2;
    const double sigma = 0.005 + 0.001 * i;
    const gnss::CarrierPhase raw(0.19, sat, 1e-4);
    df.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    dfa.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    satProj.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    satProjArm.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    satDd.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
    satDdArm.add(5 + i, 10 + i, raw, kPr + 2.0 * i, sigma);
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
  EXPECT(equalsObj(satProj));
  EXPECT(equalsXML(satProj));
  EXPECT(equalsBinary(satProj));
  EXPECT(equalsObj(satProjArm));
  EXPECT(equalsXML(satProjArm));
  EXPECT(equalsBinary(satProjArm));
  EXPECT(equalsObj(satDd));
  EXPECT(equalsXML(satDd));
  EXPECT(equalsBinary(satDd));
  EXPECT(equalsObj(satDdArm));
  EXPECT(equalsXML(satDdArm));
  EXPECT(equalsBinary(satDdArm));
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
  const gnss::LeverArm arm(Point3(0.3, -0.1, 0.5), ecef_T_nav);

  DifferentialPseudorangeFactor diffCode(1, 2, huber);
  DifferentialPseudorangeFactorArm diffCodeArm(1, 2, arm, huber);
  ReceiverDifferencePseudorangeFactor smartCode(1, 2, huber);
  ReceiverDifferencePseudorangeFactorArm smartCodeArm(1, 2, arm, huber);
  SatelliteDifferencePseudorangeFactor satCode(
      1, gnss::ClockElimination::Projection, huber);
  SatelliteDifferencePseudorangeFactorArm satCodeArm(
      1, arm, gnss::ClockElimination::Projection, huber);
  SatelliteDifferencePseudorangeFactor satCodeDd(
      1, gnss::ClockElimination::DoubleDifference, huber);
  SatelliteDifferencePseudorangeFactorArm satCodeArmDd(
      1, arm, gnss::ClockElimination::DoubleDifference, huber);
  DoubleDifferencePseudorangeFactor smarterCode(
      1, gnss::ClockElimination::Projection, huber);
  DoubleDifferencePseudorangeFactorArm smarterCodeArm(
      1, arm, gnss::ClockElimination::Projection, huber);
  DifferentialCarrierPhaseFactor diffPhase(1, 2, huber);
  DifferentialCarrierPhaseFactorArm diffPhaseArm(1, 2, arm, huber);
  ReceiverDifferenceCarrierPhaseFactor smartPhase(1, 2, huber);
  ReceiverDifferenceCarrierPhaseFactorArm smartPhaseArm(1, 2, arm, huber);
  SatelliteDifferenceCarrierPhaseFactor satPhase(
      1, gnss::ClockElimination::Projection, huber);
  SatelliteDifferenceCarrierPhaseFactorArm satPhaseArm(
      1, arm, gnss::ClockElimination::Projection, huber);
  SatelliteDifferenceCarrierPhaseFactor satPhaseDd(
      1, gnss::ClockElimination::DoubleDifference, huber);
  SatelliteDifferenceCarrierPhaseFactorArm satPhaseArmDd(
      1, arm, gnss::ClockElimination::DoubleDifference, huber);
  DoubleDifferenceCarrierPhaseFactor smarterPhase(
      1, gnss::ClockElimination::Projection, huber);
  DoubleDifferenceCarrierPhaseFactorArm smarterPhaseArm(
      1, arm, gnss::ClockElimination::Projection, huber);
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
    satCodeDd.add(5 + i, rawCode, pr, 0.5);
    satCodeArmDd.add(5 + i, rawCode, pr, 0.5);
    diffPhase.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    diffPhaseArm.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    satPhase.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    satPhaseArm.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    satPhaseDd.add(5 + i, 10 + i, rawPhase, pr, 0.01);
    satPhaseArmDd.add(5 + i, 10 + i, rawPhase, pr, 0.01);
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
  EXPECT(equalsObj(satCodeDd));
  EXPECT(equalsObj(satCodeArmDd));
  EXPECT(equalsObj(smarterCode));
  EXPECT(equalsObj(smarterCodeArm));
  EXPECT(equalsObj(diffPhase));
  EXPECT(equalsObj(diffPhaseArm));
  EXPECT(equalsObj(smartPhase));
  EXPECT(equalsObj(smartPhaseArm));
  EXPECT(equalsObj(satPhase));
  EXPECT(equalsObj(satPhaseArm));
  EXPECT(equalsObj(satPhaseDd));
  EXPECT(equalsObj(satPhaseArmDd));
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
  for (const auto mode : {gnss::ClockElimination::DoubleDifference,
                          gnss::ClockElimination::Projection}) {
    DoubleDifferencePseudorangeFactor f(0, mode, huber);
    f.add({kBase, kSat1, kSat1}, -1.0, 1.5);
    f.add({kBase, kSat2, kSat2}, -2.0, 0.5);
    f.add({kBase, kSat3, kSat3}, 30.0, 0.8);
    EXPECT(equalsObj(f));
    EXPECT(equalsXML(f));
    EXPECT(equalsBinary(f));
  }
}

/* ************************************************************************* */
TEST(DoubleDifferencePseudorangeFactor, Serialization) {
  DoubleDifferencePseudorangeFactor f(0);
  f.add({kBase, kSat3, kSat1}, -1.0, 0.0);
  f.add({kBase, kSat4, kSat2}, -1.0, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
TEST(DoubleDifferencePseudorangeFactorArm, Serialization) {
  DoubleDifferencePseudorangeFactorArm f(0, kArm);
  f.add({kBase, kSat3, kSat1}, -1.0, 0.0);
  f.add({kBase, kSat4, kSat2}, -1.0, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
TEST(CarrierPhaseFactor, Serialization) {
  CarrierPhaseFactor f(0, 1);
  f.add(2, {kLam, kSat1, 1e-4}, kPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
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
TEST(DoubleDifferenceCarrierPhaseFactorArm, Serialization) {
  DoubleDifferenceCarrierPhaseFactorArm f(0, kArm);
  f.add(1, {kLam, kBase, kSat3, kSat1}, -1.0, 0.0);
  f.add(2, {kLam, kBase, kSat4, kSat2}, -1.0, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
TEST(DopplerFactor, Serialization) {
  DopplerFactor f(0, 1, 2, 1.0);
  f.add({kSat1, Point3(-1200, 2400, 800), kBase, 1.2e-9}, 1500.0 * kLam, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
TEST(DopplerFactorArm, Serialization) {
  DopplerFactorArm f(0, 1, 2, 3,
                     gnss::LeverArm(kLever, Point3(0.02, -0.05, 0.1)), 1.0);
  f.add({kSat1, Point3(-1200, 2400, 800), kBase, 1.2e-9}, 1500.0 * kLam, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
TEST(DopplerFactorArm, SerializationNavFrame) {
  DopplerFactorArm f(0, 1, 2, 3,
                     gnss::LeverArm(kLever, Point3(0.02, -0.05, 0.1),
                                    Pose3(Rot3::RzRyRx(0.1, 0.4, -0.7), kBase)),
                     1.0);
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
TEST(UndifferencedPseudorangeFactor, Serialization) {
  UndifferencedPseudorangeFactor f(0, 1, 2);
  f.add(3, gnss::AtmosphericPseudorange{{kUSat, 1e-4}, kUmw, kUmu}, kUPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
TEST(UndifferencedPseudorangeFactorArm, Serialization) {
  UndifferencedPseudorangeFactorArm f(0, 1, 2, kArm);
  f.add(3, gnss::AtmosphericPseudorange{{kUSat, 1e-4}, kUmw, kUmu}, kUPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
TEST(UndifferencedCarrierPhaseFactor, Serialization) {
  UndifferencedCarrierPhaseFactor f(0, 1, 2);
  f.add(3, 4, gnss::AtmosphericCarrierPhase{{kULam, kUSat, 1e-4}, kUmw, -kUmu},
        kUPr, 0.5);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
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
// Round-trips an NhcFactor, including its fixed mounting rotation.
TEST(NhcFactor, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  NhcFactor f(0, 1, Vector3(0.01, -0.02, 0.05), Vector3(-1.3, 0.1, 0.2), model,
              Rot3::RzRyRx(0.02, -0.01, 0.03));
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// Both calibration slots and the reference rotation survive serialization.
TEST(NhcFactor, CalibrationSerialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  NhcFactor f(0, 1, Vector3(0.01, -0.02, 0.05), 2, 3,
              Rot3::Rx(M_PI / 2.0), model);
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// The old constructor/type remains a serializable compatibility wrapper.
TEST(NhcFactorCalib, Serialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  NhcFactorCalib f(0, 1, 2, Vector3(0.01, -0.02, 0.05),
                   Vector3(-1.3, 0.1, 0.2), model, Rot3::Rx(M_PI / 2.0));
  EXPECT(equalsObj(f));
  EXPECT(equalsXML(f));
  EXPECT(equalsBinary(f));
}

/* ************************************************************************* */
// All fields survive a round-trip, also with tiny precisions for unmeasured
// components. Text and XML archives cannot restore those of zero precision.
TEST(BodyVelocityFactor, Serialization) {
  const BodyVelocityFactor factor(
      0, 1, Vector3{9.5, 0.0, 0.0},
      noiseModel::Diagonal::Precisions(Vector3{100.0, 1e-12, 1e-12}),
      Vector3{0.01, -0.02, 0.3},
      Pose3(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3(1.2, 0.0, -0.4)));
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));
}

/* ************************************************************************* */
// The measurement and angular velocity survive a round-trip.
TEST(BodyVelocityFactorCalib, Serialization) {
  const BodyVelocityFactorCalib factor(0, 1, 2, 3, Vector3{9.5, 0.2, -0.4},
                                       noiseModel::Isotropic::Sigma(3, 0.1),
                                       Vector3{0.01, -0.02, 0.3});
  EXPECT(equalsObj(factor));
  EXPECT(equalsXML(factor));
  EXPECT(equalsBinary(factor));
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
  PseudorangeFactorArm fArm(0, 1,
                            gnss::LeverArm(Point3(0.2, -0.1, 0.5), ecef_T_nav),
                            huber);
  for (size_t i = 0; i < f.epoch().size(); ++i)
    fArm.add(f.epoch().model(i), f.epoch().measured(i), f.epoch().sigma(i));
  EXPECT(equalsObj(fArm));
  EXPECT(equalsXML(fArm));
  EXPECT(equalsBinary(fArm));
}

/* ************************************************************************* */
// A standalone lever arm retains its rotational velocity.
TEST(GnssLeverArm, Serialization) {
  const gnss::LeverArm arm(Point3(0.2, -0.1, 0.5), Vector3(0.05, -0.02, 0.1),
                           Pose3(Rot3::Rz(0.1), Point3(1, 2, 3)));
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
                                       Point3(0.05, -0.02, 0.1), ecef_T_nav),
                        0.5, huber);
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
  SingleDifferenceDopplerFactor f(0, ClockElimination::DoubleDifference, huber);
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
      0, 1,
      gnss::LeverArm(Point3(0.2, -0.1, 0.5), Point3(0.05, -0.02, 0.1),
                     ecef_T_nav),
      ClockElimination::Projection, huber);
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
// Round-trips vector and scalar two-state clock factors across archives and in
// a polymorphic NonlinearFactorGraph.
TEST(TwoStateClockFactor, Serialization) {
  const auto vectorFactor =
      TwoStateClockFactor::FromAllan(0, 1, 1.5, 2e-19, 1e-20);
  const TwoStateClockFactorScalar scalarFactor(2, 3, 4, 5, 2.0, 1e-19, 4e-19);
  EXPECT(equalsObj(vectorFactor));
  EXPECT(equalsXML(vectorFactor));
  EXPECT(equalsBinary(vectorFactor));
  EXPECT(equalsObj(scalarFactor));
  EXPECT(equalsXML(scalarFactor));
  EXPECT(equalsBinary(scalarFactor));

  NonlinearFactorGraph graph;
  graph.add(vectorFactor);
  graph.add(scalarFactor);
  EXPECT(equalsObj(graph));
  EXPECT(equalsXML(graph));
  EXPECT(equalsBinary(graph));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
