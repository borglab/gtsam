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
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/CombinedImuFactorWithGravity.h>
#include <gtsam/navigation/GalileanImuFactor.h>
#include <gtsam/navigation/HeadingFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/ImuFactorWithGravity.h>
#include <gtsam/navigation/NhcFactor.h>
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
// Each optional calibration slot also survives serialization on its own.
TEST(NhcFactor, SingleCalibrationSerialization) {
  SharedNoiseModel model = noiseModel::Isotropic::Sigma(2, 0.25);
  const Vector3 omega(0.01, -0.02, 0.05), arm(-1.3, 0.1, 0.2);
  const Rot3 mount = Rot3::Rx(M_PI / 2.0);
  for (const auto& factor : {NhcFactor(0, 1, omega, 2, mount, model),
                             NhcFactor(0, 1, omega, arm, 2, mount, model),
                             NhcFactor(0, 1, omega, Pose3Calibration::Full(2),
                                       model),
                             NhcFactor(0, 1, omega, Pose3Calibration::Yaw(
                                 2, Pose3(mount, arm)), model),
                             NhcFactor(0, 1, omega, Pose3Calibration::Rotation(
                                 2, arm), model)}) {
    EXPECT(equalsObj(factor));
    EXPECT(equalsXML(factor));
    EXPECT(equalsBinary(factor));
  }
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
