/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file testSerializationNonlinear.cpp
 * @brief
 * @author Richard Roberts
 * @date Feb 7, 2012
 */

#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Cal3Bundler.h>
#include <gtsam/geometry/SL4.h>
#include <gtsam/slam/BetweenFactor.h>

#include <gtsam/base/serializationTestHelpers.h>
#include <CppUnitLite/TestHarness.h>

#include <cmath>
#include <cstdint>

using namespace std;
using namespace gtsam;
using namespace gtsam::serializationTestHelpers;

/* ************************************************************************* */
// Create GUIDs for Noisemodels
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::Diagonal, "gtsam_noiseModel_Diagonal")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::mEstimator::Base , "gtsam_noiseModel_mEstimator_Base")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::mEstimator::Null , "gtsam_noiseModel_mEstimator_Null")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::mEstimator::Fair , "gtsam_noiseModel_mEstimator_Fair")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::mEstimator::Huber, "gtsam_noiseModel_mEstimator_Huber")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::mEstimator::Tukey, "gtsam_noiseModel_mEstimator_Tukey")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::Constrained, "gtsam_noiseModel_Constrained")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::Unit, "gtsam_noiseModel_Unit")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::Isotropic,"gtsam_noiseModel_Isotropic")
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::Robust, "gtsam_noiseModel_Robust")
BOOST_CLASS_EXPORT_GUID(gtsam::SharedNoiseModel, "gtsam_SharedNoiseModel")
BOOST_CLASS_EXPORT_GUID(gtsam::SharedDiagonal, "gtsam_SharedDiagonal")

/* ************************************************************************* */
// Create GUIDs for factors
BOOST_CLASS_EXPORT_GUID(gtsam::PriorFactor<gtsam::Pose3>, "gtsam::PriorFactor<gtsam::Pose3>")
BOOST_CLASS_EXPORT_GUID(gtsam::PriorFactor<gtsam::SL4>, "gtsam::PriorFactor<gtsam::SL4>")
BOOST_CLASS_EXPORT_GUID(gtsam::JacobianFactor, "gtsam::JacobianFactor")
BOOST_CLASS_EXPORT_GUID(gtsam::HessianFactor , "gtsam::HessianFactor")
BOOST_CLASS_EXPORT_GUID(gtsam::GaussianConditional , "gtsam::GaussianConditional")
BOOST_CLASS_EXPORT_GUID(gtsam::LinearContainerFactor , "gtsam::LinearContainerFactor")


/* ************************************************************************* */
// Export all classes derived from Value
GTSAM_VALUE_EXPORT(gtsam::Cal3_S2)
GTSAM_VALUE_EXPORT(gtsam::Cal3Bundler)
GTSAM_VALUE_EXPORT(gtsam::Point3)
GTSAM_VALUE_EXPORT(gtsam::Pose3)
GTSAM_VALUE_EXPORT(gtsam::Rot3)
GTSAM_VALUE_EXPORT(gtsam::PinholeCamera<Cal3_S2>)
GTSAM_VALUE_EXPORT(gtsam::PinholeCamera<Cal3DS2>)
GTSAM_VALUE_EXPORT(gtsam::PinholeCamera<Cal3Bundler>)

namespace detail {
template<class T> struct pack {
 typedef T type;
};
}

/* ************************************************************************* */
typedef PinholeCamera<Cal3_S2>        PinholeCal3S2;
typedef PinholeCamera<Cal3DS2>        PinholeCal3DS2;
typedef PinholeCamera<Cal3Bundler>    PinholeCal3Bundler;

/* ************************************************************************* */
static Point3 pt3(1.0, 2.0, 3.0);
static Rot3 rt3 = Rot3::RzRyRx(1.0, 3.0, 2.0);
static Pose3 pose3(rt3, pt3);

static Cal3_S2 cal1(1.0, 2.0, 0.3, 0.1, 0.5);
static Cal3DS2 cal2(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0);
static Cal3Bundler cal3(1.0, 2.0, 3.0);

TEST (Serialization, TemplatedValues) {
  EXPECT(equalsObj(pt3));
  GenericValue<Point3> chv1(pt3);
  EXPECT(equalsObj(chv1));
  PinholeCal3S2 pc(pose3,cal1);
  EXPECT(equalsObj(pc));

  Values values;
  values.insert(1,pt3);

  EXPECT(equalsObj(values));
  values.insert(Symbol('a',0),  PinholeCal3S2(pose3, cal1));
  values.insert(Symbol('s',5), PinholeCal3DS2(pose3, cal2));
  values.insert(Symbol('d',47), PinholeCal3Bundler(pose3, cal3));
  values.insert(Symbol('a',5),  PinholeCal3S2(pose3, cal1));
  EXPECT(equalsObj(values));
  EXPECT(equalsXML(values));
  EXPECT(equalsBinary(values));
}

/* ************************************************************************* */
namespace aligned_values {

// Needs more alignment than operator new(size) gives, on every platform. With
// AVX, this is also true for SO4, SL4, Unit3 and EssentialMatrix.
struct alignas(64) AlignedValue {
  inline constexpr static auto dimension = 1;
  double x = 0.0;

  void print(const std::string& s = "") const { std::cout << s << x << "\n"; }
  bool equals(const AlignedValue& other, double tol = 1e-9) const {
    return std::abs(x - other.x) <= tol;
  }
  AlignedValue retract(const Vector1& v) const { return {x + v(0)}; }
  Vector1 localCoordinates(const AlignedValue& other) const {
    return Vector1(other.x - x);
  }

  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_NVP(x);
  }
};

}  // namespace aligned_values

namespace gtsam {
template <>
struct traits<aligned_values::AlignedValue>
    : internal::Manifold<aligned_values::AlignedValue> {};
}  // namespace gtsam

GTSAM_VALUE_EXPORT(aligned_values::AlignedValue)

namespace aligned_values {

// Boost allocates the values that it loads. Their memory has to be aligned.
TEST(Serialization, LoadedValuesAreAligned) {
  Values expected, actual;
  for (Key j = 0; j < 16; ++j)
    expected.insert(j, AlignedValue{static_cast<double>(j)});
  roundtrip(expected, actual);
  EXPECT(assert_equal(expected, actual));

  for (const auto& [key, value] : actual) {
    const auto address = reinterpret_cast<std::uintptr_t>(&value);
    EXPECT_LONGS_EQUAL(0, address % alignof(AlignedValue));
  }
}

// The same for factors. This one needs more alignment only with AVX.
TEST(Serialization, LoadedFactorsAreAligned) {
  using Prior = PriorFactor<SL4>;
  NonlinearFactorGraph expected, actual;
  for (Key j = 0; j < 16; ++j)
    expected.emplace_shared<Prior>(j, SL4(), noiseModel::Unit::Create(15));
  roundtrip(expected, actual);
  EXPECT(assert_equal(expected, actual));

  for (const auto& factor : actual) {
    const auto address = reinterpret_cast<std::uintptr_t>(factor.get());
    EXPECT_LONGS_EQUAL(0, address % alignof(Prior));
  }
}

}  // namespace aligned_values

/**
 * Test deserializing from a known serialization generated by code from commit
 * 0af17f438f62f4788f3a572ecd36d06d224fd1e1 (>4.2a7)
 * We only test that deserialization matches since
 *  (1) that's the main backward compatibility requirement and
 *  (2) serialized string depends on boost version
 * Also note: we don't run this test when quaternions or TBB are enabled since
 * serialization structures are different and the serialized strings/xml are
 * hard-coded in this test.
 */
TEST(Serialization, NoiseModelFactor1_backwards_compatibility) {
  PriorFactor<Pose3> factor(
      12345, Pose3(Rot3::RzRyRx(Vector3(1., 2., 3.)), Point3(4., 5., 6.)),
      noiseModel::Unit::Create(6));

  // roundtrip (sanity check)
  PriorFactor<Pose3> factor_deserialized_str_2 = PriorFactor<Pose3>();
  roundtrip(factor, factor_deserialized_str_2);
  EXPECT(assert_equal(factor, factor_deserialized_str_2));

#if !defined(GTSAM_USE_QUATERNIONS) && !defined(GTSAM_USE_TBB)
  // Deserialize string
  std::string serialized_str =
      "22 serialization::archive 15 1 0\n"
      "0 0 0 0 0 0 0 1 0 12345 0 1 6 21 gtsam_noiseModel_Unit 1 0\n"
      "1 1 0\n"
      "2 1 0\n"
      "3 0 0 0 0 6 0 1 0 0 0 6 1.00000000000000000e+00 1.00000000000000000e+00 "
      "1.00000000000000000e+00 1.00000000000000000e+00 1.00000000000000000e+00 "
      "1.00000000000000000e+00 6 1.00000000000000000e+00 "
      "1.00000000000000000e+00 1.00000000000000000e+00 1.00000000000000000e+00 "
      "1.00000000000000000e+00 1.00000000000000000e+00 1.00000000000000000e+00 "
      "1.00000000000000000e+00 0 0 0 0 4.11982245665682978e-01 "
      "-8.33737651774156818e-01 -3.67630462924899259e-01 "
      "-5.87266449276209815e-02 -4.26917621276207360e-01 "
      "9.02381585483330806e-01 -9.09297426825681709e-01 "
      "-3.50175488374014632e-01 -2.24845095366152908e-01 0 0 "
      "4.00000000000000000e+00 5.00000000000000000e+00 "
      "6.00000000000000000e+00\n";

  PriorFactor<Pose3> factor_deserialized_str = PriorFactor<Pose3>();
  deserializeFromString(serialized_str, factor_deserialized_str);
  EXPECT(assert_equal(factor, factor_deserialized_str));

  // Deserialize XML
  PriorFactor<Pose3> factor_deserialized_xml = PriorFactor<Pose3>();
  #if !defined(__QNX__)
  deserializeFromXMLFile(GTSAM_SOURCE_TREE_DATASET_DIR
                         "/../../gtsam/nonlinear/tests/priorFactor.xml",
                         factor_deserialized_xml);
  #else
  /*QNX is cross-compiled for, and does not support make, cmake, or ctest natively. Additionally, space is a large constraint on embedded systems.
   * Therefore, running tests must be done by manually copying test executables and required data files over, preferably avoiding
   * copying the whole source tree. Thus, we set the default file lookup to the same folder. Please copy data files to the same folder as this test.
   * for more info, check PR#1968 https://github.com/borglab/gtsam/pull/1968
   */
  bool c = deserializeFromXMLFile(
                        "priorFactor.xml",
                        factor_deserialized_xml);
  #endif
  EXPECT(assert_equal(factor, factor_deserialized_xml));
#endif
}

TEST(Serialization, ISAM2) {
  gtsam::ISAM2Params parameters;
  gtsam::ISAM2 solver(parameters);
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values initialValues;
  initialValues.clear();

  gtsam::Vector6 temp6;
  for (int i = 0; i < 6; ++i) {
    temp6[i] = 0.0001;
  }
  gtsam::noiseModel::Diagonal::shared_ptr noiseModel = gtsam::noiseModel::Diagonal::Sigmas(temp6);

  gtsam::Pose3 pose0(gtsam::Rot3(), gtsam::Point3(0, 0, 0));
  gtsam::Symbol symbol0('x', 0);
  graph.add(gtsam::PriorFactor<gtsam::Pose3>(symbol0, pose0, noiseModel));
  initialValues.insert(symbol0, pose0);

  solver.update(graph, initialValues,
                gtsam::FastVector<gtsam::FactorIndex>());

  std::string binaryPath = "saved_solver.dat";
  try {
    std::ofstream outputStream(binaryPath, std::ios::out | std::ios::binary);
    boost::archive::binary_oarchive outputArchive(outputStream);
    outputArchive << solver;
  } catch(...) {
    EXPECT(false);
  }

  gtsam::ISAM2 solverFromDisk;
  try {
    std::ifstream ifs(binaryPath, std::ios::in | std::ios::binary);
    boost::archive::binary_iarchive inputArchive(ifs);
    inputArchive >> solverFromDisk;
  } catch(...) {
    EXPECT(false);
  }

  gtsam::Pose3 p1, p2;
  try {
    p1 = solver.calculateEstimate<gtsam::Pose3>(symbol0);
  } catch(std::exception &e) {
    EXPECT(false);
  }

  try {
    p2 = solverFromDisk.calculateEstimate<gtsam::Pose3>(symbol0);
  } catch(std::exception &e) {
    EXPECT(false);
  }
  EXPECT(assert_equal(p1, p2));
}

// Loading preserves soft rows in both smart and explicit Constrained models.
TEST(Serialization, RobustLoadsSoftConstrainedRows) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.0);
  const SharedDiagonal smart = noiseModel::Diagonal::Sigmas(Vector2{1e-9, 2.});
  const SharedDiagonal soft =
      noiseModel::Constrained::MixedSigmas(Vector2{1., 2.});
  for (const auto& noise : {smart, soft}) {
    CHECK(noise->isConstrained());
    const noiseModel::Robust original(huber, noise);
    noiseModel::Robust loaded;
    deserializeFromString(serializeToString(original), loaded);
    EXPECT(loaded.equals(original));
    const noiseModel::Robust diagonal(
        huber, noiseModel::Diagonal::Sigmas(noise->sigmas(), false));
    const Vector2 residual = noise->sigmas().cwiseProduct(Vector2{3., 4.});
    EXPECT(assert_equal(diagonal.whiten(residual), loaded.whiten(residual)));
  }
}

// Simulate an archive written before Robust rejected hard constraints.
TEST(Serialization, RobustRejectsArchivedConstraints) {
  struct LegacyRobust : noiseModel::Robust {
    LegacyRobust()
        : Robust(noiseModel::mEstimator::Huber::Create(1.0),
                 noiseModel::Unit::Create(2)) {
      noise_ = noiseModel::Constrained::MixedSigmas(Vector2{0., 3.});
    }
  };
  const LegacyRobust legacy;
  const auto data =
      serializeToString(static_cast<const noiseModel::Robust&>(legacy));
  noiseModel::Robust loaded;
  CHECK_EXCEPTION(deserializeFromString(data, loaded), std::invalid_argument);
}

// The weights of robust factors on a fixed variable follow the estimate. They
// have to do so in a loaded solver as well.
TEST(Serialization, ISAM2RobustWeights) {
  const Key state = 1, bias = 2;
  const Pose3 origin, away(Rot3(), Point3(3, 0, 0));
  const auto weak = noiseModel::Isotropic::Sigma(6, 1.0);
  const auto robust =
      noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.345),
                                 noiseModel::Isotropic::Sigma(6, 0.1));
  NonlinearFactorGraph graph, sensor;
  graph.addPrior(state, origin, weak);
  graph.emplace_shared<BetweenFactor<Pose3>>(state, bias, origin, weak);
  sensor.addPrior(bias, away, robust);
  Values values;
  values.insert(state, origin);
  values.insert(bias, origin);
  FastMap<Key, int> biasLast;
  biasLast[bias] = 1;

  ISAM2 solver, loaded;
  solver.update(graph, values, FactorIndices(), biasLast);
  solver.marginalizeLeaves({state});
  solver.update(sensor);
  deserializeFromString(serializeToString(solver), loaded);
  for (size_t i = 0; i < 9; ++i) {
    solver.update(sensor);
    loaded.update(sensor);
  }
  // Nine good measurements against a prior with information 0.5
  const Pose3 estimate = solver.calculateEstimate<Pose3>(bias);
  EXPECT_DOUBLES_EQUAL(3.0 * 1000 / 1000.5, estimate.x(), 1e-2);
  EXPECT(assert_equal(estimate, loaded.calculateEstimate<Pose3>(bias), 1e-9));
}

/* ************************************************************************* */
int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
/* ************************************************************************* */
