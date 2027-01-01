/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testDataset.cpp
 * @brief   Unit test for dataset.cpp
 * @author  Richard Roberts, Luca Carlone
 * @author  Frank Dellaert
 */


#include <utility>
#include <iterator>
#include <clocale>
#include <gtsam/slam/dataset.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/sam/BearingRangeFactor.h>
#include <gtsam/nonlinear/PriorFactor.h>

#include <CppUnitLite/TestHarness.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>

using namespace gtsam::symbol_shorthand;
using namespace std;
using namespace gtsam;

/* ************************************************************************* */
TEST(dataSet, findExampleDataFile) {
  const string expected_end = "examples/Data/example.graph";
  const string actual = findExampleDataFile("example");
  string actual_end = actual.substr(actual.size() - expected_end.size(), expected_end.size());
  // replace all occurrences of \\ with / use stl
  std::replace(actual_end.begin(), actual_end.end(), '\\', '/');
  EXPECT(assert_equal(expected_end, actual_end));
}

/* ************************************************************************* */
TEST( dataSet, parseVertexPose)
{
  const string str = "VERTEX2 1 2.000000 3.000000 4.000000";
  istringstream is(str);
  string tag;
  EXPECT(is >> tag);
  const auto actual = parseVertexPose(is, tag);
  EXPECT(actual);
  if (actual) {
    EXPECT_LONGS_EQUAL(1, actual->first);
    EXPECT(assert_equal(Pose2(2, 3, 4), actual->second));
  }
}

/* ************************************************************************* */
TEST( dataSet, parseVertexLandmark)
{
  const string str = "VERTEX_XY 1 2.000000 3.000000";
  istringstream is(str);
  string tag;
  EXPECT(is >> tag);
  const auto actual = parseVertexLandmark(is, tag);
  EXPECT(actual);
  if (actual) {
    EXPECT_LONGS_EQUAL(1, actual->first);
    EXPECT(assert_equal(Point2(2, 3), actual->second));
  }
}

/* ************************************************************************* */
TEST( dataSet, parseEdge)
{
  const string str = "EDGE2 0 1 2.000000 3.000000 4.000000";
  istringstream is(str);
  string tag;
  EXPECT(is >> tag);
  const auto actual = parseEdge(is, tag);
  EXPECT(actual);
  if (actual) {
    pair<size_t, size_t> expected(0, 1);
    EXPECT(expected == actual->first);
    EXPECT(assert_equal(Pose2(2, 3, 4), actual->second));
  }
}

/* ************************************************************************* */
TEST(dataSet, load2D) {
  ///< The structure where we will save the SfM data
  const string filename = findExampleDataFile("w100.graph");
  const auto [graph, initial] = load2D(filename);
  EXPECT_LONGS_EQUAL(300, graph->size());
  EXPECT_LONGS_EQUAL(100, initial->size());
  auto model = noiseModel::Unit::Create(3);
  BetweenFactor<Pose2> expected(1, 0, Pose2(-0.99879, 0.0417574, -0.00818381),
                                model);
  BetweenFactor<Pose2>::shared_ptr actual = graph->at<BetweenFactor<Pose2>>(0);
  EXPECT(assert_equal(expected, *actual));

  // Check binary measurements, Pose2
  size_t maxIndex = 5;
  auto measurements = parseMeasurements<Pose2>(filename, nullptr, maxIndex);
  EXPECT_LONGS_EQUAL(5, measurements.size());

  // Check binary measurements, Rot2
  auto measurements2 = parseMeasurements<Rot2>(filename);
  EXPECT_LONGS_EQUAL(300, measurements2.size());

  // // Check factor parsing
  const auto actualFactors = parseFactors<Pose2>(filename);
  for (size_t i : {0, 1, 2, 3, 4, 5}) {
    EXPECT(assert_equal(*graph->at<BetweenFactor<Pose2>>(i), *actualFactors[i],
                        1e-5));
  }

  // Check pose parsing
  const auto actualPoses = parseVariables<Pose2>(filename);
  for (size_t j : {0, 1, 2, 3, 4}) {
    EXPECT(assert_equal(initial->at<Pose2>(j), actualPoses.at(j), 1e-5));
  }

  // Check landmark parsing
  const auto actualLandmarks = parseVariables<Point2>(filename);
  EXPECT_LONGS_EQUAL(0, actualLandmarks.size());
}

/* ************************************************************************* */
TEST(dataSet, load2DVictoriaPark) {
  const string filename = findExampleDataFile("victoria_park.txt");
  // Load all
  const auto [graph1, initial1] = load2D(filename);
  EXPECT_LONGS_EQUAL(10608, graph1->size());
  EXPECT_LONGS_EQUAL(7120, initial1->size());

  // Restrict keys
  size_t maxIndex = 5;
  const auto [graph2, initial2] = load2D(filename, nullptr, maxIndex);
  EXPECT_LONGS_EQUAL(5, graph2->size());
  EXPECT_LONGS_EQUAL(6, initial2->size()); // file has 0 as well
  EXPECT_LONGS_EQUAL(L(5), graph2->at(4)->keys()[1]);
}

/* ************************************************************************* */
// LANDMARK2 preserves the local Cartesian point and its full information.
TEST(dataSet, parseLandmark2) {
  const string filename = findExampleDataFile("landmark2_example.g2o");
  const auto observations = parseMeasurements<Point2>(filename);
  CHECK(observations.size() == 2);
  const auto& first = observations.front();
  EXPECT_LONGS_EQUAL(1, first.key1());
  EXPECT_LONGS_EQUAL(L(7), first.key2());
  EXPECT(assert_equal(Point2(3, -2), first.measured()));
  const auto gaussian =
      dynamic_pointer_cast<noiseModel::Gaussian>(first.noiseModel());
  CHECK(gaussian);
  const Matrix2 expected{{4, 1}, {1, 9}};
  EXPECT(assert_equal(expected, gaussian->information()));

  // Only the pose id is subject to the cutoff.
  const auto limited = parseMeasurements<Point2>(filename, nullptr, 1);
  CHECK(limited.size() == 1);
  EXPECT(first.equals(limited.front()));
}

/* ************************************************************************* */
// Sampling perturbs only the point and requires a two-dimensional model.
TEST(dataSet, perturbLandmark2) {
  const string filename = findExampleDataFile("landmark2_example.g2o");
  const auto observations = parseMeasurements<Point2>(filename);
  const auto noisy =
      parseMeasurements<Point2>(filename, noiseModel::Unit::Create(2));
  CHECK(noisy.size() == observations.size());
  CHECK(!noisy.empty());
  EXPECT(!noisy.front().measured().isApprox(observations.front().measured()));
  EXPECT(
      noisy.front().noiseModel()->equals(*observations.front().noiseModel()));
  CHECK_EXCEPTION(
      parseMeasurements<Point2>(filename, noiseModel::Unit::Create(3)),
      std::invalid_argument);
}

/* ************************************************************************* */
// readG2o still converts LANDMARK to bearing-range and skips LANDMARK2.
TEST(dataSet, readG2oIgnoresLandmark2) {
  const auto [graph, values] =
      readG2o(findExampleDataFile("landmark2_example.g2o"));
  CHECK(graph->size() == 3);
  EXPECT(!values->exists(L(7)));
  EXPECT(values->exists(L(8)));
  const auto factor = graph->at<BearingRangeFactor<Pose2, Point2>>(1);
  CHECK(factor);
  EXPECT_LONGS_EQUAL(L(8), factor->key2());
  EXPECT_DOUBLES_EQUAL(5.0, factor->measured().range(), 1e-9);
  EXPECT(values->exists(2));
}

/* ************************************************************************* */
TEST(dataSet, readG2o3D) {
  const string g2oFile = findExampleDataFile("pose3example");
  auto model = noiseModel::Isotropic::Precision(6, 10000);

  // Initialize 6 relative measurements with quaternion/point3 values:
  const std::vector<Pose3> relative_poses = {
      {{0.854230, 0.190253, 0.283162, -0.392318},
       {1.001367, 0.015390, 0.004948}},
      {{0.105373, 0.311512, 0.656877, -0.678505},
       {0.523923, 0.776654, 0.326659}},
      {{0.568551, 0.595795, -0.561677, 0.079353},
       {0.910927, 0.055169, -0.411761}},
      {{0.542221, -0.592077, 0.303380, -0.513226},
       {0.775288, 0.228798, -0.596923}},
      {{0.327419, -0.125250, -0.534379, 0.769122},
       {-0.577841, 0.628016, -0.543592}},
      {{0.083672, 0.104639, 0.627755, 0.766795},
       {-0.623267, 0.086928, 0.773222}},
  };

  // Initialize 5 poses with quaternion/point3 values:
  const std::vector<Pose3> poses = {
      {{1.000000, 0.000000, 0.000000, 0.000000}, {0, 0, 0}},
      {{0.854230, 0.190253, 0.283162, -0.392318},
       {1.001367, 0.015390, 0.004948}},
      {{0.421446, -0.351729, -0.597838, 0.584174},
       {1.993500, 0.023275, 0.003793}},
      {{0.067024, 0.331798, -0.200659, 0.919323},
       {2.004291, 1.024305, 0.018047}},
      {{0.765488, -0.035697, -0.462490, 0.445933},
       {0.999908, 1.055073, 0.020212}},
  };

  // Specify connectivity:
  using KeyPair = pair<Key, Key>;
  std::vector<KeyPair> edges = {{0, 1}, {1, 2}, {2, 3}, {3, 4}, {1, 4}, {3, 0}};

  // Created expected factor graph
  size_t i = 0;
  NonlinearFactorGraph expectedGraph;
  for (const auto& keys : edges) {
    expectedGraph.emplace_shared<BetweenFactor<Pose3>>(
        keys.first, keys.second, relative_poses[i++], model);
  }

  // Check factor parsing
  const auto actualFactors = parseFactors<Pose3>(g2oFile);
  for (size_t i : {0, 1, 2, 3, 4, 5}) {
    EXPECT(assert_equal(*expectedGraph.at<BetweenFactor<Pose3>>(i),
                        *actualFactors[i], 1e-5));
  }

  // Check pose parsing
  const auto actualPoses = parseVariables<Pose3>(g2oFile);
  for (size_t j : {0, 1, 2, 3, 4}) {
    EXPECT(assert_equal(poses[j], actualPoses.at(j), 1e-5));
  }

  // Check landmark parsing
  const auto actualLandmarks = parseVariables<Point3>(g2oFile);
  for (size_t j : {0, 1, 2, 3, 4}) {
    EXPECT(assert_equal(poses[j], actualPoses.at(j), 1e-5));
  }

  // Check graph version
  bool is3D = true;
  const auto [actualGraph, actualValues] = readG2o(g2oFile, is3D);
  EXPECT(assert_equal(expectedGraph, *actualGraph, 1e-5));
  for (size_t j : {0, 1, 2, 3, 4}) {
    EXPECT(assert_equal(poses[j], actualValues->at<Pose3>(j), 1e-5));
  }
}

/* ************************************************************************* */
TEST( dataSet, readG2o3DNonDiagonalNoise)
{
  const string g2oFile = findExampleDataFile("pose3example-offdiagonal.txt");
  bool is3D = true;
  const auto [actualGraph, actualValues] = readG2o(g2oFile, is3D);

  Values expectedValues;
  Rot3 R0 = Rot3::Quaternion(1.000000, 0.000000, 0.000000, 0.000000 );
  Point3 p0 = Point3(0.000000, 0.000000, 0.000000);
  expectedValues.insert(0, Pose3(R0, p0));

  Rot3 R1 = Rot3::Quaternion(0.854230, 0.190253, 0.283162, -0.392318 );
  Point3 p1 = Point3(1.001367, 0.015390, 0.004948);
  expectedValues.insert(1, Pose3(R1, p1));

  EXPECT(assert_equal(expectedValues,*actualValues,1e-5));

  Matrix Info = Matrix(6,6);
  for (int i = 0; i < 6; i++){
    for (int j = i; j < 6; j++){
      if(i==j)
        Info(i, j) = 10000;
      else{
        Info(i, j) = i+1; // arbitrary nonzero number
        Info(j, i) = i+1;
      }
    }
  }
  noiseModel::Gaussian::shared_ptr model = noiseModel::Gaussian::Covariance(Info.inverse());
  NonlinearFactorGraph expectedGraph;
  Point3 p01 = Point3(1.001367, 0.015390, 0.004948);
  Rot3 R01 = Rot3::Quaternion(0.854230, 0.190253, 0.283162, -0.392318 );
  expectedGraph.emplace_shared<BetweenFactor<Pose3> >(0, 1, Pose3(R01,p01), model);

  EXPECT(assert_equal(expectedGraph,*actualGraph,1e-2));
}

/* ************************************************************************* */
TEST(dataSet, readG2oCheckDeterminants) {
  const string g2oFile = findExampleDataFile("toyExample.g2o");

  // Check determinants in factors
  auto factors = parseFactors<Pose3>(g2oFile);
  EXPECT_LONGS_EQUAL(6, factors.size());
  for (const auto& factor : factors) {
    const Rot3 R = factor->measured().rotation();
    EXPECT_DOUBLES_EQUAL(1.0, R.matrix().determinant(), 1e-9);
  }

  // Check determinants in initial values
  const map<size_t, Pose3> poses = parseVariables<Pose3>(g2oFile);
  EXPECT_LONGS_EQUAL(5, poses.size());
  for (const auto& key_value : poses) {
    const Rot3 R = key_value.second.rotation();
    EXPECT_DOUBLES_EQUAL(1.0, R.matrix().determinant(), 1e-9);
  }
  const map<size_t, Point3> landmarks = parseVariables<Point3>(g2oFile);
  EXPECT_LONGS_EQUAL(0, landmarks.size());
}

/* ************************************************************************* */
TEST(dataSet, readG2oLandmarks) {
  const string g2oFile = findExampleDataFile("example_with_vertices.g2o");

  // Check number of poses and landmarks. Should be 8 each.
  const map<size_t, Pose3> poses = parseVariables<Pose3>(g2oFile);
  EXPECT_LONGS_EQUAL(8, poses.size());
  const map<size_t, Point3> landmarks = parseVariables<Point3>(g2oFile);
  EXPECT_LONGS_EQUAL(8, landmarks.size());

  auto graphAndValues = load3D(g2oFile);
  EXPECT(graphAndValues.second->exists(L(0)));
}

/* ************************************************************************* */
namespace edge_se3_trackxyz_dataset {

const Point3 kP{2.0, 1.0, 3.0};
const Unit3 bearing = Unit3::FromPoint3(kP);
const double range = kP.norm();
const Matrix3 pointInformation =
    100.0 * I_3x3 -
    96.0 * bearing.unitVector() * bearing.unitVector().transpose();

Matrix3 bearingRangeJacobian() {
  Matrix32 DkP_dbearing;
  Matrix31 DkP_drange;
  bearing.scaled(range, DkP_dbearing, DkP_drange);
  Matrix3 J;
  J.leftCols<2>() = DkP_dbearing;
  J.rightCols<1>() = DkP_drange;
  return J;
}

// Verifies edge parsing, frame conventions, information conversion, and that
// an unreferenced nonidentity offset is accepted.
TEST(dataSet, load3DEdgeSE3TrackXYZ) {
  const string filename = findExampleDataFile("edge_se3_trackxyz_example");
  const auto [graph, initial] = load3D(filename);

  EXPECT_LONGS_EQUAL(1, graph->size());
  EXPECT_LONGS_EQUAL(2, initial->size());
  const auto factor = graph->at<BearingRangeFactor<Pose3, Point3>>(0);
  EXPECT_LONGS_EQUAL(7, factor->key<1>());
  EXPECT_LONGS_EQUAL(L(9), factor->key<2>());

  const auto &measured = factor->measured();
  EXPECT(assert_equal(kP, measured.bearing().scaled(measured.range()), 1e-9));

  const auto model =
      std::dynamic_pointer_cast<noiseModel::Gaussian>(factor->noiseModel());
  EXPECT(model);
  if (model) {
    const Matrix3 J = bearingRangeJacobian();
    EXPECT(assert_equal(J.transpose() * pointInformation * J,
                        model->information(), 1e-8));
  }

  EXPECT(assert_equal(Vector3::Zero(), factor->unwhitenedError(*initial),
                      1e-9));
}

// Verifies that track measurements round-trip through writeG2o.
TEST(dataSet, writeG2oEdgeSE3TrackXYZ) {
  const string filename = findExampleDataFile("edge_se3_trackxyz_example");
  const auto [expectedGraph, expectedValues] = load3D(filename);
  const string rewritten = createRewrittenFileName(filename);

  writeG2o(*expectedGraph, *expectedValues, rewritten);
  const auto [actualGraph, actualValues] = load3D(rewritten);

  EXPECT(assert_equal(*expectedValues, *actualValues, 1e-4));
  EXPECT(assert_equal(*expectedGraph, *actualGraph, 1e-4));
}

// Verifies that the loader does not synthesize a missing landmark vertex.
TEST(dataSet, load3DEdgeSE3TrackXYZMissingVertex) {
  const string filename =
      findExampleDataFile("edge_se3_trackxyz_missing_vertex");
  CHECK_EXCEPTION(load3D(filename), std::invalid_argument);
}

// Verifies that a zero-range track measurement is rejected.
TEST(dataSet, load3DEdgeSE3TrackXYZZeroRange) {
  const string filename =
      findExampleDataFile("edge_se3_trackxyz_zero_range");
  CHECK_EXCEPTION(load3D(filename), std::invalid_argument);
}

// Verifies that only offsets referenced by track measurements must be identity.
TEST(dataSet, load3DEdgeSE3TrackXYZNonidentityOffset) {
  const string filename =
      findExampleDataFile("edge_se3_trackxyz_nonidentity_offset");
  CHECK_EXCEPTION(load3D(filename), std::invalid_argument);
}

}  // namespace edge_se3_trackxyz_dataset
/* ************************************************************************* */

/* ************************************************************************* */
static NonlinearFactorGraph expectedGraph(const SharedNoiseModel& model) {
  NonlinearFactorGraph g;
  using Factor = BetweenFactor<Pose2>;
  g.emplace_shared<Factor>(0, 1, Pose2(1.030390, 0.011350, -0.081596), model);
  g.emplace_shared<Factor>(1, 2, Pose2(1.013900, -0.058639, -0.220291), model);
  g.emplace_shared<Factor>(2, 3, Pose2(1.027650, -0.007456, -0.043627), model);
  g.emplace_shared<Factor>(3, 4, Pose2(-0.012016, 1.004360, 1.560229), model);
  g.emplace_shared<Factor>(4, 5, Pose2(1.016030, 0.014565, -0.030930), model);
  g.emplace_shared<Factor>(5, 6, Pose2(1.023890, 0.006808, -0.007452), model);
  g.emplace_shared<Factor>(6, 7, Pose2(0.957734, 0.003159, 0.082836), model);
  g.emplace_shared<Factor>(7, 8, Pose2(-1.023820, -0.013668, -3.084560), model);
  g.emplace_shared<Factor>(8, 9, Pose2(1.023440, 0.013984, -0.127624), model);
  g.emplace_shared<Factor>(9, 10, Pose2(1.003350, 0.022250, -0.195918), model);
  g.emplace_shared<Factor>(5, 9, Pose2(0.033943, 0.032439, 3.073637), model);
  g.emplace_shared<Factor>(3, 10, Pose2(0.044020, 0.988477, -1.553511), model);
  return g;
}

/* ************************************************************************* */
TEST(dataSet, readG2o) {
  const string g2oFile = findExampleDataFile("pose2example");
  const auto [actualGraph, actualValues] = readG2o(g2oFile);

  auto model = noiseModel::Diagonal::Precisions(
      Vector3(44.721360, 44.721360, 30.901699));
  EXPECT(assert_equal(expectedGraph(model), *actualGraph, 1e-5));

  Values expectedValues;
  expectedValues.insert(0, Pose2(0.000000, 0.000000, 0.000000));
  expectedValues.insert(1, Pose2(1.030390, 0.011350, -0.081596));
  expectedValues.insert(2, Pose2(2.036137, -0.129733, -0.301887));
  expectedValues.insert(3, Pose2(3.015097, -0.442395, -0.345514));
  expectedValues.insert(4, Pose2(3.343949, 0.506678, 1.214715));
  expectedValues.insert(5, Pose2(3.684491, 1.464049, 1.183785));
  expectedValues.insert(6, Pose2(4.064626, 2.414783, 1.176333));
  expectedValues.insert(7, Pose2(4.429778, 3.300180, 1.259169));
  expectedValues.insert(8, Pose2(4.128877, 2.321481, -1.825391));
  expectedValues.insert(9, Pose2(3.884653, 1.327509, -1.953016));
  expectedValues.insert(10, Pose2(3.531067, 0.388263, -2.148934));
  EXPECT(assert_equal(expectedValues, *actualValues, 1e-5));
}

/* ************************************************************************* */
TEST(dataSet, readG2oHuber) {
  const string g2oFile = findExampleDataFile("pose2example");
  bool is3D = false;
  const auto [actualGraph, actualValues] =
      readG2o(g2oFile, is3D, KernelFunctionTypeHUBER);

  auto baseModel = noiseModel::Diagonal::Precisions(
      Vector3(44.721360, 44.721360, 30.901699));
  auto model = noiseModel::Robust::Create(
      noiseModel::mEstimator::Huber::Create(1.345), baseModel);

  EXPECT(assert_equal(expectedGraph(model), *actualGraph, 1e-5));
}

/* ************************************************************************* */
TEST(dataSet, readG2oTukey) {
  const string g2oFile = findExampleDataFile("pose2example");
  bool is3D = false;
  const auto [actualGraph, actualValues] =
      readG2o(g2oFile, is3D, KernelFunctionTypeTUKEY);

  auto baseModel = noiseModel::Diagonal::Precisions(
      Vector3(44.721360, 44.721360, 30.901699));
  auto model = noiseModel::Robust::Create(
      noiseModel::mEstimator::Tukey::Create(4.6851), baseModel);

  EXPECT(assert_equal(expectedGraph(model), *actualGraph, 1e-5));
}

/* ************************************************************************* */
TEST( dataSet, writeG2o)
{
  const string g2oFile = findExampleDataFile("pose2example");
  const auto [expectedGraph, expectedValues] = readG2o(g2oFile);

  const string filenameToWrite = createRewrittenFileName(g2oFile);
  writeG2o(*expectedGraph, *expectedValues, filenameToWrite);

  const auto [actualGraph, actualValues] = readG2o(filenameToWrite);
  EXPECT(assert_equal(*expectedValues,*actualValues,1e-5));
  EXPECT(assert_equal(*expectedGraph,*actualGraph,1e-5));
}

/* ************************************************************************* */
TEST( dataSet, writeG2o3D)
{
  const string g2oFile = findExampleDataFile("pose3example");
  bool is3D = true;
  const auto [expectedGraph, expectedValues] = readG2o(g2oFile, is3D);

  const string filenameToWrite = createRewrittenFileName(g2oFile);
  writeG2o(*expectedGraph, *expectedValues, filenameToWrite);

  const auto [actualGraph, actualValues] = readG2o(filenameToWrite, is3D);
  EXPECT(assert_equal(*expectedValues,*actualValues,1e-4));
  EXPECT(assert_equal(*expectedGraph,*actualGraph,1e-4));
}

/* ************************************************************************* */
TEST( dataSet, writeG2o3DNonDiagonalNoise)
{
  const string g2oFile = findExampleDataFile("pose3example-offdiagonal");
  bool is3D = true;
  const auto [expectedGraph, expectedValues] = readG2o(g2oFile, is3D);

  const string filenameToWrite = createRewrittenFileName(g2oFile);
  writeG2o(*expectedGraph, *expectedValues, filenameToWrite);

  const auto [actualGraph, actualValues] = readG2o(filenameToWrite, is3D);
  EXPECT(assert_equal(*expectedValues,*actualValues,1e-4));
  EXPECT(assert_equal(*expectedGraph,*actualGraph,1e-4));
}

/* ************************************************************************* */
// Helpers for the writer precision tests: they inspect the written text
// itself, because reading a file back loses information (for example, noise
// models are rebuilt from information matrices).
namespace {

// Returns the whitespace-separated tokens of the first line that starts with
// `tag`, without the tag itself.
vector<string> tokensOfLine(const string& filename, const string& tag) {
  ifstream stream(filename);
  string line;
  while (getline(stream, line)) {
    istringstream words(line);
    string first;
    words >> first;
    if (first != tag) continue;
    vector<string> tokens;
    for (string token; words >> token;) tokens.push_back(token);
    return tokens;
  }
  return {};
}

// Parses tokens[first, first + count) as doubles.
vector<double> numbers(const vector<string>& tokens, size_t first,
                       size_t count) {
  vector<double> values;
  for (size_t i = first; i < first + count && i < tokens.size(); ++i) {
    values.push_back(stod(tokens[i]));
  }
  return values;
}

// True if every parsed value equals the expected one.
bool exactlyEqual(const vector<double>& actual, const vector<double>& expected) {
  return actual == expected;
}

// Values with no short decimal representation, far from the origin.
const Pose2 kPose0(1234.56789, -987.654321, 0.123456789);
const Pose2 kPose1(1236.0123456, -985.4321098, 0.987654321);

Matrix3 someInformation() {
  Matrix3 covariance;
  covariance << 0.0123457, 0.0011111, 0.0002222,  //
      0.0011111, 0.0345679, 0.0003333,            //
      0.0002222, 0.0003333, 0.0056789;
  return covariance.inverse();
}

NonlinearFactorGraph graph2D() {
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<Pose2>>(
      0, 1, kPose0.between(kPose1),
      noiseModel::Gaussian::Information(someInformation()));
  return graph;
}

Values values2D() {
  Values values;
  values.insert(0, kPose0);
  values.insert(1, kPose1);
  return values;
}

vector<double> vertexNumbers2D(const Pose2& pose) {
  return {pose.x(), pose.y(), pose.theta()};
}

// Expected EDGE_SE2 payload: measurement then upper-triangular information.
vector<double> edgeNumbers2D() {
  const Pose2 measured = kPose0.between(kPose1);
  const Matrix3 information = someInformation();
  const auto model = noiseModel::Gaussian::Information(information);
  const Matrix3 info = model->R().transpose() * model->R();
  vector<double> expected = vertexNumbers2D(measured);
  for (size_t i = 0; i < 3; i++)
    for (size_t j = i; j < 3; j++) expected.push_back(info(i, j));
  return expected;
}

// Scratch file in the temporary directory, so no test output lands in the
// source tree.
string outputFile(const string& name) {
  return (std::filesystem::temp_directory_path() / ("testDataset" + name))
      .string();
}

}  // namespace

/* ************************************************************************* */
// Dynamic vectors of size two are landmarks, whichever factors observe them.
TEST(dataSet, writeG2oDynamicPoint2) {
  const auto model = noiseModel::Diagonal::Sigmas(Vector2(0.1, 0.2));
  NonlinearFactorGraph graph;
  graph.emplace_shared<BearingRangeFactor<Pose2, Point2>>(
      0, L(1), Rot2::fromAngle(0.5), 2.0, model);
  graph.emplace_shared<BearingRangeFactor<Pose2, Point2>>(
      0, L(2), Rot2::fromAngle(-3.0), 4.0, noiseModel::Unit::Create(2));
  const NonlinearFactorGraph expectedGraph(graph);
  graph.emplace_shared<PriorFactor<Vector>>(L(3), Vector{{6.0, 7.0}}, model);

  Values expectedValues;
  expectedValues.insert(0, Pose2(1.0, 2.0, 0.5));
  expectedValues.insert(L(1), Point2(2.0, 3.0));
  expectedValues.insert(L(2), Point2(4.0, 5.0));
  expectedValues.insert(L(3), Point2(6.0, 7.0));

  Values values;
  values.insert(0, Pose2(1.0, 2.0, 0.5));
  values.insert(L(1), Vector{{2.0, 3.0}});
  values.insert(L(2), Point2(4.0, 5.0));
  values.insert(L(3), Vector{{6.0, 7.0}});
  values.insert(L(4), Vector{{8.0}});
  values.insert(L(5), Vector{{1.0, 2.0, 3.0, 4.0}});

  const string filename = outputFile(".dynamic2.g2o");
  writeG2o(graph, values, filename);
  EXPECT(exactlyEqual(numbers(tokensOfLine(filename, "BR"), 0, 6),
                      {0, 1, 0.5, 2.0, 0.1, 0.2}));
  const auto [actualGraph, actualValues] = readG2o(filename);
  EXPECT(assert_equal(expectedValues, *actualValues, 1e-9));
  EXPECT(assert_equal(expectedGraph, *actualGraph, 1e-9));
}

// Dynamic vectors of size three are landmarks, including velocities.
TEST(dataSet, writeG2oDynamicPoint3) {
  const auto [graph, fixed] =
      readG2o(findExampleDataFile("edge_se3_trackxyz_example"), true);
  const Point3 point = fixed->at<Point3>(L(9));
  const string filename = outputFile(".dynamic3.g2o");
  Values values(*fixed);
  values.erase(L(9));
  CHECK_EXCEPTION(writeG2o(*graph, values, filename), std::invalid_argument);
  values.insert(L(9), Vector{{2.0, 3.0}});
  CHECK_EXCEPTION(writeG2o(*graph, values, filename), NoMatchFoundForFixed);
  values.erase(L(9));
  values.insert(L(9), Vector(point));
  values.insert(V(10), Vector{{1.0, 2.0, 3.0}});

  writeG2o(*graph, values, filename);
  const auto [actualGraph, actualValues] = readG2o(filename, true);
  Values expectedValues(*fixed);
  expectedValues.insert(L(10), Point3(1.0, 2.0, 3.0));
  EXPECT(assert_equal(expectedValues, *actualValues, 1e-4));
  EXPECT(assert_equal(*graph, *actualGraph, 1e-4));
}

// Odometry must initialize missing poses before observations use them.
TEST(dataSet, writeG2oOdometryBeforeBearingRange) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<BearingRangeFactor<Pose2, Point2>>(
      2, L(3), Rot2(), 2.0, noiseModel::Unit::Create(2));
  const auto model = noiseModel::Unit::Create(3);
  graph.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(10, 0, 0), model);
  graph.emplace_shared<BetweenFactor<Pose2>>(1, 2, Pose2(0, 4, 0), model);

  const string filename = outputFile(".odometryFirst.g2o");
  writeG2o(graph, Values(), filename);
  const auto [factors, values] = readG2o(filename);
  EXPECT_LONGS_EQUAL(3, factors->size());
  EXPECT(assert_equal(Pose2(10, 4, 0), values->at<Pose2>(2)));
  EXPECT(assert_equal(Point2(12, 4), values->at<Point2>(L(3))));
}

// Real 2D bearing-range observations survive a round trip.
TEST(dataSet, writeG2oBearingRange2D) {
  const auto [expectedGraph, expectedValues] =
      load2D(findExampleDataFile("example"));
  DatasetWriteOptions options;
  options.vertexPrecision = DatasetPrecision::MaxDigits10;
  options.measurementPrecision = DatasetPrecision::MaxDigits10;

  const string filename = outputFile(".bearingrange2.g2o");
  writeG2o(*expectedGraph, *expectedValues, filename, options);
  const auto [actualGraph, actualValues] = readG2o(filename);
  EXPECT_LONGS_EQUAL(516, actualGraph->size());
  EXPECT(assert_equal(*expectedValues, *actualValues, 1e-9));
  EXPECT(assert_equal(*expectedGraph, *actualGraph, 1e-9));
}

// Observations that a BR record cannot represent are not written.
TEST(dataSet, writeG2oSkipsUnsupportedBearingRange2D) {
  using BearingRangeFactor2D = BearingRangeFactor<Pose2, Point2>;
  const auto unit = noiseModel::Unit::Create(2);
  const double infinity = std::numeric_limits<double>::infinity();
  const Matrix2 covariance{{2.0, 0.5}, {0.5, 1.0}};
  const vector<SharedNoiseModel> models{
      noiseModel::Gaussian::Covariance(covariance),
      noiseModel::Robust::Create(noiseModel::mEstimator::Huber::Create(1.345),
                                 unit),
      noiseModel::Diagonal::Sigmas(Vector2(0.1, infinity)),
      noiseModel::Unit::Create(3), nullptr};

  NonlinearFactorGraph graph;
  for (const auto& model : models) {
    graph.emplace_shared<BearingRangeFactor2D>(0, L(1), Rot2(), 1.0, model);
  }
  graph.emplace_shared<BearingRangeFactor2D>(0, L(1), Rot2(), infinity, unit);
  graph.emplace_shared<BearingRangeFactor2D>();
  graph.push_back(graph2D());
  Values values = values2D();
  values.insert(L(1), Point2(1.0, 0.0));

  const string filename = outputFile(".unsupported2.g2o");
  writeG2o(graph, values, filename);
  EXPECT(tokensOfLine(filename, "BR").empty());
  const auto [actualGraph, actualValues] = readG2o(filename);
  EXPECT_LONGS_EQUAL(3, actualValues->size());
  EXPECT_LONGS_EQUAL(1, actualGraph->size());
}

/* ************************************************************************* */
// Both Pose3 edge formats give a whitened translation error of 10.
TEST(dataSet, readG2o3DRobustKernels) {
  const string filename = outputFile(".robust.g2o");
  {
    ofstream file(filename);
    file << "VERTEX_SE3:QUAT 0 0 0 0 0 0 0 1\n"
         << "VERTEX_SE3:QUAT 1 5 0 0 0 0 0 1\n"
         << "EDGE_SE3:QUAT 0 1 0 0 0 0 0 0 1 "
         << "4 0 0 0 0 0 1 0 0 0 0 1 0 0 0 1 0 0 1 0 1\n"
         << "EDGE3 0 1 0 0 0 0 0 0 "
         << "1 0 0 0 0 0 1 0 0 0 0 1 0 0 0 4 0 0 1 0 1\n";
  }

  const auto [plain, values] = readG2o(filename, true);
  const auto huber = readG2o(filename, true, KernelFunctionTypeHUBER).first;
  const auto tukey = readG2o(filename, true, KernelFunctionTypeTUKEY).first;
  for (size_t i = 0; i < 2; ++i) {
    EXPECT_DOUBLES_EQUAL(50.0, plain->at(i)->error(*values), 1e-10);
    EXPECT_DOUBLES_EQUAL(1.345 * (10 - 1.345 / 2), huber->at(i)->error(*values),
                         1e-10);
    EXPECT_DOUBLES_EQUAL(4.6851 * 4.6851 / 6, tukey->at(i)->error(*values),
                         1e-10);
  }
}

/* ************************************************************************* */
// Huber edges retain the original measurements and precisions on plain reload.
TEST(dataSet, writeG2oHuber) {
  const string input = findExampleDataFile("pose2example");
  const auto [expected, initial] = readG2o(input);
  const auto [robust, values] = readG2o(input, false, KernelFunctionTypeHUBER);
  const string filename = outputFile(".huber.g2o");
  writeG2o(*robust, *values, filename);
  const auto [actual, reloaded] = readG2o(filename);
  EXPECT(assert_equal(*expected, *actual, 1e-5));
}

/* ************************************************************************* */
// Tukey edges retain the full Pose3 information matrix, including cross terms.
TEST(dataSet, writeG2o3DTukey) {
  const auto [expected, values] =
      readG2o(findExampleDataFile("pose3example-offdiagonal"), true);
  const auto edge = expected->at<BetweenFactor<Pose3>>(0);
  const auto model = noiseModel::Robust::Create(
      noiseModel::mEstimator::Tukey::Create(4.6851), edge->noiseModel());
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<Pose3>>(edge->key1(), edge->key2(),
                                             edge->measured(), model);
  const string filename = outputFile(".tukey.g2o");
  DatasetWriteOptions options;
  options.measurementPrecision = DatasetPrecision::MaxDigits10;
  writeG2o(graph, *values, filename, options);
  const auto [actual, reloaded] = readG2o(filename, true);
  EXPECT(assert_equal(*expected, *actual, 1e-9));
}

/* ************************************************************************* */
// A second robust wrapper is still non-Gaussian after one unwrap.
TEST(dataSet, writeG2oRejectsNestedRobust) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);
  const auto model = noiseModel::Robust::Create(
      huber, noiseModel::Robust::Create(huber, noiseModel::Unit::Create(3)));
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<Pose2>>(0, 1, Pose2(), model);
  CHECK_EXCEPTION(writeG2o(graph, values2D(), outputFile(".nested.g2o")),
                  std::invalid_argument);
}

/* ************************************************************************* */
// With default options the writers keep their historical six significant
// digits, so committed datasets stay reproducible.
TEST(dataSet, writeG2oDefaultPrecisionIsUnchanged) {
  const string filename = outputFile(".default.g2o");
  writeG2o(graph2D(), values2D(), filename);
  const auto vertex = tokensOfLine(filename, "VERTEX_SE2");
  CHECK(vertex.size() == 4);
  EXPECT(vertex[1] == "1234.57");
  EXPECT(vertex[2] == "-987.654");
  EXPECT(vertex[3] == "0.123457");
  const auto edge = tokensOfLine(filename, "EDGE_SE2");
  CHECK(edge.size() == 11);
  // Six significant digits, as the stream default would print them.
  ostringstream expected;
  expected << kPose0.between(kPose1).x();
  EXPECT(edge[2] == expected.str());
  EXPECT(edge[2] != to_string(kPose0.between(kPose1).x()));
}

/* ************************************************************************* */
// Both MaxDigits10 and ShortestRoundTrip reproduce every vertex and measurement
// value (including information matrix entries) exactly.
TEST(dataSet, writeG2oExactPrecisionModes) {
  for (const auto mode :
       {DatasetPrecision::MaxDigits10, DatasetPrecision::ShortestRoundTrip}) {
    DatasetWriteOptions options;
    options.vertexPrecision = mode;
    options.measurementPrecision = mode;
    const string filename = outputFile(".exact.g2o");
    writeG2o(graph2D(), values2D(), filename, options);

    const auto vertices = tokensOfLine(filename, "VERTEX_SE2");
    EXPECT(exactlyEqual(numbers(vertices, 1, 3), vertexNumbers2D(kPose0)));
    const auto edge = tokensOfLine(filename, "EDGE_SE2");
    EXPECT(exactlyEqual(numbers(edge, 2, 9), edgeNumbers2D()));
  }
}

/* ************************************************************************* */
// Vertices and measurements are controlled independently.
TEST(dataSet, writeG2oPrecisionIsIndependent) {
  const string filename = outputFile(".independent.g2o");

  DatasetWriteOptions exactVertices;
  exactVertices.vertexPrecision = DatasetPrecision::ShortestRoundTrip;
  writeG2o(graph2D(), values2D(), filename, exactVertices);
  EXPECT(exactlyEqual(numbers(tokensOfLine(filename, "VERTEX_SE2"), 1, 3),
                      vertexNumbers2D(kPose0)));
  EXPECT(!exactlyEqual(numbers(tokensOfLine(filename, "EDGE_SE2"), 2, 9),
                       edgeNumbers2D()));

  DatasetWriteOptions exactMeasurements;
  exactMeasurements.measurementPrecision = DatasetPrecision::MaxDigits10;
  writeG2o(graph2D(), values2D(), filename, exactMeasurements);
  EXPECT(!exactlyEqual(numbers(tokensOfLine(filename, "VERTEX_SE2"), 1, 3),
                       vertexNumbers2D(kPose0)));
  EXPECT(exactlyEqual(numbers(tokensOfLine(filename, "EDGE_SE2"), 2, 9),
                      edgeNumbers2D()));
}

/* ************************************************************************* */
// The shortest mode is compact where max_digits10 is not.
TEST(dataSet, writeG2oShortestRoundTripIsCompact) {
  Values values;
  values.insert(0, Pose2(0.1, 0.25, 0.5));
  const string filename = outputFile(".compact.g2o");

  DatasetWriteOptions options;
  options.vertexPrecision = DatasetPrecision::ShortestRoundTrip;
  writeG2o(NonlinearFactorGraph(), values, filename, options);
  const auto shortest = tokensOfLine(filename, "VERTEX_SE2");
  EXPECT((shortest == vector<string>{"0", "0.1", "0.25", "0.5"}));

  options.vertexPrecision = DatasetPrecision::MaxDigits10;
  writeG2o(NonlinearFactorGraph(), values, filename, options);
  EXPECT(tokensOfLine(filename, "VERTEX_SE2")[1] == "0.10000000000000001");
}

/* ************************************************************************* */
// 3D poses and edges honor the options too.
TEST(dataSet, writeG2o3DExactPrecisionModes) {
  const Pose3 pose0(Rot3::RzRyRx(0.1, -0.2, 0.3),
                    Point3(1234.56789, -987.654321, 42.4242424));
  const Pose3 pose1(Rot3::RzRyRx(-0.4, 0.5, 0.6),
                    Point3(1236.0123456, -985.4321098, 43.2109876));
  Values values;
  values.insert(0, pose0);
  values.insert(1, pose1);
  Matrix6 covariance = I_6x6 * 0.0123457;
  covariance(0, 5) = covariance(5, 0) = 0.0011111;
  const auto model = noiseModel::Gaussian::Covariance(covariance);
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<Pose3>>(0, 1, pose0.between(pose1), model);

  const Pose3 measured = pose0.between(pose1);
  const Matrix6 info = model->R().transpose() * model->R();
  Matrix6 infoG2o = I_6x6;
  infoG2o.block<3, 3>(0, 0) = info.block<3, 3>(3, 3);
  infoG2o.block<3, 3>(3, 3) = info.block<3, 3>(0, 0);
  infoG2o.block<3, 3>(0, 3) = info.block<3, 3>(3, 0);
  infoG2o.block<3, 3>(3, 0) = info.block<3, 3>(0, 3);
  const auto quaternion = [](const Pose3& pose) {
    const auto q = pose.rotation().toQuaternion();
    return vector<double>{pose.x(), pose.y(), pose.z(),
                          q.x(),    q.y(),    q.z(),  q.w()};
  };
  vector<double> expectedEdge = quaternion(measured);
  for (size_t i = 0; i < 6; i++)
    for (size_t j = i; j < 6; j++) expectedEdge.push_back(infoG2o(i, j));

  for (const auto mode :
       {DatasetPrecision::MaxDigits10, DatasetPrecision::ShortestRoundTrip}) {
    DatasetWriteOptions options;
    options.vertexPrecision = mode;
    options.measurementPrecision = mode;
    const string filename = outputFile(".3d.g2o");
    writeG2o(graph, values, filename, options);
    EXPECT(exactlyEqual(numbers(tokensOfLine(filename, "VERTEX_SE3:QUAT"), 1, 7),
                        quaternion(pose0)));
    EXPECT(exactlyEqual(numbers(tokensOfLine(filename, "EDGE_SE3:QUAT"), 2, 28),
                        expectedEdge));
    // The exact output also reads back.
    const bool is3D = true;
    const auto [readGraph, readValues] = readG2o(filename, is3D);
    EXPECT(assert_equal(values, *readValues, 1e-12));
  }
}

/* ************************************************************************* */
// A directory cannot be opened as an output file.
TEST(dataSet, writeG2oRejectsDirectory) {
  CHECK_EXCEPTION(writeG2o(graph2D(), values2D(), "."), std::ios_base::failure);
}

/* ************************************************************************* */
// save2D must also report the failure to open the destination.
TEST(dataSet, save2DRejectsDirectory) {
  const auto model = noiseModel::Diagonal::Sigmas(Vector3::Ones());
  CHECK_EXCEPTION(save2D(graph2D(), values2D(), model, "."),
                  std::ios_base::failure);
}

/* ************************************************************************* */
// save2D accepts the same options and keeps its default output.
TEST(dataSet, save2DPrecision) {
  const auto model = noiseModel::Diagonal::Sigmas(Vector3(0.123457, 0.234568, 0.345679));
  const string filename = outputFile(".save2d.txt");

  save2D(graph2D(), values2D(), model, filename);
  EXPECT(tokensOfLine(filename, "VERTEX2")[1] == "1234.57");

  const Pose2 inverse = kPose0.between(kPose1).inverse();
  const Matrix3 R = model->R();
  const Matrix3 RR = R.transpose() * R;
  const vector<double> expectedEdge{
      inverse.x(), inverse.y(), inverse.theta(), RR(0, 0), RR(0, 1),
      RR(1, 1),    RR(2, 2),    RR(0, 2),        RR(1, 2)};
  const vector<double> expectedVertex = vertexNumbers2D(kPose0);

  for (const auto mode :
       {DatasetPrecision::MaxDigits10, DatasetPrecision::ShortestRoundTrip}) {
    DatasetWriteOptions options;
    options.vertexPrecision = mode;
    options.measurementPrecision = mode;
    save2D(graph2D(), values2D(), model, filename, options);
    EXPECT(exactlyEqual(numbers(tokensOfLine(filename, "VERTEX2"), 1, 3),
                        expectedVertex));
    EXPECT(exactlyEqual(numbers(tokensOfLine(filename, "EDGE2"), 2, 9),
                        expectedEdge));
  }

  // Independent control: exact vertices, default measurements.
  DatasetWriteOptions options;
  options.vertexPrecision = DatasetPrecision::ShortestRoundTrip;
  save2D(graph2D(), values2D(), model, filename, options);
  EXPECT(exactlyEqual(numbers(tokensOfLine(filename, "VERTEX2"), 1, 3),
                      expectedVertex));
  EXPECT(!exactlyEqual(numbers(tokensOfLine(filename, "EDGE2"), 2, 9),
                       expectedEdge));
}

/* ************************************************************************* */
// EDGE_SE3_TRACKXYZ edges keep their twelve digits by default and follow the
// measurement option otherwise; vertices keep six digits by default.
TEST(dataSet, writeG2oTrackXYZPrecision) {
  const auto [graph, values] =
      load3D(findExampleDataFile("edge_se3_trackxyz_example"));
  const string filename = outputFile(".trackxyz.g2o");

  // Exact reference values from the shortest round-trip output.
  DatasetWriteOptions exact;
  exact.vertexPrecision = DatasetPrecision::ShortestRoundTrip;
  exact.measurementPrecision = DatasetPrecision::ShortestRoundTrip;
  writeG2o(*graph, *values, filename, exact);
  const auto exactEdge =
      numbers(tokensOfLine(filename, "EDGE_SE3_TRACKXYZ"), 3, 9);
  const auto exactVertex =
      numbers(tokensOfLine(filename, "VERTEX_SE3:QUAT"), 1, 7);
  CHECK(exactEdge.size() == 9);
  CHECK(exactVertex.size() == 7);

  // Formats `value` as an ostream with `digits` significant digits would.
  const auto formatted = [](double value, int digits) {
    ostringstream stream;
    stream << setprecision(digits) << value;
    return stream.str();
  };
  const auto matches = [&](const vector<string>& tokens, size_t first,
                           const vector<double>& expected, int digits) {
    for (size_t i = 0; i < expected.size(); ++i) {
      if (tokens[first + i] != formatted(expected[i], digits)) return false;
    }
    return true;
  };

  writeG2o(*graph, *values, filename);
  const auto edge = tokensOfLine(filename, "EDGE_SE3_TRACKXYZ");
  CHECK(edge.size() == 12);
  EXPECT(matches(edge, 3, exactEdge, 12));
  const auto vertex = tokensOfLine(filename, "VERTEX_SE3:QUAT");
  CHECK(vertex.size() == 8);
  EXPECT(matches(vertex, 1, exactVertex, 6));

  DatasetWriteOptions measurements;
  measurements.measurementPrecision = DatasetPrecision::MaxDigits10;
  writeG2o(*graph, *values, filename, measurements);
  EXPECT(matches(tokensOfLine(filename, "EDGE_SE3_TRACKXYZ"), 3, exactEdge,
                 17));
  EXPECT(matches(tokensOfLine(filename, "VERTEX_SE3:QUAT"), 1, exactVertex,
                 6));
}

/* ************************************************************************* */
namespace {
// Switches the C numeric locale to one with a decimal comma for the lifetime of
// the object and restores the previous one afterwards. `active()` is false when
// the machine has no such locale installed.
class ScopedCommaLocale {
 public:
  ScopedCommaLocale() {
    const char* previous = std::setlocale(LC_NUMERIC, nullptr);
    previous_ = previous ? previous : "C";
    for (const char* name : {"fr_FR.UTF-8", "de_DE.UTF-8", "fr_FR.utf8",
                             "de_DE.utf8", "fr_FR", "de_DE"}) {
      if (std::setlocale(LC_NUMERIC, name) &&
          string(std::localeconv()->decimal_point) == ",") {
        active_ = true;
        return;
      }
    }
    std::setlocale(LC_NUMERIC, previous_.c_str());
  }
  ~ScopedCommaLocale() { std::setlocale(LC_NUMERIC, previous_.c_str()); }
  bool active() const { return active_; }

 private:
  string previous_;
  bool active_ = false;
};
}  // namespace

/* ************************************************************************* */
// The fallback must write a decimal point whatever the C locale is, and must
// still choose the shortest digits that read back exactly.
TEST(dataSet, shortestRoundTripFallbackIgnoresLocale) {
  const std::vector<std::pair<double, string>> cases{
      {1.25, "1.25"},   {0.5, "0.5"},          {-0.1, "-0.1"},
      {1234.56789, "1234.56789"},              {1e-300, "1e-300"},
      {100.0, "1e+02"},   {0.0, "0"}};
  {
    ScopedCommaLocale locale;
    if (!locale.active()) {
      std::cout << "no decimal-comma locale installed; checking the C locale only"
                << std::endl;
    }
    for (const auto& [value, text] : cases) {
      EXPECT(internal::shortestRoundTripFallback(value) == text);
    }
  }
  EXPECT(string(std::setlocale(LC_NUMERIC, nullptr)) == "C");
}

/* ************************************************************************* */
// Files written under a decimal-comma C locale must still reload, for both
// writers and whichever of vertices and measurements use the shortest mode.
TEST(dataSet, shortestRoundTripWritesReloadableFilesInCommaLocale) {
  const auto model = noiseModel::Diagonal::Sigmas(Vector3(0.1, 0.2, 0.3));
  const string filename = outputFile(".locale.g2o");

  for (const bool vertices : {true, false}) {
    for (const bool measurements : {true, false}) {
      if (!vertices && !measurements) continue;
      DatasetWriteOptions options;
      if (vertices) options.vertexPrecision = DatasetPrecision::ShortestRoundTrip;
      if (measurements)
        options.measurementPrecision = DatasetPrecision::ShortestRoundTrip;

      for (const bool useSave2D : {false, true}) {
        ScopedCommaLocale locale;
        if (!locale.active()) return;  // nothing to check on this machine
        if (useSave2D) {
          save2D(graph2D(), values2D(), model, filename, options);
        } else {
          writeG2o(graph2D(), values2D(), filename, options);
        }
        // The text must not contain a decimal comma.
        ifstream file(filename);
        const string text((std::istreambuf_iterator<char>(file)),
                          std::istreambuf_iterator<char>());
        EXPECT(text.find(',') == string::npos);

        // save2D writes information in the GRAPH noise order, not g2o's.
        const GraphAndValues loaded =
            useSave2D ? load2D(filename, SharedNoiseModel(), 0, false, true,
                               NoiseFormatGRAPH)
                      : readG2o(filename, false);
        EXPECT_LONGS_EQUAL(1, loaded.first->size());
        EXPECT_LONGS_EQUAL(2, loaded.second->size());
        if (vertices && loaded.second->size() == 2) {
          EXPECT(loaded.second->at<Pose2>(0).equals(kPose0, 0));
          EXPECT(loaded.second->at<Pose2>(1).equals(kPose1, 0));
        }
      }
    }
  }
}

/* ************************************************************************* */
namespace skipped_lines_2d {

const string kVertices =
    "VERTEX_SE2 0 0 0 0\nVERTEX_SE2 1 1 0 0\nVERTEX_SE2 2 2 0 0\n";
const string kEdge01 = "EDGE_SE2 0 1 1 0 0 100 0 0 100 0 1000\n";
const string kEdge12 = "EDGE_SE2 1 2 1 0 0 100 0 0 100 0 1000\n";
const string kEdge02 = "EDGE_SE2 0 2 2 0 0 100 0 0 100 0 1000\n";
const string kLandmarks = "BR 1 7 0.5 2 0.1 0.2\nLANDMARK 2 8 3 4 1 0 1\n";

string writeFile(const string& contents) {
  const string filename = outputFile(".skipped.g2o");
  ofstream(filename) << contents;
  return filename;
}

// Lines that load2D does not use must not affect the lines after them, however
// few numbers they contain.
TEST(dataSet, readG2oSkipsUnusedLines) {
  const auto [expectedGraph, expectedValues] =
      readG2o(writeFile(kVertices + kEdge01 + kEdge12 + kLandmarks));
  CHECK(expectedGraph->size() == 4);
  CHECK(expectedValues->size() == 5);

  for (const string line : {"FIX 0", "FIX 0 1", "# loop closures", "#"}) {
    const string skipped = line + "\n";
    const auto [graph, values] =
        readG2o(writeFile(kVertices + skipped + kEdge01 + skipped + kEdge12 +
                          skipped + kLandmarks));
    EXPECT(assert_equal(*expectedGraph, *graph));
    EXPECT(assert_equal(*expectedValues, *values));
  }
}

// An edge beyond maxIndex is left out, but the edges after it are kept.
TEST(dataSet, load2DKeepsEdgesAfterMaxIndex) {
  const auto [graph, values] = load2D(
      writeFile(kVertices + kEdge01 + kEdge12 + kEdge02 + kEdge01), nullptr, 1);
  EXPECT_LONGS_EQUAL(2, graph->size());
  EXPECT_LONGS_EQUAL(2, values->size());
}

// A malformed edge is still an error, also after a skipped line.
TEST(dataSet, readG2oRejectsMalformedEdge) {
  const string malformed = "EDGE_SE2 0 1 oops\n";
  CHECK_EXCEPTION(readG2o(writeFile(kVertices + malformed)),
                  std::runtime_error);
  CHECK_EXCEPTION(readG2o(writeFile(kVertices + "FIX 0\n" + malformed)),
                  std::runtime_error);
}

// A long comment is a single line: no record is read from its tail, and the
// record on the next line is kept.
TEST(dataSet, readG2oSkipsLongComments) {
  Values expected;
  expected.insert(1, Pose2(2, 3, 4));

  // The reader once skipped at most 81920 characters after the tag. That limit
  // ends just before the tail of the first comment, among the blanks of the
  // second, and with the newline of the third.
  const string tail = "VERTEX2 0 0 0 0";
  for (const string& comment :
       {"# " + string(81919, 'x') + tail, "# " + string(2000000, ' ') + tail,
        "# " + string(81918, 'x')}) {
    const auto [graph, values] =
        readG2o(writeFile(comment + "\nVERTEX2 1 2 3 4"));
    EXPECT_LONGS_EQUAL(0, graph->size());
    EXPECT(assert_equal(expected, *values));
  }
}

}  // namespace skipped_lines_2d

/* ************************************************************************* */
int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
/* ************************************************************************* */
