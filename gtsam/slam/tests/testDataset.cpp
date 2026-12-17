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


#include <gtsam/slam/dataset.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/sam/BearingRangeFactor.h>

#include <CppUnitLite/TestHarness.h>

#include <iostream>
#include <sstream>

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
// Verifies that writeG2o keeps every digit of 2D poses away from the origin.
TEST(dataSet, writeG2oKeepsFullPrecision) {
  const Pose2 pose0(1234.56789, -987.654321, 0.123456789);
  const Pose2 pose1(1236.0123456, -985.4321098, 0.987654321);
  Values expectedValues;
  expectedValues.insert(0, pose0);
  expectedValues.insert(1, pose1);
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<Pose2>>(0, 1, pose0.between(pose1),
                                             noiseModel::Unit::Create(3));

  const string filename =
      createRewrittenFileName(findExampleDataFile("pose2example"));
  writeG2o(graph, expectedValues, filename);

  const auto [actualGraph, actualValues] = readG2o(filename);
  EXPECT(assert_equal(expectedValues, *actualValues, 1e-9));
  const auto factor =
      std::dynamic_pointer_cast<BetweenFactor<Pose2>>(actualGraph->at(0));
  CHECK(factor);
  EXPECT(assert_equal(pose0.between(pose1), factor->measured(), 1e-9));
}

/* ************************************************************************* */
// Verifies that writeG2o keeps every digit of 3D poses away from the origin.
TEST(dataSet, writeG2o3DKeepsFullPrecision) {
  const Pose3 pose0(Rot3::RzRyRx(0.1, -0.2, 0.3),
                    Point3(1234.56789, -987.654321, 42.4242424));
  const Pose3 pose1(Rot3::RzRyRx(-0.4, 0.5, 0.6),
                    Point3(1236.0123456, -985.4321098, 43.2109876));
  Values expectedValues;
  expectedValues.insert(0, pose0);
  expectedValues.insert(1, pose1);
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<Pose3>>(0, 1, pose0.between(pose1),
                                             noiseModel::Unit::Create(6));

  const string filename =
      createRewrittenFileName(findExampleDataFile("pose3example"));
  writeG2o(graph, expectedValues, filename);

  const bool is3D = true;
  const auto [actualGraph, actualValues] = readG2o(filename, is3D);
  EXPECT(assert_equal(expectedValues, *actualValues, 1e-9));
  const auto factor =
      std::dynamic_pointer_cast<BetweenFactor<Pose3>>(actualGraph->at(0));
  CHECK(factor);
  EXPECT(assert_equal(pose0.between(pose1), factor->measured(), 1e-9));
}

/* ************************************************************************* */
int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
/* ************************************************************************* */
