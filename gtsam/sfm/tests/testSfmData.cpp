/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file TestSfmData.cpp
 * @date January 2022
 * @author Frank dellaert
 * @brief tests for SfmData class and associated utilities
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/sfm/SfmData.h>

#ifdef __linux__
#include <sys/stat.h>
#include <sys/sysmacros.h>

#include <fstream>
#endif

#include <stdexcept>

using namespace std;
using namespace gtsam;

using gtsam::symbol_shorthand::P;

namespace gtsam {
GTSAM_EXPORT std::string createRewrittenFileName(const std::string& name);
GTSAM_EXPORT std::string findExampleDataFile(const std::string& name);
}  // namespace gtsam

/* ************************************************************************* */
TEST(dataSet, Balbianello) {
  // The structure where we will save the SfM data
  const string filename = findExampleDataFile("Balbianello");
  SfmData sfmData = SfmData::FromBundlerFile(filename);

  // Check number of things
  EXPECT_LONGS_EQUAL(5, sfmData.numberCameras());
  EXPECT_LONGS_EQUAL(544, sfmData.numberTracks());
  const SfmTrack& track0 = sfmData.tracks[0];
  EXPECT_LONGS_EQUAL(3, track0.numberMeasurements());

  // Check projection of a given point
  EXPECT_LONGS_EQUAL(0, track0.measurements[0].first);
  const SfmCamera& camera0 = sfmData.cameras[0];
  Point2 expected = camera0.project(track0.p),
         actual = track0.measurements[0].second;
  EXPECT(assert_equal(expected, actual, 1));

  // We share *one* noiseModel between all projection factors
  auto model = noiseModel::Isotropic::Sigma(2, 1.0);  // one pixel in u and v

  // Convert to NonlinearFactorGraph
  NonlinearFactorGraph graph = sfmData.sfmFactorGraph(model);
  EXPECT_LONGS_EQUAL(1419, graph.size());  // regression

  // Get initial estimate
  Values values = initialCamerasAndPointsEstimate(sfmData);
  EXPECT_LONGS_EQUAL(549, values.size());  // regression
}

/* ************************************************************************* */
// Gauge priors must anchor the chosen camera and point at their own values.
TEST(SfmData, SelectedGaugePriors) {
  // No observations, so the graph contains only the gauge priors.
  SfmData data;
  data.cameras.emplace_back();
  const Pose3 pose(Rot3(), Point3(1, 0, 0));
  data.cameras.emplace_back(pose, Cal3Bundler(2, 0, 0));
  data.tracks.emplace_back(Point3(0, 0, 1));
  data.tracks.emplace_back(Point3(0, 1, 2));
  data.tracks.emplace_back(Point3(1, 2, 3));

  const auto model = noiseModel::Isotropic::Sigma(2, 1.0);
  const auto graph = data.sfmFactorGraph(model, 1, 2);
  const Values values = initialCamerasAndPointsEstimate(data);
  CHECK(graph.size() == 2);
  const auto camera = graph.at<NoiseModelFactor>(0);
  const auto point = graph.at<NoiseModelFactor>(1);
  CHECK(camera && point && camera->noiseModel() && point->noiseModel());
  EXPECT(camera->noiseModel()->isConstrained());
  EXPECT(point->noiseModel()->isConstrained());
  EXPECT(camera->keys().at(0) == 1);
  EXPECT(point->keys().at(0) == P(2));
  EXPECT_DOUBLES_EQUAL(0.0, camera->error(values), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.0, point->error(values), 1e-12);

  EXPECT(data.sfmFactorGraph(model, std::nullopt, std::nullopt).empty());
  CHECK_EXCEPTION(data.sfmFactorGraph(model, 2, std::nullopt),
                  std::out_of_range);
  CHECK_EXCEPTION(data.sfmFactorGraph(model, std::nullopt, 3),
                  std::out_of_range);

  const SfmData empty;
  EXPECT(empty.sfmFactorGraph(model, std::nullopt, std::nullopt).empty());
  CHECK_EXCEPTION(empty.sfmFactorGraph(model, 0, std::nullopt),
                  std::out_of_range);
  CHECK_EXCEPTION(empty.sfmFactorGraph(model, std::nullopt, 0),
                  std::out_of_range);
}

/* ************************************************************************* */
TEST(dataSet, readBAL_Dubrovnik) {
  // The structure where we will save the SfM data
  const string filename = findExampleDataFile("dubrovnik-3-7-pre");
  SfmData sfmData = SfmData::FromBalFile(filename);

  // Check number of things
  EXPECT_LONGS_EQUAL(3, sfmData.numberCameras());
  EXPECT_LONGS_EQUAL(7, sfmData.numberTracks());
  const SfmTrack& track0 = sfmData.tracks[0];
  EXPECT_LONGS_EQUAL(3, track0.numberMeasurements());

  // Check projection of a given point
  EXPECT_LONGS_EQUAL(0, track0.measurements[0].first);
  const SfmCamera& camera0 = sfmData.cameras[0];
  Point2 expected = camera0.project(track0.p),
         actual = track0.measurements[0].second;
  EXPECT(assert_equal(expected, actual, 12));
}

/* ************************************************************************* */
TEST(dataSet, openGL2gtsam) {
  Vector3 rotVec(0.2, 0.7, 1.1);
  Rot3 R = Rot3::Expmap(rotVec);
  Point3 t = Point3(0.0, 0.0, 0.0);
  Pose3 poseGTSAM = Pose3(R, t);

  Pose3 expected = openGL2gtsam(R, t.x(), t.y(), t.z());

  Point3 r1 = R.r1(), r2 = R.r2(), r3 = R.r3();  // columns!
  Rot3 cRw(r1.x(), r2.x(), r3.x(), -r1.y(), -r2.y(), -r3.y(), -r1.z(), -r2.z(),
           -r3.z());
  Rot3 wRc = cRw.inverse();
  Pose3 actual = Pose3(wRc, t);

  EXPECT(assert_equal(expected, actual));
}

/* ************************************************************************* */
TEST(dataSet, gtsam2openGL) {
  Vector3 rotVec(0.2, 0.7, 1.1);
  Rot3 R = Rot3::Expmap(rotVec);
  Point3 t = Point3(1.0, 20.0, 10.0);
  Pose3 actual = Pose3(R, t);
  Pose3 poseGTSAM = openGL2gtsam(R, t.x(), t.y(), t.z());

  Pose3 expected = gtsam2openGL(poseGTSAM);
  EXPECT(assert_equal(expected, actual));
}

/* ************************************************************************* */
#ifdef __linux__
// The full device opens normally but rejects writes, including the BAL header.
TEST(dataSet, writeBALReportsWriteFailure) {
  constexpr const char* path = "/dev/full";
  struct stat device {};
  if (lstat(path, &device) != 0 || !S_ISCHR(device.st_mode) ||
      major(device.st_rdev) != 1 || minor(device.st_rdev) != 7)
    return;

  // Confirm a successful open so the existing open check cannot pass this test.
  std::ofstream output(path);
  CHECK(output.is_open());
  output.close();

  SfmData data;
  data.addCamera(SfmCamera(Pose3(), Cal3Bundler(500, 0, 0)));
  Values values;
  values.insert(0, Pose3());
  EXPECT(!writeBAL(path, data));
  EXPECT(!writeBALfromValues(path, data, values));
}
#endif

/* ************************************************************************* */
TEST(dataSet, writeBAL_Dubrovnik) {
  const string filenameToRead = findExampleDataFile("dubrovnik-3-7-pre");
  SfmData readData = SfmData::FromBalFile(filenameToRead);

  // Write readData to file filenameToWrite
  const string filenameToWrite = createRewrittenFileName(filenameToRead);
  CHECK(writeBAL(filenameToWrite, readData));

  // Read what we wrote
  SfmData writtenData = SfmData::FromBalFile(filenameToWrite);

  // Check that what we read is the same as what we wrote
  EXPECT_LONGS_EQUAL(readData.numberCameras(), writtenData.numberCameras());
  EXPECT_LONGS_EQUAL(readData.numberTracks(), writtenData.numberTracks());

  for (size_t i = 0; i < readData.numberCameras(); i++) {
    PinholeCamera<Cal3Bundler> expectedCamera = writtenData.cameras[i];
    PinholeCamera<Cal3Bundler> actualCamera = readData.cameras[i];
    EXPECT(assert_equal(expectedCamera, actualCamera));
  }

  for (size_t j = 0; j < readData.numberTracks(); j++) {
    // check point
    SfmTrack expectedTrack = writtenData.tracks[j];
    SfmTrack actualTrack = readData.tracks[j];
    Point3 expectedPoint = expectedTrack.p;
    Point3 actualPoint = actualTrack.p;
    EXPECT(assert_equal(expectedPoint, actualPoint));

    // check rgb
    Point3 expectedRGB =
        Point3(expectedTrack.r, expectedTrack.g, expectedTrack.b);
    Point3 actualRGB = Point3(actualTrack.r, actualTrack.g, actualTrack.b);
    EXPECT(assert_equal(expectedRGB, actualRGB));

    // check measurements
    for (size_t k = 0; k < actualTrack.numberMeasurements(); k++) {
      EXPECT_LONGS_EQUAL(expectedTrack.measurements[k].first,
                         actualTrack.measurements[k].first);
      EXPECT(assert_equal(expectedTrack.measurements[k].second,
                          actualTrack.measurements[k].second));
    }
  }
}

/* ************************************************************************* */
TEST(dataSet, writeBALfromValues_Dubrovnik) {
  const string filenameToRead = findExampleDataFile("dubrovnik-3-7-pre");
  SfmData readData = SfmData::FromBalFile(filenameToRead);

  Pose3 poseChange =
      Pose3(Rot3::Ypr(-M_PI / 10, 0., -M_PI / 10), Point3(0.3, 0.1, 0.3));

  Values values;
  for (size_t i = 0; i < readData.numberCameras(); i++) {  // for each camera
    Pose3 pose = poseChange.compose(readData.cameras[i].pose());
    values.insert(i, pose);
  }
  for (size_t j = 0; j < readData.numberTracks(); j++) {  // for each point
    Point3 point = poseChange.transformFrom(readData.tracks[j].p);
    values.insert(P(j), point);
  }

  // Write values and readData to a file
  const string filenameToWrite = createRewrittenFileName(filenameToRead);
  CHECK(writeBALfromValues(filenameToWrite, readData, values));

  // Read the file we wrote
  SfmData writtenData = SfmData::FromBalFile(filenameToWrite);

  // Check that the reprojection errors are the same and the poses are correct
  // Check number of things
  EXPECT_LONGS_EQUAL(3, writtenData.numberCameras());
  EXPECT_LONGS_EQUAL(7, writtenData.numberTracks());
  const SfmTrack& track0 = writtenData.tracks[0];
  EXPECT_LONGS_EQUAL(3, track0.numberMeasurements());

  // Check projection of a given point
  EXPECT_LONGS_EQUAL(0, track0.measurements[0].first);
  const SfmCamera& camera0 = writtenData.cameras[0];
  Point2 expected = camera0.project(track0.p),
         actual = track0.measurements[0].second;
  EXPECT(assert_equal(expected, actual, 12));

  Pose3 expectedPose = camera0.pose();
  Pose3 actualPose = values.at<Pose3>(0);
  EXPECT(assert_equal(expectedPose, actualPose, 1e-7));

  Point3 expectedPoint = track0.p;
  Point3 actualPoint = values.at<Point3>(P(0));
  EXPECT(assert_equal(expectedPoint, actualPoint, 1e-6));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
