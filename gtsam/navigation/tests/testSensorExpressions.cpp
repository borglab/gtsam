/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/nonlinear/ExpressionInputFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/factorTesting.h>
#include <gtsam/sam/RangeFactor.h>
#include <gtsam/slam/GeneralSFMFactor.h>
#include <gtsam/slam/ProjectionFactor.h>
#include <gtsam/slam/StereoFactor.h>
#include <gtsam/slam/expressions.h>

using namespace gtsam;
using namespace gtsam::symbol_shorthand;

// Compare the same mounting as a fixed offset and as independent variables.
TEST(SensorExpressions, Mounting) {
  const Pose3 pose(Rot3::Ypr(.15, .1, -.2), Point3(1, 2, 3));
  const Pose3 mount(Rot3::Ypr(.1, -.08, .03), Point3(.5, .2, .1));
  const auto one = noiseModel::Unit::Create(1);
  const auto two = noiseModel::Unit::Create(2);
  const auto three = noiseModel::Unit::Create(3);
  const auto K = std::make_shared<Cal3_S2>(500, 500, 0, 320, 240);
  const auto Ks = std::make_shared<Cal3_S2Stereo>(500, 500, 0, 320, 240, .2);
  using Mono = GenericProjectionFactor<Pose3, Point3>;
  using Stereo = GenericStereoFactor<Pose3, Point3>;
  const Point2 pixel(320, 240);
  const StereoPoint2 pair(320, 300, 240);
  const Unit3 gravity(0, 0, 1), measured(.1, .2, 1);
  for (bool estimateRotation : {false, true}) {
    for (bool estimateArm : {false, true}) {
      Values values;
      values.insert(X(0), pose);
      values.insert(L(0), Point3(2, 3, 10));
      if (estimateRotation) values.insert(R(0), mount.rotation());
      if (estimateArm) values.insert(P(0), mount.translation());
      const Rot3_ rotationBS =
          estimateRotation ? Rot3_(R(0)) : Rot3_(mount.rotation());
      const Point3_ arm =
          estimateArm ? Point3_(P(0)) : Point3_(mount.translation());
      const Pose3_ body(X(0));
      const auto camera = compose(body, Pose3_(Pose3::Create, rotationBS, arm));
      auto check = [&](const NoiseModelFactor& fixed,
                       const NoiseModelFactor& variable) {
        EXPECT(assert_equal(fixed.unwhitenedError(values),
                            variable.unwhitenedError(values), 1e-9));
        EXPECT_CORRECT_FACTOR_JACOBIANS(variable, values, 1e-5, 1e-5);
      };
      check(
          Mono(pixel, two, X(0), L(0), K, mount),
          ExpressionInputFactor(Mono(pixel, two, X(0), L(0), K), X(0), camera));
      check(Stereo(pair, three, X(0), L(0), Ks, mount),
            ExpressionInputFactor(Stereo(pair, three, X(0), L(0), Ks), X(0),
                                  camera));
      check(RangeFactorWithTransform<Pose3, Point3>(X(0), L(0), 7., one, mount),
            ExpressionInputFactor(RangeFactor<Point3>(X(0), L(0), 7., one),
                                  X(0), transformFrom(body, arm)));
      check(AttitudeFactor<Pose3>(X(0), gravity, two,
                                  mount.rotation().rotate(measured)),
            ExpressionInputFactor(
                AttitudeFactor<Rot3>(X(0), gravity, two, measured), X(0),
                compose(rotation(body), rotationBS)));
    }
  }
}

// Known body poses and noncoplanar targets constrain a shared mounting and
// intrinsics. Fix either input by replacing its key with a constant.
TEST(SensorExpressions, CameraCalibration) {
  const Pose3 mount(Rot3::Ypr(.08, -.04, .03), Point3(.2, .1, .4));
  const Cal3_S2 K(510, 490, .5, 320, 240);
  const Key extrinsic = P(0), intrinsic = symbol_shorthand::K(0);
  const auto noise = noiseModel::Unit::Create(2);
  for (bool fitMount : {false, true}) {
    for (bool fitK : {false, true}) {
      if (!fitMount && !fitK) continue;
      NonlinearFactorGraph graph;
      Values initial;
      if (fitMount) initial.insert(extrinsic, Pose3());
      if (fitK) initial.insert(intrinsic, Cal3_S2(500, 500, 0, 310, 230));
      const Pose3_ offset = fitMount ? Pose3_(extrinsic) : Pose3_(mount);
      for (int i = 0; i < 3; ++i) {
        const Pose3 body(Rot3::Ypr(.1 * i, .04 * i, -.02 * i),
                         Point3(i, .2 * i, 0));
        const PinholeCamera<Cal3_S2> camera(body.compose(mount), K);
        for (int j = 0; j < 10; ++j) {
          const Point3 point(1 + std::cos(j), std::sin(j), 5 + .3 * j);
          const GeneralSFMFactor2<Cal3_S2> observation(
              camera.project(point), noise, X(i), L(j), intrinsic);
          FactorInputs inputs{{X(i), compose(Pose3_(body), offset)},
                              {L(j), Point3_(point)}};
          if (!fitK) inputs.emplace(intrinsic, Cal3_S2_(K));
          const ExpressionInputFactor factor(observation, inputs);
          if (!i && !j) {
            EXPECT_CORRECT_FACTOR_JACOBIANS(factor, initial, 1e-5, 1e-5);
          }
          graph.add(factor);
        }
      }
      const auto result =
          LevenbergMarquardtOptimizer(graph, initial).optimize();
      if (fitMount)
        EXPECT(assert_equal(mount, result.at<Pose3>(extrinsic), 1e-6));
      if (fitK) EXPECT(assert_equal(K, result.at<Cal3_S2>(intrinsic), 1e-5));
    }
  }
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
