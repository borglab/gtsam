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
#include <gtsam/nonlinear/factorTesting.h>
#include <gtsam/sam/RangeFactor.h>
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

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
