/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/navigation/NhcFactor.h>
#include <gtsam/nonlinear/ExpressionFactor.h>
#include <gtsam/nonlinear/factorTesting.h>
#include <gtsam/slam/expressions.h>

using namespace gtsam;
using namespace gtsam::symbol_shorthand;

// Check constants, keys and the chain rule for each calibration subset.
TEST(BodyVelocityExpression, CalibrationSubsets) {
  const Pose3 sensor = Pose3(Rot3::Ypr(.1, .2, .3), Point3(.4, .5, .6));
  const Pose3 pose(Rot3::Ypr(0.5, -0.1, 0.3), Point3(3, 4, 5));
  const Vector3 velocity(3, 4, 1), omega(0.4, 0.1, -0.3), measured(1, 2, 3);
  const double scale = 1.03;
  const Vector3 expected =
      scale * sensor.rotation().unrotate(pose.rotation().unrotate(velocity) +
                                         omega.cross(sensor.translation())) -
      measured;
  const auto noise = noiseModel::Unit::Create(2);
  const NhcFactor fixed(X(0), V(0), omega, sensor.translation(), noise,
                        sensor.rotation());
  for (bool estimateRotation : {false, true}) {
    for (bool estimateArm : {false, true}) {
      for (bool estimateScale : {false, true}) {
        Values values;
        values.insert(X(0), pose);
        values.insert(V(0), velocity);
        if (estimateRotation) values.insert(R(0), sensor.rotation());
        if (estimateArm) values.insert(L(0), sensor.translation());
        if (estimateScale) values.insert(S(0), scale);

        const Rot3_ mount = estimateRotation
                                ? Expression<Rot3>(R(0))
                                : Expression<Rot3>(sensor.rotation());
        const Vector3_ arm =
            estimateArm ? Vector3_(L(0)) : Vector3_(sensor.translation());
        const Double_ gain = estimateScale ? Double_(S(0)) : Double_(scale);
        const auto body = unrotate(rotation(Pose3_(X(0))), Vector3_(V(0)));
        const auto speed = unrotate(mount, body + cross(Vector3_(omega), arm));
        if (!estimateScale) {
          const ExpressionFactor<Vector2> nhc(noise, Vector2::Zero(),
                                              segment<1, 2>(speed));
          EXPECT(assert_equal(fixed.unwhitenedError(values),
                              nhc.unwhitenedError(values), 1e-10));
          EXPECT_CORRECT_FACTOR_JACOBIANS(nhc, values, 1e-5, 1e-6);
        }
        const auto prediction = gain * speed;
        const ExpressionFactor<Vector3> factor(noiseModel::Unit::Create(3),
                                               measured, prediction);
        EXPECT(factor.size() == values.size());
        EXPECT(assert_equal(Vector(expected), factor.unwhitenedError(values),
                            1e-10));
        EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);
      }
    }
  }
}

// Recover lateral and vertical speeds during a constant-rate turn.
TEST(BodyVelocityExpression, TwoPoseConstraint) {
  const double dt = 0.25;
  const Pose3 start = Pose3(Rot3::Ypr(.1, .2, .3), Point3(.4, .5, .6));
  Values states;
  states.insert(X(0), start);
  const auto motion = logmap(Pose3_(X(0)), Pose3_(X(1)));
  const ExpressionFactor<Vector2> factor(noiseModel::Unit::Create(2),
                                         Vector2::Zero(),
                                         (1.0 / dt) * segment<4, 2>(motion));
  for (double lateral : {0.0, 0.3}) {
    const Vector6 twist{0, 0, 0.5, 8, lateral, -2 * lateral};
    states.insert_or_assign(X(1), start.compose(Pose3::Expmap(dt * twist)));
    EXPECT(assert_equal(Vector(twist.tail<2>()), factor.unwhitenedError(states),
                        1e-10));
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, states, 1e-5, 1e-6);
  }
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
