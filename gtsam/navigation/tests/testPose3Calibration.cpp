/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testPose3Calibration.cpp checks frame derivatives independently of NHC.
// Authors: GTSAM contributors.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/navigation/Pose3Calibration.h>

using namespace gtsam;

namespace calibration {
// Perturb one input at a time. Check all six rows, including those that
// cannot be observed in the lateral and vertical velocity residuals.
Matrix numericalBlock(const Pose3Calibration& calibration, const Values& values,
                      Key key) {
  const Pose3 center = calibration.resolve(values);
  VectorValues delta = values.zeroVectors();
  Matrix result(6, delta.dim(key));
  constexpr double step = 1e-5;
  for (Eigen::Index col = 0; col < result.cols(); ++col) {
    delta[key](col) = step;
    const Pose3 plus = calibration.resolve(values.retract(delta));
    delta[key](col) = -step;
    const Pose3 minus = calibration.resolve(values.retract(delta));
    delta[key](col) = 0;
    result.col(col) = (center.localCoordinates(plus) -
                       center.localCoordinates(minus)) / (2 * step);
  }
  return result;
}

using Calib = Pose3Calibration;

// Check all 63 nonempty subsets in reverse order, including coupled rotations.
TEST(Pose3Calibration, OrderedSubsets) {
  const Pose3 reference(Rot3::Ypr(0.8, -0.4, 1.2), Point3{1, 2, -3});
  const Vector6 correction{0.3, -0.4, 0.2, -0.15, 0.9, 0.5};
  for (unsigned mask = 1; mask < 64; ++mask) {
    std::vector<Calib::Axis> axes;
    Vector6 expected = Vector6::Zero();
    Vector state(6);
    for (int i = 5; i >= 0; --i) {
      if (mask & (1u << i)) {
        state[axes.size()] = correction[i];
        axes.push_back(static_cast<Calib::Axis>(i));
        expected[i] = correction[i];
      }
    }
    const Calib calibration(0, reference, axes);
    Values values;
    if (axes.size() == 1) {
      values.insert(0, state[0]);
    } else {
      values.insert(0, Vector(state.head(axes.size())));
    }
    Pose3Calibration::Jacobian H;
    const Pose3 frame = calibration.resolve(values, &H);
    const Rot3 rotation = reference.rotation() * Rot3::Rz(expected[2]) *
                          Rot3::Ry(expected[1]) * Rot3::Rx(expected[0]);
    EXPECT(assert_equal(Pose3(rotation, reference.translation() +
                              expected.tail<3>()), frame, 1e-12));
    EXPECT(assert_equal(numericalBlock(calibration, values, 0), Matrix(H), 1e-8));
    EXPECT(calibration.dim() == axes.size());
  }
}

// The yaw derivative remains defined at a vertical forward axis.
TEST(Pose3Calibration, VerticalForwardAxis) {
  const Pose3 reference(Rot3::Ypr(0.1, 0.4, 0.7), Point3{1, 2, 3});
  const Calib calibration(0, reference, {Calib::Pitch, Calib::Yaw});
  Values values;
  values.insert(0, Vector2{M_PI / 2, -0.4});
  Pose3Calibration::Jacobian H;
  const Pose3 frame = calibration.resolve(values, &H);
  EXPECT(assert_equal(numericalBlock(calibration, values, 0), Matrix(H), 1e-8));
  EXPECT((frame.translation().array() == reference.translation().array()).all());
}

// A fixed frame requires no variable and has no derivative columns.
TEST(Pose3Calibration, FixedFrame) {
  const Pose3 reference(Rot3::Rx(0.7), Point3{1, 2, 3});
  const Calib calibration(reference);
  Pose3Calibration::Jacobian H;
  EXPECT(assert_equal(reference, calibration.resolve(Values(), &H)));
  EXPECT(H.cols() == 0);
  CHECK_EXCEPTION(calibration.key(), std::logic_error);
}

// Differentiate noncontiguous coordinates across three independent keys.
TEST(Pose3Calibration, MultipleKeys) {
  Calib calib(Pose3(Rot3::Rx(0.6), Point3{1, 2, 3}));
  calib.add(7, {Calib::Yaw, Calib::Tx});
  calib.add(3, {Calib::Roll});
  calib.add(1, {Calib::Tz, Calib::Pitch, Calib::Ty});
  Values values;
  values.insert(7, Vector2{0.4, -0.1});
  values.insert(3, -0.2);
  values.insert(1, Vector3{0.02, 0.17, -0.4});
  Calib::Jacobian H;
  calib.resolve(values, &H);
  CHECK(H.cols() == 6);
  EXPECT(assert_equal(numericalBlock(calib, values, 7), Matrix(H.leftCols(2)), 1e-8));
  EXPECT(assert_equal(numericalBlock(calib, values, 3), Matrix(H.middleCols(2, 1)), 1e-8));
  EXPECT(assert_equal(numericalBlock(calib, values, 1), Matrix(H.rightCols(3)), 1e-8));
}

// Reject invalid additions without corrupting the existing groups.
TEST(Pose3Calibration, InvalidGroups) {
  Calib calib(0, Pose3(), {Calib::Yaw});
  CHECK_EXCEPTION(calib.add(0, {Calib::Pitch}), std::invalid_argument);
  CHECK_EXCEPTION(calib.add(1, {Calib::Yaw}), std::invalid_argument);
  CHECK_EXCEPTION(calib.add({Calib::Tx}), std::invalid_argument);
  EXPECT(calib.dim() == 1);
  EXPECT(calib.key() == 0);
  Calib config{Pose3()};
  config.add({Calib::Pitch});
  CHECK_EXCEPTION(config.add(1, {Calib::Tx}), std::invalid_argument);
  CHECK_EXCEPTION(config.resolve(Values()), std::invalid_argument);
}

// Reject ambiguous axes and a state whose dimension disagrees with the axes.
TEST(Pose3Calibration, InvalidAxes) {
  const Pose3 ref;
  CHECK_EXCEPTION(Pose3Calibration(0, ref, {}), std::invalid_argument);
  CHECK_EXCEPTION(Pose3Calibration(0, ref, {Calib::Tx, Calib::Tx}),
                  std::invalid_argument);
  CHECK_EXCEPTION(Pose3Calibration(0, ref, {static_cast<Calib::Axis>(6)}),
                  std::invalid_argument);
  const Calib calibration(0, ref, {Calib::Pitch, Calib::Tx});
  Values values;
  values.insert(0, Vector3{1, 2, 3});
  CHECK_EXCEPTION(calibration.resolve(values), ValuesIncorrectType);
}

}  // namespace calibration

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
