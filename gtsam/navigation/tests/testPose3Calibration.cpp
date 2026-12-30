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
#include <gtsam/navigation/VelocityAtFrame.h>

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

// Project a three-row velocity derivative into each mode at a nonzero offset.
TEST(Pose3Calibration, LocalAndVelocityJacobians) {
  const Pose3 reference(Rot3::Ypr(0.8, -0.4, 1.2), Point3{1, 2, -3});
  const Pose3 sensor(Rot3::Ypr(-0.3, 0.5, 0.2), Point3{0.5, 0.7, -1});
  Values values;
  values.insert(0, sensor);
  values.insert(1, sensor.rotation());
  values.insert(2, sensor.translation());
  values.insert(3, 0.27);
  values.insert(4, Vector2{0.39, -0.72});

  const Matrix sentinel = Matrix::Ones(1, 1);
  std::vector<Matrix> blocks;
  for (const auto& calibration : {
           Pose3Calibration::Full(0),
           Pose3Calibration::Rotation(1, reference.translation()),
           Pose3Calibration::Translation(2, reference.rotation()),
           Pose3Calibration::Yaw(3, reference),
           Pose3Calibration::PitchYaw(4, reference),
           Pose3Calibration::TranslationPitchYaw(2, 4, reference.rotation()),
           Pose3Calibration::Fixed(reference)}) {
    const Pose3 frame = calibration.resolve(values, &blocks);
    CHECK(blocks.size() == calibration.keys().size());
    Matrix36 D_frame;
    VelocityAtFrame(sensor, Vector3{2, -1, 4}, Vector3{0.7, 0.1, -0.5},
                    frame, {}, {}, D_frame);
    std::vector<Matrix> H(blocks.size() + 2, sentinel);
    calibration.applyJacobian(frame, D_frame, H, 1);
    EXPECT(assert_equal(sentinel, H.front()));
    EXPECT(assert_equal(sentinel, H.back()));
    for (size_t i = 0; i < blocks.size(); ++i) {
      const Matrix numeric =
          numericalBlock(calibration, values, calibration.keys()[i]);
      EXPECT(assert_equal(numeric, blocks[i], 1e-8));
      EXPECT(assert_equal(Matrix(D_frame * numeric), H[i + 1], 1e-8));
    }
  }
}

// The pitch/yaw mapping stays differentiable at a vertical forward axis.
// No inverse Euler mapping or division by cos(pitch) is required.
TEST(Pose3Calibration, VerticalForwardAxis) {
  const Pose3 reference(Rot3::Ypr(0.1, 0.4, 0.7), Point3{1, 2, 3});
  const auto calibration = Pose3Calibration::PitchYaw(0, reference);
  Values values;
  values.insert(0, Vector2{M_PI / 2, -0.4});
  std::vector<Matrix> blocks;
  const Pose3 frame = calibration.resolve(values, &blocks);
  EXPECT(assert_equal(numericalBlock(calibration, values, 0), blocks.at(0),
                      1e-8));
  EXPECT((frame.translation().array() == reference.translation().array()).all());
}

// Reject a non-pose derivative or a destination missing either output block.
TEST(Pose3Calibration, InvalidOutput) {
  const auto calibration =
      Pose3Calibration::TranslationPitchYaw(0, 1, Rot3());
  std::vector<Matrix> H(2);
  const Matrix6 D = Matrix6::Identity();
  CHECK_EXCEPTION(calibration.applyJacobian(Pose3(), D, H, 1),
                  std::invalid_argument);
  CHECK_EXCEPTION(calibration.applyJacobian(Pose3(), D, H, 3),
                  std::invalid_argument);
  CHECK_EXCEPTION(calibration.applyJacobian(Pose3(), Matrix3::Identity(), H),
                  std::invalid_argument);
}

}  // namespace calibration

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
