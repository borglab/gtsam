/// @file testDvlCalibrationFactor.cpp
/// Check the lever-arm convention and analytic pose Jacobian.
#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam_unstable/navigation/DvlCalibrationFactor.h>

namespace dvl_calibration {
using gtsam::assert_equal;
using gtsam::DvlCalibrationFactor;
using gtsam::Key;
using gtsam::Matrix;
using gtsam::numericalDerivative11;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Vector3;

constexpr Key kMount = 0;

// Positive yaw at a forward sensor produces positive body-y velocity.
TEST(DvlCalibrationFactor, LeverArmSign) {
  const DvlCalibrationFactor factor(kMount, Vector3(2, 0, 0),
                                    Vector3(0, 0, 0.4), Vector3(2, 0.2, 0),
                                    gtsam::noiseModel::Unit::Create(3));
  const Pose3 mount(Rot3(), Point3(0.5, 0, 0));
  CHECK(factor.evaluateError(mount).norm() < 1e-12);
}

// Check all six right perturbations away from the identity.
TEST(DvlCalibrationFactor, Jacobian) {
  const DvlCalibrationFactor factor(kMount, Vector3(1, 2, -1),
                                    Vector3(0.3, 0.1, -0.4), Vector3(2, 1, 0),
                                    gtsam::noiseModel::Unit::Create(3));
  const Pose3 mount(Rot3::RzRyRx(0.3, 0.5, 0.1), Point3(0.1, -0.3, 0.5));
  Matrix analytic;
  factor.evaluateError(mount, &analytic);
  const auto numeric = numericalDerivative11<Vector3, Pose3>(
      [&](const Pose3& pose) { return factor.evaluateError(pose); }, mount);
  EXPECT(assert_equal(numeric, analytic, 1e-8));
}

}  // namespace dvl_calibration

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
