/// @file testDvlCalibration.cpp
/// Check DVL mounting geometry, excitation and noise-free recovery.
#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam_unstable/examples/scenario_harness/DvlCalibration.h>

namespace dvl_calibration {
using gtsam::assert_equal;
using gtsam::Key;
using gtsam::LevenbergMarquardtOptimizer;
using gtsam::Matrix;
using gtsam::NonlinearFactorGraph;
using gtsam::numericalDerivative11;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Values;
using gtsam::Vector3;
using gtsam::Vector6;
using imu_scenarios::DvlCalibrationFactor;
using imu_scenarios::mountExcitation;

constexpr Key kMount = 0;

// Positive yaw at a forward sensor produces positive body-y velocity.
TEST(DvlCalibration, LeverArmSign) {
  const DvlCalibrationFactor factor(kMount, Vector3(2, 0, 0),
                                    Vector3(0, 0, 0.4), Vector3(2, 0.2, 0),
                                    gtsam::noiseModel::Unit::Create(3));
  const Pose3 mount(Rot3(), Point3(0.5, 0, 0));
  CHECK(factor.evaluateError(mount).norm() < 1e-12);
}

// Check all six right perturbations away from the identity.
TEST(DvlCalibration, Jacobian) {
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

// A yaw-only mission cannot distinguish mounts separated along body z.
TEST(DvlCalibration, YawOnly) {
  const Pose3 mount(Rot3::Rx(0.6), Point3(0.5, 0, 0));
  Matrix stacked(9, 6);
  for (int k = 0; k < 3; ++k) {
    const DvlCalibrationFactor factor(kMount, Vector3(2, 0, 0),
                                      Vector3(0, 0, k - 1), Vector3::Zero(),
                                      gtsam::noiseModel::Unit::Create(3));
    Matrix block;
    factor.evaluateError(mount, &block);
    stacked.middleRows<3>(3 * static_cast<Eigen::Index>(k)) = block;
  }
  const auto info = mountExcitation(stacked);
  CHECK(info.translationRank == 2);
  CHECK(std::abs(mount.rotation().rotate(info.weakestAxis).z()) > 1 - 1e-10);
}

// Full translation rank alone is misleading when rotation mimics translation.
TEST(DvlCalibration, CoupledMotion) {
  Matrix stacked(9, 6);
  for (int k = 0; k < 3; ++k) {
    const Vector3 axis = Vector3::Unit(k);
    const DvlCalibrationFactor factor(kMount, axis, axis, Vector3::Zero(),
                                      gtsam::noiseModel::Unit::Create(3));
    Matrix block;
    factor.evaluateError(Pose3(), &block);
    stacked.middleRows<3>(3 * static_cast<Eigen::Index>(k)) = block;
  }
  const auto info = mountExcitation(stacked);
  CHECK(info.rotationRank == 3);
  CHECK(info.translationRank == 0);
}

// Reducing angular rates preserves rank but degrades lever arm precision.
TEST(DvlCalibration, WeakRotation) {
  Matrix stacked = Matrix::Zero(6, 6);
  stacked.topLeftCorner<3, 3>().setIdentity();
  stacked.bottomRightCorner<3, 3>() = Vector3(100, 50, 10).asDiagonal();
  const auto strong = mountExcitation(stacked);
  stacked.rightCols<3>() *= 0.05;
  const auto weak = mountExcitation(stacked);
  CHECK(strong.translationRank == 3);
  CHECK(weak.translationRank == 3);
  DOUBLES_EQUAL(20.0, strong.strengths.z() / weak.strengths.z(), 1e-10);
}

// Independent angular and linear motion recovers a nontrivial mount.
TEST(DvlCalibration, Recovery) {
  const Pose3 truth(Rot3::RzRyRx(0.2, -0.1, 0.3), Point3(0.4, 0.2, -0.1));
  NonlinearFactorGraph graph;
  for (int k = 0; k < 6; ++k) {
    const Vector6 twist = Vector6::Unit(k);
    const Vector3 measurement = truth.inverse().Adjoint(twist).tail<3>();
    graph.emplace_shared<DvlCalibrationFactor>(
        kMount, twist.tail<3>(), twist.head<3>(), measurement,
        gtsam::noiseModel::Unit::Create(3));
  }
  Values initial;
  initial.insert(kMount, Pose3());
  const auto fit = LevenbergMarquardtOptimizer(graph, initial).optimize();
  const auto info = mountExcitation(graph.linearize(fit)->jacobian().first);
  CHECK(info.rotationRank == 3);
  CHECK(info.translationRank == 3);
  EXPECT(assert_equal(truth, fit.at<Pose3>(kMount), 1e-7));
}
}  // namespace dvl_calibration

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
