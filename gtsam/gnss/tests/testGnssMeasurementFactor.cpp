/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testGnssMeasurementFactor.cpp
// Test custom GNSS batches using only the shared measurement header.
// Authors: GTSAM contributors

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/gnss/GnssMeasurementFactor.h>

using namespace gtsam;

// Keep DopplerFactor.h out of this translation unit. A custom batch must
// rotate ECEF gradients even when no concrete Doppler factor is visible.
TEST(GnssMeasurementFactor, LocalVelocity) {
  using Batch = gnss::VelocityMeasurementFactor<
      gnss::RangeRate, std::tuple<>,
      gnss::RangePolicy<gnss::RangeRate, 0, true>, gnss::ReferenceDifferences>;
  struct CustomDoppler : Batch {
    explicit CustomDoppler(const Pose3& frame) : Batch({1}, frame, nullptr) {}
  };

  const Rot3 rotation = Rot3::Rz(M_PI_2);
  CustomDoppler factor(Pose3(rotation, Point3::Zero()));
  gnss::RangeRate reference, target;
  reference.velocityGradient = Vector3::UnitX();
  target.velocityGradient = Vector3::UnitZ();
  factor.add(reference, 0.0);
  factor.add(target, 0.0);

  const Matrix3 Q = rotation.matrix();
  const auto& epoch = factor.epoch();
  EXPECT(assert_equal(Vector3(Q.transpose() * reference.velocityGradient),
                      epoch.model(0).velocityGradient));
  EXPECT(assert_equal(Vector3(Q.transpose() * target.velocityGradient),
                      epoch.model(1).velocityGradient));

  const Vector3 velocity = Vector3::UnitY();
  Values values;
  values.insert(1, velocity);
  const Vector3 difference =
      reference.velocityGradient - target.velocityGradient;
  const double expected = difference.dot(Q * velocity);
  const Matrix13 expectedH = difference.transpose() * Q;
  std::vector<Matrix> H;
  EXPECT_DOUBLES_EQUAL(-1.0, expected, 1e-12);
  EXPECT_DOUBLES_EQUAL(expected, factor.unwhitenedError(values)(0), 1e-12);
  EXPECT_DOUBLES_EQUAL(expected, factor.unwhitenedError(values, H)(0), 1e-12);
  EXPECT(assert_equal(Matrix(expectedH), H.at(0)));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
