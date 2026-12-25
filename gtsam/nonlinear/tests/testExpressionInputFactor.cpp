/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/nonlinear/ExpressionInputFactor.h>
#include <gtsam/nonlinear/expressions.h>
#include <gtsam/nonlinear/factorTesting.h>
#include <gtsam/slam/BetweenFactor.h>

using namespace gtsam;

// Replacing the second input with a sum cancels the direct first input.
TEST(ExpressionInputFactor, SharedKey) {
  const BetweenFactor<Vector3> delta(1, 2, Vector3::Zero(),
                                     noiseModel::Unit::Create(3));
  const Vector3_ sum = Vector3_(Key(1)) + Vector3_(Key(3));
  const ExpressionInputFactor factor(delta, Key(2), sum);
  Values values;
  values.insert(1, Vector3(2, 4, 6));
  values.insert(3, Vector3(1, 2, 3));
  EXPECT(factor.size() == 2);
  EXPECT(
      assert_equal(Vector(Vector3(1, 2, 3)), factor.unwhitenedError(values)));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);
  EXPECT(factor.equals(*factor.clone()));
  CHECK_EXCEPTION(ExpressionInputFactor(delta, Key(4), sum),
                  std::invalid_argument);
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
