/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/linear/BatchJacobianFactor.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/ExpressionInputFactor.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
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

// Bind both inputs simultaneously, including a constant and a renamed key.
TEST(ExpressionInputFactor, MultipleInputs) {
  const BetweenFactor<Vector3> delta(1, 2, Vector3::Zero(),
                                     noiseModel::Unit::Create(3));
  const Vector3_ constant(Vector3(1, 2, 3));
  const Vector3_ sum = Vector3_(Key(1)) + Vector3_(Key(3));
  const ExpressionInputFactor factor(delta,
                                     FactorInputs{{1, constant}, {2, sum}});
  Values values;
  values.insert(1, Vector3(2, 4, 6));
  values.insert(3, Vector3(1, 2, 3));
  EXPECT(
      assert_equal(Vector(Vector3(2, 4, 6)), factor.unwhitenedError(values)));
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);
  const auto renamed = factor.rekey(KeyVector{7, 5});
  Values moved;
  moved.insert(7, values.at(1));
  moved.insert(5, values.at(3));
  EXPECT_DOUBLES_EQUAL(factor.error(values), renamed->error(moved), 1e-10);
  EXPECT(renamed->linearize(moved)->keys() == KeyVector({7, 5}));
}

// Preserve the linear and constant terms of a singular quadratic.
TEST(ExpressionInputFactor, Hessian) {
  const Matrix3 G = Vector3(1, 2, 0).asDiagonal();
  const Vector3 g(1, 1, 0);
  const LinearContainerFactor wrapped(HessianFactor(1, G, g, 3.));
  const Vector3_ sum = Vector3_(Key(2)) + Vector3_(Key(3));
  const ExpressionInputFactor factor(wrapped, Key(1), sum);
  Values values;
  values.insert(2, Vector3(2, 4, 6));
  values.insert(3, Vector3(1, 2, 3));
  const auto H = factor.linearize(values);
  const HessianFactor expected(2, 3, G, G, g, G, g, 3.);
  EXPECT(expected.equals(*H, 1e-10));
}

// A compact batch keeps the original row weights when its input changes.
TEST(ExpressionInputFactor, CompactBatch) {
  auto batch = std::make_shared<BatchJacobianFactor<3, 3>>(
      KeyVector{1}, std::vector<size_t>{3},
      noiseModel::Isotropic::Sigma(3, 2.));
  batch->addUnaryRow(0, Matrix3::Identity(), Vector3(1, 2, 3));
  const LinearContainerFactor wrapped(batch);
  const Vector3_ sum = Vector3_(Key(2)) + Vector3_(Key(3));
  const ExpressionInputFactor factor(wrapped, Key(1), sum);
  Values values;
  values.insert(2, Vector3(2, 4, 6));
  values.insert(3, Vector3(1, 2, 3));
  const auto actual = factor.linearize(values);
  const Matrix3 I = Matrix3::Identity();
  const JacobianFactor expected(2, I, 3, I, Vector3(1, 2, 3),
                                batch->get_model());
  EXPECT(assert_equal(expected.augmentedInformation(),
                      actual->augmentedInformation(), 1e-10));
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
