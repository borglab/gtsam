/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testNonlinearHessianFactor.cpp
// Synthetic least-squares tests by GTSAM contributors.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/NonlinearHessianFactor.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <limits>

using namespace gtsam;

namespace product_measurements {

// Observe a vector multiplied by a scalar, using keys in descending order.
class ProductFactor : public NonlinearHessianFactor {
 public:
  explicit ProductFactor(double scale = 1.0)
      : NonlinearHessianFactor({9, 2}, scale) {}

  using NonlinearHessianFactor::setInformationScale;

  size_t dim() const override { return 2; }

  bool active(const Values& values) const override { return values.exists(9); }

  double evaluateHessian(const Values& values,
                         SymmetricBlockMatrix* system) const override {
    const Vector2 point = values.at<Vector2>(9);
    const double gain = values.at<double>(2);
    const Vector2 residual = gain * point - Vector2{1, 3};
    if (system) {
      system->updateDiagonalBlock(0, gain * gain * Matrix2::Identity());
      system->updateOffDiagonalBlock(0, 1, gain * point);
      system->updateDiagonalBlock(1, Matrix1{point.squaredNorm()});
      system->updateOffDiagonalBlock(0, 2, gain * residual);
      system->updateOffDiagonalBlock(1, 2, Matrix1{point.dot(residual)});
    }
    return residual.squaredNorm();
  }
};

// Compare all blocks, the gradient sign and the constant with explicit rows.
TEST(NonlinearHessianFactor, MatchesJacobian) {
  Values values;
  values.insert(9, Vector2{2, -1});
  values.insert(2, 3.0);
  const JacobianFactor rows(9, Matrix2{{3, 0}, {0, 3}}, 2, Vector2{2, -1},
                            Vector2{-5, 6});
  for (double scale : {1.0, 0.25}) {
    const ProductFactor factor(scale);
    const auto linear = factor.linearize(values);
    const Matrix expected = scale * rows.augmentedInformation();
    EXPECT(assert_equal(expected, linear->augmentedInformation()));
    DOUBLES_EQUAL(30.5 * scale, factor.error(values), 1e-12);
    VectorValues zero;
    zero.insert(9, Vector2::Zero());
    zero.insert(2, Vector1::Zero());
    DOUBLES_EQUAL(factor.error(values), linear->error(zero), 1e-12);
  }
}

// A prior on the gain removes the scale ambiguity in the product.
TEST(NonlinearHessianFactor, OptimizeWithPrior) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<ProductFactor>(0.25);
  graph.addPrior<double>(2, 2.0, noiseModel::Unit::Create(1));
  Values initial;
  initial.insert(9, Vector2{2, -1});
  initial.insert(2, 3.0);
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  DOUBLES_EQUAL(2.0, result.at<double>(2), 1e-6);
  EXPECT(assert_equal(Vector2{0.5, 1.5}, result.at<Vector2>(9), 1e-6));
}

// Factors with different information scales have different costs.
TEST(NonlinearHessianFactor, Scale) {
  const ProductFactor factor;
  DOUBLES_EQUAL(1.0, factor.informationScale(), 1e-12);
  EXPECT(factor.equals(ProductFactor(1.0)));
  EXPECT(!factor.equals(ProductFactor(0.25)));
}

// Recalibration changes both costs and preserves the previous weight on failure.
TEST(NonlinearHessianFactor, Recalibrate) {
  ProductFactor factor;
  Values values;
  values.insert(9, Vector2{2, -1});
  values.insert(2, 3.0);
  const Matrix original = factor.linearize(values)->augmentedInformation();
  factor.setInformationScale(0.25);
  CHECK_EXCEPTION(factor.setInformationScale(-1.0), std::invalid_argument);
  DOUBLES_EQUAL(0.25, factor.informationScale(), 1e-12);
  DOUBLES_EQUAL(0.25 * 30.5, factor.error(values), 1e-12);
  const Matrix expected = 0.25 * original;
  EXPECT(assert_equal(expected, factor.linearize(values)->augmentedInformation()));
}

// Inactive factors skip both evaluation and dimension lookup.
TEST(NonlinearHessianFactor, Inactive) {
  const ProductFactor factor;
  const Values empty;
  DOUBLES_EQUAL(0.0, factor.error(empty), 1e-12);
  EXPECT(!factor.linearize(empty));
}

// Invalid weights must fail before any factor evaluation.
TEST(NonlinearHessianFactor, InvalidScale) {
  CHECK_EXCEPTION(ProductFactor(0.0), std::invalid_argument);
  CHECK_EXCEPTION(ProductFactor(-1.0), std::invalid_argument);
  CHECK_EXCEPTION(ProductFactor{std::numeric_limits<double>::infinity()},
                  std::invalid_argument);
  CHECK_EXCEPTION(ProductFactor{std::numeric_limits<double>::quiet_NaN()},
                  std::invalid_argument);
}

}  // namespace product_measurements

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
