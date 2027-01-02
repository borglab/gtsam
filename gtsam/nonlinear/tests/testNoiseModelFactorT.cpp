/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testNoiseModelFactorT.cpp
// Linearization directly into fixed Jacobian blocks.
// Authors: GTSAM contributors.
#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/slam/BetweenFactor.h>

using namespace gtsam;

namespace jacobian_views {
using Fixed = NoiseModelFactorT<Vector2, Vector3, double>;
using Linear = FixedJacobianFactor<2, 3, 1>;
const Vector3 point(1., 2., 3.);
const double scale = 4.;
const Matrix23 A{{1., 2., 3.}, {4., 5., 6.}};
const Vector2 B(2., -3.);

class Affine : public Fixed {
 public:
  using Fixed::evaluateError;
  using Fixed::Fixed;

  // Record addresses only to verify that linearization uses the final storage.
  mutable const double* firstBlock = nullptr;
  mutable const double* secondBlock = nullptr;

  Vector2 evaluateError(const Vector3& v, const double& s,
                        OptionalJacobian<2, 3> Hv,
                        OptionalJacobian<2, 1> Hs) const override {
    firstBlock = Hv ? Hv->data() : nullptr;
    secondBlock = Hs ? Hs->data() : nullptr;
    if (Hv) *Hv = A;
    if (Hs) *Hs = B;
    return A * v + B * s;
  }
};

class Inactive : public Affine {
 public:
  using Affine::Affine;
  bool active(const Values&) const override { return false; }
};

Values values() {
  Values v;
  v.insert(2, point);
  v.insert(1, scale);
  return v;
}

// Compare the direct path with the ordinary vector-of-matrices path.
TEST(NoiseModelFactorT, Whitening) {
  using namespace noiseModel;
  const auto diagonal = Diagonal::Sigmas(Vector2(0.3, 2.));
  const std::vector<SharedNoiseModel> models{
      nullptr,
      Unit::Create(2),
      diagonal,
      Gaussian::Covariance(Matrix2{{2., 1.}, {1., 4.}}),
      Robust::Create(mEstimator::Huber::Create(1.), diagonal),
      Robust::Create(mEstimator::Huber::Create(1., mEstimator::Base::Scalar),
                     diagonal),
      Constrained::MixedSigmas(Vector2(0., 3.)),
      Constrained::All(2)};
  for (const auto& model : models) {
    const Affine f(model, 2, 1);
    auto expected = f.NoiseModelFactor::linearize(values());
    auto actual = std::dynamic_pointer_cast<Linear>(f.linearize(values()));
    CHECK(actual);
    EXPECT(f.firstBlock == actual->matrixObject()(0).data());
    EXPECT(f.secondBlock == actual->matrixObject()(1).data());
    EXPECT(actual->equals(*expected, 1e-10));
    EXPECT(assert_equal(expected->augmentedJacobian(),
                        actual->augmentedJacobian(), 1e-10));
    EXPECT((actual->get_model() != nullptr) ==
           (model && model->isConstrained()));
  }
}

// Verify that callers can still request dynamic blocks individually or
// together.
TEST(NoiseModelFactorT, EvaluateError) {
  const Affine f(noiseModel::Unit::Create(2), 2, 1);
  const Fixed& parent = f;
  Matrix first, second;
  const Vector2 expected = A * point + B * scale;
  EXPECT(assert_equal(expected, f.evaluateError(point, scale)));
  EXPECT(assert_equal(expected, f.evaluateError(point, scale, first)));
  EXPECT(assert_equal(A, first));
  EXPECT(assert_equal(expected,
                      parent.evaluateError(point, scale, nullptr, &second)));
  EXPECT(assert_equal(B, second));
  Matrix23 fixed;
  Vector2 column;
  EXPECT(assert_equal(expected, f.evaluateError(point, scale, fixed)));
  EXPECT(assert_equal(A, fixed));
  EXPECT(!f.secondBlock);
  EXPECT(assert_equal(expected, parent.evaluateError(point, scale, &fixed)));
  EXPECT(assert_equal(A, fixed));
  EXPECT(
      assert_equal(expected, f.evaluateError(point, scale, nullptr, column)));
  EXPECT(assert_equal(B, column));
  EXPECT(assert_equal(expected, f.evaluateError(point, scale, fixed, column)));
  EXPECT(assert_equal(A, fixed));
  EXPECT(assert_equal(B, column));
}

// A fixed subclass customizes the residual for both evaluation and assembly.
TEST(NoiseModelFactorT, ShiftedResidual) {
  struct Shifted : BetweenFactor<double> {
    using BetweenFactor<double>::BetweenFactor;
    using BetweenFactor<double>::evaluateError;

    Vector1 evaluateError(const double& a, const double& b,
                          OptionalJacobian<1, 1> Ha,
                          OptionalJacobian<1, 1> Hb) const override {
      return BetweenFactor<double>::evaluateError(a, b, Ha, Hb) + Vector1(1.);
    }
  };

  const Shifted f(1, 2, 3., noiseModel::Unit::Create(1));
  Values x;
  x.insert(1, 2.);
  x.insert(2, 7.);
  Matrix1 first;
  EXPECT(assert_equal(Vector1(3.), f.evaluateError(2., 7., first)));
  EXPECT_DOUBLES_EQUAL(-1., first(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(4.5, f.error(x), 1e-12);
  const Matrix13 expected{{-1., 1., -3.}};
  EXPECT(assert_equal(expected, f.linearize(x)->augmentedJacobian()));
  EXPECT(assert_equal(expected,
                      f.NoiseModelFactor::linearize(x)->augmentedJacobian()));
}

// Inactivity must short-circuit even when the keys are absent.
TEST(NoiseModelFactorT, Validation) {
  const Inactive inactive(noiseModel::Unit::Create(2), 2, 1);
  EXPECT(!inactive.linearize(Values()));
  const Affine wrong(noiseModel::Unit::Create(1), 2, 1);
  CHECK_EXCEPTION(wrong.linearize(values()), std::invalid_argument);
}

using Legacy = NoiseModelFactorN<Vector3, double>;
using Mixed = NoiseModelFactorT<Vector2, Vector, double>;
static_assert(std::is_same_v<Legacy::Jacobian<1>, Matrix*>);
static_assert(std::is_same_v<Legacy::Jacobian<2>, Matrix*>);
static_assert(std::is_same_v<Mixed::Jacobian<1>, Matrix*>);
static_assert(std::is_same_v<Mixed::Jacobian<2>, Matrix*>);
static_assert(std::is_same_v<Fixed::Jacobian<1>, OptionalJacobian<2, 3>>);
static_assert(std::is_same_v<Fixed::Jacobian<2>, OptionalJacobian<2, 1>>);

class DynamicAffine : public Legacy {
 public:
  using Legacy::evaluateError;
  using Legacy::Legacy;

  Vector evaluateError(const Vector3& v, const double& s, Matrix* Hv,
                       Matrix* Hs) const override {
    if (Hv) *Hv = A;
    if (Hs) *Hs = B;
    return A * v + B * s;
  }
};

class MixedAffine : public Mixed {
 public:
  using Mixed::evaluateError;
  using Mixed::Mixed;

  Vector2 evaluateError(const Vector& v, const double& s, Matrix* Hv,
                        Matrix* Hs) const override {
    if (Hv) *Hv = A;
    if (Hs) *Hs = B;
    return A * v + B * s;
  }
};

// A dynamic input keeps the virtual residual hook, even with fixed output.
TEST(NoiseModelFactorT, MixedResidualOverride) {
  struct Shifted : MixedAffine {
    using MixedAffine::MixedAffine;
    Vector unwhitenedError(const Values& x,
                           OptionalMatrixVecType H) const override {
      return MixedAffine::unwhitenedError(x, H) + Vector2::Ones();
    }
  };
  const Shifted f(noiseModel::Unit::Create(2), 2, 1);
  Values x;
  x.insert(2, Vector(point));
  x.insert(1, scale);
  const Vector2 expected = A * point + B * scale + Vector2::Ones();
  EXPECT_DOUBLES_EQUAL(0.5 * expected.squaredNorm(), f.error(x), 1e-10);
  const Matrix system = f.linearize(x)->augmentedJacobian();
  EXPECT(assert_equal(Vector2(-expected), Vector2(system.col(4))));
}

// Dynamic residuals and mixed inputs retain the original pointer interface.
TEST(NoiseModelFactorT, DynamicFallback) {
  const auto model = noiseModel::Diagonal::Sigmas(Vector2(0.3, 2.));
  const DynamicAffine legacy(model, 2, 1);
  const MixedAffine mixed(model, 2, 1);
  const Affine fixed(model, 2, 1);
  Matrix first, second;
  const Vector2 expected = A * point + B * scale;
  EXPECT(assert_equal(expected, legacy.evaluateError(point, scale, &first)));
  EXPECT(assert_equal(A, first));
  EXPECT(assert_equal(expected,
                      legacy.evaluateError(point, scale, nullptr, &second)));
  EXPECT(assert_equal(B, second));
  Values dynamic;
  dynamic.insert(2, Vector(point));
  dynamic.insert(1, scale);
  const Matrix system = fixed.linearize(values())->augmentedJacobian();
  for (const auto& factor :
       {legacy.linearize(values()), mixed.linearize(dynamic)}) {
    EXPECT(!std::dynamic_pointer_cast<Linear>(factor));
    EXPECT(assert_equal(system, factor->augmentedJacobian()));
  }
}

}  // namespace jacobian_views

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
