/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   testJacobianFactor.cpp
 *  @brief  Unit tests for Linear Factor
 *  @author Christian Potthast
 *  @author Frank Dellaert
 **/

#include <CppUnitLite/TestHarness.h>
#include <type_traits>
#include <utility>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/SymmetricBlockMatrix.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/inference/VariableSlots.h>
#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/linear/linearExceptions.h>

using namespace std;
using namespace gtsam;

using Dims = std::vector<Eigen::Index>;  // For constructing block matrices

namespace {
  namespace simple {
    // Terms we'll use
  using Terms = vector<pair<Key, Matrix> >;
  const Terms terms{{5, I_3x3}, {10, 2 * I_3x3}, {15, 3 * I_3x3}};

  // RHS and sigmas
  const Vector b = Vector3(1., 2., 3.);
  const SharedDiagonal noise =
      noiseModel::Diagonal::Sigmas(Vector3(0.5, 0.5, 0.5));
  }
}

/* ************************************************************************* */
TEST(JacobianFactor, constructors_and_accessors)
{
  using namespace simple;

  // Test for using different numbers of terms
  {
    // b vector only constructor
    JacobianFactor expected(Terms{}, b);
    JacobianFactor actual(b);
    EXPECT(assert_equal(expected, actual));
    EXPECT(assert_equal(b, expected.getb()));
    EXPECT(assert_equal(b, actual.getb()));
    EXPECT(!expected.get_model());
    EXPECT(!actual.get_model());
  }
  {
    // One term constructor
    JacobianFactor expected(Terms{terms[0]}, b, noise);
    JacobianFactor actual(terms[0].first, terms[0].second, b, noise);
    EXPECT(assert_equal(expected, actual));
    LONGS_EQUAL((long)terms[0].first, (long)actual.keys().back());
    // Key iterator
    EXPECT(assert_equal(terms[0].second, actual.getA(actual.end() - 1)));
    // Key
    EXPECT(assert_equal(terms[0].second, actual.getA(terms[0].first)));
    EXPECT(assert_equal(b, expected.getb()));
    EXPECT(assert_equal(b, actual.getb()));
    EXPECT(noise == expected.get_model());
    EXPECT(noise == actual.get_model());
  }
  {
    // Two term constructor
    JacobianFactor expected(Terms{terms[0], terms[1]}, b, noise);
    JacobianFactor actual(terms[0].first, terms[0].second,
      terms[1].first, terms[1].second, b, noise);
    EXPECT(assert_equal(expected, actual));
    LONGS_EQUAL((long)terms[1].first, (long)actual.keys().back());
    // Key iterator
    EXPECT(assert_equal(terms[1].second, actual.getA(actual.end() - 1)));
    // Key
    EXPECT(assert_equal(terms[1].second, actual.getA(terms[1].first)));
    EXPECT(assert_equal(b, expected.getb()));
    EXPECT(assert_equal(b, actual.getb()));
    EXPECT(noise == expected.get_model());
    EXPECT(noise == actual.get_model());
  }
  {
    // Three term constructor
    JacobianFactor expected(Terms{terms[0], terms[1], terms[2]}, b, noise);
    JacobianFactor actual(terms[0].first, terms[0].second,
      terms[1].first, terms[1].second, terms[2].first, terms[2].second, b, noise);
    EXPECT(assert_equal(expected, actual));
    LONGS_EQUAL((long)terms[2].first, (long)actual.keys().back());
    // Key iterator
    EXPECT(assert_equal(terms[2].second, actual.getA(actual.end() - 1)));
    // Key
    EXPECT(assert_equal(terms[2].second, actual.getA(terms[2].first)));
    EXPECT(assert_equal(b, expected.getb()));
    EXPECT(assert_equal(b, actual.getb()));
    EXPECT(noise == expected.get_model());
    EXPECT(noise == actual.get_model());
  }
  {
    // Test three-term constructor with std::map
    JacobianFactor expected(Terms{terms[0], terms[1], terms[2]}, b, noise);
    map<Key,Matrix> mapTerms;
    // note order of insertion plays no role: order will be determined by keys
    mapTerms.insert(terms[2]);
    mapTerms.insert(terms[1]);
    mapTerms.insert(terms[0]);
    JacobianFactor actual(mapTerms, b, noise);
    EXPECT(assert_equal(expected, actual));
    LONGS_EQUAL((long)terms[2].first, (long)actual.keys().back());
    EXPECT(assert_equal(terms[2].second, actual.getA(actual.end() - 1)));
    EXPECT(assert_equal(b, expected.getb()));
    EXPECT(assert_equal(b, actual.getb()));
    EXPECT(noise == expected.get_model());
    EXPECT(noise == actual.get_model());
  }
  {
    // VerticalBlockMatrix constructor
    JacobianFactor expected(Terms{terms[0], terms[1], terms[2]}, b, noise);
    VerticalBlockMatrix blockMatrix(Dims{3, 3, 3, 1}, 3);
    blockMatrix(0) = terms[0].second;
    blockMatrix(1) = terms[1].second;
    blockMatrix(2) = terms[2].second;
    blockMatrix(3) = b;
    // get a vector of keys from the terms
    vector<Key> keys;
    for (const auto& term : terms)
      keys.push_back(term.first);
    JacobianFactor actual(keys, blockMatrix, noise);
    EXPECT(assert_equal(expected, actual));
    LONGS_EQUAL((long)terms[2].first, (long)actual.keys().back());
    EXPECT(assert_equal(terms[2].second, actual.getA(actual.end() - 1)));
    EXPECT(assert_equal(b, expected.getb()));
    EXPECT(assert_equal(b, actual.getb()));
    EXPECT(noise == expected.get_model());
    EXPECT(noise == actual.get_model());
  }
}

/* ************************************************************************* */
// Verifies that const accessors retain zero-copy Eigen views into the factor.
TEST(JacobianFactor, const_accessors_are_views)
{
  JacobianFactor factor(0, Matrix{{1.0, 2.0}, {3.0, 4.0}}, Vector{{5.0, 6.0}});

  using ConstABlock = std::remove_cv_t<JacobianFactor::constABlock>;
  using ConstBVector = std::remove_cv_t<JacobianFactor::constBVector>;
  static_assert(std::is_same_v<std::remove_cv_t<decltype(
                                  std::declval<const JacobianFactor&>().getA())>,
                               ConstABlock>);
  static_assert(std::is_same_v<std::remove_cv_t<decltype(
                                  std::declval<const JacobianFactor&>().getb())>,
                               ConstBVector>);

  const auto A = static_cast<const JacobianFactor&>(factor).getA();
  const auto b = static_cast<const JacobianFactor&>(factor).getb();

  factor.matrixObject()(0)(0, 0) = 7.0;
  factor.matrixObject()(1)(0, 0) = 8.0;

  EXPECT_DOUBLES_EQUAL(7.0, A(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(8.0, b(0), 1e-12);
}

/* ************************************************************************* */
TEST(JabobianFactor, Hessian_conversion) {
  HessianFactor hessian(0,
                        Matrix{{1.57, 2.695, -1.1, -2.35},
                               {2.695, 11.3125, -0.65, -10.225},
                               {-1.1, -0.65, 1, 0.5},
                               {-2.35, -10.225, 0.5, 9.25}},
                        Vector{{-7.885, -28.5175, 2.75, 25.675}}, 73.1725);

  JacobianFactor expected(
      0,
      Matrix{{1.2530, 2.1508, -0.8779, -1.8755}, {0, 2.5858, 0.4789, -2.3943}},
      Vector2(-6.2929, -5.7941));

  EXPECT(assert_equal(expected, JacobianFactor(hessian), 1e-3));
}

/* ************************************************************************* */
TEST(JabobianFactor, Hessian_conversion2) {
  JacobianFactor jf(0, Matrix{{1, 2, 3}, {0, 2, 3}, {0, 0, 3}},
                    Vector3(1, 2, 2));
  HessianFactor hessian(jf);
  EXPECT(assert_equal(jf, JacobianFactor(hessian), 1e-9));
}

/* ************************************************************************* */
TEST(JabobianFactor, Hessian_conversion3) {
  JacobianFactor jf(0, Matrix{{1, 2, 3, 0}, {0, 3, 2, 1}}, Vector2(1, 2));
  HessianFactor hessian(jf);
  EXPECT(assert_equal(jf, JacobianFactor(hessian), 1e-9));
}

/* ************************************************************************* */
// A Hessian with little information about many variables, as left by
// eliminating others, gives no more rows than that information has. Roundoff
// in its three terms does not matter, however large they are.
TEST(JacobianFactor, Hessian_conversionLowRank) {
  Matrix A(2, 12);
  for (int j = 0; j < A.cols(); ++j) {
    A.col(j) = Vector2(std::cos(1.0), std::cos(2.0 + j));
  }
  for (const double scale : {1e2, 1e6}) {
    const HessianFactor hessian(
        JacobianFactor(0, scale * A, Vector(scale * Vector2(1, 2))));
    const JacobianFactor actual(hessian);
    LONGS_EQUAL(2, actual.rows());
    EXPECT(assert_equal(hessian, HessianFactor(actual), 1e-10 * scale * scale));
  }
}

/* ************************************************************************* */
// The part of the constant term that no solution removes keeps its own row.
TEST(JacobianFactor, Hessian_conversionConstant) {
  const Vector2 g(1, 2);
  const VectorValues x{{0, Vector2(3, 4)}};
  for (const double rest : {1e-4, 100.0}) {
    const HessianFactor hessian(0, I_2x2, g, g.squaredNorm() + rest);
    EXPECT_DOUBLES_EQUAL(hessian.error(x), JacobianFactor(hessian).error(x),
                         1e-9);
  }
}

/* ************************************************************************* */
// The constant term of a QP can be too small for a square root. The factor
// still has the same gradient and curvature, whichever variable is flat.
TEST(JacobianFactor, Hessian_conversionSemidefiniteQP) {
  for (int flat = 0; flat < 3; ++flat) {
    Vector3 g(1, 2, 3);
    g(flat) = 0.0;
    const Matrix3 G = g.asDiagonal();
    const auto [A, b] = JacobianFactor(HessianFactor(0, G, g, 0.0)).jacobian();
    EXPECT(assert_equal(Matrix(G), Matrix(A.transpose() * A), 1e-9));
    EXPECT(assert_equal(Vector(g), Vector(A.transpose() * b), 1e-9));
  }
}

/* ************************************************************************* */
// No Jacobian has a gradient along a direction without curvature, here (1, -1)
// or the second variable alone.
TEST(JacobianFactor, Hessian_conversionFlatGradient) {
  const auto cost = [](double scale, double constant) {
    return HessianFactor(0, Matrix(scale * Matrix::Ones(2, 2)),
                         Vector(scale * Vector2(3, -3)), constant);
  };
  CHECK_EXCEPTION(JacobianFactor(cost(1, 0)), IndeterminateSystemException);
  CHECK_EXCEPTION(JacobianFactor(cost(1, 1e4)), IndeterminateSystemException);
  CHECK_EXCEPTION(JacobianFactor(cost(0.01, 0)), IndeterminateSystemException);
  CHECK_EXCEPTION(JacobianFactor(HessianFactor(0, Matrix{{1, 0}, {0, 0}},
                                               Vector2(3, 0.2), 0.0)),
                  IndeterminateSystemException);
}

/* ************************************************************************* */
// Neither roundoff in the large information of one variable, here 1e16 + 2, nor
// its gradient hides the gradient of another variable without any information.
TEST(JacobianFactor, Hessian_conversionFlatGradientNextToLargeVariable) {
  for (const auto& [information, gradient] :
       {std::pair(1e16, 1e8), std::pair(1e16 + 2.0, 1e8), std::pair(1.0, 1e6),
        std::pair(9.0, 1e14)}) {
    for (const int flat : {0, 1}) {
      Vector2 G(information, information), g(gradient, gradient);
      G(flat) = 0.0;
      g(flat) = 10.0;
      CHECK_EXCEPTION(JacobianFactor(HessianFactor(0, G.asDiagonal(), g, 0.0)),
                      IndeterminateSystemException);
      g(flat) = 0.0;
      LONGS_EQUAL(
          1, JacobianFactor(HessianFactor(0, G.asDiagonal(), g, 0.0)).rows());
    }
  }
}

/* ************************************************************************* */
// The same for a direction without curvature, here (0, 3, -1). The constant
// term of a QP does not hide its gradient either.
TEST(JacobianFactor, Hessian_conversionFlatGradientNextToLargeConstant) {
  const Matrix3 G{{1, 0, 0}, {0, 0.01, 0.03}, {0, 0.03, 0.09}};
  for (const double constant : {0.0, 1e12, -1e12}) {
    const auto rows = [&](const Vector3& g) {
      return JacobianFactor(HessianFactor(0, Matrix(G), Vector(g), constant))
          .rows();
    };
    CHECK_EXCEPTION(rows(Vector3(1e8, 3, -1)), IndeterminateSystemException);
    LONGS_EQUAL(2, rows(Vector3(1e8, 1, 3)));
  }
}

/* ************************************************************************* */
// A gradient along a direction with hardly any curvature gives a very large
// right-hand side. This does not change the gradient of the other variable.
TEST(JacobianFactor, Hessian_conversionWeakGradient) {
  const double a = 0.3, b = 0.1, c = b * b / a * (1.0 + 0x1p-47);
  for (const bool weakFirst : {false, true}) {
    const Matrix G =
        weakFirst ? Matrix{{c, b}, {b, a}} : Matrix{{a, b}, {b, c}};
    const Vector g = weakFirst ? Vector2(1, 0) : Vector2(0, 1);
    const auto [A, d] = JacobianFactor(HessianFactor(0, G, g, 0.0)).jacobian();
    EXPECT(assert_equal(g, Vector(A.transpose() * d), 1e-6));
  }
}

/* ************************************************************************* */
// Eliminating variables with large residuals can leave no information, but
// roundoff in the gradient and in the constant term.
TEST(JacobianFactor, Hessian_conversionRoundoffGradient) {
  const Vector3 g(1e-3, -5e-4, 2e-4);
  for (const double constant : {-1e-3, 1e-3}) {
    const HessianFactor hessian(0, Z_3x3, g, constant);
    EXPECT(assert_equal(Z_3x3, JacobianFactor(hessian).information()));
  }
  // The roundoff grows with the constant term.
  const HessianFactor large(0, Z_3x3, 1e3 * g, 1e3);
  EXPECT(assert_equal(Z_3x3, JacobianFactor(large).information()));
}

/* ************************************************************************* */
// Next to large information, the gradient can have more roundoff as well.
TEST(JacobianFactor, Hessian_conversionLargeInformation) {
  const Matrix G{{1e10, 1e10}, {1e10, 1e10 - 0.05}};
  const HessianFactor hessian(0, G, Vector2(1e5, 1e5 + 0.1), 1.0);
  EXPECT(assert_equal(G, JacobianFactor(hessian).information(), 0.1));
}

/* ************************************************************************* */
// No Jacobian has an indefinite information matrix, whatever the constant term.
TEST(JacobianFactor, Hessian_conversionIndefinite) {
  for (const double constant : {0.0, 10.0}) {
    CHECK_EXCEPTION(JacobianFactor(HessianFactor(0, Matrix{{1, 0}, {0, -1}},
                                                 Vector2::Zero(), constant)),
                    IndeterminateSystemException);
    CHECK_EXCEPTION(JacobianFactor(HessianFactor(0, Matrix{{0, 5}, {5, 0}},
                                                 Vector2::Zero(), constant)),
                    IndeterminateSystemException);
    for (const double scale : {1.0, 10.0}) {
      const Matrix2 G = scale * Matrix2{{0.02, 0.09}, {0.09, 0.02}};
      CHECK_EXCEPTION(
          JacobianFactor(HessianFactor(0, G, Vector2::Zero(), constant)),
          IndeterminateSystemException);
    }
  }
}

/* ************************************************************************* */
namespace simple_graph {

Key keyX(10), keyY(8), keyZ(12);

double sigma1 = 0.1;
Matrix A11 = I_2x2;
Vector2 b1(2, -1);
auto factor1 = std::make_shared<JacobianFactor>(
    keyX, A11, b1, noiseModel::Isotropic::Sigma(2, sigma1));

double sigma2 = 0.5;
Matrix A21 = -2 * I_2x2;
Matrix A22 = 3 * I_2x2;
Vector2 b2(4, -5);
auto factor2 = std::make_shared<JacobianFactor>(
    keyX, A21, keyY, A22, b2, noiseModel::Isotropic::Sigma(2, sigma2));

double sigma3 = 1.0;
Matrix A32 = -4 * I_2x2;
Matrix A33 = 5 * I_2x2;
Vector2 b3(3, -6);
auto factor3 = std::make_shared<JacobianFactor>(
    keyY, A32, keyZ, A33, b3, noiseModel::Isotropic::Sigma(2, sigma3));

const GaussianFactorGraph factors { factor1, factor2, factor3 };
const Ordering ordering { keyX, keyY, keyZ };
}

/* ************************************************************************* */
TEST( JacobianFactor, construct_from_graph)
{
  using namespace simple_graph;

  Matrix A1(6,2); A1 << A11, A21, Z_2x2;
  Matrix A2(6,2); A2 << Z_2x2, A22, A32;
  Matrix A3(6,2); A3 << Matrix::Zero(4,2), A33;
  Vector b(6); b << b1, b2, b3;
  Vector sigmas{{sigma1, sigma1, sigma2, sigma2, sigma3, sigma3}};
  JacobianFactor expected(keyX, A1, keyY, A2, keyZ, A3, b, noiseModel::Diagonal::Sigmas(sigmas));

  // The ordering here specifies the order in which the variables will appear in the combined factor
  JacobianFactor actual(factors, ordering);

  EXPECT(assert_equal(expected, actual));
}

/* ************************************************************************* */
TEST(JacobianFactor, construct_from_graph_no_model)
{
  const Key keyX = 1, keyY = 2;
  Matrix A11 = I_2x2;
  Matrix A22 = 2 * I_2x2;
  Vector2 b1(1.0, 2.0);
  Vector2 b2(3.0, 4.0);

  auto factor1 = std::make_shared<JacobianFactor>(keyX, A11, b1);
  auto factor2 = std::make_shared<JacobianFactor>(keyY, A22, b2);

  GaussianFactorGraph factors{factor1, factor2};
  Ordering ordering{keyX, keyY};

  Matrix A1(4, 2);
  A1.setZero();
  A1.block(0, 0, 2, 2) = A11;
  Matrix A2(4, 2);
  A2.setZero();
  A2.block(2, 0, 2, 2) = A22;
  Vector b(4);
  b << b1, b2;

  JacobianFactor expected(keyX, A1, keyY, A2, b);
  JacobianFactor actual(factors, ordering);

  EXPECT(assert_equal(expected, actual));
  EXPECT(!actual.get_model());
}

/* ************************************************************************* */
TEST(JacobianFactor, construct_from_graph_mixed_models)
{
  const Key keyX = 1, keyY = 2;
  Matrix A11 = I_2x2;
  Matrix A22 = 2 * I_2x2;
  Vector2 b1(1.0, 2.0);
  Vector2 b2(3.0, 4.0);
  Vector2 sigmas1(0.2, 0.3);

  auto factor1 = std::make_shared<JacobianFactor>(
      keyX, A11, b1, noiseModel::Diagonal::Sigmas(sigmas1));
  auto factor2 = std::make_shared<JacobianFactor>(keyY, A22, b2);

  GaussianFactorGraph factors{factor1, factor2};
  Ordering ordering{keyX, keyY};

  Matrix A1(4, 2);
  A1.setZero();
  A1.block(0, 0, 2, 2) = A11;
  Matrix A2(4, 2);
  A2.setZero();
  A2.block(2, 0, 2, 2) = A22;
  Vector b(4);
  b << b1, b2;
  Vector sigmas(4);
  sigmas << sigmas1, Vector2(1.0, 1.0);

  JacobianFactor expected(keyX, A1, keyY, A2, b,
                          noiseModel::Diagonal::Sigmas(sigmas));
  JacobianFactor actual(factors, ordering);

  EXPECT(assert_equal(expected, actual));
}

/* ************************************************************************* */
TEST(JacobianFactor, construct_from_graph_constrained)
{
  const Key keyX = 1, keyY = 2;
  Matrix A11 = I_2x2;
  Matrix A22 = 2 * I_2x2;
  Vector2 b1(1.0, 2.0);
  Vector2 b2(3.0, 4.0);
  Vector2 sigmas1(0.0, 1.0);
  Vector2 sigmas2(2.0, 3.0);

  auto factor1 = std::make_shared<JacobianFactor>(
      keyX, A11, b1, noiseModel::Constrained::MixedSigmas(sigmas1));
  auto factor2 = std::make_shared<JacobianFactor>(
      keyY, A22, b2, noiseModel::Diagonal::Sigmas(sigmas2));

  GaussianFactorGraph factors{factor1, factor2};
  Ordering ordering{keyX, keyY};

  Matrix A1(4, 2);
  A1.setZero();
  A1.block(0, 0, 2, 2) = A11;
  Matrix A2(4, 2);
  A2.setZero();
  A2.block(2, 0, 2, 2) = A22;
  Vector b(4);
  b << b1, b2;
  Vector sigmas(4);
  sigmas << sigmas1, sigmas2;

  JacobianFactor expected(keyX, A1, keyY, A2, b,
                          noiseModel::Constrained::MixedSigmas(sigmas));
  JacobianFactor actual(factors, ordering);

  EXPECT(actual.isConstrained());
  EXPECT(assert_equal(expected, actual));
}

/* ************************************************************************* */
TEST(JacobianFactor, error)
{
  JacobianFactor factor(simple::terms, simple::b, simple::noise);

  VectorValues values;
  values.insert(5, Vector::Constant(3, 1.0));
  values.insert(10, Vector::Constant(3, 0.5));
  values.insert(15, Vector::Constant(3, 1.0/3.0));

  Vector expected_unwhitened{{2.0, 1.0, 0.0}};
  Vector actual_unwhitened = factor.unweighted_error(values);
  EXPECT(assert_equal(expected_unwhitened, actual_unwhitened));

  Vector expected_whitened{{4.0, 2.0, 0.0}};
  Vector actual_whitened = factor.error_vector(values);
  EXPECT(assert_equal(expected_whitened, actual_whitened));

  double expected_error = 0.5 * expected_whitened.squaredNorm();
  double actual_error = factor.error(values);
  DOUBLES_EQUAL(expected_error, actual_error, 1e-10);
}

/* ************************************************************************* */
TEST(JacobianFactor, deltaError)
{
  JacobianFactor factor(simple::terms, simple::b, simple::noise);

  VectorValues values;
  values.insert(5, Vector::Constant(3, 1.0));
  values.insert(10, Vector::Constant(3, 0.5));
  values.insert(15, Vector::Constant(3, 1.0/3.0));

  VectorValues zero = VectorValues::Zero(values);
  double expectedOld = factor.error(zero);
  double expectedNew = factor.error(values);
  double expectedDelta = expectedOld - expectedNew;

  double oldValue = 0.0;
  double newValue = 0.0;
  double delta = factor.deltaError(values, &oldValue, &newValue);

  DOUBLES_EQUAL(expectedOld, oldValue, 1e-10);
  DOUBLES_EQUAL(expectedNew, newValue, 1e-10);
  DOUBLES_EQUAL(expectedDelta, delta, 1e-10);
}

/* ************************************************************************* */
TEST(JacobianFactor, matrices_NULL)
{
  // Make sure everything works with nullptr noise model
  JacobianFactor factor(simple::terms, simple::b);

  Matrix jacobianExpected(3, 9);
  jacobianExpected << simple::terms[0].second, simple::terms[1].second, simple::terms[2].second;
  Vector rhsExpected = simple::b;
  Matrix augmentedJacobianExpected(3, 10);
  augmentedJacobianExpected << jacobianExpected, rhsExpected;

  Matrix augmentedHessianExpected =
    augmentedJacobianExpected.transpose() * augmentedJacobianExpected;

  // Hessian
  EXPECT(assert_equal(Matrix(augmentedHessianExpected.topLeftCorner(9,9)), factor.information()));
  EXPECT(assert_equal(augmentedHessianExpected, factor.augmentedInformation()));

  // Whitened Jacobian
  EXPECT(assert_equal(jacobianExpected, factor.jacobian().first));
  EXPECT(assert_equal(rhsExpected, factor.jacobian().second));
  EXPECT(assert_equal(augmentedJacobianExpected, factor.augmentedJacobian()));

  // Unwhitened Jacobian
  EXPECT(assert_equal(jacobianExpected, factor.jacobianUnweighted().first));
  EXPECT(assert_equal(rhsExpected, factor.jacobianUnweighted().second));
  EXPECT(assert_equal(augmentedJacobianExpected, factor.augmentedJacobianUnweighted()));

  // hessianDiagonal
  VectorValues expectDiagonal;
  expectDiagonal.insert(5, Vector::Ones(3));
  expectDiagonal.insert(10, 4*Vector::Ones(3));
  expectDiagonal.insert(15, 9*Vector::Ones(3));
  EXPECT(assert_equal(expectDiagonal, factor.hessianDiagonal()));

  // hessianBlockDiagonal
  map<Key,Matrix> actualBD = factor.hessianBlockDiagonal();
  LONGS_EQUAL(3,actualBD.size());
  EXPECT(assert_equal(1*I_3x3,actualBD[5]));
  EXPECT(assert_equal(4*I_3x3,actualBD[10]));
  EXPECT(assert_equal(9*I_3x3,actualBD[15]));
}

/* ************************************************************************* */
TEST(JacobianFactor, matrices)
{
  // And now witgh a non-unit noise model
  JacobianFactor factor(simple::terms, simple::b, simple::noise);

  Matrix jacobianExpected(3, 9);
  jacobianExpected << simple::terms[0].second, simple::terms[1].second, simple::terms[2].second;
  Vector rhsExpected = simple::b;
  Matrix augmentedJacobianExpected(3, 10);
  augmentedJacobianExpected << jacobianExpected, rhsExpected;

  Matrix augmentedHessianExpected =
    augmentedJacobianExpected.transpose() * simple::noise->R().transpose()
    * simple::noise->R() * augmentedJacobianExpected;

  // Hessian
  EXPECT(assert_equal(Matrix(augmentedHessianExpected.topLeftCorner(9,9)), factor.information()));
  EXPECT(assert_equal(augmentedHessianExpected, factor.augmentedInformation()));

  // Whitened Jacobian
  EXPECT(assert_equal(simple::noise->R() * jacobianExpected, factor.jacobian().first));
  EXPECT(assert_equal(simple::noise->R() * rhsExpected, factor.jacobian().second));
  EXPECT(assert_equal(simple::noise->R() * augmentedJacobianExpected, factor.augmentedJacobian()));

  // Unwhitened Jacobian
  EXPECT(assert_equal(jacobianExpected, factor.jacobianUnweighted().first));
  EXPECT(assert_equal(rhsExpected, factor.jacobianUnweighted().second));
  EXPECT(assert_equal(augmentedJacobianExpected, factor.augmentedJacobianUnweighted()));

  // hessianDiagonal
  VectorValues expectDiagonal;
  // below we divide by the variance 0.5^2
  expectDiagonal.insert(5, Vector3(1, 1, 1)/0.25);
  expectDiagonal.insert(10, Vector3(4, 4, 4)/0.25);
  expectDiagonal.insert(15, Vector3(9, 9, 9)/0.25);
  EXPECT(assert_equal(expectDiagonal, factor.hessianDiagonal()));

  // hessianBlockDiagonal
  map<Key,Matrix> actualBD = factor.hessianBlockDiagonal();
  LONGS_EQUAL(3,actualBD.size());
  EXPECT(assert_equal(4*I_3x3,actualBD[5]));
  EXPECT(assert_equal(16*I_3x3,actualBD[10]));
  EXPECT(assert_equal(36*I_3x3,actualBD[15]));
}

/* ************************************************************************* */
TEST(JacobianFactor, operators )
{
  const double sigma = 0.1;
  SharedDiagonal sigma0_1 = noiseModel::Isotropic::Sigma(2, sigma);

  Matrix I = I_2x2;
  Vector b = Vector2(0.2,-0.1);
  JacobianFactor lf(1, -I, 2, I, b, sigma0_1);

  VectorValues x;
  Vector2 x1(10,20), x2(30,60);
  x.insert(1, x1);
  x.insert(2, x2);

  // test A*x
  Vector expectedE = (x2 - x1)/sigma;
  Vector actualE = lf * x;
  EXPECT(assert_equal(expectedE, actualE));

  // test A^e
  VectorValues expectedX;
  const double alpha = 0.5;
  expectedX.insert(1, - alpha * expectedE /sigma);
  expectedX.insert(2,   alpha * expectedE /sigma);
  VectorValues actualX = VectorValues::Zero(expectedX);
  lf.transposeMultiplyAdd(alpha, actualE, actualX);
  EXPECT(assert_equal(expectedX, actualX));

  // test gradient at zero
  const auto [A, b2] = lf.jacobian();
  VectorValues expectedG;
  expectedG.insert(1, Vector2(20,-10));
  expectedG.insert(2, Vector2(-20, 10));
  KeyVector keys {1, 2};
  EXPECT(assert_equal(-A.transpose()*b2, expectedG.vector(keys)));
  VectorValues actualG = lf.gradientAtZero();
  EXPECT(assert_equal(expectedG, actualG));
}

/* ************************************************************************* */
TEST(JacobianFactor, gradient)
{
  // Build a factor: || [-I; I] [x1; x2] - b ||^2 with isotropic noise
  const double sigma = 0.1;
  SharedDiagonal noise = noiseModel::Isotropic::Sigma(2, sigma);
  Matrix I = I_2x2;
  Vector b = Vector2(0.2, -0.1);
  JacobianFactor lf(1, -I, 2, I, b, noise);

  VectorValues x;
  x.insert(1, Vector2(10, 20));
  x.insert(2, Vector2(30, 60));

  // Gradient via direct computation should match HessianFactor-based gradient
  HessianFactor hf(lf);
  Vector expected1 = hf.gradient(1, x);
  Vector expected2 = hf.gradient(2, x);

  Vector actual1 = lf.gradient(1, x);
  Vector actual2 = lf.gradient(2, x);

  EXPECT(assert_equal(expected1, actual1, 1e-9));
  EXPECT(assert_equal(expected2, actual2, 1e-9));
}

/* ************************************************************************* */
TEST(JacobianFactor, gradient_no_noise)
{
  // Test gradient without noise model (unit covariance)
  Matrix A1{{1, 2}, {3, 4}};
  Matrix A2{{5, 6}, {7, 8}};
  Vector b = Vector2(1, 2);
  JacobianFactor lf(1, A1, 2, A2, b);

  VectorValues x;
  x.insert(1, Vector2(0.5, 1.0));
  x.insert(2, Vector2(1.5, 2.0));

  HessianFactor hf(lf);
  EXPECT(assert_equal(hf.gradient(1, x), lf.gradient(1, x), 1e-9));
  EXPECT(assert_equal(hf.gradient(2, x), lf.gradient(2, x), 1e-9));
}

/* ************************************************************************* */
TEST(JacobianFactor, gradient_general_noise)
{
  // Non-isotropic noise to verify whitening in gradient computation
  SharedDiagonal noise = noiseModel::Diagonal::Sigmas(Vector2(0.5, 2.0));
  Matrix A1{{1, 2}, {3, 4}};
  Matrix A2{{5, 6}, {7, 8}};
  Vector b = Vector2(1, 2);
  JacobianFactor lf(1, A1, 2, A2, b, noise);

  VectorValues x;
  x.insert(1, Vector2(0.5, 1.0));
  x.insert(2, Vector2(1.5, 2.0));

  HessianFactor hf(lf);
  EXPECT(assert_equal(hf.gradient(1, x), lf.gradient(1, x), 1e-9));
  EXPECT(assert_equal(hf.gradient(2, x), lf.gradient(2, x), 1e-9));
}

/* ************************************************************************* */
TEST(JacobianFactor, default_error )
{
  JacobianFactor f;
  double actual = f.error(VectorValues());
  DOUBLES_EQUAL(0.0, actual, 1e-15);
}

//* ************************************************************************* */
TEST(JacobianFactor, empty )
{
  // create an empty factor
  JacobianFactor f;
  EXPECT(f.empty());
}

/* ************************************************************************* */
// Zero-row numerical factors retain their variable dimensions in the diagonal.
TEST(JacobianFactor, ZeroRowsHessianDiagonal) {
  const JacobianFactor factor(0, Matrix::Zero(0, 2), 1, Matrix::Zero(0, 3),
                              Vector::Zero(0));
  VectorValues expected;
  expected.insert(0, Vector2::Zero());
  expected.insert(1, Vector3::Zero());
  EXPECT(assert_equal(expected, factor.hessianDiagonal()));

  expected.at(0) = Vector2::Ones();
  VectorValues accumulated;
  accumulated.insert(0, Vector2::Ones());
  factor.hessianDiagonalAdd(accumulated);
  EXPECT(assert_equal(expected, accumulated));
}

/* ************************************************************************* */
TEST(JacobianFactor, eliminate)
{
  Matrix A01{//
             {1.0, 0.0, 0.0},
             {0.0, 1.0, 0.0},
             {0.0, 0.0, 1.0}};
  Vector3 b0(1.5, 1.5, 1.5);
  Vector3 s0(1.6, 1.6, 1.6);

  Matrix A10{//
             {2.0, 0.0, 0.0},
             {0.0, 2.0, 0.0},
             {0.0, 0.0, 2.0}};
  Matrix A11{//
             {-2.0, 0.0, 0.0},
             {0.0, -2.0, 0.0},
             {0.0, 0.0, -2.0}};
  Vector3 b1(2.5, 2.5, 2.5);
  Vector3 s1(2.6, 2.6, 2.6);

  Matrix A21{//
             {3.0, 0.0, 0.0},
             {0.0, 3.0, 0.0},
             {0.0, 0.0, 3.0}};
  Vector3 b2(3.5, 3.5, 3.5);
  Vector3 s2(3.6, 3.6, 3.6);

  GaussianFactorGraph gfg;
  gfg.add(1, A01, b0, noiseModel::Diagonal::Sigmas(s0, true));
  gfg.add(0, A10, 1, A11, b1, noiseModel::Diagonal::Sigmas(s1, true));
  gfg.add(1, A21, b2, noiseModel::Diagonal::Sigmas(s2, true));

  Matrix zero3x3 = Matrix::Zero(3,3);
  Matrix A0 = gtsam::stack(std::vector<Matrix>{A10, zero3x3, zero3x3});
  Matrix A1 = gtsam::stack(std::vector<Matrix>{A11, A01, A21});
  Vector9 b; b << b1, b0, b2;
  Vector9 sigmas; sigmas << s1, s0, s2;

  JacobianFactor combinedFactor(0, A0, 1, A1, b, noiseModel::Diagonal::Sigmas(sigmas, true));
  GaussianFactorGraph::EliminationResult expected = combinedFactor.eliminate(Ordering{0});
  JacobianFactor::shared_ptr expectedJacobian = std::dynamic_pointer_cast<
    JacobianFactor>(expected.second);

  GaussianFactorGraph::EliminationResult actual = EliminateQR(gfg, Ordering{0});
  JacobianFactor::shared_ptr actualJacobian = std::dynamic_pointer_cast<
    JacobianFactor>(actual.second);

  EXPECT(assert_equal(*expected.first, *actual.first));
  EXPECT(assert_equal(*expectedJacobian, *actualJacobian));
}

/* ************************************************************************* */
TEST(JacobianFactor, eliminate2 )
{
  // sigmas
  double sigma1 = 0.2;
  double sigma2 = 0.1;
  Vector sigmas{{sigma1, sigma1, sigma2, sigma2}};

  // the combined linear factor
  Matrix Ax2{// x2
             {-1., 0.},
             {+0., -1.},
             {1., 0.},
             {+0., 1.}};

  // clang-format off
  Matrix Al1x1{//  l1   x1
               {1., 0., 0.00, 0.},    // f4
               {0., 1., 0.00, 0.},    // f4
               {0., 0., -1., 0.},     // f2
               {0., 0., 0.00, -1.}};  // f2
  // clang-format on

  // the RHS
  Vector b2(4);
  b2(0) = -0.2;
  b2(1) =  0.3;
  b2(2) =  0.2;
  b2(3) = -0.1;

  vector<pair<Key, Matrix> > meas;
  meas.push_back(make_pair(2, Ax2));
  meas.push_back(make_pair(11, Al1x1));
  JacobianFactor combined(meas, b2, noiseModel::Diagonal::Sigmas(sigmas));

  // eliminate the combined factor
  pair<GaussianConditional::shared_ptr, JacobianFactor::shared_ptr>
    actual = combined.eliminate(Ordering{2});

  // create expected Conditional Gaussian
  double oldSigma = 0.0894427; // from when R was made unit
  Matrix R11 =
      Matrix{//
             {1.00, 0.00},
             {0.00, 1.00}} /
      oldSigma;
  Matrix S12 =
      Matrix{//
             {-0.20, 0.00, -0.80, 0.00},
             {+0.00, -0.20, +0.00, -0.80}} /
      oldSigma;
  Vector d = Vector2(0.2,-0.14)/oldSigma;
  GaussianConditional expectedCG(2, d, R11, 11, S12, noiseModel::Unit::Create(2));

  EXPECT(assert_equal(expectedCG, *actual.first, 1e-4));

  // the expected linear factor
  double sigma = 0.2236;
  Matrix Bl1x1 =
      Matrix{// l1          x1
             {1.00, 0.00, -1.00, 0.00},
             {0.00, 1.00, +0.00, -1.00}} /
      sigma;
  Vector b1 = Vector2(0.0, 0.894427);
  JacobianFactor expectedLF(11, Bl1x1, b1, noiseModel::Unit::Create(2));
  EXPECT(assert_equal(expectedLF, *actual.second,1e-3));
}

/* ************************************************************************* */
TEST(JacobianFactor, EliminateQR)
{
  // Augmented Ab test case for whole factor graph
  Eigen::Matrix<double, 14, 11> Ab{
      {4., 0., 1., 4., 1., 0., 3., 6., 8., 8., 1.},
      {9., 2., 0., 1., 6., 3., 9., 6., 6., 9., 4.},
      {5., 3., 7., 9., 5., 5., 9., 1., 3., 7., 0.},
      {5., 6., 5., 7., 9., 4., 0., 1., 1., 3., 5.},
      {0., 0., 4., 5., 6., 6., 7., 9., 4., 5., 4.},
      {0., 0., 9., 4., 8., 6., 2., 1., 4., 1., 6.},
      {0., 0., 6., 0., 4., 2., 4., 0., 1., 9., 6.},
      {0., 0., 6., 6., 4., 4., 5., 5., 5., 8., 6.},
      {0., 0., 0., 0., 8., 0., 9., 8., 2., 8., 0.},
      {0., 0., 0., 0., 0., 9., 4., 6., 3., 2., 0.},
      {0., 0., 0., 0., 1., 1., 9., 1., 5., 5., 3.},
      {0., 0., 0., 0., 1., 1., 3., 3., 2., 0., 5.},
      {0., 0., 0., 0., 0., 0., 0., 0., 2., 4., 6.},
      {0., 0., 0., 0., 0., 0., 0., 0., 6., 3., 4.}};

  // Create factor graph
  const SharedDiagonal sig_4D = noiseModel::Isotropic::Sigma(4, 0.5);
  const SharedDiagonal sig_2D = noiseModel::Isotropic::Sigma(2, 0.5);
  GaussianFactorGraph factors = {
    std::make_shared<JacobianFactor>(KeyVector{3, 5, 7, 9, 11}, VerticalBlockMatrix(Dims{2, 2, 2, 2, 2, 1}, Ab.block(0, 0, 4, 11)), sig_4D),
    std::make_shared<JacobianFactor>(KeyVector{5, 7, 9, 11}, VerticalBlockMatrix(Dims{2, 2, 2, 2, 1}, Ab.block(4, 2, 4, 9)), sig_4D),
    std::make_shared<JacobianFactor>(KeyVector{7, 9, 11}, VerticalBlockMatrix(Dims{2, 2, 2, 1}, Ab.block(8, 4, 4, 7)), sig_4D),
    std::make_shared<JacobianFactor>(KeyVector{11}, VerticalBlockMatrix(Dims{2, 1}, Ab.block(12, 8, 2, 3)), sig_2D)};

  // extract the dense matrix for the graph
  Matrix actualDense = factors.augmentedJacobian();
  EXPECT(assert_equal(2.0 * Ab, actualDense));

  // Expected augmented matrix, both GaussianConditional (first 6 rows) and remaining factor (next 4 rows)
  // clang-format off
  Eigen::Matrix<double, 10, 11> R = 2.0 * Eigen::Matrix<double, 10, 11>{
    {-12.1244,  -5.1962,  -5.2786,  -8.6603, -10.5573,  -5.9385, -11.3820,  -7.2581,  -8.7427, -13.4440,  -5.3611},
    {0.,   4.6904,   5.0254,   5.5432,   5.5737,   3.0153,  -3.0153,  -3.5635,  -3.9290,  -2.7412,   2.1625},
    {0.,       0., -13.8160,  -8.7166, -10.2245,  -8.8666,  -8.7632,  -5.2544,  -6.9192, -10.5537,  -9.3250},
    {0.,       0.,       0.,   6.5033,  -1.1453,   1.3179,   2.5768,   5.5503,   3.6524,   1.3491,  -2.5676},
    {0.,       0.,       0.,       0.,  -9.6242,  -2.1148,  -9.3509, -10.5846,  -3.5366,  -6.8561,  -3.2277},
    {0.,       0.,       0.,       0.,       0.,   9.7887,   4.3551,   5.7572,   2.7876,   0.1611,   1.1769},
    {0.,       0.,       0.,       0.,       0.,       0., -11.1139,  -0.6521,  -2.1943,  -7.5529,  -0.9081},
    {0.,       0.,       0.,       0.,       0.,       0.,       0.,  -4.6479,  -1.9367,  -6.5170,  -3.7685},
    {0.,       0.,       0.,       0.,       0.,       0.,       0.,       0.,   8.2503,   3.3757,   6.8476},
    {0.,       0.,       0.,       0.,       0.,       0.,       0.,       0.,       0.,  -5.7095,  -0.0090}};
  // clang-format on

  GaussianConditional expectedFragment(KeyVector{3,5,7,9,11}, 3,
                                       VerticalBlockMatrix(Dims{2, 2, 2, 2, 2, 1}, R.topRows(6)),
                                       noiseModel::Unit::Create(6));

  // Eliminate (3 frontal variables, 6 scalar columns) using QR !!!!
  GaussianFactorGraph::EliminationResult actual = EliminateQR(factors, Ordering{3, 5, 7});
  const JacobianFactor &actualJF = dynamic_cast<const JacobianFactor&>(*actual.second);

  EXPECT(assert_equal(expectedFragment, *actual.first, 0.001));
  EXPECT_LONGS_EQUAL(6, actual.first->matrixObject().matrix().rows());
  EXPECT_LONGS_EQUAL(11, actual.first->matrixObject().matrix().cols());
  EXPECT_LONGS_EQUAL(size_t(2), actualJF.keys().size());
  EXPECT(assert_equal(Key(9), actualJF.keys()[0]));
  EXPECT(assert_equal(Key(11), actualJF.keys()[1]));
  EXPECT(assert_equal(Matrix(R.block(6, 6, 4, 2)), actualJF.getA(actualJF.begin()), 0.001));
  EXPECT(assert_equal(Matrix(R.block(6, 8, 4, 2)), actualJF.getA(actualJF.begin()+1), 0.001));
  EXPECT(assert_equal(Vector(R.col(10).segment(6, 4)), actualJF.getb(), 0.001));
  EXPECT(assert_equal(*noiseModel::Diagonal::Sigmas(Vector4::Ones()), *actualJF.get_model(), 0.001));
}

/* ************************************************************************* */
TEST ( JacobianFactor, constraint_eliminate1 )
{
  // construct a linear constraint
  Vector v(2); v(0)=1.2; v(1)=3.4;
  JacobianFactor lc(1, I_2x2, v, noiseModel::Constrained::All(2));

  // eliminate it
  pair<GaussianConditional::shared_ptr, JacobianFactor::shared_ptr>
    actual = lc.eliminate(Ordering{1});

  // verify linear factor is a null ptr
  EXPECT(actual.second->empty());

  // verify conditional Gaussian
  Vector sigmas = Vector2(0.0, 0.0);
  GaussianConditional expCG(1, v, I_2x2, noiseModel::Diagonal::Sigmas(sigmas));
  EXPECT(assert_equal(expCG, *actual.first));
}

/* ************************************************************************* */
TEST ( JacobianFactor, constraint_eliminate2 )
{
  // Construct a linear constraint
  // RHS
  Vector b(2); b(0)=3.0; b(1)=4.0;

  // A1 - invertible
  Matrix2 A1{{2, 4}, {2, 1}};

  // A2 - not invertible
  Matrix2 A2{{2, 4}, {2, 4}};

  JacobianFactor lc(1, A1, 2, A2, b, noiseModel::Constrained::All(2));

  // eliminate x and verify results
  pair<GaussianConditional::shared_ptr, JacobianFactor::shared_ptr>
    actual = lc.eliminate(Ordering{1});

  // LF should be empty
  // It's tricky to create Eigen matrices that are only zero along one dimension
  Matrix m(1,2);
  Matrix Aempty = m.topRows(0);
  Vector bempty = m.block(0,0,0,1);
  JacobianFactor expectedLF(2, Aempty, bempty, noiseModel::Constrained::All(0));
  EXPECT(assert_equal(expectedLF, *actual.second));

  // verify CG
  Matrix2 R{{1, 2}, {0, 1}};
  Matrix2 S{{1, 2}, {0, 0}};
  Vector d = Vector2(3.0, 0.6666);
  Vector sigmas = Vector2(0.0, 0.0);
  GaussianConditional expectedCG(1, d, R, 2, S, noiseModel::Diagonal::Sigmas(sigmas));
  EXPECT(assert_equal(expectedCG, *actual.first, 1e-4));
}

/* ************************************************************************* */
// Splitting a mixed constraint copies only the active frontal rows and blocks.
TEST(JacobianFactor, SplitConditionalActiveView) {
  Matrix backing(6, 5);
  backing << 9, 1, 2, 3, 5,
             9, 0, 1, 4, 6,
             9, 0, 0, 7, 8,
             Matrix::Constant(3, 5, 9);
  VerticalBlockMatrix blocks(Dims{1, 2, 1, 1}, backing);
  blocks.firstBlock() = 1;
  blocks.rowEnd() = 3;
  JacobianFactor factor(KeyVector{1, 2}, std::move(blocks),
                        noiseModel::Constrained::MixedSigmas(Vector3{0, 2, 0}));

  const auto conditional = factor.splitConditional(1);
  EXPECT(conditional->keys() == (KeyVector{1, 2}));
  EXPECT_LONGS_EQUAL(1, conditional->nrFrontals());
  EXPECT(assert_equal(Matrix(backing.block(0, 1, 2, 4)),
                      Matrix(conditional->matrixObject().full())));
  EXPECT_LONGS_EQUAL(2, conditional->matrixObject().matrix().rows());
  EXPECT_LONGS_EQUAL(4, conditional->matrixObject().matrix().cols());
  EXPECT(conditional->isConstrained());
  EXPECT(assert_equal(Vector2{0, 2}, conditional->get_model()->sigmas()));

  EXPECT(factor.keys() == KeyVector{2});
  EXPECT(assert_equal(Matrix(backing.block(2, 3, 1, 2)),
                      Matrix(factor.matrixObject().full())));
  EXPECT(assert_equal(backing, factor.matrixObject().matrix()));
  EXPECT(factor.isConstrained());
  EXPECT(assert_equal(Vector1{0}, factor.get_model()->sigmas()));
}

/* ************************************************************************* */
// An overdetermined system produces the expected square conditional.
TEST(JacobianFactor, OverdeterminedEliminate) {
  Matrix Ab(9, 4);
  Ab << 0, 1, 0, 0,  //
      0, 0, 1, 0,    //
      Matrix74::Ones();

  // Call Gaussian version
  Vector9 sigmas = Vector9::Ones();
  SharedDiagonal diagonal = noiseModel::Diagonal::Sigmas(sigmas);

  JacobianFactor factor(0, Ab.leftCols(3), Ab.col(3), diagonal);
  GaussianFactorGraph::EliminationResult actual = factor.eliminate(Ordering{0});

  Matrix34 expectedRd{{-2.64575131, -2.64575131, -2.64575131, -2.64575131},
                      {0.0, -1, 0, 0},
                      {0.0, 0.0, -1, 0}};
  GaussianConditional expectedConditional(0, expectedRd.col(3), expectedRd.leftCols(3),
                                          noiseModel::Unit::Create(3));
  EXPECT(assert_equal(expectedConditional, *actual.first, 1e-4));
  EXPECT(actual.second->empty());
}

/* ************************************************************************* */
TEST(JacobianFactor, updateHessianWithColumnRangeOnlyUpdatesSpecifiedBlocks) {
  const double tol = 0;

  // Create a simple 2x2 JacobianFactor on keys 0 and 1
  // A0 is 2x2 matrix for key 0, A1 is 2x2 matrix for key 1, b is 2x1 vector
  Matrix A0{{1, 2}, {3, 4}};
  Matrix A1{{5, 6}, {7, 8}};
  Vector b = Vector2(1, 2);

  JacobianFactor factor(0, A0, 1, A1, b);

  // Destination matrix: 3 blocks (key 0: size 2, key 1: size 2, RHS: size 1)
  KeyVector infoKeys{0, 1};
  Dims dims{2, 2, 1};

  // Initialize to zero
  SymmetricBlockMatrix info(dims);
  info.setZero();

  // Update only block column 0 (first variable)
  factor.updateHessian(infoKeys, &info, 0, 1);

  // Block 0 (diagonal for key 0) should be updated (non-zero)
  // The diagonal block should be A0'*A0
  Matrix expected_G00 = A0.transpose() * A0;
  Matrix block0 = info.diagonalBlock(0);
  EXPECT(assert_equal(expected_G00, block0, tol));

  // Block 1 (diagonal for key 1) should still be zero
  Matrix block1 = info.diagonalBlock(1);
  Matrix expected_zero_2x2 = Matrix::Zero(2, 2);
  EXPECT(assert_equal(expected_zero_2x2, block1, tol));

  // Block 2 (RHS) should still be zero
  Matrix block2 = info.diagonalBlock(2);
  Matrix expected_zero_1x1 = Matrix::Zero(1, 1);
  EXPECT(assert_equal(expected_zero_1x1, block2, tol));

  // Off-diagonal block (0,1) should still be zero
  // Note: aboveDiagonalBlock gets the upper triangular part
  Matrix block01 = info.aboveDiagonalBlock(0, 1);
  EXPECT(assert_equal(expected_zero_2x2, block01, tol));

  // Now update block column 1
  factor.updateHessian(infoKeys, &info, 1, 2);

  // Block 1 should now be updated (A1'*A1)
  Matrix expected_G11 = A1.transpose() * A1;
  EXPECT(assert_equal(expected_G11, info.diagonalBlock(1), tol));

  // Off-diagonal block (0,1) should now be updated (A0'*A1)
  Matrix expected_G01 = A0.transpose() * A1;
  EXPECT(assert_equal(expected_G01, info.aboveDiagonalBlock(0, 1), tol));

  // Block 2 (RHS) should still be zero (not updated yet)
  EXPECT(assert_equal(expected_zero_1x1, info.diagonalBlock(2), tol));

  // Finally update the RHS column
  factor.updateHessian(infoKeys, &info, 2, 3);

  // Now verify the full matrix matches what we'd get from a full update
  SymmetricBlockMatrix infoFull(dims);
  infoFull.setZero();
  factor.updateHessian(infoKeys, &infoFull);

  EXPECT(assert_equal(Matrix(infoFull.selfadjointView()),
                      Matrix(info.selfadjointView()), tol));
}

/* ************************************************************************* */
namespace qr_pivots {

// Identical columns must not yield a conditional with a roundoff-sized pivot.
TEST(JacobianFactor, QRDependentColumns) {
  GaussianFactorGraph graph;
  graph.emplace_shared<JacobianFactor>(
      0, Matrix{{1., 1.}, {2., 2.}, {3., 3.}}, Vector3::Zero());
  CHECK_EXCEPTION(EliminateQR(graph, Ordering{0}), IndeterminateSystemException);
}

// Column units, diagonal signs, and Gaussian whitening preserve a valid solve.
TEST(JacobianFactor, QRColumnScales) {
  const Vector2 expected{2., -3.};
  for (double scale : {1e-100, 1., 1e100}) {
    const Matrix A{{-scale, 0.}, {0., 2. / scale}, {0., -1. / scale}};
    GaussianFactorGraph graph;
    graph.emplace_shared<JacobianFactor>(
        0, A, A * expected, noiseModel::Diagonal::Sigmas(Vector3{2., 3., 4.}));
    const auto conditional = EliminateQR(graph, Ordering{0}).first;
    EXPECT(assert_equal(expected, conditional->solve(VectorValues{}).at(0)));
  }
}

// QR retains weak directions that would be lost in normal equations.
TEST(JacobianFactor, QRWeakFullRankColumns) {
  const Matrix A{{1., 1.}, {0., 1e-12}, {0., 0.}};
  const Vector2 expected{1., -2.};
  GaussianFactorGraph graph;
  graph.emplace_shared<JacobianFactor>(0, A, A * expected);
  const auto conditional = EliminateQR(graph, Ordering{0}).first;
  EXPECT(assert_equal(expected, conditional->solve(VectorValues{}).at(0)));
}

}  // namespace qr_pivots
/* ************************************************************************* */

int main() { TestResult tr; return TestRegistry::runAllTests(tr);}
/* ************************************************************************* */
