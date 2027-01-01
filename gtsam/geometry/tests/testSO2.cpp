/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testSO2.cpp
// Tests the functions shared by the exponential maps of SE(2) and Sim(2).
// Author: Eaindray Iscoding

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/VectorSpace.h>
#include <gtsam/geometry/SO2.h>

#include <cmath>

using namespace gtsam;
using so2::Complex;

/* ************************************************************************* */
// The matrices multiply like complex numbers.
TEST(SO2, ToMatrix) {
  const Complex z(0.3, -0.8), w(-1.2, 0.5);
  EXPECT(assert_equal(Matrix2{{0.3, 0.8}, {-0.8, 0.3}}, so2::toMatrix(z)));
  const Matrix2 product = so2::toMatrix(z) * so2::toMatrix(w);
  EXPECT(assert_equal(product, so2::toMatrix(z * w), 1e-15));
}

/* ************************************************************************* */
namespace power_series {

// Zero, tiny, and large angles, and angles on both sides of the cutoffs.
constexpr double kAngles[] = {0.0,  1e-12, -1e-9, 1e-7, -1e-5,
                              0.01, 0.099, 0.101, 0.49, 0.51,
                              -1.5, 1.6,   -3.1,  M_PI, 5.0};

// Evaluates 1/n! + z/(n+1)! + z^2/(n+2)! + ..., which is phi1 or phi2.
Complex series(const Complex& z, int n) {
  Complex sum = 1.0;
  for (int k = 60; k > n; --k) sum = 1.0 + sum * z / static_cast<double>(k);
  return sum / std::tgamma(n + 1.0);
}

// Both kinds of coefficients agree with the power series.
TEST(SO2, Coefficients) {
  for (const double theta : kAngles) {
    for (const double lambda : {0.0, 1e-8, -0.02, 0.3, -1.5}) {
      const Complex z(lambda, theta);
      const so2::Coefficients actual = so2::coefficients(z);
      EXPECT(std::abs(actual.phi1 - series(z, 1)) < 1e-14);
      EXPECT(std::abs(actual.phi2 - series(z, 2)) < 5e-14);
    }
    const Complex z(0.0, theta);
    const so2::Coefficients actual =
        so2::coefficients(theta, std::cos(theta), std::sin(theta));
    EXPECT(std::abs(actual.phi1 - series(z, 1)) < 2e-15);
    EXPECT(std::abs(actual.phi2 - series(z, 2)) < 2e-15);
  }
}

// The inverse coefficients are 1 / phi1 and -phi2 / phi1.
TEST(SO2, InverseCoefficients) {
  for (const double theta : kAngles) {
    const Complex z(0.0, theta), inverse = 1.0 / series(z, 1);
    const so2::Coefficients actual =
        so2::inverseCoefficients(theta, std::cos(theta), std::sin(theta));
    EXPECT(std::abs(actual.phi1 - inverse) < 1e-14);
    EXPECT(std::abs(actual.phi2 + series(z, 2) * inverse) < 1e-14);
  }
}

}  // namespace power_series
/* ************************************************************************* */

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
