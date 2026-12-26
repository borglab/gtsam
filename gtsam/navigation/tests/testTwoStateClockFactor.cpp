/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testTwoStateClockFactor.cpp checks receiver clock process factors.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/navigation/TwoStateClockFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <array>
#include <limits>
#include <stdexcept>
#include <type_traits>

using namespace gtsam;

/* ************************************************************************* */
namespace two_state_clock_factor_tests {

using symbol_shorthand::B;
using symbol_shorthand::C;
using symbol_shorthand::D;
using symbol_shorthand::X;

static_assert(std::is_same_v<TwoStateClockFactor::shared_ptr,
                             std::shared_ptr<TwoStateClockFactor>>);
static_assert(std::is_same_v<TwoStateClockFactorScalar::shared_ptr,
                             std::shared_ptr<TwoStateClockFactorScalar>>);

// Both state layouts implement the same transition and analytic Jacobians.
TEST(TwoStateClockFactor, ResidualAndJacobians) {
  const auto model = noiseModel::Unit::Create(2);
  const double deltaTime = 2.0;
  const TwoStateClockFactor vectorFactor(C(0), C(1), deltaTime, model);
  const TwoStateClockFactorScalar scalarFactor(B(0), D(0), B(1), D(1),
                                               deltaTime, model);
  const Vector2 previous{1e-6, 3e-9};
  const Vector2 predicted{1.006e-6, 3e-9};
  const Vector2 current{1.007e-6, 5e-9};
  EXPECT(assert_equal(Vector::Zero(2).eval(),
                      vectorFactor.evaluateError(previous, predicted), 1e-20));
  const Vector expected = Vector2{1e-9, 2e-9};
  EXPECT(assert_equal(expected, vectorFactor.evaluateError(previous, current),
                      1e-20));
  EXPECT(assert_equal(expected,
                      scalarFactor.evaluateError(previous(0), previous(1),
                                                 current(0), current(1)),
                      1e-20));

  Values values;
  values.insert(C(0), previous);
  values.insert(C(1), current);
  values.insert(B(0), previous(0));
  values.insert(D(0), previous(1));
  values.insert(B(1), current(0));
  values.insert(D(1), current(1));
  EXPECT_CORRECT_FACTOR_JACOBIANS(vectorFactor, values, 1e-6, 1e-9);
  EXPECT_CORRECT_FACTOR_JACOBIANS(scalarFactor, values, 1e-6, 1e-9);
}

// The correlated process survives whitening at seconds-based oscillator scales.
TEST(TwoStateClockFactor, ProcessCovariance) {
  const double deltaTime = 2.0;
  const double biasDensity = 1e-19, driftDensity = 4e-19;
  const TwoStateClockFactor vectorFactor(C(0), C(1), deltaTime, biasDensity,
                                         driftDensity);
  const auto scalarFactor = TwoStateClockFactorScalar::FromAllan(
      B(0), D(0), B(1), D(1), deltaTime, 2.0 * biasDensity,
      driftDensity / (2.0 * M_PI * M_PI));
  const Matrix2 expected{{2e-19 + 32e-19 / 3.0, 8e-19}, {8e-19, 8e-19}};
  for (const auto& model :
       {vectorFactor.noiseModel(), scalarFactor.noiseModel()}) {
    const auto gaussian =
        std::dynamic_pointer_cast<noiseModel::Gaussian>(model);
    CHECK(gaussian);
    EXPECT(assert_equal(Matrix(expected / 1e-19),
                        Matrix(gaussian->covariance() / 1e-19), 1e-12));
  }
  const Vector2 residual{1e-9, -2e-9};
  const double expectedSquaredError =
      residual.dot(expected.ldlt().solve(residual));
  DOUBLES_EQUAL(expectedSquaredError,
                scalarFactor.noiseModel()->squaredMahalanobisDistance(residual),
                1e-12);

  const Vector2 previous{1e-6, 3e-9};
  const Vector2 current{previous(0) + deltaTime * previous(1) + residual(0),
                        previous(1) + residual(1)};
  Values values;
  values.insert(C(0), previous);
  values.insert(C(1), current);
  values.insert(B(0), previous(0));
  values.insert(D(0), previous(1));
  values.insert(B(1), current(0));
  values.insert(D(1), current(1));
  DOUBLES_EQUAL(0.5 * expectedSquaredError, vectorFactor.error(values), 1e-12);
  DOUBLES_EQUAL(0.5 * expectedSquaredError, scalarFactor.error(values), 1e-12);
}

// Deterministic drift can use an explicit constraint, and duplicate keys or
// bad models fail early.
TEST(TwoStateClockFactor, InvalidInputs) {
  const auto model = noiseModel::Constrained::All(2);
  CHECK_EXCEPTION(TwoStateClockFactor(C(0), C(0), 1.0, model),
                  std::invalid_argument);
  CHECK_EXCEPTION(TwoStateClockFactor(C(0), C(0), 1.0, 1e-19, 4e-19),
                  std::invalid_argument);
  CHECK_EXCEPTION(
      TwoStateClockFactor::FromAllan(C(0), C(0), 1.0, 2e-19, 1e-20),
      std::invalid_argument);
  CHECK_EXCEPTION(
      TwoStateClockFactorScalar(B(0), D(0), B(1), D(0), 1.0, model),
      std::invalid_argument);
  CHECK_EXCEPTION(
      TwoStateClockFactorScalar(B(0), D(0), B(0), D(1), 1.0, 1e-19, 4e-19),
      std::invalid_argument);
  CHECK_EXCEPTION(TwoStateClockFactorScalar::FromAllan(B(0), B(0), B(1), D(1),
                                                       1.0, 2e-19, 1e-20),
                  std::invalid_argument);
  for (double interval : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                          std::numeric_limits<double>::quiet_NaN()}) {
    CHECK_EXCEPTION(TwoStateClockFactor(C(0), C(1), interval, model),
                    std::invalid_argument);
    CHECK_EXCEPTION(TwoStateClockFactor::FromAllan(C(0), C(1), interval,
                                                   2e-19, 1e-20),
                    std::invalid_argument);
  }
  CHECK_EXCEPTION(TwoStateClockFactor(C(0), C(1), 1.0, nullptr),
                  std::invalid_argument);
  CHECK_EXCEPTION(TwoStateClockFactorScalar(B(0), D(0), B(1), D(1), 1.0,
                                            noiseModel::Unit::Create(1)),
                  std::invalid_argument);
  CHECK_EXCEPTION(
      TwoStateClockFactorScalar(B(0), D(0), B(1), D(1), 1.0, 1e-19, 0.0),
      std::invalid_argument);
  CHECK_EXCEPTION(TwoStateClockFactor(C(0), C(1), 1.0, -1e-19, 4e-19),
                  std::invalid_argument);
  CHECK_EXCEPTION(
      TwoStateClockFactor::FromAllan(C(0), C(1), 1.0, -2e-19, 1e-20),
      std::invalid_argument);
  CHECK_EXCEPTION(TwoStateClockFactorScalar::FromAllan(B(0), D(0), B(1), D(1),
                                                       1.0, 2e-19, 0.0),
                  std::invalid_argument);
  const TwoStateClockFactor constrained(C(0), C(1), 1.0, model);
  EXPECT(constrained.noiseModel()->isConstrained());
  const TwoStateClockFactor integratedDrift(C(0), C(1), 1.0, 0.0, 4e-19);
  EXPECT(integratedDrift.noiseModel()->whiten(Vector2{1e-9, 1e-9}).allFinite());
}

// Upstream pseudorange batches anchor scalar bias and predict an unobserved
// epoch across unequal intervals.
TEST(TwoStateClockFactor, PseudorangeClockChain) {
  const Point3 receiver{0.0, 0.0, 0.0};
  const gnss::Pseudorange code(Point3{10.0, 0.0, 0.0});
  const double initialBias = 1e-7, drift = 2e-8;
  const std::array<double, 3> times{0.0, 1.0, 3.5};
  NonlinearFactorGraph graph;
  graph.addPrior(X(0), receiver, noiseModel::Isotropic::Sigma(3, 0.1));
  Values initial;
  initial.insert(X(0), receiver);
  for (size_t epoch = 0; epoch < times.size(); ++epoch) {
    initial.insert(B(epoch), 0.0);
    initial.insert(D(epoch), 0.0);
    if (epoch < 2) {
      PseudorangeFactor measurement(X(0), B(epoch));
      measurement.add(code, code(receiver, initialBias + times[epoch] * drift),
                      0.2);
      graph.add(measurement);
    }
    if (epoch > 0) {
      graph.emplace_shared<TwoStateClockFactorScalar>(
          B(epoch - 1), D(epoch - 1), B(epoch), D(epoch),
          times[epoch] - times[epoch - 1], 1e-19, 4e-19);
    }
  }

  const Values result = GaussNewtonOptimizer(graph, initial).optimize();
  for (size_t epoch = 0; epoch < times.size(); ++epoch) {
    DOUBLES_EQUAL(initialBias + times[epoch] * drift,
                  result.at<double>(B(epoch)), 1e-14);
    DOUBLES_EQUAL(drift, result.at<double>(D(epoch)), 1e-14);
  }
}

}  // namespace two_state_clock_factor_tests
/* ************************************************************************* */

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}
