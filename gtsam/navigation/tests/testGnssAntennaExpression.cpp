/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/navigation/GnssAntennaExpression.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/factorTesting.h>

using namespace gtsam;
using symbol_shorthand::L;
using symbol_shorthand::N;
using symbol_shorthand::V;
using symbol_shorthand::X;

namespace {
using Code = DoubleDifferencePseudorangeFactorArm;
using Phase = DoubleDifferenceCarrierPhaseFactorArm;
using Rate = SingleDifferenceDopplerFactorArm;
const Point3 arm(0.5, -0.4, 1.2);
const Vector3 omega(0.15, 0.1, 0.3);
constexpr auto mode = gnss::ClockElimination::Projection;
}  // namespace

// A fixed offset must not introduce an expression, lookup or extra factor.
static_assert(
    std::is_same_v<Code, decltype(gnss::positionBatch<Code>(X(0), arm, mode))>);
static_assert(std::is_same_v<
              Phase, decltype(gnss::positionBatch<Phase>(X(0), arm, mode))>);
static_assert(std::is_same_v<Rate, decltype(gnss::dopplerBatch(X(0), V(0), arm,
                                                               omega, mode))>);

/* ************************************************************************* */
// An empty batch needs no state. Reusing an ambiguity adds only one column.
TEST(GnssAntennaExpression, BatchKeys) {
  auto phase = gnss::positionBatch<Phase>(X(0), L(0), mode);
  const Values empty;
  EXPECT_DOUBLES_EQUAL(0.0, phase.error(empty), 1e-12);
  EXPECT(phase.linearize(empty) != nullptr);
  const Point3 sat(2e7, 0, 0);
  const gnss::DifferencedCarrierPhase cp(.19, Point3::Zero(), sat, sat);
  phase.add(N(0), cp, 0.0);
  phase.add(N(0), cp, 1.0);
  EXPECT(phase.size() == 3);
  EXPECT(phase.keys().back() == N(0));
  EXPECT(phase.dim() == 2);
}

/* ************************************************************************* */
// The same adapter also accepts batches with explicit clock keys.
TEST(GnssAntennaExpression, ExplicitClocks) {
  const Point3 sat(2e7, 1e7, 2e7);
  const Pose3 pose(Rot3::Ypr(.2, .3, -.1), Point3(1, 2, 3));
  const auto position = transformFrom(Pose3_(X(0)), Point3_(L(0)));
  const auto speed =
      Vector3_(V(0)) +
      rotate(rotation(Pose3_(X(0))), cross(Point3_(omega), Point3_(L(0))));
  ExpressionInputFactor code(PseudorangeFactor(X(0), N(0)), X(0), position);
  ExpressionInputFactor phase(CarrierPhaseFactor(X(0), N(0)), X(0), position);
  ExpressionInputFactor rate(DopplerFactor(V(0), N(0), N(1), 1.), V(0), speed);
  code.add(gnss::Pseudorange{sat, 0.}, 2e7);
  phase.add(N(2), gnss::CarrierPhase(.19, sat, 0.), 2e7);
  rate.add(gnss::RangeRate(sat, Vector3(0, 1000, 500), pose.transformFrom(arm)),
           1.);
  Values states;
  states.insert(X(0), pose);
  states.insert(L(0), arm);
  states.insert(V(0), Vector3(1, 2, 3));
  for (int i = 0; i < 3; ++i) states.insert(N(i), 0.);
  EXPECT_CORRECT_FACTOR_JACOBIANS(code, states, 1e-3, 5e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(phase, states, 1e-3, 5e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(rate, states, 1e-4, 1e-5);
}

// The estimated offset must reproduce fixed-arm batches at its true value.
TEST(GnssAntennaExpression, ProjectedBatches) {
  const auto huber = noiseModel::mEstimator::Huber::Create(
      1.345, noiseModel::mEstimator::Base::Scalar);
  const Pose3 pose(Rot3::Ypr(.7, .1, -.2), Point3(100, 20, 10));
  const Vector3 velocity(3, -1, 2);
  const Point3 position = pose.transformFrom(arm);
  const Vector3 speed = velocity + pose.rotation().rotate(omega.cross(arm));
  Values values;
  values.insert(X(0), pose);
  values.insert(V(0), velocity);
  values.insert(L(0), arm);

  auto code = gnss::positionBatch<Code>(X(0), L(0), mode, huber);
  auto phase = gnss::positionBatch<Phase>(X(0), L(0), mode, huber);
  auto rate = gnss::dopplerBatch(X(0), V(0), L(0), omega, mode, huber);
  Code fixedCode(X(0), gnss::LeverArm(arm), mode, huber);
  Phase fixedPhase(X(0), gnss::LeverArm(arm), mode, huber);
  Rate fixedRate(X(0), V(0), gnss::LeverArm(arm, omega), mode, huber);
  auto append = [&](size_t i, double outlier) {
    const Point3 sat(2e7 * std::cos(i), 2e7 * std::sin(i),
                     1.5e7 * std::cos(.6 * i));
    const gnss::DifferencedPseudorange pr(Point3::Zero(), sat, sat);
    const gnss::DifferencedCarrierPhase cp(.19, Point3::Zero(), sat, sat);
    const gnss::RangeRate rr(sat, Vector3(0, 1000, 500), position);
    values.insert(N(i), double(i));
    const double sigma = .2 + .03 * i;
    code.add(pr, pr(position) + 4, sigma);
    fixedCode.add(pr, pr(position) + 4, sigma);
    phase.add(N(i), cp, cp(position, i) + 2 + outlier, sigma);
    fixedPhase.add(N(i), cp, cp(position, i) + 2 + outlier, sigma);
    rate.add(rr, rr(speed, 0) + 5 + outlier, sigma);
    fixedRate.add(rr, rr(speed, 0) + 5 + outlier, sigma);
  };
  for (size_t i = 0; i < 8; ++i) append(i, 0.0);
  // Numerical differences of whitened residuals assume constant weights.
  EXPECT_CORRECT_FACTOR_JACOBIANS(code, values, 1e-3, 5e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(phase, values, 1e-3, 5e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(rate, values, 1e-5, 1e-6);

  // With an outlier, compare the actual IRLS steps to the fixed-arm factors.
  append(8, 5.0);
  auto compare = [&](const NoiseModelFactor& fixed,
                     const NoiseModelFactor& estimated) {
    EXPECT(assert_equal(fixed.unwhitenedError(values),
                        estimated.unwhitenedError(values), 1e-9));
    EXPECT_DOUBLES_EQUAL(fixed.error(values), estimated.error(values), 1e-9);
    const auto a =
        std::dynamic_pointer_cast<JacobianFactor>(fixed.linearize(values));
    const auto b =
        std::dynamic_pointer_cast<JacobianFactor>(estimated.linearize(values));
    EXPECT(assert_equal(Vector(a->getb()), Vector(b->getb()), 1e-9));
    for (Key key : fixed.keys())
      EXPECT(assert_equal(Matrix(a->getA(key)), Matrix(b->getA(key)), 1e-9));
  };
  compare(fixedCode, code);
  compare(fixedPhase, phase);
  compare(fixedRate, rate);
  NonlinearFactorGraph graph;
  graph.add(code);
  graph.addPrior(X(0), pose, noiseModel::Isotropic::Sigma(6, 1e-4));
  Values initial;
  initial.insert(X(0), pose);
  initial.insert(L(0), Point3(0, 0, 0));
  const auto result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(arm, result.at<Point3>(L(0)), 1e-5));
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
