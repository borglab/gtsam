/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)
 *
 * See LICENSE for the license information
 * -------------------------------------------------------------------------- */

/**
 * @file testWnoaAugmentedPoint.cpp
 * @brief Tests WNOA motion factors and Gaussian process interpolation with
 * AugmentedPoint positions.
 * @author Oluwatodimu Afolayan
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/constrained/AugmentedLagrangianOptimizer.h>
#include <gtsam/constrained/QcqpProblem.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/WnoaFactor.h>
#include <gtsam/nonlinear/WnoaFactorGraph.h>
#include <gtsam/nonlinear/WnoaInterpFactor.h>
#include <gtsam/nonlinear/WnoaInterpolator.h>
#include <gtsam/nonlinear/factorTesting.h>
#include <gtsam_unstable/geometry/AugmentedPoint.h>
#include <gtsam_unstable/nonlinear/WnoaQcqpMotionFactor.h>
#include <gtsam_unstable/slam/KnownLandmarkSquaredRangeFactor.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

using namespace gtsam;
using symbol_shorthand::P;
using symbol_shorthand::V;

/* ************************************************************************* */
namespace wnoa_fixture {

using Point = AugmentedPoint<3>;

// Anisotropic power spectral density, so that each axis is weighted
// differently.
Vector3 fixturePsd() { return {0.2, 0.5, 1.5}; }

// Knots of one interval, deliberately not starting at t = 0.
const double kT0 = 1.0, kT1 = 1.4, kDt = kT1 - kT0;
StateData fixtureLeft() { return {P(0), V(0), kT0}; }
StateData fixtureRight() { return {P(1), V(1), kT1}; }
Vector3 fixtureP0() { return {1.0, -2.0, 3.0}; }
Vector3 fixtureV0() { return {0.5, -0.25, 0.75}; }
Vector3 fixtureP1() { return {1.3, -1.7, 2.8}; }
Vector3 fixtureV1() { return {0.25, 0.1, 0.5}; }

// Knot values with positions stored as AugmentedPoint<3>.
Values knotValues(const Vector3& p0 = fixtureP0(),
                  const Vector3& v0 = fixtureV0(),
                  const Vector3& p1 = fixtureP1(),
                  const Vector3& v1 = fixtureV1()) {
  Values values;
  values.insert(fixtureLeft().pose, Point(p0));
  values.insert(fixtureLeft().velocity, v0);
  values.insert(fixtureRight().pose, Point(p1));
  values.insert(fixtureRight().velocity, v1);
  return values;
}

// Discrete WNOA covariance over [position; velocity] for a step dt, with the
// axes of each block ordered as in the factor residual.
Matrix6 wnoaCovariance(double dt, const Vector3& psd) {
  Matrix6 Q = Matrix6::Zero();
  for (int i = 0; i < 3; ++i) {
    Q(i, i) = psd(i) * dt * dt * dt / 3.0;
    Q(i, i + 3) = Q(i + 3, i) = psd(i) * dt * dt / 2.0;
    Q(i + 3, i + 3) = psd(i) * dt;
  }
  return Q;
}

// WNOA conditional mean of a vector space: the cubic Hermite interpolant of
// the knot positions and velocities, evaluated at offset s from the left knot.
std::pair<Vector3, Vector3> conditionalMean(double s, const Vector3& p0,
                                            const Vector3& v0,
                                            const Vector3& p1,
                                            const Vector3& v1) {
  const double u = s / kDt, u2 = u * u, u3 = u2 * u;
  const Vector3 position = (2 * u3 - 3 * u2 + 1) * p0 +
                           (u3 - 2 * u2 + u) * kDt * v0 +
                           (-2 * u3 + 3 * u2) * p1 + (u3 - u2) * kDt * v1;
  const Vector3 velocity = (6 * u2 - 6 * u) / kDt * p0 +
                           (3 * u2 - 4 * u + 1) * v0 +
                           (-6 * u2 + 6 * u) / kDt * p1 +
                           (3 * u2 - 2 * u) * v1;
  return {position, velocity};
}

// Squared-range factor on an interpolated position key.
std::shared_ptr<KnownLandmarkSquaredRangeFactor<Point>> rangeFactor(
    Key key, const Vector3& landmark, double range, double sigma) {
  return std::make_shared<KnownLandmarkSquaredRangeFactor<Point>>(
      key, landmark, range, noiseModel::Isotropic::Sigma(1, sigma));
}

// Interpolation of the fixture interval at time t.
Interpolator<Point>::PoseVel interpolate(const Interpolator<Point>& interpolator,
                                         double t) {
  return interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Point>(Point(fixtureP0()), fixtureV0(), kT0),
      TimestampedPoseVelocity<Point>(Point(fixtureP1()), fixtureV1(), kT1), t);
}

// Calls the explicitly instantiated Interpolator<AugmentedPoint<N>> at an
// interior time and returns the error against the WNOA conditional mean.
template <int N>
double instantiationError() {
  using PointN = AugmentedPoint<N>;
  using VectorN = Eigen::Matrix<double, N, 1>;
  const VectorN p0 = fixtureP0().head<N>(), v0 = fixtureV0().head<N>();
  const VectorN p1 = fixtureP1().head<N>(), v1 = fixtureV1().head<N>();
  const Interpolator<PointN> interpolator(fixturePsd().head<N>());
  const auto [pose, vel] = interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<PointN>(PointN(p0), v0, kT0),
      TimestampedPoseVelocity<PointN>(PointN(p1), v1, kT1), kT0 + 0.15);
  Vector3 pad0 = Vector3::Zero(), pad1 = Vector3::Zero();
  Vector3 padv0 = Vector3::Zero(), padv1 = Vector3::Zero();
  pad0.head<N>() = p0;
  pad1.head<N>() = p1;
  padv0.head<N>() = v0;
  padv1.head<N>() = v1;
  const auto [position, velocity] =
      conditionalMean(0.15, pad0, padv0, pad1, padv1);
  return (pose.vector() - position.head<N>()).norm() +
         (vel - velocity.head<N>()).norm();
}

// Verifies that the explicit Interpolator<AugmentedPoint<2>> and
// Interpolator<AugmentedPoint<3>> instantiations link and interpolate.
TEST(WnoaAugmentedPoint, InterpolatorInstantiations) {
  EXPECT_DOUBLES_EQUAL(0.0, instantiationError<2>(), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.0, instantiationError<3>(), 1e-12);
}

// Verifies that a motion factor built from StateData uses its keys and time
// step, and that a constant-velocity trajectory has zero residual and error.
TEST(WnoaAugmentedPoint, MotionFromStateData) {
  const WnoaMotionFactor<Point> factor(fixtureLeft(), fixtureRight(),
                                       fixturePsd());
  EXPECT(factor.keys() ==
         KeyVector({fixtureLeft().pose, fixtureLeft().velocity,
                    fixtureRight().pose, fixtureRight().velocity}));

  const Values values = knotValues(
      fixtureP0(), fixtureV0(), fixtureP0() + kDt * fixtureV0(), fixtureV0());
  EXPECT(assert_equal(Vector(Vector6::Zero()), factor.unwhitenedError(values),
                      1e-12));
  EXPECT_DOUBLES_EQUAL(0.0, factor.error(values), 1e-12);

  // The same factor works for two-dimensional positions.
  const StateData left2(P(5), V(5), kT0), right2(P(6), V(6), kT1);
  const WnoaMotionFactor<AugmentedPoint<2>> factor2(left2, right2,
                                                    Vector2(0.2, 0.5));
  const Vector2 p(1.0, -2.0), v(0.5, -0.25);
  EXPECT(assert_equal(
      Vector(Vector4::Zero()),
      factor2.evaluateError(AugmentedPoint<2>(p), v,
                            AugmentedPoint<2>(p + kDt * v), v),
      1e-12));
}

// Verifies the residual [p1 - p0 - dt v0; v1 - v0] for perturbed positions and
// velocities, and the error 1/2 r' Q^-1 r with the WNOA process covariance Q.
TEST(WnoaAugmentedPoint, MotionPerturbedResidual) {
  const WnoaMotionFactor<Point> factor(fixtureLeft(), fixtureRight(),
                                       fixturePsd());
  const Vector3 dp(0.03, -0.02, 0.05), dv(-0.1, 0.2, 0.05);
  const Values values =
      knotValues(fixtureP0(), fixtureV0(), fixtureP0() + kDt * fixtureV0() + dp,
                 fixtureV0() + dv);

  Vector6 expected;
  expected << dp, dv;
  EXPECT(assert_equal(Vector(expected), factor.unwhitenedError(values), 1e-12));
  const double expectedError =
      0.5 *
      expected.dot(wnoaCovariance(kDt, fixturePsd()).ldlt().solve(expected));
  EXPECT_DOUBLES_EQUAL(expectedError, factor.error(values),
                       1e-9 * expectedError);
}

// Verifies the analytical motion Jacobians against numerical derivatives.
TEST(WnoaAugmentedPoint, MotionJacobians) {
  const WnoaMotionFactor<Point> factor(fixtureLeft(), fixtureRight(),
                                       fixturePsd());
  EXPECT_CORRECT_FACTOR_JACOBIANS(factor, knotValues(), 1e-7, 1e-5);
}

// Verifies that AugmentedPoint<3> and Point3 positions give the same motion
// residual, error and Jacobians.
TEST(WnoaAugmentedPoint, MotionMatchesPoint3) {
  const WnoaMotionFactor<Point> augmented(fixtureLeft(), fixtureRight(),
                                          fixturePsd());
  const WnoaMotionFactor<Point3> plain(fixtureLeft(), fixtureRight(),
                                       fixturePsd());
  std::vector<Matrix> Ha(4), Hp(4);
  const Vector ea = augmented.evaluateError(Point(fixtureP0()), fixtureV0(),
                                            Point(fixtureP1()), fixtureV1(),
                                            Ha[0], Ha[1], Ha[2], Ha[3]);
  const Vector ep =
      plain.evaluateError(fixtureP0(), fixtureV0(), fixtureP1(), fixtureV1(),
                          Hp[0], Hp[1], Hp[2], Hp[3]);
  EXPECT(assert_equal(ep, ea, 1e-12));
  for (size_t i = 0; i < 4; ++i) EXPECT(assert_equal(Hp[i], Ha[i], 1e-12));

  Values plainValues;
  plainValues.insert(fixtureLeft().pose, fixtureP0());
  plainValues.insert(fixtureLeft().velocity, fixtureV0());
  plainValues.insert(fixtureRight().pose, fixtureP1());
  plainValues.insert(fixtureRight().velocity, fixtureV1());
  EXPECT_DOUBLES_EQUAL(plain.error(plainValues), augmented.error(knotValues()),
                       1e-12);
}

}  // namespace wnoa_fixture
/* ************************************************************************* */
namespace interpolation_fixture {

using namespace wnoa_fixture;

// Verifies that interpolated positions and velocities equal the WNOA
// conditional mean (cubic Hermite interpolation) at interior times.
TEST(WnoaAugmentedPoint, InterpolationMatchesConditionalMean) {
  const Interpolator<Point> interpolator(fixturePsd());
  for (double s : {0.05, 0.1, 0.2, 0.3, 0.37}) {
    const auto [pose, vel] = interpolate(interpolator, kT0 + s);
    const auto [position, velocity] =
        conditionalMean(s, fixtureP0(), fixtureV0(), fixtureP1(), fixtureV1());
    EXPECT(assert_equal(position, pose.vector(), 1e-12));
    EXPECT(assert_equal(velocity, vel, 1e-12));
  }
}

// Verifies the analytical interpolation Jacobians with respect to both knot
// positions and velocities against numerical derivatives.
TEST(WnoaAugmentedPoint, InterpolationJacobians) {
  const Interpolator<Point> interpolator(fixturePsd());
  const double tau = kT0 + 0.13;
  std::vector<Matrix> H(8);
  (void)interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Point>(Point(fixtureP0()), fixtureV0(), kT0),
      TimestampedPoseVelocity<Point>(Point(fixtureP1()), fixtureV1(), kT1), tau,
      &H);

  // Interpolated [position; velocity] as a function of the knot states.
  auto state = [&](const Point& p0, const Vector3& v0, const Point& p1,
                   const Vector3& v1) -> Vector6 {
    const auto [pose, vel] = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point>(p0, v0, kT0),
        TimestampedPoseVelocity<Point>(p1, v1, kT1), tau);
    Vector6 result;
    result << pose.vector(), vel;
    return result;
  };
  const Point p0(fixtureP0()), p1(fixtureP1());
  const std::array<Matrix, 4> numerical = {
      numericalDerivative41<Vector6, Point, Vector3, Point, Vector3>(
          state, p0, fixtureV0(), p1, fixtureV1()),
      numericalDerivative42<Vector6, Point, Vector3, Point, Vector3>(
          state, p0, fixtureV0(), p1, fixtureV1()),
      numericalDerivative43<Vector6, Point, Vector3, Point, Vector3>(
          state, p0, fixtureV0(), p1, fixtureV1()),
      numericalDerivative44<Vector6, Point, Vector3, Point, Vector3>(
          state, p0, fixtureV0(), p1, fixtureV1())};
  // H holds the four position blocks, then the four velocity blocks.
  for (size_t i = 0; i < 4; ++i) {
    EXPECT(assert_equal(Matrix(numerical[i].topRows<3>()), H[i], 1e-7));
    EXPECT(assert_equal(Matrix(numerical[i].bottomRows<3>()), H[i + 4], 1e-7));
  }
}

// Verifies that interpolation returns the knots exactly at the interval
// endpoints and is continuous next to them.
TEST(WnoaAugmentedPoint, InterpolationAtEndpoints) {
  const Interpolator<Point> interpolator(fixturePsd());
  const auto left = interpolate(interpolator, kT0);
  const auto right = interpolate(interpolator, kT1);
  EXPECT(assert_equal(fixtureP0(), left.pose.vector(), 1e-12));
  EXPECT(assert_equal(fixtureV0(), left.vel, 1e-12));
  EXPECT(assert_equal(fixtureP1(), right.pose.vector(), 1e-12));
  EXPECT(assert_equal(fixtureV1(), right.vel, 1e-12));

  const auto nearLeft = interpolate(interpolator, kT0 + 1e-9);
  const auto nearRight = interpolate(interpolator, kT1 - 1e-9);
  EXPECT(assert_equal(fixtureP0(), nearLeft.pose.vector(), 1e-8));
  EXPECT(assert_equal(fixtureV0(), nearLeft.vel, 1e-6));
  EXPECT(assert_equal(fixtureP1(), nearRight.pose.vector(), 1e-8));
  EXPECT(assert_equal(fixtureV1(), nearRight.vel, 1e-6));
}

// Verifies the existing forward WNOA prediction from a single state: the
// prior mean keeps the velocity constant.
TEST(WnoaAugmentedPoint, ForwardPrediction) {
  const Interpolator<Point> interpolator(fixturePsd());
  const auto [pose, vel] = interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Point>(Point(fixtureP1()), fixtureV1(), kT1),
      std::nullopt, kT1 + 0.3);
  EXPECT(assert_equal(Vector3(fixtureP1() + 0.3 * fixtureV1()), pose.vector(),
                      1e-12));
  EXPECT(assert_equal(fixtureV1(), vel, 1e-12));
}

// Verifies that AugmentedPoint<3> and Point3 interpolation give the same
// states and Jacobians.
TEST(WnoaAugmentedPoint, InterpolationMatchesPoint3) {
  const Interpolator<Point> augmented(fixturePsd());
  const Interpolator<Point3> plain(fixturePsd());
  const double tau = kT0 + 0.22;
  std::vector<Matrix> Ha(8), Hp(8);
  const auto a = augmented.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Point>(Point(fixtureP0()), fixtureV0(), kT0),
      TimestampedPoseVelocity<Point>(Point(fixtureP1()), fixtureV1(), kT1), tau,
      &Ha);
  const auto p = plain.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Point3>(fixtureP0(), fixtureV0(), kT0),
      TimestampedPoseVelocity<Point3>(fixtureP1(), fixtureV1(), kT1), tau, &Hp);
  EXPECT(assert_equal(Vector3(p.pose), a.pose.vector(), 1e-12));
  EXPECT(assert_equal(p.vel, a.vel, 1e-12));
  for (size_t i = 0; i < 8; ++i) EXPECT(assert_equal(Hp[i], Ha[i], 1e-12));
}

}  // namespace interpolation_fixture
/* ************************************************************************* */
namespace interpolated_range_fixture {

using namespace wnoa_fixture;

const double kTau = kT0 + 0.13, kSigma = 0.1, kRange = 2.5;
Vector3 fixtureLandmark() { return {2.0, 0.5, -1.0}; }
StateData middleKnot() { return {P(2), V(2), kTau}; }

// Interpolated squared-range factor between the fixture knots.
WnoaInterpFactor<Point> interpolatedRange(bool fixedNoise) {
  return WnoaInterpFactor<Point>(
      rangeFactor(middleKnot().pose, fixtureLandmark(), kRange, kSigma),
      {fixtureLeft(), fixtureRight()}, {middleKnot()}, fixturePsd(),
      fixedNoise);
}

// Squared-range residual at the conditional-mean position.
double expectedResidual() {
  const Vector3 q = conditionalMean(kTau - kT0, fixtureP0(), fixtureV0(),
                                    fixtureP1(), fixtureV1())
                        .first;
  return (q - fixtureLandmark()).squaredNorm() - kRange * kRange;
}

// Position variance of the WNOA conditional distribution at offset s, per
// axis: Q(s) - Q(s) Phi' Q(dt)^-1 Phi Q(s), with Phi the transition from s to
// the right knot.
Vector3 conditionalPositionVariance(double s) {
  const Vector3 psd = fixturePsd();
  Vector3 variance;
  for (int i = 0; i < 3; ++i) {
    auto Q = [&](double h) -> Matrix2 {
      return psd(i) * Matrix2{{h * h * h / 3, h * h / 2}, {h * h / 2, h}};
    };
    const Matrix2 Phi{{1.0, kDt - s}, {0.0, 1.0}};
    const Matrix2 P =
        Q(s) - Q(s) * Phi.transpose() * Q(kDt).inverse() * Phi * Q(s);
    variance(i) = P(0, 0);
  }
  return variance;
}

// Verifies the interpolated squared-range residual and error, and that the
// factor depends on the positions and velocities of both neighboring knots.
TEST(WnoaAugmentedPoint, InterpolatedSquaredRange) {
  const WnoaInterpFactor<Point> factor = interpolatedRange(true);
  const KeyVector& keys = factor.keys();
  EXPECT(KeySet(keys.begin(), keys.end()) ==
         KeySet({fixtureLeft().pose, fixtureLeft().velocity,
                 fixtureRight().pose, fixtureRight().velocity}));

  const Values values = knotValues();
  const double residual = expectedResidual();
  EXPECT(assert_equal(Vector1(residual), factor.unwhitenedError(values), 1e-12));
  EXPECT_DOUBLES_EQUAL(0.5 * residual * residual / (kSigma * kSigma),
                       factor.error(values), 1e-9);

  const auto jacobian =
      std::dynamic_pointer_cast<JacobianFactor>(factor.linearize(values));
  CHECK(jacobian);
  for (auto it = jacobian->begin(); it != jacobian->end(); ++it) {
    EXPECT(jacobian->getA(it).norm() > 1e-3);
  }
}

// Verifies the interpolated squared-range Jacobians against numerical
// derivatives. The interpolation-noise mode linearizes with its noise model
// frozen at the linearization point, so its unwhitened Jacobians must equal
// those of the fixed-noise mode.
TEST(WnoaAugmentedPoint, InterpolatedSquaredRangeJacobians) {
  Values values = knotValues();
  const WnoaInterpFactor<Point> fixed = interpolatedRange(true);
  EXPECT_CORRECT_FACTOR_JACOBIANS(fixed, values, 1e-6, 1e-5);

  const WnoaInterpFactor<Point> inflated = interpolatedRange(false);
  const double sigma =
      std::sqrt(inflated.noiseModel(values)->covariance()(0, 0));
  const auto fixedJacobian =
      std::dynamic_pointer_cast<JacobianFactor>(fixed.linearize(values));
  const auto inflatedJacobian =
      std::dynamic_pointer_cast<JacobianFactor>(inflated.linearize(values));
  CHECK(fixedJacobian && inflatedJacobian);
  for (Key key : fixed.keys()) {
    EXPECT(assert_equal(
        Matrix(kSigma * fixedJacobian->getA(fixedJacobian->find(key))),
        Matrix(sigma * inflatedJacobian->getA(inflatedJacobian->find(key))),
        1e-9));
  }
}

// Verifies both noise modes: the fixed mode keeps the measurement noise, and
// the interpolated mode adds the conditional position covariance propagated
// through the squared-range Jacobian 2 (q - l)'.
TEST(WnoaAugmentedPoint, InterpolationNoiseModes) {
  Values values = knotValues();
  const double residual = expectedResidual();

  const WnoaInterpFactor<Point> fixed = interpolatedRange(true);
  EXPECT(assert_equal(Matrix(Matrix1::Constant(kSigma * kSigma)),
                      fixed.noiseModel(values)->covariance(), 1e-12));

  const WnoaInterpFactor<Point> inflated = interpolatedRange(false);
  const Vector3 q = conditionalMean(kTau - kT0, fixtureP0(), fixtureV0(),
                                    fixtureP1(), fixtureV1())
                        .first;
  const Vector3 J = 2 * (q - fixtureLandmark());
  const double variance =
      kSigma * kSigma +
      J.cwiseProduct(J).dot(conditionalPositionVariance(kTau - kT0));
  EXPECT(assert_equal(Matrix(Matrix1::Constant(variance)),
                      inflated.noiseModel(values)->covariance(), 1e-9));
  EXPECT(assert_equal(Vector1(residual), inflated.unwhitenedError(values),
                      1e-12));
  EXPECT_DOUBLES_EQUAL(0.5 * residual * residual / variance,
                       inflated.error(values), 1e-9);
  EXPECT(inflated.error(values) < fixed.error(values));
}

// Verifies that AugmentedPoint<3> and Point3 interpolated squared-range
// factors give the same error in both noise modes.
TEST(WnoaAugmentedPoint, InterpolatedSquaredRangeMatchesPoint3) {
  Values plainValues;
  plainValues.insert(fixtureLeft().pose, fixtureP0());
  plainValues.insert(fixtureLeft().velocity, fixtureV0());
  plainValues.insert(fixtureRight().pose, fixtureP1());
  plainValues.insert(fixtureRight().velocity, fixtureV1());
  for (bool fixedNoise : {true, false}) {
    const WnoaInterpFactor<Point3> plain(
        std::make_shared<KnownLandmarkSquaredRangeFactor<Vector3>>(
            middleKnot().pose, fixtureLandmark(), kRange,
            noiseModel::Isotropic::Sigma(1, kSigma)),
        {fixtureLeft(), fixtureRight()}, {middleKnot()}, fixturePsd(),
        fixedNoise);
    EXPECT_DOUBLES_EQUAL(plain.error(plainValues),
                         interpolatedRange(fixedNoise).error(knotValues()),
                         1e-9);
  }
}

// Verifies that interpolation times outside the estimated knots are rejected
// rather than extrapolated.
TEST(WnoaAugmentedPoint, RejectsTimesOutsideKnots) {
  auto factorAt = [](double t) {
    const StateData outside(P(3), V(3), t);
    return WnoaInterpFactor<Point>(
        rangeFactor(outside.pose, fixtureLandmark(), kRange, kSigma),
        {fixtureLeft(), fixtureRight()}, {outside}, fixturePsd(), true);
  };
  CHECK_EXCEPTION(factorAt(kT0 - 0.1), std::runtime_error);
  CHECK_EXCEPTION(factorAt(kT1 + 0.1), std::runtime_error);
}

}  // namespace interpolated_range_fixture
/* ************************************************************************* */
namespace optimization_fixture {

using Point = AugmentedPoint<3>;

// Verifies that range-only measurements at intermediate times, with WNOA
// motion priors between three knots, recover a constant-velocity trajectory
// from perturbed initial values.
TEST(WnoaAugmentedPoint, RangeOnlyOptimization) {
  const Vector3 p0(0.6, -0.2, 0.7), velocity(0.35, 0.1, -0.15);
  const Vector3 psd = Vector3::Constant(0.2);
  const std::set<StateData> knots = {StateData(P(0), V(0), 0.0),
                                     StateData(P(1), V(1), 1.0),
                                     StateData(P(2), V(2), 2.0)};
  const std::array<Vector3, 4> landmarks = {
      Vector3(0.0, 0.0, 0.0), Vector3(3.0, 0.0, 0.0), Vector3(0.0, 3.0, 0.0),
      Vector3(0.0, 0.0, 3.0)};
  const auto noise = noiseModel::Isotropic::Sigma(1, 0.02);

  NonlinearFactorGraph graph;
  for (auto it = knots.begin(); std::next(it) != knots.end(); ++it) {
    graph.emplace_shared<WnoaMotionFactor<Point>>(*it, *std::next(it), psd);
  }
  // Ranges at the first knot anchor the trajectory.
  for (const Vector3& landmark : landmarks) {
    graph.emplace_shared<KnownLandmarkSquaredRangeFactor<Point>>(
        P(0), landmark, (p0 - landmark).norm(), noise);
  }
  // Ranges between the knots act on interpolated positions.
  const std::array<double, 4> times = {0.25, 0.75, 1.25, 1.75};
  for (size_t j = 0; j < times.size(); ++j) {
    const StateData at(P(10 + j), V(10 + j), times[j]);
    for (const Vector3& landmark : landmarks) {
      auto inner = std::make_shared<KnownLandmarkSquaredRangeFactor<Point>>(
          at.pose, landmark, (p0 + times[j] * velocity - landmark).norm(),
          noise);
      graph.emplace_shared<WnoaInterpFactor<Point>>(
          inner, knots, std::set<StateData>{at}, psd, true);
    }
  }

  Values initial;
  for (size_t k = 0; k < 3; ++k) {
    initial.insert(P(k), Point(p0 + double(k) * velocity +
                               Vector3(0.12, -0.08, 0.1)));
    initial.insert(V(k), Vector3(velocity + Vector3(-0.08, 0.06, 0.1)));
  }
  const double initialError = graph.error(initial);
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();

  CHECK(initialError > 1.0);
  EXPECT(graph.error(result) < 1e-8);
  EXPECT_LONGS_EQUAL(6, result.size());  // No states at measurement times.
  for (size_t k = 0; k < 3; ++k) {
    EXPECT(assert_equal(Vector3(p0 + double(k) * velocity),
                        result.at<Point>(P(k)).vector(), 1e-4));
    EXPECT(assert_equal(velocity, result.at<Vector3>(V(k)), 1e-4));
  }
}

}  // namespace optimization_fixture
/* ************************************************************************* */
namespace qcqp_fixture {

using namespace wnoa_fixture;

// Exact D=1 QCQP vectors of all AugmentedPoint and Vector3 entries.
Values lift(const Values& typed) {
  Values lifted;
  for (const auto& [key, point] : typed.extract<Point>()) {
    insertQcqpValue(key, point, lifted);
  }
  for (const auto& [key, velocity] : typed.extract<Vector3>()) {
    insertQcqpValue(key, velocity, lifted);
  }
  return lifted;
}

// Verifies that the motion cost is exact on the canonical lift and that each
// pose key adds its single lift constraint while velocities add none.
TEST(WnoaAugmentedPointQcqp, MotionCostMatchesNonlinear) {
  const Vector3 psd = Vector3::Constant(0.2);
  const Values values = knotValues();
  NonlinearFactorGraph graph;
  graph.emplace_shared<WnoaQcqpMotionFactor<Point>>(fixtureLeft(),
                                                    fixtureRight(), psd);
  const QcqpProblem problem(graph);

  // The nonlinear factor is that of WnoaMotionFactor.
  const WnoaMotionFactor<Point> motion(fixtureLeft(), fixtureRight(), psd);
  EXPECT(motion.keys() == graph.at(0)->keys());
  EXPECT_DOUBLES_EQUAL(motion.error(values), graph.error(values), 1e-12);

  const Values lifted = lift(values);
  CHECK(graph.error(values) > 1.0);
  EXPECT_DOUBLES_EQUAL(graph.error(values), problem.costs().error(lifted),
                       1e-9);
  EXPECT_LONGS_EQUAL(1, problem.costs().size());
  EXPECT_LONGS_EQUAL(2, problem.eConstraints().size());
  KeySet constrainedKeys;
  for (const auto& constraint : problem.eConstraints()) {
    EXPECT_LONGS_EQUAL(1, constraint->size());
    constrainedKeys.insert(constraint->front());
  }
  EXPECT_LONGS_EQUAL(2, constrainedKeys.size());
  EXPECT(constrainedKeys.count(fixtureLeft().pose) == 1);
  EXPECT(constrainedKeys.count(fixtureRight().pose) == 1);
  EXPECT_DOUBLES_EQUAL(0.0, problem.eConstraints().violationNorm(lifted),
                       1e-12);
}

// Verifies that the motion cost reads the coordinates x from rows 0..2 of the
// lifted poses [x, u] and never reads u, so changing u alone leaves the cost
// unchanged while violating the lift constraint.
TEST(WnoaAugmentedPointQcqp, MotionCostSelectsPoseCoordinates) {
  const Values values = knotValues();
  NonlinearFactorGraph graph;
  graph.emplace_shared<WnoaQcqpMotionFactor<Point>>(
      fixtureLeft(), fixtureRight(), fixturePsd());
  const QcqpProblem problem(graph);
  const auto cost = std::dynamic_pointer_cast<QpCost>(problem.costs().at(0));
  CHECK(cost);

  // Hessian blocks: [X1 (4) | v1 (3) | X2 (4) | v2 (3)], u at rows 3 and 10.
  const HessianFactor& hessian = cost->hessianFactor();
  const Matrix information = hessian.information();
  EXPECT_LONGS_EQUAL(14, information.rows());
  EXPECT_LONGS_EQUAL(4, hessian.getDim(hessian.begin()));
  for (const int u : {3, 10}) {
    EXPECT(information.row(u).isZero(0.0));
    EXPECT(information.col(u).isZero(0.0));
  }
  EXPECT(hessian.linearTerm().isZero(0.0));
  EXPECT_DOUBLES_EQUAL(0.0, hessian.constantTerm(), 0.0);

  const Values lifted = lift(values);
  Values changedU = lifted;
  Matrix pose = changedU.at<Matrix>(fixtureLeft().pose);
  pose(3, 0) += 2.0;
  changedU.update(fixtureLeft().pose, pose);
  EXPECT_DOUBLES_EQUAL(problem.costs().error(lifted),
                       problem.costs().error(changedU), 1e-12);
  EXPECT_DOUBLES_EQUAL(2.0, problem.eConstraints().violationNorm(changedU),
                       1e-12);

  // Moving the coordinates in the lift moves the cost like the nonlinear one.
  const Vector3 shift(0.1, -0.2, 0.05);
  Values shiftedValues = values;
  shiftedValues.update(fixtureRight().pose, Point(fixtureP1() + shift));
  EXPECT_DOUBLES_EQUAL(graph.error(shiftedValues),
                       problem.costs().error(lift(shiftedValues)), 1e-9);
  CHECK(std::abs(graph.error(shiftedValues) - graph.error(values)) > 1e-3);
}

// Verifies the exact motion cost and constraint count for 2D augmented poses,
// whose lifts [x, u] have three rows and whose velocities have two.
TEST(WnoaAugmentedPointQcqp, MotionCostMatchesNonlinear2D) {
  using Point2D = AugmentedPoint<2>;
  Values values;
  values.insert(fixtureLeft().pose, Point2D(Vector2(1.0, -2.0)));
  values.insert(fixtureLeft().velocity, Vector2(0.5, -0.25));
  values.insert(fixtureRight().pose, Point2D(Vector2(1.3, -1.7)));
  values.insert(fixtureRight().velocity, Vector2(0.25, 0.1));
  NonlinearFactorGraph graph;
  graph.emplace_shared<WnoaQcqpMotionFactor<Point2D>>(
      fixtureLeft(), fixtureRight(), Vector2(0.2, 0.5));
  const QcqpProblem problem(graph);

  Values lifted;
  for (const auto& [key, point] : values.extract<Point2D>()) {
    insertQcqpValue(key, point, lifted);
  }
  for (const auto& [key, velocity] : values.extract<Vector2>()) {
    insertQcqpValue(key, velocity, lifted);
  }
  EXPECT_LONGS_EQUAL(3, lifted.at<Matrix>(fixtureLeft().pose).rows());
  CHECK(graph.error(values) > 1.0);
  EXPECT_DOUBLES_EQUAL(graph.error(values), problem.costs().error(lifted),
                       1e-9);
  EXPECT_LONGS_EQUAL(2, problem.eConstraints().size());
  EXPECT_DOUBLES_EQUAL(0.0, problem.eConstraints().violationNorm(lifted),
                       1e-12);
}

// Plain Point3 poses lift to themselves: the motion cost is exact and adds no
// lift constraints.
TEST(WnoaAugmentedPointQcqp, MotionCostWithPlainPoint3) {
  Values values;
  values.insert(fixtureLeft().pose, fixtureP0());
  values.insert(fixtureLeft().velocity, fixtureV0());
  values.insert(fixtureRight().pose, fixtureP1());
  values.insert(fixtureRight().velocity, fixtureV1());
  NonlinearFactorGraph graph;
  graph.emplace_shared<WnoaQcqpMotionFactor<Point3>>(
      fixtureLeft(), fixtureRight(), fixturePsd());
  const QcqpProblem problem(graph);

  const Values lifted = lift(values);
  EXPECT_DOUBLES_EQUAL(graph.error(values), problem.costs().error(lifted),
                       1e-9);
  EXPECT_LONGS_EQUAL(0, problem.eConstraints().size());
}

// Verifies that anisotropic WNOA process noise preserves the exact motion cost.
TEST(WnoaAugmentedPointQcqp, AnisotropicPsdMatchesNonlinear) {
  const Values values = knotValues();
  NonlinearFactorGraph graph;
  graph.emplace_shared<WnoaQcqpMotionFactor<Point>>(
      fixtureLeft(), fixtureRight(), fixturePsd());
  const QcqpProblem problem(graph);

  const Values lifted = lift(values);
  CHECK(graph.error(values) > 1.0);
  EXPECT_DOUBLES_EQUAL(graph.error(values), problem.costs().error(lifted),
                       1e-9);
  EXPECT_DOUBLES_EQUAL(0.0, problem.eConstraints().violationNorm(lifted),
                       1e-12);
}

// Verifies that unsupported configurations fail rather than approximating.
TEST(WnoaAugmentedPointQcqp, RejectsUnsupportedConfigurations) {
  NonlinearFactorGraph costs;
  NonlinearEqualityConstraints constraints;
  QcqpVariableConstraints variableConstraints;

  const WnoaQcqpMotionFactor<Point> motion(fixtureLeft(), fixtureRight(),
                                           fixturePsd());
  CHECK_EXCEPTION(motion.qcqpFactors(costs, constraints, variableConstraints, 2),
                  std::invalid_argument);
  // The stable WnoaMotionFactor has no QCQP conversion.
  const WnoaMotionFactor<Point> plainMotion(fixtureLeft(), fixtureRight(),
                                            fixturePsd());
  CHECK_EXCEPTION(
      plainMotion.qcqpFactors(costs, constraints, variableConstraints),
      std::runtime_error);
  const auto interpolated = interpolated_range_fixture::interpolatedRange(true);
  CHECK_EXCEPTION(
      interpolated.qcqpFactors(costs, constraints, variableConstraints),
      std::runtime_error);
  const WnoaQcqpMotionFactor<Pose2> pose2Motion(
      0, 1, 2, 3, kDt, Vector3::Ones());
  CHECK_EXCEPTION(
      pose2Motion.qcqpFactors(costs, constraints, variableConstraints),
      std::runtime_error);
}

// Regression test for numerical cancellation in QCQP motion cost evaluation.
// A constant-velocity trajectory with large positions and a small time step
// should yield a nonnegative cost close to zero.
TEST(WnoaAugmentedPointQcqp, MotionCostAvoidsCancellation) {
  const double dt = 0.001;
  const Vector3 p0(10000.0, 0.0, 0.0), v(1.0, 0.0, 0.0);
  const Values values = knotValues(p0, v, p0 + dt * v, v);
  NonlinearFactorGraph graph;
  graph.emplace_shared<WnoaQcqpMotionFactor<Point>>(
      fixtureLeft().pose, fixtureLeft().velocity, fixtureRight().pose,
      fixtureRight().velocity, dt, Vector3::Constant(0.1));
  const QcqpProblem problem(graph);

  const double cost = problem.costs().error(lift(values));
  EXPECT(cost >= 0.0);
  EXPECT_DOUBLES_EQUAL(graph.error(values), cost, 1e-12);
}

}  // namespace qcqp_fixture
/* ************************************************************************* */
namespace full_gp_fixture {

using Point = AugmentedPoint<3>;

Vector3 fixturePsd() { return {0.2, 0.3, 0.25}; }
std::array<Vector3, 4> fixtureLandmarks() {
  return {Vector3(0.0, 0.0, 0.0), Vector3(3.0, 0.0, 0.0),
          Vector3(0.0, 3.0, 0.0), Vector3(0.0, 0.0, 3.0)};
}

// Knots at t = 0, 1, 2, with three measurement times in the first interval and
// one in the second.
std::set<StateData> fixtureKnots() {
  return {StateData(P(0), V(0), 0.0), StateData(P(1), V(1), 1.0),
          StateData(P(2), V(2), 2.0)};
}
std::set<StateData> fixtureMeasurementStates() {
  return {StateData(P(10), V(10), 0.25), StateData(P(11), V(11), 0.5),
          StateData(P(12), V(12), 0.75), StateData(P(13), V(13), 1.4)};
}

Vector3 truePosition(double t) {
  return Vector3(0.6 + 0.35 * t, -0.2 + 0.1 * t * t, 0.7 - 0.15 * t);
}

// Every distinct state: the knots and the measurement-time states.
std::set<StateData> allStates() {
  std::set<StateData> states = fixtureKnots();
  const auto measurementStates = fixtureMeasurementStates();
  states.insert(measurementStates.begin(), measurementStates.end());
  return states;
}

// Squared ranges to all landmarks from the first knot and from each
// measurement-time state, each on the state's own key.
NonlinearFactorGraph measurementGraph() {
  NonlinearFactorGraph graph;
  const auto landmarks = fixtureLandmarks();
  auto addRanges = [&graph, &landmarks](const StateData& state) {
    for (size_t i = 0; i < landmarks.size(); ++i) {
      const double noise = (i % 2 == 0) ? 0.01 : -0.01;
      graph.emplace_shared<KnownLandmarkSquaredRangeFactor<Point>>(
          state.pose, landmarks[i],
          (truePosition(state.time) - landmarks[i]).norm() + noise,
          noiseModel::Isotropic::Sigma(1, 0.05));
    }
  };
  const auto knots = fixtureKnots();
  addRanges(*knots.begin());
  for (const StateData& state : fixtureMeasurementStates()) addRanges(state);
  return graph;
}

// Knot values offset from the true trajectory.
Values knotValues() {
  Values values;
  for (const StateData& state : fixtureKnots()) {
    values.insert(state.pose,
                  Point(truePosition(state.time) + Vector3(0.1, -0.05, 0.08)));
    values.insert(state.velocity, Vector3(0.3, 0.2, -0.1));
  }
  return values;
}

// The full Gaussian process graph for QCQP conversion: the chain of motion
// factors that interpolateFactorGraph adds, as QCQP motion factors, followed by
// the measurements.
NonlinearFactorGraph qcqpFullGp(const NonlinearFactorGraph& measurements) {
  NonlinearFactorGraph graph;
  const std::set<StateData> states = allStates();
  for (auto it = states.begin(); std::next(it) != states.end(); ++it) {
    graph.emplace_shared<WnoaQcqpMotionFactor<Point>>(*it, *std::next(it),
                                                      fixturePsd());
  }
  graph.push_back(measurements);
  return graph;
}

using qcqp_fixture::lift;

template <class FACTOR>
size_t countFactors(const NonlinearFactorGraph& graph) {
  return std::count_if(graph.begin(), graph.end(), [](const auto& factor) {
    return std::dynamic_pointer_cast<FACTOR>(factor) != nullptr;
  });
}

// Verifies the two partitions of one measurement graph: interpolating the
// measurement-time states wraps their factors, while estimating every state
// keeps the factors on their own states and links consecutive states.
TEST(WnoaAugmentedPointFullGp, StatePartitions) {
  const auto knots = fixtureKnots();
  const auto measurementStates = fixtureMeasurementStates();
  const auto psd = fixturePsd();
  const NonlinearFactorGraph measurements = measurementGraph();
  const NonlinearFactorGraph interpolated = interpolateFactorGraph<Point>(
      measurements, knots, measurementStates, psd, true);
  EXPECT_LONGS_EQUAL(2, countFactors<WnoaMotionFactor<Point>>(interpolated));
  EXPECT_LONGS_EQUAL(16, countFactors<WnoaInterpFactor<Point>>(interpolated));
  EXPECT_LONGS_EQUAL(6, interpolated.keys().size());

  const NonlinearFactorGraph fullGp =
      interpolateFactorGraph<Point>(measurements, allStates(), {}, psd);
  EXPECT_LONGS_EQUAL(6, countFactors<WnoaMotionFactor<Point>>(fullGp));
  EXPECT_LONGS_EQUAL(0, countFactors<WnoaInterpFactor<Point>>(fullGp));
  EXPECT_LONGS_EQUAL(
      20, countFactors<KnownLandmarkSquaredRangeFactor<Point>>(fullGp));
  EXPECT_LONGS_EQUAL(14, fullGp.keys().size());
}

// Verifies that the full Gaussian process objective, with the measurement-time
// states at their WNOA conditional mean, equals the fixed-noise interpolated
// objective, and that the motion chain then equals the knot prior, so the
// interval prior is not counted twice.
TEST(WnoaAugmentedPointFullGp, ConditionalMeanMatchesFixedNoiseInterpolation) {
  const auto knots = fixtureKnots();
  const auto measurementStates = fixtureMeasurementStates();
  const auto psd = fixturePsd();
  const NonlinearFactorGraph measurements = measurementGraph();
  const NonlinearFactorGraph interpolated = interpolateFactorGraph<Point>(
      measurements, knots, measurementStates, psd, true);
  const NonlinearFactorGraph fullGp =
      interpolateFactorGraph<Point>(measurements, allStates(), {}, psd);
  const Values initialKnots = knotValues();
  const Values conditionalMean = updateInterpValues<Point>(
      interpolated, initialKnots, knots, measurementStates, psd);

  const double interpolatedError = interpolated.error(initialKnots);
  CHECK(interpolatedError > 1.0);
  EXPECT_DOUBLES_EQUAL(interpolatedError, fullGp.error(conditionalMean),
                       1e-9 * interpolatedError);

  const NonlinearFactorGraph knotPrior =
      interpolateFactorGraph<Point>(NonlinearFactorGraph(), knots, {}, psd);
  const NonlinearFactorGraph chainPrior =
      interpolateFactorGraph<Point>(NonlinearFactorGraph(), allStates(), {}, psd);
  CHECK(knotPrior.error(initialKnots) > 1e-3);
  EXPECT_DOUBLES_EQUAL(knotPrior.error(initialKnots),
                       chainPrior.error(conditionalMean), 1e-9);
}

// Verifies that the full Gaussian process QCQP has exactly one unary lift
// equality per position state, none for velocities, and an exact objective.
TEST(WnoaAugmentedPointFullGp, QcqpConstraintsAndCost) {
  const NonlinearFactorGraph measurements = measurementGraph();
  const NonlinearFactorGraph fullGp = interpolateFactorGraph<Point>(
      measurements, allStates(), {}, fixturePsd());
  const QcqpProblem problem(qcqpFullGp(measurements));

  KeySet expectedKeys, constrainedKeys;
  for (const StateData& state : allStates()) expectedKeys.insert(state.pose);
  EXPECT_LONGS_EQUAL(7, expectedKeys.size());
  EXPECT_LONGS_EQUAL(expectedKeys.size(), problem.eConstraints().size());
  for (const auto& constraint : problem.eConstraints()) {
    EXPECT_LONGS_EQUAL(1, constraint->size());
    constrainedKeys.insert(constraint->front());
  }
  EXPECT(constrainedKeys == expectedKeys);
  EXPECT_LONGS_EQUAL(0, problem.iConstraints().size());

  Values values;
  for (const StateData& state : allStates()) {
    values.insert(state.pose, Point(truePosition(state.time) +
                                    Vector3(0.05 * state.time, -0.04, 0.03)));
    values.insert(state.velocity, Vector3(0.3, 0.1 * state.time, -0.2));
  }
  const Values lifted = lift(values);
  const double expected = fullGp.error(values);
  CHECK(expected > 1.0);
  EXPECT_DOUBLES_EQUAL(expected, problem.costs().error(lifted),
                       1e-10 * expected);
  EXPECT_DOUBLES_EQUAL(0.0, problem.eConstraints().violationNorm(lifted),
                       1e-12);
}

// Verifies that the full Gaussian process QCQP, solved locally with an
// augmented Lagrangian, reproduces the Levenberg-Marquardt solution of
// the nonlinear full Gaussian process problem.
TEST(WnoaAugmentedPointFullGp, AugmentedLagrangianMatchesLevenbergMarquardt) {
  const auto knots = fixtureKnots();
  const auto measurementStates = fixtureMeasurementStates();
  const auto psd = fixturePsd();
  const NonlinearFactorGraph measurements = measurementGraph();

  const NonlinearFactorGraph interpolated = interpolateFactorGraph<Point>(
      measurements, knots, measurementStates, psd, true);

  const NonlinearFactorGraph fullGp =
      interpolateFactorGraph<Point>(measurements, allStates(), {}, psd);

  const Values initial = updateInterpValues<Point>(
      interpolated, knotValues(), knots, measurementStates, psd);

  const Values nonlinear =
      LevenbergMarquardtOptimizer(fullGp, initial).optimize();

  const NonlinearFactorGraph qcqpGraph = qcqpFullGp(measurements);
  EXPECT_LONGS_EQUAL(fullGp.size(), qcqpGraph.size());
  EXPECT_LONGS_EQUAL(6, countFactors<WnoaQcqpMotionFactor<Point>>(qcqpGraph));
  EXPECT(fullGp.keys() == qcqpGraph.keys());
  // The motion factors link the same consecutive states in both graphs.
  auto motionKeys = [](const NonlinearFactorGraph& graph) {
    std::set<KeyVector> keys;
    for (const auto& factor : graph) {
      if (std::dynamic_pointer_cast<WnoaMotionFactor<Point>>(factor)) {
        keys.insert(factor->keys());
      }
    }
    return keys;
  };
  EXPECT(motionKeys(fullGp) == motionKeys(qcqpGraph));
  EXPECT_DOUBLES_EQUAL(fullGp.error(initial), qcqpGraph.error(initial),
                       1e-9 * fullGp.error(initial));
  QcqpProblem problem(qcqpGraph);

  auto params = std::make_shared<AugmentedLagrangianParams>();
  params->updatePolicy = AugmentedLagrangianUpdatePolicy::BCL;
  params->maxIterations = 200;
  params->absoluteViolationTolerance = 1e-9;
  params->absoluteStationarityTolerance = 1e-5;

  const auto state =
      AugmentedLagrangianOptimizer(problem, lift(initial), params)
          .optimizeWithState();

  const Values solved = state.values;

  EXPECT(state.converged);

  EXPECT_DOUBLES_EQUAL(
      0.0, problem.eConstraints().violationNorm(solved), 1e-6);

  EXPECT_DOUBLES_EQUAL(
      fullGp.error(nonlinear), problem.costs().error(solved), 1e-6);

  for (const StateData& state : knots) {
    EXPECT(assert_equal(
        nonlinear.at<Point>(state.pose),
        fromQcqpValue<Point>(solved.at<Matrix>(state.pose)), 1e-4));

    const Vector3 velocity = solved.at<Matrix>(state.velocity).col(0);

    EXPECT(assert_equal(
        nonlinear.at<Vector3>(state.velocity), velocity, 1e-4));
  }
}

}  // namespace full_gp_fixture
/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
