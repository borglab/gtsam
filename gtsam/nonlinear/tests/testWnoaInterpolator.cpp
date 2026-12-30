/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testWnoaInterpolator.cpp
 * @brief   Unit tests for post-solve interpolator
 * @author  Zi Cong Guo
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Point1.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot2.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/WnoaFactor.h>
#include <gtsam/nonlinear/WnoaFactorGraph.h>
#include <gtsam/nonlinear/WnoaInterpolator.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

using namespace std;
using namespace gtsam;

namespace {

struct WnoaInterpolatorFixture {
  Vector1 Q_p1{0.9};
  Vector2 Q_p2{0.9, 0.8};
  Vector3 Q_p3{0.9, 0.8, 0.7};
  Vector3 Q_se2{0.9, 0.8, 0.7};
  Vector6 Q_se3{0.9, 0.8, 0.7, 0.6, 0.5, 0.4};
  double timestep = 0.1;

  /**** Point1 Test Variables*****/
  Point1 p0_p1{1.0};
  Vector1 v0_p1{1.0};
  Point1 p1_p1{-2.0};
  Vector1 v1_p1{3.0};

  /**** Point2 Test Variables*****/
  Point2 p0_p2{1.0, 2.0};
  Vector2 v0_p2{1.0, 2.0};
  Point2 p1_p2{-3.0, -4.0};
  Vector2 v1_p2{-2.0, -1.0};

  /**** Point3 Test Variables*****/
  Point3 p0_p3{1.0, 2.0, 3.0};
  Vector3 v0_p3{1.0, 2.0, 3.0};
  Point3 p1_p3{-4.0, -5.0, -6.0};
  Vector3 v1_p3{-2.0, -1.0, 0.0};

  /**** SE(2) Test Variables*****/
  Pose2 p0_se2{0.3, 0.2, 0.5};
  Vector3 v0_se2{0.8, 0.4, 0.1};
  Pose2 p1_se2{-0.2, 0.1, 0.6};
  Vector3 v1_se2{0.5, -0.6, 0.2};

  /***** SE(3) Test Variables******/
  Pose3 p0_se3 = Pose3(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(0.3, 0.2, 0.1));
  Vector6 v0_se3{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  Pose3 p1_se3 = Pose3(Rot3::RzRyRx(0.4, 0.5, 0.6), Point3(-0.1, -0.2, -0.3));
  Vector6 v1_se3{0.2, -0.1, 0.4, 0.6, -0.5, 0.3};
};

const WnoaInterpolatorFixture& fixture() {
  static const WnoaInterpolatorFixture kFixture;
  return kFixture;
}

}  // namespace

using symbol_shorthand::P;
using symbol_shorthand::V;

// Helper function to generate a diagonally dominant SPD covariance matrix
Matrix randomCovariance(int n) {
  // random symmetric matrix
  Matrix R = Matrix::Random(n, n);
  Matrix sym = (R + R.transpose()) / 2.0;

  // make diagonally dominant
  Matrix cov = sym;
  for (int i = 0; i < n; i++) {
    cov(i, i) = std::abs(sym.row(i).sum()) + 1.0;
  }
  return cov;
}

/* ************************************************************************* */
TEST(Interpolator, Constructor) {
  const auto& data = fixture();
  // Test that constructors work for different types of poses
  Interpolator<Point1> interpolatorP1(data.Q_p1);
  Interpolator<Point2> interpolatorP2(data.Q_p2);
  Interpolator<Point3> interpolatorP3(data.Q_p3);
  Interpolator<Pose2> interpolatorSE2(data.Q_se2);
  Interpolator<Pose3> interpolatorSE3(data.Q_se3);
}

// Interpolation requires at least one timestamped state.
TEST(Interpolator, RejectsMissingBorders) {
  const Interpolator<Point1> interpolator(fixture().Q_p1);
  CHECK_EXCEPTION(
      interpolator.interpolatePoseAndVelocity(std::nullopt, std::nullopt, 0.0),
      std::invalid_argument);
}

/* ************************************************************************* */
/* COVARIANCE TESTS
 * Simple test to check that covariance is computed and has correct size.
 */

TEST(Interpolator, CovarianceP1) {
  const auto& data = fixture();
  Interpolator<Point1> interpolator(data.Q_p1);
  Matrix covariance;
  // generate a random SPD covariance matrix for (p0, v0, p1, v1)
  Matrix mainSolveMarginal = randomCovariance(4);
  auto mainSolveMarginalPtr = std::make_shared<Matrix>(mainSolveMarginal);
  (void)interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Point1>(data.p0_p1, data.v0_p1, 0.0),
      TimestampedPoseVelocity<Point1>(data.p1_p1, data.v1_p1, data.timestep),
      0.05, nullptr, mainSolveMarginalPtr, &covariance);
  CHECK(covariance.rows() == 2 && covariance.cols() == 2);
}
/* ************************************************************************* */
TEST(Interpolator, CovarianceP2) {
  const auto& data = fixture();
  Interpolator<Point2> interpolator(data.Q_p2);
  Matrix covariance;
  // generate a random SPD covariance matrix for (p0, v0, p1, v1)
  Matrix mainSolveMarginal = randomCovariance(8);
  auto mainSolveMarginalPtr = std::make_shared<Matrix>(mainSolveMarginal);
  (void)interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Point2>(data.p0_p2, data.v0_p2, 0.0),
      TimestampedPoseVelocity<Point2>(data.p1_p2, data.v1_p2, data.timestep),
      0.05, nullptr, mainSolveMarginalPtr, &covariance);
  CHECK(covariance.rows() == 4 && covariance.cols() == 4);
}
/* ************************************************************************* */
TEST(Interpolator, CovarianceP3) {
  const auto& data = fixture();
  Interpolator<Point3> interpolator(data.Q_p3);
  Matrix covariance;
  // generate a random SPD covariance matrix for (p0, v0, p1, v1)
  Matrix mainSolveMarginal = randomCovariance(12);
  auto mainSolveMarginalPtr = std::make_shared<Matrix>(mainSolveMarginal);
  (void)interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Point3>(data.p0_p3, data.v0_p3, 0.0),
      TimestampedPoseVelocity<Point3>(data.p1_p3, data.v1_p3, data.timestep),
      0.05, nullptr, mainSolveMarginalPtr, &covariance);
  CHECK(covariance.rows() == 6 && covariance.cols() == 6);
}
/* ************************************************************************* */
TEST(Interpolator, CovarianceSE2) {
  const auto& data = fixture();
  Interpolator<Pose2> interpolator(data.Q_se2);
  Matrix covariance;
  // generate a random SPD covariance matrix for (p0, v0, p1, v1)
  Matrix mainSolveMarginal = randomCovariance(12);
  auto mainSolveMarginalPtr = std::make_shared<Matrix>(mainSolveMarginal);
  (void)interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Pose2>(data.p0_se2, data.v0_se2, 0.0),
      TimestampedPoseVelocity<Pose2>(data.p1_se2, data.v1_se2, data.timestep),
      0.05, nullptr, mainSolveMarginalPtr, &covariance);
  CHECK(covariance.rows() == 6 && covariance.cols() == 6);
}
/* ************************************************************************* */
TEST(Interpolator, CovarianceSE3) {
  const auto& data = fixture();
  Interpolator<Pose3> interpolator(data.Q_se3);
  Matrix covariance;
  // generate a random SPD covariance matrix for (p0, v0, p1, v1)
  Matrix mainSolveMarginal = randomCovariance(24);
  auto mainSolveMarginalPtr = std::make_shared<Matrix>(mainSolveMarginal);
  (void)interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Pose3>(data.p0_se3, data.v0_se3, 0.0),
      TimestampedPoseVelocity<Pose3>(data.p1_se3, data.v1_se3, data.timestep),
      0.05, nullptr, mainSolveMarginalPtr, &covariance);
  CHECK(covariance.rows() == 12 && covariance.cols() == 12);
}

/* ************************************************************************* */
/* COVARIANCE CONSISTENCY TESTS
 * Interpolating or extrapolating after the solve should report the same
 * uncertainty as solving with the query state in the graph. The motion turns by
 * 90 degrees or more between the states, so their tangent spaces differ.
 */
namespace {

template <typename Pose>
bool covarianceMatchesFullSolve(const typename traits<Pose>::TangentVector& v,
                                const Vector& priorSigmas, double t_tau) {
  constexpr int dim = traits<Pose>::dimension;
  using Velocity = typename traits<Pose>::TangentVector;
  using Motion = WnoaMotionFactor<Pose>;
  const Velocity q = Velocity::Constant(1e-6);
  const double t1 = 2.0;
  const StateData s0(P(0), V(0), 0.0), s1(P(1), V(1), t1), s(P(2), V(2), t_tau);
  auto poseAt = [&](double t) { return traits<Pose>::Expmap(t * v); };

  NonlinearFactorGraph priors;
  priors.addPrior(P(0), poseAt(0.0), noiseModel::Diagonal::Sigmas(priorSigmas));
  priors.addPrior(V(0), v, noiseModel::Isotropic::Sigma(dim, 1e-3));
  Values values;
  values.insert(P(0), poseAt(0.0));
  values.insert(V(0), v);
  values.insert(P(1), poseAt(t1));
  values.insert(V(1), v);

  NonlinearFactorGraph graph = priors;
  graph.emplace_shared<Motion>(s0, s1, q);
  auto covariances = std::make_shared<InterpCovarianceMap>();
  (void)Interpolator<Pose>(q).interpolatePosesAndVelocities(
      graph, values, {s0, s1}, {s}, covariances);

  // The same query, but as a state in the graph.
  NonlinearFactorGraph fullGraph = priors;
  std::vector<StateData> states{s0, s1, s};
  std::sort(states.begin(), states.end(),
            [](const auto& a, const auto& b) { return a.time < b.time; });
  for (size_t i = 1; i < states.size(); ++i)
    fullGraph.emplace_shared<Motion>(states[i - 1], states[i], q);
  values.insert(P(2), poseAt(t_tau));
  values.insert(V(2), v);
  const Matrix expected = Marginals(fullGraph, values).marginalCovariance(P(2));
  return assert_equal(expected, covariances->at(P(2)), 1e-3);
}

}  // namespace

// Reported pose covariance equals that of a full solve in a planar turn.
TEST(Interpolator, CovarianceMatchesFullSolveSE2) {
  const Vector3 v(1.0, 0.0, M_PI / 4), sigmas(1.0, 0.5, 0.02);
  for (double t : {0.5, 1.0, 1.5}) {  // between the states
    EXPECT(covarianceMatchesFullSolve<Pose2>(v, sigmas, t));
  }
  EXPECT(covarianceMatchesFullSolve<Pose2>(v, sigmas, 5.0));   // forward
  EXPECT(covarianceMatchesFullSolve<Pose2>(v, sigmas, -3.0));  // backward
}

// Reported pose covariance equals that of a full solve in a spatial turn.
TEST(Interpolator, CovarianceMatchesFullSolveSE3) {
  const Vector6 v(0.1, -0.2, M_PI / 4, 1.0, 0.0, 0.1);
  const Vector6 sigmas(0.02, 0.01, 0.02, 1.0, 0.5, 0.8);
  for (double t : {0.5, 1.0, 1.5}) {  // between the states
    EXPECT(covarianceMatchesFullSolve<Pose3>(v, sigmas, t));
  }
  EXPECT(covarianceMatchesFullSolve<Pose3>(v, sigmas, 5.0));   // forward
  EXPECT(covarianceMatchesFullSolve<Pose3>(v, sigmas, -3.0));  // backward
}

/* ************************************************************************* */
namespace {

// Border states with a large relative rotation and different velocities.
struct LargeMotionSE2 {
  using Pose = Pose2;
  Pose2 T0{0.3, 0.2, 0.5}, T1{1.4, 1.1, 2.4};
  Vector3 v0{1.0, 0.1, 0.8}, v1{0.7, -0.3, 1.1};
};

struct LargeMotionSE3 {
  using Pose = Pose3;
  Pose3 T0{Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(0.3, 0.2, 0.1)};
  Pose3 T1{Rot3::RzRyRx(-0.4, 0.9, 2.1), Point3(1.4, 1.1, -0.6)};
  Vector6 v0 = (Vector6() << 0.1, -0.2, 0.8, 1.0, 0.1, 0.2).finished();
  Vector6 v1 = (Vector6() << -0.2, 0.3, 1.1, 0.7, -0.3, 0.1).finished();
};

template <typename Motion>
bool jacobiansMatchNumerical(const Motion& m, double t_tau) {
  using Pose = typename Motion::Pose;
  using Velocity = typename traits<Pose>::TangentVector;
  const Interpolator<Pose> interpolator(Velocity::Ones(), true);
  auto interpolate = [&](const Pose& T0, const Velocity& v0, const Pose& T1,
                         const Velocity& v1, OptionalMatrixVecType H) {
    return interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose>(T0, v0, 0.0),
        TimestampedPoseVelocity<Pose>(T1, v1, 2.0), t_tau, H);
  };
  std::vector<Matrix> H(8);
  (void)interpolate(m.T0, m.v0, m.T1, m.v1, &H);

  auto pose = [&](const Pose& T0, const Velocity& v0, const Pose& T1,
                  const Velocity& v1) {
    return interpolate(T0, v0, T1, v1, nullptr).pose;
  };
  auto velocity = [&](const Pose& T0, const Velocity& v0, const Pose& T1,
                      const Velocity& v1) -> Velocity {
    return interpolate(T0, v0, T1, v1, nullptr).vel;
  };
  auto numerical = [&](const auto& f) {
    return std::vector<Matrix>{
        numericalDerivative41(std::function(f), m.T0, m.v0, m.T1, m.v1),
        numericalDerivative42(std::function(f), m.T0, m.v0, m.T1, m.v1),
        numericalDerivative43(std::function(f), m.T0, m.v0, m.T1, m.v1),
        numericalDerivative44(std::function(f), m.T0, m.v0, m.T1, m.v1)};
  };
  const auto expectedPose = numerical(pose);
  const auto expectedVelocity = numerical(velocity);
  bool ok = true;
  for (size_t i = 0; i < 4; ++i) {
    ok &= assert_equal(expectedPose[i], H[i], 1e-7);
    ok &= assert_equal(expectedVelocity[i], H[4 + i], 1e-7);
  }
  return ok;
}

}  // namespace

// With exactJacobians, all Jacobians are exact even for distant borders.
TEST(Interpolator, JacobiansLargeMotion) {
  for (double t : {0.1, 1.0, 1.9, 1.9998}) {
    EXPECT(jacobiansMatchNumerical(LargeMotionSE2(), t));
    EXPECT(jacobiansMatchNumerical(LargeMotionSE3(), t));
  }
}

/* ************************************************************************* */
// Near the right border, its pose stops influencing the velocity covariance,
// and the full covariance approaches the marginal of that border.
TEST(Interpolator, CovarianceContinuousAtRightBorder) {
  using TimestampedPoseVel = Interpolator<Pose2>::TimestampedPoseVel;
  const Vector3 v(1.0, 0.0, M_PI / 4);
  const Interpolator<Pose2> interpolator(Vector3::Constant(1e-6));
  const TimestampedPoseVel a(Pose2(), v, 0.0);
  const TimestampedPoseVel b(Pose2::Expmap(2.0 * v), v, 2.0);

  // Correlated borders, in the order pose0, vel0, pose1, vel1.
  Matrix A = Matrix::Identity(12, 12);
  for (int i = 0; i < 12; ++i)
    for (int j = 0; j < i; ++j) A(i, j) = 0.1 * std::sin(1.0 + i + 3.0 * j);
  const auto P = std::make_shared<Matrix>(A * A.transpose());
  const Matrix marginal = P->bottomRightCorner(6, 6);

  const auto Q = std::make_shared<Matrix>(*P);
  (*Q)(6, 6) += 1.0;  // only the x coordinate of the right pose
  for (double gap : {2e-3, 2e-4, 2e-5}) {
    Matrix before, after;
    (void)interpolator.interpolatePoseAndVelocity(a, b, 2.0 - gap, nullptr, P,
                                                  &before);
    (void)interpolator.interpolatePoseAndVelocity(a, b, 2.0 - gap, nullptr, Q,
                                                  &after);
    EXPECT_DOUBLES_EQUAL(0.0, after(3, 3) - before(3, 3), 10 * gap * gap);
    EXPECT(assert_equal(marginal, before, 10 * gap));
  }
}

/* ************************************************************************* */
// The covariance is the same with and without exactJacobians, also when
// approximate state Jacobians are passed in.
TEST(Interpolator, CovarianceAlwaysUsesExactJacobians) {
  using I = Interpolator<Pose3>;
  const LargeMotionSE3 m;
  const I fast(Vector6::Ones()), exact(Vector6::Ones(), true);
  const I::TimestampedPoseVel a(m.T0, m.v0, 0.0), b(m.T1, m.v1, 2.0);
  const auto P = std::make_shared<Matrix>(Matrix::Identity(24, 24));
  const auto approximate = std::make_shared<I::StateJacobians>();
  (void)fast.computeLocalStateVecs(a, b, approximate.get());

  Matrix expected, actual, actualPrecomputed;
  (void)exact.interpolatePoseAndVelocity(a, b, 1.5, nullptr, P, &expected);
  (void)fast.interpolatePoseAndVelocity(a, b, 1.5, nullptr, P, &actual);
  (void)fast.interpolatePoseAndVelocity(a, b, 1.5, nullptr, P,
                                        &actualPrecomputed, nullptr, nullptr,
                                        approximate);
  EXPECT(assert_equal(expected, actual, 1e-12));
  EXPECT(assert_equal(expected, actualPrecomputed, 1e-12));
}

/* ************************************************************************* */
// Extrapolated covariance uses the supplied transition, like the mean does.
TEST(Interpolator, ExtrapolatedCovarianceCustomTransition) {
  using Motion = WnoaMotionFactor<Point1>;
  // A unit velocity error becomes 0.5 in both position and velocity.
  auto transition = [](double) -> Matrix {
    return (Matrix(2, 2) << 1.0, 0.5, 0.0, 0.5).finished();
  };
  const Interpolator<Point1> interpolator(
      Vector1(0.1), transition, Motion::BuildWnoaCovariance,
      Motion::BuildInverseWnoaCovariance, Motion::ComputeJacobianPrev,
      Motion::ComputeJacobianNext);
  const TimestampedPoseVelocity<Point1> state(Point1(1.0), Vector1(2.0), 0.0);

  const auto P = std::make_shared<Matrix>(Matrix::Identity(2, 2));
  const auto Q = std::make_shared<Matrix>(*P);
  (*Q)(1, 1) += 1.0;
  Matrix before, after;
  const auto mean = interpolator.interpolatePoseAndVelocity(
      state, std::nullopt, 1.0, nullptr, P, &before);
  (void)interpolator.interpolatePoseAndVelocity(state, std::nullopt, 1.0,
                                                nullptr, Q, &after);
  EXPECT_DOUBLES_EQUAL(2.0, mean.pose(0), 1e-9);
  EXPECT_DOUBLES_EQUAL(1.0, mean.vel(0), 1e-9);
  EXPECT(assert_equal(Matrix(Matrix::Constant(2, 2, 0.25)), after - before));
}

/* ************************************************************************* */
// Asking for the covariance does not change the extrapolated state.
TEST(Interpolator, ExtrapolatedMeanWithCovariance) {
  const auto& data = fixture();
  const Interpolator<Pose3> interpolator(data.Q_se3);
  const TimestampedPoseVelocity<Pose3> state(data.p0_se3, data.v0_se3, 0.0);
  const auto P = std::make_shared<Matrix>(Matrix::Identity(12, 12));
  for (double t : {-2.0, 3.0}) {
    Matrix covariance;
    const auto expected =
        interpolator.interpolatePoseAndVelocity(state, std::nullopt, t);
    const auto actual = interpolator.interpolatePoseAndVelocity(
        state, std::nullopt, t, nullptr, P, &covariance);
    EXPECT(assert_equal(expected.pose, actual.pose, 1e-12));
    EXPECT(assert_equal(expected.vel, actual.vel, 1e-12));
  }
}

/* ************************************************************************* */
/* COMMON-VELOCITY TESTS
 * These tests check that if the velocities are the same at the two endpoints,
 * and the second pose is obtained by applying the common velocity to the first,
 * then the interpolated velocity should be the same as well, and the pose
 * should be linear interpolation in the tangent space.
 */

TEST(Interpolator, InterpolatePoseAndVelocityP1) {
  const auto& data = fixture();
  Interpolator<Point1> interpolator(data.Q_p1);
  Vector1 v_common(2.0);
  Point1 p0_p1_common_v = data.p0_p1;
  Point1 p1_p1_common_v = p0_p1_common_v + data.timestep * v_common;
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point1>(p0_p1_common_v, v_common, 0.0),
        TimestampedPoseVelocity<Point1>(p1_p1_common_v, v_common,
                                        data.timestep),
        data.timestep * ratio);
    Point1 expectedPose = p0_p1_common_v + ratio * data.timestep * v_common;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(v_common, pvtau.vel));
  }
}
/* ************************************************************************* */
TEST(Interpolator, InterpolatePoseAndVelocityP2) {
  const auto& data = fixture();
  Interpolator<Point2> interpolator(data.Q_p2);
  Vector2 v_common(0.5, -0.5);
  Point2 p0_p2_common_v = data.p0_p2;
  Point2 p1_p2_common_v = p0_p2_common_v + data.timestep * v_common;
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point2>(p0_p2_common_v, v_common, 0.0),
        TimestampedPoseVelocity<Point2>(p1_p2_common_v, v_common,
                                        data.timestep),
        data.timestep * ratio);
    Point2 expectedPose = p0_p2_common_v + ratio * data.timestep * v_common;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(v_common, pvtau.vel));
  }
}
/* ************************************************************************* */
TEST(Interpolator, InterpolatePoseAndVelocityP3) {
  const auto& data = fixture();
  Interpolator<Point3> interpolator(data.Q_p3);
  Vector3 v_common(0.5, -0.5, 0.5);
  Point3 p0_p3_common_v = data.p0_p3;
  Point3 p1_p3_common_v = p0_p3_common_v + data.timestep * v_common;
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point3>(p0_p3_common_v, v_common, 0.0),
        TimestampedPoseVelocity<Point3>(p1_p3_common_v, v_common,
                                        data.timestep),
        data.timestep * ratio);
    Point3 expectedPose = p0_p3_common_v + ratio * data.timestep * v_common;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(v_common, pvtau.vel));
  }
}
/* ************************************************************************* */

TEST(Interpolator, InterpolatePoseAndVelocitySE2) {
  const auto& data = fixture();
  Interpolator<Pose2> interpolator(data.Q_se2);
  Vector3 v_common(0.65, -0.1, 0.15);
  Pose2 p0_se2_common_v = data.p0_se2;
  Pose2 p1_se2_common_v = p0_se2_common_v.expmap(data.timestep * v_common);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(p0_se2_common_v, v_common, 0.0),
        TimestampedPoseVelocity<Pose2>(p1_se2_common_v, v_common,
                                       data.timestep),
        data.timestep * ratio);
    Pose2 expectedPose =
        p0_se2_common_v.expmap(ratio * data.timestep * v_common);
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(v_common, pvtau.vel));
  }
}

/* ************************************************************************* */
TEST(Interpolator, InterpolatePoseAndVelocitySE3) {
  const auto& data = fixture();
  Interpolator<Pose3> interpolator(data.Q_se3);
  Vector6 v_common(0.15, -0.25, 0.35, 0.45, -0.55, 0.65);
  Pose3 p0_se3_common_v = data.p0_se3;
  Pose3 p1_se3_common_v = p0_se3_common_v.expmap(data.timestep * v_common);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(p0_se3_common_v, v_common, 0.0),
        TimestampedPoseVelocity<Pose3>(p1_se3_common_v, v_common,
                                       data.timestep),
        data.timestep * ratio);
    Pose3 expectedPose =
        p0_se3_common_v.expmap(ratio * data.timestep * v_common);
    double tol = 1e-8;  // larger tolerance since Lie groups have approximations
    CHECK(assert_equal(expectedPose, pvtau.pose, tol));
    CHECK(assert_equal(v_common, pvtau.vel, tol));
  }
}

/* ************************************************************************* */
/* EXTRAPOLATION TESTS
 * These tests check that extrapolation works correctly when the query time is
 * outside the interval. The extrapolated pose should be the same as if we
 * applied the velocity to the last pose.
 */
TEST(Interpolator, ExtrapolatePoseAndVelocityP1) {
  const auto& data = fixture();
  Interpolator<Point1> interpolator(data.Q_p1);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point1>(data.p0_p1, data.v0_p1, 0.0),
        TimestampedPoseVelocity<Point1>(data.p1_p1, data.v1_p1, data.timestep),
        -data.timestep * ratio);
    Point1 expectedPose = data.p0_p1 + (-ratio) * data.timestep * data.v0_p1;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v0_p1, pvtau.vel));

    pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point1>(data.p0_p1, data.v0_p1, -data.timestep),
        TimestampedPoseVelocity<Point1>(data.p1_p1, data.v1_p1, 0.0),
        data.timestep * ratio);
    expectedPose = data.p1_p1 + (ratio)*data.timestep * data.v1_p1;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v1_p1, pvtau.vel));
  }
}
/* ************************************************************************* */
TEST(Interpolator, ExtrapolatePoseAndVelocityP2) {
  const auto& data = fixture();
  Interpolator<Point2> interpolator(data.Q_p2);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point2>(data.p0_p2, data.v0_p2, 0.0),
        TimestampedPoseVelocity<Point2>(data.p1_p2, data.v1_p2, data.timestep),
        -data.timestep * ratio);
    Point2 expectedPose = data.p0_p2 + (-ratio) * data.timestep * data.v0_p2;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v0_p2, pvtau.vel));

    pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point2>(data.p0_p2, data.v0_p2, -data.timestep),
        TimestampedPoseVelocity<Point2>(data.p1_p2, data.v1_p2, 0.0),
        data.timestep * ratio);
    expectedPose = data.p1_p2 + (ratio)*data.timestep * data.v1_p2;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v1_p2, pvtau.vel));
  }
}
/* ************************************************************************* */
TEST(Interpolator, ExtrapolatePoseAndVelocityP3) {
  const auto& data = fixture();
  Interpolator<Point3> interpolator(data.Q_p3);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point3>(data.p0_p3, data.v0_p3, 0.0),
        TimestampedPoseVelocity<Point3>(data.p1_p3, data.v1_p3, data.timestep),
        -data.timestep * ratio);
    Point3 expectedPose = data.p0_p3 + (-ratio) * data.timestep * data.v0_p3;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v0_p3, pvtau.vel));

    pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point3>(data.p0_p3, data.v0_p3, -data.timestep),
        TimestampedPoseVelocity<Point3>(data.p1_p3, data.v1_p3, 0.0),
        data.timestep * ratio);
    expectedPose = data.p1_p3 + (ratio)*data.timestep * data.v1_p3;
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v1_p3, pvtau.vel));
  }
}

/* ************************************************************************* */
TEST(Interpolator, ExtrapolatePoseAndVelocitySE2) {
  const auto& data = fixture();
  Interpolator<Pose2> interpolator(data.Q_se2);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(data.p0_se2, data.v0_se2, 0.0),
        TimestampedPoseVelocity<Pose2>(data.p1_se2, data.v1_se2, data.timestep),
        -data.timestep * ratio);
    Pose2 expectedPose =
        data.p0_se2.expmap(-ratio * data.timestep * data.v0_se2);
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v0_se2, pvtau.vel));

    pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(data.p0_se2, data.v0_se2,
                                       -data.timestep),
        TimestampedPoseVelocity<Pose2>(data.p1_se2, data.v1_se2, 0.0),
        data.timestep * ratio);
    expectedPose = data.p1_se2.expmap(ratio * data.timestep * data.v1_se2);
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v1_se2, pvtau.vel));
  }
}

/* ************************************************************************* */
TEST(Interpolator, ExtrapolatePoseAndVelocitySE3) {
  const auto& data = fixture();
  Interpolator<Pose3> interpolator(data.Q_se3);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(data.p0_se3, data.v0_se3, 0.0),
        TimestampedPoseVelocity<Pose3>(data.p1_se3, data.v1_se3, data.timestep),
        -data.timestep * ratio);
    Pose3 expectedPose =
        data.p0_se3.expmap(-ratio * data.timestep * data.v0_se3);
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v0_se3, pvtau.vel));

    pvtau = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(data.p0_se3, data.v0_se3,
                                       -data.timestep),
        TimestampedPoseVelocity<Pose3>(data.p1_se3, data.v1_se3, 0.0),
        data.timestep * ratio);
    expectedPose = data.p1_se3.expmap(ratio * data.timestep * data.v1_se3);
    CHECK(assert_equal(expectedPose, pvtau.pose));
    CHECK(assert_equal(data.v1_se3, pvtau.vel));
  }
}

/* ************************************************************************* */
/* FORWARD-BACKWARD TESTS
 * These tests check that interpolating forward is the same as interpolating
 * backward with negative velocities. Should be exact for vector spaces (Point1,
 * Point2, Point3), and approximate for Lie groups (Pose2, Pose3).
 */
TEST(Interpolator, ForwardBackwardP1) {
  const auto& data = fixture();
  Interpolator<Point1> interpolator(data.Q_p1);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point1>(data.p0_p1, data.v0_p1, 0.0),
        TimestampedPoseVelocity<Point1>(data.p1_p1, data.v1_p1, data.timestep),
        data.timestep * ratio);
    // swap poses and velocities, make velocities negative
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point1>(data.p1_p1, -data.v1_p1, 0.0),
        TimestampedPoseVelocity<Point1>(data.p0_p1, -data.v0_p1, data.timestep),
        data.timestep * (1 - ratio));
    double tol = 1e-8;
    CHECK(assert_equal(pvtau1.pose, pvtau2.pose, tol));
    CHECK(assert_equal(pvtau1.vel, (-pvtau2.vel).eval(), tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, ForwardBackwardP2) {
  const auto& data = fixture();
  Interpolator<Point2> interpolator(data.Q_p2);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point2>(data.p0_p2, data.v0_p2, 0.0),
        TimestampedPoseVelocity<Point2>(data.p1_p2, data.v1_p2, data.timestep),
        data.timestep * ratio);
    // swap poses and velocities, make velocities negative
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point2>(data.p1_p2, -data.v1_p2, 0.0),
        TimestampedPoseVelocity<Point2>(data.p0_p2, -data.v0_p2, data.timestep),
        data.timestep * (1 - ratio));
    double tol = 1e-8;
    CHECK(assert_equal(pvtau1.pose, pvtau2.pose, tol));
    CHECK(assert_equal(pvtau1.vel, (-pvtau2.vel).eval(), tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, ForwardBackwardP3) {
  const auto& data = fixture();
  Interpolator<Point3> interpolator(data.Q_p3);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point3>(data.p0_p3, data.v0_p3, 0.0),
        TimestampedPoseVelocity<Point3>(data.p1_p3, data.v1_p3, data.timestep),
        data.timestep * ratio);
    // swap poses and velocities, make velocities negative
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point3>(data.p1_p3, -data.v1_p3, 0.0),
        TimestampedPoseVelocity<Point3>(data.p0_p3, -data.v0_p3, data.timestep),
        data.timestep * (1 - ratio));
    double tol = 1e-8;
    CHECK(assert_equal(pvtau1.pose, pvtau2.pose, tol));
    CHECK(assert_equal(pvtau1.vel, (-pvtau2.vel).eval(), tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, ForwardBackwardSE2) {
  const auto& data = fixture();
  Interpolator<Pose2> interpolator(data.Q_se2);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(data.p0_se2, data.v0_se2, 0.0),
        TimestampedPoseVelocity<Pose2>(data.p1_se2, data.v1_se2, data.timestep),
        data.timestep * ratio);
    // swap poses and velocities, make velocities negative
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(data.p1_se2, -data.v1_se2, 0.0),
        TimestampedPoseVelocity<Pose2>(data.p0_se2, -data.v0_se2,
                                       data.timestep),
        data.timestep * (1 - ratio));
    double tol = 1e-3;  // larger tolerance since Lie groups have approximations
    CHECK(assert_equal(pvtau1.pose, pvtau2.pose, tol));
    CHECK(assert_equal(pvtau1.vel, (-pvtau2.vel).eval(), tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, ForwardBackwardSE3) {
  const auto& data = fixture();
  Interpolator<Pose3> interpolator(data.Q_se3);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(data.p0_se3, data.v0_se3, 0.0),
        TimestampedPoseVelocity<Pose3>(data.p1_se3, data.v1_se3, data.timestep),
        data.timestep * ratio);
    // swap poses and velocities, make velocities negative
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(data.p1_se3, -data.v1_se3, 0.0),
        TimestampedPoseVelocity<Pose3>(data.p0_se3, -data.v0_se3,
                                       data.timestep),
        data.timestep * (1 - ratio));
    double tol = 1e-2;  // larger tolerance since Lie groups have approximations
    CHECK(assert_equal(pvtau1.pose, pvtau2.pose, tol));
    CHECK(assert_equal(pvtau1.vel, (-pvtau2.vel).eval(), tol));
  }
}

/* ************************************************************************* */
/* FRAME TRANSFORMATION TESTS
 * These tests check that the interpolator is agnostic to the frame of
 * reference. The test is done by transforming the poses and velocities to a
 * different frame and checking if the interpolation is consistent. Note: we
 * separate rotation and translation in SE2 and SE3 to avoid coupling effects.
 */
TEST(Interpolator, FrameTranslationP1) {
  const auto& data = fixture();
  Point1 T_frame(0.5);  // simple translation
  Point1 p0_transformed = data.p0_p1 + T_frame;
  Point1 p1_transformed = data.p1_p1 + T_frame;
  Interpolator<Point1> interpolator(data.Q_p1);

  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    // pvtau1: Interpolate in the original frame
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point1>(data.p0_p1, data.v0_p1, 0.0),
        TimestampedPoseVelocity<Point1>(data.p1_p1, data.v1_p1, data.timestep),
        data.timestep * ratio);

    // pvtau2: Interpolate in the transformed frame
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point1>(p0_transformed, data.v0_p1, 0.0),
        TimestampedPoseVelocity<Point1>(p1_transformed, data.v1_p1,
                                        data.timestep),
        data.timestep * ratio);

    // Transform pvtau2 back to the original frame
    Point1 pvtau2_pose = pvtau2.pose - T_frame;
    Vector1 pvtau2_velocity = pvtau2.vel;  // body-frame velocity is invariant

    double tol = 1e-8;  // should be exact for Point1
    CHECK(assert_equal(pvtau1.pose, pvtau2_pose, tol));
    CHECK(assert_equal(pvtau1.vel, pvtau2_velocity, tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, FrameTranslationP2) {
  const auto& data = fixture();
  Point2 T_frame(0.5, -0.3);  // simple translation
  Point2 p0_transformed = data.p0_p2 + T_frame;
  Point2 p1_transformed = data.p1_p2 + T_frame;
  Interpolator<Point2> interpolator(data.Q_p2);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    // pvtau1: Interpolate in the original frame
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point2>(data.p0_p2, data.v0_p2, 0.0),
        TimestampedPoseVelocity<Point2>(data.p1_p2, data.v1_p2, data.timestep),
        data.timestep * ratio);

    // pvtau2: Interpolate in the transformed frame
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point2>(p0_transformed, data.v0_p2, 0.0),
        TimestampedPoseVelocity<Point2>(p1_transformed, data.v1_p2,
                                        data.timestep),
        data.timestep * ratio);
    // Transform pvtau2 back to the original frame
    Point2 pvtau2_pose = pvtau2.pose - T_frame;
    Vector2 pvtau2_velocity = pvtau2.vel;  // body-frame velocity is invariant
    double tol = 1e-8;                     // should be exact for Point2
    CHECK(assert_equal(pvtau1.pose, pvtau2_pose, tol));
    CHECK(assert_equal(pvtau1.vel, pvtau2_velocity, tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, FrameTranslationP3) {
  const auto& data = fixture();
  Point3 T_frame(0.5, -0.3, 0.2);  // simple translation
  Point3 p0_transformed = data.p0_p3 + T_frame;
  Point3 p1_transformed = data.p1_p3 + T_frame;
  Interpolator<Point3> interpolator(data.Q_p3);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    // pvtau1: Interpolate in the original frame
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point3>(data.p0_p3, data.v0_p3, 0.0),
        TimestampedPoseVelocity<Point3>(data.p1_p3, data.v1_p3, data.timestep),
        data.timestep * ratio);
    // pvtau2: Interpolate in the transformed frame
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Point3>(p0_transformed, data.v0_p3, 0.0),
        TimestampedPoseVelocity<Point3>(p1_transformed, data.v1_p3,
                                        data.timestep),
        data.timestep * ratio);
    // Transform pvtau2 back to the original frame
    Point3 pvtau2_pose = pvtau2.pose - T_frame;
    Vector3 pvtau2_velocity = pvtau2.vel;  // body-frame velocity is invariant
    double tol = 1e-8;                     // should be exact for Point3
    CHECK(assert_equal(pvtau1.pose, pvtau2_pose, tol));
    CHECK(assert_equal(pvtau1.vel, pvtau2_velocity, tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, FrameTranslationSE2) {
  const auto& data = fixture();
  Point2 T_frame(0.5, -0.3);  // simple translation
  Pose2 p0_transformed = Pose2(Rot2::Identity(), T_frame).compose(data.p0_se2);
  Pose2 p1_transformed = Pose2(Rot2::Identity(), T_frame).compose(data.p1_se2);
  Interpolator<Pose2> interpolator(data.Q_se2);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    // pvtau1: Interpolate in the original frame
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(data.p0_se2, data.v0_se2, 0.0),
        TimestampedPoseVelocity<Pose2>(data.p1_se2, data.v1_se2, data.timestep),
        data.timestep * ratio);
    // pvtau2: Interpolate in the transformed frame
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(p0_transformed, data.v0_se2, 0.0),
        TimestampedPoseVelocity<Pose2>(p1_transformed, data.v1_se2,
                                       data.timestep),
        data.timestep * ratio);
    // Transform pvtau2 back to the original frame
    Pose2 pvtau2_pose = Pose2(Rot2::Identity(), -T_frame).compose(pvtau2.pose);
    Vector3 pvtau2_velocity = pvtau2.vel;  // body-frame velocity is invariant
    double tol = 1e-8;  // should be exact for SE(2) translation
    CHECK(assert_equal(pvtau1.pose, pvtau2_pose, tol));
    CHECK(assert_equal(pvtau1.vel, pvtau2_velocity, tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, FrameTranslationSE3) {
  const auto& data = fixture();
  Point3 T_frame(0.5, -0.3, 0.2);  // simple translation
  Pose3 p0_transformed = Pose3(Rot3::Identity(), T_frame).compose(data.p0_se3);
  Pose3 p1_transformed = Pose3(Rot3::Identity(), T_frame).compose(data.p1_se3);
  Interpolator<Pose3> interpolator(data.Q_se3);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    // pvtau1: Interpolate in the original frame
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(data.p0_se3, data.v0_se3, 0.0),
        TimestampedPoseVelocity<Pose3>(data.p1_se3, data.v1_se3, data.timestep),
        data.timestep * ratio);
    // pvtau2: Interpolate in the transformed frame
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(p0_transformed, data.v0_se3, 0.0),
        TimestampedPoseVelocity<Pose3>(p1_transformed, data.v1_se3,
                                       data.timestep),
        data.timestep * ratio);
    // Transform pvtau2 back to the original frame
    Pose3 pvtau2_pose = Pose3(Rot3::Identity(), -T_frame).compose(pvtau2.pose);
    Vector6 pvtau2_velocity = pvtau2.vel;  // body-frame velocity is invariant
    double tol = 1e-8;  // should be exact for SE(3) translation
    CHECK(assert_equal(pvtau1.pose, pvtau2_pose, tol));
    CHECK(assert_equal(pvtau1.vel, pvtau2_velocity, tol));
  }
}
/* ************************************************************************* */
TEST(Interpolator, FrameRotationSE2) {
  const auto& data = fixture();
  Pose2 T_frame(Rot2(0.5), Point2(0.0, 0.0));
  Pose2 p0_transformed = T_frame.compose(data.p0_se2);
  Pose2 p1_transformed = T_frame.compose(data.p1_se2);
  Vector3 Q_se2_isotropic = Vector3::Ones() * 0.8;  // isotropic noise for SE(2)
  // Use an isotropic noise to avoid a non-isotropic noise in the new frame
  Interpolator<Pose2> interpolator(Q_se2_isotropic);

  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    // pvtau1: Interpolate in the original frame
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(data.p0_se2, data.v0_se2, 0.0),
        TimestampedPoseVelocity<Pose2>(data.p1_se2, data.v1_se2, data.timestep),
        data.timestep * ratio);

    // pvtau2: Interpolate in the transformed frame
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose2>(p0_transformed, data.v0_se2, 0.0),
        TimestampedPoseVelocity<Pose2>(p1_transformed, data.v1_se2,
                                       data.timestep),
        data.timestep * ratio);

    // Transform pvtau2 back to the original frame
    Pose2 pvtau2_pose = T_frame.inverse().compose(pvtau2.pose);
    Vector3 pvtau2_velocity = pvtau2.vel;  // body-frame velocity is invariant

    double tol = 1e-3;  // larger tolerance since Lie groups have approximations
    CHECK(assert_equal(pvtau1.pose, pvtau2_pose, tol));
    CHECK(assert_equal(pvtau1.vel, pvtau2_velocity, tol));
  }
}

/* ************************************************************************* */
TEST(Interpolator, FrameRotationSE3) {
  const auto& data = fixture();
  Pose3 T_frame(Rot3::RzRyRx(0.3, 0.2, 0.1), Point3(0.0, 0.0, 0.0));
  Pose3 p0_transformed = T_frame.compose(data.p0_se3);
  Pose3 p1_transformed = T_frame.compose(data.p1_se3);
  Vector6 Q_se3_isotropic = Vector6::Ones() * 0.8;  // isotropic noise for SE(3)
  // Use an isotropic noise to avoid a non-isotropic noise in the new frame
  Interpolator<Pose3> interpolator(Q_se3_isotropic);
  for (int sample = 0; sample <= 10; ++sample) {
    const double ratio = sample / 10.0;
    // pvtau1: Interpolate in the original frame
    auto pvtau1 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(data.p0_se3, data.v0_se3, 0.0),
        TimestampedPoseVelocity<Pose3>(data.p1_se3, data.v1_se3, data.timestep),
        data.timestep * ratio);

    // pvtau2: Interpolate in the transformed frame
    auto pvtau2 = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(p0_transformed, data.v0_se3, 0.0),
        TimestampedPoseVelocity<Pose3>(p1_transformed, data.v1_se3,
                                       data.timestep),
        data.timestep * ratio);
    // Transform pvtau2 back to the original frame
    Pose3 pvtau2_pose = T_frame.inverse().compose(pvtau2.pose);
    Vector6 pvtau2_velocity = pvtau2.vel;  // body-frame velocity is invariant
    double tol = 1e-2;  // larger tolerance since Lie groups have approximations
    CHECK(assert_equal(pvtau1.pose, pvtau2_pose, tol));
    CHECK(assert_equal(pvtau1.vel, pvtau2_velocity, tol));
  }
}

/* *************************************************************************
 */

TEST(Interpolator, PoseJacobians) {
  const auto& data = fixture();
  // Redefine poses along a smooth trajectory
  const Pose3 p0_se3 = Pose3::Expmap(Vector6(0.5, 0.0, 0.0, 0.0, 0.0, 0.0));
  const Vector6 v0_se3(1, 0.0, 0.5, 0.1, 0.0, 0.0);
  const Pose3 p1_se3 = p0_se3.expmap(data.timestep * v0_se3);
  // const Vector6 v1_se3 = v0_se3;
  const Pose3 p2_se3 = p0_se3.expmap(2 * data.timestep * v0_se3);
  const Vector6 v2_se3 = v0_se3;

  // Create Interpolator
  Interpolator<Pose3> interpolator(Vector6::Ones());

  // Get analytic Jacobians
  vector<Matrix> H(8);
  auto [pose_est, vel_est] = interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Pose3>(p0_se3, v0_se3, 0.0),
      TimestampedPoseVelocity<Pose3>(p2_se3, v2_se3, 2 * data.timestep),
      data.timestep, &H);

  // define lambda function for derivatives
  auto f = [&](auto& p0, auto& v0, auto& p2, auto& v2) {
    auto result = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(p0, v0, 0.0),
        TimestampedPoseVelocity<Pose3>(p2, v2, 2 * data.timestep),
        data.timestep);

    return p1_se3.logmap(result.pose);
  };

  // Compute numerical derivatives
  double delta = 1e-6;
  Matrix J_p0_num =
      numericalDerivative41<Vector, Pose3, Vector6, Pose3, Vector6>(
          f, p0_se3, v0_se3, p2_se3, v2_se3, delta);
  Matrix J_v0_num =
      numericalDerivative42<Vector, Pose3, Vector6, Pose3, Vector6>(
          f, p0_se3, v0_se3, p2_se3, v2_se3, delta);
  Matrix J_p2_num =
      numericalDerivative43<Vector, Pose3, Vector6, Pose3, Vector6>(
          f, p0_se3, v0_se3, p2_se3, v2_se3, delta);
  Matrix J_v2_num =
      numericalDerivative44<Vector, Pose3, Vector6, Pose3, Vector6>(
          f, p0_se3, v0_se3, p2_se3, v2_se3, delta);

  double tol = 1e-3;
  EXPECT(assert_equal(J_p0_num, H[0], tol));
  EXPECT(assert_equal(J_v0_num, H[1], tol));
  EXPECT(assert_equal(J_p2_num, H[2], tol));
  EXPECT(assert_equal(J_v2_num, H[3], tol));
}

/* *************************************************************************
 */

TEST(Interpolator, VelJacobians) {
  const auto& data = fixture();
  // Redefine poses along a smooth trajectory
  const Pose3 p0_se3 = Pose3::Expmap(Vector6(0.5, 0.0, 0.0, 0.0, 0.0, 0.0));
  const Vector6 v0_se3(1, 0.1, 0.5, 0.1, 0.1, 0.1);
  // const Pose3 p1_se3 = p0_se3.expmap(timestep * v0_se3);
  const Vector6 v1_se3 = v0_se3;
  const Pose3 p2_se3 = p0_se3.expmap(2 * data.timestep * v0_se3);
  const Vector6 v2_se3 = v0_se3;

  // Create Interpolator
  Interpolator<Pose3> interpolator(Vector6::Ones());

  // Get analytic Jacobians
  vector<Matrix> H(8);
  auto [pose_est, vel_est] = interpolator.interpolatePoseAndVelocity(
      TimestampedPoseVelocity<Pose3>(p0_se3, v0_se3, 0.0),
      TimestampedPoseVelocity<Pose3>(p2_se3, v2_se3, 2 * data.timestep),
      data.timestep, &H);

  // define lambda function for derivatives
  auto f = [&](auto& p0, auto& v0, auto& p2, auto& v2) {
    auto result = interpolator.interpolatePoseAndVelocity(
        TimestampedPoseVelocity<Pose3>(p0, v0, 0.0),
        TimestampedPoseVelocity<Pose3>(p2, v2, 2 * data.timestep),
        data.timestep);
    Vector6 err = result.vel - v1_se3;
    return err;
  };

  // Compute numerical derivatives
  double delta = 1e-5;  // delta
  double tol = 1e-2;    // tolerance
  Matrix J_p0_num =
      numericalDerivative41<Vector6, Pose3, Vector6, Pose3, Vector6>(
          f, p0_se3, v0_se3, p2_se3, v2_se3, delta);
  Matrix J_v0_num =
      numericalDerivative42<Vector6, Pose3, Vector6, Pose3, Vector6>(
          f, p0_se3, v0_se3, p2_se3, v2_se3, delta);
  Matrix J_p2_num =
      numericalDerivative43<Vector6, Pose3, Vector6, Pose3, Vector6>(
          f, p0_se3, v0_se3, p2_se3, v2_se3, delta);
  Matrix J_v2_num =
      numericalDerivative44<Vector6, Pose3, Vector6, Pose3, Vector6>(
          f, p0_se3, v0_se3, p2_se3, v2_se3, delta);
  EXPECT(assert_equal(J_v0_num, H[5], tol));
  EXPECT(assert_equal(J_p2_num, H[6], tol));
  EXPECT(assert_equal(J_p0_num, H[4], tol));
  EXPECT(assert_equal(J_v2_num, H[7], tol));
}

/* ************************************************************************* */
/* LAMBDA AND PSI TESTS
check that computation of psi and lambda using Eq. (11.41) in the book is
consistent with Eq. (5.23) in the paper. */

TEST(Interpolator, LambdaPsiConsistencyP1) {
  const auto& data = fixture();
  Interpolator<Point1> interpolator(data.Q_p1);
  for (int sample = 1; sample <= 9; ++sample) {
    const double ratio = sample / 10.0;
    // get lambda and psi using Eq. (11.41) in the book
    auto [Lambda_book, Psi_book] =
        interpolator.getLambdaPsi(0.0, data.timestep, data.timestep * ratio);

    // get lambda and psi using Eq. (5.23) in the paper
    auto tpvk = TimestampedPoseVelocity<Point1>(data.p0_p1, data.v0_p1, 0.0);
    auto tpvkp1 =
        TimestampedPoseVelocity<Point1>(data.p1_p1, data.v1_p1, data.timestep);
    auto pvtau = interpolator.interpolatePoseAndVelocity(tpvk, tpvkp1,
                                                         data.timestep * ratio);
    auto tpvtau = TimestampedPoseVelocity<Point1>(pvtau, data.timestep * ratio);
    Matrix Lambda_paper, Psi_paper;
    (void)interpolator.computeConditionalCov(tpvk, tpvkp1, tpvtau,
                                             &Lambda_paper, &Psi_paper);
    EXPECT(assert_equal(Lambda_paper, Lambda_book));
    EXPECT(assert_equal(Psi_paper, Psi_book));
  }
}

/* ************************************************************************* */
TEST(Interpolator, LambdaPsiConsistencyP2) {
  const auto& data = fixture();
  Interpolator<Point2> interpolator(data.Q_p2);
  for (int sample = 1; sample <= 9; ++sample) {
    const double ratio = sample / 10.0;
    // get lambda and psi using Eq. (11.41) in the book
    auto [Lambda_book, Psi_book] =
        interpolator.getLambdaPsi(0.0, data.timestep, data.timestep * ratio);

    // get lambda and psi using Eq. (5.23) in the paper
    auto tpvk = TimestampedPoseVelocity<Point2>(data.p0_p2, data.v0_p2, 0.0);
    auto tpvkp1 =
        TimestampedPoseVelocity<Point2>(data.p1_p2, data.v1_p2, data.timestep);
    auto pvtau = interpolator.interpolatePoseAndVelocity(tpvk, tpvkp1,
                                                         data.timestep * ratio);
    auto tpvtau = TimestampedPoseVelocity<Point2>(pvtau, data.timestep * ratio);
    Matrix Lambda_paper, Psi_paper;
    (void)interpolator.computeConditionalCov(tpvk, tpvkp1, tpvtau,
                                             &Lambda_paper, &Psi_paper);
    EXPECT(assert_equal(Lambda_paper, Lambda_book));
    EXPECT(assert_equal(Psi_paper, Psi_book));
  }
}

/* ************************************************************************* */
TEST(Interpolator, LambdaPsiConsistencyP3) {
  const auto& data = fixture();
  Interpolator<Point3> interpolator(data.Q_p3);
  for (int sample = 1; sample <= 9; ++sample) {
    const double ratio = sample / 10.0;
    // get lambda and psi using Eq. (11.41) in the book
    auto [Lambda_book, Psi_book] =
        interpolator.getLambdaPsi(0.0, data.timestep, data.timestep * ratio);

    // get lambda and psi using Eq. (5.23) in the paper
    auto tpvk = TimestampedPoseVelocity<Point3>(data.p0_p3, data.v0_p3, 0.0);
    auto tpvkp1 =
        TimestampedPoseVelocity<Point3>(data.p1_p3, data.v1_p3, data.timestep);
    auto pvtau = interpolator.interpolatePoseAndVelocity(tpvk, tpvkp1,
                                                         data.timestep * ratio);
    auto tpvtau = TimestampedPoseVelocity<Point3>(pvtau, data.timestep * ratio);
    Matrix Lambda_paper, Psi_paper;
    (void)interpolator.computeConditionalCov(tpvk, tpvkp1, tpvtau,
                                             &Lambda_paper, &Psi_paper);
    EXPECT(assert_equal(Lambda_paper, Lambda_book));
    EXPECT(assert_equal(Psi_paper, Psi_book));
  }
}

/* ************************************************************************* */
TEST(Interpolator, LambdaPsiExternal) {
  const auto& data = fixture();
  Interpolator<Point3> interpolator(data.Q_p3);
  using MatPair = Interpolator<Point3>::LambdaPsiMats;
  double ratio = 0.5;
  // get lambda and psi
  auto lambda_psi_ptr = std::make_shared<MatPair>(
      interpolator.getLambdaPsi(0.0, data.timestep, data.timestep * ratio));

  // get lambda and psi using Eq. (5.23) in the paper
  auto tpvk = TimestampedPoseVelocity<Point3>(data.p0_p3, data.v0_p3, 0.0);
  auto tpvkp1 =
      TimestampedPoseVelocity<Point3>(data.p1_p3, data.v1_p3, data.timestep);
  auto pvtau = interpolator.interpolatePoseAndVelocity(tpvk, tpvkp1,
                                                       data.timestep * ratio);
  auto pvtau_alt = interpolator.interpolatePoseAndVelocity(
      tpvk, tpvkp1, data.timestep * ratio, nullptr, nullptr, nullptr,
      lambda_psi_ptr);

  EXPECT(assert_equal(pvtau.pose, pvtau_alt.pose));
  EXPECT(assert_equal(pvtau.vel, pvtau_alt.vel));
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
