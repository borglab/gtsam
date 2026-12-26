/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/DopplerFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/navigation/NhcFactor.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/nonlinear/ExpressionInputFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/factorTesting.h>
#include <gtsam/sam/RangeFactor.h>
#include <gtsam/slam/ProjectionFactor.h>
#include <gtsam/slam/StereoFactor.h>
#include <gtsam/slam/expressions.h>

using namespace gtsam;
using namespace gtsam::symbol_shorthand;

// Reuse the cached expression until the input keys change.
TEST(SensorExpressions, ReuseExpression) {
  internal::SensorExpression<Vector3> cache;
  Values values;
  values.insert(8, Point3(1, 0, 0));
  values.insert(2, Point3(0, 1, 0));
  size_t builds = 0;
  auto evaluate = [&](Key key, OptionalMatrixVecType H = nullptr) {
    return cache.evaluate(values, {key}, H, [&] {
      ++builds;
      return cross(Vector3_(key), Vector3_(Vector3(0, 0, 1)));
    });
  };
  EXPECT(assert_equal(Vector3(0, -1, 0), evaluate(8)));
  values.update(8, Point3(2, 0, 0));
  std::vector<Matrix> H;
  EXPECT(assert_equal(Vector3(0, -2, 0), evaluate(8, &H)));
  EXPECT(builds == 1);
  EXPECT(assert_equal(Vector3(1, 0, 0), evaluate(2, &H)));
  EXPECT(builds == 2);
}

// Compare the same mounting as a fixed offset and as independent variables.
TEST(SensorExpressions, Mounting) {
  const Pose3 pose(Rot3::Ypr(.15, .1, -.2), Point3(1, 2, 3));
  const Pose3 mount(Rot3::Ypr(.1, -.08, .03), Point3(.5, .2, .1));
  const auto one = noiseModel::Unit::Create(1);
  const auto two = noiseModel::Unit::Create(2);
  const auto three = noiseModel::Unit::Create(3);
  const auto K = std::make_shared<Cal3_S2>(500, 500, 0, 320, 240);
  const auto Ks = std::make_shared<Cal3_S2Stereo>(500, 500, 0, 320, 240, .2);
  using Mono = GenericProjectionFactor<Pose3, Point3>;
  using Stereo = GenericStereoFactor<Pose3, Point3>;
  const Point2 pixel(320, 240);
  const StereoPoint2 pair(320, 300, 240);
  const Unit3 gravity(0, 0, 1), measured(.1, .2, 1);
  Values values;
  values.insert(X(0), pose);
  values.insert(L(0), Point3(2, 3, 10));
  values.insert(R(0), mount.rotation());
  values.insert(P(0), mount.translation());
  values.insert(E(0), mount);
  values.insert(X(1), NavState(pose, Vector3::Zero()));
  auto check = [&](const NoiseModelFactor& fixed,
                   const NoiseModelFactor& variable) {
    EXPECT(assert_equal(fixed.unwhitenedError(values),
                        variable.unwhitenedError(values), 1e-9));
    EXPECT_CORRECT_FACTOR_JACOBIANS(variable, values, 1e-5, 1e-5);
    CHECK(variable.linearize(values));
  };
  check(Mono(pixel, two, X(0), L(0), K, mount),
        Mono(pixel, two, X(0), L(0), K, E(0)));
  check(Stereo(pair, three, X(0), L(0), Ks, mount),
        Stereo(pair, three, X(0), L(0), Ks, E(0)));
  const Key stereoKey = symbol_shorthand::K(1);
  values.insert(stereoKey, *Ks);
  check(Stereo(pair, three, X(0), L(0), Ks, mount),
        Stereo(pair, three, X(0), L(0), stereoKey, E(0)));
  using Range = RangeFactorWithTransform<Pose3, Point3>;
  check(Range(X(0), L(0), 7., mount, one), Range(X(0), L(0), 7., E(0), one));
  values.insert(B(0), .2);
  using BiasedRange = RangeFactorWithTransformBias<Pose3, Point3>;
  check(BiasedRange(X(0), L(0), B(0), 7., mount, one),
        BiasedRange(X(0), L(0), B(0), 7., E(0), one));
  check(AttitudeFactor<Pose3>(X(0), gravity, measured, mount.rotation(), two),
        AttitudeFactor<Pose3>(X(0), gravity, measured, R(0), two));
  const Point3 gps(4, 5, 6);
  check(GPSFactorArm(X(0), gps, mount.translation(), three),
        GPSFactorArm(X(0), gps, P(0), three));
  check(GPSFactor2Arm(X(1), gps, mount.translation(), three),
        GPSFactor2Arm(X(1), gps, P(0), three));
}

// Check the nonholonomic constraint with pitch and yaw as calibration inputs.
TEST(SensorExpressions, PitchYaw) {
  const auto noise = noiseModel::Unit::Create(2);
  const Vector3 omega(.4, -.1, .3), arm(.5, .2, -.1);
  const Rot3 reference = Rot3::Ypr(.2, .1, .5);
  Values values;
  values.insert(X(0), Pose3());
  values.insert(V(0), Vector3(3, 4, 1));
  values.insert(P(0), arm);
  values.insert(M(0), Vector2(.1, -.2));
  const NhcFactor fixed(X(0), V(0), omega, arm, reference, noise);
  const NhcFactor keyed(X(0), V(0), omega, P(0), reference, noise);
  EXPECT(assert_equal(fixed.unwhitenedError(values),
                      keyed.unwhitenedError(values)));
  EXPECT_CORRECT_FACTOR_JACOBIANS(keyed, values, 1e-5, 1e-6);
  const NhcFactorCalib expected(X(0), V(0), M(0), omega, arm, noise, reference);
  for (const auto& factor :
       {NhcFactor(X(0), V(0), omega, arm, M(0), reference, noise),
        NhcFactor(X(0), V(0), omega, P(0), M(0), reference, noise)}) {
    EXPECT(assert_equal(expected.unwhitenedError(values),
                        factor.unwhitenedError(values)));
    EXPECT_CORRECT_FACTOR_JACOBIANS(factor, values, 1e-5, 1e-6);
    CHECK(factor.linearize(values));
  }
}

// Known body poses and noncoplanar targets constrain a shared mounting and
// intrinsics. Fix either input by replacing its key with a constant.
TEST(SensorExpressions, CameraCalibration) {
  const Pose3 mount(Rot3::Ypr(.08, -.04, .03), Point3(.2, .1, .4));
  const Cal3_S2 K(510, 490, .5, 320, 240);
  const Key extrinsic = P(0), intrinsic = symbol_shorthand::K(0);
  const auto noise = noiseModel::Unit::Create(2);
  for (bool fitMount : {false, true}) {
    for (bool fitK : {false, true}) {
      if (!fitMount && !fitK) continue;
      NonlinearFactorGraph graph;
      Values initial;
      if (fitMount) initial.insert(extrinsic, Pose3());
      if (fitK) initial.insert(intrinsic, Cal3_S2(500, 500, 0, 310, 230));
      using Camera = GenericProjectionFactor<>;
      for (int i = 0; i < 3; ++i) {
        const Pose3 body(Rot3::Ypr(.1 * i, .04 * i, -.02 * i),
                         Point3(i, .2 * i, 0));
        const PinholeCamera<Cal3_S2> camera(body.compose(mount), K);
        for (int j = 0; j < 10; ++j) {
          const Point3 point(1 + std::cos(j), std::sin(j), 5 + .3 * j);
          if (!j) {
            initial.insert(X(i), body);
            graph.addPrior(X(i), body, noiseModel::Isotropic::Sigma(6, 1e-5));
          }
          if (!i) {
            initial.insert(L(j), point);
            graph.addPrior(L(j), point, noiseModel::Isotropic::Sigma(3, 1e-5));
          }
          const auto pixel = camera.project(point);
          const Camera factor =
              !fitK ? Camera(pixel, noise, X(i), L(j),
                             std::make_shared<Cal3_S2>(K), extrinsic)
              : fitMount
                  ? Camera(pixel, noise, X(i), L(j), intrinsic, extrinsic)
                  : Camera(pixel, noise, X(i), L(j), intrinsic, mount);
          if (!i && !j) {
            EXPECT_CORRECT_FACTOR_JACOBIANS(factor, initial, 1e-5, 1e-5);
          }
          graph.add(factor);
        }
      }
      const auto result =
          LevenbergMarquardtOptimizer(graph, initial).optimize();
      if (fitMount)
        EXPECT(assert_equal(mount, result.at<Pose3>(extrinsic), 1e-6));
      if (fitK) EXPECT(assert_equal(K, result.at<Cal3_S2>(intrinsic), 1e-5));
    }
  }
}

// An empty batch needs no state. Reusing an ambiguity adds only one column.
TEST(SensorExpressions, BatchKeys) {
  const auto antenna = transformFrom(Pose3_(X(0)), Point3_(L(0)));
  DoubleDifferenceCarrierPhaseFactor batch(X(0), gnss::ClockElimination::Projection);
  const ExpressionInputFactor initial(batch, X(0), antenna);
  const Values empty;
  EXPECT_DOUBLES_EQUAL(0.0, initial.error(empty), 1e-12);
  EXPECT(initial.linearize(empty) != nullptr);
  const Point3 sat(2e7, 0, 0);
  const gnss::DifferencedCarrierPhase cp(.19, Point3::Zero(), sat, sat);
  batch.add(N(0), cp, 0.0);
  batch.add(N(0), cp, 1.0);
  const ExpressionInputFactor phase(batch, X(0), antenna);
  EXPECT(phase.size() == 3);
  EXPECT(phase.keys().back() == N(0));
  EXPECT(phase.dim() == 2);
}

// Binding the receiver must preserve the projected, robust linearization.
TEST(SensorExpressions, ProjectedCarrierPhase) {
  const auto mode = gnss::ClockElimination::Projection;
  const auto huber = noiseModel::mEstimator::Huber::Create(
      1.345, noiseModel::mEstimator::Base::Scalar);
  const Pose3 pose(Rot3::Ypr(.7, .1, -.2), Point3(100, 20, 10));
  const Point3 arm(.5, -.4, 1.2);
  const Vector3 omega(.3, -.1, .5);
  const gnss::LeverArm variable(L(0), omega);
  DoubleDifferenceCarrierPhaseFactorArm batch(X(0), variable, mode, huber);
  DoubleDifferencePseudorangeFactorArm code(X(0), variable, mode);
  SingleDifferenceDopplerFactorArm rate(X(0), V(0), variable, mode);
  DoubleDifferenceCarrierPhaseFactorArm fixed(X(0), gnss::LeverArm(arm), mode,
                                             huber);
  Values values;
  values.insert(X(0), pose);
  values.insert(L(0), arm);
  values.insert(V(0), Vector3(1, 2, 3));
  for (size_t i = 0; i < 5; ++i) {
    const Point3 sat(2e7 * std::cos(i), 2e7 * std::sin(i), 1.5e7);
    const gnss::DifferencedCarrierPhase cp(.19, Point3::Zero(), sat, sat);
    values.insert(N(i), static_cast<double>(i));
    const double observed = cp(pose.transformFrom(arm), i) + 2;
    code.add(gnss::DifferencedPseudorange(Point3::Zero(), sat, sat), 0., .2);
    rate.add(gnss::RangeRate(sat, Vector3(0, 1000, 500), pose.translation()),
             0., .2);
    batch.add(N(i), cp, observed, .2);
    fixed.add(N(i), cp, observed, .2);
  }
  EXPECT_CORRECT_FACTOR_JACOBIANS(batch, values, 1e-3, 5e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(code, values, 1e-3, 5e-5);
  EXPECT_CORRECT_FACTOR_JACOBIANS(rate, values, 1e-5, 1e-6);

  // Perturb one ambiguity to activate Huber weighting.
  values.update(N(0), 30.);
  EXPECT_DOUBLES_EQUAL(fixed.error(values), batch.error(values), 1e-9);
  const auto a = std::dynamic_pointer_cast<JacobianFactor>(fixed.linearize(values));
  const auto b =
      std::dynamic_pointer_cast<JacobianFactor>(batch.linearize(values));
  CHECK(a && b);
  EXPECT(assert_equal(Vector(a->getb()), Vector(b->getb()), 1e-9));
  for (Key key : fixed.keys())
    EXPECT(assert_equal(Matrix(a->getA(key)), Matrix(b->getA(key)), 1e-9));
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
