/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    testGnssCommon.cpp
 * @brief   Unit tests for shared GNSS utilities (gnss::geometricRange).
 * @date   April 16, 2026
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/base/utilities.h>
#include <gtsam/gnss/CarrierPhaseFactor.h>
#include <gtsam/gnss/DopplerFactor.h>
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/GnssEpoch.h>
#include <gtsam/gnss/PseudorangeFactor.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <type_traits>

using namespace gtsam;

// At the equator on the prime meridian, ENU axes are ECEF Y, Z, X.
TEST(GnssCommon, EquatorialFrame) {
  const Point3 origin = gnss::ecefFromLla(0, 0);
  const Rot3 rotation = gnss::enuRotationFromEcef(0, 0);
  EXPECT(assert_equal(Point3(6378137, 0, 0), origin));
  EXPECT(assert_equal(Point3(6378140, 1, 2),
                      gnss::ecefFromEnu(Point3(1, 2, 3), origin, rotation)));
}

// Compare with GeographicLib's DeKalb-Peachtree runway baseline.
TEST(GnssCommon, RunwayBaseline) {
  const Point3 origin = gnss::ecefFromLla(33.86998, -84.30626, 274);
  const Rot3 rotation = gnss::enuRotationFromEcef(33.86998, -84.30626);
  const Point3 runway = gnss::ecefFromLla(33.87071, -84.30482, 274);
  const Point3 enu = gnss::enuFromEcef(runway, origin, rotation);
  EXPECT(assert_equal(Point3(133.24, 80.98, 0), enu, 0.01));
  EXPECT(assert_equal(runway, gnss::ecefFromEnu(enu, origin, rotation), 1e-8));
}

// Batched conversions preserve trajectory order and agree with single points.
TEST(GnssCommon, Trajectory) {
  const Point3 origin = gnss::ecefFromLla(33.7756, -84.3963, 290);
  const Rot3 rotation = gnss::enuRotationFromEcef(33.7756, -84.3963);
  const Matrix enu{{0, 0, 0}, {35, -15, 2}};
  const Matrix ecef = gnss::ecefFromEnu(enu, origin, rotation);
  EXPECT(assert_equal(origin, Point3(ecef.row(0).transpose())));
  EXPECT(assert_equal(gnss::ecefFromEnu(Point3(35, -15, 2), origin, rotation),
                      Point3(ecef.row(1).transpose()), 1e-8));
  EXPECT(assert_equal(enu, gnss::enuFromEcef(ecef, origin, rotation), 1e-8));
  CHECK_EXCEPTION(gnss::enuFromEcef(Matrix(enu.transpose()), origin, rotation),
                  std::invalid_argument);
}

// Eigen point and trajectory expressions deduce the proper conversion
// overload without casts at the call site.
TEST(GnssCommon, CoordinateExpressions) {
  const Point3 origin = gnss::ecefFromLla(33.7756, -84.3963, 290);
  const Rot3 rotation = gnss::enuRotationFromEcef(33.7756, -84.3963);
  const Point3 enu(35, -15, 2), offset(3, 4, 5);
  const Point3 ecef = gnss::ecefFromEnu(enu, origin, rotation);
  const auto local =
      gnss::enuFromEcef(ecef + offset - offset, origin, rotation);
  const auto global =
      gnss::ecefFromEnu(enu - offset + offset, origin, rotation);
  static_assert(std::is_same_v<decltype(local), const Point3>);
  static_assert(std::is_same_v<decltype(global), const Point3>);
  EXPECT(assert_equal(enu, local, 1e-8));
  EXPECT(assert_equal(ecef, global, 1e-8));

  const Matrix3 points{{0, 0, 0}, {35, -15, 2}, {10, 2, 1}};
  const Matrix trajectory = points;
  const auto transformed =
      gnss::ecefFromEnu(points + Matrix3::Zero(), origin, rotation);
  static_assert(std::is_same_v<decltype(transformed), const Matrix>);
  EXPECT(assert_equal(gnss::ecefFromEnu(trajectory, origin, rotation),
                      transformed, 1e-8));
  EXPECT(assert_equal(
      trajectory,
      gnss::enuFromEcef(transformed + Matrix::Zero(3, 3), origin, rotation),
      1e-8));

  // A column of a dynamically-sized matrix is still a point.
  const Matrix column = ecef;
  EXPECT(assert_equal(enu, gnss::enuFromEcef(column.col(0), origin, rotation),
                      1e-8));
  const Vector invalid = Vector::Zero(2);
  CHECK_EXCEPTION(gnss::ecefFromEnu(invalid, origin, rotation),
                  std::invalid_argument);
}

// Representative ECEF positions for an Earth-surface receiver and a satellite.
static const Point3 kReceiverEcef(-3961900.0, 3349000.0, 3698215.0);
static const Point3 kSatelliteEcef(15525000.0, 12000000.0, 19050000.0);

// Check the range against the explicit Earth rotation correction.
TEST(TestGnssGeometricRange, RangeMatchesEuclideanPlusSagnac) {
  const double r = gnss::geometricRange(kSatelliteEcef, kReceiverEcef);

  const double euclidean = (kSatelliteEcef - kReceiverEcef).norm();
  const double sagnac =
      gnss::OMGE *
      (kSatelliteEcef.x() * kReceiverEcef.y() -
       kSatelliteEcef.y() * kReceiverEcef.x()) /
      gnss::C_LIGHT;
  EXPECT_DOUBLES_EQUAL(euclidean + sagnac, r, 1e-6);
}

// Check the direction from receiver to satellite.
TEST(TestGnssGeometricRange, UnitVectorIsNormalized) {
  Point3 e;
  gnss::geometricRange(kSatelliteEcef, kReceiverEcef, {}, &e);
  EXPECT_DOUBLES_EQUAL(1.0, e.norm(), 1e-9);

  const Point3 expected =
      (kSatelliteEcef - kReceiverEcef) / (kSatelliteEcef - kReceiverEcef).norm();
  EXPECT(assert_equal(expected, e, 1e-9));
}

// Coincident points must yield finite outputs without division by zero.
TEST(TestGnssGeometricRange, CoincidentPointsDoNotProduceNaN) {
  Point3 e(1.0, 1.0, 1.0);  // Sentinel to ensure it gets overwritten.
  Matrix13 H;
  const double r = gnss::geometricRange(kReceiverEcef, kReceiverEcef, H, &e);

  EXPECT(!std::isnan(r));
  EXPECT(!(e.array() != e.array()).any());  // no NaNs
  EXPECT(!(H.array() != H.array()).any());  // no NaNs
  EXPECT(assert_equal(Point3(Point3::Zero()), e, 1e-9));
  EXPECT_DOUBLES_EQUAL(H.norm(), 0.0, 1e-9);
}

// Differentiate the range with respect to the receiver position.
TEST(TestGnssGeometricRange, AnalyticJacobianMatchesNumerical) {
  std::function<Vector1(const Point3&)> range_of = [](const Point3& rcv) {
    return Vector1(gnss::geometricRange(kSatelliteEcef, rcv));
  };

  const Matrix expectedH =
      numericalDerivative11<Vector1, Point3>(range_of, kReceiverEcef);

  Matrix13 actualH;
  gnss::geometricRange(kSatelliteEcef, kReceiverEcef, actualH);

  EXPECT(assert_equal(expectedH, Matrix(actualH), 1e-3));
}

// Check the Earth rotation term separately from the Euclidean gradient.
TEST(TestGnssGeometricRange, JacobianIncludesSagnacContribution) {
  // The Jacobian has both the geometric part (-e^T) and the Sagnac part.
  // Verify the Sagnac term is actually contributing to the Jacobian by
  // comparing against the pure Euclidean Jacobian.
  Point3 e;
  Matrix13 H_with_sagnac;
  gnss::geometricRange(kSatelliteEcef, kReceiverEcef, H_with_sagnac, &e);

  // Pure Euclidean-only Jacobian (no Sagnac).
  const Matrix13 H_euclidean = -e.transpose();

  // Expected Sagnac derivative w.r.t. receiver position.
  Matrix13 H_sagnac_expected;
  H_sagnac_expected(0, 0) = -gnss::OMGE * kSatelliteEcef.y() / gnss::C_LIGHT;
  H_sagnac_expected(0, 1) = gnss::OMGE * kSatelliteEcef.x() / gnss::C_LIGHT;
  H_sagnac_expected(0, 2) = 0.0;

  EXPECT(assert_equal(Matrix(H_euclidean + H_sagnac_expected),
                      Matrix(H_with_sagnac), 1e-9));
}

/* ************************************************************************* */
namespace antenna_evaluation {

struct CountingFactor : PseudorangeFactor {
  mutable size_t evaluations = 0;
  mutable size_t derivatives = 0;

  CountingFactor() : PseudorangeFactor(0, 1) {
    add({kSatelliteEcef, 0.0}, 2.1e7);
    add({Point3(1e7, 2e7, -1e7), 0.0}, 2.3e7);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

  Vector3 antennaState(const Point3& point,
                       ReceiverJacobians* H) const override {
    ++evaluations;
    if (H) ++derivatives;
    return PseudorangeFactor::antennaState(point, H);
  }
};

Values receiverValues() {
  Values values;
  values.insert(0, kReceiverEcef);
  values.insert(1, 0.0);
  return values;
}

// Each batch evaluates the antenna once, with derivatives only when needed.
TEST(GnssEpoch, AntennaEvaluationPerBatch) {
  CountingFactor factor;
  const Values values = receiverValues();
  const Vector expected = factor.unwhitenedError(values);
  EXPECT_LONGS_EQUAL(1, factor.evaluations);
  EXPECT_LONGS_EQUAL(0, factor.derivatives);
  std::vector<Matrix> H;
  EXPECT(assert_equal(expected, factor.unwhitenedError(values, H)));
  EXPECT_LONGS_EQUAL(2, factor.evaluations);
  EXPECT_LONGS_EQUAL(1, factor.derivatives);
  factor.linearize(values);
  EXPECT_LONGS_EQUAL(3, factor.evaluations);
  EXPECT_LONGS_EQUAL(2, factor.derivatives);
}

// A hard constraint and a soft row keep their weights in a single evaluation.
TEST(GnssEpoch, ConstrainedLinearization) {
  const auto noise = noiseModel::Constrained::MixedSigmas(42.0, Vector2(0, 2));
  const auto factor = std::dynamic_pointer_cast<CountingFactor>(
      CountingFactor().cloneWithNewNoiseModel(noise));
  CHECK(factor);
  CHECK_EXCEPTION(factor->add({kSatelliteEcef, 0.0}, 2.0), std::logic_error);
  const Values values = receiverValues();
  const auto linear =
      std::dynamic_pointer_cast<JacobianFactor>(factor->linearize(values));
  CHECK(linear);
  EXPECT_LONGS_EQUAL(1, factor->evaluations);
  EXPECT_LONGS_EQUAL(1, factor->derivatives);
  const auto expected = factor->NoiseModelFactor::linearize(values);
  EXPECT(
      assert_equal(expected->augmentedJacobian(), linear->augmentedJacobian()));
  const auto model =
      std::dynamic_pointer_cast<noiseModel::Constrained>(linear->get_model());
  CHECK(model);
  EXPECT(assert_equal(Vector2(0, 1), model->sigmas()));
  EXPECT(assert_equal(noise->mu(), model->mu()));
}

// Cloning always completes the copy without changing the source or equality.
TEST(GnssEpoch, CompletedClones) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.0);
  const gnss::Pseudorange model(kSatelliteEcef, 0.0);
  auto batch = std::make_shared<PseudorangeFactor>(0, 1, huber);
  const auto checkClone = [&](const NonlinearFactor::shared_ptr& copy) {
    const auto clone = std::dynamic_pointer_cast<PseudorangeFactor>(copy);
    CHECK(clone);
    EXPECT(clone->equals(*batch));
    EXPECT(batch->equals(*clone));
    EXPECT(clone->robust() == huber);
    CHECK_EXCEPTION(clone->add(model, 2.3e7), std::logic_error);
    EXPECT(batch->equals(*clone));
  };
  checkClone(batch->clone());
  batch->add(model, 2.1e7, 2.0);
  batch->add(model, 2.2e7, 2.0);
  checkClone(batch->clone());
  checkClone(batch->clone()->clone());
  checkClone(batch->cloneWithNewNoiseModel(batch->noiseModel()));
  NonlinearFactorGraph graph;
  graph.add(batch);
  checkClone(graph.clone().at(0));
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  const auto renamed = std::dynamic_pointer_cast<PseudorangeFactor>(
      batch->rekey(KeyVector{3, 4}));
  CHECK(renamed);
  CHECK_EXCEPTION(renamed->add(model, 2.3e7), std::logic_error);
#endif
}

// A base-pointer replacement must survive a rejected append and further clones.
TEST(GnssEpoch, ReweightedBatch) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.0);
  const gnss::Pseudorange model(kSatelliteEcef, 0.0);
  PseudorangeFactor batch(0, 1, huber);
  batch.add(model, 2.1e7, 2.0);
  batch.add(model, 2.2e7, 2.0);
  const NoiseModelFactor* base = &batch;
  const auto unit = noiseModel::Unit::Create(2);
  const auto factor = std::dynamic_pointer_cast<PseudorangeFactor>(
      base->cloneWithNewNoiseModel(unit));
  CHECK(factor);
  EXPECT(!factor->robust());
  EXPECT(factor->epoch().robust() == huber);
  const Values values = receiverValues();
  const auto residual = factor->whitenedError(values);
  const auto cost = factor->error(values);
  const auto linear = factor->linearize(values);
  CHECK_EXCEPTION(factor->add(model, 2.3e7), std::logic_error);
  EXPECT(factor->keys() == batch.keys());
  EXPECT(factor->epoch().equals(batch.epoch()));
  EXPECT(factor->noiseModel() == unit);
  EXPECT_LONGS_EQUAL(2, factor->dim());
  EXPECT(assert_equal(residual, factor->whitenedError(values)));
  EXPECT_DOUBLES_EQUAL(cost, factor->error(values), 0.0);
  EXPECT(linear->equals(*factor->linearize(values)));

  const auto checkClosed = [&](const NonlinearFactor::shared_ptr& copy) {
    const auto clone = std::dynamic_pointer_cast<PseudorangeFactor>(copy);
    CHECK(clone);
    CHECK_EXCEPTION(clone->add(model, 2.3e7), std::logic_error);
  };
  checkClosed(factor->clone());
  checkClosed(factor->cloneWithNewNoiseModel(batch.noiseModel()));
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  checkClosed(factor->rekey(KeyVector{3, 4}));
#endif
  EXPECT(!factor->equals(batch));
  EXPECT(batch.robust() == huber);
  RedirectCout capture;
  factor->print();
  const auto output = capture.str();
  EXPECT(output.find("active noise model: unit") != std::string::npos);
  EXPECT(output.find("input estimator: huber") != std::string::npos);
  EXPECT(output.find("completed batch (add disabled)") != std::string::npos);
}

// Replacing correlated noise closes the batch before validating new row keys.
TEST(GnssEpoch, ReweightedReference) {
  SatelliteDifferencePseudorangeFactor batch(0);
  const gnss::Pseudorange model(kSatelliteEcef, 0.0);
  batch.add(1, model, 0.0, 0.5);
  batch.add(2, model, 1.0);
  batch.add(3, model, 2.0);
  const auto copy =
      std::dynamic_pointer_cast<SatelliteDifferencePseudorangeFactor>(
          batch.cloneWithNewNoiseModel(noiseModel::Unit::Create(2)));
  CHECK(copy);
  CHECK_EXCEPTION(copy->add(4, model, 3.0), std::logic_error);
  EXPECT(copy->keys() == batch.keys());
  EXPECT(copy->epoch().equals(batch.epoch()));
  EXPECT_LONGS_EQUAL(2, copy->dim());
}

}  // namespace antenna_evaluation
/* ************************************************************************* */

// Check position and its Jacobian in the parent frame of the pose.
TEST(TestGnssCommon, LeverArmPosition) {
  const Pose3 pose(Rot3::Rx(0.2), Point3(3, 2, 1));
  const gnss::LeverArm arm(Point3(0.3, 0.2, 0.1));
  const auto position = [&](const Pose3& p) { return p.transformFrom(arm.b); };
  Matrix36 H;
  EXPECT(assert_equal(position(pose), arm(pose, H), 1e-12));
  Matrix dynamic;
  EXPECT(assert_equal(position(pose), arm(pose, dynamic), 1e-12));
  EXPECT(assert_equal(Matrix(H), dynamic, 1e-12));
  EXPECT(assert_equal(numericalDerivative11<Point3, Pose3>(position, pose), H,
                      1e-9));
}

// Check the rotational velocity contribution and its Jacobian.
TEST(TestGnssCommon, LeverArmVelocity) {
  const Pose3 pose(Rot3::Rx(0.2), Point3(3, 2, 1));
  const Vector3 velocity(1, 2, 3), omega(0.4, 0.5, 0.6);
  const gnss::LeverArm arm(Point3(0.3, 0.2, 0.1), omega);
  const auto antenna = [&](const Rot3& R) -> Vector3 {
    return velocity + R.rotate(omega.cross(arm.b));
  };
  Matrix3 H;
  const Vector3 v = arm(pose, velocity, H);
  EXPECT(assert_equal(v, arm(pose, velocity), 1e-12));
  EXPECT(assert_equal(antenna(pose.rotation()), v, 1e-12));
  EXPECT(assert_equal(
      numericalDerivative11<Vector3, Rot3>(antenna, pose.rotation()), H, 1e-9));
  EXPECT(!arm.equals(gnss::LeverArm(arm.b), 1e-12));
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
// The 4.3 two-step API agrees with the direct pose derivative.
TEST(TestGnssCommon, LegacyLeverArm) {
  const Pose3 pose(Rot3::Rx(0.2), Point3(3, 2, 1));
  const Point3 b(0.3, 0.2, 0.1);
  const Matrix13 gradient(0.2, 0.4, 0.1);
  const gnss::LeverArm arm(b);
  gnss::LeverArm::PoseFrame frame;
  Matrix36 H;
  const Point3 position = arm(pose, H);
  EXPECT(assert_equal(position, arm.antennaPosition(pose), 1e-12));
  EXPECT(assert_equal(position, arm.antennaPosition(pose, &frame), 1e-12));
  EXPECT(!frame.has_nav);
  EXPECT(assert_equal(Matrix16(gradient * H),
                      arm.antennaPoseJacobian(gradient, frame), 1e-12));
}

// The legacy argument order returns the same range, direction and Jacobian.
TEST(TestGnssGeometricRange, LegacyGeodist) {
  Point3 direction, legacyDirection;
  Matrix13 H, legacyH;
  const double range =
      gnss::geometricRange(kSatelliteEcef, kReceiverEcef, H, &direction);
  const double legacyRange =
      gnss::geodist(kSatelliteEcef, kReceiverEcef, legacyDirection, legacyH);
  EXPECT_DOUBLES_EQUAL(range, legacyRange, 1e-15 * range);
  EXPECT(assert_equal(direction, legacyDirection, 1e-12));
  EXPECT(assert_equal(H, legacyH, 1e-12));
}

// The 4.3 aliases and double difference use the same physical inputs.
TEST(TestGnssCommon, LegacyObservations) {
  const PseudorangeBase code{10.0, kSatelliteEcef, 0.0};
  const CarrierPhaseBase phase = code;
  const gnss::DoubleDifferenceData data{
      code.measurement_, 3.0, phase.measurement_, 4.0, code.satPos_,
      phase.satPos_, code.satPos_, phase.satPos_, kReceiverEcef};
  EXPECT_DOUBLES_EQUAL(1.0, data.observed(), 1e-12);
  Matrix13 H;
  EXPECT_DOUBLES_EQUAL(0.0, data.model(kReceiverEcef, H), 1e-12);
  EXPECT_DOUBLES_EQUAL(0.0, H.norm(), 1e-12);
  EXPECT(data.equals(data, 1e-12));
}
#endif

/* ************************************************************************* */
namespace shared_reference {

// Removing the clock must difference every receiver block in the same way.
TEST(GnssEpoch, ReferenceRowsAcrossReceiverTypes) {
  const Pose3 frame(Rot3::Ry(-0.4), kReceiverEcef);
  const gnss::LeverArm arm(Point3(0.2, 0.1, -0.5), Vector3(1, 2, 3));
  Values values;
  values.insert(0, Point3(5, 2, -1));
  values.insert(1, Pose3(Rot3::Rx(0.3), Point3(5, 2, -1)));
  values.insert(2, Vector3(4, 5, 6));
  values.insert(3, 0.0);
  values.insert(4, 0.0);

  const Matrix23 difference{{1, -1, 0}, {1, 0, -1}};
  const auto check = [&](auto raw, auto reduced, const auto& model) {
    for (int i = 0; i < 3; ++i) {
      const Point3 satellite = kSatelliteEcef + Point3(i * 1e6, -i * 2e6, 0);
      raw.add(model(satellite), 10.0 + i, 0.5 + i);
      reduced.add(model(satellite), 10.0 + i, 0.5 + i);
    }
    std::vector<Matrix> H, G;
    const Vector errors = raw.unwhitenedError(values, H);
    const Vector expected = difference * errors;
    EXPECT(assert_equal(expected, reduced.unwhitenedError(values)));
    EXPECT(assert_equal(expected, reduced.unwhitenedError(values, G)));
    CHECK(G.size() == reduced.keys().size());
    for (size_t i = 0; i < G.size(); ++i) {
      EXPECT_LONGS_EQUAL(raw.keys()[i], reduced.keys()[i]);
      EXPECT(assert_equal(Matrix(difference * H[i]), G[i]));
    }
    EXPECT(assert_equal(
        reduced.NoiseModelFactor::linearize(values)->augmentedJacobian(),
        reduced.linearize(values)->augmentedJacobian()));
  };
  const auto range = [](const Point3& satellite) {
    return gnss::DifferencedPseudorange(kReceiverEcef, satellite, satellite);
  };
  const auto rate = [](const Point3& satellite) {
    return gnss::RangeRate(satellite, Vector3::Zero(), kReceiverEcef);
  };
  check(ReceiverDifferencePseudorangeFactor(0, 3, frame),
        DoubleDifferencePseudorangeFactor(0, frame), range);
  check(ReceiverDifferencePseudorangeFactorArm(1, 3, arm, frame),
        DoubleDifferencePseudorangeFactorArm(1, arm, frame), range);
  check(DopplerFactor(2, 3, 4, 0.5, frame),
        SingleDifferenceDopplerFactor(2, frame), rate);
  check(DopplerFactorArm(1, 2, 3, 4, arm, 0.5, frame),
        SingleDifferenceDopplerFactorArm(1, 2, arm, frame), rate);
}

// Form the original triangular whitener to check its orientation as well as
// its information matrix.
Matrix denseWhitener(double referenceSigma, const Vector& sigmas) {
  Matrix R = Matrix::Zero(sigmas.size(), sigmas.size());
  for (Eigen::Index i = sigmas.size(); i-- > 0;) {
    R(i, i) = 1.0 / std::hypot(referenceSigma, sigmas(i));
    for (Eigen::Index j = i + 1; j < sigmas.size(); ++j) {
      const double ratio = referenceSigma / sigmas(j);
      R(i, j) = -R(i, i) * ratio * ratio;
    }
    referenceSigma = (referenceSigma * R(i, i)) * sigmas(i);
  }
  return R;
}

// The compact model applies the same triangular map in both directions.
TEST(SharedReferenceGaussian, MatchesDenseTriangularWhitening) {
  const Vector4 sigmas(0.15, 1.8, 0.4, 0.7);
  const double referenceSigma = 0.8;
  const Matrix R = denseWhitener(referenceSigma, sigmas);
  const gnss::SharedReferenceGaussian noise(referenceSigma, sigmas);
  const Vector residual = Vector4(2, -3, 0.5, 8);
  const Matrix H{{-0.5, 2.0}, {1.3, 0.6}, {0.0, 1.9}, {-0.4, 0.2}};
  const Matrix covariance =
      sigmas.array().square().matrix().asDiagonal().toDenseMatrix() +
      Matrix44::Constant(referenceSigma * referenceSigma);
  EXPECT(assert_equal(R, noise.R(), 1e-12));
  EXPECT(assert_equal(Vector(R * residual), noise.whiten(residual), 1e-12));
  EXPECT(assert_equal(Matrix(R * H), noise.Whiten(H), 1e-12));
  EXPECT(assert_equal(residual, noise.unwhiten(noise.whiten(residual)), 1e-12));
  EXPECT(assert_equal(covariance, noise.covariance(), 1e-12));
  EXPECT(assert_equal(Vector(covariance.diagonal().cwiseSqrt()), noise.sigmas(),
                      1e-12));
  EXPECT_DOUBLES_EQUAL((R * residual).squaredNorm(),
                       noise.squaredMahalanobisDistance(residual), 1e-12);

  Matrix blockTest = Matrix::Zero(6, 4);
  blockTest.block(1, 1, 4, 2) = H;
  noise.WhitenInPlace(blockTest.block(1, 1, 4, 2));
  EXPECT(
      assert_equal(Matrix(R * H), Matrix(blockTest.block(1, 1, 4, 2)), 1e-12));
}

// Check both receiver types and observables with Gaussian and robust losses.
TEST(SharedReferenceGaussian, PreservesDoubleDifferenceLinearizations) {
  const double refSigma = 0.8, wavelength = 0.19;
  const Point3 base = kReceiverEcef + Point3(3, -5, 7);
  const Pose3 pose(Rot3::Rx(0.3), Point3(5, 2, -1));
  const gnss::LeverArm arm(Point3(0.1, 0.3, 0.4));
  const Pose3 nav(Rot3::Ry(-0.4), kReceiverEcef);
  const Matrix R = denseWhitener(refSigma, Vector3(0.6, 1.2, 0.3));
  const gnss::DifferencedPseudorange reference(base, kSatelliteEcef,
                                               kSatelliteEcef);
  const gnss::DifferencedCarrierPhase phaseRef(wavelength, base, kSatelliteEcef,
                                               kSatelliteEcef);
  Values values;
  values.insert(0, kReceiverEcef);
  values.insert(1, pose);
  values.insert(2, 3.0);
  values.insert(3, 1.5);
  values.insert(4, -2.0);
  values.insert(5, 4.0);
  const auto gaussian = noiseModel::Gaussian::SqrtInformation(R, false);
  using Robust = noiseModel::mEstimator::Base;
  const std::array<Robust::shared_ptr, 3> estimators{
      nullptr, noiseModel::mEstimator::Huber::Create(1.3),
      noiseModel::mEstimator::AsymmetricTukey::Create(4.0, Robust::Block)};

  for (const auto& robust : estimators) {
    DoubleDifferencePseudorangeFactor code(
        0, robust);
    DoubleDifferencePseudorangeFactorArm codeArm(
        1, arm, nav, robust);
    DoubleDifferenceCarrierPhaseFactor phase(
        0, robust);
    DoubleDifferenceCarrierPhaseFactorArm phaseArm(
        1, arm, nav, robust);
    code.add(reference, 0.3, refSigma);
    codeArm.add(reference, 0.3, refSigma);
    phase.add(2, phaseRef, 0.3, refSigma);
    phaseArm.add(2, phaseRef, 0.3, refSigma);
    const Vector3 sigmas(0.6, 1.2, 0.3), measurements(0.5, -2.2, 1.3);
    for (int i = 0; i < 3; ++i) {
      const Point3 satellite = kSatelliteEcef + Point3(4e5 * i, 5e6, -8e6);
      const gnss::DifferencedPseudorange target(base, satellite, satellite);
      const gnss::DifferencedCarrierPhase phaseTarget(wavelength, base,
                                                      satellite, satellite);
      code.add(target, measurements(i), sigmas(i));
      codeArm.add(target, measurements(i), sigmas(i));
      phase.add(3 + i, phaseTarget, measurements(i), sigmas(i));
      phaseArm.add(3 + i, phaseTarget, measurements(i), sigmas(i));
    }
    const SharedNoiseModel expected =
        robust ? noiseModel::Robust::Create(robust, gaussian)
               : SharedNoiseModel(gaussian);
    for (const auto* factor : std::array<const NoiseModelFactor*, 4>{
             &code, &codeArm, &phase, &phaseArm}) {
      const auto dense = factor->cloneWithNewNoiseModel(expected);
      EXPECT_DOUBLES_EQUAL(dense->error(values), factor->error(values), 1e-10);
      EXPECT(assert_equal(dense->unweightedWhitenedError(values),
                          factor->unweightedWhitenedError(values), 1e-12));
      EXPECT(assert_equal(dense->linearize(values)->augmentedJacobian(),
                          factor->linearize(values)->augmentedJacobian(),
                          1e-10));
    }
  }
}

// Shared references, independent observations and fitted clocks must all give
// the same rows for an augmented view and separate Jacobian blocks.
TEST(GnssCommon, AugmentedWhitening) {
  const Vector3 sigmas{0.5, 2, 1};
  const Matrix input{{1, 2, 3, -2}, {4, 5, 6, 12}, {7, 8, 9, 0.5}};
  const auto check = [&](const auto& model) {
    Matrix A = input.leftCols(3);
    Vector b = input.col(3);
    model.WhitenSystem(A, b);
    Matrix expected(3, 4);
    expected << A, b;

    std::vector<Matrix> blocks{input.leftCols(1), input.middleCols(1, 2)};
    b = input.col(3);
    model.WhitenSystem(blocks, b);
    Matrix separate(3, 4);
    separate << blocks[0], blocks[1], b;
    EXPECT(assert_equal(expected, separate, 1e-12));

    Matrix storage = Matrix::Zero(5, 6);
    auto Ab = storage.block(1, 1, 3, 4);
    Ab = input;
    model.WhitenSystem(Ab);
    EXPECT(assert_equal(expected, Ab, 1e-12));
    Ab = input;
    EXPECT(gnss::whitenAugmented(model, Ab));
    EXPECT(assert_equal(expected, Ab, 1e-12));
  };

  const auto correlated =
      std::make_shared<gnss::SharedReferenceGaussian>(1.5, sigmas);
  check(*correlated);
  for (auto scheme : {noiseModel::mEstimator::Base::Block,
                      noiseModel::mEstimator::Base::Scalar}) {
    const auto loss = noiseModel::mEstimator::AsymmetricCauchy::Create(1, scheme);
    check(noiseModel::Robust(loss, correlated));
    check(gnss::IndependentRobust(loss, noiseModel::Diagonal::Sigmas(sigmas)));
    check(gnss::SharedClockRobust(loss, correlated, Vector4{1.5, 0.5, 2, 1}));
  }
}

// The example in #3038: nine satellites agree and one is 10 sigmas off. A block
// weight scales all ten alike. Here the nine keep full weight, and the outlier
// moves the clock by k / 9 only.
TEST(SharedClockRobust, IsolatesOneSatellite) {
  using Robust = noiseModel::mEstimator::Base;
  const double k = 1.345, clock = k / 9.0;
  const auto huber = noiseModel::mEstimator::Huber::Create(k, Robust::Scalar);
  const Vector sigmas = Vector::Ones(10);
  Vector residual = Vector::Zero(10);
  residual(9) = 10.0;
  const double cost = 4.5 * clock * clock + k * (10.0 - clock - 0.5 * k);
  const Vector weights =
      (Vector(10) << Vector::Ones(9), k / (10.0 - clock)).finished();

  const Vector expected =
      weights.cwiseSqrt().array() * (residual.array() - clock);

  const gnss::SharedClockRobust differenced(
      huber, gnss::sharedReferenceNoise(1.0, sigmas.tail(9), nullptr), sigmas);
  const Vector differences = residual(0) - residual.tail(9).array();
  EXPECT_DOUBLES_EQUAL(cost, differenced.loss(differences), 1e-9);
  EXPECT_DOUBLES_EQUAL(expected.squaredNorm(),
                       differenced.whiten(differences).squaredNorm(), 1e-9);
}

// A redescending loss can reject satellites, including the reference.
// Differences keep the information of the others and stay finite.
TEST(SharedClockRobust, RejectsSatellites) {
  const auto tukey = noiseModel::mEstimator::Tukey::Create(
      4.685, noiseModel::mEstimator::Base::Scalar);
  const Vector6 sigmas(0.5, 0.8, 1.1, 0.7, 0.9, 0.6);
  const Matrix A{{0.1, 0.9},  {-0.7, 0.4}, {0.5, 0.3},
                 {0.2, -0.8}, {-0.4, 0.6}, {0.8, -0.2}};
  const gnss::SharedClockRobust differenced(
      tukey, gnss::sharedReferenceNoise(sigmas(0), sigmas.tail(5), nullptr),
      sigmas);

  // Reject the reference and one more, which can be the last satellite.
  std::map<Eigen::Index, std::vector<Matrix>> results;
  for (const auto& [other, outlier] :
       {std::pair(4, 1e3), std::pair(4, 1e6), std::pair(5, 1e3)}) {
    Vector6 b(outlier, 0.1, -0.2, 0.3, 0.2, -0.1);
    b(other) = -outlier;
    std::vector<Matrix>& information = results[other];
    Matrix A2 = -(A.bottomRows(5).rowwise() - A.row(0));
    Vector b2 = b(0) - b.tail(5).array();
    differenced.WhitenSystem(A2, b2);
    const Matrix system = (Matrix(A2.rows(), 3) << A2, b2).finished();
    information.push_back(system.transpose() * system);
  }
  for (const auto& [other, information] : results) {
    EXPECT(information.front().allFinite());
    EXPECT(information.front()(0, 0) > 0.1);
    for (const Matrix& result : information)
      EXPECT(assert_equal(information.front(), result, 1e-6));
  }
}

// One wrong satellite outweighs the seven others together. A redescending loss
// still has its lowest minimum where these agree.
TEST(SharedClockRobust, RejectsPreciseOutlier) {
  const double k = 4.685;
  const auto tukey = noiseModel::mEstimator::Tukey::Create(
      k, noiseModel::mEstimator::Base::Scalar);
  Vector sigmas = Vector::Ones(8), offsets(8);
  sigmas(3) = 0.1;
  offsets << 0.1, -0.1, 0.1, 30.0, -0.1, 0.1, -0.1, 0.0;
  double expected = tukey->loss(300.0);
  for (const Eigen::Index i : {0, 1, 2, 4, 5, 6, 7})
    expected += tukey->loss(offsets(i));

  const Vector differences = offsets(0) - offsets.tail(7).array();
  const gnss::SharedClockRobust difference(
      tukey, gnss::sharedReferenceNoise(sigmas(0), sigmas.tail(7), nullptr),
      sigmas);
  EXPECT_DOUBLES_EQUAL(expected, difference.loss(differences), 1e-9);
}

// The clock is fitted to convergence even where reweighted means cycle between
// two satellites or barely move. The cost is then the minimum over the clock,
// and the linearization has the slope of the cost for every observation.
TEST(SharedClockRobust, ConvergedClock) {
  using Robust = noiseModel::mEstimator::Base;
  const auto check = [&](const Robust::shared_ptr& loss, const Vector& offsets,
                         const Vector& sigmas, double minimum) {
    const Eigen::Index n = offsets.size();
    const auto differences = [&](const Vector& values) -> Vector {
      return values(0) - values.tail(n - 1).array();
    };
    const auto verify = [&](const gnss::SharedClockRobust& model,
                            const auto& layout) {
      EXPECT_DOUBLES_EQUAL(minimum, model.loss(layout(offsets)), 1e-6);
      for (Eigen::Index i = 0; i < n; ++i) {
        const Vector unit = Vector::Unit(n, i);
        const double h = 1e-5;
        const double slope = (model.loss(layout(offsets + h * unit)) -
                              model.loss(layout(offsets - h * unit))) /
                             (2.0 * h);
        Matrix A = layout(unit);
        Vector b = -layout(offsets);
        model.WhitenSystem(A, b);
        EXPECT_DOUBLES_EQUAL(slope, -A.col(0).dot(b), 1e-6);
      }
    };
    verify({loss,
            gnss::sharedReferenceNoise(sigmas(0), sigmas.tail(n - 1), nullptr),
            sigmas},
           differences);
  };

  // The best clock lies halfway, where both residuals are 0.5 past the zone.
  check(noiseModel::mEstimator::L2WithDeadZone::Create(1.0, Robust::Scalar),
        Vector2(0, 3), Vector2(1, 1), 0.25);
  // Two precise satellites disagree and pull almost equally hard. The clock is
  // 10 - 6.404762, where the third one balances the difference.
  check(noiseModel::mEstimator::Huber::Create(1.345, Robust::Scalar),
        Vector3(0, 10, 20), Vector3(1, 10, 1.05), 24.245394);
  // This weight is undefined at the zero residual where the fit starts.
  check(noiseModel::mEstimator::Custom::Create(
            [](double x) { return std::tanh(x) / x; },
            [](double x) { return std::log(std::cosh(x)); }, Robust::Scalar,
            "LogCosh"),
        Vector2(0, 2), Vector2(1, 1), 2.0 * std::log(std::cosh(1.0)));
}

// Every observation needs a positive sigma and a matching Gaussian model.
TEST(SharedClockRobust, Validation) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);
  const auto unit = noiseModel::Unit::Create(3);
  CHECK_EXCEPTION(gnss::SharedClockRobust(huber, unit, Vector3(0, 1, 1)),
                  std::invalid_argument);
  CHECK_EXCEPTION(gnss::SharedClockRobust(huber, unit, Vector2(1, 1)),
                  std::invalid_argument);
}

}  // namespace shared_reference

/* ************************************************************************* */
// Rejects invalid reference or target sigmas even when the fast path applies.
TEST(GnssEpoch, SharedReferenceNoiseValidation) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  CHECK_EXCEPTION(gnss::sharedReferenceNoise(-0.1, Vector(0), nullptr),
                  std::invalid_argument);
  CHECK_EXCEPTION(gnss::sharedReferenceNoise(nan, Vector(0), nullptr),
                  std::invalid_argument);
  CHECK_EXCEPTION(gnss::sharedReferenceNoise(inf, Vector(0), nullptr),
                  std::invalid_argument);
  for (double bad : {0.0, -0.1, nan, inf}) {
    CHECK_EXCEPTION(gnss::sharedReferenceNoise(0.0, Vector1(bad), nullptr),
                    std::invalid_argument);
    CHECK_EXCEPTION(
        gnss::sharedReferenceNoise(0.0, Vector2(0.5, bad), nullptr),
        std::invalid_argument);
  }
  EXPECT(gnss::sharedReferenceNoise(0.0, Vector(0), nullptr) != nullptr);
  EXPECT(gnss::sharedReferenceNoise(0.5, Vector(0), nullptr) != nullptr);
  EXPECT(gnss::sharedReferenceNoise(0.0, Vector2(0.5, 0.8), nullptr) !=
         nullptr);
}

/* ************************************************************************* */
// Keeps zero-dim DD unwhitenedError consistent without looking up Values.
TEST(GnssEpoch, SingleObservationDoubleDifferenceUnwhitenedError) {
  const Point3 base = kReceiverEcef + Point3(10.0, 0.0, 0.0);
  const gnss::DifferencedPseudorange codeModel(
      base, kSatelliteEcef, kSatelliteEcef);
  const gnss::DifferencedCarrierPhase phaseModel(
      gnss::CdmaSignal::GpsL1, base, kSatelliteEcef, kSatelliteEcef);

  DoubleDifferencePseudorangeFactor code(0);
  code.add(codeModel, 0.3, 0.5);
  DoubleDifferenceCarrierPhaseFactor phase(0);
  phase.add(2, phaseModel, 0.3, 0.01);

  for (const NoiseModelFactor* factor :
       std::array<const NoiseModelFactor*, 2>{&code, &phase}) {
    EXPECT_LONGS_EQUAL(0, factor->dim());
    std::vector<Matrix> H(factor->size(), Matrix::Ones(1, 1));
    EXPECT_LONGS_EQUAL(0, factor->unwhitenedError(Values{}, &H).size());
    EXPECT_LONGS_EQUAL(factor->size(), H.size());
    EXPECT(H[0].rows() == 0 && H[0].cols() == 3);
    if (factor == &phase) {
      EXPECT(H[1].rows() == 0 && H[1].cols() == 1);
    }
    EXPECT_LONGS_EQUAL(0, factor->unwhitenedError(Values{}).size());
    EXPECT_DOUBLES_EQUAL(0.0, factor->error(Values{}), 0.0);
    const auto linear = factor->linearize(Values{});
    EXPECT(linear->keys() == factor->keys());
    EXPECT_LONGS_EQUAL(0, linear->augmentedJacobian().rows());
    for (size_t i = 0; i < H.size(); ++i) {
      EXPECT_LONGS_EQUAL(H[i].cols(), linear->getDim(linear->begin() + i));
    }
  }
}

/* ************************************************************************* */
// Row indices include the reference even when a batch has no residuals.
TEST(GnssEpoch, ObservationIndices) {
  PseudorangeFactor code(0, 1);
  CHECK_EXCEPTION(code.observationKeys(0), std::out_of_range);
  code.add({kSatelliteEcef, 0.0}, 1.0);
  EXPECT(code.observationKeys(0).empty());
  CHECK_EXCEPTION(code.observationKeys(1), std::out_of_range);
  SingleDifferenceDopplerFactor rate(0);
  rate.add({kSatelliteEcef, Vector3::Zero(), kReceiverEcef}, 1.0);
  EXPECT(rate.observationKeys(0).empty());
  EXPECT_LONGS_EQUAL(0, rate.dim());
  CHECK_EXCEPTION(rate.observationKeys(1), std::out_of_range);
}

// Repeated ambiguities keep their observation order and follow key changes.
TEST(GnssEpoch, ObservationKeys) {
  const Key n1 = Symbol('n', 1), n2 = Symbol('n', 2);
  const gnss::CarrierPhase phase(0.25, kSatelliteEcef, 0.0);
  CarrierPhaseFactor batch(0, 1);
  batch.add(n1, phase, 10.0);
  const KeyVector saved = batch.observationKeys(0);
  batch.add(n2, phase, 20.0);
  batch.add(n1, phase, 30.0);
  EXPECT(batch.keys() == KeyVector({0, 1, n1, n2}));
  EXPECT(saved == KeyVector{n1});
  EXPECT(batch.observationKeys(1) == KeyVector{n2});
  EXPECT(batch.observationKeys(2) == saved);
  CHECK_EXCEPTION(batch.observationKeys(3), std::out_of_range);
  const auto copy =
      std::dynamic_pointer_cast<CarrierPhaseFactor>(batch.clone());
  EXPECT(copy->observationKeys(2) == saved);
  CHECK_EXCEPTION(copy->add(Symbol('n', 3), phase, 40.0), std::logic_error);
  EXPECT(copy->equals(batch));
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  const auto renamed = std::dynamic_pointer_cast<CarrierPhaseFactor>(
      batch.rekey(KeyVector{0, 1, 2, 3}));
  EXPECT(renamed->observationKeys(2) == KeyVector{2});
#endif
}

// Adding a new first-role key shifts columns without changing earlier rows.
TEST(GnssEpoch, ObservationKeyRoles) {
  const gnss::Pseudorange code(kSatelliteEcef, 0.0);
  const gnss::CarrierPhase phase(0.25, kSatelliteEcef, 0.0);
  UndifferencedPseudorangeFactor pppCode(0, 1, 2);
  pppCode.add(3, gnss::AtmosphericPseudorange(code), 10.0);
  EXPECT(pppCode.observationKeys(0) == KeyVector{3});
  UndifferencedCarrierPhaseFactor ppp(0, 1, 2);
  ppp.add(3, 4, gnss::AtmosphericCarrierPhase(phase), 10.0);
  EXPECT(ppp.observationKeys(0) == KeyVector({3, 4}));
  DifferentialPseudorangeFactor corrected(0, 1);
  corrected.add(3, code, 10.0);
  EXPECT(corrected.observationKeys(0) == KeyVector{3});

  SatelliteDifferenceCarrierPhaseFactor batch(0);
  batch.add(3, 4, phase, 10.0, 0.25);
  EXPECT_LONGS_EQUAL(0, batch.dim());
  const auto ref = batch.observationKeys(0);
  batch.add(5, 6, phase, 20.0);
  batch.add(3, 6, phase, 30.0);
  EXPECT(ref == KeyVector({3, 4}));
  EXPECT(batch.observationKeys(0) == ref);
  EXPECT(batch.observationKeys(1) == KeyVector({5, 6}));
  EXPECT(batch.observationKeys(2) == KeyVector({3, 6}));
  EXPECT(batch.keys() == KeyVector({0, 3, 5, 4, 6}));

  const auto format = [](Key key) { return "K" + std::to_string(key); };
  RedirectCout capture;
  batch.print("", format);
  ppp.print("", format);
  const auto output = capture.str();
  EXPECT(output.find("row 0 (reference)  correction=K3  ambiguity=K4  "
                     "measured=10  input sigma=0.25") != std::string::npos);
  EXPECT(output.find("row 2  correction=K3  ambiguity=K6") !=
         std::string::npos);
  EXPECT(output.find("row 0  ionosphere=K3  ambiguity=K4") !=
         std::string::npos);
}

/* ************************************************************************* */
// Leaves epoch_, keys_, and noiseModel_ unchanged when add() throws.
TEST(GnssEpoch, AddIndependentExceptionSafety) {
  const gnss::Pseudorange model(kSatelliteEcef, 0.0);
  DifferentialPseudorangeFactor factor(0, 1);
  factor.add(2, model, 1.0, 0.5);
  const size_t sizeBefore = factor.epoch().size();
  const size_t keysBefore = factor.size();
  const size_t dimBefore = factor.dim();
  const size_t noiseDimBefore = factor.noiseModel()->dim();

  // Invalid sigma must not mutate epoch_, keys_, or noiseModel_.
  CHECK_EXCEPTION(factor.add(3, model, 2.0, 0.0), std::invalid_argument);
  EXPECT_LONGS_EQUAL(sizeBefore, factor.epoch().size());
  EXPECT_LONGS_EQUAL(keysBefore, factor.size());
  EXPECT_LONGS_EQUAL(dimBefore, factor.dim());
  EXPECT_LONGS_EQUAL(noiseDimBefore, factor.noiseModel()->dim());

  // Duplicate/conflicting row key must also leave factor unchanged.
  CHECK_EXCEPTION(factor.add(0, model, 2.0, 0.7), std::invalid_argument);
  EXPECT_LONGS_EQUAL(sizeBefore, factor.epoch().size());
  EXPECT_LONGS_EQUAL(keysBefore, factor.size());
  EXPECT_LONGS_EQUAL(dimBefore, factor.dim());
  EXPECT_LONGS_EQUAL(noiseDimBefore, factor.noiseModel()->dim());
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
