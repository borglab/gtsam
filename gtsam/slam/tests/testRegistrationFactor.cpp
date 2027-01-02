/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testRegistrationFactor.cpp
// Verify fixed-correspondence costs, derivatives and pose recovery.
// Author: inuex35

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/linear/GaussianFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/RegistrationFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <gtsam/base/serializationTestHelpers.h>
#endif

#include <cmath>
#include <limits>
#include <stdexcept>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_EXPORT_GUID(gtsam::noiseModel::mEstimator::Cauchy,
                        "gtsam_noiseModel_mEstimator_Cauchy")
BOOST_CLASS_EXPORT_GUID(gtsam::RegistrationFactor, "gtsam::RegistrationFactor")
#endif

using namespace gtsam;

namespace registration {

const Pose3 target(Rot3::RzRyRx(0.2, -0.1, 0.3), Point3(2, 1, -3));
const Pose3 source(Rot3::RzRyRx(-0.1, 0.4, 0.2), Point3(1, -2, 3));

RegistrationFactor::Correspondences matches() {
  const Vector3 normal = Vector3(1, 2, -1).normalized();
  const Vector3 direction = Vector3(2, -1, 3).normalized();
  return {{{2, 1, 4}, {1, 2, 3}},
          {{3, -1, 2}, {-1, 1, 2}, normal * normal.transpose()},
          {{0, 2, 2},
           {1, 0, -2},
           Matrix3::Identity() - direction * direction.transpose()},
          {{1, 3, 2},
           {0, 2, 1},
           Matrix3::Identity() + normal * normal.transpose()}};
}

// Compare the full augmented Hessian against independently differentiated
// world-frame transforms, including the sign of the right-hand side.
Matrix numericalSystem() {
  Matrix result = Matrix::Zero(13, 13);
  for (const auto& match : matches()) {
    auto residual = [&](const Pose3& a, const Pose3& b) -> Vector3 {
      return a.transformTo(b.transformFrom(match.source)) - match.target;
    };
    Matrix A(3, 13);
    A << numericalDerivative21(residual, target, source),
        numericalDerivative22(residual, target, source),
        -residual(target, source);
    result += A.transpose() * match.information * A;
  }
  return result;
}

// A source point transformed into the target frame must match the first point.
TEST(RegistrationFactor, TargetFirst) {
  const Point3 sourcePoint(1, 2, 3);
  const Point3 targetPoint =
      target.transformTo(source.transformFrom(sourcePoint));
  Values values;
  values.insert(9, target);
  values.insert(2, source);
  NonlinearFactorGraph graph;
  graph.add(RegistrationFactor(9, 2, {{targetPoint, sourcePoint}}));
  EXPECT_DOUBLES_EQUAL(0.0, graph.error(values), 1e-12);
  EXPECT(RegistrationFactor(target, 2, {{sourcePoint, targetPoint}})
             .error(values) > 1.0);
}

// Mixed weights must contribute to both poses and their cross terms.
TEST(RegistrationFactor, Binary) {
  const RegistrationFactor factor(9, 2, matches());
  Values values;
  values.insert(9, target);
  values.insert(2, source);
  const Matrix expected = numericalSystem();
  EXPECT_LONGS_EQUAL(12, factor.dim());
  EXPECT_DOUBLES_EQUAL(0.5 * expected(12, 12), factor.error(values), 1e-10);
  EXPECT(assert_equal(expected,
                      factor.linearize(values)->augmentedInformation(), 1e-7));
}

// Fixing the target removes exactly the first six columns and rows.
TEST(RegistrationFactor, FixedTarget) {
  const RegistrationFactor factor(target, 2, matches());
  Values values;
  values.insert(2, source);
  const Matrix expected = numericalSystem().bottomRightCorner(7, 7);
  EXPECT_DOUBLES_EQUAL(0.5 * expected(6, 6), factor.error(values), 1e-10);
  EXPECT(assert_equal(expected,
                      factor.linearize(values)->augmentedInformation(), 1e-7));
}

// A distant match must not downweight a coincident match in the same factor.
TEST(RegistrationFactor, PerMatchCauchy) {
  const Point3 origin = Point3::Zero();
  const Point3 outlier(3, 4, 0);
  const RegistrationFactor::Correspondences points{
      {origin, origin}, {outlier, origin, 4 * Matrix3::Identity()}};
  const auto kernel = noiseModel::mEstimator::Cauchy::Create(1.0);
  const RegistrationFactor factor(Pose3(), 2, points, kernel);
  Values values;
  values.insert(2, Pose3());
  const Matrix H = factor.linearize(values)->augmentedInformation();
  const double weight = 1.0 / 101.0;
  EXPECT_DOUBLES_EQUAL(0.5 * std::log1p(100.0), factor.error(values), 1e-12);
  EXPECT_DOUBLES_EQUAL(2 * factor.error(values), H(6, 6), 1e-12);
  EXPECT_DOUBLES_EQUAL(1 + 4 * weight, H(3, 3), 1e-12);
  EXPECT_DOUBLES_EQUAL(12 * weight, H(3, 6), 1e-12);
  EXPECT_DOUBLES_EQUAL(16 * weight, H(4, 6), 1e-12);

  // Moving the source swaps which match has zero residual.
  values.update(2, Pose3(Rot3(), outlier));
  const Matrix moved = factor.linearize(values)->augmentedInformation();
  EXPECT_DOUBLES_EQUAL(4 + 1.0 / 26, moved(3, 3), 1e-12);
  EXPECT_DOUBLES_EQUAL(-3.0 / 26, moved(3, 6), 1e-12);
  EXPECT_DOUBLES_EQUAL(std::log1p(25.0), moved(6, 6), 1e-12);
  EXPECT(factor.equals(*factor.clone()));
  EXPECT(!factor.equals(RegistrationFactor(Pose3(), 2, points)));
  EXPECT(!factor.equals(RegistrationFactor(
      Pose3(), 2, points, noiseModel::mEstimator::Cauchy::Create(2.0))));
}

// Verify Huber curvature, cross terms and negative gradient for two poses.
TEST(RegistrationFactor, BinaryHuber) {
  const auto huber = noiseModel::mEstimator::Huber::Create(1.0);
  const RegistrationFactor factor(9, 2, matches(), huber);
  Values values;
  values.insert(9, target);
  values.insert(2, source);
  auto weighted = matches();
  double cost = 0.0;
  for (auto& match : weighted) {
    const Vector3 r =
        target.transformTo(source.transformFrom(match.source)) - match.target;
    const double d = std::sqrt(r.dot(match.information * r));
    cost += d > 1 ? d - 0.5 : 0.5 * d * d;
    if (d > 1) match.information /= d;
  }
  Matrix expected = RegistrationFactor(9, 2, weighted)
                        .linearize(values)->augmentedInformation();
  expected(12, 12) = 2 * cost;
  EXPECT_DOUBLES_EQUAL(cost, factor.error(values), 1e-10);
  EXPECT(assert_equal(expected,
                      factor.linearize(values)->augmentedInformation(), 1e-9));
}

// Translation along a plane or line leaves its projected cost unchanged.
TEST(RegistrationFactor, ProjectedDistances) {
  const Vector3 n = Vector3::UnitZ();
  const Vector3 d = Vector3::UnitX();
  const Point3 origin = Point3::Zero();
  const RegistrationFactor factor(
      Pose3(), 2,
      {{origin, origin, n * n.transpose()},
       {origin, origin, Matrix3::Identity() - d * d.transpose()}});
  Values values;
  values.insert(2, Pose3(Rot3(), Point3(5, 3, 2)));
  // z^2 for the plane, plus y^2 + z^2 for the line.
  EXPECT_DOUBLES_EQUAL(8.5, factor.error(values), 1e-12);
  values.update(2, Pose3(Rot3(), Point3(-10, 3, 2)));
  EXPECT_DOUBLES_EQUAL(8.5, factor.error(values), 1e-12);
}

// The point-to-point solution should agree with closed-form registration.
TEST(RegistrationFactor, Align) {
  Point3Pairs pairs;
  RegistrationFactor::Correspondences points;
  const Pose3 delta(Rot3::Ry(0.15), Point3(0.2, 0.1, -0.3));
  for (const auto& match : matches()) {
    const Point3 q = delta.transformFrom(match.source);
    points.push_back({q, match.source});
    pairs.emplace_back(q, match.source);
  }
  const auto expected = Pose3::Align(pairs);
  CHECK(expected.has_value());
  NonlinearFactorGraph graph;
  graph.emplace_shared<RegistrationFactor>(target, 2, points);
  Values initial;
  initial.insert(2, target);
  const Values result = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(target.compose(*expected), result.at<Pose3>(2), 1e-6));
}

// A pure translation is recovered by one iSAM2 linearization with an anchor.
TEST(RegistrationFactor, IncrementalTranslation) {
  const Point3 offset(0.1, -0.2, 0.3);
  RegistrationFactor::Correspondences points;
  for (const auto& match : matches()) {
    points.push_back({match.source + offset, match.source});
  }
  NonlinearFactorGraph graph;
  graph.addPrior(9, target, noiseModel::Isotropic::Sigma(6, 0.1));
  graph.emplace_shared<RegistrationFactor>(9, 2, points);
  Values initial;
  initial.insert(9, target);
  initial.insert(2, target);
  ISAM2 isam;
  isam.update(graph, initial);
  EXPECT(assert_equal(target.compose(Pose3(Rot3(), offset)),
                      isam.calculateEstimate<Pose3>(2), 1e-8));
}

// Reassociation replaces the old immutable factor, including its cached
// linearization. Compare against the graph containing only the new matches.
TEST(RegistrationFactor, IncrementalReplacement) {
  auto correspondences = [](const Pose3& delta, const Matrix3& W) {
    RegistrationFactor::Correspondences points;
    for (const auto& match : matches()) {
      points.push_back({delta.transformFrom(match.source), match.source, W});
    }
    return points;
  };
  const Pose3 oldDelta(Rot3(), Point3(0.1, -0.2, 0.3));
  const Pose3 newDelta(Rot3::RzRyRx(0.05, -0.04, 0.1),
                       Point3(-0.5, 0.3, 0.2));
  NonlinearFactorGraph graph;
  graph.addPrior(9, target, noiseModel::Isotropic::Sigma(6, 0.1));
  graph.emplace_shared<RegistrationFactor>(
      9, 2, correspondences(oldDelta, Matrix3::Identity()));
  Values initial;
  initial.insert(9, target);
  initial.insert(2, target);
  ISAM2Params params;
  params.relinearizeThreshold = 0.0;
  params.relinearizeSkip = 1;
  params.cacheLinearizedFactors = true;
  params.findUnusedFactorSlots = true;
  ISAM2 isam(params);
  const auto first = isam.update(graph, initial);
  EXPECT(assert_equal(target.compose(oldDelta),
                      isam.calculateEstimate<Pose3>(2), 1e-8));

  NonlinearFactorGraph replacement;
  const Matrix3 W = Vector3(2.0, 3.0, 4.0).asDiagonal();
  replacement.emplace_shared<RegistrationFactor>(
      9, 2, correspondences(newDelta, W));
  isam.update(replacement, Values(), {first.newFactorsIndices.at(1)});
  for (int i = 0; i < 5; ++i) isam.update();
  NonlinearFactorGraph batch;
  batch.push_back(graph[0]);
  batch.push_back(replacement[0]);
  const Values expected =
      LevenbergMarquardtOptimizer(batch, initial).optimize();
  EXPECT(assert_equal(expected.at<Pose3>(2),
                      isam.calculateEstimate<Pose3>(2), 1e-6));
  EXPECT(assert_equal(target.compose(newDelta),
                      isam.calculateEstimate<Pose3>(2), 1e-6));
}

// Rank-deficient factors can jointly constrain a pose. Exercise both the
// Hessian and QR elimination paths without adding artificial information.
TEST(RegistrationFactor, RankDeficientFactors) {
  const Point3 offset(0.1, -0.2, 0.3);
  const Matrix3 plane = Vector3::UnitZ() * Vector3::UnitZ().transpose();
  const Matrix3 line = Matrix3::Identity() - plane;
  RegistrationFactor::Correspondences planes, lines;
  for (const auto& match : matches()) {
    const Point3 q = match.source + offset;
    planes.push_back({q, match.source, plane});
    lines.push_back({q, match.source, line});
  }
  NonlinearFactorGraph graph;
  graph.addPrior(9, target, noiseModel::Isotropic::Sigma(6, 0.1));
  graph.emplace_shared<RegistrationFactor>(9, 2, planes);
  graph.emplace_shared<RegistrationFactor>(9, 2, lines);
  Values initial;
  initial.insert(9, target);
  initial.insert(2, target);
  for (const auto factorization : {ISAM2Params::CHOLESKY, ISAM2Params::QR}) {
    ISAM2Params params;
    params.factorization = factorization;
    ISAM2 isam(params);
    isam.update(graph, initial);
    EXPECT(assert_equal(target.compose(Pose3(Rot3(), offset)),
                        isam.calculateEstimate<Pose3>(2), 1e-8));
  }
}

// A tolerated negative eigenvalue must not become negative cost or curvature.
TEST(RegistrationFactor, PsdRoundoff) {
  const Matrix3 W = Vector3(1e12, -0.5, 1e12).asDiagonal();
  const Point3 origin = Point3::Zero();
  const RegistrationFactor factor(Pose3(), 2, {{origin, origin, W}});
  Values values;
  values.insert(2, Pose3(Rot3(), Point3(0, 1, 0)));
  EXPECT_DOUBLES_EQUAL(0.0, factor.error(values), 1e-12);
  const Matrix expected = Vector3(1e12, 0.0, 1e12).asDiagonal();
  const Matrix augmented = factor.linearize(values)->augmentedInformation();
  EXPECT(assert_equal(expected, augmented.block<3, 3>(3, 3), 1e-12));
  EXPECT_DOUBLES_EQUAL(0.0, augmented(6, 6), 1e-12);
  const Matrix3 indefinite = Vector3(1e12, -2.0, 1e12).asDiagonal();
  CHECK_EXCEPTION(RegistrationFactor(Pose3(), 2,
                                     {{origin, origin, indefinite}}),
                  std::invalid_argument);
}

// A positive determinant alone does not imply positive definiteness.
TEST(RegistrationFactor, PrincipalMinors) {
  const Point3 origin = Point3::Zero();
  for (double scale : {1e-130, 1.0, 1e130}) {
    const Matrix3 indefinite = Vector3(scale, -scale, -scale).asDiagonal();
    CHECK_EXCEPTION(RegistrationFactor(Pose3(), 2,
                                       {{origin, origin, indefinite}}),
                    std::invalid_argument);
    const Matrix3 valid = scale * Matrix3::Identity();
    const RegistrationFactor factor(Pose3(), 2, {{origin, origin, valid}});
    Values values;
    values.insert(2, Pose3(Rot3(), Point3(1, 0, 0)));
    EXPECT_DOUBLES_EQUAL(0.5, factor.error(values) / scale, 1e-12);
  }
}

// A copy preserves all measurements, and equality distinguishes keys and
// weights.
TEST(RegistrationFactor, Clone) {
  const RegistrationFactor factor(9, 2, matches());
  EXPECT(factor.equals(*factor.clone()));
  EXPECT(assert_equal(factor, RegistrationFactor(9, 2, matches())));
  const RegistrationFactor fixed(target, 2, matches());
  EXPECT(fixed.equals(*fixed.clone()));
  EXPECT(assert_equal(fixed, RegistrationFactor(target, 2, matches())));
  EXPECT(!fixed.equals(factor));
  EXPECT(!fixed.equals(RegistrationFactor(source, 2, matches())));
  EXPECT(!fixed.equals(RegistrationFactor(target, 3, matches())));
  EXPECT(!factor.equals(RegistrationFactor(3, 4, matches())));
  auto changed = matches();
  changed[0].information *= 2;
  EXPECT(!factor.equals(RegistrationFactor(9, 2, changed)));
  changed = matches();
  changed[0].source.x() += 1.0;
  EXPECT(!factor.equals(RegistrationFactor(9, 2, changed)));
  changed = matches();
  changed[0].target.x() += 1.0;
  EXPECT(!fixed.equals(RegistrationFactor(target, 2, changed)));
  changed.pop_back();
  EXPECT(!fixed.equals(RegistrationFactor(target, 2, changed)));
}

#if GTSAM_ENABLE_BOOST_SERIALIZATION
// Round-trip both target modes, alone and through a factor graph.
TEST(RegistrationFactor, Serialization) {
  using namespace serializationTestHelpers;
  Values values;
  values.insert(9, target);
  values.insert(2, source);

  const RegistrationFactor binary(9, 2, matches());
  const RegistrationFactor fixed(target, 2, matches());
  // Direct round trips into valid factors avoid exposing a public empty
  // constructor solely for serialization.
  const RegistrationFactor robust(
      target, 2, matches(), noiseModel::mEstimator::Cauchy::Create(1.5));
  for (const auto* factor : {&binary, &fixed, &robust}) {
    for (const auto mode : {0, 1, 2}) {
      RegistrationFactor loaded(Pose3(), 1, matches());
      if (mode == 0)
        roundtrip(*factor, loaded);
      else if (mode == 1)
        roundtripXML(*factor, loaded);
      else
        roundtripBinary(*factor, loaded);
      EXPECT(assert_equal(*factor, loaded));
      EXPECT_DOUBLES_EQUAL(factor->error(values), loaded.error(values), 1e-10);
      EXPECT(assert_equal(factor->linearize(values)->augmentedInformation(),
                          loaded.linearize(values)->augmentedInformation(),
                          1e-10));
    }
  }

  // Polymorphic graph serialization exercises both arities, including
  // construction of the factor through its NonlinearFactor pointer.
  NonlinearFactorGraph graph;
  graph.add(binary);
  graph.add(fixed);
  graph.add(robust);
  for (const auto mode : {0, 1, 2}) {
    NonlinearFactorGraph loaded;
    if (mode == 0)
      roundtrip(graph, loaded);
    else if (mode == 1)
      roundtripXML(graph, loaded);
    else
      roundtripBinary(graph, loaded);
    EXPECT(assert_equal(graph, loaded));
    EXPECT_DOUBLES_EQUAL(graph.error(values), loaded.error(values), 1e-10);
    EXPECT(assert_equal(*graph.linearize(values), *loaded.linearize(values)));
  }
}
#endif

// Reject invalid inputs at construction before they can corrupt a solve.
TEST(RegistrationFactor, InvalidInputs) {
  CHECK_EXCEPTION(RegistrationFactor(2, 2, matches()), std::invalid_argument);
  CHECK_EXCEPTION(RegistrationFactor(target, 2, {}), std::invalid_argument);
  auto bad = matches();
  bad[0].information(0, 1) = 1;
  CHECK_EXCEPTION(RegistrationFactor(1, 2, bad), std::invalid_argument);
  bad[0].information(1, 0) = 2;
  bad[0].information(0, 1) = 2;
  CHECK_EXCEPTION(RegistrationFactor(1, 2, bad), std::invalid_argument);
  bad = matches();
  bad[0].source.x() = std::numeric_limits<double>::quiet_NaN();
  CHECK_EXCEPTION(RegistrationFactor(target, 2, bad), std::invalid_argument);
}

}  // namespace registration

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
