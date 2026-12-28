/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * File: testRobustLinearization.cpp
 * Purpose: Unit tests for robust weights on fixed variables
 * Author: DLuminary
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/internal/RobustLinearization.h>
#include <gtsam/slam/BetweenFactor.h>

using namespace gtsam;

/* ************************************************************************* */
namespace between_fixture {

const Key kA = 1, kB = 2;
const auto kGaussian =
    noiseModel::Diagonal::Sigmas(Vector6{0.1, 0.1, 0.1, 0.2, 0.2, 0.2});
const auto kHuber = noiseModel::Robust::Create(
    noiseModel::mEstimator::Huber::Create(1.345), kGaussian);
const Pose3 kMeasured(Rot3::RzRyRx(0.1, -0.2, 0.3), Point3(1, 2, 3));

Values linearizationPoint() {
  const Pose3 a(Rot3::Ypr(0.4, 0.3, 0.2), Point3(4, 5, 6));
  Values theta;
  theta.insert(kA, a);
  theta.insert(kB, a.compose(kMeasured).retract(
                       Vector6{0.2, -0.1, 0.3, 0.5, -0.4, 0.6}));
  return theta;
}

VectorValues correction() {
  VectorValues delta;
  delta.insert(kA, Vector6{0.05, -0.02, 0.03, 0.2, 0.1, -0.1});
  delta.insert(kB, Vector6{-0.15, 0.1, -0.2, -0.3, 0.2, -0.5});
  return delta;
}

// The Jacobian and the right-hand side stay those at theta. The weights come
// from the error that this linear model has at theta + delta.
TEST(RobustLinearization, WeightsAtEstimate) {
  using namespace noiseModel::mEstimator;
  const Values theta = linearizationPoint();
  const VectorValues delta = correction();

  for (const auto scheme : {Base::Block, Base::Scalar}) {
    const auto loss = Cauchy::Create(1.0, scheme);
    const BetweenFactor<Pose3> robust(
        kA, kB, kMeasured, noiseModel::Robust::Create(loss, kGaussian));

    // Without a correction, this is the usual linearization.
    EXPECT(robust.linearize(theta)->equals(*internal::linearizeRobust(
        robust, theta, VectorValues::Zero(delta))));

    // With one, only the weights change.
    const BetweenFactor<Pose3> plain(kA, kB, kMeasured, kGaussian);
    const auto expected =
        std::dynamic_pointer_cast<JacobianFactor>(plain.linearize(theta));
    const Vector6 error = expected->error_vector(delta);
    Vector6 weights = Vector6::Constant(loss->sqrtWeight(error.norm()));
    if (scheme == Base::Scalar) weights = loss->sqrtWeight(error);
    for (size_t j = 0; j < 2; ++j) {
      expected->getA(expected->begin() + j).array().colwise() *=
          weights.array();
    }
    expected->getb().array() *= weights.array();
    EXPECT(expected->equals(*internal::linearizeRobust(robust, theta, delta)));
  }
}

class ScalarFactor : public BetweenFactor<Pose3> {
 public:
  using BetweenFactor<Pose3>::BetweenFactor;
  Vector unwhitenedError(const Values&, OptionalMatrixVecType) const override {
    return Vector1(0.0);
  }
};

// An error that doesn't fit the noise model throws, as usual.
TEST(RobustLinearization, WrongDimension) {
  const ScalarFactor factor(kA, kB, kMeasured, kHuber);
  CHECK_EXCEPTION(
      internal::linearizeRobust(factor, linearizationPoint(), correction()),
      std::invalid_argument);
}

class InactiveFactor : public BetweenFactor<Pose3> {
 public:
  using BetweenFactor<Pose3>::BetweenFactor;
  bool active(const Values&) const override { return false; }
};

// Only robust factors on a fixed variable take their weights at the estimate.
// All factors keep their places in the graph.
TEST(RobustLinearization, Graph) {
  NonlinearFactorGraph graph;
  graph.emplace_shared<BetweenFactor<Pose3>>(kA, kB, kMeasured, kHuber);
  graph.push_back(NonlinearFactor::shared_ptr());
  graph.emplace_shared<BetweenFactor<Pose3>>(kA, kB, kMeasured, kGaussian);
  graph.emplace_shared<InactiveFactor>(kA, kB, kMeasured, kHuber);
  const auto robust =
      std::dynamic_pointer_cast<NoiseModelFactor>(graph.front());

  const Values theta = linearizationPoint();
  const VectorValues delta = correction();
  const auto usual = graph.linearize(theta);
  EXPECT(usual->equals(*internal::linearize(graph, theta, delta, KeySet())));
  EXPECT(usual->equals(*internal::linearize(graph, theta, delta, KeySet{3})));

  const auto actual = internal::linearize(graph, theta, delta, KeySet{kB});
  EXPECT_LONGS_EQUAL(4, actual->size());
  EXPECT(internal::linearizeRobust(*robust, theta, delta)
             ->equals(*actual->at(0)));
  EXPECT(!actual->at(0)->equals(*usual->at(0)));
  EXPECT(!actual->at(1));
  EXPECT(actual->at(2)->equals(*usual->at(2)));
  EXPECT(!internal::asRobust(graph[2]));
  EXPECT(!actual->at(3));
}

}  // namespace between_fixture
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
