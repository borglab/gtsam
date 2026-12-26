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
// from the error that this linear model has at delta.
TEST(RobustLinearization, WeightsAtEstimate) {
  using namespace noiseModel::mEstimator;
  const Values theta = linearizationPoint();
  const VectorValues delta = correction();

  for (const auto scheme : {Base::Block, Base::Scalar}) {
    const auto loss = Cauchy::Create(1.0, scheme);
    internal::ReweightedFactor robust(std::make_shared<BetweenFactor<Pose3>>(
        kA, kB, kMeasured, noiseModel::Robust::Create(loss, kGaussian)));

    // Without a correction, this is the usual linearization.
    robust.moveTo(VectorValues::Zero(delta));
    EXPECT(robust.factor->linearize(theta)->equals(*robust.linearize(theta)));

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
    robust.moveTo(delta);
    EXPECT(expected->equals(*robust.linearize(theta)));
  }
}

class SpecialFactor : public BetweenFactor<Pose3> {
 public:
  using BetweenFactor<Pose3>::BetweenFactor;
  bool active(const Values&) const override { return false; }
  bool sendable() const override { return false; }
};

// A factor has no linear model while it is not active. One that is written in
// Python has to stay in its thread.
TEST(RobustLinearization, SpecialFactors) {
  internal::ReweightedFactor robust(
      std::make_shared<SpecialFactor>(kA, kB, kMeasured, kGaussian));
  robust.moveTo(correction());
  EXPECT(!robust.linearize(linearizationPoint()));
  EXPECT(!robust.sendable());
}

// Only robust factors with at least one fixed variable are weighted anew. The
// others keep their places in the graph.
TEST(RobustLinearization, SelectsRobustFactorsOnFixedVariables) {
  const auto loss = noiseModel::Robust::Create(
      noiseModel::mEstimator::Huber::Create(1.345), kGaussian);
  const NonlinearFactor::shared_ptr null,
      plain =
          std::make_shared<BetweenFactor<Pose3>>(kA, kB, kMeasured, kGaussian),
      robust =
          std::make_shared<BetweenFactor<Pose3>>(kA, kB, kMeasured, loss);
  EXPECT(internal::robustOnFixedVariable(robust, {kB}) == robust);
  EXPECT(!internal::robustOnFixedVariable(robust, {}));
  EXPECT(!internal::robustOnFixedVariable(robust, {3}));
  EXPECT(!internal::robustOnFixedVariable(plain, {kB}));
  EXPECT(!internal::robustOnFixedVariable(null, {kB}));

  const Values theta = linearizationPoint();
  const VectorValues delta = correction();
  NonlinearFactorGraph graph;
  for (const auto& factor : {robust, null, plain}) graph.push_back(factor);
  auto reweighted = internal::findReweightedFactors(graph, {});
  EXPECT(reweighted.empty());
  const auto usual = internal::linearize(graph, theta, delta, &reweighted);
  EXPECT(usual->equals(*graph.linearize(theta)));

  reweighted = internal::findReweightedFactors(graph, {kB});
  EXPECT_LONGS_EQUAL(1, reweighted.size());
  internal::ReweightedFactor expected = reweighted.at(0);
  EXPECT(expected.factor == robust);
  expected.moveTo(delta);
  const auto actual = internal::linearize(graph, theta, delta, &reweighted);
  EXPECT_LONGS_EQUAL(3, actual->size());
  EXPECT(actual->at(0)->equals(*expected.linearize(theta)));
  EXPECT(!actual->at(0)->equals(*usual->at(0)));
  EXPECT(!actual->at(1));
  EXPECT(actual->at(2)->equals(*usual->at(2)));
}

}  // namespace between_fixture
/* ************************************************************************* */

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
