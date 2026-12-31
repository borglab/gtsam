/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testDopplerPositionFactor.cpp
// Test the Doppler factors that depend on the receiver position.
// Author: DLuminary

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/gnss/DopplerFactor.h>
#include <gtsam/gnss/tests/gnssTestHelpers.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <string>
#include <vector>

using namespace gtsam;
using namespace gtsam::gnss_test;
using symbol_shorthand::B;  // IMU bias
using symbol_shorthand::D;  // receiver clock drift [s/s]
using symbol_shorthand::P;  // body pose
using symbol_shorthand::V;  // velocity [m/s]
using symbol_shorthand::X;  // receiver position [m]

/* ************************************************************************* */
namespace known_transmitters {

const Pose3 kNav = tokyo::ecefTnav();
const gnss::LeverArm kArm(Point3(0.4, -0.2, 1.1), Vector3(0.05, -0.1, 0.3));

// Three satellites in low Earth orbit and a tower, in the navigation frame.
std::vector<gnss::TransmitterRangeRate> transmitters() {
  const auto known = [](const Point3& position, const Vector3& velocity,
                        double clockDrift) {
    return gnss::TransmitterRangeRate(kNav.transformFrom(position),
                                      kNav.rotation().rotate(velocity),
                                      clockDrift);
  };
  return {known(Point3(9e3, -4e3, 60), Vector3(0, 0, 0), 5e-9),
          known(Point3(-3e5, 4e5, 5.6e5), Vector3(6800, 2400, 40), -2e-9),
          known(Point3(6e5, 1e5, 5.7e5), Vector3(-6700, 4200, 0), 1e-9),
          known(Point3(2e5, -8e5, 5.9e5), Vector3(5200, -5000, 20), 0.0)};
}

Values states() {
  Values values;
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.7), Point3(40, -25, 12));
  values.insert(P(0), pose);
  values.insert(X(0), pose.translation());
  values.insert(V(0), Vector3(21.0, -13.0, 2.0));
  values.insert(D(0), -4e-9);
  values.insert(B(0), imuBias::ConstantBias(Vector3{0.5, 0.2, 0.3},
                                            Vector3{0.01, -0.02, 0.03}));
  return values;
}

template <class Factor>
void addAll(Factor& factor) {
  double measured = 10.0, sigma = 0.5;
  for (const auto& model : transmitters())
    factor.add(model, measured *= -2.0, sigma += 0.1);
}

// Compare the derivatives of a factor with numerical ones, and its fast
// linearization with the generic one.
template <class Factor>
bool checkDerivatives(const std::string& name, const Factor& factor) {
  const Values values = states();
  const auto fast = factor.linearize(values);
  const auto generic = factor.NoiseModelFactor::linearize(values);
  return internal::testFactorJacobians(name, factor, values, 1e-3, 1e-2) &&
         assert_equal(generic->augmentedInformation(),
                      fast->augmentedInformation(),
                      1e-9 * generic->augmentedInformation().norm());
}

// Check the receiver position, velocity and clock drift, in both frames.
TEST(DopplerPositionFactor, Jacobians) {
  DopplerPositionFactor local(X(0), V(0), D(0), kNav);
  addAll(local);
  EXPECT(checkDerivatives(name_, local));
  DopplerPositionFactorArm arm(P(0), V(0), D(0), kArm, kNav);
  addAll(arm);
  EXPECT(checkDerivatives(name_, arm));
}

// Check attitude, position, velocity, IMU bias and drift in the same batch.
TEST(DopplerPositionFactorArmBias, Jacobians) {
  DopplerPositionFactorArmBias factor(P(0), V(0), B(0), D(0), kArm, kNav);
  addAll(factor);
  EXPECT(checkDerivatives(name_, factor));
}

// A stationary gyro measures Earth rotation and bias even in a local frame.
TEST(DopplerPositionFactorArmBias, StationaryAntenna) {
  Values local = states();
  local.update(V(0), Vector3{0, 0, 0});
  const Pose3 pose = kNav * local.at<Pose3>(P(0));
  const Vector3 earthRate{0, 0, gnss::OMGE};
  const auto& bias = local.at<imuBias::ConstantBias>(B(0));
  const gnss::LeverArm raw(
      kArm.b, pose.rotation().unrotate(earthRate) + bias.gyroscope());
  DopplerPositionFactorArmBias factor(P(0), V(0), B(0), D(0), raw, kNav);
  DopplerPositionFactorArmBias ecef(P(0), V(0), B(0), D(0), raw);
  for (const auto& model : transmitters()) {
    const double rate =
        model(raw(pose), Vector3::Zero(), local.at<double>(D(0)));
    factor.add(model, rate, 0.1);
    ecef.add(model, rate, 0.1);
  }
  EXPECT(factor.unwhitenedError(local).norm() < 1e-8);
  Values global = local;
  global.update(P(0), pose);
  EXPECT(ecef.unwhitenedError(global).norm() < 1e-8);
  global.update(B(0), imuBias::ConstantBias());
  EXPECT(ecef.unwhitenedError(global).norm() > 1e-3);
}

// With coincident sensors the gyro bias cannot change the range rate.
TEST(DopplerPositionFactorArmBias, ZeroOffset) {
  DopplerPositionFactorArmBias factor(P(0), V(0), B(0), D(0), {}, kNav);
  DopplerPositionFactorArm fixed(P(0), V(0), D(0), {}, kNav);
  addAll(factor);
  addAll(fixed);
  const Values values = states();
  EXPECT(assert_equal(fixed.unwhitenedError(values),
                      factor.unwhitenedError(values), 1e-9));
}

// The first transmitter is the reference for all rows and derivatives.
TEST(SingleDifferenceDopplerPositionFactor, Jacobians) {
  SingleDifferenceDopplerPositionFactor local(X(0), V(0), kNav);
  addAll(local);
  EXPECT(checkDerivatives(name_, local));
  SingleDifferenceDopplerPositionFactorArm arm(P(0), V(0), kArm, kNav);
  addAll(arm);
  EXPECT(checkDerivatives(name_, arm));
}

// Each residual is the prediction at the antenna minus the measurement. The
// receiver frame and the lever arm only change how the antenna state is
// computed.
TEST(DopplerPositionFactor, ResidualsAndFrames) {
  const Values values = states();
  const Pose3 pose = kNav * values.at<Pose3>(P(0));
  const Vector3 bodyVelocity = kNav.rotation().rotate(values.at<Vector3>(V(0)));
  const Point3 position = kArm(pose);
  const Vector3 velocity = kArm(pose, bodyVelocity);
  const double drift = values.at<double>(D(0));

  const auto models = transmitters();
  const Vector4 expected{models[0](position, velocity, drift) + 20.0,
                         models[1](position, velocity, drift) - 40.0,
                         models[2](position, velocity, drift) + 80.0,
                         models[3](position, velocity, drift) - 160.0};

  DopplerPositionFactorArm local(P(0), V(0), D(0), kArm, kNav);
  DopplerPositionFactorArm ecef(P(0), V(0), D(0), kArm);
  DopplerPositionFactor antenna(X(0), V(0), D(0));
  addAll(local);
  addAll(ecef);
  addAll(antenna);
  Values global = values;
  global.update(P(0), pose);
  global.update(V(0), bodyVelocity);
  Values atAntenna = values;
  atAntenna.update(X(0), position);
  atAntenna.update(V(0), velocity);
  EXPECT(assert_equal(Vector(expected), local.unwhitenedError(values), 1e-6));
  EXPECT(assert_equal(Vector(expected), ecef.unwhitenedError(global), 1e-6));
  EXPECT(
      assert_equal(Vector(expected), antenna.unwhitenedError(atAntenna), 1e-6));
}

// Differences don't depend on the receiver clock drift.
TEST(SingleDifferenceDopplerPositionFactor, EliminatesReceiverDrift) {
  const Values values = states();
  const Point3 position = kNav.transformFrom(values.at<Point3>(X(0)));
  const Vector3 velocity = kNav.rotation().rotate(values.at<Vector3>(V(0)));
  for (const double drift : {0.0, 3e-6}) {
    SingleDifferenceDopplerPositionFactor factor(X(0), V(0), kNav);
    for (const auto& model : transmitters())
      factor.add(model, model(position, velocity, drift), 0.1);
    EXPECT_LONGS_EQUAL(3, factor.dim());
    EXPECT(assert_equal(Vector(Vector3::Zero()), factor.unwhitenedError(values),
                        1e-6));
  }
}

// A static receiver finds its position and clock drift, 50 km from its first
// guess. The satellites cross the sky in four minutes, with known states.
TEST(DopplerPositionFactor, LocatesReceiver) {
  const Point3 position(300.0, -200.0, 40.0);
  const Point3 ecefPosition = kNav.transformFrom(position);
  const double drift = 5e-8;
  NonlinearFactorGraph graph;
  graph.addPrior(V(0), Vector3(0.0, 0.0, 0.0),
                 noiseModel::Isotropic::Sigma(3, 1e-6));
  DopplerPositionFactor factor(X(0), V(0), D(0), kNav);
  for (int time = -120; time <= 120; time += 20) {
    for (const auto& start : transmitters()) {
      const gnss::TransmitterRangeRate model(
          start.position + time * start.velocity, start.velocity);
      factor.add(model, model(ecefPosition, Vector3::Zero(), drift), 0.1);
    }
  }
  graph.add(factor);

  Values initial;
  initial.insert(X(0), Point3(40e3, -30e3, 3e3));
  initial.insert(V(0), Vector3(0.0, 0.0, 0.0));
  initial.insert(D(0), 0.0);
  const Values actual = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(position, actual.at<Point3>(X(0)), 1e-2));
  EXPECT_DOUBLES_EQUAL(drift, actual.at<double>(D(0)), 1e-12);
}

}  // namespace known_transmitters
/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
