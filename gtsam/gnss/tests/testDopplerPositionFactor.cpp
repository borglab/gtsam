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

#include <stdexcept>
#include <string>
#include <vector>

using namespace gtsam;
using namespace gtsam::gnss_test;
using symbol_shorthand::D;  // receiver clock drift [s/s]
using symbol_shorthand::O;  // orbit corrections [m]
using symbol_shorthand::P;  // body pose
using symbol_shorthand::T;  // transmitter clock drift [s/s]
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
bool checkDerivatives(const std::string& name, const Factor& factor,
                      const Values& values = states()) {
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
namespace unknown_transmitters {

using known_transmitters::checkDerivatives;
using known_transmitters::kArm;
using known_transmitters::kNav;
using known_transmitters::transmitters;

const Vector6 kOrbitError{900.0, -20.0, 60.0, -70.0, 80.0, 110.0};

Values states() {
  Values values = known_transmitters::states();
  values.insert(T(1), 2e-7);
  values.insert(T(2), -5e-7);
  values.insert(T(3), 6e-8);
  // The wrapper stores vectors with a dynamic size.
  values.insert(O(2), kOrbitError);
  values.insert(O(3), Vector(Vector6{-400.0, 30.0, 20.0, 90.0, -50.0, 70.0}));
  return values;
}

// The tower is known. All satellites have an unknown clock, and the last two
// also have a rough orbit.
template <class Factor>
void addAll(Factor& factor) {
  const auto models = transmitters();
  factor.add(models[0], 10.0, 0.5);
  factor.add(T(1), models[1], -20.0, 0.6);
  factor.add(T(2), O(2), models[2].withOrbitCorrections(120.0), 30.0, 0.7);
  factor.add(T(3), O(3), models[3].withOrbitCorrections(-60.0), -40.0, 0.8);
}

// Check the derivatives by all variables, in batches that mix known and unknown
// transmitters.
TEST(DopplerPositionFactor, UnknownTransmitterJacobians) {
  DopplerPositionFactor point(X(0), V(0), D(0), kNav);
  DopplerPositionFactorArm arm(P(0), V(0), D(0), kArm, kNav);
  SingleDifferenceDopplerPositionFactor difference(X(0), V(0), kNav);
  SingleDifferenceDopplerPositionFactorArm differenceArm(P(0), V(0), kArm,
                                                         kNav);
  addAll(point);
  addAll(arm);
  addAll(difference);
  addAll(differenceArm);
  const Values values = states();
  EXPECT(checkDerivatives(name_, point, values));
  EXPECT(checkDerivatives(name_, arm, values));
  EXPECT(checkDerivatives(name_, difference, values));
  EXPECT(checkDerivatives(name_, differenceArm, values));
}

// An unknown drift adds to the known one, and orbit corrections move the
// satellite. Known transmitters with these values give the same residuals.
TEST(DopplerPositionFactor, UnknownTransmitterResiduals) {
  const Values values = states();
  const auto corrected = [](const gnss::TransmitterRangeRate& model,
                            double drift, const Vector6& corrections) {
    const Vector6 change = model.partials * corrections;
    return gnss::TransmitterRangeRate(model.position + change.head<3>(),
                                      model.velocity + change.tail<3>(),
                                      model.clockDrift + drift);
  };
  const auto models = transmitters();
  DopplerPositionFactor known(X(0), V(0), D(0), kNav);
  known.add(models[0], 10.0, 0.5);
  known.add(corrected(models[1], 2e-7, Vector6::Zero()), -20.0, 0.6);
  known.add(
      corrected(models[2].withOrbitCorrections(120.0), -5e-7, kOrbitError),
      30.0, 0.7);
  known.add(corrected(models[3].withOrbitCorrections(-60.0), 6e-8,
                      values.at<Vector6>(O(3))),
            -40.0, 0.8);

  DopplerPositionFactor unknown(X(0), V(0), D(0), kNav);
  addAll(unknown);
  EXPECT(assert_equal(known.unwhitenedError(values),
                      unknown.unwhitenedError(values), 1e-6));
}

// Keys that add() leaves out take no graph variable.
TEST(DopplerPositionFactor, OptionalKeys) {
  DopplerPositionFactor factor(X(0), V(0), D(0), kNav);
  addAll(factor);
  EXPECT(assert_container_equality(
      KeyVector{X(0), V(0), D(0), T(1), T(2), T(3), O(2), O(3)},
      factor.keys()));
  EXPECT(factor.observationKeys(0).empty());
  EXPECT(assert_container_equality(KeyVector{T(1)}, factor.observationKeys(1)));
  EXPECT(assert_container_equality(KeyVector{T(2), O(2)},
                                   factor.observationKeys(2)));

  // Corrections need a rough orbit, and a key has one meaning.
  const auto models = transmitters();
  CHECK_EXCEPTION(factor.add(T(1), O(1), models[1], 0.0),
                  std::invalid_argument);
  CHECK_EXCEPTION(factor.add(O(2), models[0], 0.0), std::invalid_argument);
  EXPECT_LONGS_EQUAL(4, factor.epoch().size());

  // A difference needs two observations, but keeps its variables until then.
  SingleDifferenceDopplerPositionFactor single(X(0), V(0), kNav);
  single.add(T(2), O(2), models[2].withOrbitCorrections(0.0), 0.0);
  std::vector<Matrix> H;
  EXPECT_LONGS_EQUAL(0, single.unwhitenedError(states(), H).size());
  EXPECT_LONGS_EQUAL(4, H.size());
  EXPECT_LONGS_EQUAL(1, H[2].cols());
  EXPECT_LONGS_EQUAL(6, H[3].cols());
}

// A static receiver finds its position although every satellite has an unknown
// clock and an orbit error, and although its own clock wanders.
TEST(DopplerPositionFactor, LocatesReceiverWithUnknownTransmitters) {
  const Point3 position(300.0, -200.0, 40.0);
  const Point3 ecefPosition = kNav.transformFrom(position);
  const auto models = transmitters();
  NonlinearFactorGraph graph;
  Values initial;
  initial.insert(X(0), Point3(40e3, -30e3, 3e3));
  initial.insert(V(0), Vector3(0.0, 0.0, 0.0));
  graph.addPrior(V(0), Vector3(0.0, 0.0, 0.0),
                 noiseModel::Isotropic::Sigma(3, 1e-6));
  for (size_t i = 1; i < models.size(); ++i) {
    initial.insert(T(i), 0.0);
    initial.insert(O(i), Vector6(Vector6::Zero()));
    graph.addPrior(T(i), 0.0, noiseModel::Isotropic::Sigma(1, 1e-6));
    // The simulated errors are known here, so that the solution is exact.
    graph.addPrior(O(i), Vector6(i * kOrbitError / 3.0),
                   noiseModel::Isotropic::Sigma(6, 100.0));
  }
  for (int k = 0; k <= 12; ++k) {
    const double time = 20.0 * k - 120.0, drift = 1e-9 * k;
    initial.insert(D(k), 0.0);
    graph.addPrior(D(k), drift, noiseModel::Isotropic::Sigma(1, 1e-8));
    DopplerPositionFactor factor(X(0), V(0), D(k), kNav);
    for (size_t i = 1; i < models.size(); ++i) {
      const auto model = gnss::TransmitterRangeRate(
                             models[i].position + time * models[i].velocity,
                             models[i].velocity)
                             .withOrbitCorrections(time);
      const double rate = model(ecefPosition, Vector3::Zero(), drift, 1e-7 * i,
                                i * kOrbitError / 3.0);
      factor.add(T(i), O(i), model, rate, 0.1);
    }
    graph.add(factor);
  }
  const Values actual = LevenbergMarquardtOptimizer(graph, initial).optimize();
  EXPECT(assert_equal(position, actual.at<Point3>(X(0)), 1.0));
}

}  // namespace unknown_transmitters
/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
