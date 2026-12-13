/// @file testAidingNoise.cpp
/// Paired sensor experiments in the shared scenario harness.
#include <CppUnitLite/TestHarness.h>
#include <gtsam_unstable/examples/scenario_harness/FilterScenarioRunner.h>

using imu_scenarios::ImuSimulator;
using imu_scenarios::RunOptions;
using imu_scenarios::navGravity;
using imu_scenarios::typicalNavigation;

// Adding or reordering aiding draws preserves the other sensors and bias walk.
TEST(AidingNoise, PairedRuns) {
  RunOptions opts;
  opts.isolate_aiding_noise = true;
  opts.gyro_noise_sigma.setConstant(0.001);
  opts.accel_noise_sigma.setConstant(0.01);
  opts.gyro_bias_rw.setConstant(0.0001);
  opts.accel_bias_rw.setConstant(0.001);
  const auto scenario = typicalNavigation();
  auto params = std::make_shared<gtsam::PreintegrationParams>(navGravity());
  const gtsam::ScenarioRunner runner(scenario, params, opts.dt);
  std::mt19937 a(opts.seed), b(opts.seed), c(opts.seed);
  ImuSimulator dvl(opts, a, opts.gyro_bias, opts.accel_bias);
  ImuSimulator all(opts, b, opts.gyro_bias, opts.accel_bias);
  ImuSimulator reversed(opts, c, opts.gyro_bias, opts.accel_bias);
  const Eigen::Vector3d sigma = Eigen::Vector3d::Constant(0.1);
  for (int k = 0; k < 10; ++k) {
    const double t = k * opts.dt;
    const auto gt = scenario.navState(t);
    const auto x = dvl.sample(runner, t);
    const auto y = all.sample(runner, t);
    reversed.sample(runner, t);
    CHECK(x.omega == y.omega);
    CHECK(x.accel == y.accel);

    const auto p = all.samplePosition(gt, sigma);
    const auto v = all.sampleDvl(gt, sigma);
    const auto z = all.sampleDepth(gt, 0.1);
    // At rest at the origin, equal noise scales must not give cloned streams.
    if (k == 0) {
      CHECK(p.position != v.body_velocity);
    }
    CHECK(v.body_velocity == dvl.sampleDvl(gt, sigma).body_velocity);
    CHECK(z.depth == reversed.sampleDepth(gt, 0.1).depth);
    CHECK(v.body_velocity == reversed.sampleDvl(gt, sigma).body_velocity);
    CHECK(p.position == reversed.samplePosition(gt, sigma).position);
    dvl.randomWalkBias();
    all.randomWalkBias();
    reversed.randomWalkBias();
    CHECK(dvl.gyroBias() == all.gyroBias());
    CHECK(dvl.accelBias() == all.accelBias());
  }
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
