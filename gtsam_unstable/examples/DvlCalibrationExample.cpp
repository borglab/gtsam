/// @file DvlCalibrationExample.cpp
/// Which maneuvers constrain a bottom-track DVL mount?
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam_unstable/examples/scenario_harness/DvlCalibration.h>
#include <gtsam_unstable/examples/scenario_harness/IMUScenarios.h>
#include <gtsam_unstable/navigation/DvlCalibrationFactor.h>

#include <iostream>
#include <random>

namespace {
using gtsam::DvlCalibrationFactor;
using gtsam::Key;
using gtsam::LevenbergMarquardtOptimizer;
using gtsam::NonlinearFactorGraph;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::Scenario;
using gtsam::Values;
using gtsam::Vector3;
using gtsam::Vector6;
using imu_scenarios::mountExcitation;

constexpr Key kMount = 0;

// Generate ground-truth sensor twists via the inverse adjoint, independently
// of the factor's cross-product implementation. Only DVL velocity is noisy.
NonlinearFactorGraph observations(const Scenario& scenario,
                                  const Pose3& truth) {
  NonlinearFactorGraph graph;
  constexpr double kSigma = 0.01;  // m/s per axis
  const auto model = gtsam::noiseModel::Isotropic::Sigma(3, kSigma);
  std::mt19937 engine(42);
  std::normal_distribution<double> noise(0.0, kSigma);
  for (int sample = 0; sample < 150; ++sample) {
    const double time = sample * 0.2;
    const Vector3 velocity = scenario.velocity_b(time);
    const Vector3 omega = scenario.omega_b(time);
    Vector6 twist;
    twist << omega, velocity;
    Vector3 measured = truth.inverse().Adjoint(twist).tail<3>();
    for (int axis = 0; axis < 3; ++axis) measured(axis) += noise(engine);
    graph.emplace_shared<DvlCalibrationFactor>(kMount, velocity, omega,
                                               measured, model);
  }
  return graph;
}

void run(const char* name, const Scenario& scenario) {
  const Pose3 truth(Rot3::RzRyRx(0.08, -0.05, 0.12), Point3(0.35, -0.1, 0.2));
  const auto graph = observations(scenario, truth);
  Values initial;
  initial.insert(kMount, Pose3());
  const auto fit = LevenbergMarquardtOptimizer(graph, initial).optimize();
  const auto mount = fit.at<Pose3>(kMount);

  // Inspect the undamped measurement system. Damping can make the solver
  // return a value even for a completely unobserved translation.
  const auto info = mountExcitation(graph.linearize(fit)->jacobian().first);
  std::cout << name << ": rotation rank " << info.rotationRank
            << ", conditional translation rank " << info.translationRank
            << ", strengths (1/m) " << info.strengths.transpose() << '\n';
  if (info.translationRank >= 2) {
    const auto axis = mount.rotation().rotate(info.weakestAxis);
    std::cout << "  Weakest body axis: " << axis.transpose() << '\n';
  }
  if (info.rotationRank < 3 || info.translationRank < 3) {
    std::cout << "  Incomplete excitation. Withholding full mount.\n";
    return;
  }
  std::cout << "  Lever arm (m): " << mount.translation().transpose()
            << "\n  Rotation error (rad): "
            << Rot3::Logmap(truth.rotation().between(mount.rotation())).norm()
            << "\n  Lever arm error (m): "
            << (mount.translation() - truth.translation()).norm()
            << "\n  Weakest linearized standard deviation (m): "
            << 1.0 / info.strengths(2) << '\n';
}
}  // namespace

int main() {
  namespace scenarios = imu_scenarios;
  run("Vertical", scenarios::vertical());
  run("TypicalNavigation", scenarios::typicalNavigation());
  run("WaypointSpline", scenarios::waypointSpline());
  std::vector<gtsam::Vector3> attitudes = {
      {0, 0, 0},         {0.2, -0.3, 0.4}, {-0.3, 0.2, -0.5}, {0.1, 0.3, 0.6},
      {0.3, -0.2, -0.3}, {-0.2, 0.1, 0.4}, {0, 0, 0}};
  run("Rotating spline",
      scenarios::SplineScenario(scenarios::defaultSplineWaypoints(), attitudes,
                                scenarios::kSplinePathDuration));
  // Same rank need not imply comparable precision.
  for (auto& attitude : attitudes) attitude *= 0.05;
  run("Weak rotation",
      scenarios::SplineScenario(scenarios::defaultSplineWaypoints(), attitudes,
                                scenarios::kSplinePathDuration));
}
