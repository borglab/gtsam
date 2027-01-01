/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * testScenario.cpp
 * Tests for navigation scenarios and their motion derivatives.
 * Author: Frank Dellaert
 */

#include <gtsam/base/numericalDerivative.h>
#include <gtsam/basis/Chebyshev2.h>
#include <gtsam/navigation/ChebyshevScenario.h>
#include <gtsam/navigation/Scenario.h>

#include <CppUnitLite/TestHarness.h>
#include <cmath>
#include <fstream>
#include <cstdio>
#include <limits>
#include <utility>

using namespace std::placeholders;
using namespace std;
using namespace gtsam;

static const double kDegree = M_PI / 180.0;

// Helper function to create a common DiscreteScenario for multiple tests.
// The scenario has ground truth at t=0 and t=2.
static DiscreteScenario CreateSimpleDiscreteScenario() {
  const double t0 = 0.0, t1 = 2.0;

  // Data at t=0
  const Pose3 pose0;  // Identity
  const Vector3 omega0 = Vector3::Zero();
  const Vector3 vel0(1, 0, 0);
  const Vector3 acc0(0, 1, 0);

  // Data at t=2
  const Rot3 R1 = Rot3::Rodrigues(0, 0, 0.2); // Rotates by 0.2 rad around Z
  const Pose3 pose1(R1, Point3(2, 2, 0));
  const Vector3 omega1(0, 0, 0.1);
  const Vector3 vel1(1, 2, 0);
  const Vector3 acc1(0, 1, 0); // Constant acceleration in nav frame

  map<double, Pose3> poses;
  poses[t0] = pose0;
  poses[t1] = pose1;

  map<double, Vector3> omegas;
  omegas[t0] = omega0;
  omegas[t1] = omega1;

  map<double, Vector3> velocities;
  velocities[t0] = vel0;
  velocities[t1] = vel1;

  map<double, Vector3> accelerations;
  accelerations[t0] = acc0;
  accelerations[t1] = acc1;

  return DiscreteScenario(poses, omegas, velocities, accelerations);
}

/* ************************************************************************* */
TEST(Scenario, Spin) {
  //  angular velocity 6 kDegree/sec
  const double w = 6 * kDegree;
  const Vector3 W(0, 0, w), V(0, 0, 0);
  const ConstantTwistScenario scenario(W, V);

  const double T = 10;
  EXPECT(assert_equal(W, scenario.omega_b(T), 1e-9));
  EXPECT(assert_equal(V, scenario.velocity_b(T), 1e-9));
  EXPECT(assert_equal(W.cross(V), scenario.acceleration_b(T), 1e-9));

  const Pose3 T10 = scenario.pose(T);
  EXPECT(assert_equal(Vector3(0, 0, 60 * kDegree), T10.rotation().xyz(), 1e-9));
  EXPECT(assert_equal(Point3(0, 0, 0), T10.translation(), 1e-9));
}

/* ************************************************************************* */
TEST(Scenario, Forward) {
  const double v = 2;  // m/s
  const Vector3 W(0, 0, 0), V(v, 0, 0);
  const ConstantTwistScenario scenario(W, V);

  const double T = 15;
  EXPECT(assert_equal(W, scenario.omega_b(T), 1e-9));
  EXPECT(assert_equal(V, scenario.velocity_b(T), 1e-9));
  EXPECT(assert_equal(W.cross(V), scenario.acceleration_b(T), 1e-9));

  const Pose3 T15 = scenario.pose(T);
  EXPECT(assert_equal(Vector3(0, 0, 0), T15.rotation().xyz(), 1e-9));
  EXPECT(assert_equal(Point3(30, 0, 0), T15.translation(), 1e-9));
}

/* ************************************************************************* */
TEST(Scenario, Circle) {
  // Forward velocity 2m/s, angular velocity 6 kDegree/sec around Z
  const double v = 2, w = 6 * kDegree;
  const Vector3 W(0, 0, w), V(v, 0, 0);
  const ConstantTwistScenario scenario(W, V);

  const double T = 15;
  EXPECT(assert_equal(W, scenario.omega_b(T), 1e-9));
  EXPECT(assert_equal(V, scenario.velocity_b(T), 1e-9));
  EXPECT(assert_equal(W.cross(V), scenario.acceleration_b(T), 1e-9));

  // R = v/w, so test if circle is of right size
  const double R = v / w;
  const Pose3 T15 = scenario.pose(T);
  EXPECT(assert_equal(Vector3(0, 0, 90 * kDegree), T15.rotation().xyz(), 1e-9));
  EXPECT(assert_equal(Point3(R, R, 0), T15.translation(), 1e-9));
}

/* ************************************************************************* */
TEST(Scenario, Loop) {
  // Forward velocity 2m/s
  // Pitch up with angular velocity 6 kDegree/sec (negative in FLU)
  const double v = 2, w = 6 * kDegree;
  const Vector3 W(0, -w, 0), V(v, 0, 0);
  const ConstantTwistScenario scenario(W, V);

  const double T = 30;
  EXPECT(assert_equal(W, scenario.omega_b(T), 1e-9));
  EXPECT(assert_equal(V, scenario.velocity_b(T), 1e-9));
  EXPECT(assert_equal(W.cross(V), scenario.acceleration_b(T), 1e-9));

  // R = v/w, so test if loop crests at 2*R
  const double R = v / w;
  const Pose3 T30 = scenario.pose(30);
  EXPECT(assert_equal(Rot3::Rodrigues(0, M_PI, 0), T30.rotation(), 1e-9));
#ifdef GTSAM_USE_QUATERNIONS
  EXPECT(assert_equal(Vector3(-M_PI, 0, -M_PI), T30.rotation().xyz()));
#else
  EXPECT(assert_equal(Vector3(M_PI, 0, M_PI), T30.rotation().xyz()));
#endif
  EXPECT(assert_equal(Point3(0, 0, 2 * R), T30.translation(), 1e-9));
}

/* ************************************************************************* */
TEST(Scenario, LoopWithInitialPose) {
  // Forward velocity 2m/s
  // Pitch up with angular velocity 6 kDegree/sec (negative in FLU)
  const double v = 2, w = 6 * kDegree;
  const Vector3 W(0, -w, 0), V(v, 0, 0);
  const Rot3 nRb0 = Rot3::Yaw(M_PI);
  const Pose3 nTb0(nRb0, Point3(1, 2, 3));
  const ConstantTwistScenario scenario(W, V, nTb0);

  const double T = 30;
  EXPECT(assert_equal(W, scenario.omega_b(T), 1e-9));
  EXPECT(assert_equal(V, scenario.velocity_b(T), 1e-9));
  EXPECT(assert_equal(W.cross(V), scenario.acceleration_b(T), 1e-9));

  // R = v/w, so test if loop crests at 2*R
  const double R = v / w;
  const Pose3 T30 = scenario.pose(30);
  EXPECT(
      assert_equal(nRb0 * Rot3::Rodrigues(0, M_PI, 0), T30.rotation(), 1e-9));
  EXPECT(assert_equal(Point3(1, 2, 3 + 2 * R), T30.translation(), 1e-9));
}

/* ************************************************************************* */
TEST(Scenario, Accelerating) {
  // Set up body pointing towards y axis, and start at 10,20,0 with velocity
  // going in X. The body itself has Z axis pointing down
  const Rot3 nRb(Point3(0, 1, 0), Point3(1, 0, 0), Point3(0, 0, -1));
  const Point3 P0(10, 20, 0);
  const Vector3 V0(50, 0, 0);

  const double a = 0.2;  // m/s^2
  const Vector3 A(0, a, 0), W(0.1, 0.2, 0.3);
  const AcceleratingScenario scenario(nRb, P0, V0, A, W);

  const double T = 3;
  EXPECT(assert_equal(W, scenario.omega_b(T), 1e-9));
  EXPECT(assert_equal(Vector3(V0 + T * A), scenario.velocity_n(T), 1e-9));
  EXPECT(assert_equal(A, scenario.acceleration_n(T), 1e-9));

  {
    // Check acceleration in nav
    Matrix expected = numericalDerivative11<Vector3, double>(
        std::bind(&Scenario::velocity_n, scenario, std::placeholders::_1), T);
    EXPECT(assert_equal(Vector3(expected), scenario.acceleration_n(T), 1e-9));
  }

  const Pose3 T3 = scenario.pose(3);
  EXPECT(assert_equal(nRb.expmap(T * W), T3.rotation(), 1e-9));
  EXPECT(assert_equal(Point3(10 + T * 50, 20 + a * T * T / 2, 0),
                      T3.translation(), 1e-9));
}

/* ************************************************************************* */
// The map and vector APIs recover a cubic trajectory from irregular samples.
TEST(ChebyshevScenario, IrregularTimes) {
  const Rot3 rotation = Rot3::Ypr(0.4, 0.2, -0.3);
  const auto state = [&](double t) {
    const double u = t - 2.0;
    return NavState(rotation, Point3{1 + u * u * u, 2 - u, 3 + u * u},
                    Vector3{3 * u * u, -1, 2 * u});
  };
  NavStateSequence states;
  vector<Gal3> samples;
  for (double t : {2.0, 2.3, 4.1, 7.0}) {
    const NavState sample = state(t);
    states.emplace(t, sample);
    samples.emplace_back(rotation, sample.position(), sample.velocity(), t);
  }
  const ChebyshevScenario fromMap(states), fromVector(samples);
  for (const auto* motion : {&fromMap, &fromVector}) {
    EXPECT_DOUBLES_EQUAL(5.0, motion->duration(), 1e-12);
    for (double t : {2.0, 2.3, 3.0, 4.1, 6.8, 7.0}) {
      EXPECT(assert_equal(state(t), motion->navState(t), 1e-10));
      EXPECT(assert_equal(Vector3{6 * (t - 2), 0, 2}, motion->acceleration_n(t),
                          1e-10));
    }
    EXPECT(assert_equal(state(2), motion->navState(1), 1e-10));
    EXPECT(assert_equal(state(7), motion->navState(8), 1e-10));
    EXPECT(assert_equal(Vector3{30, 0, 2}, motion->acceleration_n(8), 1e-10));
  }
}

// Changing rotation axes require the right Jacobian for both body rates.
TEST(ChebyshevScenario, BodyRates) {
  const auto rotation = [](double t) {
    return Rot3::Ry(0.6) *
           Rot3::Expmap(Vector3{0.1 * t, 0.2 * t * t, -0.3 * t});
  };
  vector<Gal3> samples;
  for (double t : {0.0, 0.7, 2.0}) {
    samples.emplace_back(rotation(t), Point3{t, t * t, 0}, Vector3{1, 2 * t, 0},
                         t);
  }
  const ChebyshevScenario motion(samples);
  const auto velocity = [&](double t) { return motion.velocity_n(t); };
  const auto omega = [&](double t) { return motion.omega_b(t); };
  for (double t : {0.25, 1.0, 1.75}) {
    EXPECT(assert_equal(rotation(t), motion.rotation(t), 1e-10));
    EXPECT(assert_equal(numericalDerivative11<Rot3, double>(rotation, t),
                        motion.omega_b(t), 1e-9));
    EXPECT(assert_equal(numericalDerivative11<Vector3, double>(velocity, t),
                        motion.acceleration_n(t), 1e-9));
    EXPECT(assert_equal(numericalDerivative11<Vector3, double>(omega, t),
                        motion.alpha_b(t), 1e-9));
  }
  EXPECT(assert_equal(motion.alpha_b(0), motion.alpha_b(-1)));
  EXPECT(assert_equal(motion.alpha_b(2), motion.alpha_b(3)));
}

// Piecewise-linear angular velocity has one-sided slopes at the knots.
TEST(DiscreteScenario, AngularAcceleration) {
  const std::map<double, Pose3> poses{{0.0, Pose3()}};
  const std::map<double, Vector3> zero{{0.0, Vector3::Zero()}};
  const std::map<double, Vector3> rates{
      {0.0, Vector3::Zero()}, {1.0, Vector3(0, 0, 2)},
      {3.0, Vector3(0, 0, 4)}};
  const DiscreteScenario motion(poses, rates, zero, zero);
  for (double t : {0.0, 0.5}) {
    EXPECT(assert_equal(Vector3(0, 0, 2), motion.alpha_b(t)));
  }
  for (double t : {1.0, 2.0, 3.0}) {
    EXPECT(assert_equal(Vector3(0, 0, 1), motion.alpha_b(t)));
  }
  for (double t : {-1.0, 4.0}) {
    EXPECT(assert_equal(Vector3(0, 0, 0), motion.alpha_b(t)));
  }
  const DiscreteScenario single(poses, zero, zero, zero);
  EXPECT(assert_equal(Vector3(0, 0, 0), single.alpha_b(0)));
}

// Two endpoints suffice for a constant body rate and body acceleration.
TEST(ChebyshevScenario, QuarterTurn) {
  const ConstantTwistScenario turn(Vector3{0, 0, M_PI / 20}, Vector3{9, 0, 0});
  const double start = 1.7e9;
  const ChebyshevScenario motion(NavStateSequence{
      {start, turn.navState(0)}, {start + 10, turn.navState(10)}});
  for (double t : {0.0, 0.25, 4.5, 9.75, 10.0}) {
    EXPECT(assert_equal(turn.navState(t), motion.navState(start + t), 1e-10));
    EXPECT(assert_equal(turn.omega_b(t), motion.omega_b(start + t), 1e-10));
    EXPECT(assert_equal(turn.acceleration_b(t),
                        motion.acceleration_b(start + t), 1e-10));
  }
}

// A high-order curve recovers smooth changes in angular and linear velocity.
TEST(ChebyshevScenario, SmoothTurn) {
  const Vector times = Chebyshev2::Points(129, 0.0, 60.0);
  vector<Gal3> samples;
  for (double t : times) {
    const double yaw = 0.7 * (1 - std::cos(t));
    samples.emplace_back(Rot3::Rz(yaw), Point3{0, 0, std::sin(t)},
                         Vector3{0, 0, std::cos(t)}, t);
  }
  const ChebyshevScenario motion(samples);
  for (double t : {0.0, 11.99, 12.0, 12.01, 30.0, 59.99, 60.0}) {
    EXPECT(assert_equal(Vector3(0, 0, 0.7 * std::sin(t)), motion.omega_b(t),
                        1e-9));
    EXPECT(
        assert_equal(Vector3(0, 0, std::cos(t)), motion.velocity_n(t), 1e-9));
    EXPECT(assert_equal(Vector3(0, 0, -std::sin(t)), motion.acceleration_n(t),
                        1e-9));
  }
}

// Exact high-order nodes near the endpoints must give finite state and rates.
TEST(ChebyshevScenario, ExactNodes) {
  const Vector times = Chebyshev2::Points(601, 0.0, 2.0);
  vector<Gal3> samples;
  for (double t : times) {
    samples.emplace_back(Rot3(), Point3{t, 0, 0}, Vector3{1, 0, 0}, t);
  }
  const ChebyshevScenario motion(samples);
  for (double t : times) {
    EXPECT(assert_equal(Point3(t, 0, 0), motion.pose(t).translation(), 1e-10));
    EXPECT(assert_equal(Vector3(1, 0, 0), motion.velocity_n(t), 1e-10));
    EXPECT(assert_equal(Vector3(0, 0, 0), motion.acceleration_n(t), 1e-10));
    EXPECT(assert_equal(Vector3(0, 0, 0), motion.omega_b(t), 1e-10));
  }
}

// A uniform grid can reproduce all velocities but reverse endpoint acceleration.
TEST(ChebyshevScenario, IllConditionedTimes) {
  const auto state = [](double t) {
    return NavState(Rot3(), Point3{0.5 * t * t, 0, 0}, Vector3{t, 0, 0});
  };
  NavStateSequence uniform;
  for (int i = 0; i < 56; ++i) {
    const double t = i / 64.0;
    uniform.emplace(t, state(t));
  }
  CHECK_EXCEPTION(ChebyshevScenario{uniform}, std::invalid_argument);

  // The same trajectory, sample count and duration work on Chebyshev nodes.
  const double end = uniform.rbegin()->first;
  NavStateSequence clustered;
  for (double t : Chebyshev2::Points(uniform.size(), 0.0, end)) {
    clustered.emplace(t, state(t));
  }
  const ChebyshevScenario motion(clustered);
  for (double t : {0.0, end}) {
    EXPECT(assert_equal(Vector3{1, 0, 0}, motion.acceleration_n(t), 1e-10));
  }
}

// Reject missing, unordered, nonfinite or numerically indistinguishable data.
TEST(ChebyshevScenario, InvalidInputs) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto sample = [](double t) {
    return Gal3(Rot3(), Point3::Zero(), Vector3::Zero(), t);
  };
  CHECK_EXCEPTION(ChebyshevScenario(vector<Gal3>{}), std::invalid_argument);
  CHECK_EXCEPTION(ChebyshevScenario(vector<Gal3>{sample(0)}),
                  std::invalid_argument);
  for (double t : {0.0, -1.0, nan}) {
    CHECK_EXCEPTION(
        ChebyshevScenario(vector<Gal3>{sample(0), sample(t), sample(1)}),
        std::invalid_argument);
  }
  const Gal3 invalid(Rot3(), Point3::Zero(), Vector3{nan, 0, 0}, 1);
  CHECK_EXCEPTION(ChebyshevScenario(vector<Gal3>{sample(0), invalid}),
                  std::invalid_argument);
  CHECK_EXCEPTION(
      ChebyshevScenario(vector<Gal3>{sample(0), sample(1e-20), sample(1)}),
      std::invalid_argument);
  const ChebyshevScenario motion(vector<Gal3>{sample(0), sample(1)});
  CHECK_EXCEPTION(motion.pose(nan), std::invalid_argument);
}

/* ************************************************************************* */
TEST(DiscreteScenario, EndpointsAndClamping) {
  // This test verifies that the scenario correctly returns values at the exact
  // timestamps provided, and clamps to those endpoint values for times
  // outside the defined range.
  auto scenario = CreateSimpleDiscreteScenario();

  // Expected endpoint values
  const Pose3 pose0, pose1(Rot3::Rodrigues(0, 0, 0.2), Point3(2, 2, 0));
  const Vector3 omega0 = Vector3::Zero(), omega1(0, 0, 0.1);
  const Vector3 vel0(1, 0, 0), vel1(1, 2, 0);
  const Vector3 acc0(0, 1, 0), acc1(0, 1, 0);

  // --- Test at start endpoint (t=0) ---
  EXPECT(assert_equal(pose0, scenario.pose(0.0)));
  EXPECT(assert_equal(omega0, scenario.omega_b(0.0)));
  EXPECT(assert_equal(vel0, scenario.velocity_n(0.0)));
  EXPECT(assert_equal(acc0, scenario.acceleration_n(0.0)));

  // --- Test at end endpoint (t=2) ---
  EXPECT(assert_equal(pose1, scenario.pose(2.0)));
  EXPECT(assert_equal(omega1, scenario.omega_b(2.0)));
  EXPECT(assert_equal(vel1, scenario.velocity_n(2.0)));
  EXPECT(assert_equal(acc1, scenario.acceleration_n(2.0)));

  // --- Test clamping (before start) ---
  EXPECT(assert_equal(pose0, scenario.pose(-1.0)));
  EXPECT(assert_equal(omega0, scenario.omega_b(-1.0)));
  EXPECT(assert_equal(vel0, scenario.velocity_n(-1.0)));
  EXPECT(assert_equal(acc0, scenario.acceleration_n(-1.0)));

  // --- Test clamping (after end) ---
  EXPECT(assert_equal(pose1, scenario.pose(3.0)));
  EXPECT(assert_equal(omega1, scenario.omega_b(3.0)));
  EXPECT(assert_equal(vel1, scenario.velocity_n(3.0)));
  EXPECT(assert_equal(acc1, scenario.acceleration_n(3.0)));
}

/* ************************************************************************* */
TEST(DiscreteScenario, Interpolation) {
  // This test verifies the interpolation logic for a time between endpoints.
  auto scenario = CreateSimpleDiscreteScenario();

  // Expected endpoint values to interpolate between
  const Pose3 pose0, pose1(Rot3::Rodrigues(0, 0, 0.2), Point3(2, 2, 0));
  const Vector3 omega0 = Vector3::Zero(), omega1(0, 0, 0.1);
  const Vector3 vel0(1, 0, 0), vel1(1, 2, 0);
  const Vector3 acc0(0, 1, 0), acc1(0, 1, 0);

  // --- Test interpolation at midpoint (t=1.0) ---
  const double t_mid = 1.0;
  // Alpha for interpolation is (1.0 - 0.0) / (2.0 - 0.0) = 0.5
  const double alpha = 0.5;
  const Pose3 expected_pose_mid = interpolate(pose0, pose1, alpha);
  const Vector3 expected_omega_mid = interpolate(omega0, omega1, alpha);
  const Vector3 expected_vel_mid = interpolate(vel0, vel1, alpha);
  const Vector3 expected_acc_mid = interpolate(acc0, acc1, alpha);

  EXPECT(assert_equal(expected_pose_mid, scenario.pose(t_mid), 1e-6));
  EXPECT(assert_equal(expected_omega_mid, scenario.omega_b(t_mid), 1e-9));
  EXPECT(assert_equal(expected_vel_mid, scenario.velocity_n(t_mid), 1e-9));
  EXPECT(assert_equal(expected_acc_mid, scenario.acceleration_n(t_mid), 1e-9));
}

/* ************************************************************************* */
TEST(DiscreteScenario, ConstructorExceptions) {
  // This test verifies that the constructor correctly throws an exception when
  // provided with any empty data map.
  map<double, Pose3> poses;
  poses[0.0] = Pose3();
  map<double, Vector3> omegas;
  omegas[0.0] = Vector3::Zero();
  map<double, Vector3> velocities;
  velocities[0.0] = Vector3::Zero();
  map<double, Vector3> accelerations;
  accelerations[0.0] = Vector3::Zero();

  map<double, Pose3> empty_poses;
  map<double, Vector3> empty_vectors;

  CHECK_EXCEPTION(DiscreteScenario(empty_poses, omegas, velocities, accelerations),
                   std::invalid_argument);
  CHECK_EXCEPTION(DiscreteScenario(poses, empty_vectors, velocities, accelerations),
                   std::invalid_argument);
  CHECK_EXCEPTION(DiscreteScenario(poses, omegas, empty_vectors, accelerations),
                   std::invalid_argument);
  CHECK_EXCEPTION(DiscreteScenario(poses, omegas, velocities, empty_vectors),
                   std::invalid_argument);
}

/* ************************************************************************* */
TEST(DiscreteScenario, FromCSV_Correct) {
  // This test checks the successful creation of a scenario from a valid CSV
  // file, including timestamp normalization and correct interpolation.
  const string csv_filepath = "tmp_scenario_test.csv";
  ofstream csv_file(csv_filepath);
  CHECK(csv_file.is_open());

  // Header and data
  csv_file << "t,p_x,p_y,p_z,q_w,q_x,q_y,q_z,v_x,v_y,v_z,w_x,w_y,w_z,a_x,a_y,a_z\n";
  csv_file << "100.0,0,0,0,1,0,0,0,1,0,0,0,0,0,0,1,0\n"; // t_norm = 0.0
  const Rot3 R1 = Rot3::Rodrigues(0, 0, 0.2);
  const Quaternion q1 = R1.toQuaternion();
  csv_file << "102.0,2,2,0," << q1.w() << "," << q1.x() << "," << q1.y() << "," << q1.z()
           << ",1,2,0,0,0,0.1,0,1,0\n"; // t_norm = 2.0
  csv_file.close();

  // Load the scenario and check values, which should be the same as map-based tests
  auto scenario = DiscreteScenario::FromCSV(csv_filepath);
  
  // Expected endpoint values after normalization
  const Pose3 pose0, pose1(R1, Point3(2, 2, 0));
  const Vector3 vel0(1, 0, 0), vel1(1, 2, 0);

  // Test at endpoints (using normalized timestamps)
  EXPECT(assert_equal(pose0, scenario.pose(0.0), 1e-6));
  EXPECT(assert_equal(vel0, scenario.velocity_n(0.0)));
  EXPECT(assert_equal(pose1, scenario.pose(2.0), 1e-6));
  EXPECT(assert_equal(vel1, scenario.velocity_n(2.0)));
  
  // Test interpolation
  const Pose3 expected_pose_mid = interpolate(pose0, pose1, 0.5);
  EXPECT(assert_equal(expected_pose_mid, scenario.pose(1.0), 1e-6));

  // A blank final note counts as a column before LF and at end of file.
  csv_file.open(csv_filepath, ios::binary | ios::trunc);
  CHECK(csv_file.is_open());
  csv_file << "t,p_x,p_y,p_z,q_w,q_x,q_y,q_z,v_x,v_y,v_z,w_x,w_y,w_z,"
              "a_x,a_y,a_z,note\n"
           << "100,0,0,0,1,0,0,0,1,0,0,0,0,0,0,1,0,\n"
           << "102,2,2,0,1,0,0,0,1,2,0,0,0,0,0,1,3,";
  csv_file.close();
  CHECK(csv_file.good());

  const auto annotated = DiscreteScenario::FromCSV(csv_filepath);
  EXPECT_DOUBLES_EQUAL(2.0, annotated.duration(), 1e-12);
  EXPECT(assert_equal(Point3(2, 2, 0), annotated.pose(2.0).translation()));
  EXPECT(assert_equal(Vector3(0, 1, 3), annotated.acceleration_n(2.0)));

  // Preserve a complete row with a trailing delimiter, including the
  // existing handling of repeated names for ignored columns.
  for (const auto& [columns, fields] :
       {std::pair{"", ","}, std::pair{",note,note", ",x,"}}) {
    csv_file.open(csv_filepath, ios::binary | ios::trunc);
    CHECK(csv_file.is_open());
    csv_file << "t,p_x,p_y,p_z,q_w,q_x,q_y,q_z,v_x,v_y,v_z,w_x,w_y,w_z,"
                "a_x,a_y,a_z" << columns << "\n"
             << "100,0,0,0,1,0,0,0,1,0,0,0,0,0,0,1,3"
             << fields;
    csv_file.close();
    CHECK(csv_file.good());
    const auto complete = DiscreteScenario::FromCSV(csv_filepath);
    EXPECT(assert_equal(Vector3(0, 1, 3), complete.acceleration_n(0.0)));
  }

  // Clean up
  remove(csv_filepath.c_str());
}

/* ************************************************************************* */
TEST(DiscreteScenario, FromCSV_Exceptions) {
  // This test ensures that FromCSV throws runtime_errors for invalid file
  // paths or malformed file content.
  
  // --- Test non-existent file ---
  CHECK_EXCEPTION(DiscreteScenario::FromCSV("non_existent_file.csv"),
                   std::runtime_error);

  // --- Test malformed file (not enough columns) ---
  const string malformed_filepath = "tmp_malformed_test.csv";
  ofstream malformed_file(malformed_filepath);
  CHECK(malformed_file.is_open());
  malformed_file << "timestamp,px,py,pz\n";
  malformed_file << "100.0,0,0,0\n";
  malformed_file.close();

  CHECK_EXCEPTION(DiscreteScenario::FromCSV(malformed_filepath),
                   std::runtime_error);

  // Reject a missing or empty acceleration, a note missing its delimiter,
  // and a short row under repeated note headings.
  for (const auto& [columns, fields] :
       {std::pair{"", ""}, std::pair{"", ","}, std::pair{",note", ",0"},
        std::pair{",note,note", ",0,"}}) {
    malformed_file.open(malformed_filepath, ios::binary | ios::trunc);
    CHECK(malformed_file.is_open());
    malformed_file << "t,p_x,p_y,p_z,q_w,q_x,q_y,q_z,v_x,v_y,v_z,w_x,w_y,w_z,"
                      "a_x,a_y,a_z" << columns << "\n"
                   << "100,0,0,0,1,0,0,0,1,0,0,0,0,0,0,1" << fields;
    malformed_file.close();
    CHECK(malformed_file.good());
    CHECK_EXCEPTION(DiscreteScenario::FromCSV(malformed_filepath),
                    std::runtime_error);
  }

  // Clean up
  remove(malformed_filepath.c_str());
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */
