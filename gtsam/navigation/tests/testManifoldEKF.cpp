/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)
 *
 * See LICENSE for the license information
 * -------------------------------------------------------------------------- */

/**
 * @file testManifoldEKF.cpp
 * @brief Unit test for the ManifoldEKF base class using Unit3.
 * @date April 26, 2025
 * @authors Scott Baker, Matt Kielo, Frank Dellaert
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/navigation/LieGroupEKF.h>
#include <gtsam/navigation/ManifoldEKF.h>

#include <Eigen/Cholesky>
#include <random>

using namespace gtsam;

// Define simple dynamics for Unit3: constant velocity in the tangent space
namespace exampleUnit3 {

// Predicts the next state given current state, tangent velocity, and dt
Unit3 f(const Unit3& p, const Vector2& v, double dt) {
  return p.retract(v * dt);
}

// Define a measurement model: measure the z-component of the Unit3 direction
// H is the Jacobian dh/d(local(p))
double measureZ(const Unit3& p, OptionalJacobian<1, 2> H) {
  if (H) {
    // H = d(p.point3().z()) / d(local(p))
    // Calculate numerically for simplicity in test
    auto h = [](const Unit3& p_) { return p_.point3().z(); };
    *H = numericalDerivative11<double, Unit3, 2>(h, p);
  }
  return p.point3().z();
}

}  // namespace exampleUnit3

// Test fixture for ManifoldEKF with Unit3
struct Unit3EKFTest {
  Unit3 p0;
  Matrix2 P0;
  Vector2 velocity;
  double dt;
  Matrix2 Q;  // Process noise
  Matrix1 R;  // Measurement noise

  Unit3EKFTest()
      : p0(Unit3(Point3(1, 0, 0))),  // Start pointing along X-axis
        P0(I_2x2 * 0.01),
        velocity(Vector2{0.0, M_PI / 4.0}),  // Rotate towards +Z axis
        dt(0.1),
        Q(I_2x2 * 0.001),
        R(I_1x1 * 0.01) {}
};

//==============================================================================
TEST(ManifoldEKF_Unit3, Predict) {
  Unit3EKFTest data;

  // Initialize the EKF
  ManifoldEKF<Unit3> ekf(data.p0, data.P0);

  // --- Prepare inputs for ManifoldEKF::predict ---
  // 1. Compute expected next state
  Unit3 p_next_expected = exampleUnit3::f(data.p0, data.velocity, data.dt);

  // 2. Compute state transition Jacobian F = d(local(p_next)) / d(local(p))
  //    We can compute this numerically using the f function.
  //    GTSAM's numericalDerivative handles derivatives *between* manifolds.
  auto predict_wrapper = [&](const Unit3& p) -> Unit3 {
    return exampleUnit3::f(p, data.velocity, data.dt);
  };
  Matrix2 F = numericalDerivative11<Unit3, Unit3>(predict_wrapper, data.p0);

  // --- Perform EKF prediction ---
  ekf.predict(p_next_expected, F, data.Q);

  // --- Verification ---
  // Check state
  EXPECT(assert_equal(p_next_expected, ekf.state(), 1e-8));

  // Check covariance
  Matrix2 P_expected = F * data.P0 * F.transpose() + data.Q;
  EXPECT(assert_equal(P_expected, ekf.covariance(), 1e-8));

  // Check F manually for a simple case (e.g., zero velocity should give
  // Identity)
  Vector2 zero_velocity = Vector2::Zero();
  auto predict_wrapper_zero = [&](const Unit3& p) -> Unit3 {
    return exampleUnit3::f(p, zero_velocity, data.dt);
  };
  Matrix2 F_zero =
      numericalDerivative11<Unit3, Unit3>(predict_wrapper_zero, data.p0);
  EXPECT(assert_equal<Matrix2>(I_2x2, F_zero, 1e-8));
}

//==============================================================================
// Verifies correction recentering also works without an analytic H2.
TEST(ManifoldEKF_Unit3, Update) {
  Unit3EKFTest data;

  // Use a slightly different starting point and covariance for variety
  Unit3 p_start = Unit3(Point3(0, 1, 0))
                      .retract(Vector2{0.1, 0});  // Perturb pointing along Y
  Matrix2 P_start = I_2x2 * 0.05;
  ManifoldEKF<Unit3> ekf(p_start, P_start);

  // Simulate a measurement (e.g., true value + noise)
  double z_true = exampleUnit3::measureZ(p_start, {});
  double z_observed = z_true + 0.02;  // Add some noise

  // --- Perform EKF update ---
  ekf.update(exampleUnit3::measureZ, z_observed, data.R);

  // --- Verification (Manual Kalman Update Steps) ---
  // 1. Predict measurement and get Jacobian H
  Matrix12 H;  // Note: Jacobian is 1x2 for Unit3
  double z_pred = exampleUnit3::measureZ(p_start, H);

  // 2. Innovation and Covariance
  double y =
      z_pred - z_observed;  // Innovation (using vector subtraction for z)
  Matrix1 S = H * P_start * H.transpose() + data.R;  // 1x1 matrix

  // 3. Kalman Gain K
  Matrix K = P_start * H.transpose() * S.inverse();  // 2x1 matrix

  // 4. State Correction (in tangent space)
  Vector2 delta_xi = -K * y;  // 2x1 vector

  // 5. Expected Updated State and Covariance
  Unit3 p_updated_expected = p_start.retract(delta_xi);
  Matrix2 I_KH = I_2x2 - K * H;
  auto retractCorrection = [&](const Vector2& correction) {
    return p_start.retract(correction);
  };
  const Matrix2 B = numericalDerivative11<Unit3, Vector2>(retractCorrection,
                                                        delta_xi);
  Matrix2 P_updated_expected = B * (I_KH * P_start) * B.transpose();

  // --- Compare EKF result with manual calculation ---
  EXPECT(assert_equal(p_updated_expected, ekf.state(), 1e-8));
  EXPECT(assert_equal(P_updated_expected, ekf.covariance(), 1e-8));
}

//==============================================================================
namespace pose2_manifold_ekf_example {
const Pose2 X0(1.0, -2.0, 0.4);
const Matrix3 P0 = Matrix3{{20, 1, -2}, {1, 30, 4}, {-2, 4, 50}} * 1e-2;
const Vector3 eta = Vector3{15, -5, 30} * 1e-2;
}  // namespace pose2_manifold_ekf_example

//==============================================================================
// Verifies that a fixed motion propagates starting-state uncertainty with H1.
TEST(ManifoldEKF_Pose2, PredictFixedMotionUsesStartingStateJacobian) {
  using namespace pose2_manifold_ekf_example;
  ManifoldEKF<Pose2> ekf(X0, P0);

  Matrix3 B;
  Pose2 expected_state = traits<Pose2>::Retract(X0, eta, &B);
  Matrix3 expected_covariance = B * P0 * B.transpose();

  ekf.predict(expected_state, B, Matrix3::Zero());

  EXPECT(assert_equal(expected_state, ekf.state(), 1e-9));
  EXPECT(assert_equal(expected_covariance, ekf.covariance(), 1e-9));
  EXPECT((P0 - ekf.covariance()).norm() > 1e-12);
}

//==============================================================================
// Compares prediction with uncertain starting poses under a fixed motion.
TEST(ManifoldEKF_Pose2, FixedMotionCovarianceMonteCarlo) {
  Pose2 X0(0.2, -0.4, 0.3);
  Matrix3 P0 = Matrix3{{20, 3, -1}, {3, 25, 2}, {-1, 2, 15}} * 1e-5;
  Vector3 eta{0.3, -0.2, 0.4};
  ManifoldEKF<Pose2> ekf(X0, P0);

  Matrix3 B;
  Pose2 X1 = traits<Pose2>::Retract(X0, eta, &B);
  Matrix3 expected_covariance = B * P0 * B.transpose();

  const int kNumSamples = 20000;
  std::mt19937 rng(42);
  std::normal_distribution<double> normal(0.0, 1.0);
  Eigen::LLT<Matrix3> llt(P0);
  Matrix3 L = llt.matrixL();

  Vector3 mean = Vector3::Zero();
  Matrix3 sample_covariance = Matrix3::Zero();
  for (int i = 0; i < kNumSamples; ++i) {
    Vector3 z{normal(rng), normal(rng), normal(rng)};
    Vector3 delta0 = L * z;
    Pose2 X0_sample = X0.retract(delta0);
    Pose2 X1_sample = traits<Pose2>::Retract(X0_sample, eta);
    Vector3 delta1 = X1.localCoordinates(X1_sample);
    mean += delta1;
    sample_covariance += delta1 * delta1.transpose();
  }
  mean /= static_cast<double>(kNumSamples);
  sample_covariance = sample_covariance / static_cast<double>(kNumSamples - 1);
  sample_covariance -= (static_cast<double>(kNumSamples) /
                        static_cast<double>(kNumSamples - 1)) *
                       (mean * mean.transpose());

  ekf.predict(X1, B, Matrix3::Zero());
  EXPECT(assert_equal(expected_covariance, ekf.covariance(), 1e-9));
  EXPECT((expected_covariance - sample_covariance).norm() /
             expected_covariance.norm() <
         0.03);
}

/* ************************************************************************* */
namespace rotation_measurement_update {

struct Fixture {
  const Rot3 initialState;
  const Matrix3 priorCovariance = Vector3{4e-4, 1e-4, 1.8e-3}.asDiagonal();
  const Matrix13 measurementJacobian{{0.0, 0.0, 1.0}};
  const Matrix1 measurementCovariance{{1.8e-3}};
  const double measurement = 0.4;
  const Vector3 correction{0.0, 0.0, 0.2};
  const Matrix3 posteriorCovariance = Vector3{4e-4, 1e-4, 9e-4}.asDiagonal();
  const Rot3 updatedState = traits<Rot3>::Retract(initialState, correction);

  // Differentiate the remaining old-chart error in the configured new chart.
  Matrix3 recenteredCovariance() const {
    auto recenteredError = [this](const Vector3& error) -> Vector3 {
      return traits<Rot3>::Local(
          updatedState, traits<Rot3>::Retract(initialState, correction + error));
    };
    const Matrix3 B = numericalDerivative11<Vector3, Vector3>(
        recenteredError, Vector3::Zero());
    return B * posteriorCovariance * B.transpose();
  }
};

// Verifies update transports posterior errors through the increment derivative.
TEST(ManifoldEKF_Rot3, UpdateRecentersPosteriorCovariance) {
  const Fixture data;
  ManifoldEKF<Rot3> ekf(data.initialState, data.priorCovariance);
  ekf.update(0.0, data.measurementJacobian, data.measurement,
             data.measurementCovariance);

  EXPECT(assert_equal(data.updatedState, ekf.state(), 1e-12));
  EXPECT(assert_equal(data.recenteredCovariance(), ekf.covariance(), 1e-10));
}

// Verifies the inherited vector bridge also recenters posterior covariance.
TEST(ManifoldEKF_Rot3, InheritedVectorUpdateRecentersPosteriorCovariance) {
  const Fixture data;
  LieGroupEKF<Rot3> ekf(data.initialState, data.priorCovariance);
  ekf.updateWithVector(Vector1{0.0}, data.measurementJacobian,
                       Vector1{data.measurement}, data.measurementCovariance);

  EXPECT(assert_equal(data.updatedState, ekf.state(), 1e-12));
  EXPECT(assert_equal(data.recenteredCovariance(), ekf.covariance(), 1e-10));
}

// Verifies a custom Joseph update followed by reset matches the full update.
TEST(ManifoldEKF_Rot3, ManualUpdateAndResetRecentersPosteriorCovariance) {
  const Fixture data;
  ManifoldEKF<Rot3> ekf(data.initialState, data.priorCovariance);
  const Matrix31 gain =
      ekf.KalmanGain(data.measurementJacobian, data.measurementCovariance);
  ekf.JosephUpdate(gain, data.measurementJacobian, data.measurementCovariance);
  ekf.reset(gain * data.measurement);

  EXPECT(assert_equal(data.updatedState, ekf.state(), 1e-12));
  EXPECT(assert_equal(data.recenteredCovariance(), ekf.covariance(), 1e-10));
}

}  // namespace rotation_measurement_update
/* ************************************************************************* */

namespace starting_state_jacobian_only {
struct State {
  Pose2 pose;
};
}  // namespace starting_state_jacobian_only

namespace gtsam {
// Runtime-sized traits providing H1 but no increment Jacobian H2.
template <>
struct traits<starting_state_jacobian_only::State> {
  static constexpr int dimension = Eigen::Dynamic;
  using ManifoldType = starting_state_jacobian_only::State;
  using TangentVector = Vector;
  using structure_category = manifold_tag;

  static size_t GetDimension(const ManifoldType&) { return 3; }

  static ManifoldType Retract(const ManifoldType& origin, const Vector& v,
                             OptionalJacobian<3, 3> H1 = {}) {
    return {traits<Pose2>::Retract(origin.pose, v, H1)};
  }

  static Vector Local(const ManifoldType& origin, const ManifoldType& other) {
    return traits<Pose2>::Local(origin.pose, other.pose);
  }
};
}  // namespace gtsam

/* ************************************************************************* */
namespace starting_state_jacobian_only {

// Verifies numerical recentering is used instead of H1 when H2 is unavailable.
TEST(ManifoldEKF, UpdateWithoutIncrementJacobian) {
  const rotation_measurement_update::Fixture data;
  const State initial{Pose2(0.2, -0.4, 0.3)};
  ManifoldEKF<State> ekf(initial, data.priorCovariance);
  ekf.update(0.0, data.measurementJacobian, data.measurement,
             data.measurementCovariance);

  EXPECT(assert_equal(initial.pose.retract(data.correction), ekf.state().pose,
                      1e-12));
  Matrix3 B;
  traits<Pose2>::Retract(initial.pose, data.correction, {}, B);
  const Matrix3 expectedCovariance =
      B * data.posteriorCovariance * B.transpose();
  EXPECT(assert_equal(expectedCovariance, ekf.covariance(), 1e-10));
}

}  // namespace starting_state_jacobian_only
/* ************************************************************************* */

//==============================================================================
// Define simple dynamics and measurement for a 2x2 Matrix state
namespace manifold_ekf_example {

// Predicts the next state given current state (Matrix), tangent "velocity"
// (Vector), and dt.
Matrix f(const Matrix& p, const Vector& vTangent, double dt) {
  return traits<Matrix>::Retract(p, vTangent * dt);  // +
}

// Define a measurement model: measure the trace of the Matrix (assumed 2x2
// here)
double h(const Matrix& p, OptionalJacobian<-1, -1> H = {}) {
  // Specialized for a 2x2 matrix!
  if (p.rows() != 2 || p.cols() != 2) {
    throw std::invalid_argument("Matrix must be 2x2.");
  }
  if (H) {
    H->resize(1, p.size());
    *H << 1.0, 0.0, 0.0,
        1.0;  // d(trace)/dp00, d(trace)/dp01, d(trace)/dp10, d(trace)/dp11
  }
  return p(0, 0) + p(1, 1);  // Trace of the matrix
}

}  // namespace manifold_ekf_example

//==============================================================================
TEST(ManifoldEKF_DynamicMatrix, CombinedPredictAndUpdate) {
  Matrix pInitial{{1.0, 2.0}, {3.0, 4.0}};
  Matrix pInitialCovariance = I_4x4 * 0.01;  // Covariance for 2x2 matrix (4x4)
  Vector vTangent{{0.5, 0.1, -0.1, -0.5}};   // [dp00, dp10, dp01, dp11]/sec
  double deltaTime = 0.1;
  Matrix processNoiseCovariance =
      I_4x4 * 0.001;  // Process noise covariance (4x4)
  Matrix measurementNoiseCovariance =
      Matrix::Identity(1, 1) * 0.005;  // Measurement noise covariance (1x1)

  ManifoldEKF<Matrix> ekf(pInitial, pInitialCovariance);
  // For a 2x2 Matrix, tangent space dimension is 2*2=4.
  EXPECT_LONGS_EQUAL(4, ekf.state().size());
  EXPECT_LONGS_EQUAL(pInitial.rows() * pInitial.cols(), ekf.state().size());

  // Predict Step
  Matrix pPredictedMean =
      manifold_ekf_example::f(pInitial, vTangent, deltaTime);

  // For this linear prediction model (pNext = pCurrent + V*dt in tangent
  // space), Derivative w.r.t deltaXi is Identity.
  Matrix fJacobian = I_4x4;

  ekf.predict(pPredictedMean, fJacobian, processNoiseCovariance);

  EXPECT(assert_equal(pPredictedMean, ekf.state(), 1e-9));
  Matrix pPredictedCovarianceExpected =
      fJacobian * pInitialCovariance * fJacobian.transpose() +
      processNoiseCovariance;
  EXPECT(assert_equal(pPredictedCovarianceExpected, ekf.covariance(), 1e-9));

  // Update Step
  Matrix pCurrentForUpdate = ekf.state();
  Matrix pCurrentCovarianceForUpdate = ekf.covariance();

  // True trace of pCurrentForUpdate (which is pPredictedMean)
  double zTrue = manifold_ekf_example::h(pCurrentForUpdate);
  EXPECT_DOUBLES_EQUAL(5.0, zTrue, 1e-9);
  double zObserved = zTrue - 0.03;

  ekf.update(manifold_ekf_example::h, zObserved, measurementNoiseCovariance);

  // Manual Kalman Update Steps for Verification
  Matrix hJacobian(
      1, 4);  // Measurement Jacobian H (1x4 for 2x2 matrix, trace measurement)
  double zPredictionManual =
      manifold_ekf_example::h(pCurrentForUpdate, hJacobian);
  Matrix hJacobianExpected{{1.0, 0.0, 0.0, 1.0}};
  EXPECT(assert_equal(hJacobianExpected, hJacobian, 1e-9));

  // Innovation: y = zObserved - zPredictionManual (since measurement is double)
  double yInnovation = zObserved - zPredictionManual;
  Matrix innovationCovariance =
      hJacobian * pCurrentCovarianceForUpdate * hJacobian.transpose() +
      measurementNoiseCovariance;

  Matrix kalmanGain = pCurrentCovarianceForUpdate * hJacobian.transpose() *
                      innovationCovariance.inverse();  // K is 4x1

  // State Correction (in tangent space of Matrix)
  Vector deltaXiTangent = kalmanGain * yInnovation;  // deltaXi is 4x1 Vector

  Matrix pUpdatedManualExpected =
      traits<Matrix>::Retract(pCurrentForUpdate, deltaXiTangent);
  Matrix pUpdatedCovarianceManualExpected =
      (I_4x4 - kalmanGain * hJacobian) * pCurrentCovarianceForUpdate;

  EXPECT(assert_equal(pUpdatedManualExpected, ekf.state(), 1e-9));
  EXPECT(
      assert_equal(pUpdatedCovarianceManualExpected, ekf.covariance(), 1e-9));
}

// Test the non-templated wrapper bridge updateWithVector delegates to
// update<Vector>
//==============================================================================
TEST(ManifoldEKF_DynamicMatrix, UpdateWithVectorBridge) {
  // State is a 2x2 Matrix manifold (dim=4)
  Matrix X0{{1.0, 2.0}, {3.0, 4.0}};
  Matrix P0 = I_4x4 * 0.02;
  ManifoldEKF<Matrix> ekf(X0, P0);

  // Simple linear measurement: z = H * vec(X) with m=2
  // Define H to pick [p00 + p11, p01 - p10]
  Matrix H{{1.0, 0.0, 0.0, 1.0}, {0.0, -1.0, 1.0, 0.0}};

  // prediction = h(X) at current state
  Vector prediction{{X0(0, 0) + X0(1, 1), X0(0, 1) - X0(1, 0)}};

  // Observed z = prediction + noise
  Vector z{{0.1, -0.05}};
  Matrix R = Matrix::Identity(2, 2) * 0.01;

  // Run the bridge update
  ekf.updateWithVector(prediction, H, z, R);

  // Manual update to compare
  Vector innovation = z - prediction;           // size 2
  Matrix S = H * P0 * H.transpose() + R;        // 2x2
  Matrix K = P0 * H.transpose() * S.inverse();  // 4x2
  Vector delta = K * innovation;                // 4x1
  Matrix X_expected = traits<Matrix>::Retract(X0, delta);
  Matrix P_expected = (I_4x4 - K * H) * P0 * (I_4x4 - K * H).transpose() +
                      K * R * K.transpose();

  EXPECT(assert_equal(X_expected, ekf.state(), 1e-9));
  EXPECT(assert_equal(P_expected, ekf.covariance(), 1e-9));
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
