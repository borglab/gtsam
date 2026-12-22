/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    ScenarioRunner.h
 * @brief   Simple class to test navigation scenarios
 * @author  Frank Dellaert
 */

#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/timing.h>
#include <gtsam/navigation/ScenarioRunner.h>

#include <cmath>

using namespace std;

namespace gtsam {

Vector3 ScenarioRunner::actualAngularVelocity(double t) const {
  Vector3 omega_b = scenario_.omega_b(t);
  const auto& earthRate = p_->omegaCoriolis;
  if (earthRate && !earthRate->isZero(0.0)) {
    omega_b += scenario_.rotation(t).unrotate(*earthRate);
  }
  if (!p_->body_P_sensor) return omega_b;
  return p_->body_P_sensor->rotation().unrotate(omega_b);
}

Vector3 ScenarioRunner::actualSpecificForce(double t) const {
  const Pose3 pose = scenario_.pose(t);
  const Rot3 rotation = pose.rotation();
  Vector3 specificForce_n = scenario_.acceleration_n(t) - gravity_n();
  const auto& earthRate = p_->omegaCoriolis;
  const bool rotating = earthRate && !earthRate->isZero(0.0);
  if (rotating) {
    // Transform the navigation-frame acceleration to inertial acceleration.
    specificForce_n += 2 * earthRate->cross(scenario_.velocity_n(t)) +
                      earthRate->cross(earthRate->cross(pose.translation()));
  }
  Vector3 specificForce_b = rotation.unrotate(specificForce_n);

  if (!p_->body_P_sensor) return specificForce_b;

  const Pose3& body_P_sensor = *p_->body_P_sensor;
  const Point3 r = body_P_sensor.translation();
  if (!r.isZero(0.0)) {
    Vector3 omega_b = scenario_.omega_b(t);
    Vector3 alpha_b = scenario_.alpha_b(t);
    if (rotating) {
      const Vector3 earthRate_b = rotation.unrotate(*earthRate);
      // Earth rate is constant in navigation coordinates, but changes
      // in body coordinates as the body rotates relative to navigation.
      alpha_b -= omega_b.cross(earthRate_b);
      omega_b += earthRate_b;
    }
    specificForce_b += alpha_b.cross(r) + omega_b.cross(omega_b.cross(r));
  }
  return body_P_sensor.rotation().unrotate(specificForce_b);
}

Vector3 ScenarioRunner::measuredAngularVelocity(double t) const {
  return actualAngularVelocity(t) + estimatedBias_.gyroscope() +
         gyroSampler_.sample() / sqrt_dt_;
}

Vector3 ScenarioRunner::measuredSpecificForce(double t) const {
  return actualSpecificForce(t) + estimatedBias_.accelerometer() +
         accSampler_.sample() / sqrt_dt_;
}

PreintegratedImuMeasurements ScenarioRunner::integrate(
    double T, const Bias& estimatedBias, bool corrupted) const {
  gttic_(integrate);
  PreintegratedImuMeasurements pim(p_, estimatedBias);

  const double dt = imuSampleTime();
  const size_t nrSteps = T / dt;
  double t = 0;
  for (size_t k = 0; k < nrSteps; k++, t += dt) {
    Vector3 measuredOmega =
        corrupted ? measuredAngularVelocity(t) : actualAngularVelocity(t);
    Vector3 measuredAcc =
        corrupted ? measuredSpecificForce(t) : actualSpecificForce(t);
    pim.integrateMeasurement(measuredAcc, measuredOmega, dt);
  }

  return pim;
}

NavState ScenarioRunner::predict(const PreintegratedImuMeasurements& pim,
                                 const Bias& estimatedBias) const {
  const NavState state_i(scenario_.pose(0), scenario_.velocity_n(0));
  return pim.predict(state_i, estimatedBias);
}

Matrix9 ScenarioRunner::estimateCovariance(double T, size_t N,
                                           const Bias& estimatedBias) const {
  gttic_(estimateCovariance);

  // Get predict prediction from ground truth measurements
  NavState prediction = predict(integrate(T));

  // Sample !
  Matrix samples(9, N);
  Vector9 sum = Vector9::Zero();
  for (size_t i = 0; i < N; i++) {
    auto pim = integrate(T, estimatedBias, true);
    NavState sampled = predict(pim);
    Vector9 xi = sampled.localCoordinates(prediction);
    samples.col(i) = xi;
    sum += xi;
  }

  // Compute MC covariance
  Vector9 sampleMean = sum / N;
  Matrix9 Q;
  Q.setZero();
  for (size_t i = 0; i < N; i++) {
    Vector9 xi = samples.col(i) - sampleMean;
    Q += xi * xi.transpose();
  }

  return Q / (N - 1);
}

Matrix6 ScenarioRunner::estimateNoiseCovariance(size_t N) const {
  Matrix samples(6, N);
  Vector6 sum = Vector6::Zero();
  for (size_t i = 0; i < N; i++) {
    samples.col(i) << accSampler_.sample() / sqrt_dt_,
        gyroSampler_.sample() / sqrt_dt_;
    sum += samples.col(i);
  }

  // Compute MC covariance
  Vector6 sampleMean = sum / N;
  Matrix6 Q;
  Q.setZero();
  for (size_t i = 0; i < N; i++) {
    Vector6 xi = samples.col(i) - sampleMean;
    Q += xi * xi.transpose();
  }

  return Q / (N - 1);
}

PreintegratedCombinedMeasurements CombinedScenarioRunner::integrate(
    double T, const Bias& estimatedBias, bool corrupted) const {
  gttic_(integrate);
  PreintegratedCombinedMeasurements pim(p_, estimatedBias, preintMeasCov_);

  const double dt = imuSampleTime();
  const size_t nrSteps = T / dt;
  double t = 0;
  for (size_t k = 0; k < nrSteps; k++, t += dt) {
    Vector3 measuredOmega =
        corrupted ? measuredAngularVelocity(t) : actualAngularVelocity(t);
    Vector3 measuredAcc =
        corrupted ? measuredSpecificForce(t) : actualSpecificForce(t);
    pim.integrateMeasurement(measuredAcc, measuredOmega, dt);
  }

  return pim;
}

NavState CombinedScenarioRunner::predict(
    const PreintegratedCombinedMeasurements& pim,
    const Bias& estimatedBias) const {
  const NavState state_i(scenario().pose(0), scenario().velocity_n(0));
  return pim.predict(state_i, estimatedBias);
}

Eigen::Matrix<double, 15, 15> CombinedScenarioRunner::estimateCovariance(
    double T, size_t N, const Bias& estimatedBias) const {
  gttic_(estimateCovariance);

  // Get predict prediction from ground truth measurements
  NavState prediction = predict(integrate(T));

  // Sample !
  Matrix samples(15, N);
  Vector15 sum = Vector15::Zero();
  for (size_t i = 0; i < N; i++) {
    auto pim = integrate(T, estimatedBias, true);
    NavState sampled = predict(pim);
    Vector15 xi = Vector15::Zero();
    xi << sampled.localCoordinates(prediction),
        (estimatedBias_.vector() - estimatedBias.vector());
    samples.col(i) = xi;
    sum += xi;
  }

  // Compute MC covariance
  Vector15 sampleMean = sum / N;
  Eigen::Matrix<double, 15, 15> Q;
  Q.setZero();
  for (size_t i = 0; i < N; i++) {
    Vector15 xi = samples.col(i) - sampleMean;
    Q += xi * xi.transpose();
  }

  return Q / (N - 1);
}

PreintegratedAhrsMeasurements AhrsScenarioRunner::integrate(
    double T, const Bias& estimatedBias, bool corrupted) const {
  PreintegratedAhrsMeasurements pim(p_, estimatedBias.gyroscope());
  double t = 0.0;
  while (t < T) {
    Vector3 omega =
        corrupted ? measuredAngularVelocity(t) : actualAngularVelocity(t);
    pim.integrateMeasurement(omega, imuSampleTime_);
    t += imuSampleTime_;
  }
  return pim;
}

Rot3 AhrsScenarioRunner::predict(const PreintegratedAhrsMeasurements& pim,
                                 const Bias& estimatedBias) const {
  const Rot3 rot_i(scenario_.pose(0).rotation());
  return pim.predict(rot_i, estimatedBias.gyroscope());
}

Matrix3 AhrsScenarioRunner::estimateCovariance(
    double T, size_t N, const Bias& estimatedBias) const {
  Rot3 prediction = predict(integrate(T));
  Matrix samples(3, N);
  Vector3 sum = Vector3::Zero();
  for (size_t i = 0; i < N; i++) {
    auto pim = integrate(T, estimatedBias, true);
    Rot3 sampled = predict(pim);
    Vector3 xi = sampled.localCoordinates(prediction);
    samples.col(i) = xi;
    sum += xi;
  }
  Vector3 sampleMean = sum / N;
  Matrix3 Q = Matrix3::Zero();
  for (size_t i = 0; i < N; i++) {
    Vector3 xi = samples.col(i) - sampleMean;
    Q += xi * xi.transpose();
  }
  return Q / (N - 1);
}

}  // namespace gtsam
