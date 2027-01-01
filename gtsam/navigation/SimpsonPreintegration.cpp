/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// SimpsonPreintegration.cpp
// Galilean Simpson integration and sample noise propagation.
// Author: Scott Baker

#include <gtsam/navigation/SimpsonPreintegration.h>

#include <cmath>
#include <stdexcept>
#include <tuple>

namespace gtsam {
namespace {

using Matrix106 = GalileanPreintegration::Matrix106;

// The Gal(3) algebra uses (omega, acceleration, position rate, time rate).
// Measurement derivatives use GTSAM's (accelerometer, gyroscope) ordering.
struct Sample {
  Vector10 rate = Vector10::Zero();
  Matrix106 derivative = Matrix106::Zero();
};

Sample bodySample(const GalileanPreintegration& pim, const Vector3& measuredAcc,
                  const Vector3& measuredOmega) {
  Vector3 acc = pim.biasHat().correctAccelerometer(measuredAcc);
  Vector3 omega = pim.biasHat().correctGyroscope(measuredOmega);
  Matrix3 accAcc = Matrix3::Identity(), accOmega = Matrix3::Zero();
  Matrix3 omegaOmega = Matrix3::Identity();
  if (pim.p().body_P_sensor) {
    std::tie(acc, omega) = pim.correctMeasurementsBySensorPose(
        acc, omega, accAcc, accOmega, omegaOmega);
  }
  Sample sample;
  sample.rate.head<3>() = omega;
  sample.rate.segment<3>(3) = acc;
  sample.rate(9) = 1.0;
  sample.derivative.block<3, 3>(0, 3) = omegaOmega;
  sample.derivative.block<3, 3>(3, 0) = accAcc;
  sample.derivative.block<3, 3>(3, 3) = accOmega;
  return sample;
}

// Simpson's rule with the midpoint interpolated from four consecutive
// samples. One-sided quadratics supply the first and last midpoints.
// Interior samples have equal total weight, avoiding an odd/even imbalance.
Vector4 weights(Eigen::Index i, Eigen::Index count) {
  if (i == 0) return Vector4{0, 5, 8, -1} / 12.0;
  if (i == count - 2) return Vector4{-1, 8, 5, 0} / 12.0;
  return Vector4{-1, 13, 13, -1} / 24.0;
}

}  // namespace

SimpsonPreintegration::SimpsonPreintegration(
    const std::shared_ptr<PreintegrationParams>& params,
    ConstMatrixView measuredAccs, ConstMatrixView measuredOmegas,
    double samplePeriod, const imuBias::ConstantBias& biasHat)
    : PreintegratedImuMeasurementsG(params, biasHat) {
  const Eigen::Index count = measuredAccs.cols();
  if (!params || measuredAccs.rows() != 3 || measuredOmegas.rows() != 3 ||
      measuredOmegas.cols() != count || count < 3 ||
      !measuredAccs.allFinite() || !measuredOmegas.allFinite() ||
      !std::isfinite(samplePeriod) || samplePeriod <= 0.0) {
    throw std::invalid_argument(
        "Simpson integration requires parameters, finite 3 x N samples "
        "(N >= 3) and a positive finite sample period");
  }

  Matrix6 noise = Matrix6::Zero();
  noise.topLeftCorner<3, 3>() = params->accelerometerCovariance / samplePeriod;
  noise.bottomRightCorner<3, 3>() = params->gyroscopeCovariance / samplePeriod;
  Matrix10 covariance = Matrix10::Zero();
  const auto accumulate = [&](const Matrix106& derivative) {
    biasJacobian_ -= derivative;
    covariance.noalias() += derivative * noise * derivative.transpose();
  };

  // Traverse backwards. Each derivative is transported directly to the
  // final right-local chart. Keep the three overlapping sample derivatives
  // until their last contribution, then add the noise of that sample once.
  const auto sample = [&](Eigen::Index index) {
    return bodySample(*this, measuredAccs.col(index),
                      measuredOmegas.col(index));
  };
  const double h = samplePeriod;
  Matrix106 nextJacobian = Matrix106::Zero(), rightJacobian = Matrix106::Zero(),
            leftJacobian = Matrix106::Zero();
  Sample next, right = sample(count - 1), left = sample(count - 2);
  for (Eigen::Index i = count - 2; i >= 0; --i) {
    const Sample previous = i > 0 ? sample(i - 1) : Sample{};
    const Vector4 w = weights(i, count);
    // The leading Magnus term couples changing angular rates and forces.
    // Including the unit time rate also corrects the position integral.
    const Matrix10 leftAd = Gal3::adjointMap(left.rate);
    const Vector10 tangent = h * (w(0) * previous.rate + w(1) * left.rate +
                                  w(2) * right.rate + w(3) * next.rate) +
                             (h * h / 12.0) * leftAd * right.rate;
    Matrix10 expJacobian;
    const Gal3 increment = Gal3::Expmap(tangent, expJacobian);
    const Matrix10 transport = preintMatrix_.inverse().AdjointMap();
    const Matrix10 map = h * transport * expJacobian;
    if (i + 2 < count) {
      accumulate(nextJacobian + w(3) * map * next.derivative);
    }
    nextJacobian =
        rightJacobian + map * (w(2) * right.derivative +
                               (h / 12.0) * leftAd * right.derivative);
    rightJacobian =
        leftJacobian +
        map * (w(1) * left.derivative -
               (h / 12.0) * Gal3::adjointMap(right.rate) * left.derivative);
    leftJacobian = w(0) * map * previous.derivative;
    const auto position = transport.middleCols<3>(6);
    covariance.noalias() +=
        h * position * params->integrationCovariance * position.transpose();
    preintMatrix_ = increment.compose(preintMatrix_);
    next = right;
    right = left;
    left = previous;
  }
  accumulate(nextJacobian);
  accumulate(rightJacobian);
  deltaTij_ = preintMatrix_.time();
  preintMeasCov_ = internal::navStateBlocks(covariance);
}

PreintegratedAhrsMeasurements SimpsonPreintegration::ahrs() const {
  return PreintegratedAhrsMeasurements(
      params(), biasHat().gyroscope(), deltaTij(), deltaRij(),
      biasJacobian_.block<3, 3>(0, 3), preintMeasCov_.topLeftCorner<3, 3>());
}

}  // namespace gtsam
