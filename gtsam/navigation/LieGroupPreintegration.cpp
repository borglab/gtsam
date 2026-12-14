/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved.
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file LieGroupPreintegration.cpp
 * @brief IMU preintegration using the SE_2(3) group structure of NavState.
 */

#include <gtsam/base/MatrixConstants.h>
#include <gtsam/navigation/LieGroupPreintegration.h>

namespace gtsam {

/* ************************************************************************* */
LieGroupPreintegration::LieGroupPreintegration(
    const std::shared_ptr<Params>& params, const imuBias::ConstantBias& biasHat)
    : ManifoldPreintegration(params, biasHat) {}

/* ************************************************************************* */
void LieGroupPreintegration::updateFactor(const Vector3& bodyAcceleration,
                                          const Vector3& bodyOmega, double dt,
                                          OptionalJacobian<9, 9> F,
                                          OptionalJacobian<9, 3> G1,
                                          OptionalJacobian<9, 3> G2) {
  Matrix39 bodyVelocity_H_state;
  const Vector3 bodyVelocity =
      deltaXij_.bodyVelocity(F ? &bodyVelocity_H_state : nullptr);
  const double halfDtSquared = 0.5 * dt * dt;

  Matrix3 incrementRotation_H_integratedOmega;
  const Rot3 incrementRotation = Rot3::Expmap(
      dt * bodyOmega, G2 ? &incrementRotation_H_integratedOmega : nullptr);
  Matrix93 increment_H_rotation, increment_H_position, increment_H_velocity;
  const NavState incrementState = NavState::Create(
      incrementRotation, dt * bodyVelocity + halfDtSquared * bodyAcceleration,
      dt * bodyAcceleration, G2 ? &increment_H_rotation : nullptr,
      (F || G1) ? &increment_H_position : nullptr,
      G1 ? &increment_H_velocity : nullptr);

  // Applying this increment through the Lie exponential would compute
  //
  //   deltaXij_ * Expmap(Logmap(incrementState)),
  //
  // which is exactly this composition. Its Jacobian with respect to the
  // increment is the identity in right-local coordinates, so direct
  // composition also cancels the corresponding Expmap and Logmap Jacobians.
  deltaXij_ = deltaXij_.compose(incrementState, F);

  if (F) {
    *F += increment_H_position * dt * bodyVelocity_H_state;
  }
  if (G1) {
    *G1 = increment_H_position * halfDtSquared + increment_H_velocity * dt;
  }
  if (G2) {
    *G2 = increment_H_rotation * incrementRotation_H_integratedOmega * dt;
  }
}

/* ************************************************************************* */
Vector9 LieGroupPreintegration::biasCorrectedDelta(
    const imuBias::ConstantBias& bias, OptionalJacobian<9, 6> H) const {
  // Brossard et al., Eq. (67), applies one complete right correction
  //
  //   DeltaX(b) = DeltaX(bHat) Exp(J_b (b - bHat)).
  //
  // The inherited position and velocity Jacobians differentiate physical
  // components. Convert them to the right-local frame before assembling J_b.
  const Matrix3 deltaRotationTranspose = deltaRij().transpose();
  Matrix96 biasJacobian;
  biasJacobian << Z_3x3, delRdelBiasOmega_,
      deltaRotationTranspose * delPdelBiasAcc_,
      deltaRotationTranspose * delPdelBiasOmega_,
      deltaRotationTranspose * delVdelBiasAcc_,
      deltaRotationTranspose * delVdelBiasOmega_;

  const Vector9 correctionTangent = biasJacobian * (bias - biasHat_).vector();
  Matrix9 correction_H_tangent;
  const NavState correction = NavState::Expmap(
      correctionTangent, H ? &correction_H_tangent : nullptr);

  Matrix9 corrected_H_correction;
  const NavState correctedState = deltaXij_.compose(
      correction, {}, H ? &corrected_H_correction : nullptr);

  // predictPIM consumes (Log(deltaR), deltaP, deltaV), irrespective of the
  // optimization chart selected for NavState.
  Matrix9 result_H_corrected;
  const Vector9 result = internal::navStateComponentWiseLocalCoordinates(
      NavState(), correctedState, {}, H ? &result_H_corrected : nullptr);

  if (H) {
    *H = result_H_corrected * corrected_H_correction *
         correction_H_tangent * biasJacobian;
  }
  return result;
}

}  // namespace gtsam
