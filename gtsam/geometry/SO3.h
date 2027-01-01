/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    SO3.h
 * @brief   3*3 matrix representation of SO(3)
 * @author  Frank Dellaert
 * @author  Luca Carlone
 * @author  Duy Nguyen Ta
 * @date    December 2014
 */

#pragma once

#include <gtsam/base/Lie.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/dllexport.h>
#include <gtsam/geometry/Kernel.h>
#include <gtsam/geometry/SOn.h>

#include <optional>
#include <vector>

namespace gtsam {

using SO3 = SO<3>;

// Below are all declarations of SO<3> specializations.
// They are *defined* in SO3.cpp.

template <>
GTSAM_EXPORT
SO3 SO3::AxisAngle(const Vector3& axis, double theta);

template <>
GTSAM_EXPORT
SO3 SO3::ClosestTo(const Matrix3& M);

template <>
GTSAM_EXPORT
SO3 SO3::ChordalMean(const std::vector<SO3>& rotations);

template <>
GTSAM_EXPORT
Matrix3 SO3::Hat(const Vector3& xi);  ///< make skew symmetric matrix

template <>
GTSAM_EXPORT
Vector3 SO3::Vee(const Matrix3& X);  ///< inverse of Hat

/// Adjoint map
template <>
inline Matrix3 SO3::AdjointMap() const{ return matrix_; }

/**
 * Exponential map at identity - create a rotation from canonical coordinates
 * \f$ [R_x,R_y,R_z] \f$ using Rodrigues' formula
 */
template <>
GTSAM_EXPORT
SO3 SO3::Expmap(const Vector3& omega);

template <>
GTSAM_EXPORT
SO3 SO3::Expmap(const Vector3& omega, ChartJacobian H);

/// Derivative of Expmap
template <>
GTSAM_EXPORT
Matrix3 SO3::ExpmapDerivative(const Vector3& omega);

/**
 * Log map at identity - returns the canonical coordinates
 * \f$ [R_x,R_y,R_z] \f$ of this rotation
 */
template <>
GTSAM_EXPORT
Vector3 SO3::Logmap(const SO3& R);

template <>
GTSAM_EXPORT
Vector3 SO3::Logmap(const SO3& R, ChartJacobian H);

/// Derivative of Logmap
template <>
GTSAM_EXPORT
Matrix3 SO3::LogmapDerivative(const Vector3& omega);

// Chart at origin for SO3 is *not* Cayley but actual Expmap/Logmap
template <>
GTSAM_EXPORT
SO3 SO3::ChartAtOrigin::Retract(const Vector3& omega);

template <>
GTSAM_EXPORT
SO3 SO3::ChartAtOrigin::Retract(const Vector3& omega, ChartJacobian H);

template <>
GTSAM_EXPORT
Vector3 SO3::ChartAtOrigin::Local(const SO3& R);

template <>
GTSAM_EXPORT
Vector3 SO3::ChartAtOrigin::Local(const SO3& R, ChartJacobian H);

template <>
GTSAM_EXPORT
Vector9 SO3::vec(OptionalJacobian<9, 3> H) const;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
template <class Archive>
/** Serialization function */
void serialize(Archive& ar, SO3& R, const unsigned int /*version*/) {
  Matrix3& M = R.matrix_;
  ar& boost::serialization::make_nvp("R11", M(0, 0));
  ar& boost::serialization::make_nvp("R12", M(0, 1));
  ar& boost::serialization::make_nvp("R13", M(0, 2));
  ar& boost::serialization::make_nvp("R21", M(1, 0));
  ar& boost::serialization::make_nvp("R22", M(1, 1));
  ar& boost::serialization::make_nvp("R23", M(1, 2));
  ar& boost::serialization::make_nvp("R31", M(2, 0));
  ar& boost::serialization::make_nvp("R32", M(2, 1));
  ar& boost::serialization::make_nvp("R33", M(2, 2));
}
#endif

namespace so3 {

/**
 * Compose general matrix with an SO(3) element.
 * We only provide the 9*9 derivative in the first argument M.
 */
GTSAM_EXPORT Matrix3 compose(const Matrix3& M, const SO3& R,
                OptionalJacobian<9, 9> H = {});

/// (constant) Jacobian of compose wrpt M
GTSAM_EXPORT Matrix99 Dcompose(const SO3& R);

/**
 * Opaque evaluation context at ω: caches Ω, Ω², θ, θ², nearZero,
 * Lazily computes C, D, E, dA, dB, dC, dE on demand.
 * Math is based on Ethan Eade's elegant Lie group document, at
 * https://www.ethaneade.org/lie.pdf, and the Kernel idea in doc/Jacobians.md
 */
struct GTSAM_EXPORT ExpmapFunctor {
  double theta2;  ///< The squared norm of the rotation vector (θ²).
  double theta;   ///< The norm of the rotation vector (θ).
  Matrix3 W;      ///< The skew-symmetric matrix Ω for the rotation vector.
  Matrix3 WW;     ///< The square of the skew-symmetric matrix (Ω²).
  bool nearZero{false};  ///< Flag indicating if theta is near zero.

  // Ethan Eade's constants:
  double A;  // A = sin(theta) / theta
  double B;  // B = (1 - cos(theta)) / theta^2

  /// Constructor with element of Lie algebra so(3)
  explicit ExpmapFunctor(const Vector3& omega);

  /// Constructor with threshold (advanced)
  ExpmapFunctor(double nearZeroThresholdSq, const Vector3& axis);

  /// Constructor with axis-angle
  ExpmapFunctor(const Vector3& axis, double angle);

  /// Rodrigues formula
  inline Matrix3 expmap() const { return I_3x3 + A * W + B * WW; }

protected:
  void init(double nearZeroThresholdSq);
};

/// Functor that implements Exponential map *and* its derivatives
/// Math extends Ethan theme of elegant I + aW + bWW expressions.
/// See https://www.ethaneade.org/lie.pdf expmap (82) and left Jacobian (83).
struct GTSAM_EXPORT DexpFunctor : public ExpmapFunctor {
  Vector3 omega;  ///< The rotation vector.
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Check theta directly if an angular proximity test is needed.
  bool nearPi{false};
#endif

  /// Constructor with element of Lie algebra so(3)
  explicit DexpFunctor(const Vector3& omega);

  /**
   * Construct an evaluator with a custom small-angle cutoff.
   * @param omega Rotation vector in radians.
   * @param nearZeroThresholdSq Nonnegative squared angle in radians squared.
   *        Use the Taylor series when omega.squaredNorm() is at most this value.
   */
  explicit DexpFunctor(const Vector3& omega, double nearZeroThresholdSq);

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /**
   * Construct an evaluator with the legacy nearPi flag.
   * @param omega Rotation vector in radians.
   * @param nearZeroThresholdSq Nonnegative small-angle cutoff in radians squared.
   * @param nearPiThresholdSq Squared cutoff for nearPi only, in radians squared.
   * @deprecated Use DexpFunctor(omega, nearZeroThresholdSq). The near-pi
   *             threshold has no effect on the coefficients.
   */
  explicit DexpFunctor(const Vector3& omega, double nearZeroThresholdSq,
                       double nearPiThresholdSq);
#endif

  // Rodrigues kernel: R_[l/r](ω) = I + A(θ) Ω + B(θ) Ω² (left).
  Kernel Rodrigues() const&;

  // Jacobian kernel J_[l/r](ω) = I +/0 B Ω + C Ω²  (left/right).
  Kernel Jacobian() const&;

  // Specialized kernel for inverse Jacobian, stable even for |ω| > π
  InvJKernel InvJacobian() const&;  // I +/- 1/2 Ω + D Ω²

  // Gamma kernel: Γ_[l/r](ω) = 0.5 I ± C Ω + E Ω² (left/right).
  Kernel Gamma() const&;

  // NOTE(luca): Right Jacobian for Exponential map in SO(3)
  // This maps a perturbation dxi=(w,v) in the tangent space to
  // a perturbation on the manifold Expmap(dexp * xi)
  Matrix3 rightJacobian() const;

  // Compute the left Jacobian for Exponential map in SO(3)
  Matrix3 leftJacobian() const;

  /**
   * Apply the SO(3) left Jacobian to a tangent vector and optionally compute
   * the complete right-trivialized Jacobian of the lifted [omega; v]
   * exponential. This is the shared exponential kernel for both SE(3) and
   * TSO(3), whose translational/algebra component is J_l(omega) * v.
   */
  Vector3 tangentExpmap(const Vector3& v,
                        OptionalJacobian<6, 6> H = {}) const;

  /**
   * Apply the lifted exponential using a rotation matrix already evaluated
   * from this functor's omega. This avoids recomputing Expmap when the caller
   * needs both the group value and the complete tangent Jacobian.
   */
  Vector3 tangentExpmap(const Vector3& v, const Matrix3& rotation,
                        OptionalJacobian<6, 6> H = {}) const;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated: use InvJacobian().right()
  Matrix3 rightJacobianInverse() const;

  /// @deprecated: use InvJacobian().left()
  Matrix3 leftJacobianInverse() const;

  /// @deprecated: use Jacobian().applyRight()
  Vector3 applyRightJacobian(const Vector3& v,
    OptionalJacobian<3, 3> H1 = {}, OptionalJacobian<3, 3> H2 = {}) const;

  /// @deprecated: use InvJacobian().applyRight()
  Vector3 applyRightJacobianInverse(const Vector3& v,
    OptionalJacobian<3, 3> H1 = {}, OptionalJacobian<3, 3> H2 = {}) const;

  /// @deprecated: use Jacobian().applyLeft()
  Vector3 applyLeftJacobian(const Vector3& v,
    OptionalJacobian<3, 3> H1 = {}, OptionalJacobian<3, 3> H2 = {}) const;

  /// @deprecated: use InvJacobian().applyLeft()
  Vector3 applyLeftJacobianInverse(const Vector3& v,
    OptionalJacobian<3, 3> H1 = {}, OptionalJacobian<3, 3> H2 = {}) const;

  /// @deprecated: use rightJacobian()
  inline Matrix3 dexp() const { return rightJacobian(); }

  /// @deprecated: use InvJacobian().right()
  inline Matrix3 invDexp() const { return rightJacobianInverse(); }
#endif

  // access to (lazily evaluated) coefficients
  double C() const;
  double D() const;
  double E() const;

  // access to (lazily evaluated) radial derivatives c'(θ)/θ
  double dA() const;
  double dB() const;
  double dC() const;
  double dE() const;

 protected:
  // Lazy caches stored as std::optional
  mutable std::optional<double> C_, D_, E_;  ///< C, D and E lazily computed.
  mutable std::optional<double> dA_, dB_, dC_, dE_;  ///< lazy c(θ)′/θ
};
}  //  namespace so3

/*
 * Define the traits. internal::MatrixLieGroup provides both Lie group and Testable
 */

template <>
struct traits<SO3> : public internal::MatrixLieGroup<SO3, 3> {};

template <>
struct traits<const SO3> : public internal::MatrixLieGroup<SO3, 3> {};

}  // end namespace gtsam
