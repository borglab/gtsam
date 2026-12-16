/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   GnssCommon.h
 *  @brief  Receiver coordinates and shared data for GNSS observations.
 *
 *  Receiver models map graph variables to ECEF antenna positions or
 *  velocities and project observation derivatives back to those variables
 *  in key order. GnssModels.h supplies the satellite predictions.
 *  @date   April 14, 2026
 **/
#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/OptionalJacobian.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/std_optional_serialization.h>
#include <gtsam/dllexport.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/GnssBatchNoise.h>
#include <gtsam/navigation/GnssModels.h>

#include <optional>
#include <tuple>

namespace gtsam {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated Use gnss::Observation with a Pseudorange or CarrierPhase model.
struct GnssMeasurementBase {
  /// Measurement in meters (pseudorange, or carrier phase * wavelength).
  double measurement_;
  /// Satellite position in WGS84 ECEF meters.
  Point3 satPos_;
  /// Satellite clock bias in seconds.
  double satClkBias_;
};
#endif

namespace gnss {

// Expand one optional derivative per typed graph variable.
template <class>
using Jacobian = Matrix*;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated Use geometricRange(sat, rcv, H_rcv, &e) or omit unused outputs.
inline double geodist(const Point3& sat, const Point3& rcv, Point3& e,
                      OptionalJacobian<1, 3> H_rcv = {}) {
  return geometricRange(sat, rcv, H_rcv, &e);
}

/// @deprecated Use reference and target observations of gnss::SingleDifference.
struct GTSAM_EXPORT DoubleDifferenceData {
  double rovRef = 0;      ///< Rover observation for ref satellite [m].
  double baseRef = 0;     ///< Base  observation for ref satellite [m].
  double rovTarget = 0;   ///< Rover observation for target satellite [m].
  double baseTarget = 0;  ///< Base  observation for target satellite [m].
  Point3 satRefRov{0, 0, 0};      ///< Ref satellite ECEF at rover time [m].
  Point3 satTargetRov{0, 0, 0};   ///< Target satellite ECEF at rover time [m].
  Point3 satRefBase{0, 0, 0};     ///< Ref satellite ECEF at base time [m].
  Point3 satTargetBase{0, 0, 0};  ///< Target satellite ECEF at base time [m].
  Point3 basePos{0, 0, 0};        ///< Base station ECEF position [m].

  /// Observed DD: (rovRef - baseRef) - (rovTarget - baseTarget) [m].
  double observed() const {
    return (rovRef - baseRef) - (rovTarget - baseTarget);
  }

  /**
   * The geometric double difference uses geometricRange() for both receivers.
   * Subtract the target's rover-minus-base range from the reference's.
   * Base-side ranges have no derivative because basePos is fixed.
   *
   * @param[in]  rcv    Rover (or antenna) ECEF position [m].
   * @param[out] H_rcv  Optional 1x3 Jacobian of the model w.r.t. rcv.
   * @return     Geometric DD model range [m].
   */
  double model(const Point3& rcv, OptionalJacobian<1, 3> H_rcv = {}) const;

  bool equals(const DoubleDifferenceData& other, double tol) const;
};
#endif

/// Body-frame antenna offset and optional navigation-to-ECEF transform.
struct GTSAM_EXPORT LeverArm {
  Point3 b{0, 0, 0};                  ///< Lever arm in body frame [m].
  std::optional<Pose3> ecef_T_nav;    ///< Optional ECEF-from-nav transform.

  LeverArm() = default;
  explicit LeverArm(const Point3& leverArm) : b(leverArm) {}
  LeverArm(const Point3& leverArm, const Pose3& nav)
      : b(leverArm), ecef_T_nav(nav) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use PoseReceiver with an optional 3-by-6 Jacobian.
  struct PoseFrame {
    Matrix3 ecef_R_body;  ///< Rotation of the body in ECEF.
    Matrix66 H_compose;   ///< d(ecef_T_body)/d(pose) (only used if has_nav).
    bool has_nav = false;
  };

  /// @deprecated Use PoseReceiver{arm}(pose, H) for the position and Jacobian.
  Point3 antennaPosition(const Pose3& pose,
                         PoseFrame* frame = nullptr) const;

  /// @deprecated Multiply the antenna gradient by the PoseReceiver Jacobian.
  Matrix16 antennaPoseJacobian(const Matrix13& H_antenna,
                               const PoseFrame& frame) const;
#endif

  /// Print the body-frame offset and optional ECEF frame transformation.
  void print() const;

  /// Compare the offset and frame transformation.
  bool equals(const LeverArm& other, double tol) const;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_NVP(b);
    ar& BOOST_SERIALIZATION_NVP(ecef_T_nav);
  }
#endif
};

/**
 * Receiver model for a graph that estimates the antenna position directly.
 *
 * The first key holds a Point3 in Earth-centered, Earth-fixed (ECEF)
 * coordinates, in meters. The derivative is the identity, so the range
 * derivative with respect to the antenna is already the derivative with
 * respect to this key. Use PoseReceiver for a body pose and antenna offset.
 */
struct PointReceiver {
  using State = Point3;
  using States = std::tuple<State>;
  using Frame = Matrix3;

  /// The antenna and the graph variable have the same coordinates.
  template <class Emit>
  static void project(const Matrix13& gradient, const Frame&, Emit emit) {
    emit(gradient);
  }

  /// Return the antenna position and optional identity derivative.
  Point3 operator()(const Point3& point, OptionalJacobian<3, 3> H) const {
    if (H) *H = Matrix3::Identity();
    return point;
  }
};

/**
 * Receiver model for an antenna rigidly attached to a body with a Pose3 key.
 *
 * The lever arm @f$b@f$ is the vector in meters from the body origin to the
 * antenna, expressed in body coordinates. The optimized pose @f$T_{NB}@f$
 * maps this point into the navigation frame. The fixed transform
 * `ecef_T_nav` (@f$T_{EN}@f$) then maps it into ECEF, giving
 * @f[
 *   p_E = T_{EN}\bigl(T_{NB}(b)\bigr).
 * @f]
 * Without `ecef_T_nav`, the pose maps body coordinates directly to ECEF.
 *
 * The 3-by-6 derivative maps pose increments to antenna displacement in ECEF.
 */
struct PoseReceiver {
  using State = Pose3;
  using States = std::tuple<State>;
  using Frame = Matrix36;
  LeverArm arm;

  /// Print the fixed receiver geometry.
  void print() const { arm.print(); }

  /// Compare the fixed receiver geometry.
  bool equals(const PoseReceiver& other, double tol) const {
    return arm.equals(other.arm, tol);
  }

  /// Map a row at the antenna to the six pose tangent coordinates.
  template <class Emit>
  static void project(const Matrix13& gradient, const Frame& frame, Emit emit) {
    emit(gradient * frame);
  }

  /// Return the antenna position and optional pose derivative.
  Point3 operator()(const Pose3& pose, OptionalJacobian<3, 6> H) const {
    const Point3 antenna = pose.transformFrom(arm.b, H);
    if (!arm.ecef_T_nav) return antenna;
    if (H) *H = arm.ecef_T_nav->rotation().matrix() * (*H);
    return arm.ecef_T_nav->transformFrom(antenna);
  }
};

/**
 * Velocity of an antenna attached to a rotating body.
 *
 * The pose and linear velocity are expressed in the same frame. The body
 * angular velocity and lever arm are fixed for the epoch. Only the rotation
 * of the optional navigation-to-ECEF transform acts on velocities.
 */
struct PoseVelocityReceiver {
  using States = std::tuple<Pose3, Vector3>;

  /// Only the rotation derivative varies with the state.
  using Frame = Matrix3;

  LeverArm arm;
  Vector3 leverVelocity = Vector3::Zero();

  PoseVelocityReceiver() = default;

  /// Cache the body-frame contribution from angular velocity.
  PoseVelocityReceiver(const LeverArm& arm, const Vector3& angularVelocity)
      : arm(arm), leverVelocity(angularVelocity.cross(arm.b)) {}

  /// Print the receiver geometry and body-frame lever velocity.
  void print() const {
    arm.print();
    gtsam::print(Vector(leverVelocity), "lever velocity omega x b (m/s): ");
  }

  /// Compare the pose mapping and the rotational velocity contribution.
  bool equals(const PoseVelocityReceiver& other, double tol) const {
    return arm.equals(other.arm, tol) &&
           traits<Vector3>::Equals(leverVelocity, other.leverVelocity, tol);
  }

  /// Express the fixed ECEF gradient in the velocity key's frame once.
  Vector3 velocityGradient(const Vector3& gradient) const {
    if (arm.ecef_T_nav) return arm.ecef_T_nav->rotation().unrotate(gradient);
    return gradient;
  }

  /// Compute antenna velocity in the same frame as the prepared gradients.
  Vector3 operator()(const Pose3& pose, const Vector3& velocity,
                     Frame* frame) const {
    return velocity + pose.rotation().rotate(leverVelocity, frame);
  }

  /// Emit the pose and velocity Jacobian rows in graph key order.
  template <class Emit>
  void project(const Matrix13& gradient, const Frame& frame, Emit emit) const {
    Matrix16 pose;
    pose.head<3>() = gradient * frame;
    pose.tail<3>().setZero();
    emit(pose);
    emit(gradient);
  }
};

/// A velocity key directly stores a three-vector in ECEF, like a point key.
struct VelocityReceiver : PointReceiver {
  /// Direct velocity keys already use ECEF.
  static Vector3 velocityGradient(const Vector3& gradient) { return gradient; }
};

}  // namespace gnss
}  // namespace gtsam
