/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   GnssCommon.h
 *  @brief  Geometry and receiver coordinates for GNSS observations.
 *
 *  SatelliteRange predicts a corrected range. Receiver models map graph
 *  variables to ECEF antenna positions or velocities, then project each
 *  observation derivative back to those variables in key order. The
 *  observation equations and factor templates live in separate headers.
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

#include <cmath>
#include <limits>
#include <optional>
#include <tuple>

namespace gtsam {

/**
 * Flat observation storage exposed by PseudorangeBase and CarrierPhaseBase.
 *
 * Measurement models use gnss::SatelliteRange for their fixed geometry.
 */
struct GnssMeasurementBase {
  /// Measurement in meters (pseudorange, or carrier phase * wavelength).
  double measurement_;
  /// Satellite position in WGS84 ECEF meters.
  Point3 satPos_;
  /// Satellite clock bias in seconds.
  double satClkBias_;
};

namespace gnss {

// Expand one optional derivative per typed graph variable.
template <class>
using Jacobian = Matrix*;

/// Speed of light in a vacuum (m/s).
constexpr double C_LIGHT = 299792458.0;

/// WGS-84 Earth rotation rate (rad/s).
constexpr double OMGE = 7.2921151467e-5;

/**
 * Sagnac-corrected range and clock offset for one satellite.
 *
 * The satellite position and clock bias are fixed for an observation. Given
 * the ECEF antenna position @f$p@f$ and receiver clock bias @f$dt_r@f$, the
 * predicted range in meters is
 * @f[
 *   g(p,dt_r) = \rho(p) + c(dt_r - dt_s).
 * @f]
 * Both clocks are in seconds. geometricRange() supplies the range
 * @f$\rho@f$ and its derivative with respect to the antenna position.
 * Standalone and Undifferenced add the signal-dependent terms.
 */
struct SatelliteRange {
  Point3 position = Point3::Zero();  ///< Satellite ECEF position in meters.
  double clockBias = 0.0;            ///< Satellite clock bias in seconds.

  /**
   * Return the Sagnac-corrected distance to the ECEF receiver in meters.
   * Optionally compute its receiver Jacobian and the unit vector from
   * receiver to satellite. At coincident positions both outputs are zero.
   */
  double geometricRange(const Point3& rcv, OptionalJacobian<1, 3> H_rcv = {},
                        Point3* direction = nullptr) const {
    const Point3 dr = position - rcv;
    const double r = dr.norm();
    const double sagnac =
        OMGE * (position.x() * rcv.y() - position.y() * rcv.x()) / C_LIGHT;
    if (r < std::numeric_limits<double>::epsilon()) {
      if (direction) *direction = Point3::Zero();
      if (H_rcv) H_rcv->setZero();
      return sagnac;
    }
    if (!direction && !H_rcv) return r + sagnac;
    const Point3 e = dr / r;
    if (direction) *direction = e;
    if (H_rcv) {
      // The range gradient is -e plus the Sagnac correction.
      (*H_rcv)(0, 0) = -e.x() - OMGE * position.y() / C_LIGHT;
      (*H_rcv)(0, 1) = -e.y() + OMGE * position.x() / C_LIGHT;
      (*H_rcv)(0, 2) = -e.z();
    }
    return r + sagnac;
  }

  /// Predict the range including the receiver and satellite clocks.
  double operator()(const Point3& antenna, double receiverClock,
                    OptionalJacobian<1, 3> H = {},
                    OptionalJacobian<1, 1> Hclock = {}) const {
    if (Hclock) (*Hclock)(0, 0) = C_LIGHT;
    return geometricRange(antenna, H) +
           C_LIGHT * (receiverClock - clockBias);
  }

  /// Compare the fixed satellite data for two observations.
  bool equals(const SatelliteRange& other, double tol) const {
    return traits<Point3>::Equals(position, other.position, tol) &&
           traits<double>::Equals(clockBias, other.clockBias, tol);
  }
};

/**
 * Geometric distance with Sagnac correction.
 *
 * Computes the Euclidean distance between a satellite and a receiver in ECEF,
 * plus the first-order Sagnac correction for the rotating Earth.  When the
 * satellite and receiver positions coincide (within machine epsilon) the unit
 * vector is set to zero and the optional Jacobian is set to zero, which avoids
 * NaNs from dividing by zero.
 *
 * @param[in]  sat   Satellite ECEF position (m).
 * @param[in]  rcv   Receiver ECEF position (m).
 * @param[out] e     Unit vector from receiver to satellite.
 * @param[out] H_rcv Optional Jacobian of the returned range w.r.t. rcv (1x3).
 *                   Includes the contribution from the Sagnac term.
 * @return     Geometric range with Sagnac correction (m).
 */
GTSAM_EXPORT double geodist(const Point3& sat, const Point3& rcv, Point3& e,
                            OptionalJacobian<1, 3> H_rcv = {});

/**
 * Shared geometry data for double-difference factors.
 *
 * Holds the four undifferenced observations (rover/base, ref/target satellite),
 * the corresponding satellite ECEF positions at rover and base observation
 * times, and the known base station ECEF position.  The struct owns the
 * computation of the observed double-difference and of the geometric DD model
 * range (with Sagnac-corrected geodist) plus its Jacobian w.r.t. the rover or
 * antenna ECEF position.
 *
 * Both carrier-phase DD factors use this scalar model. Batched pseudorange
 * factors cache the same base-side geometry in DoubleDifferencePseudoranges.
 */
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
   * Geometric DD model range and its Jacobian w.r.t. the rover/antenna ECEF
   * position, using Sagnac-corrected geodist for both rover and base sides:
   *   model = (geodist(satRefRov, rcv)    - geodist(satRefBase, basePos))
   *         - (geodist(satTargetRov, rcv) - geodist(satTargetBase, basePos))
   * Base-side ranges have no derivative because basePos is fixed.
   *
   * @param[in]  rcv    Rover (or antenna) ECEF position [m].
   * @param[out] H_rcv  Optional 1x3 Jacobian of the model w.r.t. rcv.
   * @return     Geometric DD model range [m].
   */
  double model(const Point3& rcv, OptionalJacobian<1, 3> H_rcv = {}) const;

  bool equals(const DoubleDifferenceData& other, double tol) const;
};

/**
 * Lever-arm helper for GNSS factors that key on a body Pose3.
 *
 * Owns the lever arm (body-frame translation from the body origin to the GNSS
 * antenna) and an optional ecef_T_nav transform.  Centralizes the two
 * operations that every "Arm" GNSS factor needs:
 *
 *   1. Map a body Pose3 (optionally expressed in a local nav frame) plus a
 *      lever arm to an ECEF antenna position.
 *   2. Push a 1x3 Jacobian w.r.t. the antenna position back through the lever
 *      arm and (optional) ecef_T_nav compose to produce the 1x6 Jacobian
 *      w.r.t. the pose tangent.
 */
struct GTSAM_EXPORT LeverArm {
  Point3 b{0, 0, 0};                  ///< Lever arm in body frame [m].
  std::optional<Pose3> ecef_T_nav;    ///< Optional ECEF-from-nav transform.

  LeverArm() = default;
  explicit LeverArm(const Point3& leverArm) : b(leverArm) {}
  LeverArm(const Point3& leverArm, const Pose3& nav)
      : b(leverArm), ecef_T_nav(nav) {}

  /// Intermediate quantities cached by antennaPosition() so antennaPoseJacobian
  /// can compute the pose Jacobian without recomputing the rotation/compose.
  struct PoseFrame {
    Matrix3 ecef_R_body;  ///< Rotation of the body in ECEF.
    Matrix66 H_compose;   ///< d(ecef_T_body)/d(pose) (only used if has_nav).
    bool has_nav = false;
  };

  /**
   * Compute the antenna ECEF position for `pose`.
   *
   * If `frame` is non-null it is filled with the chain-rule data needed by
   * antennaPoseJacobian().  Pass null when no Jacobian is required.
   */
  Point3 antennaPosition(const Pose3& pose,
                         PoseFrame* frame = nullptr) const;

  /**
   * Compute the 3x6 Jacobian d(antenna position)/d(pose tangent), using the
   * cached frame from antennaPosition().
   */
  Matrix36 antennaPoseJacobian(const PoseFrame& frame) const;

  /**
   * Convert a 1x3 Jacobian (d/d antenna position) into a 1x6 Jacobian w.r.t.
   * the pose tangent space, using the cached frame from antennaPosition().
   */
  Matrix16 antennaPoseJacobian(const Matrix13& H_antenna,
                               const PoseFrame& frame) const;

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
 * gnss::LeverArm computes the position and its 3-by-6 derivative with
 * respect to the pose tangent. MeasurementFactor uses that derivative for
 * both code and phase.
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
    // In ECEF, transformFrom also supplies the full antenna Jacobian.
    if (!arm.ecef_T_nav) return pose.transformFrom(arm.b, H);
    LeverArm::PoseFrame frame;
    const Point3 antenna = arm.antennaPosition(pose, H ? &frame : nullptr);
    if (H) *H = arm.antennaPoseJacobian(frame);
    return antenna;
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

  /// Derivatives of the ECEF antenna velocity with respect to body rotation
  /// and linear velocity. The translation derivative is identically zero.
  struct Frame {
    Matrix3 rotation;
    Matrix3 velocity;
  };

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

  /// Compute the antenna velocity and optional derivatives once per epoch.
  Vector3 operator()(const Pose3& pose, const Vector3& velocity,
                     Frame* frame) const {
    const Vector3 antenna =
        velocity + pose.rotation().rotate(leverVelocity,
                                          frame ? &frame->rotation : nullptr);
    if (!arm.ecef_T_nav) return antenna;
    const Matrix3 R = arm.ecef_T_nav->rotation().matrix();
    if (frame) {
      frame->rotation = R * frame->rotation;
      frame->velocity = R;
    }
    return R * antenna;
  }

  /// Emit the pose and velocity Jacobian rows in graph key order.
  template <class Emit>
  void project(const Matrix13& gradient, const Frame& frame, Emit emit) const {
    Matrix16 pose;
    pose.head<3>() = gradient * frame.rotation;
    pose.tail<3>().setZero();
    emit(pose);
    if (arm.ecef_T_nav) {
      emit(gradient * frame.velocity);
    } else {
      emit(gradient);
    }
  }
};

/// A velocity key directly stores a three-vector in ECEF, like a point key.
struct VelocityReceiver : PointReceiver {};

}  // namespace gnss
}  // namespace gtsam
