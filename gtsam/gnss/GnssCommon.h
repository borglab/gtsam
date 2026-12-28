/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   GnssCommon.h
 *  @brief  Antenna geometry and shared data for GNSS observations.
 *  @date   April 14, 2026
 **/
#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/OptionalJacobian.h>
#include <gtsam/base/Testable.h>
#include <gtsam/dllexport.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/gnss/GnssModels.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/version.hpp>
#endif

#include <stdexcept>
#include <type_traits>

namespace gtsam {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated Use gnss::Pseudorange or gnss::CarrierPhase with add().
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

/// WGS84 geodetic latitude and longitude (degrees) and ellipsoid height (m)
/// to Earth-centered, Earth-fixed (ECEF) position in meters.
GTSAM_EXPORT Point3 ecefFromLla(double latitudeDeg, double longitudeDeg,
                                double height = 0.0);

/// Rotation from ECEF to local east, north, up at a geodetic origin (degrees).
GTSAM_EXPORT Rot3 enuRotationFromEcef(double latitudeDeg, double longitudeDeg);

/// Local ENU position (m) relative to an ECEF origin (m).
GTSAM_EXPORT Point3 enuFromEcef(const Point3& ecef, const Point3& origin,
                                const Rot3& enu_R_ecef);

/// ECEF position (m) of a local ENU point (m) given the same origin and
/// rotation.
GTSAM_EXPORT Point3 ecefFromEnu(const Point3& enu, const Point3& origin,
                                const Rot3& enu_R_ecef);

/// Convert a trajectory from ECEF to ENU with one point per row (N x 3).
GTSAM_EXPORT Matrix enuFromEcef(const Matrix& ecef, const Point3& origin,
                                const Rot3& enu_R_ecef);

/// Convert a trajectory from ENU to ECEF with one point per row (N x 3).
GTSAM_EXPORT Matrix ecefFromEnu(const Matrix& enu, const Point3& origin,
                                const Rot3& enu_R_ecef);

/// Convert Eigen expressions, with column vectors representing single points
/// and matrices representing trajectories with one point per row.
template <typename Derived>
auto enuFromEcef(const Eigen::MatrixBase<Derived>& ecef, const Point3& origin,
                 const Rot3& enu_R_ecef) {
  if constexpr (Derived::ColsAtCompileTime == 1) {
    if (ecef.rows() != 3)
      throw std::invalid_argument("enuFromEcef expects a three-element point");
    return enuFromEcef(Point3(ecef), origin, enu_R_ecef);
  } else {
    return enuFromEcef(Matrix(ecef), origin, enu_R_ecef);
  }
}

/// Convert Eigen expressions with the same convention as enuFromEcef.
template <typename Derived>
auto ecefFromEnu(const Eigen::MatrixBase<Derived>& enu, const Point3& origin,
                 const Rot3& enu_R_ecef) {
  if constexpr (Derived::ColsAtCompileTime == 1) {
    if (enu.rows() != 3)
      throw std::invalid_argument("ecefFromEnu expects a three-element point");
    return ecefFromEnu(Point3(enu), origin, enu_R_ecef);
  } else {
    return ecefFromEnu(Matrix(enu), origin, enu_R_ecef);
  }
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated Use geometricRange(sat, rcv, H_rcv, &e) or omit unused outputs.
inline double geodist(const Point3& sat, const Point3& rcv, Point3& e,
                      OptionalJacobian<1, 3> H_rcv = {}) {
  return geometricRange(sat, rcv, H_rcv, &e);
}

/// @deprecated Use reference and target observations of
/// gnss::DifferencedPseudorange.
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

/// Antenna offset and rotational velocity in body coordinates.
struct GTSAM_EXPORT LeverArm {
  Point3 b{0, 0, 0};                        ///< Lever arm in body frame [m].
  Vector3 leverVelocity = Vector3::Zero();  ///< Body-frame omega cross b [m/s].

  LeverArm() = default;

  /**
   * Construct an antenna offset with zero rotational velocity.
   * @param offset Body origin to antenna in body coordinates [m].
   */
  explicit LeverArm(const Point3& offset) : b(offset) {}

  /**
   * Cache the velocity contribution of the rotating body for one epoch.
   * @param offset Body origin to antenna in body coordinates [m].
   * @param omega Body angular velocity in body coordinates [rad/s].
   */
  LeverArm(const Point3& offset, const Vector3& omega)
      : b(offset), leverVelocity(omega.cross(offset)) {}

  /// Return antenna position in the pose's parent frame and its pose Jacobian.
  Point3 operator()(const Pose3& pose, OptionalJacobian<3, 6> H = {}) const {
    return pose.transformFrom(b, H);
  }

  // Disambiguate position Jacobians from Eigen conversions to Vector3.
  Point3 operator()(const Pose3& pose, Matrix36& H) const {
    return (*this)(pose, &H);
  }

  Point3 operator()(const Pose3& pose, Matrix& H) const {
    return (*this)(pose, &H);
  }

  /// Return antenna velocity in the velocity key's frame. Only rotation
  /// affects the pose derivative, and the velocity derivative is identity.
  Vector3 operator()(const Pose3& pose, const Vector3& velocity,
                     OptionalJacobian<3, 3> Hrotation = {}) const {
    return velocity + pose.rotation().rotate(leverVelocity, Hrotation);
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Request the 3x6 Jacobian directly from operator()(pose, H).
  struct PoseFrame {
    Matrix3 ecef_R_body;
    Matrix66 H_compose;
    bool has_nav = false;
  };

  /// @deprecated Use operator()(pose, H) for the position and pose Jacobian.
  Point3 antennaPosition(const Pose3& pose, PoseFrame* frame = nullptr) const;

  /// @deprecated Multiply H_antenna by the Jacobian from operator()(pose, H).
  Matrix16 antennaPoseJacobian(const Matrix13& H_antenna,
                              const PoseFrame& frame) const;
#endif

  /// Print the body-frame offset and rotational velocity.
  void print() const;

  /// Compare the body-frame offset and rotational velocity.
  bool equals(const LeverArm& other, double tol) const;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 1)
      throw std::invalid_argument("Unsupported lever arm archive version");
    ar& BOOST_SERIALIZATION_NVP(b);
    ar& BOOST_SERIALIZATION_NVP(leverVelocity);
  }
#endif
};

/// Only Arm factors store antenna geometry.
template <bool Arm>
struct ArmStorage {};

/// The lever arm is shared by all rows.
template <>
struct ArmStorage<true> {
  LeverArm arm_;
};

/// Position measurements use either an antenna point or a body pose.
template <bool Arm>
using PositionState = std::conditional_t<Arm, Pose3, Point3>;

}  // namespace gnss
}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::gnss::LeverArm, 1)
#endif
