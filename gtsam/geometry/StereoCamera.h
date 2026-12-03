/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    StereoCamera.h
 * @brief   A Rectified Stereo Camera
 * @author  Chris Beall
 */

#pragma once

#include <gtsam/geometry/Cal3_S2Stereo.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/StereoPoint2.h>

#include <utility>

namespace gtsam {

class GTSAM_EXPORT StereoCheiralityException: public std::runtime_error {
public:
  StereoCheiralityException()
    : StereoCheiralityException(std::numeric_limits<Key>::max()) {}

  StereoCheiralityException(Key j)
    : std::runtime_error("Stereo Cheirality Exception"),
      j_(j) {}

  Key nearbyVariable() const {
    return j_;
  }

private:
  Key j_;
};

/**
 * A stereo camera class, parameterize by left camera pose and stereo calibration
 * @ingroup geometry
 */
class GTSAM_EXPORT StereoCamera {

public:

  /**
   *  Some classes template on either PinholeCamera or StereoCamera,
   *  and this typedef informs those classes what "project" returns.
   */
  using Measurement = StereoPoint2;
  using MeasurementVector = StereoPoint2Vector;

private:
  Pose3 leftCamPose_;
  Cal3_S2Stereo::shared_ptr K_;

public:

  inline constexpr static auto dimension = 6;

  /// @name Standard Constructors
  /// @{

  /// Default constructor allocates a calibration!
  StereoCamera() :
      K_(new Cal3_S2Stereo()) {
  }

  /// Construct from pose and shared calibration
  StereoCamera(const Pose3& leftCamPose, const Cal3_S2Stereo::shared_ptr K);

  /// Return shared pointer to calibration
  const Cal3_S2Stereo& calibration() const {
    return *K_;
  }

  /// @}
  /// @name Testable
  /// @{

  /// print
  void print(const std::string& s = "") const {
    leftCamPose_.print(s + ".camera.");
    K_->print(s + ".calibration.");
  }

  /// equals
  bool equals(const StereoCamera &camera, double tol = 1e-9) const {
    return leftCamPose_.equals(camera.leftCamPose_, tol)
        && K_->equals(*camera.K_, tol);
  }

  /// @}
  /// @name Manifold
  /// @{

  /// Dimensionality of the tangent space
  inline size_t dim() const {
    return 6;
  }

  /// Dimensionality of the tangent space
  static inline size_t Dim() {
    return 6;
  }

  /// Updates a with tangent space delta
  inline StereoCamera retract(const Vector& v) const {
    return StereoCamera(pose().retract(v), K_);
  }

  /// Local coordinates of manifold neighborhood around current value
  inline Vector6 localCoordinates(const StereoCamera& t2) const {
    return leftCamPose_.localCoordinates(t2.leftCamPose_);
  }

  /// @}
  /// @name Standard Interface
  /// @{

  /// pose
  const Pose3& pose() const {
    return leftCamPose_;
  }

  /// baseline
  double baseline() const {
    return K_->baseline();
  }

  /// Project 3D point to StereoPoint2 (uL,uR,v)
  StereoPoint2 project(const Point3& point) const;

  /** Project 3D point and compute optional derivatives
   * @param H1 derivative with respect to pose
   * @param H2 derivative with respect to point
   */
  StereoPoint2 project2(const Point3& point, OptionalJacobian<3, 6> H1 =
      {}, OptionalJacobian<3, 3> H2 = {}) const;

  /// back-project a measurement
  Point3 backproject(const StereoPoint2& z) const;

  /** Back-project the 2D point and compute optional derivatives
   * @param H1 derivative with respect to pose
   * @param H2 derivative with respect to the measurement z
   */
  Point3 backproject2(const StereoPoint2& z,
                      OptionalJacobian<3, 6> H1 = {},
                      OptionalJacobian<3, 3> H2 = {}) const;

  /**
   * Back-project a stereo measurement and propagate its noise to the point.
   * The point covariance is H * measurementCovariance * H^T, where H is the
   * derivative of backproject2 with respect to z, evaluated at z. This
   * first-order approximation holds while the disparity uL - uR, which must be
   * positive, is large compared with its noise.
   * @param z measured stereo point (uL, uR, v), in pixels
   * @param measurementCovariance covariance of (uL, uR, v), in pixels squared
   * @return the point and its 3x3 covariance, both in the world frame in which
   * pose() is expressed
   */
  std::pair<Point3, Matrix3> backprojectWithCovariance(
      const StereoPoint2& z, const Matrix3& measurementCovariance) const;

  /// The same, for independent noise of standard deviation pixelSigma on each
  /// of uL, uR and v, which is a measurementCovariance of pixelSigma^2 I.
  std::pair<Point3, Matrix3> backprojectWithCovariance(const StereoPoint2& z,
                                                       double pixelSigma) const;

  /// @}
  /// @name Deprecated
  /// @{

  /** Project 3D point and compute optional derivatives
   * @deprecated, use project2 - this class has fixed calibration
   * @param H1 derivative with respect to pose
   * @param H2 derivative with respect to point
   * @param H3 IGNORED (for calibration)
   */
  StereoPoint2 project(const Point3& point, OptionalJacobian<3, 6> H1,
      OptionalJacobian<3, 3> H2 = {}, OptionalJacobian<3, 0> H3 =
          {}) const;

  /// for Nonlinear Triangulation
  Vector defaultErrorWhenTriangulatingBehindCamera() const {
    return Eigen::Matrix<double,traits<Measurement>::dimension,1>::Constant(2.0 * K_->fx());
  }

  /// @}

private:

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int /*version*/) {
    ar & BOOST_SERIALIZATION_NVP(leftCamPose_);
    ar & BOOST_SERIALIZATION_NVP(K_);
  }
#endif

};

template<>
struct traits<StereoCamera> : public internal::Manifold<StereoCamera> {
};

template<>
struct traits<const StereoCamera> : public internal::Manifold<StereoCamera> {
};
}
