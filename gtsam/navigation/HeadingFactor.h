/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   HeadingFactor.h
 *  @brief  Factors for a heading measurement of a body-frame direction, with
 *          an optional estimated heading offset
 *  @date   October 2026
 **/
#pragma once

#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace gtsam {

/**
 * Measurement model shared by HeadingFactor and HeadingFactorCalib: a measured
 * heading and the directions that define it, together with the predicted
 * heading and its Jacobians. See HeadingFactor for the definition.
 *
 * @tparam VALUE `Rot3`, or a value type with a
 * `rotation(OptionalJacobian<3, dim>)` method, such as `Pose3` or `NavState`.
 * @tparam CALIBRATION Types of further variables, such as an estimated offset.
 */
template <class VALUE, class... CALIBRATION>
class HeadingFactorBase : public NoiseModelFactorN<VALUE, CALIBRATION...> {
 public:
  typedef NoiseModelFactorN<VALUE, CALIBRATION...> Base;

 protected:
  // The directions are stored as unit vectors rather than Unit3, which also
  // caches a basis and a mutex: this keeps the factor small and avoids
  // out-of-line calls when evaluating it.
  double measured_ = 0.0;  ///< Measured heading in radians.
  /// Body-frame direction whose heading is measured, a unit vector.
  Point3 bDirection_ = Point3::UnitX();
  /// Navigation-frame direction of zero heading, a unit vector.
  Point3 nReference_ = Point3::UnitX();
  /// Navigation-frame axis of positive heading, a unit vector.
  Point3 nAxis_ = Point3::UnitZ();

  /// Default constructor, only for serialization.
  HeadingFactorBase() = default;

  /**
   * Constructor, which throws std::invalid_argument if `nReference` is not
   * perpendicular to `nAxis`.
   */
  template <class... KEYS>
  HeadingFactorBase(const SharedNoiseModel& model, double measured,
                    const Unit3& bDirection, const Unit3& nReference,
                    const Unit3& nAxis, KEYS... keys)
      : Base(model, keys...),
        measured_(measured),
        bDirection_(bDirection.point3()),
        nReference_(nReference.point3()),
        nAxis_(nAxis.point3()) {
    if (std::abs(nReference.dot(nAxis)) > 1e-9) {
      throw std::invalid_argument(
          "HeadingFactor: nReference must be perpendicular to nAxis");
    }
  }

  /// Heading of the rotation of `value`, with its Jacobian with respect to it.
  double headingOfValue(const VALUE& value, OptionalMatrixType H) const {
    if constexpr (std::is_same_v<VALUE, Rot3>) {
      return heading(value, H);
    } else if (H) {
      constexpr int dimension = traits<VALUE>::dimension;
      std::conditional_t<dimension == Eigen::Dynamic, Matrix,
                         Eigen::Matrix<double, 3, dimension>>
          D_rotation_value;
      const Rot3& nRb = value.rotation(D_rotation_value);
      Matrix13 D_heading_rotation;
      const double predicted = heading(nRb, D_heading_rotation);
      *H = D_heading_rotation * D_rotation_value;
      return predicted;
    } else {
      return heading(value.rotation());
    }
  }

  /// Wrapped error, predicted minus measured, in [-pi, pi].
  Vector1 wrappedError(double predicted) const {
    return Vector1(std::remainder(predicted - measured_, 2.0 * M_PI));
  }

  /// Print the measurement and the directions that define it.
  void printMeasurement() const {
    std::cout << "  measured heading: " << measured_ << "\n";
    std::cout << "  direction in body frame: " << bDirection_.transpose()
              << "\n";
    std::cout << "  reference direction in nav frame: "
              << nReference_.transpose() << "\n";
    std::cout << "  heading axis in nav frame: " << nAxis_.transpose() << "\n";
    if (this->noiseModel_) this->noiseModel_->print("  noise model: ");
  }

  /// Equality up to a tolerance; headings that differ by 2 pi are equal.
  bool equalsMeasurement(const HeadingFactorBase& other, double tol) const {
    return Base::equals(other, tol) &&
           std::abs(std::remainder(measured_ - other.measured_, 2.0 * M_PI)) <=
               tol &&
           equal_with_abs_tol(bDirection_, other.bDirection_, tol) &&
           equal_with_abs_tol(nReference_, other.nReference_, tol) &&
           equal_with_abs_tol(nAxis_, other.nAxis_, tol);
  }

 public:
  ~HeadingFactorBase() override = default;

  /// Measured heading in radians.
  double measured() const { return measured_; }
  /// Body-frame direction whose heading is measured.
  Unit3 bDirection() const { return Unit3(bDirection_); }
  /// Navigation-frame direction of zero heading.
  Unit3 nReference() const { return Unit3(nReference_); }
  /// Navigation-frame axis of positive heading rotation.
  Unit3 nAxis() const { return Unit3(nAxis_); }

  /**
   * Heading of the body direction for the body-to-navigation rotation `nRb`,
   * in [-pi, pi], with an optional Jacobian with respect to `nRb`. The heading
   * is undefined when the rotated direction is parallel to the heading axis.
   * Within about 1.5e-8 rad of it, where the squared length of its horizontal
   * projection is at most machine epsilon, this returns zero with a zero
   * Jacobian, like Rot2::relativeBearing.
   */
  double heading(const Rot3& nRb, OptionalJacobian<1, 3> H = {}) const {
    const Point3 quarterTurn = nAxis_.cross(nReference_);
    const Point3 nDirection = nRb.rotate(bDirection_);
    const double alongReference = nReference_.dot(nDirection);
    const double alongQuarterTurn = quarterTurn.dot(nDirection);
    const double horizontalSquared =
        alongReference * alongReference + alongQuarterTurn * alongQuarterTurn;
    // Without this check, atan2 would read the direction of the roundoff in a
    // vertical direction, which depends on how nRb was computed rather than on
    // the rotation itself. Just outside it, the Jacobian is already about 7e7.
    if (horizontalSquared <= std::numeric_limits<double>::epsilon()) {
      if (H) H->setZero();
      return 0.0;
    }
    if (H) {
      // Gradient of the heading with respect to the rotated direction.
      const Vector3 nGradient =
          (alongReference * quarterTurn - alongQuarterTurn * nReference_) /
          horizontalSquared;
      // For nRb * Exp(omega), the rotated direction changes by
      // -nRb [b]x omega, so the Jacobian is (b x nRb^T g)^T. This avoids
      // forming the 3 x 3 Jacobian of the rotated direction.
      *H = bDirection_.cross(nRb.unrotate(nGradient)).transpose();
    }
    return std::atan2(alongQuarterTurn, alongReference);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& boost::serialization::make_nvp(
        "NoiseModelFactorN", boost::serialization::base_object<Base>(*this));
    ar& BOOST_SERIALIZATION_NVP(measured_);
    ar& BOOST_SERIALIZATION_NVP(bDirection_);
    ar& BOOST_SERIALIZATION_NVP(nReference_);
    ar& BOOST_SERIALIZATION_NVP(nAxis_);
  }
#endif
};

/**
 * Unary factor for a heading measurement, e.g., from a magnetic compass after
 * tilt compensation and declination correction, or from a dual-antenna GNSS
 * receiver when only the heading of its baseline is used.
 *
 * The heading of a body-frame direction b is the angle of its horizontal
 * projection in the navigation frame, measured from a reference direction r
 * about an axis a by the right-hand rule:
 *
 *   heading(R) = atan2((a x r) . (R b), r . (R b))
 *
 * where R rotates body-frame directions into the navigation frame. The
 * defaults describe a compass heading in a north-east-down (NED) frame: b is
 * the body x-axis, r = (1, 0, 0) is north, and a = (0, 0, 1) points down, so
 * the heading increases clockwise from north as seen from above. In an
 * east-north-up (ENU) frame, the same compass heading uses r = (0, 1, 0) and
 * a = (0, 0, -1).
 *
 * The error is the predicted minus the measured heading, wrapped to
 * [-pi, pi]. It constrains only the azimuth of R b: rotating the body about b,
 * or tilting b within its vertical plane, leaves the error unchanged, so the
 * factor informs a single rotational degree of freedom at any attitude.
 *
 * The heading is undefined when R b is parallel to a, e.g., with the defaults,
 * when the body x-axis points straight up or down. There, and within about
 * 1.5e-8 rad of it, heading() returns zero with a zero Jacobian: the factor
 * carries no information, but it still adds the cost of the error at zero
 * heading to the graph error. Close to that
 * attitude, the Jacobian grows like the inverse of the length of the
 * horizontal projection of R b, and the linearization is poor. Leave out
 * measurements taken when R b may be close to a.
 *
 * Among the factors that constrain a rotation, HeadingFactor informs one
 * degree of freedom, AttitudeFactor two, and PriorFactor<Rot3> all three. For
 * the same body direction, the heading is the azimuth part of the direction
 * that AttitudeFactor constrains; the elevation part, such as the tilt of a
 * dual-antenna GNSS baseline, has no factor of its own. To estimate a
 * constant or slowly varying heading offset, use HeadingFactorCalib.
 *
 * @tparam VALUE `Rot3`, or a value type with a
 * `rotation(OptionalJacobian<3, dim>)` method, such as `Pose3` or `NavState`.
 *
 * @ingroup navigation
 */
template <class VALUE>
class HeadingFactor : public HeadingFactorBase<VALUE> {
 public:
  typedef HeadingFactor<VALUE> This;
  typedef HeadingFactorBase<VALUE> Base;

  using Base::evaluateError;

  /// shorthand for a smart pointer to a factor
  typedef std::shared_ptr<This> shared_ptr;

  /// Default constructor, only for serialization.
  HeadingFactor() = default;

  /**
   * Constructor.
   * @param key Key of the variable whose rotation is constrained.
   * @param measured Measured heading in radians.
   * @param model One-dimensional noise model.
   * @param bDirection Body-frame direction whose heading is measured.
   * @param nReference Navigation-frame direction of zero heading.
   * @param nAxis Navigation-frame axis of positive heading rotation, which
   * must be perpendicular to `nReference`.
   */
  HeadingFactor(Key key, double measured, const SharedNoiseModel& model,
                const Unit3& bDirection = Unit3(1, 0, 0),
                const Unit3& nReference = Unit3(1, 0, 0),
                const Unit3& nAxis = Unit3(0, 0, 1))
      : Base(model, measured, bDirection, nReference, nAxis, key) {}

  ~HeadingFactor() override = default;

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /// print
  void print(
      const std::string& s = "",
      const KeyFormatter& keyFormatter = DefaultKeyFormatter) const override {
    std::cout << (s.empty() ? "" : s + " ") << "HeadingFactor on "
              << keyFormatter(this->key()) << "\n";
    this->printMeasurement();
  }

  /// Equality up to a tolerance; headings that differ by 2 pi are equal.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const This* other = dynamic_cast<const This*>(&expected);
    return other != nullptr && this->equalsMeasurement(*other, tol);
  }

  /// Wrapped heading error, predicted minus measured.
  Vector evaluateError(const VALUE& value,
                       OptionalMatrixType H) const override {
    return this->wrappedError(this->headingOfValue(value, H));
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& boost::serialization::make_nvp(
        "HeadingFactorBase", boost::serialization::base_object<Base>(*this));
  }
#endif
};

/**
 * Heading factor that also estimates a heading offset: the angle that the
 * sensor adds to the true heading, a scalar (double) variable usually shared
 * by all measurements of one sensor. The predicted measurement is the heading
 * of HeadingFactor plus the offset:
 *
 *   error = wrap(heading(R) + offset - measured)
 *
 * The offset models a residual declination error of a magnetic compass, i.e.,
 * what the declination model misses, such as local anomalies, exactly at any
 * attitude. It models a misalignment of the sensor about the body's vertical
 * axis, such as the yaw of a compass mounting or of a dual-antenna baseline,
 * exactly only when the body is level: a misalignment delta of the body
 * x-axis shifts its heading by about delta * cos(roll) / cos(pitch), so a
 * single offset fits only while the tilt stays moderate. A known misalignment
 * is modeled exactly at any attitude by passing the sensor's own axis as
 * bDirection. A heading constrains a single angle, so the factor estimates one
 * offset rather than a full mounting rotation. Heading-dependent compass
 * deviation, from hard- and soft-iron effects, is not an offset and is not
 * modeled.
 *
 * The offset is observable only from absolute heading information, such as a
 * dual-antenna GNSS heading, or GNSS positions or velocities while the vehicle
 * turns or accelerates; anchor it with a prior. Relative measurements such as
 * odometry and loop closures cannot tell the offset from a rotation of the
 * whole trajectory about the vertical. Because declination anomalies vary with
 * location, an offset that should vary slowly along a long trajectory can be
 * split into several offset variables linked by BetweenFactor<double>.
 *
 * @tparam VALUE As for HeadingFactor.
 *
 * @ingroup navigation
 */
template <class VALUE>
class HeadingFactorCalib : public HeadingFactorBase<VALUE, double> {
 public:
  typedef HeadingFactorCalib<VALUE> This;
  typedef HeadingFactorBase<VALUE, double> Base;

  using Base::evaluateError;

  /// shorthand for a smart pointer to a factor
  typedef std::shared_ptr<This> shared_ptr;

  /// Default constructor, only for serialization.
  HeadingFactorCalib() = default;

  /**
   * Constructor.
   * @param key Key of the variable whose rotation is constrained.
   * @param offsetKey Key of the heading offset (double), in radians.
   * @param measured Measured heading in radians.
   * @param model One-dimensional noise model.
   * @param bDirection Body-frame direction whose heading is measured.
   * @param nReference Navigation-frame direction of zero heading.
   * @param nAxis Navigation-frame axis of positive heading rotation, which
   * must be perpendicular to `nReference`.
   */
  HeadingFactorCalib(Key key, Key offsetKey, double measured,
                     const SharedNoiseModel& model,
                     const Unit3& bDirection = Unit3(1, 0, 0),
                     const Unit3& nReference = Unit3(1, 0, 0),
                     const Unit3& nAxis = Unit3(0, 0, 1))
      : Base(model, measured, bDirection, nReference, nAxis, key, offsetKey) {}

  ~HeadingFactorCalib() override = default;

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /// print
  void print(
      const std::string& s = "",
      const KeyFormatter& keyFormatter = DefaultKeyFormatter) const override {
    std::cout << (s.empty() ? "" : s + " ") << "HeadingFactorCalib on "
              << keyFormatter(this->template key<1>()) << " with offset "
              << keyFormatter(this->template key<2>()) << "\n";
    this->printMeasurement();
  }

  /// Equality up to a tolerance; headings that differ by 2 pi are equal.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const This* other = dynamic_cast<const This*>(&expected);
    return other != nullptr && this->equalsMeasurement(*other, tol);
  }

  /// Wrapped error of the heading plus the offset, minus the measurement.
  Vector evaluateError(const VALUE& value, const double& offset,
                       OptionalMatrixType H_value,
                       OptionalMatrixType H_offset) const override {
    if (H_offset) *H_offset = I_1x1;
    return this->wrappedError(this->headingOfValue(value, H_value) + offset);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& boost::serialization::make_nvp(
        "HeadingFactorBase", boost::serialization::base_object<Base>(*this));
  }
#endif
};

template <class VALUE>
struct traits<HeadingFactor<VALUE>> : public Testable<HeadingFactor<VALUE>> {};

template <class VALUE>
struct traits<HeadingFactorCalib<VALUE>>
    : public Testable<HeadingFactorCalib<VALUE>> {};

}  // namespace gtsam
