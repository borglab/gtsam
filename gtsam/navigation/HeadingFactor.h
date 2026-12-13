/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   HeadingFactor.h
 *  @brief  Unary factor for a heading measurement of a body-frame direction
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
 * Unary factor for a heading measurement, e.g., from a magnetic compass or a
 * dual-antenna GNSS receiver.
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
 * factor informs a single rotational degree of freedom at any attitude. The
 * heading is undefined when R b is parallel to a; the Jacobian is zero there.
 *
 * @tparam VALUE `Rot3`, or a value type with a
 * `rotation(OptionalJacobian<3, dim>)` method, such as `Pose3` or `NavState`.
 *
 * @ingroup navigation
 */
template <class VALUE>
class HeadingFactor : public NoiseModelFactorN<VALUE> {
 public:
  typedef HeadingFactor<VALUE> This;
  typedef NoiseModelFactorN<VALUE> Base;

  using Base::evaluateError;

  /// shorthand for a smart pointer to a factor
  typedef std::shared_ptr<This> shared_ptr;

 protected:
  double measured_ = 0.0;  ///< Measured heading in radians.
  Unit3 bDirection_;       ///< Body-frame direction whose heading is measured.
  Unit3 nReference_;       ///< Navigation-frame direction of zero heading.
  Unit3 nAxis_;            ///< Navigation-frame axis of positive heading.

 public:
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
      : Base(model, key),
        measured_(measured),
        bDirection_(bDirection),
        nReference_(nReference),
        nAxis_(nAxis) {
    if (std::abs(nReference.dot(nAxis)) > 1e-9) {
      throw std::invalid_argument(
          "HeadingFactor: nReference must be perpendicular to nAxis");
    }
  }

  ~HeadingFactor() override = default;

  /// Measured heading in radians.
  double measured() const { return measured_; }
  /// Body-frame direction whose heading is measured.
  const Unit3& bDirection() const { return bDirection_; }
  /// Navigation-frame direction of zero heading.
  const Unit3& nReference() const { return nReference_; }
  /// Navigation-frame axis of positive heading rotation.
  const Unit3& nAxis() const { return nAxis_; }

  /**
   * Heading of the body direction for the body-to-navigation rotation `nRb`,
   * in [-pi, pi], with an optional Jacobian with respect to `nRb`.
   */
  double heading(const Rot3& nRb, OptionalJacobian<1, 3> H = {}) const {
    const Point3 reference = nReference_.point3();
    const Point3 quarterTurn = nAxis_.point3().cross(reference);
    const Point3 bDirection = bDirection_.point3();
    const Point3 nDirection = nRb.rotate(bDirection);
    const double alongReference = reference.dot(nDirection);
    const double alongQuarterTurn = quarterTurn.dot(nDirection);
    if (H) {
      const double horizontalSquared =
          alongReference * alongReference + alongQuarterTurn * alongQuarterTurn;
      if (horizontalSquared > std::numeric_limits<double>::epsilon()) {
        // Gradient of the heading with respect to the rotated direction.
        const Vector3 nGradient = (alongReference * quarterTurn -
                                   alongQuarterTurn * reference) /
                                  horizontalSquared;
        // For nRb * Exp(omega), the rotated direction changes by
        // -nRb [b]x omega, so the Jacobian is (b x nRb^T g)^T. This avoids
        // forming the 3 x 3 Jacobian of the rotated direction.
        *H = bDirection.cross(nRb.unrotate(nGradient)).transpose();
      } else {
        H->setZero();
      }
    }
    return std::atan2(alongQuarterTurn, alongReference);
  }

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
    std::cout << "  measured heading: " << measured_ << "\n";
    std::cout << "  direction in body frame: "
              << bDirection_.point3().transpose() << "\n";
    std::cout << "  reference direction in nav frame: "
              << nReference_.point3().transpose() << "\n";
    std::cout << "  heading axis in nav frame: "
              << nAxis_.point3().transpose() << "\n";
    if (this->noiseModel_) this->noiseModel_->print("  noise model: ");
  }

  /// Equality up to a tolerance; headings that differ by 2 pi are equal.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const This* other = dynamic_cast<const This*>(&expected);
    return other != nullptr && Base::equals(*other, tol) &&
           std::abs(std::remainder(measured_ - other->measured_, 2.0 * M_PI)) <=
               tol &&
           bDirection_.equals(other->bDirection_, tol) &&
           nReference_.equals(other->nReference_, tol) &&
           nAxis_.equals(other->nAxis_, tol);
  }

  /// Wrapped heading error, predicted minus measured.
  Vector evaluateError(const VALUE& value,
                       OptionalMatrixType H) const override {
    double predicted;
    if constexpr (std::is_same_v<VALUE, Rot3>) {
      predicted = heading(value, H);
    } else if (H) {
      constexpr int dimension = traits<VALUE>::dimension;
      std::conditional_t<dimension == Eigen::Dynamic, Matrix,
                         Eigen::Matrix<double, 3, dimension>>
          D_rotation_value;
      const Rot3& nRb = value.rotation(D_rotation_value);
      Matrix13 D_heading_rotation;
      predicted = heading(nRb, D_heading_rotation);
      *H = D_heading_rotation * D_rotation_value;
    } else {
      predicted = heading(value.rotation());
    }
    return Vector1(std::remainder(predicted - measured_, 2.0 * M_PI));
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& boost::serialization::make_nvp(
        "NoiseModelFactor1", boost::serialization::base_object<Base>(*this));
    ar& BOOST_SERIALIZATION_NVP(measured_);
    ar& BOOST_SERIALIZATION_NVP(bDirection_);
    ar& BOOST_SERIALIZATION_NVP(nReference_);
    ar& BOOST_SERIALIZATION_NVP(nAxis_);
  }
#endif
};

template <class VALUE>
struct traits<HeadingFactor<VALUE>> : public Testable<HeadingFactor<VALUE>> {};

}  // namespace gtsam
