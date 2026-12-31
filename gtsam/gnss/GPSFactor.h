/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   GPSFactor.h
 *  @author Frank Dellaert
 *  @brief  Header file for GPS factor
 *  @date   January 22, 2014
 **/
#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <iostream>
#include <stdexcept>
#include <type_traits>

namespace gtsam {
namespace internal {

/// Common position-fix model for a Pose3 or NavState in a Cartesian frame.
template <class State>
class GPSFactorBase : public NoiseModelFactor {
 private:
  Point3 nT_ = Point3::Zero();
  Point3 bL_ = Point3::Zero();

 public:
  /// Default constructor for serialization only.
  GPSFactorBase() = default;

  /**
   * Observe the body origin.
   * @param key Body state in the navigation frame.
   * @param gpsIn Measured antenna position in navigation coordinates [m].
   * @param model Position noise in navigation coordinates [m].
   */
  GPSFactorBase(Key key, const Point3& gpsIn, const SharedNoiseModel& model)
      : GPSFactorBase(key, gpsIn, Point3::Zero(), model) {}

  /**
   * Observe an antenna at a known offset.
   * @param key Body state in the navigation frame.
   * @param gpsIn Measured antenna position in navigation coordinates [m].
   * @param leverArm Body origin to antenna in body coordinates [m].
   * @param model Position noise in navigation coordinates [m].
   */
  GPSFactorBase(Key key, const Point3& gpsIn, const Point3& leverArm,
                const SharedNoiseModel& model)
      : NoiseModelFactor(model, KeyVector{key}), nT_(gpsIn), bL_(leverArm) {}

  /**
   * Estimate an antenna offset, optionally shared across epochs.
   * @param key Body state in the navigation frame.
   * @param gpsIn Measured antenna position in navigation coordinates [m].
   * @param leverArmKey Key of the body-frame Point3 offset [m].
   * @param model Position noise in navigation coordinates [m].
   * @throws std::invalid_argument if the two keys coincide.
   */
  GPSFactorBase(Key key, const Point3& gpsIn, Key leverArmKey,
                const SharedNoiseModel& model)
      : NoiseModelFactor(model, KeyVector{key, leverArmKey}), nT_(gpsIn) {
    if (key == leverArmKey)
      throw std::invalid_argument("Duplicate factor input");
  }

  /// One-based key lookup. The second key exists only for an estimated arm.
  template <int I = 1>
  Key key() const {
    static_assert(I == 1 || I == 2, "GPS keys are one-based");
    return keys_.at(I - 1);
  }
  Key key1() const { return key<1>(); }
  Key key2() const { return key<2>(); }

  /// Measured antenna position in navigation coordinates [m].
  const Point3& measurementIn() const { return nT_; }

  /// Fixed body-frame offset [m]. A keyed offset must be read from Values.
  const Point3& leverArm() const {
    if (size() == 2) throw std::logic_error("GPS lever arm is estimated");
    return bL_;
  }

  using StateJacobian = OptionalJacobian<3, traits<State>::dimension>;

  /// Evaluate a fixed offset, including the zero-offset case.
  Vector evaluateError(const State& nTb, StateJacobian H = nullptr) const {
    return evaluateError(nTb, leverArm(), H);
  }

  /// Evaluate the antenna position and derivatives for a supplied offset.
  Vector3 evaluateError(const State& nTb, const Point3& leverArm,
                        StateJacobian H1 = nullptr,
                        OptionalJacobian<3, 3> H2 = nullptr) const {
    if constexpr (std::is_same_v<State, Pose3>) {
      return nTb.transformFrom(leverArm, H1, H2) - nT_;
    } else {
      if (H1) H1->template rightCols<3>().setZero();
      return nTb.pose().transformFrom(leverArm, H1.template cols<6>(0), H2) -
             nT_;
    }
  }

  // Disambiguate Jacobian matrices from the Point3 lever arm.
  Vector evaluateError(const State& nTb, Matrix& H) const {
    return evaluateError(nTb, StateJacobian(H));
  }
  Vector evaluateError(const State& nTb,
                       typename StateJacobian::Jacobian& H) const {
    return evaluateError(nTb, StateJacobian(H));
  }

  using NoiseModelFactor::unwhitenedError;
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    if (!active(values)) return Vector::Zero(dim());
    if (H && H->size() != size())
      throw std::invalid_argument("GPS Jacobian count must match keys");
    const State& state = values.at<State>(key1());
    const bool estimateArm = size() == 2;
    const Point3& arm = estimateArm ? values.at<Point3>(key2()) : bL_;
    return evaluateError(state, arm, H ? &(*H)[0] : nullptr,
                         H && estimateArm ? &(*H)[1] : nullptr);
  }

  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other = dynamic_cast<const GPSFactorBase*>(&expected);
    return other && NoiseModelFactor::equals(expected, tol) &&
           traits<Point3>::Equals(nT_, other->nT_, tol) &&
           traits<Point3>::Equals(bL_, other->bL_, tol);
  }

  void print(
      const std::string& s = "",
      const KeyFormatter& keyFormatter = DefaultKeyFormatter) const override {
    const char* name =
        std::is_same_v<State, Pose3> ? "GPSFactor" : "GPSFactor2";
    NoiseModelFactor::print(s + name, keyFormatter);
    std::cout << "  GPS measurement: " << nT_.transpose() << "\n";
    if (size() == 1) std::cout << "  Lever arm: " << bL_.transpose() << "\n";
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
 private:
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(NoiseModelFactor);
    ar& BOOST_SERIALIZATION_NVP(nT_);
    ar& BOOST_SERIALIZATION_NVP(bL_);
  }
#endif
};
}  // namespace internal

/**
 * Prior on antenna position in a Cartesian navigation frame, for a Pose3.
 * The measurement and its noise are in meters in the same frame:
 * - ENU: East-North-Up at a local origin.
 * - NED: North-East-Down at a local origin.
 * - ECEF: Earth-centered Earth-fixed, origin at Earth's center.
 *
 * Use GeographicLib to convert geographic latitude, longitude and height to
 * Cartesian coordinates before constructing the factor.
 *
 * The lever arm is the position of the GPS antenna in the body frame.
 * Omit it to observe the body origin, supply a known Point3 offset, or
 * supply a key to estimate the offset. A nonzero lever arm makes the
 * predicted antenna position depend on both position and attitude, accounting
 * for the displacement while turning. A single position fix does not
 * independently constrain all attitude components.
 * @ingroup gnss
 */
class GTSAM_EXPORT GPSFactor : public internal::GPSFactorBase<Pose3> {
  using Base = internal::GPSFactorBase<Pose3>;

 public:
  using Base::Base;
  using This = GPSFactor;
  using shared_ptr = std::shared_ptr<This>;

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  /**
   *  Convenience function to estimate state at time t, given two GPS
   *  readings (in local NED Cartesian frame) bracketing t
   *  Assumes roll is zero, calculates yaw and pitch from NED1->NED2 vector.
   */
  static std::pair<Pose3, Vector3> EstimateState(double t1, const Point3& NED1,
                                                 double t2, const Point3& NED2,
                                                 double timestamp);

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
  }
#endif
};

template <>
struct traits<GPSFactor> : public Testable<GPSFactor> {};

/**
 * NavState version of GPSFactor, with a zero, known or estimated lever arm.
 * The Cartesian measurement, noise and body-frame antenna offset follow
 * the same conventions as GPSFactor. The position fix depends on the pose
 * part of the NavState, not its velocity.
 * @ingroup gnss
 */
class GTSAM_EXPORT GPSFactor2 : public internal::GPSFactorBase<NavState> {
  using Base = internal::GPSFactorBase<NavState>;

 public:
  using Base::Base;
  using This = GPSFactor2;
  using shared_ptr = std::shared_ptr<This>;

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
  }
#endif
};

template <>
struct traits<GPSFactor2> : public Testable<GPSFactor2> {};

// Legacy C++ constructors, retained only when 4.3 deprecations are enabled.
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated Use GPSFactor(key, gpsIn, leverArm, model).
class GTSAM_EXPORT GPSFactorArm : public GPSFactor {
 public:
  using This = GPSFactorArm;
  using shared_ptr = std::shared_ptr<This>;
  GPSFactorArm() = default;
  GPSFactorArm(Key key, const Point3& gpsIn, const Point3& leverArm,
               const SharedNoiseModel& model)
      : GPSFactor(key, gpsIn, leverArm, model) {}

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(GPSFactor);
  }
#endif
};

template <>
struct traits<GPSFactorArm> : public Testable<GPSFactorArm> {};

/// @deprecated Use GPSFactor(key1, gpsIn, key2, model).
class GTSAM_EXPORT GPSFactorArmCalib : public GPSFactor {
 public:
  using This = GPSFactorArmCalib;
  using shared_ptr = std::shared_ptr<This>;
  GPSFactorArmCalib() = default;
  GPSFactorArmCalib(Key key1, Key key2, const Point3& gpsIn,
                    const SharedNoiseModel& model)
      : GPSFactor(key1, gpsIn, key2, model) {}

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(GPSFactor);
  }
#endif
};

template <>
struct traits<GPSFactorArmCalib> : public Testable<GPSFactorArmCalib> {};

/// @deprecated Use GPSFactor2(key, gpsIn, leverArm, model).
class GTSAM_EXPORT GPSFactor2Arm : public GPSFactor2 {
 public:
  using This = GPSFactor2Arm;
  using shared_ptr = std::shared_ptr<This>;
  GPSFactor2Arm() = default;
  GPSFactor2Arm(Key key, const Point3& gpsIn, const Point3& leverArm,
                const SharedNoiseModel& model)
      : GPSFactor2(key, gpsIn, leverArm, model) {}

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(GPSFactor2);
  }
#endif
};

template <>
struct traits<GPSFactor2Arm> : public Testable<GPSFactor2Arm> {};

/// @deprecated Use GPSFactor2(key1, gpsIn, key2, model).
class GTSAM_EXPORT GPSFactor2ArmCalib : public GPSFactor2 {
 public:
  using This = GPSFactor2ArmCalib;
  using shared_ptr = std::shared_ptr<This>;
  GPSFactor2ArmCalib() = default;
  GPSFactor2ArmCalib(Key key1, Key key2, const Point3& gpsIn,
                     const SharedNoiseModel& model)
      : GPSFactor2(key1, gpsIn, key2, model) {}

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(GPSFactor2);
  }
#endif
};

template <>
struct traits<GPSFactor2ArmCalib> : public Testable<GPSFactor2ArmCalib> {};

#endif  // GTSAM_ALLOW_DEPRECATED_SINCE_V43

}  // namespace gtsam
