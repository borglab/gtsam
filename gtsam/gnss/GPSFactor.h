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

  /// Evaluate a fixed offset, including the zero-offset case.
  Vector evaluateError(const State& nTb) const {
    return evaluateError(nTb, nullptr);
  }
  Vector evaluateError(const State& nTb, OptionalMatrixType H) const {
    return evaluateError(nTb, leverArm(), H);
  }
  Vector evaluateError(const State& nTb, Matrix& H) const {
    return evaluateError(nTb, &H);
  }

  /// Evaluate the antenna position and derivatives for a supplied offset.
  Vector3 evaluateError(const State& nTb, const Point3& leverArm) const {
    return evaluateError(nTb, leverArm, nullptr);
  }
  Vector3 evaluateError(const State& nTb, const Point3& leverArm,
                        OptionalMatrixType H1,
                        OptionalMatrixType H2 = nullptr) const {
    if constexpr (std::is_same_v<State, Pose3>) {
      return nTb.transformFrom(leverArm, H1, H2) - nT_;
    } else {
      Matrix36 Hpose;
      const Point3 antenna =
          nTb.pose().transformFrom(leverArm, H1 ? &Hpose : nullptr, H2);
      if (H1) {
        H1->resize(3, 9);
        *H1 << Hpose, Matrix3::Zero();
      }
      return antenna - nT_;
    }
  }
  Vector3 evaluateError(const State& nTb, const Point3& leverArm,
                        Matrix& H1) const {
    return evaluateError(nTb, leverArm, &H1);
  }
  Vector3 evaluateError(const State& nTb, const Point3& leverArm, Matrix& H1,
                        Matrix& H2) const {
    return evaluateError(nTb, leverArm, &H1, &H2);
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
 protected:
  // Preserve the original nesting of NoiseModelFactor under the typed base.
  template <class Archive, class Derived>
  void serializeGPS(Archive& ar, Derived& factor, const char* tag,
                    bool hasArm) {
    ar& boost::serialization::make_nvp(
        tag, boost::serialization::base_object<GPSFactorBase>(factor));
    ar& BOOST_SERIALIZATION_NVP(nT_);
    if (hasArm) ar& BOOST_SERIALIZATION_NVP(bL_);
  }

 private:
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(NoiseModelFactor);
  }
#endif
};
}  // namespace internal

/// Cartesian antenna position fix on a Pose3 with a fixed or keyed lever arm.
class GTSAM_EXPORT GPSFactor : public internal::GPSFactorBase<Pose3> {
 public:
  using GPSFactorBase::GPSFactorBase;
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
  void serialize(Archive& ar, unsigned int version) {
    serializeGPS(ar, *this, "NoiseModelFactor1", version > 0);
  }
#endif
};

template <>
struct traits<GPSFactor> : public Testable<GPSFactor> {};

/// Cartesian antenna position fix on a NavState with a fixed or keyed lever
/// arm.
class GTSAM_EXPORT GPSFactor2 : public internal::GPSFactorBase<NavState> {
 public:
  using GPSFactorBase::GPSFactorBase;
  using This = GPSFactor2;
  using shared_ptr = std::shared_ptr<This>;

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int version) {
    serializeGPS(ar, *this, "NoiseModelFactor1", version > 0);
  }
#endif
};

template <>
struct traits<GPSFactor2> : public Testable<GPSFactor2> {};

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
    serializeGPS(ar, *this, "NoiseModelFactor1", true);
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
    serializeGPS(ar, *this, "NoiseModelFactor2", false);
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
    serializeGPS(ar, *this, "NoiseModelFactor1", true);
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
    serializeGPS(ar, *this, "NoiseModelFactor2", false);
  }
#endif
};

template <>
struct traits<GPSFactor2ArmCalib> : public Testable<GPSFactor2ArmCalib> {};

#endif

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::GPSFactor, 1)
BOOST_CLASS_VERSION(gtsam::GPSFactor2, 1)
#endif
