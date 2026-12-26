/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    StereoFactor.h
 * @brief   A non-linear factor for stereo measurements
 * @author  Alireza Fathi
 * @author  Chris Beall
 */

#pragma once

#include <gtsam/base/MatrixConstants.h>
#include <gtsam/geometry/StereoCamera.h>
#include <gtsam/linear/FixedJacobianFactor.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/internal/SensorMount.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>

namespace gtsam {

/**
 * A Generic Stereo Factor
 * @ingroup slam
 */
template<class POSE, class LANDMARK>
class GenericStereoFactor
    : public NoiseModelFactorT<Vector3, POSE, LANDMARK> {
private:

  // Keep a copy of measurement and calibration for I/O
  StereoPoint2 measured_;                      ///< the measurement
  Cal3_S2Stereo::shared_ptr K_;                ///< shared pointer to calibration
  std::optional<POSE> body_P_sensor_;        ///< The pose of the sensor in the body frame

  // verbosity handling for Cheirality Exceptions
  bool throwCheirality_;                       ///< If true, rethrows Cheirality exceptions (default: false)
  bool verboseCheirality_;                     ///< If true, prints text for Cheirality exceptions (default: false)

public:

  // shorthand for base class type
  typedef NoiseModelFactorT<Vector3, POSE, LANDMARK> Base;  ///< base class
  typedef GenericStereoFactor<POSE, LANDMARK> This;           ///< typedef for this class (with templates)
  typedef std::shared_ptr<GenericStereoFactor> shared_ptr;  ///< typedef for shared pointer to this object
  typedef POSE CamPose;                                       ///< typedef for Pose Lie Value type

  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /**
   * Default constructor
   */
  GenericStereoFactor() : K_(new Cal3_S2Stereo(444, 555, 666, 777, 888, 1.0)),
      throwCheirality_(false), verboseCheirality_(false) {}

  /**
   * Constructor
   * @param measured is the Stereo Point measurement (u_l, u_r, v). v will be identical for left & right for rectified stereo pair
   * @param model is the noise model in on the measurement
   * @param poseKey the pose variable key
   * @param landmarkKey the landmark variable key
   * @param K the constant calibration
   * @param body_P_sensor is the transform from body to sensor frame (default identity)
   */
  GenericStereoFactor(const StereoPoint2& measured, const SharedNoiseModel& model,
      Key poseKey, Key landmarkKey, const Cal3_S2Stereo::shared_ptr& K,
      std::optional<POSE> body_P_sensor = {}) :
    Base(model, poseKey, landmarkKey), measured_(measured), K_(K), body_P_sensor_(body_P_sensor),
    throwCheirality_(false), verboseCheirality_(false) {}

  /**
   * Constructor with exception-handling flags
   * @param measured is the Stereo Point measurement (u_l, u_r, v). v will be identical for left & right for rectified stereo pair
   * @param model is the noise model in on the measurement
   * @param poseKey the pose variable key
   * @param landmarkKey the landmark variable key
   * @param K the constant calibration
   * @param throwCheirality determines whether Cheirality exceptions are rethrown
   * @param verboseCheirality determines whether exceptions are printed for Cheirality
   * @param body_P_sensor is the transform from body to sensor frame  (default identity)
   */
  GenericStereoFactor(const StereoPoint2& measured, const SharedNoiseModel& model,
      Key poseKey, Key landmarkKey, const Cal3_S2Stereo::shared_ptr& K,
      bool throwCheirality, bool verboseCheirality,
      std::optional<POSE> body_P_sensor = {}) :
    Base(model, poseKey, landmarkKey), measured_(measured), K_(K), body_P_sensor_(body_P_sensor),
    throwCheirality_(throwCheirality), verboseCheirality_(verboseCheirality) {}

  /** Virtual destructor */
  /// Share the camera pose in the body across stereo observations.
  GenericStereoFactor(const StereoPoint2& measured, const SharedNoiseModel& model,
                      Key poseKey, Key landmarkKey, const Cal3_S2Stereo::shared_ptr& K,
                      Key sensorKey)
      : GenericStereoFactor(measured, model, poseKey, landmarkKey, K) {
    this->keys_.push_back(sensorKey);
  }

  GenericStereoFactor(const StereoPoint2& measured, const SharedNoiseModel& model,
                      Key poseKey, Key landmarkKey, Key calibrationKey,
                      std::optional<POSE> mount = {})
      : GenericStereoFactor(measured, model, poseKey, landmarkKey, Cal3_S2Stereo::shared_ptr(), mount) {
    this->keys_.push_back(calibrationKey);
  }

  GenericStereoFactor(const StereoPoint2& measured, const SharedNoiseModel& model,
                      Key poseKey, Key landmarkKey, Key calibrationKey, Key sensorKey)
      : GenericStereoFactor(measured, model, poseKey, landmarkKey, calibrationKey) {
    this->keys_.push_back(sensorKey);
  }

 private:
  internal::SensorExpression<Vector3> residual_;

 public:
  using NoiseModelFactor::unwhitenedError;
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    if (this->size() == 2) return Base::unwhitenedError(values, H);
    if (!this->active(values)) return Vector3::Zero();
    return residual_.evaluate(values, this->keys_, H, [&] {
      return internal::cameraExpression<Vector3, LANDMARK>(
          this->keys_, body_P_sensor_, K_,
          [model =
               This(measured_, this->noiseModel_, this->keys_[0],
                    this->keys_[1], K_, throwCheirality_, verboseCheirality_)](
              const POSE& pose, const LANDMARK& point, const Cal3_S2Stereo& K,
              Matrix* A, Matrix* B, Matrix* C) {
            return model.project(
                pose, point,
                model.K_ ? model.K_ : std::make_shared<Cal3_S2Stereo>(K),
                nullptr, A, B, C);
          });
    });
  }

  std::shared_ptr<GaussianFactor> linearize(const Values& values) const override {
    if (this->size() == 2) return Base::linearize(values);
    return NoiseModelFactor::linearize(values);
  }

  ~GenericStereoFactor() override {}

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this))); }

  /**
   * print
   * @param s optional string naming the factor
   * @param keyFormatter optional formatter useful for printing Symbols
   */
  void print(const std::string& s = "", const KeyFormatter& keyFormatter = DefaultKeyFormatter) const override {
    Base::print(s, keyFormatter);
    measured_.print(s + ".z");
    if(this->body_P_sensor_)
      this->body_P_sensor_->print("  sensor pose in body frame: ");
  }

  /**
   * equals
   */
  bool equals(const NonlinearFactor& f, double tol = 1e-9) const override {
    const GenericStereoFactor* e = dynamic_cast<const GenericStereoFactor*> (&f);
    return e
        && Base::equals(f)
        && measured_.equals(e->measured_, tol)
        && ((!K_ && !e->K_) || (K_ && e->K_ && K_->equals(*e->K_, tol)))
        && ((!body_P_sensor_ && !e->body_P_sensor_) || (body_P_sensor_ && e->body_P_sensor_ && body_P_sensor_->equals(*e->body_P_sensor_)));
  }

  /** h(x)-z */
  Vector3 evaluateError(const Pose3& pose, const Point3& point,
                        OptionalMatrixType H1,
                        OptionalMatrixType H2) const override {
    if (this->size() != 2 || !K_)
      throw std::logic_error("Use unwhitenedError(Values) for keyed calibration");
    return project(pose, point, K_, body_P_sensor_ ? &*body_P_sensor_ : nullptr,
                   H1, H2, nullptr);
  }

 private:
  Vector3 project(const POSE& pose, const LANDMARK& point,
                  const Cal3_S2Stereo::shared_ptr& K, const POSE* mount,
                  Matrix* H1, Matrix* H2, Matrix* Hcal) const {
    try {
      return internal::mountedError(pose, mount, H1,
          [&](const POSE& sensor, Matrix* D) -> Vector3 {
            const auto pixel = StereoCamera(sensor, K).project2(point, D, H2);
            if (Hcal) {
              // StereoCamera uses rectified images and ignores skew.
              const auto q = sensor.transformTo(point);
              const double d = 1. / q.z();
              Hcal->resize(3, 6);
              *Hcal << q.x()*d, 0., 0., 1., 0., 0.,
                       (q.x()-K->baseline())*d, 0., 0., 1., 0., -K->fx()*d,
                       0., q.y()*d, 0., 0., 1., 0.;
            }
            return (pixel - measured_).vector();
          });
    } catch(StereoCheiralityException& e) {
      if (H1) *H1 = Matrix::Zero(3,6);
      if (H2) *H2 = Z_3x3;
      if (Hcal) {
        Hcal->setZero(3, 6);
        Hcal->col(0).setConstant(2.);
      }
      if (verboseCheirality_)
      std::cout << e.what() << ": Landmark "<< DefaultKeyFormatter(this->key2()) <<
          " moved behind camera " << DefaultKeyFormatter(this->key1()) << std::endl;
      if (throwCheirality_)
        throw StereoCheiralityException(this->key2());
    }
    return Vector3::Constant(2.0 * K->fx());
  }

 public:
  /** return the measured */
  const StereoPoint2& measured() const {
    return measured_;
  }

  /** return the calibration object */
  inline const Cal3_S2Stereo::shared_ptr calibration() const {
    return K_;
  }

  /** return verbosity */
  inline bool verboseCheirality() const { return verboseCheirality_; }

  /** return flag for throwing cheirality exceptions */
  inline bool throwCheirality() const { return throwCheirality_; }

  /** return the (optional) sensor pose with respect to the vehicle frame */
  const std::optional<POSE>& body_P_sensor() const {
    return body_P_sensor_;
  }

private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /** Serialization function */
  friend class boost::serialization::access;
  template<class Archive>
  void serialize(Archive & ar, const unsigned int /*version*/) {
    // NoiseModelFactor2 instead of NoiseModelFactorN for backward compatibility
    ar & boost::serialization::make_nvp("NoiseModelFactor2",
        boost::serialization::base_object<Base>(*this));
    ar & BOOST_SERIALIZATION_NVP(measured_);
    ar & BOOST_SERIALIZATION_NVP(K_);
    ar & BOOST_SERIALIZATION_NVP(body_P_sensor_);
    ar & BOOST_SERIALIZATION_NVP(throwCheirality_);
    ar & BOOST_SERIALIZATION_NVP(verboseCheirality_);
  }
#endif
};

/// traits
template<class T1, class T2>
struct traits<GenericStereoFactor<T1, T2> > : public Testable<GenericStereoFactor<T1, T2> > {};

} // \ namespace gtsam
