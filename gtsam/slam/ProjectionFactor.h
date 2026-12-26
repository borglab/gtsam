/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file ProjectionFactor.h
 * @brief Reprojection of a LANDMARK to a 2D point.
 * @author Chris Beall
 * @author Richard Roberts
 * @author Frank Dellaert
 * @author Alex Cunningham
 */

#pragma once

#include <gtsam/linear/FixedJacobianFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/nonlinear/internal/SensorMount.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <optional>

namespace gtsam {

  /**
   * Non-linear factor for a constraint derived from a 2D measurement. 
   * Calibration and sensor pose can be constants or keys.
   * The main building block for visual SLAM.
   * @ingroup slam
   */
  template <class POSE = Pose3, class LANDMARK = Point3,
            class CALIBRATION = Cal3_S2>
  class GenericProjectionFactor
      : public NoiseModelFactorT<Vector2, POSE, LANDMARK> {
  protected:

    // Keep a copy of measurement and calibration for I/O
    Point2 measured_;                    ///< 2D measurement
    std::shared_ptr<CALIBRATION> K_;  ///< shared pointer to calibration object
    std::optional<POSE> body_P_sensor_; ///< The pose of the sensor in the body frame

    // verbosity handling for Cheirality Exceptions
    bool throwCheirality_; ///< If true, rethrows Cheirality exceptions (default: false)
    bool verboseCheirality_; ///< If true, prints text for Cheirality exceptions (default: false)

  public:

    /// shorthand for base class type
    typedef NoiseModelFactorT<Vector2, POSE, LANDMARK> Base;

    // Provide access to the Matrix& version of evaluateError:
    using Base::evaluateError;

    /// shorthand for this class
    typedef GenericProjectionFactor<POSE, LANDMARK, CALIBRATION> This;

    /// shorthand for a smart pointer to a factor
    typedef std::shared_ptr<This> shared_ptr;

    /// Default constructor
    GenericProjectionFactor() :
        measured_(0, 0), throwCheirality_(false), verboseCheirality_(false) {
    }

    /**
     * Constructor
     * TODO: Mark argument order standard (keys, measurement, parameters)
     * @param measured is the 2 dimensional location of point in image (the measurement)
     * @param model is the standard deviation
     * @param poseKey is the index of the camera
     * @param pointKey is the index of the landmark
     * @param K shared pointer to the constant calibration
     * @param body_P_sensor is the transform from body to sensor frame (default identity)
     */
    GenericProjectionFactor(const Point2& measured, const SharedNoiseModel& model,
        Key poseKey, Key pointKey, const std::shared_ptr<CALIBRATION>& K,
        std::optional<POSE> body_P_sensor = {}) :
          Base(model, poseKey, pointKey), measured_(measured), K_(K), body_P_sensor_(body_P_sensor),
          throwCheirality_(false), verboseCheirality_(false) {}

    /**
     * Constructor with exception-handling flags
     * TODO: Mark argument order standard (keys, measurement, parameters)
     * @param measured is the 2 dimensional location of point in image (the measurement)
     * @param model is the standard deviation
     * @param poseKey is the index of the camera
     * @param pointKey is the index of the landmark
     * @param K shared pointer to the constant calibration
     * @param throwCheirality determines whether Cheirality exceptions are rethrown
     * @param verboseCheirality determines whether exceptions are printed for Cheirality
     * @param body_P_sensor is the transform from body to sensor frame  (default identity)
     */
    GenericProjectionFactor(const Point2& measured, const SharedNoiseModel& model,
        Key poseKey, Key pointKey, const std::shared_ptr<CALIBRATION>& K,
        bool throwCheirality, bool verboseCheirality,
        std::optional<POSE> body_P_sensor = {}) :
          Base(model, poseKey, pointKey), measured_(measured), K_(K), body_P_sensor_(body_P_sensor),
          throwCheirality_(throwCheirality), verboseCheirality_(verboseCheirality) {}

    /// Estimate a shared body-to-camera transform with fixed intrinsics.
    GenericProjectionFactor(const Point2& measured, const SharedNoiseModel& model,
        Key poseKey, Key pointKey, const std::shared_ptr<CALIBRATION>& K, Key sensorKey)
        : GenericProjectionFactor(measured, model, poseKey, pointKey, K) {
      if (!K) throw std::invalid_argument("Missing camera calibration");
      this->keys_.push_back(sensorKey);
    }

    /// Estimate camera intrinsics, optionally with a fixed sensor transform.
    GenericProjectionFactor(const Point2& measured, const SharedNoiseModel& model,
        Key poseKey, Key pointKey, Key calibrationKey, std::optional<POSE> sensor = {})
        : GenericProjectionFactor(measured, model, poseKey, pointKey,
                                  std::shared_ptr<CALIBRATION>(), sensor) {
      this->keys_.push_back(calibrationKey);
    }

    /// Estimate both intrinsics and the sensor transform.
    GenericProjectionFactor(const Point2& measured, const SharedNoiseModel& model,
        Key poseKey, Key pointKey, Key calibrationKey, Key sensorKey)
        : GenericProjectionFactor(measured, model, poseKey, pointKey, calibrationKey) {
      this->keys_.push_back(sensorKey);
    }

    /** Virtual destructor */
    ~GenericProjectionFactor() override {}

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
      std::cout << s << "GenericProjectionFactor, z = ";
      traits<Point2>::Print(measured_);
      if(this->body_P_sensor_)
        this->body_P_sensor_->print("  sensor pose in body frame: ");
      Base::print("", keyFormatter);
    }

    /// equals
    bool equals(const NonlinearFactor& p, double tol = 1e-9) const override {
      const This *e = dynamic_cast<const This*>(&p);
      return e
          && Base::equals(p, tol)
          && traits<Point2>::Equals(this->measured_, e->measured_, tol)
          && ((!K_ && !e->K_) || (K_ && e->K_ && K_->equals(*e->K_, tol)))
          && ((!body_P_sensor_ && !e->body_P_sensor_) || (body_P_sensor_ && e->body_P_sensor_ && body_P_sensor_->equals(*e->body_P_sensor_)));
    }

    /// Evaluate error h(x)-z and optionally derivatives
    Vector2 evaluateError(const Pose3& pose, const Point3& point,
                          OptionalMatrixType H1,
                          OptionalMatrixType H2) const override {
      if (this->size() != 2 || !K_)
        throw std::logic_error("Use unwhitenedError(Values) for keyed calibration");
      return project(pose, point, *K_, body_P_sensor_ ? &*body_P_sensor_ : nullptr,
                     H1, H2, nullptr, nullptr);
    }

    using NoiseModelFactor::unwhitenedError;
    Vector unwhitenedError(const Values& values, OptionalMatrixVecType H = nullptr) const override {
      if (this->size() == 2) return Base::unwhitenedError(values, H);
      if (!this->active(values)) return Vector2::Zero();
      const KeyVector& keys = this->keys_;
      const auto& calibration = K_ ? *K_ : values.at(keys[2]).cast<CALIBRATION>();
      const bool estimateSensor = keys.size() > (K_ ? 2u : 3u);
      const POSE* sensor = estimateSensor ? &values.at(keys.back()).cast<POSE>() :
          (body_P_sensor_ ? &*body_P_sensor_ : nullptr);
      return project(values.at<POSE>(keys[0]), values.at<LANDMARK>(keys[1]),
                     calibration, sensor, H ? &(*H)[0] : nullptr, H ? &(*H)[1] : nullptr,
                     H && !K_ ? &(*H)[2] : nullptr, H && estimateSensor ? &H->back() : nullptr);
    }

    std::shared_ptr<GaussianFactor> linearize(const Values& values) const override {
      // Only the original two-key case has the fixed Jacobian block layout.
      if (this->size() == 2) return Base::linearize(values);
      return NoiseModelFactor::linearize(values);
    }

   private:
    Vector2 project(const POSE& pose, const LANDMARK& point, const CALIBRATION& calibration,
                    const POSE* sensor, OptionalMatrixType H1, OptionalMatrixType H2,
                    OptionalMatrixType Hcal, OptionalMatrixType Hsensor) const {
      try {
        return internal::mountedError(pose, sensor, H1, Hsensor,
            [&](const POSE& cameraPose, Matrix* D) -> Vector2 {
              const PinholeCamera<CALIBRATION> camera(cameraPose, calibration);
              return camera.project(point, D, H2, Hcal) - measured_;
            });
      } catch (CheiralityException& e) {
        if (H1) *H1 = Matrix::Zero(2,6);
        if (H2) *H2 = Matrix::Zero(2,3);
        if (Hsensor) *Hsensor = Matrix::Zero(2,6);
        if (Hcal) {
          Hcal->setZero(2, traits<CALIBRATION>::dimension);
          Hcal->col(0).setConstant(2.);
        }
        if (verboseCheirality_)
          std::cout << e.what() << ": Landmark "<< DefaultKeyFormatter(this->key2()) <<
              " moved behind camera " << DefaultKeyFormatter(this->key1()) << std::endl;
        if (throwCheirality_)
          throw CheiralityException(this->key2());
      }
      return Vector2::Constant(2.0 * calibration.fx());
    }

   public:
    /** return the measurement */
    const Point2& measured() const {
      return measured_;
    }

    /** Return the fixed calibration, or nullptr when it is a key. */
    const std::shared_ptr<CALIBRATION> calibration() const {
      return K_;
    }

    /** return the (optional) sensor pose with respect to the vehicle frame */
    const std::optional<POSE>& body_P_sensor() const {
      return body_P_sensor_;
    }

    /** return verbosity */
    inline bool verboseCheirality() const { return verboseCheirality_; }

    /** return flag for throwing cheirality exceptions */
    inline bool throwCheirality() const { return throwCheirality_; }

  private:

#if GTSAM_ENABLE_BOOST_SERIALIZATION    ///
    /// Serialization function
    friend class boost::serialization::access;
    template<class ARCHIVE>
    void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
      ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
      ar & BOOST_SERIALIZATION_NVP(measured_);
      ar & BOOST_SERIALIZATION_NVP(K_);
      ar & BOOST_SERIALIZATION_NVP(body_P_sensor_);
      ar & BOOST_SERIALIZATION_NVP(throwCheirality_);
      ar & BOOST_SERIALIZATION_NVP(verboseCheirality_);
    }
#endif
};

  /// traits
  template<class POSE, class LANDMARK, class CALIBRATION>
  struct traits<GenericProjectionFactor<POSE, LANDMARK, CALIBRATION> > :
      public Testable<GenericProjectionFactor<POSE, LANDMARK, CALIBRATION> > {
  };

} // \ namespace gtsam
