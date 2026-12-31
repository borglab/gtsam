/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file  ImuFactor.h
 *  @author Luca Carlone
 *  @author Stephen Williams
 *  @author Richard Roberts
 *  @author Vadim Indelman
 *  @author David Jensen
 *  @author Frank Dellaert
 **/

#pragma once

/* GTSAM includes */
#include <gtsam/base/debug.h>
#include <gtsam/linear/FixedJacobianFactor.h>
#include <gtsam/navigation/LieGroupPreintegration.h>
#include <gtsam/navigation/ManifoldPreintegration.h>
#include <gtsam/navigation/TangentPreintegration.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <stdexcept>
#include <type_traits>  // For std::is_same, std::enable_if
#include <utility>      // For std::declval

namespace gtsam {

// Determine default preintegration backend
#ifdef GTSAM_LIEGROUP_PREINTEGRATION
typedef LieGroupPreintegration DefaultPreintegrationType;
#elif defined(GTSAM_TANGENT_PREINTEGRATION)
typedef TangentPreintegration DefaultPreintegrationType;
#else
typedef ManifoldPreintegration DefaultPreintegrationType;
#endif

/*
 * If you are using the factor, please cite:
 * Christian Forster, Luca Carlone, Frank Dellaert, and Davide Scaramuzza,
 * "On-Manifold Preintegration for Real-Time Visual-Inertial Odometry", IEEE
 * Transactions on Robotics, 2017.
 *
 * REFERENCES:
 * [1] G.S. Chirikjian, "Stochastic Models, Information Theory, and Lie Groups",
 *     Volume 2, 2008.
 * [2] T. Lupton and S.Sukkarieh, "Visual-Inertial-Aided Navigation for
 *     High-Dynamic Motion in Built Environments Without Initial Conditions",
 *     TRO, 28(1):61-76, 2012.
 * [3] L. Carlone, S. Williams, R. Roberts, "Preintegrated IMU factor:
 *     Computation of the Jacobian Matrices", Tech. Report, 2013.
 *     Available in this repo as "PreintegratedIMUJacobians.pdf".
 * [4] C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza, "IMU Preintegration
 * on Manifold for Efficient Visual-Inertial Maximum-a-Posteriori Estimation",
 *     Robotics: Science and Systems (RSS), 2015.
 */

namespace internal {
/// Detects backends that append a consecutive interval with mergeWith.
template <class Backend, class = void>
struct HasIntervalMerge : std::false_type {};

template <class Backend>
struct HasIntervalMerge<
    Backend, std::void_t<decltype(std::declval<Backend&>().mergeWith(
                 std::declval<const Backend&>(), std::declval<Matrix9*>(),
                 std::declval<Matrix9*>()))>> : std::true_type {};
}  // namespace internal

/**
 * PreintegratedImuMeasurements accumulates (integrates) the IMU measurements
 * (rotation rates and accelerations) and the corresponding covariance matrix.
 * The measurements are then used to build the Preintegrated IMU factor.
 * Integration is done incrementally (ideally, one integrates the measurement
 * as soon as it is received from the IMU) so as to avoid costly integration
 * at time of factor construction.
 *
 * @ingroup navigation
 */
template <class PreintegrationType>
class GTSAM_EXPORT PreintegratedImuMeasurementsT: public PreintegrationType {
 
  template <class PIM> friend class ImuFactorT;
  template <class PIM> friend class ImuFactor2T;

protected:

  Matrix9 preintMeasCov_; ///< COVARIANCE OF: [PreintROTATION PreintPOSITION PreintVELOCITY]
  ///< (first-order propagation from *measurementCovariance*).

public:

  /// Default constructor with default preintegration parameters.
  PreintegratedImuMeasurementsT()
      : PreintegratedImuMeasurementsT(
            std::make_shared<PreintegrationParams>()) {}

 /**
   *  Constructor, initializes the class with no measurements
   *  @param p       Parameters, typically fixed in a single application
   *  @param biasHat Current estimate of acceleration and rotation rate biases
   */
  PreintegratedImuMeasurementsT(const std::shared_ptr<PreintegrationParams>& p,
      const imuBias::ConstantBias& biasHat = imuBias::ConstantBias()) :
      PreintegrationType(p, biasHat) {
    this->resetIntegration();
  }

/**
  *  Construct preintegrated directly from members: base class and preintMeasCov
  *  @param base               PreintegrationType instance
  *  @param preintMeasCov      Covariance matrix used in noise model.
  */
  PreintegratedImuMeasurementsT(const PreintegrationType& base, const Matrix9& preintMeasCov)
     : PreintegrationType(base),
       preintMeasCov_(preintMeasCov) {
    this->PreintegrationType::resetIntegration();
  }
 
  /// Virtual destructor
  ~PreintegratedImuMeasurementsT() override {
  }

  /// print
  void print(const std::string& s = "Preintegrated Measurements:") const override;

  /// equals
  bool equals(const PreintegratedImuMeasurementsT<PreintegrationType>& expected, double tol = 1e-9) const;

  /// Re-initialize PreintegratedImuMeasurements
  void resetIntegration() override;

  /**
   * Add a single IMU measurement to the preintegration.
   * Both accelerometer and gyroscope measurements are taken to be in the sensor
   * frame and conversion to the body frame is handled by `body_P_sensor` in
   * `PreintegrationParams`.
   *
   * @param measuredAcc Measured acceleration (as given by the sensor)
   * @param measuredOmega Measured angular velocity (as given by the sensor)
   * @param dt Time interval between this and the last IMU measurement
   */
  void integrateMeasurement(const Vector3& measuredAcc,
      const Vector3& measuredOmega, const double dt) override;

  /// Return pre-integrated measurement covariance
  Matrix preintMeasCov() const { return preintMeasCov_; }

  /**
   * Express the covariance propagated by the selected backend in the chart
   * used by the IMU factor residual.
   *
   * TangentPreintegration propagates covariance for additive perturbations of
   * \f$\zeta=(\theta,p,v)\f$. Its factor residual instead uses
   * the configured factor-error chart at the predicted state. At zero
   * residual, the differential from the additive chart to either supported
   * residual chart is
   * \f[
   * J = \operatorname{diag}\left(J_r(\theta),\Delta R^T,\Delta R^T\right),
   * \qquad \Delta R=\operatorname{Exp}(\theta),
   * \f]
   * where \f$J_r\f$ is the SO(3) right Jacobian. Therefore its covariance is
   * converted as \f$J P J^T\f$. The component-wise and \f$SE_2(3)\f$ Logmap
   * errors have the same first-order tangent at zero, so this covariance is
   * independent of ImuFactorErrorMode. The other backends already propagate
   * covariance in this tangent.
   *
   * When a nonzero omegaCoriolis is configured, the inverse rotating-frame
   * lift is applied after the backend chart conversion. This no-argument
   * overload uses the endpoint attitude predicted from identity at biasHat().
   * Prefer residualCovarianceAt() when a nominal initial state is known. If
   * omegaCoriolis is unset or zero, the attitude choice has no effect.
   *
   * Neither conversion alters the raw covariance returned by
   * preintMeasCov().
   */
  Matrix9 residualCovariance() const {
    // An endpoint attitude is needed only for the rotating-frame lift.
    if (!this->params() || !this->p().omegaCoriolis ||
        this->p().omegaCoriolis->isZero(0.0)) {
      return residualCovarianceAt(Rot3());
    }
    return residualCovarianceAt(
        this->predict(NavState(), this->biasHat()).attitude());
  }

  /**
   * Physical endpoint covariance at a fixed nominal predicted attitude.
   * With a nonzero omegaCoriolis, the inverse transported-velocity lift acts
   * after the backend chart conversion. Freeze this covariance when
   * constructing a factor; it is not differentiated with respect to
   * subsequently optimized states. If omegaCoriolis is unset or zero,
   * predictedAttitude has no effect.
   */
  Matrix9 residualCovarianceAt(const Rot3& predictedAttitude) const {
    Eigen::Matrix<double, 9, 9> physicalChart =
        Eigen::Matrix<double, 9, 9>::Identity();
    if (this->params() && this->p().omegaCoriolis) {
      const Matrix3 rotation = predictedAttitude.matrix();
      physicalChart.template block<3, 3>(6, 3) =
          -rotation.transpose() *
          skewSymmetric(*this->p().omegaCoriolis) * rotation;
    }
    if constexpr (std::is_same_v<PreintegrationType,
                                 TangentPreintegration>) {
      Matrix9 chartJacobian;
      internal::navStateComponentWiseRetract(
          NavState(), this->preintegrated_, {}, &chartJacobian);
      physicalChart *= chartJacobian;
    }
    return physicalChart * preintMeasCov_ * physicalChart.transpose();
  }

  /**
   * Append the consecutive, statistically independent interval `pim12`.
   *
   * The backend merges the increment and its bias derivatives, and returns
   * the Jacobians H1 and H2 of the merged increment with respect to the two
   * intervals, in the coordinates of the stored covariance. The covariance is
   * then propagated as H1 P01 H1^T + H2 P12 H2^T. H1 and H2 must not be null.
   */
  template <typename PB = PreintegrationType,
            typename = std::enable_if_t<internal::HasIntervalMerge<PB>::value>>
  void mergeWith(const PreintegratedImuMeasurementsT& pim12, Matrix9* H1,
                 Matrix9* H2) {
    this->PreintegrationType::mergeWith(pim12, H1, H2);
    // NOTE(gareth): Temporary P is needed as of Eigen 3.3
    const Matrix9 P = *H1 * preintMeasCov_ * H1->transpose();
    preintMeasCov_ = P + *H2 * pim12.preintMeasCov_ * H2->transpose();
  }

  /**
   * Compose consecutive, statistically independent intervals 0-1 and 1-2.
   * Both must share the same parameters. Manifold, Lie group and Galilean
   * increments require identical bias linearization points. The tangent
   * backend retains its first-order bias adjustment and sensor restriction.
   */
  template <typename PB = PreintegrationType,
            typename = std::enable_if_t<internal::HasIntervalMerge<PB>::value>>
  static PreintegratedImuMeasurementsT Merge(
      const PreintegratedImuMeasurementsT& pim01,
      const PreintegratedImuMeasurementsT& pim12) {
    if (!pim01.matchesParamsWith(pim12)) {
      throw std::domain_error(
          "Cannot merge PreintegratedImuMeasurements with different params");
    }
    PreintegratedImuMeasurementsT pim02 = pim01;
    Matrix9 H1, H2;
    pim02.mergeWith(pim12, &H1, &H2);
    return pim02;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  /// Serialization function
  friend class boost::serialization::access;
  template<class ARCHIVE>
  void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
    namespace bs = ::boost::serialization;
    ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(PreintegrationType);
    ar & BOOST_SERIALIZATION_NVP(preintMeasCov_);
  }
#endif
};

namespace internal {
/// Ordinary PIMs whose backend can append an interval (not combined PIMs).
template <class PIM>
struct SupportsImuMerge : std::false_type {};

template <class Backend>
struct SupportsImuMerge<PreintegratedImuMeasurementsT<Backend>>
    : HasIntervalMerge<Backend> {};

template <class PIM>
inline constexpr bool supportsImuMerge = SupportsImuMerge<PIM>::value;
}  // namespace internal

// For backward compatibility (so that the compiler flag GTSAM_TANGENT_PREINTEGRATION still
// controls which class PreintegratedImuMeasurements uses):
using PreintegratedImuMeasurements = PreintegratedImuMeasurementsT<DefaultPreintegrationType>;

/**
 * ImuFactor is a 5-ways factor involving previous state (pose and velocity of
 * the vehicle at previous time step), current state (pose and velocity at
 * current time step), and the bias estimate. Following the preintegration
 * scheme proposed in [2], the ImuFactor includes many IMU measurements, which
 * are "summarized" using the PreintegratedImuMeasurements class.
 * Note that this factor does not model "temporal consistency" of the biases
 * (which are usually slowly varying quantities), which is up to the caller.
 * See also CombinedImuFactor for a class that does this for you.
 *
 * @ingroup navigation
 */
template <class PIM = PreintegratedImuMeasurements>
class GTSAM_EXPORT ImuFactorT
    : public NoiseModelFactorT<Vector9, Pose3, Vector3, Pose3, Vector3,
                               imuBias::ConstantBias> {
private:

  typedef ImuFactorT<PIM> This;
  typedef NoiseModelFactorT<Vector9, Pose3, Vector3, Pose3, Vector3,
                            imuBias::ConstantBias>
      Base;

  PIM pim_;

public:

  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /** Shorthand for a smart pointer to a factor */
  typedef std::shared_ptr<This> shared_ptr;


  /** Default constructor - only use for serialization */
  ImuFactorT() {}

  /**
   * Constructor
   * @param pose_i Previous pose key
   * @param vel_i  Previous velocity key
   * @param pose_j Current pose key
   * @param vel_j  Current velocity key
   * @param bias   Previous bias key
   * @param preintegratedMeasurements The preintegreated measurements since the
   * last pose.
   * @note With a nonzero omegaCoriolis, this compatibility overload freezes
   * the covariance at the attitude predicted from identity at biasHat(). When
   * a nominal initial state and bias are available, prefer the overload taking
   * predictedAttitude. If omegaCoriolis is unset or zero, both overloads are
   * equivalent.
   */
  ImuFactorT(Key pose_i, Key vel_i, Key pose_j, Key vel_j, Key bias,
      const PIM& preintegratedMeasurements)
      : Base(noiseModel::Gaussian::Covariance(
                 preintegratedMeasurements.residualCovariance()),
             pose_i, vel_i, pose_j, vel_j, bias),
        pim_(preintegratedMeasurements) {}

  /**
   * Construct a factor whose rotating-frame covariance is expressed at a
   * supplied nominal endpoint attitude.
   *
   * This is the recommended overload when a nonzero omegaCoriolis is configured
   * and an initial state is available while building the graph. Supply the
   * attitude of
   * `preintegratedMeasurements.predict(nominalState_i, nominalBias_i)`.
   * Without it, the compatibility constructor uses prediction from identity at
   * biasHat(). The choice affects only covariance whitening, not prediction or
   * the nonlinear residual. If omegaCoriolis is unset or zero, both overloads
   * are equivalent. The Gaussian noise model remains fixed during optimization.
   *
   * @param predictedAttitude Nominal endpoint attitude used to transport the
   * propagated covariance into the physical factor-residual chart.
   */
  template <class Measurement = PIM>
  ImuFactorT(Key pose_i, Key vel_i, Key pose_j, Key vel_j, Key bias,
             const Measurement& preintegratedMeasurements,
             const Rot3& predictedAttitude)
      : Base(noiseModel::Gaussian::Covariance(
                 preintegratedMeasurements.residualCovarianceAt(
                     predictedAttitude)),
             pose_i, vel_i, pose_j, vel_j, bias),
        pim_(preintegratedMeasurements) {}

  ~ImuFactorT() override {
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  /// @name Testable
  /// @{
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;
  bool equals(const NonlinearFactor& expected, double tol = 1e-9) const override;
  /// @}

  /** Access the preintegrated measurements. */

  const PIM& preintegratedMeasurements() const {
    return pim_;
  }

  /** implement functions needed to derive from Factor */

  /// vector of errors
  Vector9 evaluateError(const Pose3& pose_i, const Vector3& vel_i,
                        const Pose3& pose_j, const Vector3& vel_j,
                        const imuBias::ConstantBias& bias_i,
                        OptionalJacobian<9, 6> H1, OptionalJacobian<9, 3> H2,
                        OptionalJacobian<9, 6> H3, OptionalJacobian<9, 3> H4,
                        OptionalJacobian<9, 6> H5) const override;

  /// Forward to PreintegratedImuMeasurementsT::Merge, kept for compatibility.
  template <typename MethodPIMArg = PIM,
            typename = std::enable_if_t<internal::supportsImuMerge<MethodPIMArg>>>
  static MethodPIMArg Merge(const MethodPIMArg& pim01,
                            const MethodPIMArg& pim12) {
    return MethodPIMArg::Merge(pim01, pim12);
  }

  /**
   * Compose consecutive factors sharing the same bias key.
   * Throws std::invalid_argument if either factor is null.
   * With a nonzero omegaCoriolis, the merged factor freezes its covariance at
   * the attitude predicted from identity at biasHat(), as the compatibility
   * constructor does. If a nominal initial state is known, merge the
   * measurements instead, predict the endpoint attitude and pass it to the
   * factor constructor taking predictedAttitude. This matches a serial
   * factor built at that attitude.
   */
  template <typename MethodPIMArg = PIM,
            typename = std::enable_if_t<internal::supportsImuMerge<MethodPIMArg>>>
  static typename ImuFactorT<MethodPIMArg>::shared_ptr Merge(
      const typename ImuFactorT<MethodPIMArg>::shared_ptr& f01,
      const typename ImuFactorT<MethodPIMArg>::shared_ptr& f12) {
    if (!f01 || !f12) {
      throw std::invalid_argument(
          "ImuFactor::Merge: both factors must be non-null");
    }
    if (f01->template key<5>() != f12->template key<5>())
      throw std::domain_error("ImuFactor::Merge: IMU bias keys must be the same");
    if (f01->template key<3>() != f12->template key<1>() ||
        f01->template key<4>() != f12->template key<2>())
      throw std::domain_error(
          "ImuFactor::Merge: intermediate pose, velocity keys need to match up");

    auto merged = MethodPIMArg::Merge(f01->preintegratedMeasurements(),
                                      f12->preintegratedMeasurements());
    return std::make_shared<ImuFactorT<MethodPIMArg>>(
        f01->template key<1>(), f01->template key<2>(), f12->template key<3>(),
        f12->template key<4>(), f01->template key<5>(), merged);
  }

 private:
  /** Serialization function */
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template<class ARCHIVE>
  void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
    // NoiseModelFactor5 instead of NoiseModelFactorN for backward compatibility
    ar & boost::serialization::make_nvp("NoiseModelFactor5",
         boost::serialization::base_object<Base>(*this));
    ar & BOOST_SERIALIZATION_NVP(pim_);
  }
#endif
};
// class ImuFactorT

// For backward compatibility:
using ImuFactor = ImuFactorT<>;
 
// operator<< for ImuFactorT
template <class PIM>
GTSAM_EXPORT std::ostream& operator<<(std::ostream& os, const ImuFactorT<PIM>& f);

/**
 * ImuFactor2 is a ternary factor that uses NavStates rather than Pose/Velocity.
 * @ingroup navigation
 */
template <class PIM = PreintegratedImuMeasurements>
class GTSAM_EXPORT ImuFactor2T
    : public NoiseModelFactorT<Vector9, NavState, NavState,
                               imuBias::ConstantBias> {
private:

  typedef ImuFactor2T<PIM> This;
  typedef NoiseModelFactorT<Vector9, NavState, NavState,
                            imuBias::ConstantBias>
      Base;

  PIM pim_;

public:

  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /** Default constructor - only use for serialization */
  ImuFactor2T() {}

  /**
   * Constructor
   * @param state_i Previous state key
   * @param state_j Current state key
   * @param bias    Previous bias key
   * @note With a nonzero omegaCoriolis, this compatibility overload freezes
   * the covariance at the attitude predicted from identity at biasHat(). When
   * a nominal initial state and bias are available, prefer the overload taking
   * predictedAttitude. If omegaCoriolis is unset or zero, both overloads are
   * equivalent.
   */
  ImuFactor2T(Key state_i, Key state_j, Key bias,
             const PIM& preintegratedMeasurements)
      : Base(noiseModel::Gaussian::Covariance(
                 preintegratedMeasurements.residualCovariance()),
             state_i, state_j, bias),
        pim_(preintegratedMeasurements) {}

  /**
   * Construct a NavState factor with rotating-frame covariance frozen at a
   * supplied nominal endpoint attitude.
   *
   * This is the recommended overload when a nonzero omegaCoriolis is configured
   * and an initial state is available while building the graph. Supply the
   * attitude of
   * `preintegratedMeasurements.predict(nominalState_i, nominalBias_i)`.
   * Without it, the compatibility constructor uses prediction from identity at
   * biasHat(). The choice affects only covariance whitening, not prediction or
   * the nonlinear residual. If omegaCoriolis is unset or zero, both overloads
   * are equivalent. The Gaussian noise model remains fixed during optimization.
   *
   * @param predictedAttitude Nominal endpoint attitude used to transport the
   * propagated covariance into the physical factor-residual chart.
   */
  template <class Measurement = PIM>
  ImuFactor2T(Key state_i, Key state_j, Key bias,
              const Measurement& preintegratedMeasurements,
              const Rot3& predictedAttitude)
      : Base(noiseModel::Gaussian::Covariance(
                 preintegratedMeasurements.residualCovarianceAt(
                     predictedAttitude)),
             state_i, state_j, bias),
        pim_(preintegratedMeasurements) {}

  ~ImuFactor2T() override {
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }


  /// @name Testable
  /// @{
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;
  bool equals(const NonlinearFactor& expected, double tol = 1e-9) const override;
  /// @}

  /** Access the preintegrated measurements. */

  const PIM& preintegratedMeasurements() const {
    return pim_;
  }

  /** implement functions needed to derive from Factor */

  /// vector of errors
  Vector9 evaluateError(const NavState& state_i, const NavState& state_j,
                        const imuBias::ConstantBias& bias_i,  //
                        OptionalJacobian<9, 9> H1, OptionalJacobian<9, 9> H2,
                        OptionalJacobian<9, 6> H3) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /** Serialization function */
  friend class boost::serialization::access;
  template<class ARCHIVE>
  void serialize(ARCHIVE & ar, const unsigned int /*version*/) {
    // NoiseModelFactor3 instead of NoiseModelFactorN for backward compatibility
    ar & boost::serialization::make_nvp("NoiseModelFactor3",
         boost::serialization::base_object<Base>(*this));
    ar & BOOST_SERIALIZATION_NVP(pim_);
  }
#endif
};
// class ImuFactor2T

// For backward compatibility:
using ImuFactor2 = ImuFactor2T<>;

// operator<< for ImuFactor2T
template <class PIM>
GTSAM_EXPORT std::ostream& operator<<(std::ostream& os, const ImuFactor2T<PIM>& f);

template <class PreintegrationType>
struct traits<PreintegratedImuMeasurementsT<PreintegrationType>> : public Testable<PreintegratedImuMeasurementsT<PreintegrationType>> {};

template <class PIM>
struct traits<ImuFactorT<PIM>> : public Testable<ImuFactorT<PIM>> {};

template <class PIM>
struct traits<ImuFactor2T<PIM>> : public Testable<ImuFactor2T<PIM>> {};

} /// namespace gtsam
