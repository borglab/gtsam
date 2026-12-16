/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file  CombinedImuFactor.h
 *  @author Luca Carlone
 *  @author Stephen Williams
 *  @author Richard Roberts
 *  @author Vadim Indelman
 *  @author David Jensen
 *  @author Frank Dellaert
 *  @author Varun Agrawal
 **/

#pragma once

/* GTSAM includes */
#include <gtsam/navigation/LieGroupPreintegration.h>
#include <gtsam/navigation/PreintegrationCombinedParams.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <type_traits>

namespace gtsam {

#ifdef GTSAM_LIEGROUP_PREINTEGRATION
typedef LieGroupPreintegration DefaultPreintegrationType;
#elif defined(GTSAM_TANGENT_PREINTEGRATION)
typedef TangentPreintegration DefaultPreintegrationType;
#else
typedef ManifoldPreintegration DefaultPreintegrationType;
#endif

/*
 * If you are using the factor, please cite:
 * L. Carlone, Z. Kira, C. Beall, V. Indelman, F. Dellaert, Eliminating
 * conditionally independent sets in factor graphs: a unifying perspective based
 * on smart factors, Int. Conf. on Robotics and Automation (ICRA), 2014.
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
 * [4] C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza, IMU Preintegration on
 *     Manifold for Efficient Visual-Inertial Maximum-a-Posteriori Estimation,
 *     Robotics: Science and Systems (RSS), 2015.
 */

/**
 * PreintegratedCombinedMeasurements integrates the IMU measurements
 * (rotation rates and accelerations) and the corresponding covariance matrix.
 * The measurements are then used to build the CombinedImuFactor. Integration
 * is done incrementally (ideally, one integrates the measurement as soon as
 * it is received from the IMU) so as to avoid costly integration at time of
 * factor construction.
 *
 * @ingroup navigation
 */
template <class PreintegrationType>
class GTSAM_EXPORT PreintegratedCombinedMeasurementsT : public PreintegrationType {
 public:
  typedef PreintegrationCombinedParams Params;

 protected:
  /* Covariance matrix of the preintegrated measurements
   * COVARIANCE OF: [PreintROTATION PreintPOSITION PreintVELOCITY BiasAcc
   * BiasOmega] (first-order propagation from *measurementCovariance*).
   * PreintegratedCombinedMeasurements also include the biases and keep the
   * correlation between the preintegrated measurements and the biases
   */
  Eigen::Matrix<double, 15, 15> preintMeasCov_;

  template <class PIM> friend class CombinedImuFactorT;

 public:
  /// @name Constructors
  /// @{

  /// Default constructor only for serialization and wrappers
  PreintegratedCombinedMeasurementsT() { this->resetIntegration(); }

  /**
   *  Default constructor, initializes the class with no measurements
   *  @param p Parameters, typically fixed in a single application
   *  @param biasHat Current estimate of acceleration and rotation rate biases
   *  @param preintMeasCov Covariance matrix used in noise model.
   */
  PreintegratedCombinedMeasurementsT(
      const std::shared_ptr<Params>& p,
      const imuBias::ConstantBias& biasHat = imuBias::ConstantBias(),
      const Eigen::Matrix<double, 15, 15>& preintMeasCov =
          Eigen::Matrix<double, 15, 15>::Zero())
      : PreintegrationType(p, biasHat), preintMeasCov_(preintMeasCov) {
    this->PreintegrationType::resetIntegration();
  }

  /**
   *  Construct preintegrated directly from members: base class and
   * preintMeasCov
   *  @param base               PreintegrationType instance
   *  @param preintMeasCov      Covariance matrix used in noise model.
   */
  PreintegratedCombinedMeasurementsT(
      const PreintegrationType& base,
      const Eigen::Matrix<double, 15, 15>& preintMeasCov)
      : PreintegrationType(base), preintMeasCov_(preintMeasCov) {
    this->PreintegrationType::resetIntegration();
  }

  /// Virtual destructor
  ~PreintegratedCombinedMeasurementsT() override {}

  /// @}

  /// @name Basic utilities
  /// @{

  /// Re-initialize PreintegratedCombinedMeasurements
  void resetIntegration() override;

  /// const reference to params, shadows definition in base class
  Params& p() const { return *std::static_pointer_cast<Params>(this->p_); }

  /**
   * Hide the backend's interval merge. It updates the motion but not the
   * 15x15 covariance with its bias random walk, so merging combined
   * measurements is not supported.
   */
  template <class... Args>
  void mergeWith(Args&&...) = delete;
  /// @}

  /// @name Access instance variables
  /// @{
  /// Return pre-integrated measurement covariance
  Matrix preintMeasCov() const { return preintMeasCov_; }

  /**
   * Express the propagated covariance in the combined IMU factor residual
   * chart.
   *
   * The first nine rows use the tangent shared by both supported factor-error
   * charts. TangentPreintegration propagates them in additive
   * \f$(\theta,p,v)\f$ coordinates, whose differential into that chart is
   * \f[
   * J_9 = \operatorname{diag}
   *       \left(J_r(\theta),\Delta R^T,\Delta R^T\right).
   * \f]
   * The component-wise and \f$SE_2(3)\f$ Logmap errors have the same
   * first-order tangent at zero, so this conversion is independent of
   * ImuFactorErrorMode. The other backends already propagate these rows in
   * that tangent, so their \f$J_9\f$ is identity.
   *
   * The final six propagated coordinates follow the bias change
   * \f$b_j-b_i\f$, whereas the factor residual is
   * \f$b_i-b_j\f$. The backend chart and bias-sign conversion is
   * \f[
   * J_{15}=\operatorname{diag}(J_9,-I_6), \qquad
   * P_{\mathrm{res}}=J_{15}P_{\mathrm{native}}J_{15}^T.
   * \f]
   * The bias sign leaves its marginal covariance unchanged but reverses the
   * state--bias cross-covariances. With a nonzero omegaCoriolis, the inverse
   * rotating-frame lift is also applied. This method changes neither the
   * nonlinear residual nor the raw covariance returned by preintMeasCov().
   * The endpoint attitude defaults to prediction from identity at biasHat();
   * use residualCovarianceAt() for a known nominal initial state. If
   * omegaCoriolis is unset or zero, the attitude choice has no effect.
   */
  Matrix residualCovariance() const {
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
   * after the backend chart and bias-sign conversions. Freeze this covariance
   * when constructing a factor; it is not differentiated with respect to
   * subsequently optimized states. If omegaCoriolis is unset or zero,
   * predictedAttitude has no effect.
   */
  Matrix residualCovarianceAt(const Rot3& predictedAttitude) const {
    Eigen::Matrix<double, 15, 15> physicalChart =
        Eigen::Matrix<double, 15, 15>::Identity();
    if (this->params() && this->p().omegaCoriolis) {
      const Matrix3 rotation = predictedAttitude.matrix();
      physicalChart.template block<3, 3>(6, 3) =
          -rotation.transpose() *
          skewSymmetric(*this->p().omegaCoriolis) * rotation;
    }
    Eigen::Matrix<double, 15, 15> chartJacobian =
        Eigen::Matrix<double, 15, 15>::Identity();
    chartJacobian.bottomRightCorner<6, 6>() = -I_6x6;

    if constexpr (std::is_same_v<PreintegrationType, TangentPreintegration>) {
      Matrix9 preintegrationChartJacobian;
      internal::navStateComponentWiseRetract(
          NavState(), this->preintegrated_, {},
          &preintegrationChartJacobian);
      chartJacobian.topLeftCorner<9, 9>() = preintegrationChartJacobian;
    }

    physicalChart *= chartJacobian;
    return physicalChart * preintMeasCov_ * physicalChart.transpose();
  }
  /// @}

  /// @name Testable
  /// @{
  /// print
  void print(
      const std::string& s = "Preintegrated Measurements:") const override;
  /// equals
  bool equals(const PreintegratedCombinedMeasurementsT<PreintegrationType>& expected,
              double tol = 1e-9) const;
  /// @}

  /// @name Main functionality
  /// @{

  /**
   * Add a single IMU measurement to the preintegration.
   * Both accelerometer and gyroscope measurements are taken to be in the sensor
   * frame and conversion to the body frame is handled by `body_P_sensor` in
   * `PreintegrationParams`.
   *
   * @param measuredAcc Measured acceleration (as given by the sensor)
   * @param measuredOmega Measured angular velocity (as given by the sensor)
   * @param dt Time interval between two consecutive IMU measurements
   */
  void integrateMeasurement(const Vector3& measuredAcc,
                            const Vector3& measuredOmega,
                            const double dt) override;

  /// @}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated: biasAccOmegaInt is no longer used. Use a prior on first bias instead.
  void resetIntegration(const gtsam::Matrix6& Q_init) {
    std::cerr << "Warning: setBiasAccOmegaInit() is deprecated and no longer used." << std::endl;
    PreintegrationType::resetIntegration();
    preintMeasCov_.setZero();
  }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    namespace bs = ::boost::serialization;
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(PreintegrationType);
    ar& BOOST_SERIALIZATION_NVP(preintMeasCov_);
  }
#endif
};

// For backward compatibility:
using PreintegratedCombinedMeasurements = PreintegratedCombinedMeasurementsT<DefaultPreintegrationType>;

/**
 * CombinedImuFactor is a 6-ways factor involving previous state (pose and
 * velocity of the vehicle, as well as bias at previous time step), and current
 * state (pose, velocity, bias at current time step). Following the pre-
 * integration scheme proposed in [2], the CombinedImuFactor includes many IMU
 * measurements, which are "summarized" using the
 * PreintegratedCombinedMeasurements class. There are 3 main differences wrpt
 * the ImuFactor class: 1) The factor is 6-ways, meaning that it also involves
 * both biases (previous and current time step).Therefore, the factor internally
 * imposes the biases to be slowly varying; in particular, the matrices
 * "biasAccCovariance" and "biasOmegaCovariance" described the random walk that
 * models bias evolution. 2) The preintegration covariance takes into account
 * the noise in the bias estimate used for integration. 3) The covariance matrix
 * of the PreintegratedCombinedMeasurements preserves the correlation between
 * the bias uncertainty and the preintegrated measurements uncertainty.
 *
 * @ingroup navigation
 */
template <class PIM = PreintegratedCombinedMeasurements>
class GTSAM_EXPORT CombinedImuFactorT
    : public NoiseModelFactorN<Pose3, Vector3, Pose3, Vector3,
                               imuBias::ConstantBias, imuBias::ConstantBias> {
 public:
 private:
  typedef CombinedImuFactorT<PIM> This;
  typedef NoiseModelFactorN<Pose3, Vector3, Pose3, Vector3,
                            imuBias::ConstantBias, imuBias::ConstantBias>
      Base;

  PIM pim_;

 public:
  // Provide access to Matrix& version of evaluateError:
  using Base::evaluateError;

  /** Shorthand for a smart pointer to a factor */
  typedef std::shared_ptr<This> shared_ptr;

  /** Default constructor - only use for serialization */
  CombinedImuFactorT() {}

  /**
   * Constructor
   * @param pose_i Previous pose key
   * @param vel_i  Previous velocity key
   * @param pose_j Current pose key
   * @param vel_j  Current velocity key
   * @param bias_i Previous bias key
   * @param bias_j Current bias key
   * @param PreintegratedCombinedMeasurements Combined IMU measurements
   * @note With a nonzero omegaCoriolis, this compatibility overload freezes
   * the covariance at the attitude predicted from identity at biasHat(). When
   * a nominal initial state and bias are available, prefer the overload taking
   * predictedAttitude. If omegaCoriolis is unset or zero, both overloads are
   * equivalent.
   */
  CombinedImuFactorT(Key pose_i, Key vel_i, Key pose_j, Key vel_j, Key bias_i,
                     Key bias_j, const PIM& preintegratedMeasurements)
      : Base(noiseModel::Gaussian::Covariance(
                 preintegratedMeasurements.residualCovariance()),
             pose_i, vel_i, pose_j, vel_j, bias_i, bias_j),
        pim_(preintegratedMeasurements) {}

  /**
   * Construct a Combined factor whose rotating-frame covariance is expressed
   * at a supplied nominal endpoint attitude.
   *
   * This is the recommended overload when a nonzero omegaCoriolis is configured
   * and an initial state is available while building the graph. Supply the
   * attitude of
   * `preintegratedMeasurements.predict(nominalState_i, nominalBias_i)`.
   * Without it, the compatibility constructor uses prediction from identity at
   * biasHat(). The choice affects only covariance whitening, not prediction or
   * the nonlinear residual. If omegaCoriolis is unset or zero, both overloads
   * are equivalent. The Gaussian noise model, including navigation--bias
   * cross-covariances, remains fixed during optimization.
   *
   * @param predictedAttitude Nominal endpoint attitude used to transport the
   * propagated covariance into the physical factor-residual chart.
   */
  template <class Measurement = PIM>
  CombinedImuFactorT(Key pose_i, Key vel_i, Key pose_j, Key vel_j, Key bias_i,
                     Key bias_j,
                     const Measurement& preintegratedMeasurements,
                     const Rot3& predictedAttitude)
      : Base(noiseModel::Gaussian::Covariance(
                 preintegratedMeasurements.residualCovarianceAt(
                     predictedAttitude)),
             pose_i, vel_i, pose_j, vel_j, bias_i, bias_j),
        pim_(preintegratedMeasurements) {}

  ~CombinedImuFactorT() override {}

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  /** implement functions needed for Testable */

  /// @name Testable
  /// @{
  /// print
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  /// equals
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;
  /// @}

  /** Access the preintegrated measurements. */

  const PIM& preintegratedMeasurements() const {
    return pim_;
  }

  /** implement functions needed to derive from Factor */

  /// vector of errors
  Vector evaluateError(const Pose3& pose_i, const Vector3& vel_i,
                       const Pose3& pose_j, const Vector3& vel_j,
                       const imuBias::ConstantBias& bias_i,
                       const imuBias::ConstantBias& bias_j,
                       OptionalMatrixType H1, OptionalMatrixType H2,
                       OptionalMatrixType H3, OptionalMatrixType H4,
                       OptionalMatrixType H5,
                       OptionalMatrixType H6) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /** Serialization function */
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    // NoiseModelFactor6 instead of NoiseModelFactorN for backward compatibility
    ar& boost::serialization::make_nvp(
        "NoiseModelFactor6", boost::serialization::base_object<Base>(*this));
    ar& BOOST_SERIALIZATION_NVP(pim_);
  }
#endif
};
// class CombinedImuFactorT

// For backward compatibility:
using CombinedImuFactor = CombinedImuFactorT<>;

// operator<< for CombinedImuFactorT
template <class PIM>
GTSAM_EXPORT std::ostream& operator<<(std::ostream& os, const CombinedImuFactorT<PIM>& f);

namespace internal {
/// Shared 15-dof error and block-Jacobian assembly for CombinedImuFactorT and
/// CombinedImuFactorWithGravityT: rows 0-8 are the preintegration error for
/// the given gravity vector, rows 9-14 the bias random walk. If D_r_gvec is
/// given, it receives the 9x3 Jacobian of the preintegration rows wrt the
/// gravity vector (the bias rows have a zero gravity Jacobian).
template <class PIM>
Vector combinedImuError(const PIM& pim, const Pose3& pose_i,
    const Vector3& vel_i, const Pose3& pose_j, const Vector3& vel_j,
    const imuBias::ConstantBias& bias_i, const imuBias::ConstantBias& bias_j,
    const Vector3& n_gravity, OptionalMatrixType H1, OptionalMatrixType H2,
    OptionalMatrixType H3, OptionalMatrixType H4, OptionalMatrixType H5,
    OptionalMatrixType H6, Matrix93* D_r_gvec) {
  // error wrt bias evolution model (random walk)
  Matrix6 Hbias_i, Hbias_j;
  Vector6 fbias = traits<imuBias::ConstantBias>::Between(bias_j, bias_i,
      H6 ? &Hbias_j : 0, H5 ? &Hbias_i : 0).vector();

  Matrix96 D_r_pose_i, D_r_pose_j, D_r_bias_i;
  Matrix93 D_r_vel_i, D_r_vel_j;

  // error wrt preintegrated measurements
  Vector9 r_Rpv = internal::preintegrationErrorAndJacobians(
      pim, pose_i, vel_i, pose_j, vel_j, bias_i, n_gravity,
      H1 ? &D_r_pose_i : nullptr, H2 ? &D_r_vel_i : nullptr,
      H3 ? &D_r_pose_j : nullptr, H4 ? &D_r_vel_j : nullptr,
      H5 ? &D_r_bias_i : nullptr, D_r_gvec);

  // if we need the jacobians
  if (H1) {
    H1->resize(15, 6);
    H1->block<9, 6>(0, 0) = D_r_pose_i;
    // adding: [dBiasAcc/dPi ; dBiasOmega/dPi]
    H1->block<6, 6>(9, 0).setZero();
  }
  if (H2) {
    H2->resize(15, 3);
    H2->block<9, 3>(0, 0) = D_r_vel_i;
    // adding: [dBiasAcc/dVi ; dBiasOmega/dVi]
    H2->block<6, 3>(9, 0).setZero();
  }
  if (H3) {
    H3->resize(15, 6);
    H3->block<9, 6>(0, 0) = D_r_pose_j;
    // adding: [dBiasAcc/dPj ; dBiasOmega/dPj]
    H3->block<6, 6>(9, 0).setZero();
  }
  if (H4) {
    H4->resize(15, 3);
    H4->block<9, 3>(0, 0) = D_r_vel_j;
    // adding: [dBiasAcc/dVi ; dBiasOmega/dVi]
    H4->block<6, 3>(9, 0).setZero();
  }
  if (H5) {
    H5->resize(15, 6);
    H5->block<9, 6>(0, 0) = D_r_bias_i;
    // adding: [dBiasAcc/dBias_i ; dBiasOmega/dBias_i]
    H5->block<6, 6>(9, 0) = Hbias_i;
  }
  if (H6) {
    H6->resize(15, 6);
    H6->block<9, 6>(0, 0).setZero();
    // adding: [dBiasAcc/dBias_j ; dBiasOmega/dBias_j]
    H6->block<6, 6>(9, 0) = Hbias_j;
  }

  // overall error
  Vector r(15);
  r << r_Rpv, fbias;  // vector of size 15
  return r;
}
}  // namespace internal

template <>
struct traits<PreintegrationCombinedParams>
    : public Testable<PreintegrationCombinedParams> {};

template <class PreintegrationType>
struct traits<PreintegratedCombinedMeasurementsT<PreintegrationType>>
    : public Testable<PreintegratedCombinedMeasurementsT<PreintegrationType>> {};
 
template <class PIM>
struct traits<CombinedImuFactorT<PIM>> : public Testable<CombinedImuFactorT<PIM>> {};

}  // namespace gtsam
