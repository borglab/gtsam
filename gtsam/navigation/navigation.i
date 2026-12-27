//*************************************************************************
// navigation.i
// Navigation states, IMU measurements, factors, and scenarios.
// Author: Frank Dellaert (ChebyshevScenario bindings)
//*************************************************************************

namespace gtsam {

namespace imuBias {
#include <gtsam/navigation/ImuBias.h>

class ConstantBias {
  // Constructors
  ConstantBias();
  ConstantBias(const gtsam::Vector3& biasAcc,
               const gtsam::Vector3& biasGyro);

  // Testable
  void print(string s = "") const;
  bool equals(const gtsam::imuBias::ConstantBias& expected, double tol) const;

  // Group
  static gtsam::imuBias::ConstantBias Identity();

  // Operator Overloads
  gtsam::imuBias::ConstantBias operator-() const;
  gtsam::imuBias::ConstantBias operator+(const gtsam::imuBias::ConstantBias& b) const;
  gtsam::imuBias::ConstantBias operator-(const gtsam::imuBias::ConstantBias& b) const;

  // Standard Interface
  gtsam::Vector6 vector() const;
  const gtsam::Vector3& accelerometer() const;
  const gtsam::Vector3& gyroscope() const;
  gtsam::Vector3 correctAccelerometer(
      const gtsam::Vector3& measurement,
      gtsam::OptionalJacobian<3, 6> H1 = nullptr,
      gtsam::OptionalJacobian<3, 3> H2 = nullptr) const;
  gtsam::Vector3 correctGyroscope(
      const gtsam::Vector3& measurement,
      gtsam::OptionalJacobian<3, 6> H1 = nullptr,
      gtsam::OptionalJacobian<3, 3> H2 = nullptr) const;

  // Manifold
  gtsam::imuBias::ConstantBias retract(const gtsam::Vector6& v) const;
  gtsam::Vector6 localCoordinates(
      const gtsam::imuBias::ConstantBias& b) const;

  // enabling serialization functionality
  void serialize() const;
};

}///\namespace imuBias

#include <gtsam/navigation/NavState.h>
class NavState {
  // Constructors
  NavState();
  NavState(const gtsam::Rot3& R, const gtsam::Point3& t,
           const gtsam::Vector3& v);
  NavState(const gtsam::Pose3& pose, const gtsam::Vector3& v);

  // Testable
  void print(string s = "") const;
  bool equals(const gtsam::NavState& other, double tol) const;

  // Access
  const gtsam::Rot3& attitude(
      gtsam::OptionalJacobian<3, 9> H = nullptr) const;
  gtsam::Point3 position(
      gtsam::OptionalJacobian<3, 9> H = nullptr) const;
  gtsam::Vector3 velocity(
      gtsam::OptionalJacobian<3, 9> H = nullptr) const;
  gtsam::Vector3 bodyVelocity(
      gtsam::OptionalJacobian<3, 9> H = nullptr) const;
  const gtsam::Pose3 pose() const;

  // Standard Interface
  double range(const gtsam::Point3& point,
               gtsam::OptionalJacobian<1, 9> Hself = nullptr,
               gtsam::OptionalJacobian<1, 3> Hpoint = nullptr) const;
  gtsam::Unit3 bearing(const gtsam::Point3& point,
                       gtsam::OptionalJacobian<2, 9> Hself = nullptr,
                       gtsam::OptionalJacobian<2, 3> Hpoint = nullptr) const;

  // Group
  static gtsam::NavState Identity();
  gtsam::NavState inverse() const;
  gtsam::NavState compose(const gtsam::NavState& p2) const;
  gtsam::NavState between(const gtsam::NavState& p2) const;

  // Operator Overloads
  gtsam::NavState operator*(const gtsam::NavState& p2) const;

  // Manifold
  gtsam::NavState retract(
      const gtsam::Vector9& v,
      gtsam::OptionalJacobian<9, 9> H1 = nullptr,
      gtsam::OptionalJacobian<9, 9> H2 = nullptr) const;
  gtsam::Vector9 localCoordinates(
      const gtsam::NavState& g,
      gtsam::OptionalJacobian<9, 9> H1 = nullptr,
      gtsam::OptionalJacobian<9, 9> H2 = nullptr) const;

  // Lie Group
  static gtsam::NavState Expmap(
      const gtsam::Vector9& xi,
      gtsam::OptionalJacobian<9, 9> Hxi = nullptr);
  static gtsam::Vector9 Logmap(
      const gtsam::NavState& pose,
      gtsam::OptionalJacobian<9, 9> Hpose = nullptr);
  gtsam::NavState expmap(const gtsam::Vector9& v) const;
  gtsam::NavState expmap(const gtsam::Vector9& v,
                        gtsam::OptionalJacobian<9, 9> H1,
                        gtsam::OptionalJacobian<9, 9> H2 = nullptr) const;
  gtsam::Vector9 logmap(const gtsam::NavState& p) const;
  gtsam::Vector9 logmap(
      const gtsam::NavState& p, gtsam::OptionalJacobian<9, 9> H1,
      gtsam::OptionalJacobian<9, 9> H2 = nullptr) const;

  // Matrix Lie Group
  gtsam::Matrix9 AdjointMap() const;
  gtsam::Vector9 Adjoint(
      const gtsam::Vector9& xi_b,
      gtsam::OptionalJacobian<9, 9> H_this = nullptr,
      gtsam::OptionalJacobian<9, 9> H_xi = nullptr) const;
  gtsam::Vector9 AdjointTranspose(
      const gtsam::Vector9& x,
      gtsam::OptionalJacobian<9, 9> H_this = nullptr,
      gtsam::OptionalJacobian<9, 9> H_x = nullptr) const;
  static gtsam::Matrix9 adjointMap(const gtsam::Vector9& xi);
  static gtsam::Vector9 adjoint(
      const gtsam::Vector9& xi, const gtsam::Vector9& y,
      gtsam::OptionalJacobian<9, 9> Hxi = nullptr,
      gtsam::OptionalJacobian<9, 9> H_y = nullptr);
  static gtsam::Vector9 adjointTranspose(
      const gtsam::Vector9& xi, const gtsam::Vector9& y,
      gtsam::OptionalJacobian<9, 9> Hxi = nullptr,
      gtsam::OptionalJacobian<9, 9> H_y = nullptr);
  gtsam::NavState::Vector25 vec(
      gtsam::OptionalJacobian<25, 9> H = nullptr) const;
  gtsam::Matrix5 matrix() const;
  static gtsam::Matrix5 Hat(const gtsam::Vector9& xi);
  static gtsam::Vector9 Vee(const gtsam::Matrix5& X);

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/PreintegratedRotation.h>
virtual class PreintegratedRotationParams {
  PreintegratedRotationParams();

  // Testable
  void print(string s = "") const;
  bool equals(const gtsam::PreintegratedRotationParams& other,
              double tol) const;

  void setGyroscopeCovariance(const gtsam::Matrix3& cov);
  void setOmegaCoriolis(const gtsam::Vector3& omega);
  void setBodyPSensor(const gtsam::Pose3& pose);

  const gtsam::Matrix3& getGyroscopeCovariance() const;

  std::optional<gtsam::Vector3> getOmegaCoriolis() const;
  std::optional<gtsam::Pose3> getBodyPSensor() const;

  // enabling serialization functionality
  void serialize() const;
};

class PreintegratedRotation {
  // Constructors
  PreintegratedRotation(const gtsam::PreintegratedRotationParams* params);

  // Standard Interface
  void resetIntegration();
  void integrateGyroMeasurement(
      const gtsam::Vector3& measuredOmega, const gtsam::Vector3& biasHat,
      double deltaT, gtsam::OptionalJacobian<3, 3> F = nullptr);
  gtsam::Rot3 biascorrectedDeltaRij(
      const gtsam::Vector3& biasOmegaIncr,
      gtsam::OptionalJacobian<3, 3> H = nullptr) const;

  // Access instance variables
  const double& deltaTij() const;
  const gtsam::Rot3& deltaRij() const;
  const gtsam::Matrix3& delRdelBiasOmega() const;

  // Testable
  void print(string s = "") const;
  bool equals(const gtsam::PreintegratedRotation& other, double tol) const;

  // enabling serialization functionality
  void serialize() const;
};

gtsam::Rot3 integrateSequentialRotations(
    const gtsam::Vector& times, gtsam::ConstMatrixView measuredOmegas,
    const gtsam::Vector3& biasHat = gtsam::Vector3::Zero(),
    const gtsam::Rot3& body_R_sensor = gtsam::Rot3());

gtsam::Rot3 integrateSingleSpeedConing(
    const gtsam::Vector& times, gtsam::ConstMatrixView measuredOmegas,
    const gtsam::Vector3& biasHat = gtsam::Vector3::Zero(),
    const gtsam::Rot3& body_R_sensor = gtsam::Rot3());

#include <gtsam/navigation/PreintegrationParams.h>
enum class ImuFactorErrorMode { Legacy, ComponentWise, Logmap };

virtual class PreintegrationParams : gtsam::PreintegratedRotationParams {
  PreintegrationParams(const gtsam::Vector3& n_gravity);

  gtsam::Vector3 n_gravity;

  static gtsam::PreintegrationParams* MakeSharedD(double g = 9.81);
  static gtsam::PreintegrationParams* MakeSharedU(double g = 9.81);

  void setAccelerometerCovariance(const gtsam::Matrix3& cov);
  void setIntegrationCovariance(const gtsam::Matrix3& cov);

  const gtsam::Matrix3& getAccelerometerCovariance() const;
  const gtsam::Matrix3& getIntegrationCovariance() const;

  void setImuFactorErrorMode(gtsam::ImuFactorErrorMode mode);
  gtsam::ImuFactorErrorMode getImuFactorErrorMode() const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/ImuFactor.h>
class PreintegratedImuMeasurements {
  // Constructors
  PreintegratedImuMeasurements(const gtsam::PreintegrationParams* params);
  PreintegratedImuMeasurements(const gtsam::PreintegrationParams* params,
      const gtsam::imuBias::ConstantBias& bias);

  // Testable
  void print(string s = "") const;
  bool equals(
      const gtsam::PreintegratedImuMeasurements& expected, double tol) const;

  // Standard Interface
  @pybind_lambda
  void integrateMeasurement(
      const gtsam::Vector3& measuredAcc,
      const gtsam::Vector3& measuredOmega, double deltaT);
  void integrateMeasurements(gtsam::ConstMatrixView measuredAccs,
                             gtsam::ConstMatrixView measuredOmegas,
                             gtsam::ConstMatrixView dts);
  void resetIntegration();
  void resetIntegrationAndSetBias(const gtsam::imuBias::ConstantBias& biasHat);

  gtsam::Matrix preintMeasCov() const;
  gtsam::Matrix9 residualCovariance() const;
  gtsam::Matrix9 residualCovarianceAt(const gtsam::Rot3& predictedAttitude) const;
  @pybind_lambda
  gtsam::Vector9 preintegrated() const;
  double deltaTij() const;
  gtsam::Rot3 deltaRij() const;
  gtsam::Vector3 deltaPij() const;
  gtsam::Vector3 deltaVij() const;
  gtsam::NavState deltaXij() const;
  gtsam::Vector3 so3TangentAt(double t) const;
  gtsam::Matrix deskewPoints(gtsam::ConstMatrixView points,
      const gtsam::Vector3& velocity_i = gtsam::Vector3::Zero()) const;
  gtsam::Matrix deskewPointsAtTimes(gtsam::ConstMatrixView points,
      const gtsam::Vector& times,
      const gtsam::Vector3& velocity_i = gtsam::Vector3::Zero()) const;
  const gtsam::imuBias::ConstantBias& biasHat() const;
  gtsam::Vector6 biasHatVector() const;
  gtsam::NavState predict(const gtsam::NavState& state_i,
      const gtsam::imuBias::ConstantBias& bias,
      gtsam::OptionalJacobian<9, 9> H1 = nullptr,
      gtsam::OptionalJacobian<9, 6> H2 = nullptr) const;
  static gtsam::PreintegratedImuMeasurements Merge(
      const gtsam::PreintegratedImuMeasurements& pim01,
      const gtsam::PreintegratedImuMeasurements& pim12);

  // enabling serialization functionality
  void serialize() const;
};

template<PREINTEGRATION>
class PreintegratedImuMeasurementsT {
  // Constructors
  PreintegratedImuMeasurementsT(const gtsam::PreintegrationParams* p);
  PreintegratedImuMeasurementsT(const gtsam::PreintegrationParams* p,
      const gtsam::imuBias::ConstantBias& biasHat);

  // Testable
  void print(string s = "") const;
  bool equals(
      const gtsam::PreintegratedImuMeasurementsT<PREINTEGRATION>& expected,
      double tol) const;

  // Standard Interface
  @pybind_lambda
  void integrateMeasurement(
      const gtsam::Vector3& measuredAcc,
      const gtsam::Vector3& measuredOmega, double dt);
  void integrateMeasurements(gtsam::ConstMatrixView measuredAccs,
                             gtsam::ConstMatrixView measuredOmegas,
                             gtsam::ConstMatrixView dts);
  void resetIntegration();
  void resetIntegrationAndSetBias(const gtsam::imuBias::ConstantBias& biasHat);

  gtsam::Matrix preintMeasCov() const;
  gtsam::Matrix9 residualCovariance() const;
  gtsam::Matrix9 residualCovarianceAt(const gtsam::Rot3& predictedAttitude) const;
  @pybind_lambda
  gtsam::Vector9 preintegrated() const;
  double deltaTij() const;
  gtsam::Rot3 deltaRij() const;
  gtsam::Vector3 deltaPij() const;
  gtsam::Vector3 deltaVij() const;
  gtsam::NavState deltaXij() const;
  gtsam::Vector3 so3TangentAt(double t) const;
  gtsam::Matrix deskewPoints(gtsam::ConstMatrixView points,
      const gtsam::Vector3& velocity_i = gtsam::Vector3::Zero()) const;
  gtsam::Matrix deskewPointsAtTimes(gtsam::ConstMatrixView points,
      const gtsam::Vector& times,
      const gtsam::Vector3& velocity_i = gtsam::Vector3::Zero()) const;
  const gtsam::imuBias::ConstantBias& biasHat() const;
  gtsam::Vector6 biasHatVector() const;
  gtsam::NavState predict(const gtsam::NavState& state_i,
      const gtsam::imuBias::ConstantBias& bias_i,
      gtsam::OptionalJacobian<9, 9> H1 = nullptr,
      gtsam::OptionalJacobian<9, 6> H2 = nullptr) const;
  static This Merge(const This& pim01, const This& pim12);
};

typedef gtsam::PreintegratedImuMeasurementsT<
    gtsam::ManifoldPreintegration> PreintegratedImuMeasurementsManifold;
typedef gtsam::PreintegratedImuMeasurementsT<
    gtsam::TangentPreintegration> PreintegratedImuMeasurementsTangent;
typedef gtsam::PreintegratedImuMeasurementsT<
    gtsam::LieGroupPreintegration> PreintegratedImuMeasurementsLieGroup;
@serializable
typedef gtsam::PreintegratedImuMeasurementsT<
    gtsam::GalileanPreintegration> PreintegratedImuMeasurementsG;

virtual class ImuFactor: gtsam::NoiseModelFactor {
  ImuFactor(gtsam::Key pose_i, gtsam::Key vel_i, gtsam::Key pose_j, gtsam::Key vel_j,
      gtsam::Key bias,
      const gtsam::PreintegratedImuMeasurements& preintegratedMeasurements);
  ImuFactor(gtsam::Key pose_i, gtsam::Key vel_i, gtsam::Key pose_j, gtsam::Key vel_j,
      gtsam::Key bias,
      const gtsam::PreintegratedImuMeasurements& preintegratedMeasurements,
      const gtsam::Rot3& predictedAttitude);

  // Standard Interface
  const gtsam::PreintegratedImuMeasurements& preintegratedMeasurements() const;
  @pybind_lambda
  static gtsam::ImuFactor* Merge(
      const gtsam::ImuFactor* f01, const gtsam::ImuFactor* f12);
  gtsam::Vector9 evaluateError(const gtsam::Pose3& pose_i,
      const gtsam::Vector3& vel_i,
      const gtsam::Pose3& pose_j, const gtsam::Vector3& vel_j,
      const gtsam::imuBias::ConstantBias& bias_i,
      gtsam::OptionalMatrixType H1 = nullptr,
      gtsam::OptionalMatrixType H2 = nullptr,
      gtsam::OptionalMatrixType H3 = nullptr,
      gtsam::OptionalMatrixType H4 = nullptr,
      gtsam::OptionalMatrixType H5 = nullptr) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class ImuFactor2: gtsam::NoiseModelFactor {
  ImuFactor2();
  ImuFactor2(gtsam::Key state_i, gtsam::Key state_j,
      gtsam::Key bias,
      const gtsam::PreintegratedImuMeasurements& preintegratedMeasurements);
  ImuFactor2(gtsam::Key state_i, gtsam::Key state_j, gtsam::Key bias,
      const gtsam::PreintegratedImuMeasurements& preintegratedMeasurements,
      const gtsam::Rot3& predictedAttitude);

  // Standard Interface
  const gtsam::PreintegratedImuMeasurements& preintegratedMeasurements() const;
  gtsam::Vector9 evaluateError(const gtsam::NavState& state_i,
                              const gtsam::NavState& state_j,
                              const gtsam::imuBias::ConstantBias& bias_i,
                              gtsam::OptionalMatrixType H1 = nullptr,
                              gtsam::OptionalMatrixType H2 = nullptr,
                              gtsam::OptionalMatrixType H3 = nullptr) const;

  // enable serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/GalileanImuFactor.h>
virtual class GalileanImuFactor: gtsam::NoiseModelFactor {
  GalileanImuFactor(
      gtsam::Key pose_i, gtsam::Key vel_i, gtsam::Key pose_j,
      gtsam::Key vel_j, gtsam::Key bias,
      const gtsam::PreintegratedImuMeasurementsG& preintegratedMeasurements);
  GalileanImuFactor(
      gtsam::Key pose_i, gtsam::Key vel_i, gtsam::Key pose_j,
      gtsam::Key vel_j, gtsam::Key bias,
      const gtsam::PreintegratedImuMeasurementsG& preintegratedMeasurements,
      const gtsam::Rot3& predictedAttitude);

  // Standard Interface
  const gtsam::PreintegratedImuMeasurementsG&
  preintegratedMeasurements() const;
  @pybind_lambda
  static gtsam::GalileanImuFactor* Merge(
      const gtsam::GalileanImuFactor* f01, const gtsam::GalileanImuFactor* f12);
  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose_i, const gtsam::Vector3& vel_i,
      const gtsam::Pose3& pose_j, const gtsam::Vector3& vel_j,
      const gtsam::imuBias::ConstantBias& bias) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class GalileanImuFactor2: gtsam::NoiseModelFactor {
  GalileanImuFactor2();
  GalileanImuFactor2(
      gtsam::Key state_i, gtsam::Key state_j, gtsam::Key bias,
      const gtsam::PreintegratedImuMeasurementsG& preintegratedMeasurements);
  GalileanImuFactor2(
      gtsam::Key state_i, gtsam::Key state_j, gtsam::Key bias,
      const gtsam::PreintegratedImuMeasurementsG& preintegratedMeasurements,
      const gtsam::Rot3& predictedAttitude);

  // Standard Interface
  const gtsam::PreintegratedImuMeasurementsG&
  preintegratedMeasurements() const;
  gtsam::Vector9 evaluateError(
      const gtsam::NavState& state_i, const gtsam::NavState& state_j,
      const gtsam::imuBias::ConstantBias& bias_i,
      gtsam::OptionalMatrixType H1 = nullptr,
      gtsam::OptionalMatrixType H2 = nullptr,
      gtsam::OptionalMatrixType H3 = nullptr) const;

  // enable serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/ImuFactorWithGravity.h>
template <PIM, GRAVITY>
virtual class ImuFactorWithGravityT : gtsam::NoiseModelFactor {
  ImuFactorWithGravityT(gtsam::Key pose_i, gtsam::Key vel_i,
      gtsam::Key pose_j, gtsam::Key vel_j, gtsam::Key bias, gtsam::Key gravity,
      const PIM& preintegratedMeasurements);
  ImuFactorWithGravityT(gtsam::Key pose_i, gtsam::Key vel_i,
      gtsam::Key pose_j, gtsam::Key vel_j, gtsam::Key bias, gtsam::Key gravity,
      const PIM& preintegratedMeasurements, double gravityMagnitude);

  // Standard Interface
  const PIM& preintegratedMeasurements() const;
  @pybind_lambda
  static This* Merge(const This* f01, const This* f12);
  double gravityMagnitude() const;
  gtsam::Vector evaluateError(const gtsam::Pose3& pose_i,
      const gtsam::Vector3& vel_i, const gtsam::Pose3& pose_j,
      const gtsam::Vector3& vel_j,
      const gtsam::imuBias::ConstantBias& bias_i,
      const GRAVITY& gravity) const;

  // enable serialization functionality
  void serialize() const;
};

// Gravity direction as an optimized Unit3 with fixed magnitude:
typedef gtsam::ImuFactorWithGravityT<gtsam::PreintegratedImuMeasurements,
                                     gtsam::Unit3>
    ImuFactorWithGravityDirection;
// Gravity as a free Point3 vector, direction and magnitude both optimized:
typedef gtsam::ImuFactorWithGravityT<gtsam::PreintegratedImuMeasurements,
                                     gtsam::Point3>
    ImuFactorWithGravityVector;

template <PIM, GRAVITY>
virtual class ImuFactor2WithGravityT : gtsam::NoiseModelFactor {
  ImuFactor2WithGravityT(gtsam::Key state_i, gtsam::Key state_j,
      gtsam::Key bias, gtsam::Key gravity, const PIM& preintegratedMeasurements);
  ImuFactor2WithGravityT(gtsam::Key state_i, gtsam::Key state_j,
      gtsam::Key bias, gtsam::Key gravity, const PIM& preintegratedMeasurements,
      double gravityMagnitude);

  // Standard Interface
  const PIM& preintegratedMeasurements() const;
  double gravityMagnitude() const;
  gtsam::Vector9 evaluateError(const gtsam::NavState& state_i,
      const gtsam::NavState& state_j,
      const gtsam::imuBias::ConstantBias& bias_i, const GRAVITY& gravity,
      gtsam::OptionalMatrixType H1 = nullptr,
      gtsam::OptionalMatrixType H2 = nullptr,
      gtsam::OptionalMatrixType H3 = nullptr,
      gtsam::OptionalMatrixType H4 = nullptr) const;

  // enable serialization functionality
  void serialize() const;
};

// Gravity direction as an optimized Unit3 with fixed magnitude:
typedef gtsam::ImuFactor2WithGravityT<gtsam::PreintegratedImuMeasurements,
                                      gtsam::Unit3>
    ImuFactor2WithGravityDirection;
// Gravity as a free Point3 vector, direction and magnitude both optimized:
typedef gtsam::ImuFactor2WithGravityT<gtsam::PreintegratedImuMeasurements,
                                      gtsam::Point3>
    ImuFactor2WithGravityVector;

#include <gtsam/navigation/CombinedImuFactor.h>
virtual class PreintegrationCombinedParams : gtsam::PreintegrationParams {
  PreintegrationCombinedParams(const gtsam::Vector3& n_gravity);

  static gtsam::PreintegrationCombinedParams* MakeSharedD(double g = 9.81);
  static gtsam::PreintegrationCombinedParams* MakeSharedU(double g = 9.81);

  void setBiasAccCovariance(const gtsam::Matrix3& cov);
  void setBiasOmegaCovariance(const gtsam::Matrix3& cov);
  
  const gtsam::Matrix3& getBiasAccCovariance() const;
  const gtsam::Matrix3& getBiasOmegaCovariance() const;

  // enabling serialization functionality
  void serialize() const;
};

class PreintegratedCombinedMeasurements {
  // Constructors
  PreintegratedCombinedMeasurements(
      const gtsam::PreintegrationCombinedParams* params);
  PreintegratedCombinedMeasurements(
      const gtsam::PreintegrationCombinedParams* params,
      const gtsam::imuBias::ConstantBias& bias);
  // Testable
  void print(string s = "Preintegrated Measurements:") const;
  bool equals(
      const gtsam::PreintegratedCombinedMeasurements& expected,
      double tol) const;

  // Standard Interface
  void integrateMeasurement(
      const gtsam::Vector3& measuredAcc,
      const gtsam::Vector3& measuredOmega, double deltaT);
  void integrateMeasurements(gtsam::ConstMatrixView measuredAccs,
                             gtsam::ConstMatrixView measuredOmegas,
                             gtsam::ConstMatrixView dts);
  void resetIntegration();
  void resetIntegrationAndSetBias(const gtsam::imuBias::ConstantBias& biasHat);

  gtsam::Matrix preintMeasCov() const;
  gtsam::Matrix residualCovariance() const;
  gtsam::Matrix residualCovarianceAt(const gtsam::Rot3& predictedAttitude) const;
  double deltaTij() const;
  gtsam::Rot3 deltaRij() const;
  gtsam::Vector3 deltaPij() const;
  gtsam::Vector3 deltaVij() const;
  gtsam::Vector3 so3TangentAt(double t) const;
  gtsam::Matrix deskewPoints(gtsam::ConstMatrixView points,
      const gtsam::Vector3& velocity_i = gtsam::Vector3::Zero()) const;
  gtsam::Matrix deskewPointsAtTimes(gtsam::ConstMatrixView points,
      const gtsam::Vector& times,
      const gtsam::Vector3& velocity_i = gtsam::Vector3::Zero()) const;
  const gtsam::imuBias::ConstantBias& biasHat() const;
  gtsam::Vector6 biasHatVector() const;
  gtsam::NavState predict(const gtsam::NavState& state_i,
      const gtsam::imuBias::ConstantBias& bias,
      gtsam::OptionalJacobian<9, 9> H1 = nullptr,
      gtsam::OptionalJacobian<9, 6> H2 = nullptr) const;

  // enable serialization functionality
  void serialize() const;
};

template<PREINTEGRATION>
class PreintegratedCombinedMeasurementsT {
  PreintegratedCombinedMeasurementsT(
      const gtsam::PreintegrationCombinedParams* p);
  PreintegratedCombinedMeasurementsT(
      const gtsam::PreintegrationCombinedParams* p,
      const gtsam::imuBias::ConstantBias& biasHat);

  void print(string s = "Preintegrated Measurements:") const;
  bool equals(
      const gtsam::PreintegratedCombinedMeasurementsT<PREINTEGRATION>& expected,
      double tol) const;

  @pybind_lambda
  void integrateMeasurement(
      const gtsam::Vector3& measuredAcc,
      const gtsam::Vector3& measuredOmega, double dt);
  void integrateMeasurements(gtsam::ConstMatrixView measuredAccs,
                             gtsam::ConstMatrixView measuredOmegas,
                             gtsam::ConstMatrixView dts);
  void resetIntegration();
  void resetIntegrationAndSetBias(
      const gtsam::imuBias::ConstantBias& biasHat);

  gtsam::Matrix preintMeasCov() const;
  gtsam::Matrix residualCovariance() const;
  gtsam::Matrix residualCovarianceAt(const gtsam::Rot3& predictedAttitude) const;
  @pybind_lambda
  gtsam::Vector9 preintegrated() const;
  double deltaTij() const;
  gtsam::Rot3 deltaRij() const;
  gtsam::Vector3 deltaPij() const;
  gtsam::Vector3 deltaVij() const;
  gtsam::Vector3 so3TangentAt(double t) const;
  gtsam::Matrix deskewPoints(gtsam::ConstMatrixView points,
      const gtsam::Vector3& velocity_i = gtsam::Vector3::Zero()) const;
  gtsam::Matrix deskewPointsAtTimes(gtsam::ConstMatrixView points,
      const gtsam::Vector& times,
      const gtsam::Vector3& velocity_i = gtsam::Vector3::Zero()) const;
  const gtsam::imuBias::ConstantBias& biasHat() const;
  gtsam::Vector6 biasHatVector() const;
  gtsam::NavState predict(const gtsam::NavState& state_i,
      const gtsam::imuBias::ConstantBias& bias_i,
      gtsam::OptionalJacobian<9, 9> H1 = nullptr,
      gtsam::OptionalJacobian<9, 6> H2 = nullptr) const;
};

virtual class CombinedImuFactor: gtsam::NoiseModelFactor {
  CombinedImuFactor(gtsam::Key pose_i, gtsam::Key vel_i, gtsam::Key pose_j, gtsam::Key vel_j,
      gtsam::Key bias_i, gtsam::Key bias_j,
      const gtsam::PreintegratedCombinedMeasurements& CombinedPreintegratedMeasurements);
  CombinedImuFactor(gtsam::Key pose_i, gtsam::Key vel_i,
      gtsam::Key pose_j, gtsam::Key vel_j, gtsam::Key bias_i, gtsam::Key bias_j,
      const gtsam::PreintegratedCombinedMeasurements& preintegratedMeasurements,
      const gtsam::Rot3& predictedAttitude);

  // Standard Interface
  const gtsam::PreintegratedCombinedMeasurements&
  preintegratedMeasurements() const;
  gtsam::Vector evaluateError(const gtsam::Pose3& pose_i,
      const gtsam::Vector3& vel_i,
      const gtsam::Pose3& pose_j, const gtsam::Vector3& vel_j,
      const gtsam::imuBias::ConstantBias& bias_i,
      const gtsam::imuBias::ConstantBias& bias_j,
      gtsam::OptionalMatrixType H1 = nullptr,
      gtsam::OptionalMatrixType H2 = nullptr,
      gtsam::OptionalMatrixType H3 = nullptr,
      gtsam::OptionalMatrixType H4 = nullptr,
      gtsam::OptionalMatrixType H5 = nullptr,
      gtsam::OptionalMatrixType H6 = nullptr) const;

  // enable serialization functionality
  void serialize() const;
};

template<PIM>
virtual class CombinedImuFactorT: gtsam::NoiseModelFactor {
  CombinedImuFactorT(gtsam::Key pose_i, gtsam::Key vel_i,
      gtsam::Key pose_j, gtsam::Key vel_j, gtsam::Key bias_i,
      gtsam::Key bias_j, const PIM& preintegratedMeasurements);
  CombinedImuFactorT(gtsam::Key pose_i, gtsam::Key vel_i,
      gtsam::Key pose_j, gtsam::Key vel_j, gtsam::Key bias_i,
      gtsam::Key bias_j, const PIM& preintegratedMeasurements,
      const gtsam::Rot3& predictedAttitude);

  const PIM& preintegratedMeasurements() const;
  gtsam::Vector evaluateError(const gtsam::Pose3& pose_i,
      const gtsam::Vector3& vel_i,
      const gtsam::Pose3& pose_j, const gtsam::Vector3& vel_j,
      const gtsam::imuBias::ConstantBias& bias_i,
      const gtsam::imuBias::ConstantBias& bias_j,
      gtsam::OptionalMatrixType H1 = nullptr,
      gtsam::OptionalMatrixType H2 = nullptr,
      gtsam::OptionalMatrixType H3 = nullptr,
      gtsam::OptionalMatrixType H4 = nullptr,
      gtsam::OptionalMatrixType H5 = nullptr,
      gtsam::OptionalMatrixType H6 = nullptr) const;

  void serialize() const;
};

@serializable
typedef gtsam::PreintegratedCombinedMeasurementsT<
    gtsam::GalileanPreintegration> PreintegratedCombinedMeasurementsG;
typedef gtsam::CombinedImuFactorT<
    gtsam::PreintegratedCombinedMeasurementsG> GalileanCombinedImuFactor;

typedef gtsam::PreintegratedCombinedMeasurementsT<
    gtsam::ManifoldPreintegration>
    PreintegratedCombinedMeasurementsManifold;
typedef gtsam::PreintegratedCombinedMeasurementsT<
    gtsam::LieGroupPreintegration>
    PreintegratedCombinedMeasurementsLieGroup;

#include <gtsam/navigation/CombinedImuFactorWithGravity.h>
template <PIM, GRAVITY>
virtual class CombinedImuFactorWithGravityT : gtsam::NoiseModelFactor {
  CombinedImuFactorWithGravityT(gtsam::Key pose_i, gtsam::Key vel_i,
      gtsam::Key pose_j, gtsam::Key vel_j, gtsam::Key bias_i, gtsam::Key bias_j,
      gtsam::Key gravity, const PIM& preintegratedMeasurements);
  CombinedImuFactorWithGravityT(gtsam::Key pose_i, gtsam::Key vel_i,
      gtsam::Key pose_j, gtsam::Key vel_j, gtsam::Key bias_i, gtsam::Key bias_j,
      gtsam::Key gravity, const PIM& preintegratedMeasurements,
      double gravityMagnitude);

  // Standard Interface
  const PIM& preintegratedMeasurements() const;
  double gravityMagnitude() const;
  gtsam::Vector evaluateError(const gtsam::Pose3& pose_i,
      const gtsam::Vector3& vel_i, const gtsam::Pose3& pose_j,
      const gtsam::Vector3& vel_j,
      const gtsam::imuBias::ConstantBias& bias_i,
      const gtsam::imuBias::ConstantBias& bias_j,
      const GRAVITY& gravity) const;

  // enable serialization functionality
  void serialize() const;
};

// Gravity direction as an optimized Unit3 with fixed magnitude:
typedef gtsam::CombinedImuFactorWithGravityT<
    gtsam::PreintegratedCombinedMeasurements, gtsam::Unit3>
    CombinedImuFactorWithGravityDirection;
// Gravity as a free Point3 vector, direction and magnitude both optimized:
typedef gtsam::CombinedImuFactorWithGravityT<
    gtsam::PreintegratedCombinedMeasurements, gtsam::Point3>
    CombinedImuFactorWithGravityVector;

#include <gtsam/navigation/AHRSFactor.h>
class PreintegratedAhrsMeasurements {
  // Standard Constructor
  PreintegratedAhrsMeasurements(
      const gtsam::PreintegratedRotationParams* params,
      const gtsam::Vector3& biasHat = gtsam::Vector3::Zero());
  PreintegratedAhrsMeasurements(
      const gtsam::PreintegratedRotationParams* p,
      const gtsam::Vector3& bias_hat, double deltaTij,
                                const gtsam::Rot3& deltaRij,
                                const gtsam::Matrix3& delRdelBiasOmega,
                                const gtsam::Matrix3& preint_meas_cov);
  PreintegratedAhrsMeasurements(const gtsam::PreintegratedAhrsMeasurements& rhs);

  // Testable
  void print(string s = "Preintegrated Measurements: ") const;
  bool equals(const gtsam::PreintegratedAhrsMeasurements& expected,
              double tol) const;

  // get Data
  const gtsam::Rot3& deltaRij() const;
  const double& deltaTij() const;
  const gtsam::Vector3& biasHat() const;
  const gtsam::Matrix3& preintMeasCov() const;

  // Standard Interface
  void integrateMeasurement(const gtsam::Vector3& measuredOmega,
                            double deltaT);
  void resetIntegration() ;

  // enable serialization functionality
  void serialize() const;
};

virtual class AHRSFactor : gtsam::NoiseModelFactor {
  AHRSFactor(gtsam::Key rot_i, gtsam::Key rot_j, gtsam::Key bias,
    const gtsam::PreintegratedAhrsMeasurements& preintegratedMeasurements);

  // Standard Interface
  const gtsam::PreintegratedAhrsMeasurements&
  preintegratedMeasurements() const;
  gtsam::Vector evaluateError(const gtsam::Rot3& rot_i, const gtsam::Rot3& rot_j,
      const gtsam::Vector3& bias) const;
  // enable serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/AttitudeFactor.h>
template<VALUE = {gtsam::Rot3, gtsam::Pose3, gtsam::NavState, gtsam::Gal3,
                  gtsam::Se23, gtsam::ExtendedPose3d}>
virtual class AttitudeFactor : gtsam::NoiseModelFactor {
  AttitudeFactor(gtsam::Key key, const gtsam::Unit3& nRef,
                 const gtsam::noiseModel::Base* model,
                 const gtsam::Unit3& bMeasured);
  AttitudeFactor(gtsam::Key key, const gtsam::Unit3& nRef,
                 const gtsam::noiseModel::Base* model);
  AttitudeFactor();
  const gtsam::Unit3& nRef() const;
  const gtsam::Unit3& bMeasured() const;
  gtsam::Vector evaluateError(const VALUE& value) const;

  // enable serialization functionality
  void serialize() const;
};


#include <gtsam/navigation/HeadingFactor.h>
template<VALUE = {gtsam::Rot3, gtsam::Pose3, gtsam::NavState, gtsam::Gal3,
                  gtsam::Se23, gtsam::ExtendedPose3d}>
virtual class HeadingFactor : gtsam::NoiseModelFactor {
  HeadingFactor(gtsam::Key key, double measured,
                const gtsam::noiseModel::Base* model,
                const gtsam::Unit3& bDirection,
                const gtsam::Unit3& nReference, const gtsam::Unit3& nAxis);
  HeadingFactor(gtsam::Key key, double measured,
                const gtsam::noiseModel::Base* model,
                const gtsam::Unit3& bDirection);
  HeadingFactor(gtsam::Key key, double measured,
                const gtsam::noiseModel::Base* model);
  double measured() const;
  gtsam::Unit3 bDirection() const;
  gtsam::Unit3 nReference() const;
  gtsam::Unit3 nAxis() const;
  double heading(const gtsam::Rot3& nRb,
                 gtsam::OptionalJacobian<1, 3> H = nullptr) const;
  gtsam::Vector evaluateError(const VALUE& value) const;

  // enable serialization functionality
  void serialize() const;
};

template<VALUE = {gtsam::Rot3, gtsam::Pose3, gtsam::NavState, gtsam::Gal3,
                  gtsam::Se23, gtsam::ExtendedPose3d}>
virtual class HeadingFactorCalib : gtsam::NoiseModelFactor {
  HeadingFactorCalib(gtsam::Key key, gtsam::Key offsetKey, double measured,
                     const gtsam::noiseModel::Base* model,
                     const gtsam::Unit3& bDirection,
                     const gtsam::Unit3& nReference,
                     const gtsam::Unit3& nAxis);
  HeadingFactorCalib(gtsam::Key key, gtsam::Key offsetKey, double measured,
                     const gtsam::noiseModel::Base* model,
                     const gtsam::Unit3& bDirection);
  HeadingFactorCalib(gtsam::Key key, gtsam::Key offsetKey, double measured,
                     const gtsam::noiseModel::Base* model);
  double measured() const;
  gtsam::Unit3 bDirection() const;
  gtsam::Unit3 nReference() const;
  gtsam::Unit3 nAxis() const;
  double heading(const gtsam::Rot3& nRb,
                 gtsam::OptionalJacobian<1, 3> H = nullptr) const;
  gtsam::Vector evaluateError(const VALUE& value, const double& offset) const;

  // enable serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/BarometricFactor.h>
virtual class BarometricFactor : gtsam::NoiseModelFactor {
  BarometricFactor();
  BarometricFactor(gtsam::Key key, gtsam::Key baroKey, const double& baroIn,
                   const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  const double& measurementIn() const;
  double heightOut(double n) const;
  double baroOut(const double& meters) const;
  gtsam::Vector evaluateError(const gtsam::Pose3& p, const double& b) const;

  // enable serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/ConstantVelocityFactor.h>
class ConstantVelocityFactor : gtsam::NoiseModelFactor {
  ConstantVelocityFactor(gtsam::Key i, gtsam::Key j, double dt, const gtsam::noiseModel::Base* model);
  gtsam::Vector evaluateError(const gtsam::NavState &x1, const gtsam::NavState &x2) const;
};

#include <gtsam/navigation/MagFactor.h>

class MagFactor: gtsam::NoiseModelFactor {
  MagFactor(gtsam::Key key, const gtsam::Point3& measured, double scale,
      const gtsam::Unit3& direction, const gtsam::Point3& bias,
      const gtsam::noiseModel::Base* model);
  gtsam::Vector evaluateError(const gtsam::Rot2& nRb,
                              gtsam::OptionalMatrixType H = nullptr) const;
};

class MagFactor1: gtsam::NoiseModelFactor {
  MagFactor1(gtsam::Key key, const gtsam::Point3& measured, double scale,
      const gtsam::Unit3& direction, const gtsam::Point3& bias,
      const gtsam::noiseModel::Base* model);
  gtsam::Vector evaluateError(const gtsam::Rot3& nRb,
                              gtsam::OptionalMatrixType H = nullptr) const;
};

#include <gtsam/geometry/Pose2.h>
#include <gtsam/navigation/MagPoseFactor.h>
template <POSE = {gtsam::Pose2, gtsam::Pose3}>
virtual class MagPoseFactor : gtsam::NoiseModelFactor {
  MagPoseFactor(gtsam::Key pose_key,
    const POSE::Translation& measured, double scale,
    const POSE::Translation& direction, const POSE::Translation& bias,
    const gtsam::noiseModel::Base* noiseModel);
  MagPoseFactor(gtsam::Key pose_key,
      const POSE::Translation& measured, double scale,
      const POSE::Translation& direction, const POSE::Translation& bias,
      const gtsam::noiseModel::Base* noiseModel, const POSE& body_P_sensor);
    gtsam::Vector evaluateError(const POSE& nPb,
                                gtsam::OptionalMatrixType H = nullptr) const;
};

#include <gtsam/navigation/Scenario.h>
virtual class Scenario {
  gtsam::Pose3 pose(double t) const;
  gtsam::Vector3 omega_b(double t) const;
  gtsam::Vector3 alpha_b(double t) const;
  gtsam::Vector3 velocity_n(double t) const;
  gtsam::Vector3 acceleration_n(double t) const;
  gtsam::Rot3 rotation(double t) const;
  gtsam::NavState navState(double t) const;
  gtsam::Gal3 gal3(double t) const;
  gtsam::Vector3 velocity_b(double t) const;
  gtsam::Vector3 acceleration_b(double t) const;
};

virtual class ConstantTwistScenario : gtsam::Scenario {
  ConstantTwistScenario(const gtsam::Vector3& w,
                        const gtsam::Vector3& v);
  ConstantTwistScenario(const gtsam::Vector3& w,
                        const gtsam::Vector3& v,
                        const gtsam::Pose3& nTb0);
};

virtual class AcceleratingScenario : gtsam::Scenario {
  AcceleratingScenario(const gtsam::Rot3& nRb, const gtsam::Point3& p0,
                       const gtsam::Vector3& v0,
                       const gtsam::Vector3& a_n,
                       const gtsam::Vector3& omega_b = gtsam::Vector3::Zero());
};

virtual class DiscreteScenario : gtsam::Scenario {
  DiscreteScenario(const std::map<double, gtsam::Pose3>& poses,
                   const std::map<double, gtsam::Vector3>& angularVelocities_b,
                   const std::map<double, gtsam::Vector3>& velocities_n,
                   const std::map<double, gtsam::Vector3>& accelerations_n);

  static gtsam::DiscreteScenario FromCSV(const std::string& csv_filepath);
};

#include <gtsam/navigation/ChebyshevScenario.h>
virtual class ChebyshevScenario : gtsam::Scenario {
  ChebyshevScenario(const gtsam::NavStateSequence& samples);
  ChebyshevScenario(const std::vector<gtsam::Gal3>& samples);
  double duration() const;
};

#include <gtsam/navigation/ScenarioRunner.h>
class ScenarioRunner {
  ScenarioRunner(const gtsam::Scenario& scenario,
                 const gtsam::PreintegrationParams* p,
                 double imuSampleTime,
                 const gtsam::imuBias::ConstantBias& bias);
  const gtsam::Vector3& gravity_n() const;
  gtsam::Vector3 actualAngularVelocity(double t) const;
  gtsam::Vector3 actualSpecificForce(double t) const;
  gtsam::Vector3 measuredAngularVelocity(double t) const;
  gtsam::Vector3 measuredSpecificForce(double t) const;
  double imuSampleTime() const;
  gtsam::PreintegratedImuMeasurements integrate(
      double T,
      const gtsam::imuBias::ConstantBias& estimatedBias =
          gtsam::imuBias::ConstantBias(),
      bool corrupted = false) const;
  gtsam::NavState predict(
      const gtsam::PreintegratedImuMeasurements& pim,
      const gtsam::imuBias::ConstantBias& estimatedBias =
          gtsam::imuBias::ConstantBias()) const;
  gtsam::Matrix9 estimateCovariance(
      double T, size_t N = 1000,
      const gtsam::imuBias::ConstantBias& estimatedBias =
          gtsam::imuBias::ConstantBias()) const;
  gtsam::Matrix6 estimateNoiseCovariance(size_t N = 1000) const;
};

#include <gtsam/navigation/NhcFactor.h>
virtual class NhcFactor : gtsam::NoiseModelFactor {
  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            const gtsam::Vector3& leverArm,
            const gtsam::noiseModel::Base* model);
  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            const gtsam::Vector3& leverArm,
            const gtsam::noiseModel::Base* model,
            const gtsam::Rot3& mountRotation);

  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            const gtsam::Vector3& leverArm, const gtsam::Rot3& rotation,
            const gtsam::noiseModel::Base* model);
  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            const gtsam::Vector3& leverArm, gtsam::Key pitchYawKey,
            const gtsam::noiseModel::Base* model);
  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            const gtsam::Vector3& leverArm, gtsam::Key pitchYawKey, const gtsam::Rot3& reference,
            const gtsam::noiseModel::Base* model);
  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            gtsam::Key leverArmKey,
            const gtsam::noiseModel::Base* model);
  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            gtsam::Key leverArmKey, const gtsam::Rot3& rotation,
            const gtsam::noiseModel::Base* model);
  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            gtsam::Key leverArmKey, gtsam::Key pitchYawKey,
            const gtsam::noiseModel::Base* model);
  NhcFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
            const gtsam::Vector3& angularVelocity,
            gtsam::Key leverArmKey, gtsam::Key pitchYawKey, const gtsam::Rot3& reference,
            const gtsam::noiseModel::Base* model);

  static gtsam::Rot3 MountRotation(
      const gtsam::Vector2& mountPitchYawCorrection);
  static gtsam::Rot3 MountRotation(
      const gtsam::Vector2& mountPitchYawCorrection,
      const gtsam::Rot3& mountRotation);

  // Standard Interface
  gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                              const gtsam::Vector3& velocity) const;
  const gtsam::Vector3& angularVelocity() const;
  const gtsam::Vector3& leverArm() const;
  const gtsam::Rot3& mountRotation() const;

  // enabling serialization functionality
  void serialize() const;
};

virtual class NhcFactorCalib : gtsam::NoiseModelFactor {
  NhcFactorCalib(gtsam::Key poseKey, gtsam::Key velocityKey,
                 gtsam::Key mountPitchYawCorrectionKey,
                 const gtsam::Vector3& angularVelocity,
                 const gtsam::Vector3& leverArm,
                 const gtsam::noiseModel::Base* model);
  NhcFactorCalib(gtsam::Key poseKey, gtsam::Key velocityKey,
                 gtsam::Key mountPitchYawCorrectionKey,
                 const gtsam::Vector3& angularVelocity,
                 const gtsam::Vector3& leverArm,
                 const gtsam::noiseModel::Base* model,
                 const gtsam::Rot3& mountRotation);

  static gtsam::Rot3 MountRotation(
      const gtsam::Vector2& mountPitchYawCorrection);
  static gtsam::Rot3 MountRotation(
      const gtsam::Vector2& mountPitchYawCorrection,
      const gtsam::Rot3& mountRotation);

  // Standard Interface
  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose, const gtsam::Vector3& velocity,
      const gtsam::Vector2& mountPitchYawCorrection) const;
  const gtsam::Vector3& angularVelocity() const;
  const gtsam::Vector3& leverArm() const;
  const gtsam::Rot3& mountRotation() const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/BodyVelocityFactor.h>
virtual class BodyVelocityFactor : gtsam::NoiseModelFactor {
  BodyVelocityFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
                     const gtsam::Vector3& measured,
                     const gtsam::noiseModel::Base* model);
  BodyVelocityFactor(gtsam::Key poseKey, gtsam::Key velocityKey,
                     const gtsam::Vector3& measured,
                     const gtsam::noiseModel::Base* model,
                     const gtsam::Vector3& angularVelocity,
                     const gtsam::Pose3& body_P_sensor);

  static gtsam::Vector3 SensorVelocity(
      const gtsam::Pose3& pose, const gtsam::Vector3& velocity,
      const gtsam::Vector3& angularVelocity, const gtsam::Pose3& body_P_sensor,
      gtsam::OptionalJacobian<3, 6> H_pose = nullptr,
      gtsam::OptionalJacobian<3, 3> H_velocity = nullptr,
      gtsam::OptionalJacobian<3, 6> H_body_P_sensor = nullptr);

  // Standard Interface
  gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                              const gtsam::Vector3& velocity) const;
  const gtsam::Vector3& measured() const;
  const gtsam::Vector3& angularVelocity() const;
  const gtsam::Pose3& body_P_sensor() const;

  // enabling serialization functionality
  void serialize() const;
};

virtual class BodyVelocityFactorCalib : gtsam::NoiseModelFactor {
  BodyVelocityFactorCalib(gtsam::Key poseKey, gtsam::Key velocityKey,
                          gtsam::Key sensorPoseKey, gtsam::Key scaleKey,
                          const gtsam::Vector3& measured,
                          const gtsam::noiseModel::Base* model,
                          const gtsam::Vector3& angularVelocity);

  // Standard Interface
  gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                              const gtsam::Vector3& velocity,
                              const gtsam::Pose3& body_P_sensor,
                              const double& scale) const;
  const gtsam::Vector3& measured() const;
  const gtsam::Vector3& angularVelocity() const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/TwoStateClockFactor.h>

virtual class TwoStateClockFactor : gtsam::NoiseModelFactor {
  TwoStateClockFactor(gtsam::Key previousClockKey, gtsam::Key currentClockKey,
                     double deltaTime, const gtsam::noiseModel::Base* model);
  TwoStateClockFactor(gtsam::Key previousClockKey, gtsam::Key currentClockKey,
                     double deltaTime, double biasSpectralDensity,
                     double driftSpectralDensity);
  static gtsam::TwoStateClockFactor FromAllan(
      gtsam::Key previousClockKey, gtsam::Key currentClockKey, double deltaTime,
      double whiteFrequencyCoefficient, double randomWalkFrequencyCoefficient);
  double dt() const;
  gtsam::Vector evaluateError(const gtsam::Vector2& previousClock,
                              const gtsam::Vector2& currentClock) const;
  void serialize() const;
};

virtual class TwoStateClockFactorScalar : gtsam::NoiseModelFactor {
  TwoStateClockFactorScalar(gtsam::Key previousBiasKey, gtsam::Key previousDriftKey,
                           gtsam::Key currentBiasKey, gtsam::Key currentDriftKey,
                           double deltaTime, const gtsam::noiseModel::Base* model);
  TwoStateClockFactorScalar(gtsam::Key previousBiasKey, gtsam::Key previousDriftKey,
                           gtsam::Key currentBiasKey, gtsam::Key currentDriftKey,
                           double deltaTime, double biasSpectralDensity,
                           double driftSpectralDensity);
  static gtsam::TwoStateClockFactorScalar FromAllan(
      gtsam::Key previousBiasKey, gtsam::Key previousDriftKey,
      gtsam::Key currentBiasKey, gtsam::Key currentDriftKey, double deltaTime,
      double whiteFrequencyCoefficient, double randomWalkFrequencyCoefficient);
  double dt() const;
  gtsam::Vector evaluateError(const double& previousBias, const double& previousDrift,
                              const double& currentBias, const double& currentDrift) const;
  void serialize() const;
};
}
