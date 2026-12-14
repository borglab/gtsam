//*************************************************************************
// navigation_gnss: GNSS factors and ambiguity resolution, kept separate from
// navigation.i to reduce wrapper compile time and build memory.
// Author: Frank Dellaert
//*************************************************************************

namespace gtsam {

#include <gtsam/base/Lattice.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <gtsam/navigation/GPSFactor.h>
virtual class GPSFactor : gtsam::NoiseModelFactor{
  GPSFactor(gtsam::Key key, const gtsam::Point3& gpsIn,
            const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  const gtsam::Point3& measurementIn() const;
  gtsam::Vector evaluateError(const gtsam::Pose3& nTb) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class GPSFactorArm : gtsam::NoiseModelFactor{
  GPSFactorArm(gtsam::Key key, const gtsam::Point3& gpsIn,
            const gtsam::Point3& leverArm,
            const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  const gtsam::Point3& measurementIn() const;
  gtsam::Vector evaluateError(const gtsam::Pose3& nTb) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class GPSFactorArmCalib : gtsam::NoiseModelFactor{
  GPSFactorArmCalib(gtsam::Key key1, gtsam::Key key2, const gtsam::Point3& gpsIn,
            const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  const gtsam::Point3& measurementIn() const;
  gtsam::Vector evaluateError(const gtsam::Pose3& nTb,
                              const gtsam::Point3& leverArm) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class GPSFactor2 : gtsam::NoiseModelFactor {
  GPSFactor2(gtsam::Key key, const gtsam::Point3& gpsIn,
            const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  const gtsam::Point3& measurementIn() const;
  gtsam::Vector evaluateError(const gtsam::NavState& nTb) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class GPSFactor2Arm : gtsam::NoiseModelFactor{
  GPSFactor2Arm(gtsam::Key key, const gtsam::Point3& gpsIn,
            const gtsam::Point3& leverArm,
            const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  const gtsam::Point3& measurementIn() const;
  gtsam::Vector evaluateError(const gtsam::NavState& nTb) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class GPSFactor2ArmCalib : gtsam::NoiseModelFactor{
  GPSFactor2ArmCalib(gtsam::Key key1, gtsam::Key key2, const gtsam::Point3& gpsIn,
            const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  const gtsam::Point3& measurementIn() const;
  gtsam::Vector evaluateError(const gtsam::NavState& nTb,
                              const gtsam::Point3& leverArm) const;

  // enable serialization functionality
  void serialize() const;
};

#include <gtsam/navigation/PseudorangeFactor.h>
class PseudorangeMeasurement {
  PseudorangeMeasurement();
  PseudorangeMeasurement(double measuredPseudorange,
                         const gtsam::Point3& satellitePosition,
                         double satelliteClockBias = 0.0, double sigma = 1.0);
  void print(string s = "") const;
  bool equals(const gtsam::PseudorangeMeasurement& other,
              double tol = 1e-9) const;
  void serialize() const;
};

virtual class PseudorangeFactor : gtsam::NonlinearFactor {
  PseudorangeFactor(
      gtsam::Key receiverPositionKey, gtsam::Key receiverClockBiasKey,
      std::vector<gtsam::PseudorangeMeasurement> measurements =
          std::vector<gtsam::PseudorangeMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  PseudorangeFactor(gtsam::Key receiverPositionKey,
                    gtsam::Key receiverClockBiasKey, double measuredPseudorange,
                    const gtsam::Point3& satellitePosition,
                    double satelliteClockBias,
                    const gtsam::noiseModel::Base* model);

  void add(const gtsam::PseudorangeMeasurement& measurement);

  // Standard Interface
  gtsam::Vector evaluateError(
      const gtsam::Point3& receiverPosition, const double& receiverClockBias,
      gtsam::OptionalMatrixType HreceiverPos = nullptr,
      gtsam::OptionalMatrixType HreceiverClockBias = nullptr) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class UndifferencedPseudorangeFactor : gtsam::NoiseModelFactor {
  UndifferencedPseudorangeFactor(gtsam::Key receiverPositionKey,
                              gtsam::Key receiverClockBiasKey,
                              gtsam::Key tropoZenithWetKey,
                              gtsam::Key slantIonoKey,
                              double measuredPseudorange,
                              const gtsam::Point3& satellitePosition,
                              double tropoWetMapping, double ionoCoefficient,
                              double satelliteClockBias,
                              const gtsam::noiseModel::Base* model);


  gtsam::Vector evaluateError(const gtsam::Point3& receiverPosition,
                              const double& receiverClockBias,
                              const double& tropoZenithWet,
                              const double& slantIono) const;
  double tropoMapping() const;
  double ionoCoefficient() const;

  void serialize() const;
};

virtual class UndifferencedPseudorangeFactorArm : gtsam::NoiseModelFactor {
  UndifferencedPseudorangeFactorArm(gtsam::Key poseKey,
                                 gtsam::Key receiverClockBiasKey,
                                 gtsam::Key tropoZenithWetKey,
                                 gtsam::Key slantIonoKey,
                                 double measuredPseudorange,
                                 const gtsam::Point3& satellitePosition,
                                 const gtsam::Point3& leverArm,
                                 double tropoWetMapping, double ionoCoefficient,
                                 double satelliteClockBias,
                                 const gtsam::noiseModel::Base* model);
  UndifferencedPseudorangeFactorArm(gtsam::Key poseKey,
                                 gtsam::Key receiverClockBiasKey,
                                 gtsam::Key tropoZenithWetKey,
                                 gtsam::Key slantIonoKey,
                                 double measuredPseudorange,
                                 const gtsam::Point3& satellitePosition,
                                 const gtsam::Point3& leverArm,
                                 const gtsam::Pose3& ecef_T_nav,
                                 double tropoWetMapping, double ionoCoefficient,
                                 double satelliteClockBias,
                                 const gtsam::noiseModel::Base* model);


  gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                              const double& receiverClockBias,
                              const double& tropoZenithWet,
                              const double& slantIono) const;
  const gtsam::Point3& leverArm() const;
  double tropoMapping() const;
  double ionoCoefficient() const;

  void serialize() const;
};

virtual class DifferentialPseudorangeFactor : gtsam::NoiseModelFactor {
  DifferentialPseudorangeFactor(gtsam::Key receiverPositionKey,
                                gtsam::Key receiverClockBiasKey,
                                gtsam::Key differentialCorrectionKey,
                                double measuredPseudorange,
                                const gtsam::Point3& satellitePosition,
                                double satelliteClockBias,
                                const gtsam::noiseModel::Base* model);


  gtsam::Vector evaluateError(const gtsam::Point3& receiverPosition,
                              const double& receiverClockBias,
                              const double& differentialCorrection) const;

  void serialize() const;
};

virtual class PseudorangeFactorArm : gtsam::NonlinearFactor {
  PseudorangeFactorArm(
      gtsam::Key poseKey, gtsam::Key receiverClockBiasKey,
      const gtsam::Point3& leverArm,
      std::vector<gtsam::PseudorangeMeasurement> measurements =
          std::vector<gtsam::PseudorangeMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  PseudorangeFactorArm(
      gtsam::Key poseKey, gtsam::Key receiverClockBiasKey,
      const gtsam::Point3& leverArm, const gtsam::Pose3& ecef_T_nav,
      std::vector<gtsam::PseudorangeMeasurement> measurements =
          std::vector<gtsam::PseudorangeMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  PseudorangeFactorArm(gtsam::Key poseKey,
                        gtsam::Key receiverClockBiasKey,
                        double measuredPseudorange,
                        const gtsam::Point3& satellitePosition,
                        const gtsam::Point3& leverArm,
                        double satelliteClockBias,
                        const gtsam::noiseModel::Base* model);
  PseudorangeFactorArm(gtsam::Key poseKey,
                        gtsam::Key receiverClockBiasKey,
                        double measuredPseudorange,
                        const gtsam::Point3& satellitePosition,
                        const gtsam::Point3& leverArm,
                        const gtsam::Pose3& ecef_T_nav,
                        double satelliteClockBias,
                        const gtsam::noiseModel::Base* model);

  void add(const gtsam::PseudorangeMeasurement& measurement);

  // Standard Interface
  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose, const double& receiverClockBias,
      gtsam::OptionalMatrixType H_pose = nullptr,
      gtsam::OptionalMatrixType HreceiverClockBias = nullptr) const;
  const gtsam::Point3& leverArm() const;

  // enable serialization functionality
  void serialize() const;
};

virtual class DifferentialPseudorangeFactorArm : gtsam::NoiseModelFactor {
  DifferentialPseudorangeFactorArm(gtsam::Key poseKey,
                        gtsam::Key receiverClockBiasKey,
                        gtsam::Key differentialCorrectionKey,
                        double measuredPseudorange,
                        const gtsam::Point3& satellitePosition,
                        const gtsam::Point3& leverArm,
                        double satelliteClockBias,
                        const gtsam::noiseModel::Base* model);
  DifferentialPseudorangeFactorArm(gtsam::Key poseKey,
                        gtsam::Key receiverClockBiasKey,
                        gtsam::Key differentialCorrectionKey,
                        double measuredPseudorange,
                        const gtsam::Point3& satellitePosition,
                        const gtsam::Point3& leverArm,
                        const gtsam::Pose3& ecef_T_nav,
                        double satelliteClockBias,
                        const gtsam::noiseModel::Base* model);


  gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                              const double& receiverClockBias,
                              const double& differentialCorrection) const;
  const gtsam::Point3& leverArm() const;

  void serialize() const;
};

class SingleDifferencePseudorangeMeasurement {
  SingleDifferencePseudorangeMeasurement();
  SingleDifferencePseudorangeMeasurement(
      double prRov, double prBase, const gtsam::Point3& satRov,
      const gtsam::Point3& satBase, double sigma = 1.0);
  void print(string s = "") const;
  bool equals(const gtsam::SingleDifferencePseudorangeMeasurement& other,
              double tol = 1e-9) const;
  void serialize() const;
};

virtual class DoubleDifferencePseudorangeFactor : gtsam::NoiseModelFactor {
  DoubleDifferencePseudorangeFactor(
      gtsam::Key positionKey, const gtsam::Point3& basePos,
      const gtsam::SingleDifferencePseudorangeMeasurement& reference,
      std::vector<gtsam::SingleDifferencePseudorangeMeasurement> targets =
          std::vector<gtsam::SingleDifferencePseudorangeMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);

  void add(const gtsam::SingleDifferencePseudorangeMeasurement& target);
  DoubleDifferencePseudorangeFactor(gtsam::Key positionKey,
                      double prRovRef, double prBaseRef,
                      double prRovTarget, double prBaseTarget,
                      const gtsam::Point3& satRefRov, const gtsam::Point3& satTargetRov,
                      const gtsam::Point3& satRefBase, const gtsam::Point3& satTargetBase,
                      const gtsam::Point3& basePos,
                      const gtsam::noiseModel::Base* model);
  gtsam::Vector evaluateError(const gtsam::Point3& pos) const;
  void serialize() const;
};

virtual class DoubleDifferencePseudorangeFactorArm : gtsam::NoiseModelFactor {
  DoubleDifferencePseudorangeFactorArm(
      gtsam::Key poseKey, const gtsam::Point3& basePos, const gtsam::Point3& leverArm,
      const gtsam::SingleDifferencePseudorangeMeasurement& reference,
      std::vector<gtsam::SingleDifferencePseudorangeMeasurement> targets =
          std::vector<gtsam::SingleDifferencePseudorangeMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);

  DoubleDifferencePseudorangeFactorArm(
      gtsam::Key poseKey, const gtsam::Point3& basePos,
      const gtsam::Point3& leverArm, const gtsam::Pose3& ecef_T_nav,
      const gtsam::SingleDifferencePseudorangeMeasurement& reference,
      std::vector<gtsam::SingleDifferencePseudorangeMeasurement> targets =
          std::vector<gtsam::SingleDifferencePseudorangeMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);

  void add(const gtsam::SingleDifferencePseudorangeMeasurement& target);
  DoubleDifferencePseudorangeFactorArm(gtsam::Key poseKey,
                         double prRovRef, double prBaseRef,
                         double prRovTarget, double prBaseTarget,
                         const gtsam::Point3& satRefRov, const gtsam::Point3& satTargetRov,
                         const gtsam::Point3& satRefBase, const gtsam::Point3& satTargetBase,
                         const gtsam::Point3& basePos, const gtsam::Point3& leverArm,
                         const gtsam::noiseModel::Base* model);
  DoubleDifferencePseudorangeFactorArm(gtsam::Key poseKey,
                         double prRovRef, double prBaseRef,
                         double prRovTarget, double prBaseTarget,
                         const gtsam::Point3& satRefRov, const gtsam::Point3& satTargetRov,
                         const gtsam::Point3& satRefBase, const gtsam::Point3& satTargetBase,
                         const gtsam::Point3& basePos, const gtsam::Point3& leverArm,
                         const gtsam::Pose3& ecef_T_nav,
                         const gtsam::noiseModel::Base* model);
  gtsam::Vector evaluateError(const gtsam::Pose3& pose) const;
  const gtsam::Point3& leverArm() const;
  void serialize() const;
};

#include <gtsam/navigation/DopplerFactor.h>
class DopplerMeasurement {
  DopplerMeasurement();
  DopplerMeasurement(double measuredDoppler, double wavelength,
                     const gtsam::Point3& satellitePosition,
                     const gtsam::Point3& satelliteVelocity,
                     const gtsam::Point3& receiverPosition,
                     double satelliteClockDrift = 0.0, double sigma = 1.0);
  void print(string s = "") const;
  bool equals(const gtsam::DopplerMeasurement& other, double tol = 1e-9) const;
  void serialize() const;
};

virtual class DopplerFactor : gtsam::NonlinearFactor {
  DopplerFactor(gtsam::Key velocityKey, gtsam::Key clockBiasPrevKey,
                gtsam::Key clockBiasCurrKey, double dt,
                std::vector<gtsam::DopplerMeasurement> measurements =
                    std::vector<gtsam::DopplerMeasurement>(),
                const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  DopplerFactor(gtsam::Key velocityKey, gtsam::Key clockBiasPrevKey,
                gtsam::Key clockBiasCurrKey, double measuredDoppler,
                double wavelength, const gtsam::Point3& satellitePosition,
                const gtsam::Point3& satelliteVelocity,
                const gtsam::Point3& receiverPosition, double dt,
                double satelliteClockDrift,
                const gtsam::noiseModel::Base* model);

  void add(const gtsam::DopplerMeasurement& measurement);

  gtsam::Vector evaluateError(
      const gtsam::Vector3& velocity, const double& clockBiasPrev,
      const double& clockBiasCurr,
      gtsam::OptionalMatrixType Hvelocity = nullptr,
      gtsam::OptionalMatrixType HclockBiasPrev = nullptr,
      gtsam::OptionalMatrixType HclockBiasCurr = nullptr) const;
  double measuredRangeRate() const;
  const gtsam::Point3& lineOfSight() const;
  double dt() const;
  void serialize() const;
};

virtual class DopplerFactorArm : gtsam::NonlinearFactor {
  DopplerFactorArm(gtsam::Key poseKey, gtsam::Key velocityKey,
                   gtsam::Key clockBiasPrevKey, gtsam::Key clockBiasCurrKey,
                   const gtsam::Point3& leverArm,
                   const gtsam::Point3& angularVelocity, double dt,
                   std::vector<gtsam::DopplerMeasurement> measurements =
                       std::vector<gtsam::DopplerMeasurement>(),
                   const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  DopplerFactorArm(gtsam::Key poseKey, gtsam::Key velocityKey,
                   gtsam::Key clockBiasPrevKey, gtsam::Key clockBiasCurrKey,
                   const gtsam::Point3& leverArm,
                   const gtsam::Pose3& ecef_T_nav,
                   const gtsam::Point3& angularVelocity, double dt,
                   std::vector<gtsam::DopplerMeasurement> measurements =
                       std::vector<gtsam::DopplerMeasurement>(),
                   const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  DopplerFactorArm(gtsam::Key poseKey, gtsam::Key velocityKey,
                   gtsam::Key clockBiasPrevKey, gtsam::Key clockBiasCurrKey,
                   double measuredDoppler, double wavelength,
                   const gtsam::Point3& satellitePosition,
                   const gtsam::Point3& satelliteVelocity,
                   const gtsam::Point3& receiverPosition,
                   const gtsam::Point3& leverArm,
                   const gtsam::Point3& angularVelocity, double dt,
                   double satelliteClockDrift,
                   const gtsam::noiseModel::Base* model);
  DopplerFactorArm(gtsam::Key poseKey, gtsam::Key velocityKey,
                   gtsam::Key clockBiasPrevKey, gtsam::Key clockBiasCurrKey,
                   double measuredDoppler, double wavelength,
                   const gtsam::Point3& satellitePosition,
                   const gtsam::Point3& satelliteVelocity,
                   const gtsam::Point3& receiverPosition,
                   const gtsam::Point3& leverArm, const gtsam::Pose3& ecef_T_nav,
                   const gtsam::Point3& angularVelocity, double dt,
                   double satelliteClockDrift,
                   const gtsam::noiseModel::Base* model);

  void add(const gtsam::DopplerMeasurement& measurement);

  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose, const gtsam::Vector3& velocity,
      const double& clockBiasPrev, const double& clockBiasCurr,
      gtsam::OptionalMatrixType Hpose = nullptr,
      gtsam::OptionalMatrixType Hvelocity = nullptr,
      gtsam::OptionalMatrixType HclockBiasPrev = nullptr,
      gtsam::OptionalMatrixType HclockBiasCurr = nullptr) const;
  double measuredRangeRate() const;
  const gtsam::Point3& lineOfSight() const;
  double dt() const;
  const gtsam::Point3& leverArm() const;
  void serialize() const;
};

class SingleDifferenceDopplerMeasurement {
  SingleDifferenceDopplerMeasurement();
  SingleDifferenceDopplerMeasurement(const gtsam::DopplerMeasurement& target,
                                     const gtsam::DopplerMeasurement& reference);
  SingleDifferenceDopplerMeasurement(
      double measuredDopplerTarget, double measuredDopplerRef,
      double wavelengthTarget, double wavelengthRef,
      const gtsam::Point3& satellitePosTarget,
      const gtsam::Point3& satelliteVelTarget,
      const gtsam::Point3& satellitePosRef,
      const gtsam::Point3& satelliteVelRef,
      const gtsam::Point3& receiverPosition,
      double satelliteClkDriftTarget = 0.0,
      double satelliteClkDriftRef = 0.0, double sigma = 1.0);
  void print(string s = "") const;
  bool equals(const gtsam::SingleDifferenceDopplerMeasurement& other,
              double tol = 1e-9) const;
  void serialize() const;
};

virtual class SingleDifferenceDopplerFactor : gtsam::NonlinearFactor {
  SingleDifferenceDopplerFactor(
      gtsam::Key velocityKey,
      std::vector<gtsam::SingleDifferenceDopplerMeasurement> measurements =
          std::vector<gtsam::SingleDifferenceDopplerMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  SingleDifferenceDopplerFactor(
      gtsam::Key velocityKey, double measuredDopplerTarget,
      double measuredDopplerRef, double wavelengthTarget,
      double wavelengthRef,
      const gtsam::Point3& satellitePosTarget,
      const gtsam::Point3& satelliteVelTarget,
      const gtsam::Point3& satellitePosRef,
      const gtsam::Point3& satelliteVelRef,
      const gtsam::Point3& receiverPosition,
      double satelliteClkDriftTarget, double satelliteClkDriftRef,
      const gtsam::noiseModel::Base* model);

  void add(const gtsam::SingleDifferenceDopplerMeasurement& measurement);

  gtsam::Vector evaluateError(
      const gtsam::Vector3& velocity,
      gtsam::OptionalMatrixType Hvelocity = nullptr) const;
  double offset() const;
  const gtsam::Point3& velocityCoefficient() const;
  void serialize() const;
};

virtual class SingleDifferenceDopplerFactorArm : gtsam::NonlinearFactor {
  SingleDifferenceDopplerFactorArm(
      gtsam::Key poseKey, gtsam::Key velocityKey,
      const gtsam::Point3& leverArm, const gtsam::Point3& angularVelocity,
      std::vector<gtsam::SingleDifferenceDopplerMeasurement> measurements =
          std::vector<gtsam::SingleDifferenceDopplerMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  SingleDifferenceDopplerFactorArm(
      gtsam::Key poseKey, gtsam::Key velocityKey,
      const gtsam::Point3& leverArm, const gtsam::Pose3& ecef_T_nav,
      const gtsam::Point3& angularVelocity,
      std::vector<gtsam::SingleDifferenceDopplerMeasurement> measurements =
          std::vector<gtsam::SingleDifferenceDopplerMeasurement>(),
      const gtsam::noiseModel::mEstimator::Base* robust = nullptr);
  SingleDifferenceDopplerFactorArm(
      gtsam::Key poseKey, gtsam::Key velocityKey, double measuredDopplerTarget,
      double measuredDopplerRef, double wavelengthTarget,
      double wavelengthRef,
      const gtsam::Point3& satellitePosTarget,
      const gtsam::Point3& satelliteVelTarget,
      const gtsam::Point3& satellitePosRef,
      const gtsam::Point3& satelliteVelRef,
      const gtsam::Point3& receiverPosition, const gtsam::Point3& leverArm,
      const gtsam::Point3& angularVelocity, double satelliteClkDriftTarget,
      double satelliteClkDriftRef, const gtsam::noiseModel::Base* model);
  SingleDifferenceDopplerFactorArm(
      gtsam::Key poseKey, gtsam::Key velocityKey, double measuredDopplerTarget,
      double measuredDopplerRef, double wavelengthTarget,
      double wavelengthRef,
      const gtsam::Point3& satellitePosTarget,
      const gtsam::Point3& satelliteVelTarget,
      const gtsam::Point3& satellitePosRef,
      const gtsam::Point3& satelliteVelRef,
      const gtsam::Point3& receiverPosition, const gtsam::Point3& leverArm,
      const gtsam::Pose3& ecef_T_nav, const gtsam::Point3& angularVelocity,
      double satelliteClkDriftTarget, double satelliteClkDriftRef,
      const gtsam::noiseModel::Base* model);

  void add(const gtsam::SingleDifferenceDopplerMeasurement& measurement);

  gtsam::Vector evaluateError(
      const gtsam::Pose3& pose, const gtsam::Vector3& velocity,
      gtsam::OptionalMatrixType Hpose = nullptr,
      gtsam::OptionalMatrixType Hvelocity = nullptr) const;
  double offset() const;
  const gtsam::Point3& velocityCoefficient() const;
  const gtsam::Point3& leverArm() const;
  void serialize() const;
};

#include <gtsam/navigation/CarrierPhaseFactor.h>
virtual class CarrierPhaseFactor : gtsam::NoiseModelFactor {
  CarrierPhaseFactor(gtsam::Key receiverPositionKey,
                      gtsam::Key receiverClockBiasKey,
                      gtsam::Key ambiguityKey,
                      double measuredCarrierPhaseMeters,
                      const gtsam::Point3& satellitePosition,
                      double satelliteClockBias,
                      const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  gtsam::Vector evaluateError(const gtsam::Point3& receiverPosition,
                              const double& receiverClockBias,
                              const double& ambiguity) const;

  // enable serialization functionality
  void serialize() const;
};

virtual class UndifferencedCarrierPhaseFactor : gtsam::NoiseModelFactor {
  UndifferencedCarrierPhaseFactor(gtsam::Key receiverPositionKey,
                               gtsam::Key receiverClockBiasKey,
                               gtsam::Key tropoZenithWetKey,
                               gtsam::Key slantIonoKey, gtsam::Key ambiguityKey,
                               double measuredCarrierPhaseMeters,
                               const gtsam::Point3& satellitePosition,
                               double tropoWetMapping, double ionoCoefficient,
                               double lambda_, double satelliteClockBias,
                               const gtsam::noiseModel::Base* model);


  gtsam::Vector evaluateError(const gtsam::Point3& receiverPosition,
                              const double& receiverClockBias,
                              const double& tropoZenithWet,
                              const double& slantIono,
                              const double& ambiguity) const;
  double tropoMapping() const;
  double ionoCoefficient() const;
  double wavelength() const;

  void serialize() const;
};

virtual class UndifferencedCarrierPhaseFactorArm : gtsam::NoiseModelFactor {
  UndifferencedCarrierPhaseFactorArm(gtsam::Key poseKey,
                                  gtsam::Key receiverClockBiasKey,
                                  gtsam::Key tropoZenithWetKey,
                                  gtsam::Key slantIonoKey,
                                  gtsam::Key ambiguityKey,
                                  double measuredCarrierPhaseMeters,
                                  const gtsam::Point3& satellitePosition,
                                  const gtsam::Point3& leverArm,
                                  double tropoWetMapping, double ionoCoefficient,
                                  double lambda_, double satelliteClockBias,
                                  const gtsam::noiseModel::Base* model);
  UndifferencedCarrierPhaseFactorArm(gtsam::Key poseKey,
                                  gtsam::Key receiverClockBiasKey,
                                  gtsam::Key tropoZenithWetKey,
                                  gtsam::Key slantIonoKey,
                                  gtsam::Key ambiguityKey,
                                  double measuredCarrierPhaseMeters,
                                  const gtsam::Point3& satellitePosition,
                                  const gtsam::Point3& leverArm,
                                  const gtsam::Pose3& ecef_T_nav,
                                  double tropoWetMapping, double ionoCoefficient,
                                  double lambda_, double satelliteClockBias,
                                  const gtsam::noiseModel::Base* model);


  gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                              const double& receiverClockBias,
                              const double& tropoZenithWet,
                              const double& slantIono,
                              const double& ambiguity) const;
  const gtsam::Point3& leverArm() const;
  double tropoMapping() const;
  double ionoCoefficient() const;
  double wavelength() const;

  void serialize() const;
};

virtual class CarrierPhaseFactorArm : gtsam::NoiseModelFactor {
  CarrierPhaseFactorArm(gtsam::Key poseKey,
                         gtsam::Key receiverClockBiasKey,
                         gtsam::Key ambiguityKey,
                         double measuredCarrierPhaseMeters,
                         const gtsam::Point3& satellitePosition,
                         const gtsam::Point3& leverArm,
                         double satelliteClockBias,
                         const gtsam::noiseModel::Base* model);
  CarrierPhaseFactorArm(gtsam::Key poseKey,
                         gtsam::Key receiverClockBiasKey,
                         gtsam::Key ambiguityKey,
                         double measuredCarrierPhaseMeters,
                         const gtsam::Point3& satellitePosition,
                         const gtsam::Point3& leverArm,
                         const gtsam::Pose3& ecef_T_nav,
                         double satelliteClockBias,
                         const gtsam::noiseModel::Base* model);

  // Testable

  // Standard Interface
  gtsam::Vector evaluateError(const gtsam::Pose3& pose,
                              const double& receiverClockBias,
                              const double& ambiguity) const;
  const gtsam::Point3& leverArm() const;

  // enable serialization functionality
  void serialize() const;
};


virtual class DoubleDifferenceCarrierPhaseFactor : gtsam::NoiseModelFactor {
  DoubleDifferenceCarrierPhaseFactor(gtsam::Key positionKey, gtsam::Key ambRefKey,
                       gtsam::Key ambTargetKey,
                       double cpRovRefMeters, double cpBaseRefMeters,
                       double cpRovTargetMeters, double cpBaseTargetMeters,
                       const gtsam::Point3& satRefRov, const gtsam::Point3& satTargetRov,
                       const gtsam::Point3& satRefBase, const gtsam::Point3& satTargetBase,
                       const gtsam::Point3& basePos, double lam,
                       const gtsam::noiseModel::Base* model);
  gtsam::Vector evaluateError(const gtsam::Point3& pos, const double& ambRef, const double& ambTarget) const;
  void serialize() const;
};

virtual class DoubleDifferenceCarrierPhaseFactorArm : gtsam::NoiseModelFactor {
  DoubleDifferenceCarrierPhaseFactorArm(gtsam::Key poseKey, gtsam::Key ambRefKey, gtsam::Key ambTargetKey,
                          double cpRovRefMeters, double cpBaseRefMeters,
                          double cpRovTargetMeters, double cpBaseTargetMeters,
                          const gtsam::Point3& satRefRov, const gtsam::Point3& satTargetRov,
                          const gtsam::Point3& satRefBase, const gtsam::Point3& satTargetBase,
                          const gtsam::Point3& basePos, double lam,
                          const gtsam::Point3& leverArm,
                          const gtsam::noiseModel::Base* model);
  DoubleDifferenceCarrierPhaseFactorArm(gtsam::Key poseKey, gtsam::Key ambRefKey, gtsam::Key ambTargetKey,
                          double cpRovRefMeters, double cpBaseRefMeters,
                          double cpRovTargetMeters, double cpBaseTargetMeters,
                          const gtsam::Point3& satRefRov, const gtsam::Point3& satTargetRov,
                          const gtsam::Point3& satRefBase, const gtsam::Point3& satTargetBase,
                          const gtsam::Point3& basePos, double lam,
                          const gtsam::Point3& leverArm, const gtsam::Pose3& ecef_T_nav,
                          const gtsam::noiseModel::Base* model);
  gtsam::Vector evaluateError(const gtsam::Pose3& pose, const double& ambRef, const double& ambTarget) const;
  const gtsam::Point3& leverArm() const;
  void serialize() const;
};

#include <gtsam/navigation/AmbiguityGraph.h>
virtual class AmbiguityCutSpaceFactor : gtsam::NoiseModelFactor {
  AmbiguityCutSpaceFactor(const gtsam::KeyVector& ambiguityKeys,
                          const gtsam::noiseModel::Base* model,
                          double target = 0.0);
  double target() const;
  void serialize() const;
};

class AmbiguityEdge {
  AmbiguityEdge();
  AmbiguityEdge(size_t receiverIndex, size_t satelliteIndex,
                size_t frequencyIndex, gtsam::Key key);
  size_t receiverIndex;
  size_t satelliteIndex;
  size_t frequencyIndex;
  gtsam::Key key;
  void print(string s = "") const;
};

class GnssAmbiguityResult {
  GnssAmbiguityResult();
  gtsam::Vector integerCycles;
  gtsam::Vector targetState;
  gtsam::Values targetValues;
  gtsam::Matrix targetCovariance;
  double squaredDistance;
  double secondSquaredDistance;
  void print(string s = "") const;
};

class GnssPartialAmbiguityResult {
  GnssPartialAmbiguityResult();
  bool fixed;
  size_t numFixed;
  size_t numTotal;
  gtsam::Vector fixedZ;
  gtsam::Matrix zTransform;
  gtsam::Vector targetState;
  gtsam::Values targetValues;
  gtsam::Matrix targetCovariance;
  double successRate;
  double squaredDistance;
  double secondSquaredDistance;
  double ratio() const;
  void print(string s = "") const;
};

}  // namespace gtsam
