/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssMeasurementFactor.h
 * Position measurement models for code and carrier phase.
 *
 * SatelliteRange supplies geometry and clock corrections. The model adds
 * the terms specific to its row and observable in the GNSS factor tables.
 * Independently, the receiver maps the first key to the antenna position
 * in Earth-centered, Earth-fixed (ECEF) coordinates. See
 * gtsam::gnss::MeasurementFactor.
 */
#pragma once

#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <array>
#include <tuple>
#include <type_traits>
#include <utility>

namespace gtsam::gnss {

/**
 * A code observation in meters, with no ambiguity key.
 *
 * The ionosphere delays the code. A model that estimates a slant
 * ionospheric delay therefore adds its contribution to the prediction.
 */
struct PseudorangeObservation {
  using Ambiguities = std::tuple<>;
  static constexpr double ionoSign = 1.0;

  double measured = 0.0;

  /// Code contributes no phase ambiguity to the predicted range.
  static double ambiguityMeters() { return 0.0; }

  /// Code has no ambiguity in the PPP model either.
  static double ambiguityFromCycles() { return 0.0; }

  /// Compare the observations in meters.
  bool equals(const PseudorangeObservation& other, double tol) const {
    return traits<double>::Equals(measured, other.measured, tol);
  }
};

/**
 * A phase observation in meters with one ambiguity key.
 *
 * The ionosphere advances the phase. The same positive frequency
 * coefficient used for code therefore enters with a negative sign.
 * Standalone uses the ambiguity in meters. PPP uses the wavelength to
 * convert the estimated number of cycles to meters.
 */
struct CarrierPhaseObservation {
  using Ambiguities = std::tuple<double>;
  static constexpr double ionoSign = -1.0;

  double measured = 0.0;
  double wavelength = 1.0;  ///< Meters per cycle.

  /// A standalone ambiguity is already a range in meters.
  static double ambiguityMeters(double meters, Matrix* H) {
    if (H) *H = Matrix1::Identity();
    return meters;
  }

  /// Convert the PPP ambiguity from cycles to meters.
  double ambiguityFromCycles(double cycles, Matrix* H) const {
    if (H) *H = Matrix1::Constant(wavelength);
    return wavelength * cycles;
  }

  /// Compare the phase observations and their wavelengths.
  bool equals(const CarrierPhaseObservation& other, double tol) const {
    return traits<double>::Equals(measured, other.measured, tol) &&
           traits<double>::Equals(wavelength, other.wavelength, tol);
  }
};

/**
 * One standalone range observation without estimated atmospheric delays.
 *
 * The receiver supplies the ECEF antenna position. The other keys are the
 * receiver clock bias in seconds and, for phase only, an ambiguity in
 * meters. The residual is @f$g(p,dt_r) + A - z@f$ with @f$A=0@f$ for code.
 * The observable selects the key signature. Both the observation and the
 * ambiguity are in meters, so the model needs no wavelength.
 */
template <class Observable,
          class Ambiguities = typename Observable::Ambiguities>
struct Standalone;

/// Expand the optional phase ambiguity after the shared receiver clock.
template <class Observable, class... Ambiguities>
struct Standalone<Observable, std::tuple<Ambiguities...>> {
  using Variables = std::tuple<double, Ambiguities...>;

  SatelliteRange satellite;
  double measured = 0.0;

  /// Evaluate one unwhitened residual and its requested derivatives.
  double operator()(const Point3& antenna, double clock,
                    Ambiguities... ambiguities, OptionalJacobian<1, 3> Hantenna,
                    OptionalJacobian<1, 1> Hclock,
                    Jacobian<Ambiguities>... Hambiguities) const {
    // For carrier phase:
    // error = range + c*(dt_u - dt_s) + ambiguity - measurement
    // Sagnac-corrected geodist keeps the geometry consistent with the DD factors.
    return satellite(antenna, clock, Hantenna, Hclock) +
           Observable::ambiguityMeters(ambiguities..., Hambiguities...) -
           measured;
  }

  /// Compare the observation and the fixed satellite data.
  bool equals(const Standalone& other, double tol) const {
    return satellite.equals(other.satellite, tol) &&
           traits<double>::Equals(measured, other.measured, tol);
  }
};

/**
 * Undifferenced observation of one satellite for precise point positioning.
 *
 * SatelliteRange predicts the geometric range and clock term @f$g@f$.
 * Both observables use receiver clock bias in seconds, zenith wet delay
 * @f$Z@f$ and slant ionospheric delay @f$I@f$ in meters, in that order.
 * The unwhitened residual in meters is
 * @f[
 *   e = g(p,dt_r) + m_w Z + s \mu I + A - z.
 * @f]
 * PseudorangeObservation supplies @f$s=+1@f$ and @f$A=0@f$.
 * CarrierPhaseObservation supplies @f$s=-1@f$ and @f$A=\lambda N@f$,
 * appending a key for @f$N@f$ in cycles.
 * The wet mapping and frequency coefficient stay fixed during linearization.
 *
 * @tparam Observable Supplies the measurement, ionospheric sign and
 * ambiguity contribution, including the types of any extra variables.
 * @tparam Ambiguities Tuple of ambiguity types supplied by the observable.
 */
template <class Observable,
          class Ambiguities = typename Observable::Ambiguities>
struct Undifferenced;

/**
 * Append the observable's ambiguity variables to the three shared PPP keys.
 *
 * Expanding the tuple gives the model its typed call operator. For code
 * the ambiguity argument list is empty. For phase it contains one scalar
 * and the caller can request its derivative independently of the others.
 */
template <class Observable, class... Ambiguities>
struct Undifferenced<Observable, std::tuple<Ambiguities...>> {
  using Variables = std::tuple<double, double, double, Ambiguities...>;

  SatelliteRange satellite;
  Observable observable;
  double tropoMapping = 0.0;
  double ionoCoefficient = 1.0;

  /// Evaluate the residual and the requested derivatives in key order.
  double operator()(const Point3& antenna, double clock, double wet,
                    double iono, Ambiguities... ambiguities,
                    OptionalJacobian<1, 3> Hantenna, Matrix* Hclock,
                    Matrix* Hwet, Matrix* Hiono,
                    Jacobian<Ambiguities>... Hambiguities) const {
    // Undifferenced PPP pseudorange model:
    //   rho = geodist(sat, rcv) + c*(dt_u - dt_s) + m_w*ZTD + mu_f*I_slant
    // Undifferenced PPP carrier phase model (iono advanced, +lambda*N):
    //   rho = geodist + c*(dt_u - dt_s) + m_w*ZTD - mu_f*I_slant + lambda*N
    const double range = satellite(antenna, clock, Hantenna, Hclock);
    const double signedIono = Observable::ionoSign * ionoCoefficient;
    if (Hwet) *Hwet = Matrix1::Constant(tropoMapping);
    if (Hiono) *Hiono = Matrix1::Constant(signedIono);
    return range + tropoMapping * wet + signedIono * iono +
           observable.ambiguityFromCycles(ambiguities..., Hambiguities...) -
           observable.measured;
  }

  /// Compare observations, fixed satellite data and atmospheric coefficients.
  bool equals(const Undifferenced& other, double tol) const {
    return observable.equals(other.observable, tol) &&
           satellite.equals(other.satellite, tol) &&
           traits<double>::Equals(tropoMapping, other.tropoMapping, tol) &&
           traits<double>::Equals(ionoCoefficient, other.ionoCoefficient, tol);
  }
};

#if GTSAM_ENABLE_BOOST_SERIALIZATION
/// Serialize the PPP observation and optional antenna geometry as flat fields.
template <class Archive, class Observable>
void serializePpp(Archive& ar, Undifferenced<Observable>& measurement,
                  LeverArm* arm = nullptr) {
  using boost::serialization::make_nvp;
  ar& make_nvp("measurement_", measurement.observable.measured);
  ar& make_nvp("satPos_", measurement.satellite.position);
  ar& make_nvp("satClkBias_", measurement.satellite.clockBias);
  if (arm) {
    ar& make_nvp("bL_", arm->b);
    ar& make_nvp("ecef_T_nav_", arm->ecef_T_nav);
  }
  ar& make_nvp("tropoMap_", measurement.tropoMapping);
  ar& make_nvp("ionoCoeff_", measurement.ionoCoefficient);
  if constexpr (std::is_same_v<Observable, CarrierPhaseObservation>) {
    ar& make_nvp("lambda_", measurement.observable.wavelength);
  }
}
#endif

/// A differential observation retains a satellite correction as a graph key.
template <class Observable>
struct Differential;

/**
 * Code measured at one receiver with a shared correction in meters.
 *
 * The two variables following the receiver are the clock bias in seconds
 * and the correction in meters. A base and rover can share the correction
 * key without fixing either receiver position inside the model.
 */
template <>
struct Differential<PseudorangeObservation>
    : Standalone<PseudorangeObservation> {
  using Base = Standalone<PseudorangeObservation>;
  using Variables = std::tuple<double, double>;

  Differential() = default;

  /// Fix the satellite geometry and the code observation for this receiver.
  Differential(const SatelliteRange& satellite, double measured)
      : Base{satellite, measured} {}

  /// Subtract the satellite correction from the standalone code residual.
  double operator()(const Point3& antenna, double clock, double correction,
                    OptionalJacobian<1, 3> Hantenna, Matrix* Hclock,
                    Matrix* Hcorrection) const {
    if (Hcorrection) *Hcorrection = Matrix1::Constant(-1.0);
    return Base::operator()(antenna, clock, Hantenna, Hclock) - correction;
  }
};

/// Observations differenced across receivers and then across satellites.
template <class Observable>
struct DoubleDifference;

/**
 * Carrier phase for one reference and target with a fixed base station.
 *
 * The two ambiguity keys are in cycles, ordered reference then target.
 * Differencing cancels receiver clocks. The wavelength multiplies the
 * ambiguity difference to put both terms of the residual in meters.
 */
template <>
struct DoubleDifference<CarrierPhaseObservation> {
  using Variables = std::tuple<double, double>;

  DoubleDifferenceData data;
  double wavelength = 0.0;

  /// Predict reference minus target and the signed ambiguity derivatives.
  double operator()(const Point3& antenna, double reference, double target,
                    OptionalJacobian<1, 3> Hantenna, Matrix* Hreference,
                    Matrix* Htarget) const {
    if (Hreference) *Hreference = Matrix1::Constant(wavelength);
    if (Htarget) *Htarget = Matrix1::Constant(-wavelength);
    return data.model(antenna, Hantenna) + wavelength * (reference - target) -
           data.observed();
  }

  /// Compare both observations, receiver geometry and wavelength.
  bool equals(const DoubleDifference& other, double tol) const {
    return data.equals(other.data, tol) &&
           std::abs(wavelength - other.wavelength) < tol;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store the observation fields in the order used by both phase factors.
  template <class Archive>
  void serializeFields(Archive& ar) {
    using boost::serialization::make_nvp;
    ar& make_nvp("cpRovRef_", data.rovRef);
    ar& make_nvp("cpBaseRef_", data.baseRef);
    ar& make_nvp("cpRovTarget_", data.rovTarget);
    ar& make_nvp("cpBaseTarget_", data.baseTarget);
    ar& make_nvp("satRefRov_", data.satRefRov);
    ar& make_nvp("satTargetRov_", data.satTargetRov);
    ar& make_nvp("satRefBase_", data.satRefBase);
    ar& make_nvp("satTargetBase_", data.satTargetBase);
    ar& make_nvp("basePos_", data.basePos);
    ar& make_nvp("lam_", wavelength);
  }
#endif
};

/**
 * Connect a scalar GNSS measurement at the antenna to typed graph variables.
 *
 * The receiver determines the first key. Model::Variables is a tuple of
 * the remaining key types in order. An empty tuple gives a unary factor.
 * The model takes the antenna position followed by these values, then one
 * optional Jacobian per argument in the same order.
 *
 * The model and receiver select the scalar factor.
 *
 * | Model | PointReceiver | PoseReceiver |
 * | --- | --- | --- |
 * | Standalone phase | CarrierPhaseFactor | CarrierPhaseFactorArm |
 * | Differential code | DifferentialPseudorangeFactor | DifferentialPseudorangeFactorArm |
 * | Double-difference phase | DoubleDifferenceCarrierPhaseFactor | DoubleDifferenceCarrierPhaseFactorArm |
 * | PPP code | UndifferencedPseudorangeFactor | UndifferencedPseudorangeFactorArm |
 * | PPP phase | UndifferencedCarrierPhaseFactor | UndifferencedCarrierPhaseFactorArm |
 *
 * The receiver maps the state @f$x@f$ to the ECEF antenna position @f$p@f$.
 * The model evaluates the residual there. Only the first Jacobian needs the
 * chain rule @f$H_x = H_p\,\partial p/\partial x@f$. All other Jacobians
 * pass through unchanged. NoiseModelFactorT handles whitening.
 *
 * @tparam Model Callable returning an unwhitened residual in meters and
 * the requested derivatives.
 * @tparam Receiver PointReceiver or PoseReceiver, defining the first key type.
 * @tparam Output Vector or Vector1, matching the factor's typed error API.
 * @tparam Signature Tuple of additional variable types supplied by Model.
 */
template <class Model, class Receiver, class Output = Vector,
          class Signature = typename Model::Variables>
class MeasurementFactor;

/**
 * Expand the model signature into a NoiseModelFactorT and its Jacobian blocks.
 *
 * The receiver state precedes the model variables in both the key list and
 * evaluateError(). The tuple supplies types at compile time. Evaluation
 * passes the individual values and requested Jacobians directly to the model.
 */
template <class Model, class Receiver, class Output, class... Variables>
class MeasurementFactor<Model, Receiver, Output, std::tuple<Variables...>>
    : public NoiseModelFactorT<Output, typename Receiver::State, Variables...> {
 protected:
  using State = typename Receiver::State;
  using Base = NoiseModelFactorT<Output, State, Variables...>;

  Model measurement_;
  Receiver receiver_;

  MeasurementFactor() = default;

  MeasurementFactor(const SharedNoiseModel& noise,
                    const std::array<Key, Base::N>& keys,
                    const Model& measurement, const Receiver& receiver = {})
      : Base(noise, keys), measurement_(measurement), receiver_(receiver) {}

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  // The archive stores the typed noise-model base and the measurement fields
  // side by side. Register the cast directly from the concrete factor.
  template <class Archive, class Derived>
  static void serializeBase(Archive& ar, Derived& factor) {
    ar& boost::serialization::make_nvp(
        "Base", boost::serialization::base_object<Base>(factor));
  }
#endif

 public:
  using Base::evaluateError;

  /// Apply the receiver chain rule only when the state Jacobian is requested.
  Output evaluateError(const State& state, const Variables&... variables,
                       Matrix* Hstate,
                       Jacobian<Variables>... Hvariables) const override {
    Eigen::Matrix<double, 3, traits<State>::dimension> Hreceiver;
    const Point3 antenna = receiver_(state, Hstate ? &Hreceiver : nullptr);
    Matrix13 Hantenna;
    const double error = measurement_(
        antenna, variables..., Hstate ? &Hantenna : nullptr, Hvariables...);
    if (Hstate) {
      receiver_.project(Hantenna, Hreceiver,
                        [&](const auto& row) { *Hstate = row; });
    }
    return Vector1(error);
  }
};

/**
 * One receiver key and a vector of observations with a joint noise model.
 *
 * Double-difference code observations share a reference satellite. A new
 * target changes the covariance of the observation vector, so the model
 * updates the joint whitener when a target is added. NoiseModelFactorN
 * applies that whitener to the complete residual and Jacobian.
 *
 * The receiver maps the graph variable to the antenna once. For a pose,
 * the model multiplies each row by the same antenna Jacobian as it fills
 * the output, avoiding an intermediate matrix of position derivatives.
 *
 * @tparam Model A vector observation with evaluate(), add() and makeNoiseModel().
 * @tparam Receiver PointReceiver or PoseReceiver.
 */
template <class Model, class Receiver>
class JointMeasurementFactor : public NoiseModelFactorN<typename Receiver::State> {
 protected:
  using State = typename Receiver::State;
  using Base = NoiseModelFactorN<State>;

  Model measurement_;
  Receiver receiver_;

  JointMeasurementFactor() = default;

  JointMeasurementFactor(const SharedNoiseModel& noise, Key key, Model model,
                         const Receiver& receiver = {})
      : Base(noise, key), measurement_(std::move(model)), receiver_(receiver) {}

  JointMeasurementFactor(Key key, Model model,
                         const noiseModel::mEstimator::Base::shared_ptr& robust,
                         const Receiver& receiver = {})
      : JointMeasurementFactor(nullptr, key, std::move(model), receiver) {
    this->noiseModel_ = measurement_.makeNoiseModel(robust);
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Register the concrete factor directly with its typed noise-model base.
  template <class Archive, class Derived>
  static void serializeBase(Archive& ar, Derived& factor) {
    ar& boost::serialization::make_nvp(
        "Base", boost::serialization::base_object<Base>(factor));
  }
#endif

 public:
  using Base::evaluateError;

  /// Append a target and update the shared-reference noise model.
  void add(const typename Model::Target& target) {
    measurement_.add(target, this->noiseModel_);
  }

  /// Evaluate all unwhitened observations at the same antenna position.
  Vector evaluateError(const State& state, Matrix* Hstate) const override {
    if constexpr (std::is_same_v<Receiver, PointReceiver>) {
      return measurement_.evaluate(state, Hstate);
    } else {
      Matrix36 Hpose;
      const Point3 antenna = receiver_(state, Hstate ? &Hpose : nullptr);
      return measurement_.evaluate(antenna, Hstate, Hstate ? &Hpose : nullptr);
    }
  }
};

}  // namespace gtsam::gnss
