/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssMeasurementFactor.h
 * Measurement models for standalone and precise point positioning (PPP).
 *
 * SatelliteRange supplies geometry and clock corrections. Standalone and
 * Undifferenced combine these with a code or phase observation.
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

namespace gtsam::gnss {

// Expand one optional Jacobian pointer for each typed graph variable.
template <class>
using Jacobian = Matrix*;

/**
 * Sagnac-corrected range and clock offset for one satellite.
 *
 * The satellite position and clock bias are fixed for an observation. Given
 * the ECEF antenna position @f$p@f$ and receiver clock bias @f$dt_r@f$, the
 * predicted range in meters is
 * @f[
 *   g(p,dt_r) = \rho(p) + c(dt_r - dt_s).
 * @f]
 * Both clocks are in seconds. gnss::geodist supplies the geometric range
 * @f$\rho@f$ and its derivative with respect to the antenna position.
 * Standalone and Undifferenced add the signal-dependent terms.
 */
struct SatelliteRange {
  Point3 position = Point3::Zero();  ///< Satellite ECEF position in meters.
  double clockBias = 0.0;            ///< Satellite clock bias in seconds.

  /// Predict the range including the receiver and satellite clocks.
  double operator()(const Point3& antenna, double receiverClock,
                    OptionalJacobian<1, 3> H = {},
                    OptionalJacobian<1, 1> Hclock = {}) const {
    if (Hclock) (*Hclock)(0, 0) = C_LIGHT;
    Point3 direction;
    return geodist(position, antenna, direction, H) +
           C_LIGHT * (receiverClock - clockBias);
  }

  /// Compare the fixed satellite data for two observations.
  bool equals(const SatelliteRange& other, double tol) const {
    return traits<Point3>::Equals(position, other.position, tol) &&
           traits<double>::Equals(clockBias, other.clockBias, tol);
  }
};

/**
 * A code observation in meters, with no ambiguity key.
 *
 * The ionosphere delays the code. A model that estimates a slant
 * ionospheric delay therefore adds its contribution to the prediction.
 */
struct Pseudorange {
  using Ambiguities = std::tuple<>;
  static constexpr double ionoSign = 1.0;

  double measured = 0.0;

  /// Code contributes no phase ambiguity to the predicted range.
  static double ambiguityMeters() { return 0.0; }

  /// Code has no ambiguity in the PPP model either.
  static double ambiguityFromCycles() { return 0.0; }

  /// Compare the observations in meters.
  bool equals(const Pseudorange& other, double tol) const {
    return traits<double>::Equals(measured, other.measured, tol);
  }
};

/**
 * A phase observation in meters with one ambiguity key.
 *
 * The ionosphere advances the phase. The same positive frequency
 * coefficient used for Pseudorange therefore enters with a negative sign.
 * Standalone uses the ambiguity in meters. PPP uses the wavelength to
 * convert the estimated number of cycles to meters.
 */
struct CarrierPhase {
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
  bool equals(const CarrierPhase& other, double tol) const {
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
 * Pseudorange supplies @f$s=+1@f$ and @f$A=0@f$. CarrierPhase supplies
 * @f$s=-1@f$ and @f$A=\lambda N@f$, appending a key for @f$N@f$ in cycles.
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
  if constexpr (std::is_same_v<Observable, CarrierPhase>) {
    ar& make_nvp("lambda_", measurement.observable.wavelength);
  }
}
#endif

/**
 * Receiver model for a graph that estimates the antenna position directly.
 *
 * The first key holds a Point3 in Earth-centered, Earth-fixed (ECEF)
 * coordinates, in meters. The derivative is the identity, so the range
 * derivative with respect to the antenna is already the derivative with
 * respect to this key. Use PoseReceiver for a body pose and antenna offset.
 */
struct PointReceiver {
  using State = Point3;

  /// Return the antenna position and optional identity derivative.
  Point3 operator()(const Point3& point, OptionalJacobian<3, 3> H) const {
    if (H) *H = Matrix3::Identity();
    return point;
  }
};

/**
 * Receiver model for an antenna rigidly attached to a body with a Pose3 key.
 *
 * The lever arm @f$b@f$ is the vector in meters from the body origin to the
 * antenna, expressed in body coordinates. The optimized pose @f$T_{NB}@f$
 * maps this point into the navigation frame. The fixed transform
 * `ecef_T_nav` (@f$T_{EN}@f$) then maps it into ECEF, giving
 * @f[
 *   p_E = T_{EN}\bigl(T_{NB}(b)\bigr).
 * @f]
 * Without `ecef_T_nav`, the pose maps body coordinates directly to ECEF.
 *
 * gnss::LeverArm computes the position and its 3-by-6 derivative with
 * respect to the pose tangent. MeasurementFactor uses that derivative for
 * both code and phase.
 */
struct PoseReceiver {
  using State = Pose3;
  LeverArm arm;

  /// Return the antenna position and optional pose derivative.
  Point3 operator()(const Pose3& pose, OptionalJacobian<3, 6> H) const {
    LeverArm::PoseFrame frame;
    const Point3 antenna = arm.antennaPosition(pose, H ? &frame : nullptr);
    if (H) *H = arm.antennaPoseJacobian(frame);
    return antenna;
  }
};

/// Map a range derivative at the antenna to the receiver's tangent space.
template <class Receiver>
auto receiverJacobian(
    const Matrix13& Hantenna,
    const Eigen::Matrix<double, 3, traits<typename Receiver::State>::dimension>&
        Hreceiver) {
  if constexpr (std::is_same_v<Receiver, PointReceiver>) {
    return Hantenna;
  } else {
    return (Hantenna * Hreceiver).eval();
  }
}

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
    if (Hstate) *Hstate = receiverJacobian<Receiver>(Hantenna, Hreceiver);
    return Vector1(error);
  }
};

}  // namespace gtsam::gnss
