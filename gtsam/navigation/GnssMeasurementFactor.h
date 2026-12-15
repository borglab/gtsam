/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssMeasurementFactor.h
 * Measurement models for precise point positioning (PPP).
 *
 * Choose the observable and receiver state independently. The observable
 * determines the atmospheric and ambiguity terms. The receiver maps the
 * first graph variable to an Earth-centered, Earth-fixed (ECEF) antenna
 * position. See gtsam::gnss::detail::MeasurementFactor for the four
 * combinations and their Jacobians.
 */
#pragma once

#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <array>
#include <tuple>
#include <type_traits>

namespace gtsam::gnss::detail {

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
 * RangeMeasurement adds the signal-dependent terms and forms the residual.
 */
struct SatelliteRange {
  Point3 position = Point3::Zero();  ///< Satellite ECEF position in meters.
  double clockBias = 0.0;            ///< Satellite clock bias in seconds.

  /// Predict the range including the receiver and satellite clocks.
  double operator()(const Point3& antenna, double receiverClock,
                    OptionalJacobian<1, 3> H = {}) const {
    Point3 direction;
    return geodist(position, antenna, direction, H) +
           C_LIGHT * (receiverClock - clockBias);
  }
};

/**
 * Linear corrections for a precise point positioning (PPP) code observation.
 *
 * The two scalar keys after the clock hold zenith wet delay @f$Z@f$ and
 * slant ionospheric delay @f$I@f$, both in meters. Code travels more slowly
 * through the ionosphere, so the correction is @f$m_w Z + \mu I@f$.
 * The wet mapping @f$m_w@f$ and frequency coefficient @f$\mu@f$ stay fixed
 * during linearization. PppPhase uses the same delay variables.
 */
struct PppCode {
  double tropoMapping = 0.0;
  double ionoCoefficient = 1.0;

  /// Derivatives with respect to wet and ionospheric delays, in key order.
  std::array<double, 2> coefficients() const {
    return {tropoMapping, ionoCoefficient};
  }
};

/**
 * Linear corrections for a PPP carrier-phase observation.
 *
 * In key order the variables are zenith wet delay @f$Z@f$ in meters, slant
 * ionospheric delay @f$I@f$ in meters and ambiguity @f$N@f$ in cycles.
 * The ionosphere advances the phase, giving
 * @f$m_w Z - \mu I + \lambda N@f$. Pass the same positive @f$\mu@f$ as
 * for PppCode on this signal. The wavelength @f$\lambda@f$ converts cycles
 * to meters and is also the derivative with respect to the ambiguity.
 */
struct PppPhase {
  double tropoMapping = 0.0;
  double ionoCoefficient = 1.0;
  double wavelength = 1.0;

  /// Derivatives with respect to both delays and the ambiguity, in key order.
  std::array<double, 3> coefficients() const {
    return {tropoMapping, -ionoCoefficient, wavelength};
  }
};

/**
 * One scalar observation evaluated at the antenna phase center.
 *
 * For an observation @f$z@f$ in meters, the unwhitened residual is
 * @f[
 *   e(p,dt_r,q) = g(p,dt_r) + a^{\mathsf{T}}q - z.
 * @f]
 * SatelliteRange supplies @f$g@f$. The correction model supplies one
 * coefficient in @f$a@f$ for each variable in @f$q@f$. Because these terms
 * are linear, those same coefficients are the scalar Jacobians. The clock
 * Jacobian is the speed of light.
 *
 * @tparam Corrections Provides `coefficients()` in the order of the scalar
 * keys after the clock. PppCode and PppPhase define the two PPP observables.
 */
template <class Corrections, class... Terms>
struct RangeMeasurement {
  using Variables = std::tuple<double, Terms...>;

  SatelliteRange satellite;
  double measured = 0.0;  ///< Code or phase observation in meters.
  Corrections corrections;

  /// Evaluate the unwhitened residual and the requested derivatives.
  double operator()(const Point3& antenna, double clock, Terms... terms,
                    OptionalJacobian<1, 3> Hantenna, Matrix* Hclock,
                    Jacobian<Terms>... derivatives) const {
    constexpr size_t N = sizeof...(Terms);
    const std::array<double, N> variables{terms...};
    const std::array<Matrix*, N> Hvariables{derivatives...};
    double prediction = satellite(antenna, clock, Hantenna);
    if (Hclock) *Hclock = Matrix1::Constant(C_LIGHT);
    const std::array<double, N> coefficients = corrections.coefficients();
    for (size_t i = 0; i < N; ++i) {
      prediction += coefficients[i] * variables[i];
      if (Hvariables[i]) *Hvariables[i] = Matrix1::Constant(coefficients[i]);
    }
    return prediction - measured;
  }

  /// Compare both the observation and its linear coefficients.
  bool equals(const RangeMeasurement& other, double tol) const {
    const auto a = corrections.coefficients();
    const auto b = other.corrections.coefficients();
    for (size_t i = 0; i < a.size(); ++i) {
      if (!traits<double>::Equals(a[i], b[i], tol)) return false;
    }
    return traits<double>::Equals(measured, other.measured, tol) &&
           traits<Point3>::Equals(satellite.position, other.satellite.position,
                                  tol) &&
           traits<double>::Equals(satellite.clockBias,
                                  other.satellite.clockBias, tol);
  }
};

#if GTSAM_ENABLE_BOOST_SERIALIZATION
/// Serialize the PPP observation and optional antenna geometry as flat fields.
template <class Archive, class Observable, class... Terms>
void serializePpp(Archive& ar,
                  RangeMeasurement<Observable, Terms...>& measurement,
                  LeverArm* arm = nullptr) {
  using boost::serialization::make_nvp;
  ar& make_nvp("measurement_", measurement.measured);
  ar& make_nvp("satPos_", measurement.satellite.position);
  ar& make_nvp("satClkBias_", measurement.satellite.clockBias);
  if (arm) {
    ar& make_nvp("bL_", arm->b);
    ar& make_nvp("ecef_T_nav_", arm->ecef_T_nav);
  }
  ar& make_nvp("tropoMap_", measurement.corrections.tropoMapping);
  ar& make_nvp("ionoCoeff_", measurement.corrections.ionoCoefficient);
  if constexpr (std::is_same_v<Observable, PppPhase>) {
    ar& make_nvp("lambda_", measurement.corrections.wavelength);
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

/**
 * Connect a scalar GNSS measurement at the antenna to typed graph variables.
 *
 * The receiver determines the first key. Model::Variables is a tuple of
 * the remaining key types in order. An empty tuple gives a unary factor.
 * The model takes the antenna position followed by these values, then one
 * optional Jacobian per argument in the same order.
 *
 * | Observable | PointReceiver | PoseReceiver |
 * | --- | --- | --- |
 * | PppCode | UndifferencedPseudorangeFactor | UndifferencedPseudorangeFactorArm |
 * | PppPhase | UndifferencedCarrierPhaseFactor | UndifferencedCarrierPhaseFactorArm |
 *
 * The receiver maps the state @f$x@f$ to the ECEF antenna position @f$p@f$.
 * The model evaluates the residual there. Only the first Jacobian needs the
 * chain rule @f$H_x = H_p\,\partial p/\partial x@f$. All other Jacobians
 * pass through unchanged. NoiseModelFactorN handles whitening.
 *
 * @tparam Model Callable returning an unwhitened residual in meters and
 * the requested derivatives.
 * @tparam Receiver PointReceiver or PoseReceiver, defining the first key type.
 */
template <class Model, class Receiver,
          class Signature = typename Model::Variables>
class MeasurementFactor;

template <class Model, class Receiver, class... Variables>
class MeasurementFactor<Model, Receiver, std::tuple<Variables...>>
    : public NoiseModelFactorN<typename Receiver::State, Variables...> {
 protected:
  using State = typename Receiver::State;
  using Base = NoiseModelFactorN<State, Variables...>;

  Model measurement_;
  Receiver receiver_;

  MeasurementFactor() = default;

  MeasurementFactor(const SharedNoiseModel& noise,
                    const std::array<Key, Base::N>& keys,
                    const Model& measurement, const Receiver& receiver = {})
      : Base(noise, keys), measurement_(measurement), receiver_(receiver) {}

 public:
  using Base::evaluateError;

  /// Apply the receiver chain rule only when the state Jacobian is requested.
  Vector evaluateError(const State& state, const Variables&... variables,
                       Matrix* Hstate,
                       Jacobian<Variables>... Hvariables) const override {
    Eigen::Matrix<double, 3, traits<State>::dimension> Hreceiver;
    const Point3 antenna = receiver_(state, Hstate ? &Hreceiver : nullptr);
    Matrix13 Hantenna;
    const double error = measurement_(
        antenna, variables..., Hstate ? &Hantenna : nullptr, Hvariables...);
    if (Hstate) *Hstate = Hantenna * Hreceiver;
    return Vector1(error);
  }
};

/// PPP code keys after the receiver state are clock, wet delay and ionosphere.
template <class Receiver>
using PppCodeFactor =
    MeasurementFactor<RangeMeasurement<PppCode, double, double>, Receiver>;

/// PPP phase uses the same key order as code with a final ambiguity in cycles.
template <class Receiver>
using PppPhaseFactor =
    MeasurementFactor<RangeMeasurement<PppPhase, double, double, double>,
                      Receiver>;

}  // namespace gtsam::gnss::detail
