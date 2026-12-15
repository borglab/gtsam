/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssMeasurementFactor.h
 * Shared measurement and receiver models for single-satellite GNSS factors.
 */
#pragma once

#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <array>
#include <type_traits>

namespace gtsam::gnss::detail {

/// Sagnac-corrected range in meters. Both clock biases are in seconds.
struct SatelliteRange {
  Point3 position = Point3::Zero();
  double clockBias = 0.0;

  /// Predict the range including the receiver and satellite clocks.
  double operator()(const Point3& antenna, double receiverClock,
                    OptionalJacobian<1, 3> H = {}) const {
    Point3 direction;
    return geodist(position, antenna, direction, H) +
           C_LIGHT * (receiverClock - clockBias);
  }
};

/// Coefficients in key order for zenith wet delay and slant ionosphere.
struct PppCode {
  double tropoMapping = 0.0;
  double ionoCoefficient = 1.0;

  /// Code is delayed by the ionosphere.
  std::array<double, 2> coefficients() const {
    return {tropoMapping, ionoCoefficient};
  }
};

/// Phase reverses the ionospheric sign and adds an ambiguity in cycles.
struct PppPhase {
  double tropoMapping = 0.0;
  double ionoCoefficient = 1.0;
  double wavelength = 1.0;

  /// Phase is advanced by the ionosphere.
  std::array<double, 3> coefficients() const {
    return {tropoMapping, -ionoCoefficient, wavelength};
  }
};

/// A range observation with linear corrections and their scalar Jacobians.
template <class Corrections>
struct RangeMeasurement {
  SatelliteRange satellite;
  double measured = 0.0;
  Corrections corrections;

  /// Evaluate the unwhitened residual and the requested derivatives.
  template <size_t N>
  double operator()(const Point3& antenna, double clock,
                    const std::array<double, N>& variables,
                    OptionalJacobian<1, 3> Hantenna, Matrix* Hclock,
                    const std::array<Matrix*, N>& Hvariables) const {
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
/// Preserve the flat field order and names of the original four PPP factors.
template <class Archive, class Observable>
void serializePpp(Archive& ar, RangeMeasurement<Observable>& measurement,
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

/// The state already represents the ECEF antenna position.
struct PointReceiver {
  using State = Point3;

  /// Return the antenna position and optional identity derivative.
  Point3 operator()(const Point3& point, OptionalJacobian<3, 3> H) const {
    if (H) *H = Matrix3::Identity();
    return point;
  }
};

/// Map a body pose in ECEF or a local navigation frame to the antenna.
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

/// Adapt a measurement at the antenna to a typed position or pose factor.
template <class Model, class Receiver, class... Variables>
class MeasurementFactor
    : public NoiseModelFactorN<typename Receiver::State, double, Variables...> {
 protected:
  using State = typename Receiver::State;
  using Base = NoiseModelFactorN<State, double, Variables...>;
  template <class>
  using Jacobian = Matrix*;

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
  Vector evaluateError(const State& state, const double& clock,
                       const Variables&... variables, Matrix* Hstate,
                       Matrix* Hclock,
                       Jacobian<Variables>... Hvariables) const override {
    Eigen::Matrix<double, 3, traits<State>::dimension> Hreceiver;
    const Point3 antenna = receiver_(state, Hstate ? &Hreceiver : nullptr);
    Matrix13 Hantenna;
    const double error = measurement_(
        antenna, clock, std::array<double, sizeof...(Variables)>{variables...},
        Hstate ? &Hantenna : nullptr, Hclock,
        std::array<Matrix*, sizeof...(Variables)>{Hvariables...});
    if (Hstate) *Hstate = Hantenna * Hreceiver;
    return Vector1(error);
  }
};

template <class Receiver>
using PppCodeFactor =
    MeasurementFactor<RangeMeasurement<PppCode>, Receiver, double, double>;

template <class Receiver>
using PppPhaseFactor = MeasurementFactor<RangeMeasurement<PppPhase>, Receiver,
                                         double, double, double>;

}  // namespace gtsam::gnss::detail
