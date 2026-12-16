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
 * The geometry predicts code or phase in meters. The model adds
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

/// Compare the fixed satellite data in two range predictions.
inline bool sameGeometry(const Pseudorange& a, const Pseudorange& b,
                         double tol) {
  return traits<Point3>::Equals(a.satellitePosition, b.satellitePosition,
                                tol) &&
         traits<double>::Equals(a.satelliteClockBias, b.satelliteClockBias,
                                tol);
}

/// Compare the fixed satellite data and signal wavelength.
inline bool sameGeometry(const CarrierPhase& a, const CarrierPhase& b,
                         double tol) {
  return sameGeometry(a.pseudorange, b.pseudorange, tol) &&
         traits<double>::Equals(a.wavelength, b.wavelength, tol);
}

/// One observed range in meters and the fixed geometry for its signal.
struct RangeMeasurement {
  Pseudorange geometry;
  double measured = 0.0;

  /// Compare the observation and the fixed satellite data.
  bool equals(const RangeMeasurement& other, double tol) const {
    return sameGeometry(geometry, other.geometry, tol) &&
           traits<double>::Equals(measured, other.measured, tol);
  }
};

/**
 * Standalone carrier phase estimates the ambiguity directly in meters.
 * Its range and clock terms are the same as for code. No wavelength is
 * required because the observation and the ambiguity share the same units.
 */
template <>
struct Standalone<CarrierPhase> {
  using Measurement = RangeMeasurement;
  using Variables = std::tuple<double, double>;

  /// Add the meter-valued ambiguity to the code residual.
  static double residual(const Measurement& row, const Point3& antenna,
                         double clock, double ambiguity,
                         OptionalJacobian<1, 3> Hantenna,
                         OptionalJacobian<1, 1> Hclock, Matrix* Hambiguity) {
    if (Hambiguity) *Hambiguity = Matrix1::Identity();
    // error = range + c*(dt_u - dt_s) + ambiguity - measurement
    return row.geometry(antenna, clock, Hantenna, Hclock) + ambiguity -
           row.measured;
  }
};

/// An undifferenced code or phase observation and atmospheric coefficients.
template <class Geometry>
struct PppMeasurement {
  Geometry geometry;
  double measured = 0.0;
  double tropoMapping = 0.0;
  double ionoCoefficient = 1.0;

  /// Compare the fixed geometry, observation and atmospheric coefficients.
  bool equals(const PppMeasurement& other, double tol) const {
    return sameGeometry(geometry, other.geometry, tol) &&
           traits<double>::Equals(measured, other.measured, tol) &&
           traits<double>::Equals(tropoMapping, other.tropoMapping, tol) &&
           traits<double>::Equals(ionoCoefficient, other.ionoCoefficient, tol);
  }
};

/**
 * Undifferenced observation of one satellite for precise point positioning.
 *
 * Pseudorange predicts the geometric range and clock term @f$g@f$.
 * Both observables use receiver clock bias in seconds, zenith wet delay
 * @f$Z@f$ and slant ionospheric delay @f$I@f$ in meters, in that order.
 * The unwhitened residual in meters is
 * @f[
 *   e = g(p,dt_r) + m_w Z + s \mu I + A - z.
 * @f]
 * Pseudorange supplies @f$s=+1@f$ and @f$A=0@f$.
 * CarrierPhase supplies @f$s=-1@f$ and @f$A=\lambda N@f$,
 * appending a key for @f$N@f$ in cycles.
 * The wet mapping and frequency coefficient stay fixed during linearization.
 *
 * @tparam Geometry Pseudorange or CarrierPhase. Only phase adds a cycle
 * ambiguity after the shared clock, wet delay and ionosphere keys.
 */
template <class Geometry,
          class Ambiguities =
              std::conditional_t<std::is_same_v<Geometry, CarrierPhase>,
                                 std::tuple<double>, std::tuple<>>>
struct UndifferencedRows;

/// Forward the optional ambiguity and its Jacobian to the prediction.
template <class Geometry, class... Ambiguities>
struct UndifferencedRows<Geometry, std::tuple<Ambiguities...>> {
  using Variables = std::tuple<double, double, double, Ambiguities...>;

  using Measurement = PppMeasurement<Geometry>;

  /// Evaluate the residual and the requested derivatives in key order.
  static double residual(const Measurement& row, const Point3& antenna,
                         double clock, double wet, double iono,
                         Ambiguities... ambiguities,
                         OptionalJacobian<1, 3> Hantenna, Matrix* Hclock,
                         Matrix* Hwet, Matrix* Hiono,
                         Jacobian<Ambiguities>... Hambiguities) {
    // Undifferenced PPP pseudorange model:
    //   rho = geodist(sat, rcv) + c*(dt_u - dt_s) + m_w*ZTD + mu_f*I_slant
    // Undifferenced PPP carrier phase model (iono advanced, +lambda*N):
    //   rho = geodist + c*(dt_u - dt_s) + m_w*ZTD - mu_f*I_slant + lambda*N
    const double prediction = row.geometry(antenna, clock, ambiguities...,
                                           Hantenna, Hclock, Hambiguities...);
    const double signedIono = std::is_same_v<Geometry, CarrierPhase>
                                  ? -row.ionoCoefficient
                                  : row.ionoCoefficient;
    if (Hwet) *Hwet = Matrix1::Constant(row.tropoMapping);
    if (Hiono) *Hiono = Matrix1::Constant(signedIono);
    return prediction + row.tropoMapping * wet + signedIono * iono -
           row.measured;
  }
};

#if GTSAM_ENABLE_BOOST_SERIALIZATION
/// Keep the observation and satellite fields flat in factor archives.
template <class Archive>
void serializeRange(Archive& ar, double& measured, Pseudorange& code) {
  using boost::serialization::make_nvp;
  ar& make_nvp("measurement_", measured);
  ar& make_nvp("satPos_", code.satellitePosition);
  ar& make_nvp("satClkBias_", code.satelliteClockBias);
}

/// Serialize the PPP observation and optional antenna geometry as flat fields.
template <class Archive, class Geometry>
void serializePpp(Archive& ar, PppMeasurement<Geometry>& measurement,
                  LeverArm* arm = nullptr) {
  using boost::serialization::make_nvp;
  if constexpr (std::is_same_v<Geometry, CarrierPhase>) {
    serializeRange(ar, measurement.measured, measurement.geometry.pseudorange);
  } else {
    serializeRange(ar, measurement.measured, measurement.geometry);
  }
  if (arm) {
    ar& make_nvp("bL_", arm->b);
    ar& make_nvp("ecef_T_nav_", arm->ecef_T_nav);
  }
  ar& make_nvp("tropoMap_", measurement.tropoMapping);
  ar& make_nvp("ionoCoeff_", measurement.ionoCoefficient);
  if constexpr (std::is_same_v<Geometry, CarrierPhase>) {
    ar& make_nvp("lambda_", measurement.geometry.wavelength);
  }
}
#endif

/// A differential observation retains a satellite correction as a graph key.
template <class Observable>
struct DifferentialRows;

/**
 * Code measured at one receiver with a shared correction in meters.
 *
 * The two variables following the receiver are the clock bias in seconds
 * and the correction in meters. A base and rover can share the correction
 * key without fixing either receiver position inside the model.
 */
template <>
struct DifferentialRows<Pseudorange> {
  using Measurement = RangeMeasurement;
  using Variables = std::tuple<double, double>;

  /// Subtract the satellite correction from the code residual.
  static double residual(const Measurement& row, const Point3& antenna,
                         double clock, double correction,
                         OptionalJacobian<1, 3> Hantenna, Matrix* Hclock,
                         Matrix* Hcorrection) {
    if (Hcorrection) *Hcorrection = Matrix1::Constant(-1.0);
    return row.geometry(antenna, clock, Hantenna, Hclock) - row.measured -
           correction;
  }
};

/// Observations differenced across receivers and then across satellites.
template <class Observable>
struct DoubleDifference;

/// Raw phase observations and their two cached base-station geometries.
class DoubleDifferencePhaseMeasurement {
  // Keep the original observations for equality and the flat archive format.
  DoubleDifferenceData data_;
  SingleDifference reference_;
  SingleDifference target_;
  double wavelength_;

 public:
  friend struct DoubleDifference<CarrierPhase>;

  /// Initialize both predictions for deserialization.
  DoubleDifferencePhaseMeasurement()
      : DoubleDifferencePhaseMeasurement({}, 1.0) {}

  /// Cache the base range at each satellite's own observation time.
  DoubleDifferencePhaseMeasurement(const DoubleDifferenceData& data,
                                   double wavelength)
      : data_(data),
        reference_(data.satRefRov, data.satRefBase, data.basePos),
        target_(data.satTargetRov, data.satTargetBase, data.basePos),
        wavelength_(checkedWavelength(wavelength)) {}

  /// Common signal wavelength in meters per cycle.
  double wavelength() const { return wavelength_; }

  /// Compare both observations, receiver geometry and wavelength.
  bool equals(const DoubleDifferencePhaseMeasurement& other, double tol) const {
    return data_.equals(other.data_, tol) &&
           std::abs(wavelength() - other.wavelength()) < tol;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store the observation fields in the order used by both phase factors.
  template <class Archive>
  void serializeFields(Archive& ar) {
    using boost::serialization::make_nvp;
    double lambda = wavelength();
    ar& make_nvp("cpRovRef_", data_.rovRef);
    ar& make_nvp("cpBaseRef_", data_.baseRef);
    ar& make_nvp("cpRovTarget_", data_.rovTarget);
    ar& make_nvp("cpBaseTarget_", data_.baseTarget);
    ar& make_nvp("satRefRov_", data_.satRefRov);
    ar& make_nvp("satTargetRov_", data_.satTargetRov);
    ar& make_nvp("satRefBase_", data_.satRefBase);
    ar& make_nvp("satTargetBase_", data_.satTargetBase);
    ar& make_nvp("basePos_", data_.basePos);
    ar& make_nvp("lam_", lambda);
    if constexpr (Archive::is_loading::value) {
      *this = DoubleDifferencePhaseMeasurement(data_, lambda);
    }
  }
#endif
};

/**
 * Carrier phase for one reference and target with a fixed base station.
 *
 * The two ambiguity keys are in cycles, ordered reference then target.
 * Differencing cancels receiver clocks. The wavelength multiplies the
 * ambiguity difference to put both terms of the residual in meters.
 */
template <>
struct DoubleDifference<CarrierPhase> {
  using Variables = std::tuple<double, double>;

  using Measurement = DoubleDifferencePhaseMeasurement;

  /// Difference the phase predictions and subtract the observed difference.
  static double residual(const Measurement& row, const Point3& antenna,
                         double reference, double target,
                         OptionalJacobian<1, 3> Hantenna, Matrix* Hreference,
                         Matrix* Htarget) {
    Matrix13 Href, Htgt;
    const double refPhase = row.reference_(antenna, Hantenna ? &Href : nullptr) +
                            row.wavelength_ * reference;
    const double targetPhase = row.target_(antenna, Hantenna ? &Htgt : nullptr) +
                               row.wavelength_ * target;
    if (Hantenna) *Hantenna = Href - Htgt;
    if (Hreference) *Hreference = Matrix1::Constant(row.wavelength_);
    if (Htarget) *Htarget = Matrix1::Constant(-row.wavelength_);
    return (refPhase - targetPhase) - row.data_.observed();
  }
};

/**
 * Connect a scalar GNSS measurement at the antenna to typed graph variables.
 *
 * The receiver determines the first key. Model::Variables is a tuple of
 * the remaining key types in order. An empty tuple gives a unary factor.
 * Model::residual takes the factor's measurement by const reference, the
 * antenna position and the remaining values, followed by optional Jacobians
 * for the estimated quantities in key order.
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
 * @tparam Model Defines the measurement type, unwhitened residual in meters and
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

  using Measurement = typename Model::Measurement;
  Measurement measurement_;
  Receiver receiver_;

  MeasurementFactor() = default;

  MeasurementFactor(const SharedNoiseModel& noise,
                    const std::array<Key, Base::N>& keys,
                    const Measurement& measurement,
                    const Receiver& receiver = {})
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
    const double error =
        Model::residual(measurement_, antenna, variables...,
                        Hstate ? &Hantenna : nullptr, Hvariables...);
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
 * target changes the covariance of the observation vector, so the factor
 * updates the joint whitener when a target is added. NoiseModelFactorN
 * applies that whitener to the complete residual and Jacobian.
 *
 * The receiver maps the graph variable to the antenna once. For a pose,
 * the model multiplies each row by the same antenna Jacobian as it fills
 * the output, avoiding an intermediate matrix of position derivatives.
 *
 * @tparam Model Defines the joint observation type and its residual vector.
 * @tparam Receiver PointReceiver or PoseReceiver.
 */
template <class Model, class Receiver>
class JointMeasurementFactor : public NoiseModelFactorN<typename Receiver::State> {
 protected:
  using State = typename Receiver::State;
  using Base = NoiseModelFactorN<State>;

  using Measurement = typename Model::Measurement;
  Measurement measurement_;
  Receiver receiver_;

  JointMeasurementFactor() = default;

  JointMeasurementFactor(const SharedNoiseModel& noise, Key key,
                         Measurement measurement, const Receiver& receiver = {})
      : Base(noise, key),
        measurement_(std::move(measurement)),
        receiver_(receiver) {}

  JointMeasurementFactor(Key key, Measurement measurement,
                         const noiseModel::mEstimator::Base::shared_ptr& robust,
                         const Receiver& receiver = {})
      : JointMeasurementFactor(nullptr, key, std::move(measurement), receiver) {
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
      return Model::residual(measurement_, state, Hstate);
    } else {
      Matrix36 Hpose;
      const Point3 antenna = receiver_(state, Hstate ? &Hpose : nullptr);
      return Model::residual(measurement_, antenna, Hstate,
                             Hstate ? &Hpose : nullptr);
    }
  }
};

}  // namespace gtsam::gnss
