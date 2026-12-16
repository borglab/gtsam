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
 * A receiver maps the first key to ECEF antenna coordinates. The observation
 * supplies the unweighted residual and the factor handles the chain rule.
 */
#pragma once

#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssModifiers.h>
#include <gtsam/navigation/GnssObservation.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <array>
#include <tuple>
#include <type_traits>
#include <utility>

namespace gtsam::gnss {

/// Compare the fixed satellite data in two range predictions.
inline bool sameModel(const Pseudorange& a, const Pseudorange& b, double tol) {
  return traits<Point3>::Equals(a.satellitePosition, b.satellitePosition,
                                tol) &&
         traits<double>::Equals(a.satelliteClockBias, b.satelliteClockBias,
                                tol);
}

/// Compare the fixed satellite data and signal wavelength.
inline bool sameModel(const CarrierPhase& a, const CarrierPhase& b,
                      double tol) {
  return sameModel(a.pseudorange, b.pseudorange, tol) &&
         traits<double>::Equals(a.wavelength, b.wavelength, tol);
}

/// Compare PPP signal models and atmospheric coefficients.
template <class Model>
bool sameModel(const Undifferenced<Model>& a, const Undifferenced<Model>& b,
               double tol) {
  return sameModel(a.model, b.model, tol) &&
         traits<double>::Equals(a.tropoMapping, b.tropoMapping, tol) &&
         traits<double>::Equals(a.ionoCoefficient, b.ionoCoefficient, tol);
}

/// Compare the fixed data for code with a shared correction key.
inline bool sameModel(const Differential<Pseudorange>& a,
                      const Differential<Pseudorange>& b, double tol) {
  return sameModel(a.pseudorange, b.pseudorange, tol);
}

/// Compare scalar observations. The caller's noise model carries the weight.
template <class Model>
bool sameObservation(const Observation<Model>& a, const Observation<Model>& b,
                     double tol) {
  return sameModel(a.model, b.model, tol) &&
         traits<double>::Equals(a.measured, b.measured, tol);
}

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
template <class Archive, class Model>
void serializePpp(Archive& ar, Observation<Undifferenced<Model>>& observation,
                  LeverArm* arm = nullptr) {
  using boost::serialization::make_nvp;
  if constexpr (std::is_same_v<Model, CarrierPhase>) {
    serializeRange(ar, observation.measured,
                   observation.model.model.pseudorange);
  } else {
    serializeRange(ar, observation.measured, observation.model.model);
  }
  if (arm) {
    ar& make_nvp("bL_", arm->b);
    ar& make_nvp("ecef_T_nav_", arm->ecef_T_nav);
  }
  ar& make_nvp("tropoMap_", observation.model.tropoMapping);
  ar& make_nvp("ionoCoeff_", observation.model.ionoCoefficient);
  if constexpr (std::is_same_v<Model, CarrierPhase>) {
    ar& make_nvp("lambda_", observation.model.model.wavelength);
  }
}
#endif

/**
 * Connect one scalar observation to typed graph variables.
 * Model::Variables supplies the types of all keys after the receiver.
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

  Observation<Model> observation_;
  Receiver receiver_;

  MeasurementFactor() = default;

  MeasurementFactor(const SharedNoiseModel& noise,
                    const std::array<Key, Base::N>& keys,
                    const Observation<Model>& observation,
                    const Receiver& receiver = {})
      : Base(noise, keys), observation_(observation), receiver_(receiver) {}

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
    const double error = observation_.residual(
        antenna, variables..., Hstate ? &Hantenna : nullptr, Hvariables...);
    if (Hstate) {
      receiver_.project(Hantenna, Hreceiver,
                        [&](const auto& row) { *Hstate = row; });
    }
    return Vector1(error);
  }
};

}  // namespace gtsam::gnss
