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
    const double refPhase =
        row.reference_(antenna, Hantenna ? &Href : nullptr) +
        row.wavelength_ * reference;
    const double targetPhase =
        row.target_(antenna, Hantenna ? &Htgt : nullptr) +
        row.wavelength_ * target;
    if (Hantenna) *Hantenna = Href - Htgt;
    if (Hreference) *Hreference = Matrix1::Constant(row.wavelength_);
    if (Htarget) *Htarget = Matrix1::Constant(-row.wavelength_);
    return (refPhase - targetPhase) - row.data_.observed();
  }
};

template <>
struct Observation<DoubleDifference<CarrierPhase>>
    : DoubleDifferencePhaseMeasurement {
  using DoubleDifferencePhaseMeasurement::DoubleDifferencePhaseMeasurement;
  double residual(const Point3& antenna, double reference, double target,
                  Matrix13* H, Matrix* Hreference, Matrix* Htarget) const {
    return DoubleDifference<CarrierPhase>::residual(
        *this, antenna, reference, target, H, Hreference, Htarget);
  }
};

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
class JointMeasurementFactor
    : public NoiseModelFactorN<typename Receiver::State> {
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
