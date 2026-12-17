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
 * The first key is the ECEF antenna position or the body pose.
 */
#pragma once

#include <gtsam/linear/FixedJacobianFactor.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssModifiers.h>
#include <gtsam/navigation/GnssObservation.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/version.hpp>
#endif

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

/// Compare the affine prediction and ECEF line of sight.
inline bool sameModel(const RangeRate& a, const RangeRate& b, double tol) {
  return traits<Vector3>::Equals(a.velocityGradient, b.velocityGradient, tol) &&
         traits<double>::Equals(a.satelliteRate, b.satelliteRate, tol) &&
         traits<Point3>::Equals(a.lineOfSight, b.lineOfSight, tol);
}

/// Compare both the Doppler prediction and the clock interval.
inline bool sameModel(const ClockDifference<RangeRate>& a,
                      const ClockDifference<RangeRate>& b, double tol) {
  return sameModel(a.rangeRate, b.rangeRate, tol) &&
         traits<double>::Equals(a.dt, b.dt, tol);
}

/// Compare the relative range-rate predictions.
inline bool sameModel(const InterSat<RangeRate>& a,
                      const InterSat<RangeRate>& b, double tol) {
  return sameModel(a.difference, b.difference, tol);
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

/// Store the measured phase in meters and its ambiguity scale in m/cycle.
template <class Archive>
void serializeRange(Archive& ar, double& measured, CarrierPhase& phase,
                    unsigned int version) {
  serializeRange(ar, measured, phase.pseudorange);
  if (version == 0) {
    // GTSAM 4.3 stored the ambiguity in meters and omitted the wavelength.
    if constexpr (Archive::is_loading::value) phase.wavelength = 1.0;
    return;
  }
  ar& boost::serialization::make_nvp("wavelength", phase.wavelength);
  if constexpr (Archive::is_loading::value) checkedWavelength(phase.wavelength);
}

/// GTSAM 4.3 stored the offset and frame separately in scalar Arm factors.
template <class Archive>
void serializeArm(Archive& ar, LeverArm& arm, unsigned int version) {
  using boost::serialization::make_nvp;
  if (version == 0) {
    ar& make_nvp("bL_", arm.b);
    ar& make_nvp("ecef_T_nav_", arm.ecef_T_nav);
    if constexpr (Archive::is_loading::value) arm.leverVelocity.setZero();
  } else {
    ar& make_nvp("arm_", arm);
  }
}

/// Serialize the PPP observation and optional antenna geometry.
template <class Archive, class Model>
void serializePpp(Archive& ar, Observation<Undifferenced<Model>>& observation,
                  LeverArm* arm = nullptr, unsigned int version = 0) {
  using boost::serialization::make_nvp;
  if constexpr (std::is_same_v<Model, CarrierPhase>) {
    serializeRange(ar, observation.measured,
                   observation.model.model.pseudorange);
  } else {
    serializeRange(ar, observation.measured, observation.model.model);
  }
  if (arm) serializeArm(ar, *arm, version);
  ar& make_nvp("tropoMap_", observation.model.tropoMapping);
  ar& make_nvp("ionoCoeff_", observation.model.ionoCoefficient);
  if constexpr (std::is_same_v<Model, CarrierPhase>) {
    ar& make_nvp("lambda_", observation.model.model.wavelength);
  }
}
#endif

/// Avoid allocating a residual vector for a scalar isotropic observation.
template <class Factor, class Evaluate, size_t... I>
double scalarError(const Factor& factor, const Values& values,
                   Evaluate evaluate, std::index_sequence<I...>) {
  const auto* noise =
      dynamic_cast<const noiseModel::Isotropic*>(factor.noiseModel().get());
  if (!noise || noise->dim() != 1)
    return factor.NoiseModelFactor::error(values);
  if (!factor.active(values)) return 0.0;

  const double residual =
      evaluate(values.at<typename Factor::template ValueType<I + 1>>(
          factor.keys()[I])...);
  const double invSigma = noise->invsigma(0);
  return noise->loss(residual * residual * invSigma * invSigma);
}

/// Assemble the receiver block, scalar columns and signed RHS in one matrix.
/// Only Gaussian whitening acts identically on every column. Delegate other
/// models (including robust losses and constraints) to the typed factor.
template <class Linear, class TypedFactor, class Fill>
GaussianFactor::shared_ptr linearizeGaussian(const TypedFactor& factor,
                                             const Values& values, size_t rows,
                                             Fill fill) {
  const auto* gaussian =
      dynamic_cast<const noiseModel::Gaussian*>(factor.noiseModel().get());
  if (!gaussian || gaussian->isConstrained() || gaussian->dim() != rows ||
      rows == 0)
    return factor.TypedFactor::linearize(values);
  if (!factor.active(values)) return nullptr;

  using State = typename TypedFactor::X1;
  std::shared_ptr<JacobianFactor> result;
  if constexpr (std::is_same_v<Linear, JacobianFactor>) {
    // Only double-difference code has a variable number of rows.
    const std::array widths{traits<State>::dimension};
    result = std::make_shared<JacobianFactor>(
        factor.keys(),
        VerticalBlockMatrix(widths, static_cast<Eigen::Index>(rows), true),
        nullptr);
  } else {
    result = std::make_shared<Linear>(factor.keys());
  }
  Matrix& Ab = result->matrixObject().matrix();
  fill(values.at<State>(factor.keys()[0]), Ab);
  gaussian->WhitenInPlace(Ab);
  return result;
}

/// Connect one observation to a position or pose and the model's scalar keys.
template <class Model, bool Arm = false, class Output = Vector,
          class Signature = typename Model::Variables>
class MeasurementFactor;

/// Expand the model signature into a typed factor and its Jacobian blocks.
template <class Model, bool Arm, class Output, class... Variables>
class MeasurementFactor<Model, Arm, Output, std::tuple<Variables...>>
    : public NoiseModelFactorT<Output, PositionState<Arm>, Variables...>,
      protected ArmStorage<Arm> {
 protected:
  using State = PositionState<Arm>;
  using Base = NoiseModelFactorT<Output, State, Variables...>;
  Observation<Model> observation_;

  MeasurementFactor() = default;

  MeasurementFactor(const SharedNoiseModel& noise,
                    const std::array<Key, Base::N>& keys,
                    const Observation<Model>& observation,
                    const ArmStorage<Arm>& storage = {})
      : Base(noise, keys),
        ArmStorage<Arm>(storage),
        observation_(observation) {}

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

  /// Apply the chain rule only when a pose derivative is requested.
  Output evaluateError(const State& state, const Variables&... variables,
                       Matrix* Hstate,
                       Jacobian<Variables>... Hvariables) const override {
    if constexpr (Arm) {
      Matrix36 Dpose;
      const Point3 p = this->arm_(state, Hstate ? &Dpose : nullptr);
      Matrix13 Hposition;
      const double error = observation_.residual(
          p, variables..., Hstate ? &Hposition : nullptr, Hvariables...);
      if (Hstate) *Hstate = Hposition * Dpose;
      return Vector1(error);
    } else {
      return Vector1(
          observation_.residual(state, variables..., Hstate, Hvariables...));
    }
  }

  /// Compute the cost without requesting any derivatives.
  double error(const Values& values) const override {
    return scalarError(
        *this, values,
        [&](const State& state, const Variables&... variables) {
          return observation_.residual(position(state), variables..., nullptr,
                                       Jacobian<Variables>{}...);
        },
        std::make_index_sequence<Base::N>{});
  }

  /// Evaluate one row directly into the augmented Jacobian.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    using Linear = FixedJacobianFactor<1, traits<State>::dimension,
                                       traits<Variables>::dimension...>;
    return linearizeGaussian<Linear, Base>(
        *this, values, 1, [&](const State& state, Matrix& Ab) {
          fillRow(state, values, Ab, std::index_sequence_for<Variables...>{});
        });
  }

 private:
  Point3 position(const State& state, Matrix36* Dpose = nullptr) const {
    if constexpr (Arm)
      return this->arm_(state, Dpose);
    else
      return state;
  }

  template <size_t... I>
  void fillRow(const State& state, const Values& values, Matrix& Ab,
               std::index_sequence<I...>) const {
    constexpr int width = traits<State>::dimension;
    Matrix36 Dpose;
    const Point3 antenna = position(state, &Dpose);
    Matrix13 gradient;
    Ab(0, width + sizeof...(I)) = -observation_.residual(
        antenna, values.at<Variables>(this->keys_[I + 1])..., &gradient,
        Eigen::Ref<Matrix1>(Ab.block<1, 1>(0, width + I))...);
    if constexpr (Arm)
      Ab.leftCols<6>() = gradient * Dpose;
    else
      Ab.leftCols<3>() = gradient;
  }
};

}  // namespace gtsam::gnss
