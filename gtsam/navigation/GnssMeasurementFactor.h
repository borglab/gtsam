/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssMeasurementFactor.h
 * GNSS factors with fixed or variable observation counts.
 */
#pragma once

#include <gtsam/linear/FixedJacobianFactor.h>
#include <gtsam/navigation/GnssBatchNoise.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssObservation.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/array.hpp>
#include <boost/serialization/version.hpp>
#endif

#include <algorithm>
#include <array>
#include <cassert>
#include <iostream>
#include <optional>
#include <tuple>
#include <type_traits>
#include <typeinfo>
#include <utility>
#include <vector>

namespace gtsam::gnss {

/// Compare fixed satellite geometry and clock data.
inline bool sameModel(const detail::ClockedRange& a,
                      const detail::ClockedRange& b, double tol) {
  return traits<Point3>::Equals(a.satellitePosition, b.satellitePosition,
                                tol) &&
         traits<double>::Equals(a.satelliteClockBias, b.satelliteClockBias,
                                tol);
}

/// Compare the phase geometry and wavelength.
inline bool sameModel(const CarrierPhase& a, const CarrierPhase& b,
                      double tol) {
  return sameModel(a.range, b.range, tol) &&
         traits<double>::Equals(a.wavelength, b.wavelength, tol);
}

template <class Model>
bool sameAtmosphericModel(const Model& a, const Model& b, double tol) {
  return sameModel(a.model, b.model, tol) &&
         traits<double>::Equals(a.tropoMapping, b.tropoMapping, tol) &&
         traits<double>::Equals(a.ionoCoefficient, b.ionoCoefficient, tol);
}

inline bool sameModel(const AtmosphericPseudorange& a,
                      const AtmosphericPseudorange& b, double tol) {
  return sameAtmosphericModel(a, b, tol);
}

inline bool sameModel(const AtmosphericCarrierPhase& a,
                      const AtmosphericCarrierPhase& b, double tol) {
  return sameAtmosphericModel(a, b, tol);
}

/// Compare the affine prediction and ECEF line of sight.
inline bool sameModel(const RangeRate& a, const RangeRate& b, double tol) {
  return traits<Vector3>::Equals(a.velocityGradient, b.velocityGradient, tol) &&
         traits<double>::Equals(a.satelliteRate, b.satelliteRate, tol) &&
         traits<Point3>::Equals(a.lineOfSight, b.lineOfSight, tol);
}

/// Compare the relative range-rate predictions.
inline bool sameModel(const InterSatRangeRate& a, const InterSatRangeRate& b,
                      double tol) {
  return traits<Vector3>::Equals(a.velocityGradient, b.velocityGradient, tol) &&
         traits<double>::Equals(a.satelliteRate, b.satelliteRate, tol);
}

/// Compare the satellite position and fixed base range.
inline bool sameModel(const detail::DifferencedRange& a,
                      const detail::DifferencedRange& b, double tol) {
  return traits<Point3>::Equals(a.satelliteAtRover, b.satelliteAtRover, tol) &&
         traits<double>::Equals(a.baseRange, b.baseRange, tol);
}

inline bool sameModel(const DifferencedCarrierPhase& a,
                      const DifferencedCarrierPhase& b, double tol) {
  return sameModel(a.range, b.range, tol) &&
         traits<double>::Equals(a.wavelength, b.wavelength, tol);
}

/// Compare scalar observations. The caller's noise model carries the weight.
template <class Model>
bool sameObservation(const Observation<Model>& a, const Observation<Model>& b,
                     double tol) {
  return sameModel(a.model, b.model, tol) &&
         traits<double>::Equals(a.measured, b.measured, tol);
}

/// Scalar parameters of the built-in robust model with isotropic noise.
struct ScalarRobustNoise {
  const noiseModel::mEstimator::Base* estimator = nullptr;
  double invSigma = 1.0;
};

inline ScalarRobustNoise scalarRobustNoise(const noiseModel::Base* model) {
  // Custom models can override vector whitening and loss.
  if (!model || typeid(*model) != typeid(noiseModel::Robust) ||
      model->dim() != 1) {
    return {};
  }
  const auto& robust = static_cast<const noiseModel::Robust&>(*model);
  const auto& inner = *robust.noise();
  if (inner.dim() != 1 || (typeid(inner) != typeid(noiseModel::Isotropic) &&
                           typeid(inner) != typeid(noiseModel::Unit))) {
    return {};
  }
  return {robust.robust().get(),
          static_cast<const noiseModel::Isotropic&>(inner).invsigma(0)};
}

/// Avoid allocating a residual vector for a scalar isotropic observation.
template <class... Args, class Factor, class Evaluate, size_t... I>
double scalarError(const Factor& factor, const Values& values,
                   Evaluate evaluate, std::index_sequence<I...>) {
  const auto* model = factor.noiseModel().get();
  const auto* noise = dynamic_cast<const noiseModel::Isotropic*>(model);
  const auto robust = noise ? ScalarRobustNoise{} : scalarRobustNoise(model);
  if (noise ? noise->dim() != 1 : !robust.estimator) {
    return factor.NoiseModelFactor::error(values);
  }
  if (!factor.active(values)) return 0.0;

  const double residual = evaluate(values.at<Args>(factor.keys()[I])...);
  if (robust.estimator) {
    return robust.estimator->loss(
        robustArgument(*robust.estimator, -residual * robust.invSigma));
  }
  const double invSigma = noise->invsigma(0);
  return noise->loss(residual * residual * invSigma * invSigma);
}

/// Write and whiten a fixed-size Jacobian for supported scalar noise models.
template <class Linear, class State, class Factor, class Fill>
GaussianFactor::shared_ptr linearizeScalar(const Factor& factor,
                                           const Values& values, Fill fill) {
  const auto* model = factor.noiseModel().get();
  const auto* gaussian = dynamic_cast<const noiseModel::Gaussian*>(model);
  const auto robust = gaussian ? ScalarRobustNoise{} : scalarRobustNoise(model);
  if (gaussian ? gaussian->dim() != 1 : !robust.estimator) {
    return factor.NoiseModelFactor::linearize(values);
  }
  if (!factor.active(values)) return nullptr;
  auto result = std::make_shared<Linear>(factor.keys());
  Matrix& Ab = result->matrixObject().matrix();
  fill(values.at<State>(factor.keys()[0]), Ab);
  if (robust.estimator) {
    Ab *= robust.invSigma;
    Ab *= robust.estimator->sqrtWeight(
        robustArgument(*robust.estimator, Ab(0, Ab.cols() - 1)));
  } else {
    gaussian->WhitenInPlace(Ab);
    if (gaussian->isConstrained()) {
      result->setModel(
          true,
          static_cast<const noiseModel::Constrained*>(gaussian)
              ->unit()
              ->sigmas());
    }
  }
  return result;
}

/// Prepare the observation model and clock arguments shared by a batch.
template <class Model>
struct Epoch;

/// Defaults for epochs whose observations all use the same graph keys.
struct SharedKeys {
  static constexpr size_t rowKeyCount = 0;
  static constexpr bool singleRow = false;
  static constexpr bool rowDependentSharedJacobian = false;
};

/// A typed factor with one observation and the caller's noise model.
template <class Model>
struct SingleObservation : SharedKeys {
  using Input = Observation<Model>;
  static constexpr bool singleRow = true;
};

/// Each role has its own range in the factor's keys, in model argument order.
/// Row slots are relative to that range so adding a correction never shifts
/// an existing observation's ambiguity slot.
template <size_t Count>
class BatchKeySlots {
  std::vector<std::array<size_t, Count>> slots_;
  std::array<size_t, Count> counts_{};

  size_t offset(size_t shared, size_t role) const {
    for (size_t i = 0; i < role; ++i) shared += counts_[i];
    return shared;
  }

 public:
  void append(KeyVector& keys, size_t shared,
              const std::array<Key, Count>& rowKeys) {
    auto counts = counts_;
    std::array<size_t, Count> slots;
    size_t added = 0;
    for (size_t role = 0; role < Count; ++role) {
      const auto key = rowKeys[role];
      const auto it = std::find(keys.begin(), keys.end(), key);
      if (it == keys.end()) {
        if (std::find(rowKeys.begin(), rowKeys.begin() + role, key) !=
            rowKeys.begin() + role)
          throw std::invalid_argument("GNSS key used for different variables");
        slots[role] = counts[role]++;
        ++added;
      } else {
        const size_t index = std::distance(keys.begin(), it);
        const size_t first = offset(shared, role);
        if (index < first || index >= first + counts_[role])
          throw std::invalid_argument("GNSS key used for different variables");
        slots[role] = index - first;
      }
    }

    // Reserve before publishing any keys or slots.
    if (keys.size() + added > keys.capacity())
      keys.reserve(std::max(keys.size() + added, 2 * keys.capacity()));
    slots_.push_back(slots);
    for (size_t role = 0; role < Count; ++role) {
      const size_t first = offset(shared, role);
      if (counts[role] != counts_[role])
        keys.insert(keys.begin() + first + slots[role], rowKeys[role]);
      counts_[role] = counts[role];
    }
  }

  size_t column(size_t shared, size_t row, size_t role) const {
    return offset(shared, role) + slots_[row][role];
  }

  bool operator==(const BatchKeySlots& other) const {
    return slots_ == other.slots_;
  }
};

template <>
class BatchKeySlots<0> {};

/// Select how an epoch eliminates the common receiver clock.
enum class ClockElimination { DoubleDifference, Projection };

/// The first keys describe an ECEF position or velocity, or the body states
/// needed to compute them. Epoch<Model> supplies the remaining clock keys.
template <class Model, bool Arm = false,
          class States = std::conditional_t<
              Arm, typename Epoch<Model>::ArmStates, std::tuple<Vector3>>,
          class Clocks = typename Epoch<Model>::Clocks,
          class Policy = Epoch<Model>>
class MeasurementFactor;

/// Expand the state and clock signatures into one typed evaluation.
template <class Model, bool Arm, class Policy, class... States, class... Clocks>
class MeasurementFactor<Model, Arm, std::tuple<States...>,
                        std::tuple<Clocks...>, Policy>
    : public NoiseModelFactor,
      protected ArmStorage<Arm>,
      private BatchKeySlots<Policy::rowKeyCount> {
 protected:
  using Base = NoiseModelFactor;
  using Input = typename Policy::Input;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;
  using Variables = std::tuple<States..., Clocks...>;
  inline static constexpr std::array<int, sizeof...(States) + sizeof...(Clocks)>
      widths{traits<States>::dimension..., traits<Clocks>::dimension...};
  inline static constexpr auto columnOffsets = [] {
    std::array<int, widths.size() + 1> offsets{};
    for (size_t j = 0; j < widths.size(); ++j) {
      offsets[j + 1] = offsets[j] + widths[j];
    }
    return offsets;
  }();

  static constexpr size_t rowKeyCount = Policy::rowKeyCount;
  static constexpr bool singleRow = Policy::singleRow;
  using Slots = BatchKeySlots<rowKeyCount>;
  using RowKeys = std::array<Key, rowKeyCount>;
  using Row = Observation<Model>;
  std::conditional_t<singleRow, std::array<Row, 1>, std::vector<Row>>
      observations_;
  Policy epoch_;
  Robust robust_;

  MeasurementFactor() = default;

  MeasurementFactor(const std::array<Key, widths.size()>& keys,
                    const Robust& robust, const ArmStorage<Arm>& storage = {},
                    const Policy& epoch = {})
      : ArmStorage<Arm>(storage), epoch_(epoch), robust_(robust) {
    this->keys_.assign(keys.begin(), keys.end());
    if constexpr (rowKeyCount != 0) {
      for (size_t j = 0; j < keys.size(); ++j) {
        if (std::find(keys.begin(), keys.begin() + j, keys[j]) !=
            keys.begin() + j)
          throw std::invalid_argument("GNSS key used for different variables");
      }
    }
  }

  template <size_t Count = rowKeyCount, std::enable_if_t<Count == 0, int> = 0>
  MeasurementFactor(const std::array<Key, widths.size()>& keys,
                    std::vector<Input> observations, const Robust& robust,
                    const ArmStorage<Arm>& storage = {},
                    const Policy& epoch = {})
      : MeasurementFactor(keys, robust, storage, epoch) {
    if constexpr (std::is_same_v<Input, Row>) {
      observations_ = std::move(observations);
      for (auto& row : observations_) prepare(row);
    } else {
      observations_.reserve(observations.size());
      for (const auto& input : observations)
        appendObservation({}, epoch_.observation(input));
    }
    updateIndependentNoise();
  }

  template <bool Single = singleRow, std::enable_if_t<Single, int> = 0>
  MeasurementFactor(const SharedNoiseModel& noise,
                    const std::array<Key, widths.size()>& keys,
                    const Row& observation, const ArmStorage<Arm>& arm = {})
      : Base(noise, keys), ArmStorage<Arm>(arm), observations_{observation} {}

  Row& observation() { return observations_.front(); }
  const Row& observation() const { return observations_.front(); }

  Point3 antennaPosition(const PositionState<Arm>& state,
                         Matrix36* H = nullptr) const {
    if constexpr (Arm) {
      return this->arm_(state, H);
    } else {
      return state;
    }
  }

  // The typed interface requests dynamic Jacobian blocks. Fixed-row
  // linearization writes directly into its augmented matrix instead.
  template <class Residual>
  double evaluatePosition(const PositionState<Arm>& state, Matrix* Hstate,
                          Residual residual) const {
    if constexpr (Arm) {
      Matrix36 Dpose;
      const Point3 position = antennaPosition(state, Hstate ? &Dpose : nullptr);
      Matrix13 gradient;
      const double error = residual(position, Hstate ? &gradient : nullptr);
      if (Hstate) {
        *Hstate = gradient * Dpose;
      }
      return error;
    } else {
      return residual(state, Hstate);
    }
  }

  template <class... Arguments, class Residual>
  double positionRowErrorWith(const Values& values, Residual residual) const {
    return scalarError<PositionState<Arm>, Arguments...>(
        *this, values,
        [&](const PositionState<Arm>& state, const Arguments&... arguments) {
          return residual(antennaPosition(state), arguments..., nullptr,
                          Jacobian<Arguments>{}...);
        },
        std::make_index_sequence<1 + sizeof...(Arguments)>{});
  }

  template <class... Arguments, class ScalarRow>
  double positionRowError(const Values& values, const ScalarRow& row) const {
    return positionRowErrorWith<Arguments...>(values, [&](auto&&... args) {
      return row.residual(std::forward<decltype(args)>(args)...);
    });
  }

  template <class... Arguments>
  double positionRowError(const Values& values) const {
    return positionRowError<Arguments...>(values, observation());
  }

  /// Assemble a one-observation Gaussian factor with fixed Jacobian widths.
  template <class... Arguments, class Residual>
  GaussianFactor::shared_ptr linearizePositionRowWith(const Values& values,
                                                      Residual residual) const {
    using Linear = FixedJacobianFactor<1, traits<PositionState<Arm>>::dimension,
                                       traits<Arguments>::dimension...>;
    return linearizeScalar<Linear, PositionState<Arm>>(
        *this, values, [&](const auto& state, Matrix& Ab) {
          fillSingleRow<Arguments...>(state, values, Ab, residual,
                                      std::index_sequence_for<Arguments...>{});
        });
  }

  template <class... Arguments, class ScalarRow>
  GaussianFactor::shared_ptr linearizePositionRow(const Values& values,
                                                  const ScalarRow& row) const {
    return linearizePositionRowWith<Arguments...>(values, [&](auto&&... args) {
      return row.residual(std::forward<decltype(args)>(args)...);
    });
  }

  template <class... Arguments>
  GaussianFactor::shared_ptr linearizePositionRow(const Values& values) const {
    return linearizePositionRow<Arguments...>(values, observation());
  }

  RowKeys observationKeys(size_t row) const {
    RowKeys result{};
    if constexpr (rowKeyCount != 0) {
      for (size_t j = 0; j < rowKeyCount; ++j)
        result[j] = this->keys_[Slots::column(widths.size(), row, j)];
    }
    return result;
  }

  // Validate mutable input fields as well as constructor arguments.
  void prepare(Row& row, bool allowZero = false) const {
    if (!std::isfinite(row.sigma) || row.sigma < 0.0 ||
        (row.sigma == 0.0 && !allowZero)) {
      throw std::invalid_argument(
          "GNSS batch sigma must be finite and positive");
    }
    if constexpr (Arm) epoch_.prepare(row, this->arm_);
  }

  Vector3 antennaState(const States&... states) const {
    if constexpr (sizeof...(States) == 1) {
      return antennaPosition(states...);
    } else {
      return this->arm_(states...);
    }
  }

  /// Evaluate unwhitened rows in insertion order with optional Jacobian blocks.
  Vector evaluateRows(const States&... states, const Clocks&... clocks,
                      Jacobian<States>... Hstates,
                      Jacobian<Clocks>... Hclocks) const {
    const auto n = static_cast<Eigen::Index>(observations_.size());
    Vector errors(n);
    const std::array<Matrix*, widths.size()> blocks{Hstates..., Hclocks...};
    for (size_t j = 0; j < blocks.size(); ++j) {
      if (blocks[j]) blocks[j]->resize(n, widths[j]);
    }
    if (!((Hstates != nullptr) || ...)) {
      // No state derivatives. A requested clock column is constant across rows.
      const Vector3 antenna = antennaState(states...);
      const auto [term, coefficients] = epoch_.clock(clocks...);
      if (n == 0) return errors;
      for (Eigen::Index i = 0; i < n; ++i)
        errors(i) = rowResidual(observations_[i], i, antenna, term, nullptr);
      size_t j = sizeof...(States);
      for (double coefficient : coefficients) {
        if (blocks[j]) blocks[j]->setConstant(coefficient);
        ++j;
      }
      return errors;
    }
    const auto store = [&](Eigen::Index i, double error) {
      errors(i) = error;
      return 1.0;
    };
    const auto block = [&](Eigen::Index i, size_t j, const auto& row) {
      if (blocks[j]) blocks[j]->row(i) = row;
    };
    evaluate(states..., clocks..., store, block, blocks[0] != nullptr);
    return errors;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store prepared observations in the receiver frame.
  template <class Archive>
  void serializeObservations(Archive& ar, bool allowZeroFirst = false) {
    ar& BOOST_SERIALIZATION_NVP(observations_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
    if constexpr (Archive::is_loading::value &&
                  (rowKeyCount != 0 ||
                   !std::is_base_of_v<SharedKeys, Policy>)) {
      for (auto& row : observations_)
        prepare(row, allowZeroFirst && &row == observations_.data());
    }
    if constexpr (rowKeyCount != 0) {
      std::vector<RowKeys> bindings;
      if constexpr (Archive::is_saving::value) {
        bindings.resize(observations_.size());
        for (size_t i = 0; i < observations_.size(); ++i)
          bindings[i] = observationKeys(i);
      }
      ar& BOOST_SERIALIZATION_NVP(bindings);
      if constexpr (Archive::is_loading::value) {
        const auto keys = this->keys_;
        if (keys.empty() && bindings.empty() && observations_.empty()) return;
        if (bindings.size() != observations_.size() ||
            keys.size() < widths.size())
          throw std::invalid_argument("Invalid GNSS batch bindings");
        this->keys_.resize(widths.size());
        static_cast<Slots&>(*this) = Slots{};
        for (const auto& rowKeys : bindings)
          Slots::append(this->keys_, widths.size(), rowKeys);
        if (keys != this->keys_)
          throw std::invalid_argument("Invalid GNSS batch key order");
      }
    }
  }

  void clearBatchRows() {
    observations_.clear();
    robust_.reset();
    static_cast<Slots&>(*this) = Slots{};
  }

  /// Serialize the concrete factor's noise-model base.
  template <class Archive, class Derived>
  static void serializeBase(Archive& ar, Derived& factor) {
    ar.template register_type<IndependentRobust>();
    ar& boost::serialization::make_nvp(
        "Base", boost::serialization::base_object<NoiseModelFactor>(factor));
  }
  template <class Archive, class Derived>
  void serializeBatch(Archive& ar, Derived& factor) {
    serializeBase(ar, factor);
    serializeObservations(ar);
    if constexpr (Arm) ar& boost::serialization::make_nvp("arm_", this->arm_);
  }
#endif

  /// Append one observation and bind its satellite-specific graph keys.
  void appendObservation(const RowKeys& rowKeys, Row row,
                         bool allowZero = false) {
    prepare(row, allowZero);
    if constexpr (rowKeyCount != 0) {
      if (observations_.size() == observations_.capacity())
        observations_.reserve(std::max(size_t{1}, 2 * observations_.size()));
      Slots::append(this->keys_, widths.size(), rowKeys);
    }
    observations_.push_back(std::move(row));
  }

  Vector batchUnwhitened(const Values& values, OptionalMatrixVecType H) const {
    if (observations_.empty()) {
      if (H) H->clear();
      return Vector(0);
    }
    if (!H) {
      return withValues(
          values,
          [&](const States&... states, const Clocks&... clocks) {
            Vector errors(observations_.size());
            const auto antenna = antennaState(states...);
            const auto clock = epoch_.clock(clocks...);
            for (size_t i = 0; i < observations_.size(); ++i)
              errors(i) = rowResidual(observations_[i], i, antenna, clock.first,
                                      nullptr, &values);
            return errors;
          },
          std::make_index_sequence<widths.size()>{});
    }
    auto matrix = assemble<false>(values);
    H->resize(this->keys_.size());
    for (size_t j = 0; j < H->size(); ++j) H->at(j) = matrix(j);
    return -matrix(this->keys_.size()).col(0);
  }

  /// Whiten a raw augmented system using the factor's current noise model.
  GaussianFactor::shared_ptr linearizeWithNoise(
      const Values& values, VerticalBlockMatrix matrix) const {
    const auto* noise = this->noiseModel().get();
    if (noise && (noise->isConstrained() || noise->dim() != dim()))
      return this->NoiseModelFactor::linearize(values);
    if (const auto* gaussian =
            dynamic_cast<const noiseModel::Gaussian*>(noise)) {
      gaussian->WhitenInPlace(matrix.full());
    } else if (noise) {
      Matrix system = matrix.full();
      Vector rhs = system.col(system.cols() - 1);
      noise->WhitenSystem(system, rhs);
      system.col(system.cols() - 1) = rhs;
      matrix.full() = system;
    }
    return std::make_shared<JacobianFactor>(this->keys_, std::move(matrix),
                                            nullptr);
  }

  /// Create the authoritative noise model for an independent batch.
  void updateIndependentNoise() {
    Vector sigmas(observations_.size());
    for (Eigen::Index i = 0; i < sigmas.size(); ++i)
      sigmas(i) = observations_[i].sigma;
    this->noiseModel_ = independentNoise(sigmas, robust_);
  }

 public:
  using NoiseModelFactor::unwhitenedError;

  /// Append an observation to the same receiver epoch.
  template <size_t Count = rowKeyCount, std::enable_if_t<Count == 0, int> = 0>
  void add(const Input& observation) {
    appendObservation({}, epoch_.observation(observation));
    updateIndependentNoise();
  }

  /// Return the number of observations.
  size_t dim() const override { return observations_.size(); }

  /// Prepared rows in residual order, with gradients in the receiver frame.
  const auto& observations() const { return observations_; }

  /// Return the optional estimator applied independently to each row.
  const Robust& robust() const {
    if (const auto& noise = this->noiseModel()) {
      if (const auto* robust =
              dynamic_cast<const noiseModel::Robust*>(noise.get()))
        return robust->robust();
      static const Robust none;
      return none;
    }
    return robust_;
  }

  /// Print the keys, measurement data and receiver configuration.
  void print(
      const std::string& s = "",
      const KeyFormatter& formatter = DefaultKeyFormatter) const override {
    Base::print(s, formatter);
    if constexpr (singleRow) return;
    if constexpr (!std::is_empty_v<Policy>) epoch_.print();
    if constexpr (Arm) this->arm_.print();
    std::cout << "  observations: " << observations_.size() << '\n';
    for (const auto& row : observations_)
      std::cout << "  measured " << row.measured << ", sigma " << row.sigma
                << '\n';
    if (robust_) robust_->print("  robust: ");
  }

  /// Compare the keys, receiver, model and independent observations.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    if constexpr (singleRow) {
      // A typed facade can supply model-specific equality. This also allows
      // one-row factors for predictions that do not implement comparison.
      return Base::equals(expected, tol);
    } else {
      const auto* other = dynamic_cast<const MeasurementFactor*>(&expected);
      if (!other || !Base::equals(*other, tol)) return false;
      if constexpr (!std::is_empty_v<Policy>) {
        if (!epoch_.equals(other->epoch_, tol)) return false;
      }
      if constexpr (Arm) {
        if (!this->arm_.equals(other->arm_, tol)) return false;
      }
      if constexpr (rowKeyCount != 0) {
        if (!(static_cast<const Slots&>(*this) ==
              static_cast<const Slots&>(*other)))
          return false;
      }
      const auto same = [tol](const Row& a, const Row& b) {
        return sameObservation(a, b, tol) &&
               traits<double>::Equals(a.sigma, b.sigma, tol);
      };
      return robustEquals(robust_, other->robust_, tol) &&
             std::equal(observations_.begin(), observations_.end(),
                        other->observations_.begin(), other->observations_.end(),
                        same);
    }
  }

  /// Return unwhitened rows and one Jacobian block per distinct key.
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    if constexpr (singleRow) {
      throw std::logic_error(
          "Single-row GNSS factor must override unwhitenedError");
    } else {
      return batchUnwhitened(values, H);
    }
  }

  /// Evaluate cost with the weighting appropriate to the row layout.
  double error(const Values& values) const override {
    if constexpr (singleRow) {
      return positionRowError<Clocks...>(values);
    } else {
      if (observations_.empty() || !this->active(values)) return 0.0;
      return this->NoiseModelFactor::error(values);
    }
  }

  /// Assemble and weight the augmented Jacobian.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if constexpr (singleRow) {
      return linearizePositionRow<Clocks...>(values);
    } else {
      if (observations_.empty()) return std::make_shared<JacobianFactor>();
      if (!this->active(values)) return nullptr;
      return linearizeWithNoise(values, assemble<false>(values));
    }
  }

 protected:
  template <class... Arguments, class Residual, size_t... I>
  void fillSingleRow(const PositionState<Arm>& state, const Values& values,
                     Matrix& Ab, const Residual& residual,
                     std::index_sequence<I...>) const {
    constexpr int width = traits<PositionState<Arm>>::dimension;
    Matrix36 Dpose;
    const Point3 position = antennaPosition(state, &Dpose);
    Matrix13 gradient;
    Ab(0, width + sizeof...(I)) = -residual(
        position, values.at<Arguments>(this->keys_[I + 1])..., &gradient,
        Eigen::Ref<Matrix1>(Ab.block<1, 1>(0, width + I))...);
    if constexpr (Arm) {
      Ab.leftCols<6>() = gradient * Dpose;
    } else {
      Ab.leftCols<3>() = gradient;
    }
  }

  template <bool Whiten>
  VerticalBlockMatrix assemble(const Values& values) const {
    const auto n = static_cast<Eigen::Index>(observations_.size());
    auto Ab = [&] {
      if constexpr (rowKeyCount == 0) {
        return VerticalBlockMatrix(widths, n, true);
      } else {
#if EIGEN_VERSION_AT_LEAST(3, 4, 0)
        // Only the shared blocks have variable widths. Generate the scalar
        // suffix without allocating a separate vector of block dimensions.
        const auto blockWidths = Eigen::VectorXi::NullaryExpr(
            this->keys_.size(), [](Eigen::Index j) {
              return j < static_cast<Eigen::Index>(widths.size()) ? widths[j]
                                                                  : 1;
            });
#else
        std::vector<int> blockWidths(this->keys_.size(), 1);
        std::copy(widths.begin(), widths.end(), blockWidths.begin());
#endif
        VerticalBlockMatrix result(blockWidths, n, true);
        result.matrix().setZero();
        return result;
      }
    }();
    if (!n) return Ab;
    Matrix& matrix = Ab.matrix();
    auto b = matrix.col(matrix.cols() - 1);
    withValues(
        values,
        [&](const States&... states, const Clocks&... clocks) {
          evaluate(
              states..., clocks...,
              [&](Eigen::Index i, double residual) {
                if constexpr (!Whiten) {
                  b(i, 0) = -residual;
                  return 1.0;
                } else {
                  return whitenRow(residual, observations_[i].sigma, robust_,
                                   b(i, 0));
                }
              },
              [&](Eigen::Index i, size_t j, const auto& row) {
                constexpr int width =
                    std::decay_t<decltype(row)>::ColsAtCompileTime;
                // Shared blocks have fixed widths. All later keys are scalar.
                const size_t column = j < widths.size() ? columnOffsets[j]
                                                        : columnOffsets.back() +
                                                              j - widths.size();
                if constexpr (width == 1) {
                  matrix(i, column) = row(0, 0);
                } else {
                  matrix.template block<1, width>(i, column) = row;
                }
              },
              true, &values);
        },
        std::make_index_sequence<widths.size()>{});
    return Ab;
  }

  template <class Function, size_t... I>
  decltype(auto) withValues(const Values& values, Function function,
                            std::index_sequence<I...>) const {
    return function(
        values.at<std::tuple_element_t<I, Variables>>(this->keys_[I])...);
  }

  template <class Clock>
  double rowResidual(
      const Row& row, size_t index, const Vector3& antenna, Clock clock,
      Matrix13* H, const Values* values = nullptr,
      std::array<Matrix1, rowKeyCount>* derivatives = nullptr) const {
    if constexpr (rowKeyCount != 0) {
      std::array<double, rowKeyCount> scalars;
      for (size_t j = 0; j < rowKeyCount; ++j)
        scalars[j] = values->at<double>(
            this->keys_[Slots::column(widths.size(), index, j)]);
      return epoch_.residual(row, antenna, clock, scalars, H, derivatives);
    } else if constexpr (std::is_base_of_v<SharedKeys, Policy>) {
      if constexpr (sizeof...(Clocks) == 0)
        return row.residual(antenna, H);
      else
        return row.residual(antenna, clock, H);
    } else {
      return epoch_.residual(row, antenna, clock, {}, H, nullptr);
    }
  }

  // Both evaluation paths share this loop. The residual writer returns one
  // for raw rows and the whitening scale for a linearization.
  template <class Residual, class Block>
  void evaluate(const States&... states, const Clocks&... clocks,
                Residual residual, Block block, bool needPose = true,
                const Values* values = nullptr) const {
    const auto clock = epoch_.clock(clocks...);
    const auto rows = [&](const Vector3& antenna, const auto& writeState) {
      const auto n = static_cast<Eigen::Index>(observations_.size());
      for (Eigen::Index i = 0; i < n; ++i) {
        Matrix13 gradient;
        std::array<Matrix1, rowKeyCount> derivatives;
        double error = rowResidual(observations_[i], i, antenna, clock.first,
                                   &gradient, values, &derivatives);
        const double scale = residual(i, error);
        gradient *= scale;
        writeState(i, gradient);
        size_t j = sizeof...(States);
        auto coefficients = clock.second;
        if constexpr (Policy::rowDependentSharedJacobian) {
          epoch_.sharedDerivatives(observations_[i], coefficients);
        }
        for (double coefficient : coefficients) {
          block(i, j++, Matrix1::Constant(scale * coefficient));
        }
        if constexpr (rowKeyCount != 0) {
          for (size_t role = 0; role < rowKeyCount; ++role) {
            block(i, Slots::column(widths.size(), i, role),
                  Matrix1::Constant(scale * derivatives[role](0)));
          }
        }
      }
    };
    if constexpr (Arm) {
      evaluateArm(states..., needPose, rows, block);
    } else {
      rows(states...,
           [&](Eigen::Index i, const Matrix13& g) { block(i, 0, g); });
    }
  }

  // A position measurement depends on all six pose coordinates.
  template <class Rows, class Block>
  void evaluateArm(const Pose3& pose, bool, const Rows& rows,
                   const Block& block) const {
    Matrix36 Dpose;
    const Point3 p = antennaPosition(pose, &Dpose);
    rows(p, [&](Eigen::Index i, const Matrix13& g) { block(i, 0, g * Dpose); });
  }

  // A velocity measurement depends on rotation and the separate velocity key.
  template <class Rows, class Block>
  void evaluateArm(const Pose3& pose, const Vector3& velocity, bool needPose,
                   const Rows& rows, const Block& block) const {
    Matrix3 Drotation;
    const Vector3 v =
        this->arm_(pose, velocity, needPose ? &Drotation : nullptr);
    rows(v, [&](Eigen::Index i, const Matrix13& g) {
      if (needPose) {
        Matrix16 Hpose;
        Hpose.head<3>() = g * Drotation;
        Hpose.tail<3>().setZero();
        block(i, 0, Hpose);
      }
      block(i, 1, g);
    });
  }
};

/// An epoch of differential ranges with an explicit or eliminated clock.
template <class Model, bool HasClock, size_t KeyCount, bool AddClock = false>
struct DifferentialEpoch {
  using Input = Observation<Model>;
  static constexpr size_t rowKeyCount = KeyCount;
  static constexpr bool singleRow = false;
  static constexpr bool rowDependentSharedJacobian = false;

  static auto clock(double bias) {
    return std::make_pair(AddClock ? C_LIGHT * bias : bias,
                          std::array{C_LIGHT});
  }

  static auto clock() { return std::make_pair(0.0, std::array<double, 0>{}); }

  template <class Row>
  static void prepare(Row&, const LeverArm&) {}

  template <class Row>
  static Row observation(const Row& row) {
    return row;
  }

  template <class Row>
  static double residual(const Row& row, const Point3& antenna, double clock,
                         const std::array<double, KeyCount>& scalars,
                         Matrix13* H,
                         std::array<Matrix1, KeyCount>* derivatives) {
    return residual(row, antenna, clock, scalars, H, derivatives,
                    std::make_index_sequence<KeyCount>{});
  }

 private:
  template <class Row, size_t... I>
  static double residual(const Row& row, const Point3& antenna, double clock,
                         const std::array<double, KeyCount>& scalars,
                         Matrix13* H,
                         std::array<Matrix1, KeyCount>* derivatives,
                         std::index_sequence<I...>) {
    if constexpr (HasClock && !AddClock) {
      return row.residual(antenna, clock, scalars[I]..., H, nullptr,
                          (derivatives ? &(*derivatives)[I] : nullptr)...);
    } else {
      return row.residual(antenna, scalars[I]..., H,
                          (derivatives ? &(*derivatives)[I] : nullptr)...) +
             clock;
    }
  }
};

/// An epoch that eliminates the receiver clock before applying its noise model.
template <class Model, bool Arm, size_t KeyCount>
class ClockEliminatingMeasurementFactor
    : public MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                               std::tuple<>,
                               DifferentialEpoch<Model, false, KeyCount>> {
  using Base =
      MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                        std::tuple<>, DifferentialEpoch<Model, false, KeyCount>>;
  using State = PositionState<Arm>;

 protected:
  using typename Base::Robust;
  using typename Base::Row;
  using typename Base::RowKeys;

 private:
  ClockElimination mode_ = ClockElimination::DoubleDifference;
  std::vector<double> inverseSigmas_;

  Eigen::Map<const Vector> clockWeights() const {
    return {inverseSigmas_.data(),
            static_cast<Eigen::Index>(inverseSigmas_.size())};
  }

  template <class Derived>
  void projectRows(Eigen::MatrixBase<Derived>& rows) const {
    const auto weights = clockWeights();
    rows.array().colwise() *= weights.array();
    projectClock(rows, weights);
  }

  template <class Derived>
  void differenceRows(Eigen::MatrixBase<Derived>& rows) const {
    if (rows.rows()) {
      rows.bottomRows(rows.rows() - 1).rowwise() -= rows.row(0);
      rows.bottomRows(rows.rows() - 1) *= -1.0;
    }
  }

  Vector eliminateErrors(Vector errors) const {
    if (doubleDifferenceMode()) {
      if (errors.size()) {
        differenceRows(errors);
        return errors.tail(errors.size() - 1);
      }
    } else if (errors.size()) {
      projectRows(errors);
    }
    return errors;
  }

  void eliminateJacobian(Matrix& jacobian) const {
    if (doubleDifferenceMode()) {
      if (jacobian.rows()) {
        differenceRows(jacobian);
        jacobian = jacobian.bottomRows(jacobian.rows() - 1).eval();
      }
    } else if (jacobian.rows()) {
      projectRows(jacobian);
    }
  }

 protected:
  ClockEliminatingMeasurementFactor() = default;
  using Base::Base;

  bool doubleDifferenceMode() const {
    return mode_ == ClockElimination::DoubleDifference;
  }

  void setClockElimination(ClockElimination mode) { mode_ = mode; }

  ClockElimination clockEliminationMode() const { return mode_; }

  void prepare(Row& row, bool first) const {
    Base::prepare(row, first && doubleDifferenceMode());
  }

  void appendObservation(const RowKeys& keys, const Row& row) {
    if (!doubleDifferenceMode()) {
      if (inverseSigmas_.size() == inverseSigmas_.capacity())
        inverseSigmas_.reserve(std::max(size_t{1}, 2 * inverseSigmas_.size()));
    }
    Base::appendObservation(
        keys, row, this->observations_.empty() && doubleDifferenceMode());
    if (!doubleDifferenceMode()) inverseSigmas_.push_back(1.0 / row.sigma);
  }

  SharedNoiseModel noiseWith(const Row& row) const {
    if (!doubleDifferenceMode()) {
      auto unit = noiseModel::Unit::Create(this->observations_.size() + 1);
      return this->robust_ ? noiseModel::Robust::Create(this->robust_, unit)
                           : SharedNoiseModel(unit);
    }
    if (this->observations_.empty())
      return sharedReferenceNoise(row.sigma, Vector(0), this->robust_);
    Vector sigmas(this->observations_.size());
    for (size_t i = 1; i < this->observations_.size(); ++i)
      sigmas(i - 1) = this->observations_[i].sigma;
    sigmas(sigmas.size() - 1) = row.sigma;
    return sharedReferenceNoise(this->observations_.front().sigma, sigmas,
                                this->robust_);
  }

  Vector batchUnwhitened(const Values& values, OptionalMatrixVecType H) const {
    Vector errors = Base::batchUnwhitened(values, H);
    if (H)
      for (auto& jacobian : *H) eliminateJacobian(jacobian);
    return eliminateErrors(std::move(errors));
  }

  template <size_t Count = KeyCount, std::enable_if_t<Count == 0, int> = 0>
  Vector evaluateClockRows(const State& state, Matrix* Hstate) const {
    if (this->keys_.empty()) throw std::logic_error("Missing DD receiver key");
    Vector errors = Base::evaluateRows(state, Hstate);
    if (Hstate) eliminateJacobian(*Hstate);
    return eliminateErrors(std::move(errors));
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  void serializeClockBatch(Archive& ar, Derived& derived) {
    ar.template register_type<SharedReferenceGaussian>();
    Base::serializeBase(ar, derived);
    ar& boost::serialization::make_nvp("mode", mode_);
    this->serializeObservations(ar, doubleDifferenceMode());
    if constexpr (Arm) ar& boost::serialization::make_nvp("arm_", this->arm_);
    if constexpr (Archive::is_loading::value) {
      inverseSigmas_.clear();
      if (!doubleDifferenceMode()) {
        for (const auto& row : this->observations_)
          inverseSigmas_.push_back(1.0 / row.sigma);
      }
    }
  }
#endif

 public:
  using NoiseModelFactor::unwhitenedError;

  size_t dim() const override {
    const size_t n = this->observations_.size();
    return doubleDifferenceMode() && n ? n - 1 : n;
  }

  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    return batchUnwhitened(values, H);
  }

  double error(const Values& values) const override {
    if (!dim()) return 0.0;
    return this->NoiseModelFactor::error(values);
  }

  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (!dim()) return std::make_shared<JacobianFactor>();
    if (!this->active(values)) return nullptr;
    auto augmented = this->template assemble<false>(values);
    if (doubleDifferenceMode()) {
      differenceRows(augmented.matrix());
      augmented.rowStart() = 1;
    } else {
      projectRows(augmented.matrix());
    }
    return this->linearizeWithNoise(values, std::move(augmented));
  }

  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other =
        dynamic_cast<const ClockEliminatingMeasurementFactor*>(&expected);
    return other && mode_ == other->mode_ && Base::equals(expected, tol);
  }
};

/// Bind a satellite correction before any ordinary observation-specific keys.
template <class Model>
struct CorrectionEpoch
    : DifferentialEpoch<Model, true,
                        std::tuple_size_v<typename Model::Variables>> {
  using Input = Observation<Model>;
  static constexpr size_t rowKeyCount =
      std::tuple_size_v<typename Model::Variables>;

  template <class... Args>
  static double correctedResidual(const Input& row, const Point3& antenna,
                                  double clock, double correction,
                                  OptionalJacobian<1, 1> Hcorrection,
                                  Args&&... args) {
    if (Hcorrection) (*Hcorrection)(0, 0) = -1.0;
    return row.residual(antenna, clock, std::forward<Args>(args)...) -
           correction;
  }

  static double residual(const Input& row, const Point3& antenna, double clock,
                         const std::array<double, rowKeyCount>& scalars,
                         Matrix13* H,
                         std::array<Matrix1, rowKeyCount>* derivatives) {
    return evaluate(row, antenna, clock, scalars, H, derivatives,
                    std::make_index_sequence<rowKeyCount - 1>{});
  }

 private:
  template <size_t... I>
  static double evaluate(const Input& row, const Point3& antenna, double clock,
                         const std::array<double, rowKeyCount>& scalars,
                         Matrix13* H,
                         std::array<Matrix1, rowKeyCount>* derivatives,
                         std::index_sequence<I...>) {
    return correctedResidual(
        row, antenna, clock, scalars[0],
        derivatives ? &(*derivatives)[0] : nullptr, scalars[I + 1]..., H,
        nullptr, (derivatives ? &(*derivatives)[I + 1] : nullptr)...);
  }
};

template <class Model, bool Arm>
using CorrectedMeasurementBatch =
    MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                      std::tuple<double>, CorrectionEpoch<Model>>;

/// PPP batches share the clock and zenith wet delay across satellites.
template <class Model>
struct PppEpoch : SharedKeys {
  using Input = Observation<Model>;
  static constexpr bool phase = std::is_same_v<Model, AtmosphericCarrierPhase>;
  static constexpr size_t rowKeyCount = phase ? 2 : 1;
  static constexpr bool rowDependentSharedJacobian = true;

  static auto clock(double bias, double wet) {
    return std::make_pair(std::array{bias, wet}, std::array{C_LIGHT, 0.0});
  }

  static void sharedDerivatives(const Input& row,
                                std::array<double, 2>& coefficients) {
    coefficients[1] = row.model.tropoMapping;
  }

  static void prepare(Input&, const LeverArm&) {}

  static double residual(const Input& row, const Point3& position,
                         const std::array<double, 2>& shared,
                         const std::array<double, rowKeyCount>& arguments,
                         Matrix13* H,
                         std::array<Matrix1, rowKeyCount>* derivatives) {
    Matrix1* Hiono = derivatives ? &(*derivatives)[0] : nullptr;
    if constexpr (phase) {
      return row.residual(position, shared[0], shared[1], arguments[0],
                          arguments[1], H, nullptr, nullptr, Hiono,
                          derivatives ? &(*derivatives)[1] : nullptr);
    } else {
      return row.residual(position, shared[0], shared[1], arguments[0], H,
                          nullptr, nullptr, Hiono);
    }
  }
};

/// Adapt a keyed batch to its original one-row GTSAM interface.
template <class Model, bool Arm, class Policy, class SharedArguments,
          class Signature = typename Model::Variables>
class TypedMeasurementBatch;

template <class Model, bool Arm, class Policy, class SharedArguments,
          class... Arguments>
class TypedMeasurementBatch<Model, Arm, Policy, SharedArguments,
                            std::tuple<Arguments...>>
    : public MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                               SharedArguments, Policy> {
  using State = PositionState<Arm>;
  using Batch = MeasurementFactor<Model, Arm, std::tuple<State>,
                                  SharedArguments, Policy>;
  using ScalarRow = Observation<Model>;
  using typename Batch::RowKeys;

  template <size_t... I>
  Vector unwhitenedScalar(std::index_sequence<I...>, const Values& values,
                          OptionalMatrixVecType H) const {
    if (!this->active(values)) return Vector::Zero(1);
    if (H) {
      H->resize(1 + sizeof...(Arguments));
      return evaluateScalar(values.at<State>(this->keys_[0]),
                            values.at<Arguments>(this->keys_[I + 1])...,
                            &(*H)[0], &(*H)[I + 1]...);
    }
    return evaluateScalar(values.at<State>(this->keys_[0]),
                          values.at<Arguments>(this->keys_[I + 1])..., nullptr,
                          static_cast<Jacobian<Arguments>>(nullptr)...);
  }

 protected:
  std::optional<ScalarRow> scalar_;

 protected:
  using typename Batch::Robust;
  using typename Batch::Row;

  TypedMeasurementBatch() = default;

  TypedMeasurementBatch(const std::array<Key, Batch::widths.size()>& keys,
                        const Robust& robust, const ArmStorage<Arm>& arm = {})
      : Batch(keys, robust, arm) {}

  TypedMeasurementBatch(const SharedNoiseModel& model,
                        const std::array<Key, 1 + sizeof...(Arguments)>& keys,
                        const ScalarRow& row, const ArmStorage<Arm>& arm = {})
      : scalar_(row) {
    if (model && model->dim() != 1)
      throw std::invalid_argument("Expected a scalar GNSS noise model");
    static_cast<ArmStorage<Arm>&>(*this) = arm;
    this->keys_.assign(keys.begin(), keys.end());
    this->noiseModel_ = model;
  }

  bool isScalar() const { return scalar_.has_value(); }

  const ScalarRow& observation() const {
    if (!scalar_) return this->observations_.at(0);
    return scalar_.value();
  }

  void addIndependent(const RowKeys& keys, const Row& row) {
    if (scalar_) {
      double sigma;
      Robust robust;
      extractScalarNoiseModel(this->noiseModel_, sigma, robust);
      if (!(sigma > 0.0) || !std::isfinite(sigma))
        throw std::invalid_argument(
            "Cannot batch a constrained GNSS observation");
      auto next = *this;
      RowKeys firstKeys;
      std::copy_n(this->keys_.begin() + Batch::widths.size(), firstKeys.size(),
                  firstKeys.begin());
      Row first = *scalar_;
      first.sigma = sigma;
      next.keys_.resize(Batch::widths.size());
      next.appendObservation(firstKeys, first);
      next.appendObservation(keys, row);
      next.robust_ = std::move(robust);
      next.scalar_.reset();
      next.updateIndependentNoise();
      *this = std::move(next);
    } else {
      this->appendObservation(keys, row);
      this->updateIndependentNoise();
    }
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  void serializeTypedBatch(Archive& ar, Derived& derived) {
    Batch::serializeBase(ar, derived);
    bool scalar = isScalar();
    ar& boost::serialization::make_nvp("scalar", scalar);
    if constexpr (Archive::is_loading::value) {
      scalar_.reset();
      this->clearBatchRows();
    }
    if (scalar) {
      if constexpr (Archive::is_loading::value) scalar_.emplace();
      ar& boost::serialization::make_nvp("observation", *scalar_);
    } else {
      this->serializeObservations(ar);
    }
    if constexpr (Arm) ar& boost::serialization::make_nvp("arm_", this->arm_);
  }
#endif

  Vector1 evaluateScalar(const State& state, const Arguments&... arguments,
                         Matrix* Hstate,
                         Jacobian<Arguments>... Harguments) const {
    if (dim() != 1)
      throw std::logic_error("Typed GNSS evaluation requires one observation");
    return Vector1(this->evaluatePosition(
        state, Hstate, [&](const Point3& antenna, auto* H) {
          return observation().residual(antenna, arguments..., H,
                                        Harguments...);
        }));
  }

 public:
  using NoiseModelFactor::unwhitenedError;

  size_t dim() const override { return scalar_ ? 1 : Batch::dim(); }

  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    if (scalar_) {
      return unwhitenedScalar(std::index_sequence_for<Arguments...>{}, values,
                              H);
    }
    return this->batchUnwhitened(values, H);
  }

  double error(const Values& values) const override {
    return scalar_
               ? this->template positionRowError<Arguments...>(values, *scalar_)
               : Batch::error(values);
  }

  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    return scalar_ ? this->template linearizePositionRow<Arguments...>(values,
                                                                       *scalar_)
                   : Batch::linearize(values);
  }

  bool equals(const NonlinearFactor& expected, double tol) const override {
    const auto* other = dynamic_cast<const TypedMeasurementBatch*>(&expected);
    if (!other || isScalar() != other->isScalar()) return false;
    if (!scalar_) return Batch::equals(*other, tol);
    if constexpr (Arm) {
      if (!this->arm_.equals(other->arm_, tol)) return false;
    }
    return NoiseModelFactor::equals(*other, tol) &&
           sameObservation(*scalar_, *other->scalar_, tol);
  }
};

template <bool Arm>
using CarrierPhaseBatch =
    TypedMeasurementBatch<CarrierPhase, Arm,
                          DifferentialEpoch<CarrierPhase, true, 1>,
                          std::tuple<double>>;

template <class Model, bool Arm>
using PppBatch = TypedMeasurementBatch<Model, Arm, PppEpoch<Model>,
                                       std::tuple<double, double>>;

/// Share the ordinary batch rows with the original two-ambiguity interface.
template <bool Arm>
class ClockEliminatingPhaseBatch
    : public ClockEliminatingMeasurementFactor<DifferencedCarrierPhase, Arm,
                                               1> {
  using State = PositionState<Arm>;
  using Base =
      ClockEliminatingMeasurementFactor<DifferencedCarrierPhase, Arm, 1>;
  bool scalar_ = false;

  // The same reference-minus-target operation serves the typed and fast paths.
  auto scalarResidual() const {
    return [this](const Point3& antenna, double refCycles, double targetCycles,
                  OptionalJacobian<1, 3> Hposition, OptionalJacobian<1, 1> Href,
                  OptionalJacobian<1, 1> Htarget) {
      Matrix13 HtargetPosition;
      const double ref =
          this->observations_[0].residual(antenna, refCycles, Hposition, Href);
      const double target = this->observations_[1].residual(
          antenna, targetCycles, Hposition ? &HtargetPosition : nullptr,
          Htarget);
      if (Hposition) *Hposition -= HtargetPosition;
      if (Htarget) *Htarget *= -1.0;
      return ref - target;
    };
  }

 protected:
  using typename Base::Robust;
  using typename Base::Row;

  ClockEliminatingPhaseBatch() = default;

  ClockEliminatingPhaseBatch(Key key, ClockElimination mode,
                             const Robust& robust,
                             const ArmStorage<Arm>& arm = {})
      : Base({key}, robust, arm) {
    this->setClockElimination(mode);
  }

  ClockEliminatingPhaseBatch(Key key, Key refKey, const Row& reference,
                             const Robust& robust,
                             const ArmStorage<Arm>& arm = {})
      : ClockEliminatingPhaseBatch(key, ClockElimination::DoubleDifference,
                                   robust, arm) {
    add(refKey, reference);
  }

  ClockEliminatingPhaseBatch(const SharedNoiseModel& noise, Key key, Key refKey,
                             const Row& reference, Key targetKey,
                             const Row& target, const ArmStorage<Arm>& arm = {})
      : ClockEliminatingPhaseBatch(key, ClockElimination::DoubleDifference,
                                   nullptr, arm) {
    setScalar(noise, refKey, reference, targetKey, target);
  }

  bool isScalar() const { return scalar_; }

  void setScalar(const SharedNoiseModel& noise, Key refKey,
                 const Row& reference, Key targetKey, const Row& target) {
    if (noise && noise->dim() != 1)
      throw std::invalid_argument("Expected a scalar DD phase noise model");
    if (refKey == targetKey)
      throw std::invalid_argument(
          "DD phase reference ambiguity must be distinct");
    this->appendObservation({refKey}, reference);
    this->appendObservation({targetKey}, target);
    this->noiseModel_ = noise;
    scalar_ = true;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  void serializeClockBatch(Archive& ar, Derived& derived) {
    Base::serializeClockBatch(ar, derived);
    ar& boost::serialization::make_nvp("scalar", scalar_);
  }
#endif

 public:
  using NoiseModelFactor::unwhitenedError;

  ClockElimination clockElimination() const {
    return this->clockEliminationMode();
  }

  /// Append a satellite observation and its ambiguity key.
  void add(Key key, const Row& row) {
    if (this->keys_.empty())
      throw std::logic_error(
          "Use an epoch constructor to add DD phase observations");
    Row checked = row;
    this->prepare(checked, this->observations_.empty());
    SharedNoiseModel noise;
    if (this->doubleDifferenceMode()) {
      if (!this->observations_.empty()) {
        if (row.model.wavelength !=
            this->observations_.front().model.wavelength)
          throw std::invalid_argument("DD phase requires a common wavelength");
        if (key == this->keys_[1])
          throw std::invalid_argument(
              "DD phase reference ambiguity must be distinct");
      }
      if (scalar_) {
        double sigma;
        Robust robust;
        extractScalarNoiseModel(this->noiseModel_, sigma, robust);
        if (!(sigma > 0.0) || !std::isfinite(sigma))
          throw std::invalid_argument(
              "Cannot extend a constrained DD observation");
        noise =
            sharedReferenceNoise(0.0, Vector2(sigma, checked.sigma), robust);
        this->appendObservation({key}, checked);
        this->observations_[1].sigma = sigma;
        this->robust_ = std::move(robust);
        this->noiseModel_ = std::move(noise);
        scalar_ = false;
        return;
      }
    }
    noise = this->noiseWith(checked);
    this->appendObservation({key}, std::move(checked));
    this->noiseModel_ = std::move(noise);
  }

 private:
  Vector1 evaluateScalar(const State& state, const double& refCycles,
                         const double& targetCycles,
                         OptionalMatrixType Hstate = nullptr,
                         OptionalMatrixType Href = nullptr,
                         OptionalMatrixType Htarget = nullptr) const {
    if (!this->doubleDifferenceMode() || this->observations_.size() != 2)
      throw std::logic_error(
          "Typed DD phase evaluation requires two observations");
    return Vector1(this->evaluatePosition(
        state, Hstate, [&](const Point3& antenna, auto* H) {
          return scalarResidual()(antenna, refCycles, targetCycles, H, Href,
                                  Htarget);
        }));
  }

 public:
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use unwhitenedError(values, H) for batched evaluation.
  Vector1 evaluateError(const State& state, const double& refCycles,
                        const double& targetCycles,
                        OptionalMatrixType Hstate = nullptr,
                        OptionalMatrixType Href = nullptr,
                        OptionalMatrixType Htarget = nullptr) const {
    return evaluateScalar(state, refCycles, targetCycles, Hstate, Href,
                          Htarget);
  }
#endif

  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    if (scalar_) {
      if (!this->active(values)) return Vector::Zero(1);
      if (H) H->resize(3);
      return evaluateScalar(values.at<State>(this->keys_[0]),
                            values.at<double>(this->keys_[1]),
                            values.at<double>(this->keys_[2]),
                            H ? &(*H)[0] : nullptr, H ? &(*H)[1] : nullptr,
                            H ? &(*H)[2] : nullptr);
    }
    return this->batchUnwhitened(values, H);
  }

  double error(const Values& values) const override {
    return scalar_ ? this->template positionRowErrorWith<double, double>(
                         values, scalarResidual())
                   : Base::error(values);
  }

  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    return scalar_ ? this->template linearizePositionRowWith<double, double>(
                         values, scalarResidual())
                   : Base::linearize(values);
  }

  bool equals(const NonlinearFactor& expected, double tol) const override {
    const auto* other =
        dynamic_cast<const ClockEliminatingPhaseBatch*>(&expected);
    if (!other || scalar_ != other->scalar_) return false;
    if (!scalar_) return Base::equals(*other, tol);
    if constexpr (Arm) {
      if (!this->arm_.equals(other->arm_, tol)) return false;
    }
    const auto& ref = this->observations_[0];
    const auto& target = this->observations_[1];
    const auto& otherRef = other->observations_[0];
    const auto& otherTarget = other->observations_[1];
    return NoiseModelFactor::equals(*other, tol) &&
           sameModel(ref.model, otherRef.model, tol) &&
           sameModel(target.model, otherTarget.model, tol) &&
           traits<double>::Equals(ref.measured - target.measured,
                                  otherRef.measured - otherTarget.measured,
                                  tol);
  }
};

/// Adapt the common factor to GTSAM's fixed key signature.
template <class Model, bool Arm = false, class Output = Vector,
          class Policy = SingleObservation<Model>,
          class Signature = typename Model::Variables>
class TypedMeasurementFactor;

template <class Model, bool Arm, class Output, class Policy, class... Arguments>
class TypedMeasurementFactor<Model, Arm, Output, Policy,
                             std::tuple<Arguments...>>
    : public MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                               std::tuple<Arguments...>, Policy> {
  using State = PositionState<Arm>;
  using Base = MeasurementFactor<Model, Arm, std::tuple<State>,
                                 std::tuple<Arguments...>, Policy>;

  template <size_t... I>
  Vector unwhitenedImpl(std::index_sequence<I...>, const Values& values,
                        OptionalMatrixVecType H) const {
    if (!this->active(values)) return Vector::Zero(this->dim());
    if (H) {
      H->resize(1 + sizeof...(Arguments));
      return evaluateError(values.at<State>(this->keys_[0]),
                           values.at<Arguments>(this->keys_[I + 1])...,
                           &(*H)[0], &(*H)[I + 1]...);
    }
    return evaluateError(values.at<State>(this->keys_[0]),
                         values.at<Arguments>(this->keys_[I + 1])..., nullptr,
                         static_cast<Jacobian<Arguments>>(nullptr)...);
  }

 protected:
  using Base::add;
  using Base::Base;

 public:
  static constexpr size_t N = 1 + sizeof...(Arguments);
  using NoiseModelFactor::unwhitenedError;

  /// Return unwhitened rows using the public fixed key signature.
  Output evaluateError(const State& state, const Arguments&... arguments,
                       Matrix* Hstate,
                       Jacobian<Arguments>... Harguments) const {
    if constexpr (Policy::singleRow) {
      return Vector1(this->evaluatePosition(
          state, Hstate, [&](const Point3& antenna, auto* H) {
            return this->observation().residual(antenna, arguments..., H,
                                                Harguments...);
          }));
    } else {
      return this->evaluateRows(state, arguments..., Hstate, Harguments...);
    }
  }

  Output evaluateError(const State& state,
                       const Arguments&... arguments) const {
    return evaluateError(state, arguments..., nullptr,
                         static_cast<Jacobian<Arguments>>(nullptr)...);
  }

  template <size_t Count = sizeof...(Arguments),
            std::enable_if_t<Count == 0, int> = 0>
  Output evaluateError(const State& state, Matrix& Hstate) const {
    return evaluateError(state, &Hstate);
  }

  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    return unwhitenedImpl(std::index_sequence_for<Arguments...>{}, values, H);
  }
};

}  // namespace gtsam::gnss

namespace gtsam {
/// Alias for the shared Python and MATLAB enum.
using ClockElimination = gnss::ClockElimination;
}  // namespace gtsam
