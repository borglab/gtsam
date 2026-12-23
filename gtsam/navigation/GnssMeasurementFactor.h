/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssMeasurementFactor.h
 * Batched GNSS measurement factors with shared and per-observation keys.
 */
#pragma once

#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssEpoch.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/array.hpp>
#include <boost/serialization/vector.hpp>
#include <boost/serialization/version.hpp>
#endif

#include <algorithm>
#include <array>
#include <iostream>
#include <optional>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace gtsam::gnss {

/// Default traits and hooks for a MeasurementFactor policy.
///
/// Derived policies supply:
///   - clock(Clocks...) -> std::pair<SharedValue, std::array<double, N>>
///   - predict(model, antenna, shared, rowScalars, Hpos, HrowScalars)
/// Optional overrides: rowDependentSharedJacobian + sharedDerivatives,
/// prepare(Model&, const LeverArm&), and (if stateful) print()/equals().
template <class Model, size_t RowKeys = 0>
struct EpochPolicyBase {
  static constexpr size_t rowKeyCount = RowKeys;
  static constexpr bool rowDependentSharedJacobian = false;

  static void prepare(Model&, const LeverArm&) {}
};

/// Prepare the observation model and clock arguments shared by a batch.
template <class Model>
struct EpochPolicy;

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

  size_t totalCount() const {
    size_t total = 0;
    for (size_t c : counts_) total += c;
    return total;
  }

  bool operator==(const BatchKeySlots& other) const {
    return slots_ == other.slots_;
  }
};

template <>
class BatchKeySlots<0> {
 public:
  static constexpr size_t totalCount() { return 0; }
};

/// Optional per-observation linear bias term (scale * values[key]), such as
/// GLONASS FDMA inter-frequency bias (scale = channel) or ISB (scale = 1.0).
struct GTSAM_EXPORT LinearBias {
  Key key = 0;         ///< Scalar bias variable key.
  double scale = 1.0;  ///< Linear coefficient multiplying the bias variable.

  LinearBias() = default;
  explicit LinearBias(Key key, double scale = 1.0) : key(key), scale(scale) {}
};

/// Optional per-row linear bias terms (scale * biasKey), stored at the end of
/// keys_ right after shared and row keys. Empty when no row uses a bias.
class LinearBiasSlots {
  static constexpr size_t kNone = static_cast<size_t>(-1);
  struct Slot {
    size_t index = kNone;
    double scale = 0.0;
    explicit operator bool() const { return index != kNone; }
  };

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  struct Binding {
    size_t row = 0;
    Key key = 0;
    double scale = 0.0;
    template <class Archive>
    void serialize(Archive& ar, const unsigned int) {
      ar& BOOST_SERIALIZATION_NVP(row);
      ar& BOOST_SERIALIZATION_NVP(key);
      ar& BOOST_SERIALIZATION_NVP(scale);
    }
  };
#endif

  std::vector<Slot> rows_;
  size_t keyCount_ = 0;

  Slot registerKey(KeyVector& keys, size_t biasStart, Key biasKey,
                   double scale) {
    const auto begin = keys.begin() + biasStart;
    const auto it = std::find(begin, keys.end(), biasKey);
    if (it != keys.end())
      return Slot{static_cast<size_t>(std::distance(begin, it)), scale};
    keys.push_back(biasKey);
    return Slot{keyCount_++, scale};
  }

 public:
  void clear() {
    rows_.clear();
    keyCount_ = 0;
  }

  /// Validate bias scale and check that biasKey does not collide with
  /// non-bias keys in keys[0..biasStart).
  static void validate(const KeyVector& keys, size_t biasStart, Key biasKey,
                       double scale) {
    if (!std::isfinite(scale))
      throw std::invalid_argument("GNSS bias scale must be finite");
    if (std::find(keys.begin(), keys.begin() + biasStart, biasKey) !=
        keys.begin() + biasStart)
      throw std::invalid_argument("GNSS key used for different variables");
  }

  /// Append a row's optional bias (or a blank entry if biases are already in
  /// use). Call after row keys are appended.
  void append(KeyVector& keys, size_t biasStart, size_t existingRows,
              const std::optional<LinearBias>& bias) {
    if (bias) {
      rows_.resize(existingRows + 1);
      rows_.back() = registerKey(keys, biasStart, bias->key, bias->scale);
    } else if (!rows_.empty()) {
      rows_.push_back({});
    }
  }

  bool hasRow(size_t row) const { return row < rows_.size() && rows_[row]; }

  size_t column(size_t biasStart, size_t row) const {
    return biasStart + rows_[row].index;
  }

  double scale(size_t row) const { return rows_[row].scale; }

  bool equals(const LinearBiasSlots& other, double tol) const {
    if (keyCount_ != other.keyCount_ || rows_.size() != other.rows_.size())
      return false;
    for (size_t i = 0; i < rows_.size(); ++i) {
      if (rows_[i].index != other.rows_[i].index ||
          (rows_[i] &&
           !traits<double>::Equals(rows_[i].scale, other.rows_[i].scale, tol)))
        return false;
    }
    return true;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive>
  bool serializeBindings(Archive& ar, KeyVector& keys, size_t biasStart,
                         size_t rowCount, std::vector<Binding>& out) const {
    if constexpr (Archive::is_saving::value) {
      for (size_t i = 0; i < rows_.size(); ++i) {
        if (rows_[i])
          out.push_back({i, keys[biasStart + rows_[i].index], rows_[i].scale});
      }
    }
    ar& boost::serialization::make_nvp("biasBindings", out);
    return !out.empty();
  }

  void restore(KeyVector& keys, size_t biasStart, size_t rowCount,
               const std::vector<Binding>& bindings) {
    clear();
    if (bindings.empty()) return;
    rows_.resize(rowCount);
    for (const auto& entry : bindings) {
      if (entry.row >= rowCount || rows_[entry.row])
        throw std::invalid_argument("Invalid GNSS bias binding");
      validate(keys, biasStart, entry.key, entry.scale);
      rows_[entry.row] = registerKey(keys, biasStart, entry.key, entry.scale);
    }
  }

  using SerializedBindings = std::vector<Binding>;
#endif
};

/// Select how an epoch eliminates the common receiver clock.
enum class ClockElimination { DoubleDifference, Projection };

/// The first keys describe an ECEF position or velocity, or the body states
/// needed to compute them. Policy supplies any remaining shared and per-row
/// keys.
template <class Model, bool Arm = false,
          class States = std::conditional_t<
              Arm, typename EpochPolicy<Model>::ArmStates, std::tuple<Vector3>>,
          class Clocks = typename EpochPolicy<Model>::Clocks,
          class Policy = EpochPolicy<Model>>
class MeasurementFactor;

/// Expand the state and shared-scalar signatures into one typed evaluation.
template <class Model, bool Arm, class Policy, class... States, class... Clocks>
class MeasurementFactor<Model, Arm, std::tuple<States...>,
                        std::tuple<Clocks...>, Policy>
    : public NoiseModelFactor,
      protected ArmStorage<Arm>,
      private BatchKeySlots<Policy::rowKeyCount> {
 protected:
  using Base = NoiseModelFactor;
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
  using Slots = BatchKeySlots<rowKeyCount>;
  using RowKeys = std::array<Key, rowKeyCount>;
  using OptionalLinearBias = std::optional<LinearBias>;
  Epoch<Model> epoch_;
  Policy policy_;
  LinearBiasSlots biases_;

  MeasurementFactor() = default;

  MeasurementFactor(const std::array<Key, widths.size()>& keys,
                    const Robust& robust, const ArmStorage<Arm>& storage = {},
                    const Policy& policy = {})
      : ArmStorage<Arm>(storage), epoch_(robust), policy_(policy) {
    this->keys_.assign(keys.begin(), keys.end());
    for (size_t j = 0; j < keys.size(); ++j) {
      if (std::find(keys.begin(), keys.begin() + j, keys[j]) !=
          keys.begin() + j)
        throw std::invalid_argument("GNSS key used for different variables");
    }
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  MeasurementFactor(const SharedNoiseModel& model,
                    const std::array<Key, widths.size()>& sharedKeys,
                    const RowKeys& rowKeys, Model rowModel, double measured,
                    const ArmStorage<Arm>& storage = {},
                    const Policy& policy = {})
      : MeasurementFactor(sharedKeys, nullptr, storage, policy) {
    if (model && model->dim() != 1)
      throw std::invalid_argument("Expected a scalar GNSS noise model");
    double sigma = 1.0;
    const auto robust = std::dynamic_pointer_cast<noiseModel::Robust>(model);
    const auto inner = robust ? robust->noise() : model;
    if (const auto gaussian =
            std::dynamic_pointer_cast<noiseModel::Gaussian>(inner);
        gaussian && !gaussian->isConstrained()) {
      Robust extracted;
      extractScalarNoiseModel(model, sigma, extracted);
      epoch_.setRobust(std::move(extracted));
    }
    appendObservation(rowKeys, std::move(rowModel), measured, sigma);
    this->noiseModel_ = model;
  }
#endif

  size_t biasStart() const { return widths.size() + Slots::totalCount(); }

  Point3 antennaPosition(const PositionState<Arm>& state,
                         Matrix36* H = nullptr) const {
    if constexpr (Arm) {
      return this->arm_(state, H);
    } else {
      return state;
    }
  }

  RowKeys observationKeys(size_t row) const {
    RowKeys result{};
    if constexpr (rowKeyCount != 0) {
      for (size_t j = 0; j < rowKeyCount; ++j)
        result[j] = this->keys_[Slots::column(widths.size(), row, j)];
    }
    return result;
  }

  Vector3 antennaState(const States&... states) const {
    if constexpr (sizeof...(States) == 1) {
      return antennaPosition(states...);
    } else {
      return this->arm_(states...);
    }
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store prepared observations in the receiver frame.
  template <class Archive>
  void serializeObservations(Archive& ar, bool allowZeroFirst = false,
                             bool serializeLinearBiases = false) {
    epoch_.serialize(ar, allowZeroFirst);
    std::vector<RowKeys> bindings;
    if constexpr (rowKeyCount != 0) {
      if constexpr (Archive::is_saving::value) {
        bindings.resize(epoch_.size());
        for (size_t i = 0; i < epoch_.size(); ++i)
          bindings[i] = observationKeys(i);
      }
      ar& BOOST_SERIALIZATION_NVP(bindings);
    }
    LinearBiasSlots::SerializedBindings biasBindings;
    if (serializeLinearBiases)
      biases_.serializeBindings(ar, this->keys_, biasStart(), epoch_.size(),
                                biasBindings);
    if constexpr (Archive::is_loading::value) {
      biases_.clear();
      if constexpr (rowKeyCount != 0) static_cast<Slots&>(*this) = Slots{};
      if (rowKeyCount == 0 && biasBindings.empty()) return;
      const auto expectedKeys = this->keys_;
      if (expectedKeys.empty() && bindings.empty() && biasBindings.empty() &&
          epoch_.empty())
        return;
      if ((rowKeyCount != 0 && bindings.size() != epoch_.size()) ||
          expectedKeys.size() < widths.size())
        throw std::invalid_argument("Invalid GNSS batch bindings");
      this->keys_.resize(widths.size());
      if constexpr (rowKeyCount != 0) {
        for (const auto& rowKeys : bindings)
          Slots::append(this->keys_, widths.size(), rowKeys);
      }
      biases_.restore(this->keys_, biasStart(), epoch_.size(), biasBindings);
      if (expectedKeys != this->keys_)
        throw std::invalid_argument("Invalid GNSS batch key order");
    }
  }

  /// Serialize the concrete factor's noise-model base.
  template <class Archive, class Derived>
  static void serializeBase(Archive& ar, Derived& factor) {
    ar.template register_type<IndependentRobust>();
    ar& boost::serialization::make_nvp(
        "Base", boost::serialization::base_object<NoiseModelFactor>(factor));
  }

  template <class Archive, class Derived>
  void serializeBatch(Archive& ar, Derived& factor,
                      bool serializeLinearBiases = false) {
    serializeBase(ar, factor);
    serializeObservations(ar, false, serializeLinearBiases);
    if constexpr (Arm) ar& boost::serialization::make_nvp("arm_", this->arm_);
  }
#endif

  /// Append one observation and bind its satellite-specific graph keys.
  void appendObservation(const RowKeys& rowKeys, Model model, double measured,
                         double sigma, bool allowZero = false,
                         const OptionalLinearBias& bias = std::nullopt) {
    Epoch<Model>::checkedSigma(sigma, allowZero);
    if (bias) {
      LinearBiasSlots::validate(this->keys_, biasStart(), bias->key,
                                bias->scale);
      if constexpr (rowKeyCount != 0) {
        if (std::find(rowKeys.begin(), rowKeys.end(), bias->key) !=
            rowKeys.end())
          throw std::invalid_argument("GNSS key used for different variables");
      }
    }
    if constexpr (Arm) policy_.prepare(model, this->arm_);
    if constexpr (rowKeyCount != 0) {
      epoch_.reserveNext();
      Slots::append(this->keys_, widths.size(), rowKeys);
    }
    biases_.append(this->keys_, biasStart(), epoch_.size(), bias);
    epoch_.push(std::move(model), measured, sigma, allowZero);
  }

  /// Append an observation with independent per-row noise.
  void addIndependent(const RowKeys& keys, const Model& model, double measured,
                      double sigma = 1.0,
                      const OptionalLinearBias& bias = std::nullopt) {
    if (this->keys_.empty()) {
      throw std::logic_error("Use an epoch constructor to add observations");
    }
    Epoch<Model>::checkedSigma(sigma);
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
    if (epoch_.size() == 1) {
      double firstSigma;
      Robust robust;
      extractScalarNoiseModel(this->noiseModel_, firstSigma, robust);
      if (!(firstSigma > 0.0) || !std::isfinite(firstSigma))
        throw std::invalid_argument(
            "Cannot batch a constrained GNSS observation");
      SharedNoiseModel noise =
          independentNoise(Vector2(firstSigma, sigma), robust);
      appendObservation(keys, model, measured, sigma, false, bias);
      epoch_.setSigma(0, firstSigma);
      epoch_.setRobust(std::move(robust));
      this->noiseModel_ = std::move(noise);
      return;
    }
#endif
    SharedNoiseModel noise = epoch_.independentNoiseWith(sigma);
    appendObservation(keys, model, measured, sigma, false, bias);
    this->noiseModel_ = std::move(noise);
  }

  Vector batchUnwhitened(const Values& values, OptionalMatrixVecType H) const {
    if (epoch_.empty()) {
      if (H) H->clear();
      return Vector(0);
    }
    if (!H) {
      return withValues(
          values,
          [&](const States&... states, const Clocks&... clocks) {
            Vector errors(epoch_.size());
            const auto antenna = antennaState(states...);
            const auto clock = policy_.clock(clocks...);
            for (size_t i = 0; i < epoch_.size(); ++i)
              errors(i) = rowResidual(i, antenna, clock.first, nullptr, &values);
            return errors;
          },
          std::make_index_sequence<widths.size()>{});
    }
    auto matrix = assemble(values);
    H->resize(this->keys_.size());
    for (size_t j = 0; j < H->size(); ++j) H->at(j) = matrix(j);
    return -matrix(this->keys_.size()).col(0);
  }

  /// Whiten a raw augmented system using the factor's current noise model.
  GaussianFactor::shared_ptr linearizeWithNoise(
      const Values& values, VerticalBlockMatrix matrix) const {
    const auto* noise = this->noiseModel().get();
    if (noise && (noise->isConstrained() || noise->dim() != dim() ||
                  !whitenAugmented(*noise, matrix.full()))) {
      return this->NoiseModelFactor::linearize(values);
    }
    return std::make_shared<JacobianFactor>(this->keys_, std::move(matrix),
                                            nullptr);
  }

 public:
  using NoiseModelFactor::unwhitenedError;

  /// Append an observation to the same receiver epoch, with an optional linear
  /// bias term (bias.scale * values[bias.key]).
  template <size_t Count = rowKeyCount, std::enable_if_t<Count == 0, int> = 0>
  void add(const Model& model, double measured, double sigma = 1.0,
           const std::optional<LinearBias>& bias = std::nullopt) {
    addIndependent({}, model, measured, sigma, bias);
  }

  /// Return the number of observations.
  size_t dim() const override { return epoch_.size(); }

  /// Read-only access to the epoch's stored models, measurements and sigmas.
  const Epoch<Model>& epoch() const { return epoch_; }

  /// Return the optional estimator applied independently to each row.
  const Robust& robust() const {
    if (const auto& noise = this->noiseModel()) {
      if (const auto* robust =
              dynamic_cast<const noiseModel::Robust*>(noise.get()))
        return robust->robust();
      static const Robust none;
      return none;
    }
    return epoch_.robust();
  }

  /// Print the keys, measurement data and receiver configuration.
  void print(
      const std::string& s = "",
      const KeyFormatter& formatter = DefaultKeyFormatter) const override {
    Base::print(s, formatter);
    if constexpr (!std::is_empty_v<Policy>) policy_.print();
    if constexpr (Arm) this->arm_.print();
    epoch_.print();
  }

  /// Compare the keys, receiver, model and independent observations.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other = dynamic_cast<const MeasurementFactor*>(&expected);
    if (!other || !Base::equals(*other, tol)) return false;
    if constexpr (!std::is_empty_v<Policy>) {
      if (!policy_.equals(other->policy_, tol)) return false;
    }
    if constexpr (Arm) {
      if (!this->arm_.equals(other->arm_, tol)) return false;
    }
    if constexpr (rowKeyCount != 0) {
      if (!(static_cast<const Slots&>(*this) ==
            static_cast<const Slots&>(*other)))
        return false;
    }
    if (!biases_.equals(other->biases_, tol)) return false;
    return epoch_.equals(other->epoch_, tol);
  }

  /// Return unwhitened rows and one Jacobian block per distinct key.
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    return batchUnwhitened(values, H);
  }

  /// Evaluate cost with the weighting appropriate to the row layout.
  double error(const Values& values) const override {
    if (!dim()) return 0.0;
    return this->NoiseModelFactor::error(values);
  }

  /// Assemble and weight the augmented Jacobian.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (epoch_.empty()) return std::make_shared<JacobianFactor>();
    if (!this->active(values)) return nullptr;
    return linearizeWithNoise(values, assemble(values));
  }

 protected:
  VerticalBlockMatrix allocateAugmented(Eigen::Index n) const {
    if (this->keys_.size() == widths.size()) {
      return VerticalBlockMatrix(widths, n, true);
    } else {
#if EIGEN_VERSION_AT_LEAST(3, 4, 0)
      const auto blockWidths = Eigen::VectorXi::NullaryExpr(
          this->keys_.size(), [](Eigen::Index j) {
            return j < static_cast<Eigen::Index>(widths.size()) ? widths[j] : 1;
          });
#else
      std::vector<int> blockWidths(this->keys_.size(), 1);
      std::copy(widths.begin(), widths.end(), blockWidths.begin());
#endif
      VerticalBlockMatrix result(blockWidths, n, true);
      result.matrix().setZero();
      return result;
    }
  }

  static size_t columnOffset(size_t keyIndex) {
    return keyIndex < widths.size()
               ? columnOffsets[keyIndex]
               : columnOffsets.back() + keyIndex - widths.size();
  }

  template <class RowMatrix>
  static void writeBlock(Matrix& matrix, Eigen::Index i, size_t j,
                         const RowMatrix& row) {
    constexpr int width = std::decay_t<RowMatrix>::ColsAtCompileTime;
    const size_t column = columnOffset(j);
    if constexpr (width == 1) {
      matrix(i, column) = row(0, 0);
    } else {
      matrix.template block<1, width>(i, column) = row;
    }
  }

  VerticalBlockMatrix assemble(const Values& values) const {
    const auto n = static_cast<Eigen::Index>(epoch_.size());
    auto Ab = allocateAugmented(n);
    if (!n) return Ab;
    Matrix& matrix = Ab.matrix();
    auto b = matrix.col(matrix.cols() - 1);
    withValues(
        values,
        [&](const States&... states, const Clocks&... clocks) {
          Vector3 antenna;
          Matrix36 Dpose;
          Matrix3 Drot;
          if constexpr (Arm && sizeof...(States) == 1) {
            antenna = antennaPosition(states..., &Dpose);
          } else if constexpr (Arm) {
            antenna = this->arm_(states..., &Drot);
          } else {
            antenna = (states, ...);
          }
          const auto clock = policy_.clock(clocks...);
          for (Eigen::Index i = 0; i < n; ++i) {
            Matrix13 gradient;
            std::array<Matrix1, rowKeyCount> derivatives;
            b(i, 0) = -rowResidual(i, antenna, clock.first, &gradient, &values,
                                   &derivatives);
            if constexpr (Arm && sizeof...(States) == 1) {
              writeBlock(matrix, i, 0, gradient * Dpose);
            } else if constexpr (Arm) {
              Matrix16 Hpose;
              Hpose.head<3>() = gradient * Drot;
              Hpose.tail<3>().setZero();
              writeBlock(matrix, i, 0, Hpose);
              writeBlock(matrix, i, 1, gradient);
            } else {
              writeBlock(matrix, i, 0, gradient);
            }
            size_t j = sizeof...(States);
            auto coefficients = clock.second;
            if constexpr (Policy::rowDependentSharedJacobian) {
              policy_.sharedDerivatives(epoch_.model(i), coefficients);
            }
            for (double coefficient : coefficients) {
              writeBlock(matrix, i, j++, Matrix1::Constant(coefficient));
            }
            if constexpr (rowKeyCount != 0) {
              for (size_t role = 0; role < rowKeyCount; ++role) {
                writeBlock(matrix, i, Slots::column(widths.size(), i, role),
                           derivatives[role]);
              }
            }
            if (biases_.hasRow(i)) {
              writeBlock(matrix, i, biases_.column(biasStart(), i),
                         Matrix1::Constant(biases_.scale(i)));
            }
          }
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
      size_t index, const Vector3& antenna, Clock clock, Matrix13* H,
      const Values* values = nullptr,
      std::array<Matrix1, rowKeyCount>* derivatives = nullptr) const {
    std::array<double, rowKeyCount> scalars;
    if constexpr (rowKeyCount != 0) {
      for (size_t j = 0; j < rowKeyCount; ++j)
        scalars[j] = values->at<double>(
            this->keys_[Slots::column(widths.size(), index, j)]);
    }
    double residual =
        policy_.predict(epoch_.model(index), antenna, clock, scalars, H,
                        derivatives) -
        epoch_.measured(index);
    if (biases_.hasRow(index)) {
      residual +=
          biases_.scale(index) *
          values->at<double>(this->keys_[biases_.column(biasStart(), index)]);
    }
    return residual;
  }
};

/// Policy for range and phase models with an explicit or eliminated clock.
template <class Model, size_t KeyCount, bool ModelTakesClock>
struct RangePolicy : EpochPolicyBase<Model, KeyCount> {
  static auto clock(double bias) {
    return std::make_pair(bias, std::array{C_LIGHT});
  }

  static auto clock() { return std::make_pair(0.0, std::array<double, 0>{}); }

  static double predict(const Model& model, const Point3& antenna, double clock,
                        const std::array<double, KeyCount>& scalars,
                        Matrix13* H,
                        std::array<Matrix1, KeyCount>* derivatives) {
    return predict(model, antenna, clock, scalars, H, derivatives,
                   std::make_index_sequence<KeyCount>{});
  }

 private:
  template <size_t... I>
  static double predict(const Model& model, const Point3& antenna, double clock,
                        const std::array<double, KeyCount>& scalars,
                        Matrix13* H, std::array<Matrix1, KeyCount>* derivatives,
                        std::index_sequence<I...>) {
    if constexpr (ModelTakesClock) {
      return model(antenna, clock, scalars[I]..., H, nullptr,
                   (derivatives ? &(*derivatives)[I] : nullptr)...);
    } else {
      return model(antenna, scalars[I]..., H,
                   (derivatives ? &(*derivatives)[I] : nullptr)...) +
             C_LIGHT * clock;
    }
  }
};

/// An epoch that eliminates the receiver clock before applying its noise model.
template <class Model, bool Arm, size_t KeyCount,
          class Policy = RangePolicy<Model, KeyCount, false>>
class ClockEliminatingMeasurementFactor
    : public MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                               std::tuple<>, Policy> {
  using Base = MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                                 std::tuple<>, Policy>;

 protected:
  using typename Base::Robust;
  using typename Base::RowKeys;

 private:
  ClockElimination mode_ = ClockElimination::DoubleDifference;

  template <class Derived>
  void projectRows(Eigen::MatrixBase<Derived>& rows) const {
    const Eigen::Map<const Vector> sigmas(
        this->epoch_.sigmas().data(),
        static_cast<Eigen::Index>(this->epoch_.size()));
    const Vector weights = sigmas.cwiseInverse();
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

  ClockEliminatingMeasurementFactor(Key key, ClockElimination mode,
                                    const Robust& robust,
                                    const ArmStorage<Arm>& arm = {})
      : Base({key}, robust, arm), mode_(mode) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  ClockEliminatingMeasurementFactor(const SharedNoiseModel& noise, Key key,
                                    const RowKeys& refKeys,
                                    const Model& refModel, double refMeasured,
                                    const RowKeys& targetKeys,
                                    const Model& targetModel,
                                    double targetMeasured,
                                    const ArmStorage<Arm>& arm = {})
      : ClockEliminatingMeasurementFactor(
            key, ClockElimination::DoubleDifference, nullptr, arm) {
    if (noise && noise->dim() != 1)
      throw std::invalid_argument("Expected a scalar DD noise model");
    Base::appendObservation(refKeys, refModel, refMeasured, 0.0, true);
    Base::appendObservation(targetKeys, targetModel, targetMeasured, 1.0,
                            false);
    this->noiseModel_ = noise;
  }
#endif

  bool doubleDifferenceMode() const {
    return mode_ == ClockElimination::DoubleDifference;
  }

  /// Append one observation and update the clock-eliminated noise model.
  void addClockEliminated(
      const RowKeys& keys, const Model& model, double measured,
      double sigma = 1.0,
      const typename Base::OptionalLinearBias& bias = std::nullopt) {
    if (this->keys_.empty())
      throw std::logic_error("Use an epoch constructor to add observations");
    const bool allowZero = this->epoch_.empty() && doubleDifferenceMode();
    Epoch<Model>::checkedSigma(sigma, allowZero);
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
    if (doubleDifferenceMode() && this->epoch_.size() == 2 &&
        this->epoch_.sigma(0) == 0.0) {
      double targetSigma;
      Robust robust;
      extractScalarNoiseModel(this->noiseModel_, targetSigma, robust);
      if (!(targetSigma > 0.0) || !std::isfinite(targetSigma))
        throw std::invalid_argument(
            "Cannot extend a constrained DD observation");
      SharedNoiseModel noise =
          sharedReferenceNoise(0.0, Vector2(targetSigma, sigma), robust);
      Base::appendObservation(keys, model, measured, sigma, allowZero, bias);
      this->epoch_.setSigma(1, targetSigma);
      this->epoch_.setRobust(std::move(robust));
      this->noiseModel_ = std::move(noise);
      return;
    }
#endif
    SharedNoiseModel noise =
        this->epoch_.clockEliminatedNoiseWith(sigma, doubleDifferenceMode());
    Base::appendObservation(keys, model, measured, sigma, allowZero, bias);
    this->noiseModel_ = std::move(noise);
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  void serializeClockBatch(Archive& ar, Derived& derived,
                           bool serializeLinearBiases = false) {
    ar.template register_type<SharedReferenceGaussian>();
    Base::serializeBase(ar, derived);
    ar& boost::serialization::make_nvp("mode", mode_);
    this->serializeObservations(ar, doubleDifferenceMode(),
                                serializeLinearBiases);
    if constexpr (Arm) ar& boost::serialization::make_nvp("arm_", this->arm_);
  }
#endif

 public:
  using NoiseModelFactor::unwhitenedError;

  /// Return the receiver-clock elimination mode for this epoch.
  ClockElimination clockElimination() const { return mode_; }

  size_t dim() const override {
    const size_t n = this->epoch_.size();
    return doubleDifferenceMode() && n ? n - 1 : n;
  }

  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    if (!dim()) {
      if (H) {
        if (this->epoch_.empty()) {
          H->clear();
        } else {
          H->resize(this->keys_.size());
          for (size_t j = 0; j < this->keys_.size(); ++j) {
            H->at(j) =
                Matrix::Zero(0, j < Base::widths.size() ? Base::widths[j] : 1);
          }
        }
      }
      return Vector(0);
    }
    Vector errors = Base::batchUnwhitened(values, H);
    if (H)
      for (auto& jacobian : *H) eliminateJacobian(jacobian);
    return eliminateErrors(std::move(errors));
  }

  double error(const Values& values) const override {
    if (!dim()) return 0.0;
    return this->NoiseModelFactor::error(values);
  }

  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (!dim()) return std::make_shared<JacobianFactor>();
    if (!this->active(values)) return nullptr;
    auto augmented = this->assemble(values);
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

template <class Model, bool Arm, size_t KeyCount>
using DifferentialMeasurementBatch = MeasurementFactor<
    Model, Arm, std::tuple<PositionState<Arm>>, std::tuple<double>,
    RangePolicy<Model, KeyCount, false>>;

/// Bind a satellite correction before any ordinary observation-specific keys.
template <class Model, size_t ExtraKeys =
                           std::is_same_v<Model, CarrierPhase> ? 1 : 0>
struct CorrectionPolicy : EpochPolicyBase<Model, 1 + ExtraKeys> {
  static constexpr size_t rowKeyCount = 1 + ExtraKeys;

  static auto clock(double bias) {
    return std::make_pair(bias, std::array{C_LIGHT});
  }

  static auto clock() { return std::make_pair(0.0, std::array<double, 0>{}); }

  static double predict(const Model& model, const Point3& antenna, double clock,
                        const std::array<double, rowKeyCount>& scalars,
                        Matrix13* H,
                        std::array<Matrix1, rowKeyCount>* derivatives) {
    if (derivatives) (*derivatives)[0](0, 0) = -1.0;
    return evaluate(model, antenna, clock, scalars, H, derivatives,
                    std::make_index_sequence<ExtraKeys>{}) -
           scalars[0];
  }

 private:
  template <size_t... I>
  static double evaluate(const Model& model, const Point3& antenna,
                         double clock,
                         const std::array<double, rowKeyCount>& scalars,
                         Matrix13* H,
                         std::array<Matrix1, rowKeyCount>* derivatives,
                         std::index_sequence<I...>) {
    return model(antenna, clock, scalars[I + 1]..., H, nullptr,
                 (derivatives ? &(*derivatives)[I + 1] : nullptr)...);
  }
};

/// Satellite-corrected batch with an internally eliminated receiver clock.
template <class Model, bool Arm>
using SatelliteDifferenceBatch = ClockEliminatingMeasurementFactor<
    Model, Arm, CorrectionPolicy<Model>::rowKeyCount, CorrectionPolicy<Model>>;

/// PPP batches share the clock and zenith wet delay across satellites.
template <class Model>
struct PppPolicy
    : EpochPolicyBase<Model,
                      std::is_same_v<Model, AtmosphericCarrierPhase> ? 2 : 1> {
  static constexpr bool phase = std::is_same_v<Model, AtmosphericCarrierPhase>;
  static constexpr size_t rowKeyCount = phase ? 2 : 1;
  static constexpr bool rowDependentSharedJacobian = true;

  static auto clock(double bias, double wet) {
    return std::make_pair(std::array{bias, wet}, std::array{C_LIGHT, 0.0});
  }

  static void sharedDerivatives(const Model& model,
                                std::array<double, 2>& coefficients) {
    coefficients[1] = model.tropoMapping;
  }

  static double predict(const Model& model, const Point3& position,
                        const std::array<double, 2>& shared,
                        const std::array<double, rowKeyCount>& arguments,
                        Matrix13* H,
                        std::array<Matrix1, rowKeyCount>* derivatives) {
    Matrix1* Hiono = derivatives ? &(*derivatives)[0] : nullptr;
    if constexpr (phase) {
      return model(position, shared[0], shared[1], arguments[0], arguments[1],
                   H, nullptr, nullptr, Hiono,
                   derivatives ? &(*derivatives)[1] : nullptr);
    } else {
      return model(position, shared[0], shared[1], arguments[0], H, nullptr,
                   nullptr, Hiono);
    }
  }
};

template <class Model, bool Arm>
using CorrectedMeasurementBatch =
    MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                      std::tuple<double>, CorrectionPolicy<Model>>;

template <bool Arm>
using CarrierPhaseBatch =
    MeasurementFactor<CarrierPhase, Arm, std::tuple<PositionState<Arm>>,
                      std::tuple<double>, RangePolicy<CarrierPhase, 1, true>>;

template <class Model, bool Arm>
using PppBatch =
    MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                      std::tuple<double, double>, PppPolicy<Model>>;

}  // namespace gtsam::gnss

namespace gtsam {
/// Alias for the shared Python and MATLAB enum.
using ClockElimination = gnss::ClockElimination;
}  // namespace gtsam
