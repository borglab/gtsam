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
#include <boost/serialization/version.hpp>
#endif

#include <algorithm>
#include <array>
#include <iostream>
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

  bool operator==(const BatchKeySlots& other) const {
    return slots_ == other.slots_;
  }
};

template <>
class BatchKeySlots<0> {};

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
  Epoch<Model> epoch_;
  Policy policy_;

  MeasurementFactor() = default;

  MeasurementFactor(const std::array<Key, widths.size()>& keys,
                    const Robust& robust, const ArmStorage<Arm>& storage = {},
                    const Policy& policy = {})
      : ArmStorage<Arm>(storage), epoch_(robust), policy_(policy) {
    this->keys_.assign(keys.begin(), keys.end());
    // Row slots insert their scalar keys before the optional trailing offset.
    if constexpr (Arm) {
      if (const auto key = this->arm_.offsetKey) {
        if (std::find(keys.begin(), keys.end(), *key) != keys.end())
          throw std::invalid_argument("GNSS offset key already in use");
        this->keys_.push_back(*key);
      }
    }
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

  RowKeys observationKeys(size_t row) const {
    RowKeys result{};
    if constexpr (rowKeyCount != 0) {
      for (size_t j = 0; j < rowKeyCount; ++j)
        result[j] = this->keys_[Slots::column(widths.size(), row, j)];
    }
    return result;
  }

  bool estimatesOffset() const {
    if constexpr (Arm) return this->arm_.offsetKey.has_value();
    return false;
  }

  // Evaluate the shared geometry once per epoch, including after rekeying.
  Vector3 antennaState(const Values& values, Matrix36* Dpose, Matrix3* Drot,
                       Matrix3* Doffset, const States&... states) const {
    if constexpr (!Arm) {
      return (states, ...);
    } else {
      auto evaluate = [&](const LeverArm& arm) -> Vector3 {
        if constexpr (sizeof...(States) == 1)
          return arm(states..., Dpose);
        else
          return arm(states..., Drot);
      };
      if (!estimatesOffset()) return evaluate(this->arm_);
      const auto& omega = this->arm_.angularVelocity;
      const LeverArm current(values.at<Point3>(this->keys_.back()), omega,
                             this->arm_.ecef_T_nav);
      const Vector3 result = evaluate(current);
      if (Doffset) {
        if constexpr (sizeof...(States) == 1)
          *Doffset = Dpose->rightCols<3>();
        else
          *Doffset = std::get<0>(std::tie(states...)).rotation().matrix() *
                     skewSymmetric(omega);
      }
      return result;
    }
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store prepared observations in the receiver frame.
  template <class Archive>
  void serializeObservations(Archive& ar, bool allowZeroFirst = false) {
    epoch_.serialize(ar, allowZeroFirst);
    if constexpr (rowKeyCount != 0) {
      std::vector<RowKeys> bindings;
      if constexpr (Archive::is_saving::value) {
        bindings.resize(epoch_.size());
        for (size_t i = 0; i < epoch_.size(); ++i)
          bindings[i] = observationKeys(i);
      }
      ar& BOOST_SERIALIZATION_NVP(bindings);
      if constexpr (Archive::is_loading::value) {
        const auto keys = this->keys_;
        static_cast<Slots&>(*this) = Slots{};
        if (keys.empty() && bindings.empty() && epoch_.empty()) return;
        if (bindings.size() != epoch_.size() || keys.size() < widths.size())
          throw std::invalid_argument("Invalid GNSS batch bindings");
        this->keys_.resize(widths.size());
        for (const auto& rowKeys : bindings)
          Slots::append(this->keys_, widths.size(), rowKeys);
        if constexpr (Arm) {
          if (this->keys_.size() + 1 == keys.size())
            this->keys_.push_back(keys.back());
        }
        if (keys != this->keys_)
          throw std::invalid_argument("Invalid GNSS batch key order");
      }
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
  void serializeBatch(Archive& ar, Derived& factor) {
    serializeBase(ar, factor);
    serializeObservations(ar);
    if constexpr (Arm) ar& boost::serialization::make_nvp("arm_", this->arm_);
  }
#endif

  /// Append one observation and bind its satellite-specific graph keys.
  void appendObservation(const RowKeys& rowKeys, Model model, double measured,
                         double sigma, bool allowZero = false) {
    Epoch<Model>::checkedSigma(sigma, allowZero);
    if constexpr (Arm) policy_.prepare(model, this->arm_);
    if constexpr (rowKeyCount != 0) {
      epoch_.reserveNext();
      Slots::append(this->keys_, widths.size(), rowKeys);
    }
    epoch_.push(std::move(model), measured, sigma, allowZero);
  }

  /// Append an observation with independent per-row noise.
  void addIndependent(const RowKeys& keys, const Model& model, double measured,
                      double sigma = 1.0) {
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
      appendObservation(keys, model, measured, sigma);
      epoch_.setSigma(0, firstSigma);
      epoch_.setRobust(std::move(robust));
      this->noiseModel_ = std::move(noise);
      return;
    }
#endif
    SharedNoiseModel noise = epoch_.independentNoiseWith(sigma);
    appendObservation(keys, model, measured, sigma);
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
            const auto antenna =
                antennaState(values, nullptr, nullptr, nullptr, states...);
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

  /// Append an observation to the same receiver epoch.
  template <size_t Count = rowKeyCount, std::enable_if_t<Count == 0, int> = 0>
  void add(const Model& model, double measured, double sigma = 1.0) {
    addIndependent({}, model, measured, sigma);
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
  int blockWidth(size_t index) const {
    if (index < widths.size()) return widths[index];
    return estimatesOffset() && index + 1 == this->size() ? 3 : 1;
  }

  VerticalBlockMatrix allocateAugmented(Eigen::Index n) const {
    if constexpr (rowKeyCount == 0) {
      if (!estimatesOffset()) return VerticalBlockMatrix(widths, n, true);
    }
#if EIGEN_VERSION_AT_LEAST(3, 4, 0)
    const auto blockWidths = Eigen::VectorXi::NullaryExpr(
        this->size(), [this](Eigen::Index j) { return blockWidth(j); });
#else
    std::vector<int> blockWidths(this->size());
    for (size_t j = 0; j < this->size(); ++j) blockWidths[j] = blockWidth(j);
#endif
    VerticalBlockMatrix result(blockWidths, n, true);
    if constexpr (rowKeyCount != 0) result.matrix().setZero();
    return result;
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
          Matrix36 Dpose;
          Matrix3 Drot, Doffset;
          const auto antenna =
              antennaState(values, &Dpose, &Drot, &Doffset, states...);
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
            if (estimatesOffset())
              writeBlock(matrix, i, this->size() - 1, gradient * Doffset);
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
    return policy_.predict(epoch_.model(index), antenna, clock, scalars, H,
                           derivatives) -
           epoch_.measured(index);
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
          class Policy = RangePolicy<Model, KeyCount, false>,
          class States = std::tuple<PositionState<Arm>>>
class ClockEliminatingMeasurementFactor
    : public MeasurementFactor<Model, Arm, States, std::tuple<>, Policy> {
  using Base = MeasurementFactor<Model, Arm, States, std::tuple<>, Policy>;

 protected:
  using typename Base::Robust;
  using typename Base::RowKeys;

 private:
  ClockElimination mode_ = ClockElimination::DoubleDifference;

  /// Whiten every observation, then optionally project out the clock.
  template <class Derived>
  void projectRows(Eigen::MatrixBase<Derived>& rows,
                   bool removeClock = true) const {
    const Eigen::Map<const Vector> sigmas(
        this->epoch_.sigmas().data(),
        static_cast<Eigen::Index>(this->epoch_.size()));
    const Vector weights = sigmas.cwiseInverse();
    rows.array().colwise() *= weights.array();
    if (removeClock) projectClock(rows, weights);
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

  ClockEliminatingMeasurementFactor(
      const std::array<Key, std::tuple_size_v<States>>& keys,
      ClockElimination mode, const Robust& robust,
      const ArmStorage<Arm>& arm = {})
      : Base(keys, robust, arm), mode_(mode) {}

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
  void addClockEliminated(const RowKeys& keys, const Model& model,
                          double measured, double sigma = 1.0) {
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
      Base::appendObservation(keys, model, measured, sigma, allowZero);
      this->epoch_.setSigma(1, targetSigma);
      this->epoch_.setRobust(std::move(robust));
      this->noiseModel_ = std::move(noise);
      return;
    }
#endif
    SharedNoiseModel noise =
        this->epoch_.clockEliminatedNoiseWith(sigma, doubleDifferenceMode());
    Base::appendObservation(keys, model, measured, sigma, allowZero);
    this->noiseModel_ = std::move(noise);
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  void serializeClockBatch(Archive& ar, Derived& derived) {
    ar.template register_type<SharedReferenceGaussian>();
    ar.template register_type<SharedClockRobust>();
    Base::serializeBase(ar, derived);
    ar& boost::serialization::make_nvp("mode", mode_);
    this->serializeObservations(ar, doubleDifferenceMode());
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
            H->at(j) = Matrix::Zero(0, this->blockWidth(j));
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
      // SharedClockRobust removes the clock itself, after weighting. Removing
      // it before as well would spread a rejected observation over all rows.
      const auto* noise = this->noiseModel().get();
      projectRows(augmented.matrix(),
                  !dynamic_cast<const SharedClockRobust*>(noise));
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
