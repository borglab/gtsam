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

#include <gtsam/base/std_optional_serialization.h>
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/GnssEpoch.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/array.hpp>
#include <boost/serialization/version.hpp>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <optional>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace gtsam::gnss {

/// Stands for an optional observation key that add() left out.
inline constexpr Key omittedKey = std::numeric_limits<Key>::max();

/// Default traits and hooks for a MeasurementFactor policy.
///
/// Each policy predicts a row from the antenna state, the shared scalars and
/// the variables of the observation. sharedValues() returns the shared input
/// and its derivative coefficients. Doppler and PPP supply their own shared
/// inputs. PPP also updates the wet delay derivative for each satellite through
/// sharedDerivatives().
template <class Model, size_t RowKeys = 0>
struct EpochPolicyBase {
  static constexpr size_t rowKeyCount = RowKeys;
  static constexpr bool rowDependentSharedJacobian = false;

  /// Length of the ECEF antenna state. Six holds position, then velocity.
  static constexpr int antennaDimension = 3;

  /// Number of trailing observation keys that add() may leave out. The variable
  /// of such a key is zero.
  static constexpr size_t optionalKeyCount = 0;

  /// Variables of one observation in key order, and their derivatives. A policy
  /// with a vector among them replaces both types with a tuple.
  using RowValues = std::array<double, RowKeys>;
  using RowDerivatives = std::array<Matrix1, RowKeys>;

  /// Label for custom policies without named observation keys.
  static constexpr const char* rowKeyName(size_t) { return "key"; }

  /// Most models allow observations to reuse a key in the same role.
  static void checkKeys(const std::array<Key, RowKeys>&,
                        const std::array<Key, RowKeys>&) {}

  /// No shared scalars remain when the receiver clock is eliminated.
  static auto sharedValues() {
    return std::make_pair(0.0, std::array<double, 0>{});
  }

  /// Range and phase observations share the explicit receiver clock bias.
  static auto sharedValues(double bias) {
    return std::make_pair(bias, std::array{C_LIGHT});
  }
};

/// Bind the shared scalar arguments for a batch.
template <class Model>
struct EpochPolicy;

/// Each role has its own range in the factor's keys, in model argument order.
/// Row slots are relative to that range so adding a correction never shifts
/// an existing observation's ambiguity slot. The last OptionalCount roles
/// accept omittedKey, which takes no slot.
template <size_t Count, size_t OptionalCount = 0>
class BatchKeySlots {
  static constexpr size_t omittedSlot = std::numeric_limits<size_t>::max();

  std::vector<std::array<size_t, Count>> slots_;
  std::array<size_t, Count> counts_{};

  static constexpr bool isOptional(size_t role) {
    return role + OptionalCount >= Count;
  }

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
      if (isOptional(role) && key == omittedKey) {
        slots[role] = omittedSlot;
        continue;
      }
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

  /// Whether an observation has a key in this role.
  bool has(size_t row, size_t role) const {
    return !isOptional(role) || slots_[row][role] != omittedSlot;
  }

  size_t column(size_t shared, size_t row, size_t role) const {
    return offset(shared, role) + slots_[row][role];
  }

  /// Role of a key, given its position after the shared keys.
  size_t role(size_t index) const {
    size_t result = 0;
    while (index >= counts_[result]) index -= counts_[result++];
    return result;
  }

  bool operator==(const BatchKeySlots& other) const {
    return slots_ == other.slots_;
  }
};

template <>
class BatchKeySlots<0, 0> {};

/// Dimensions of the types in a tuple or an array.
template <class Variables, size_t... I>
constexpr std::array<int, sizeof...(I)> dimensions(std::index_sequence<I...>) {
  return {traits<std::tuple_element_t<I, Variables>>::dimension...};
}

/// Keep one independent residual for each satellite in an epoch.
struct IndependentRows {
  static constexpr bool allowZeroFirst = false;

  /// Each observation contributes one row.
  size_t dim(size_t n) const { return n; }

  /// Construct the independent noise model before appending a measurement.
  template <class Model>
  SharedNoiseModel noiseWith(const Epoch<Model>& epoch, double sigma) const {
    return epoch.independentNoiseWith(sigma);
  }

  /// Independent residuals and linear systems already have the required rows.
  template <class System>
  void reduce(System&) const {}
};

/// Subtract each target from the first satellite before whitening.
struct ReferenceDifferences {
  static constexpr bool allowZeroFirst = true;

  /// Each target contributes one difference against the reference.
  size_t dim(size_t n) const { return n ? n - 1 : 0; }

  /// Include the shared reference covariance when extending the epoch.
  template <class Model>
  SharedNoiseModel noiseWith(const Epoch<Model>& epoch, double sigma) const {
    return epoch.clockEliminatedNoiseWith(sigma);
  }

  /// Replace raw errors with reference-minus-target errors.
  void reduce(Vector& errors) const {
    if (!errors.size()) return;
    errors =
        (errors[0] - errors.tail(errors.size() - 1).array()).matrix().eval();
  }

  /// Difference all Jacobian blocks and the right-hand side together.
  void reduce(VerticalBlockMatrix& system) const {
    auto& matrix = system.matrix();
    if (!matrix.rows()) return;
    auto targets = matrix.bottomRows(matrix.rows() - 1);
    targets.rowwise() -= matrix.row(0);
    targets *= -1.0;
    system.rowStart() = 1;
  }
};

/// The first keys describe a receiver position or velocity, or the body states
/// needed to compute them. Policy supplies any remaining shared and per-row
/// keys.
template <class Model, class States, class SharedScalars, class Policy,
          class Rows = IndependentRows>
class MeasurementFactor;

/**
 * Build a batch with the constructor and a sequence of add() calls. Finish
 * construction before sharing, evaluating or inserting the factor in a graph.
 * Use only const operations thereafter. Graph insertion does not enforce this
 * convention. Clones always reject add(), including reweighted clones.
 */
template <class Model, class Policy, class Rows, class... States,
          class... SharedScalars>
class MeasurementFactor<Model, std::tuple<States...>,
                        std::tuple<SharedScalars...>, Policy, Rows>
    : public NoiseModelFactor,
      private BatchKeySlots<Policy::rowKeyCount, Policy::optionalKeyCount> {
 protected:
  using Base = NoiseModelFactor;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;
  using Variables = std::tuple<States..., SharedScalars...>;
  inline static constexpr std::array<int, sizeof...(States) +
                                              sizeof...(SharedScalars)>
      widths{traits<States>::dimension..., traits<SharedScalars>::dimension...};
  inline static constexpr auto columnOffsets = [] {
    std::array<int, widths.size() + 1> offsets{};
    for (size_t j = 0; j < widths.size(); ++j) {
      offsets[j + 1] = offsets[j] + widths[j];
    }
    return offsets;
  }();

  static constexpr size_t rowKeyCount = Policy::rowKeyCount;
  static constexpr size_t optionalKeyCount = Policy::optionalKeyCount;
  using Slots = BatchKeySlots<rowKeyCount, optionalKeyCount>;
  using RowKeys = std::array<Key, rowKeyCount>;
  using RowIndices = std::make_index_sequence<rowKeyCount>;
  using RowValues = typename Policy::RowValues;
  using RowDerivatives = typename Policy::RowDerivatives;
  std::optional<Pose3> ecef_T_nav_;
  Epoch<Model> epoch_;
  Policy policy_;
  inline static constexpr Rows rows_{};
  bool addDisabled_ = false;

  /// Return a completed copy for clone(), including rekeying and reweighting.
  template <class Derived>
  static NonlinearFactor::shared_ptr cloneBatch(const Derived& batch) {
    auto copy = std::make_shared<Derived>(batch);
    copy->addDisabled_ = true;
    return copy;
  }

  using SharedKeys = std::array<Key, widths.size()>;
  using Antenna = Eigen::Matrix<double, Policy::antennaDimension, 1>;
  using AntennaGradient = Eigen::Matrix<double, 1, Policy::antennaDimension>;
  using ReceiverJacobians =
      std::tuple<Eigen::Matrix<double, Policy::antennaDimension,
                               traits<States>::dimension>...>;

  MeasurementFactor() = default;

  MeasurementFactor(const SharedKeys& keys, const Robust& robust,
                    const Policy& policy = {})
      : MeasurementFactor(keys, std::nullopt, robust, policy) {}

  MeasurementFactor(const SharedKeys& keys,
                    const std::optional<Pose3>& ecef_T_nav,
                    const Robust& robust, const Policy& policy = {})
      : ecef_T_nav_(ecef_T_nav), epoch_(robust), policy_(policy) {
    this->keys_.assign(keys.begin(), keys.end());
    for (size_t j = 0; j < keys.size(); ++j) {
      if (std::find(keys.begin(), keys.begin() + j, keys[j]) !=
          keys.begin() + j)
        throw std::invalid_argument("GNSS key used for different variables");
    }
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  MeasurementFactor(const SharedNoiseModel& model, const SharedKeys& sharedKeys,
                    const RowKeys& rowKeys, Model rowModel, double measured,
                    const Policy& policy = {})
      : MeasurementFactor(sharedKeys, nullptr, policy) {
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

  MeasurementFactor(const SharedNoiseModel& noise, Key key,
                    const RowKeys& refKeys, const Model& refModel,
                    double refMeasured, const RowKeys& targetKeys,
                    const Model& targetModel, double targetMeasured)
      : MeasurementFactor({key}, nullptr) {
    if (noise && noise->dim() != 1)
      throw std::invalid_argument("Expected a scalar DD noise model");
    appendObservation(refKeys, refModel, refMeasured, 0.0, true);
    appendObservation(targetKeys, targetModel, targetMeasured, 1.0, false);
    this->noiseModel_ = noise;
  }
#endif

  /// Evaluate the ECEF antenna position or velocity, or both in that order,
  /// and its state derivatives.
  virtual Antenna antennaState(const States&... states,
                               ReceiverJacobians* H) const = 0;

  RowKeys rowKeyArray(size_t row) const {
    RowKeys result{};
    if constexpr (rowKeyCount != 0) {
      for (size_t j = 0; j < rowKeyCount; ++j) {
        result[j] = Slots::has(row, j)
                        ? this->keys_[Slots::column(widths.size(), row, j)]
                        : omittedKey;
      }
    }
    return result;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store the original observations, clone restriction and graph key bindings.
  template <class Archive>
  void serializeObservations(Archive& ar) {
    epoch_.serialize(ar, Rows::allowZeroFirst);
    ar& BOOST_SERIALIZATION_NVP(addDisabled_);
    if constexpr (rowKeyCount != 0) {
      std::vector<RowKeys> bindings;
      if constexpr (Archive::is_saving::value) {
        bindings.resize(epoch_.size());
        for (size_t i = 0; i < epoch_.size(); ++i) bindings[i] = rowKeyArray(i);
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
        if (keys != this->keys_)
          throw std::invalid_argument("Invalid GNSS batch key order");
      }
    }
  }

  /// Serialize the current layout shared by all GNSS measurement factors.
  template <class Archive, class Derived>
  void serializeBatch(Archive& ar, Derived& factor, unsigned version,
                      LeverArm* arm = nullptr) {
    if (version != boost::serialization::version<Derived>::value)
      throw std::invalid_argument("Unsupported GNSS archive version");
    if constexpr (Rows::allowZeroFirst) {
      ar.template register_type<SharedReferenceGaussian>();
      ar.template register_type<SharedClockRobust>();
    }
    ar.template register_type<IndependentRobust>();
    ar& boost::serialization::make_nvp(
        "Base", boost::serialization::base_object<NoiseModelFactor>(factor));
    serializeObservations(ar);
    if (arm) ar& boost::serialization::make_nvp("arm_", *arm);
    ar& boost::serialization::make_nvp("ecef_T_nav_", this->ecef_T_nav_);
  }
#endif

  /// Append one observation and bind its satellite-specific graph keys.
  void appendObservation(const RowKeys& rowKeys, Model model, double measured,
                         double sigma, bool allowZero = false) {
    Epoch<Model>::checkedSigma(sigma, allowZero);
    if constexpr (rowKeyCount != 0) {
      epoch_.reserveNext();
      Slots::append(this->keys_, widths.size(), rowKeys);
    }
    epoch_.push(std::move(model), measured, sigma, allowZero);
  }

  // Prepare the noise before publishing any new keys or observations.
  void addObservation(const RowKeys& keys, const Model& model, double measured,
                      double sigma = 1.0) {
    if (addDisabled_)
      throw std::logic_error(
          "Cannot append to a completed GNSS factor. Rebuild the batch from "
          "its observations.");
    if (this->keys_.empty())
      throw std::logic_error("Use an epoch constructor to add observations");
    if (!std::isfinite(measured))
      throw std::invalid_argument("GNSS measurement must be finite");
    if (!epoch_.empty()) Policy::checkKeys(rowKeyArray(0), keys);
    const bool allowZero = Rows::allowZeroFirst && epoch_.empty();
    Epoch<Model>::checkedSigma(sigma, allowZero);
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
    // A legacy scalar observation may have a fixed, zero-sigma reference.
    constexpr size_t target = Rows::allowZeroFirst ? 1 : 0;
    if (epoch_.size() == target + 1 &&
        (!Rows::allowZeroFirst || epoch_.sigma(0) == 0.0)) {
      double firstSigma;
      Robust robust;
      extractScalarNoiseModel(this->noiseModel_, firstSigma, robust);
      if (!(firstSigma > 0.0) || !std::isfinite(firstSigma))
        throw std::invalid_argument(
            "Cannot batch a constrained GNSS observation");
      const Vector2 sigmas(firstSigma, sigma);
      SharedNoiseModel noise = Rows::allowZeroFirst
                                   ? sharedReferenceNoise(0.0, sigmas, robust)
                                   : independentNoise(sigmas, robust);
      appendObservation(keys, model, measured, sigma);
      epoch_.setSigma(target, firstSigma);
      epoch_.setRobust(std::move(robust));
      this->noiseModel_ = std::move(noise);
      return;
    }
#endif
    SharedNoiseModel noise = rows_.noiseWith(epoch_, sigma);
    appendObservation(keys, model, measured, sigma, allowZero);
    this->noiseModel_ = std::move(noise);
  }

  Vector batchUnwhitened(const Values& values, OptionalMatrixVecType H) const {
    if (!dim()) {
      if (H) {
        H->clear();
        if (!epoch_.empty()) {
          for (size_t j = 0; j < this->keys_.size(); ++j)
            H->emplace_back(Matrix::Zero(0, keyWidth(j)));
        }
      }
      return Vector(0);
    }
    if (!H) {
      return withValues(
          values,
          [&](const States&... states, const SharedScalars&... sharedScalars) {
            Vector errors(epoch_.size());
            const auto antenna = antennaState(states..., nullptr);
            const auto shared = policy_.sharedValues(sharedScalars...).first;
            for (size_t i = 0; i < epoch_.size(); ++i)
              errors(i) = rowResidual(i, antenna, shared, nullptr, &values);
            rows_.reduce(errors);
            return errors;
          },
          std::make_index_sequence<widths.size()>{});
    }
    auto matrix = assemble(values);
    H->resize(this->keys_.size());
    for (size_t j = 0; j < H->size(); ++j) H->at(j) = matrix(j);
    return -matrix(this->keys_.size()).col(0);
  }

 public:
  using NoiseModelFactor::unwhitenedError;

  /// During construction, append a measurement and its standard deviation.
  /// For reference differences the first observation supplies the reference.
  /// @throws std::invalid_argument for a nonfinite measurement or an invalid
  /// sigma.
  /// @throws std::logic_error on any clone, including a reweighted clone.
  template <size_t Count = rowKeyCount - optionalKeyCount,
            std::enable_if_t<Count == 0, int> = 0>
  void add(const Model& model, double measured, double sigma = 1.0) {
    RowKeys keys;
    keys.fill(omittedKey);
    addObservation(keys, model, measured, sigma);
  }

  /// Fixed transform from the receiver state frame to ECEF, absent for ECEF.
  const std::optional<Pose3>& ecefTnav() const { return ecef_T_nav_; }

  /// Number of residuals after any reference differencing.
  size_t dim() const override { return rows_.dim(epoch_.size()); }

  /// Original models, measurements and sigmas, reusable in any receiver frame.
  const Epoch<Model>& epoch() const { return epoch_; }

  /**
   * Return a copy of the keys supplied to add() for observation i, in order.
   * Shared constructor keys are excluded. Doppler returns an empty vector.
   *
   * | Model | Code | Phase |
   * | ----- | ---- | ----- |
   * | Standalone or known base | empty | ambiguity |
   * | PPP | ionosphere | ionosphere, ambiguity |
   * | Explicit correction | correction | correction, ambiguity |
   *
   * Optional keys that add() left out are missing here too.
   *
   * @param i Zero-based epoch index, including the reference at index zero.
   * @throws std::out_of_range if i is outside [0, epoch().size()).
   */
  KeyVector observationKeys(size_t i) const {
    if (i >= epoch_.size())
      throw std::out_of_range("GNSS observation index out of range");
    const auto keys = rowKeyArray(i);
    size_t used = keys.size();
    while (used > rowKeyCount - optionalKeyCount &&
           keys[used - 1] == omittedKey)
      --used;
    return KeyVector(keys.begin(), keys.begin() + used);
  }

  /// Active estimator, or the requested estimator before the first add().
  /// The original input remains available through epoch().robust().
  const Robust& robust() const {
    if (!noiseModel_ && epoch_.empty()) return epoch_.robust();
    if (const auto* robust =
            dynamic_cast<const noiseModel::Robust*>(noiseModel_.get()))
      return robust->robust();
    static const Robust none;
    return none;
  }

  /// Print the keys, measurement data and receiver configuration.
  void print(
      const std::string& s = "",
      const KeyFormatter& formatter = DefaultKeyFormatter) const override {
    NonlinearFactor::print(s, formatter);
    if (noiseModel_) noiseModel_->print("  active noise model: ");
    if (addDisabled_) std::cout << "  completed batch (add disabled)\n";
    if constexpr (!std::is_empty_v<Policy>) policy_.print();
    if (ecef_T_nav_) ecef_T_nav_->print("ecef_T_nav: ");
    epoch_.printRows([&](size_t i) {
      if (Rows::allowZeroFirst && i == 0) std::cout << " (reference)";
      const auto keys = rowKeyArray(i);
      for (size_t role = 0; role < keys.size(); ++role) {
        if (optionalKeyCount > 0 && keys[role] == omittedKey) continue;
        std::cout << "  " << Policy::rowKeyName(role) << '='
                  << formatter(keys[role]);
      }
    });
  }

  /// Compare the keys, receiver frame, policy and observations.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other = dynamic_cast<const MeasurementFactor*>(&expected);
    if (!other || !Base::equals(*other, tol)) return false;
    if constexpr (!std::is_empty_v<Policy>) {
      if (!policy_.equals(other->policy_, tol)) return false;
    }
    if (ecef_T_nav_.has_value() != other->ecef_T_nav_.has_value()) return false;
    if (ecef_T_nav_ && !ecef_T_nav_->equals(*other->ecef_T_nav_, tol))
      return false;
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
    const size_t rows = dim();
    if (!rows) return emptyLinearization();
    // The generic path builds its own Jacobians and keeps hard constraints.
    const auto* noise = this->noiseModel().get();
    if (noise && (noise->isConstrained() || noise->dim() != rows))
      return NoiseModelFactor::linearize(values);
    if (!this->active(values)) return nullptr;
    auto matrix = assemble(values);
    if (noise && !whitenAugmented(*noise, matrix.full()))
      return NoiseModelFactor::linearize(values);
    return std::make_shared<JacobianFactor>(this->keys_, std::move(matrix),
                                            nullptr);
  }

 protected:
  // Keep the linear graph consistent with the nonlinear variable index even
  // when the batch contributes no residuals.
  GaussianFactor::shared_ptr emptyLinearization() const {
    if (this->keys_.empty()) return std::make_shared<JacobianFactor>();
    return std::make_shared<JacobianFactor>(this->keys_, allocateAugmented(0));
  }

  /// Number of columns that belong to a key.
  int keyWidth(size_t j) const {
    if (j < widths.size()) return widths[j];
    if constexpr (!std::is_same_v<RowValues, std::array<double, rowKeyCount>>) {
      constexpr auto rowWidths = dimensions<RowValues>(RowIndices{});
      return rowWidths[Slots::role(j - widths.size())];
    }
    return 1;
  }

  VerticalBlockMatrix allocateAugmented(Eigen::Index n) const {
    if constexpr (rowKeyCount == 0) {
      return VerticalBlockMatrix(widths, n, true);
    } else {
#if EIGEN_VERSION_AT_LEAST(3, 4, 0)
      const auto blockWidths = Eigen::VectorXi::NullaryExpr(
          this->keys_.size(), [this](Eigen::Index j) { return keyWidth(j); });
#else
      std::vector<int> blockWidths(this->keys_.size());
      for (size_t j = 0; j < blockWidths.size(); ++j)
        blockWidths[j] = keyWidth(j);
#endif
      VerticalBlockMatrix result(blockWidths, n, true);
      result.matrix().setZero();
      return result;
    }
  }

  template <class RowMatrix>
  static void writeBlock(Matrix& matrix, Eigen::Index i, size_t column,
                         const RowMatrix& row) {
    constexpr int width = std::decay_t<RowMatrix>::ColsAtCompileTime;
    if constexpr (width == 1) {
      matrix(i, column) = row(0, 0);
    } else {
      matrix.template block<1, width>(i, column) = row;
    }
  }

  /// Write the derivatives with respect to the variables of one observation.
  template <size_t... Role>
  void writeRow(VerticalBlockMatrix& Ab, Eigen::Index i,
                const RowDerivatives& derivatives,
                std::index_sequence<Role...>) const {
    const auto write = [&](size_t role, const auto& derivative) {
      if (!Slots::has(i, role)) return;
      const size_t column = Ab.offset(Slots::column(widths.size(), i, role));
      writeBlock(Ab.matrix(), i, column, derivative);
    };
    (write(Role, std::get<Role>(derivatives)), ...);
  }

  VerticalBlockMatrix assemble(const Values& values) const {
    const auto n = static_cast<Eigen::Index>(epoch_.size());
    auto Ab = allocateAugmented(n);
    if (!n) return Ab;
    Matrix& matrix = Ab.matrix();
    auto b = matrix.col(matrix.cols() - 1);
    withValues(
        values,
        [&](const States&... states, const SharedScalars&... sharedScalars) {
          ReceiverJacobians receiver;
          const Antenna antenna = antennaState(states..., &receiver);
          const auto [shared, sharedDerivatives] =
              policy_.sharedValues(sharedScalars...);
          for (Eigen::Index i = 0; i < n; ++i) {
            AntennaGradient gradient;
            RowDerivatives derivatives;
            b(i, 0) = -rowResidual(i, antenna, shared, &gradient, &values,
                                   &derivatives);
            size_t j = 0;
            std::apply(
                [&](const auto&... block) {
                  (writeBlock(matrix, i, columnOffsets[j++], gradient * block),
                   ...);
                },
                receiver);
            auto coefficients = sharedDerivatives;
            if constexpr (Policy::rowDependentSharedJacobian) {
              policy_.sharedDerivatives(epoch_.model(i), coefficients);
            }
            for (double coefficient : coefficients) {
              writeBlock(matrix, i, columnOffsets[j++],
                         Matrix1::Constant(coefficient));
            }
            if constexpr (rowKeyCount != 0)
              writeRow(Ab, i, derivatives, RowIndices{});
          }
        },
        std::make_index_sequence<widths.size()>{});
    rows_.reduce(Ab);
    return Ab;
  }

  template <class Function, size_t... I>
  decltype(auto) withValues(const Values& values, Function function,
                            std::index_sequence<I...>) const {
    return function(
        values.at<std::tuple_element_t<I, Variables>>(this->keys_[I])...);
  }

  /// Read the variables of one observation. Those without a key are zero.
  template <size_t... Role>
  RowValues rowValues(size_t index, const Values& values,
                      std::index_sequence<Role...>) const {
    RowValues row;
    const auto read = [&](size_t role, auto* variable) {
      using T = std::decay_t<decltype(*variable)>;
      *variable =
          Slots::has(index, role)
              ? values.at<T>(
                    this->keys_[Slots::column(widths.size(), index, role)])
              : traits<T>::Identity();
    };
    (read(Role, &std::get<Role>(row)), ...);
    return row;
  }

  template <class SharedValue>
  double rowResidual(size_t index, const Antenna& antenna,
                     const SharedValue& shared, AntennaGradient* H,
                     const Values* values = nullptr,
                     RowDerivatives* derivatives = nullptr) const {
    RowValues row;
    if constexpr (rowKeyCount != 0)
      row = rowValues(index, *values, RowIndices{});
    return policy_.predict(epoch_.model(index), antenna, shared, row, H,
                           derivatives) -
           epoch_.measured(index);
  }
};

/// Policy for range and phase models with an explicit or eliminated clock.
template <class Model, size_t KeyCount, bool ModelTakesClock>
struct RangePolicy : EpochPolicyBase<Model, KeyCount> {
  static constexpr const char* rowKeyName(size_t) { return "ambiguity"; }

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

/// Bind a satellite correction before any ordinary observation-specific keys.
template <class Model, size_t ExtraKeys =
                           std::is_same_v<Model, CarrierPhase> ? 1 : 0>
struct CorrectionPolicy : EpochPolicyBase<Model, 1 + ExtraKeys> {
  static constexpr size_t rowKeyCount = 1 + ExtraKeys;

  static constexpr const char* rowKeyName(size_t role) {
    return role == 0 ? "correction" : "ambiguity";
  }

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

/// PPP batches share the clock and zenith wet delay across satellites.
template <class Model>
struct PppPolicy
    : EpochPolicyBase<Model,
                      std::is_same_v<Model, AtmosphericCarrierPhase> ? 2 : 1> {
  static constexpr bool phase = std::is_same_v<Model, AtmosphericCarrierPhase>;
  static constexpr size_t rowKeyCount = phase ? 2 : 1;
  static constexpr bool rowDependentSharedJacobian = true;

  static constexpr const char* rowKeyName(size_t role) {
    return role == 0 ? "ionosphere" : "ambiguity";
  }

  static auto sharedValues(double bias, double wet) {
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

/// Antenna position from a receiver point.
template <class Model,
          class SharedScalars = typename EpochPolicy<Model>::SharedScalars,
          class Policy = EpochPolicy<Model>, class Rows = IndependentRows>
class PositionMeasurementFactor
    : public MeasurementFactor<Model, std::tuple<Point3>, SharedScalars, Policy,
                               Rows> {
 protected:
  using Base =
      MeasurementFactor<Model, std::tuple<Point3>, SharedScalars, Policy, Rows>;
  using Base::Base;
  using typename Base::ReceiverJacobians;

  Vector3 antennaState(const Point3& point,
                       ReceiverJacobians* H) const override {
    if (this->ecef_T_nav_) {
      if (H) std::get<0>(*H) = this->ecef_T_nav_->rotation().matrix();
      return this->ecef_T_nav_->transformFrom(point);
    }
    if (H) std::get<0>(*H).setIdentity();
    return point;
  }

 public:
  /// Distinguish position from velocity even though Point3 aliases Vector3.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    return dynamic_cast<const PositionMeasurementFactor*>(&expected) &&
           Base::equals(expected, tol);
  }
};

/// Antenna position from a body pose and a fixed lever arm.
template <class Model,
          class SharedScalars = typename EpochPolicy<Model>::SharedScalars,
          class Policy = EpochPolicy<Model>, class Rows = IndependentRows>
class PoseMeasurementFactor
    : public MeasurementFactor<Model, std::tuple<Pose3>, SharedScalars, Policy,
                               Rows> {
 protected:
  using Base =
      MeasurementFactor<Model, std::tuple<Pose3>, SharedScalars, Policy, Rows>;
  using typename Base::ReceiverJacobians;
  using typename Base::Robust;
  using typename Base::SharedKeys;
  LeverArm arm_;

  PoseMeasurementFactor() = default;

  PoseMeasurementFactor(const SharedKeys& keys, const Robust& robust,
                        const LeverArm& arm, const Policy& policy = {})
      : Base(keys, robust, policy), arm_(arm) {}

  PoseMeasurementFactor(const SharedKeys& keys, const Pose3& ecef_T_nav,
                        const Robust& robust, const LeverArm& arm,
                        const Policy& policy = {})
      : Base(keys, ecef_T_nav, robust, policy), arm_(arm) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  using typename Base::RowKeys;
  PoseMeasurementFactor(const SharedNoiseModel& noise, const SharedKeys& keys,
                        const RowKeys& rowKeys, const Model& model,
                        double measured, const LeverArm& arm)
      : Base(noise, keys, rowKeys, model, measured), arm_(arm) {}

  PoseMeasurementFactor(const SharedNoiseModel& noise, Key key,
                        const RowKeys& refKeys, const Model& refModel,
                        double refMeasured, const RowKeys& targetKeys,
                        const Model& targetModel, double targetMeasured,
                        const LeverArm& arm)
      : Base(noise, key, refKeys, refModel, refMeasured, targetKeys,
             targetModel, targetMeasured),
        arm_(arm) {}
#endif

  Vector3 antennaState(const Pose3& pose, ReceiverJacobians* H) const override {
    Matrix36* Dpose = H ? &std::get<0>(*H) : nullptr;
    const Point3 point = arm_(pose, Dpose);
    if (!this->ecef_T_nav_) return point;
    if (Dpose) *Dpose = this->ecef_T_nav_->rotation().matrix() * (*Dpose);
    return this->ecef_T_nav_->transformFrom(point);
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  void serializeBatch(Archive& ar, Derived& factor, unsigned version) {
    Base::serializeBatch(ar, factor, version, &arm_);
  }
#endif

 public:
  /// Antenna configuration shared by all observations in this factor.
  const LeverArm& arm() const { return arm_; }

  /// Print the measurement batch and the body-frame lever arm.
  void print(
      const std::string& s = "",
      const KeyFormatter& formatter = DefaultKeyFormatter) const override {
    Base::print(s, formatter);
    arm_.print();
  }

  /// Compare the lever arm as well as the measurement batch.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other = dynamic_cast<const PoseMeasurementFactor*>(&expected);
    return other && arm_.equals(other->arm_, tol) &&
           Base::equals(expected, tol);
  }
};

/// ECEF antenna velocity from a receiver velocity.
template <class Model,
          class SharedScalars = typename EpochPolicy<Model>::SharedScalars,
          class Policy = EpochPolicy<Model>, class Rows = IndependentRows>
class VelocityMeasurementFactor
    : public MeasurementFactor<Model, std::tuple<Vector3>, SharedScalars,
                               Policy, Rows> {
 protected:
  using Base = MeasurementFactor<Model, std::tuple<Vector3>, SharedScalars,
                                 Policy, Rows>;
  using Base::Base;
  using typename Base::ReceiverJacobians;

  Vector3 antennaState(const Vector3& velocity,
                       ReceiverJacobians* H) const override {
    if (this->ecef_T_nav_)
      return this->ecef_T_nav_->rotation().rotate(
          velocity, {}, H ? &std::get<0>(*H) : nullptr);
    if (H) std::get<0>(*H).setIdentity();
    return velocity;
  }

 public:
  /// Distinguish velocity from position even though Point3 aliases Vector3.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    return dynamic_cast<const VelocityMeasurementFactor*>(&expected) &&
           Base::equals(expected, tol);
  }
};

/// ECEF antenna position and velocity from a receiver position and velocity.
template <class Model,
          class SharedScalars = typename EpochPolicy<Model>::SharedScalars,
          class Policy = EpochPolicy<Model>, class Rows = IndependentRows>
class PositionVelocityMeasurementFactor
    : public MeasurementFactor<Model, std::tuple<Point3, Vector3>,
                               SharedScalars, Policy, Rows> {
 protected:
  using Base = MeasurementFactor<Model, std::tuple<Point3, Vector3>,
                                 SharedScalars, Policy, Rows>;
  using Base::Base;
  using typename Base::ReceiverJacobians;

  Vector6 antennaState(const Point3& position, const Vector3& velocity,
                       ReceiverJacobians* H) const override {
    const Pose3 ecef_T_nav = this->ecef_T_nav_.value_or(Pose3());
    const Matrix3 rotation = ecef_T_nav.rotation().matrix();
    if (H) {
      std::get<0>(*H) << rotation, Z_3x3;
      std::get<1>(*H) << Z_3x3, rotation;
    }
    Vector6 antenna;
    antenna << ecef_T_nav.transformFrom(position), rotation * velocity;
    return antenna;
  }
};

/// ECEF antenna velocity from body rotation, velocity and a lever arm. Policies
/// with a six-element antenna state receive the antenna position as well.
template <class Model,
          class SharedScalars = typename EpochPolicy<Model>::SharedScalars,
          class Policy = EpochPolicy<Model>, class Rows = IndependentRows>
class PoseVelocityMeasurementFactor
    : public MeasurementFactor<Model, std::tuple<Pose3, Vector3>, SharedScalars,
                               Policy, Rows> {
 protected:
  using Base = MeasurementFactor<Model, std::tuple<Pose3, Vector3>,
                                 SharedScalars, Policy, Rows>;
  using typename Base::ReceiverJacobians;
  using typename Base::Robust;
  using typename Base::SharedKeys;
  LeverArm arm_;

  PoseVelocityMeasurementFactor() = default;

  PoseVelocityMeasurementFactor(const SharedKeys& keys, const Robust& robust,
                                const LeverArm& arm, const Policy& policy = {})
      : Base(keys, robust, policy), arm_(arm) {}

  PoseVelocityMeasurementFactor(const SharedKeys& keys, const Pose3& ecef_T_nav,
                                const Robust& robust, const LeverArm& arm,
                                const Policy& policy = {})
      : Base(keys, ecef_T_nav, robust, policy), arm_(arm) {}

  typename Base::Antenna antennaState(const Pose3& pose,
                                      const Vector3& velocity,
                                      ReceiverJacobians* H) const override {
    if constexpr (Policy::antennaDimension == 3) {
      return antennaVelocity(pose, velocity, H);
    } else {
      const Pose3 ecef_T_nav = this->ecef_T_nav_.value_or(Pose3());
      Matrix36 Dposition;
      VelocityJacobians Dvelocity;
      Vector6 antenna;
      antenna << ecef_T_nav.transformFrom(arm_(pose, H ? &Dposition : nullptr)),
          antennaVelocity(pose, velocity, H ? &Dvelocity : nullptr);
      if (H) {
        std::get<0>(*H) << ecef_T_nav.rotation().matrix() * Dposition,
            std::get<0>(Dvelocity);
        std::get<1>(*H) << Z_3x3, std::get<1>(Dvelocity);
      }
      return antenna;
    }
  }

  using VelocityJacobians = std::tuple<Matrix36, Matrix3>;

  Vector3 antennaVelocity(const Pose3& pose, const Vector3& velocity,
                          VelocityJacobians* H) const {
    OptionalJacobian<3, 6> Dpose(H ? &std::get<0>(*H) : nullptr);
    const Vector3 antenna = arm_(pose, velocity, Dpose.cols<3>(0));
    if (H) Dpose->rightCols<3>().setZero();
    if (!this->ecef_T_nav_) {
      if (H) std::get<1>(*H).setIdentity();
      return antenna;
    }
    const Rot3& rotation = this->ecef_T_nav_->rotation();
    if (H) {
      std::get<1>(*H) = rotation.matrix();
      Dpose->leftCols<3>() = std::get<1>(*H) * Dpose->leftCols<3>();
    }
    return rotation.rotate(antenna);
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  void serializeBatch(Archive& ar, Derived& factor, unsigned version) {
    Base::serializeBatch(ar, factor, version, &arm_);
  }
#endif

 public:
  /// Antenna configuration shared by all observations in this factor.
  const LeverArm& arm() const { return arm_; }

  /// Print the measurement batch and the body-frame lever arm.
  void print(
      const std::string& s = "",
      const KeyFormatter& formatter = DefaultKeyFormatter) const override {
    Base::print(s, formatter);
    arm_.print();
  }

  /// Compare the lever arm as well as the measurement batch.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other =
        dynamic_cast<const PoseVelocityMeasurementFactor*>(&expected);
    return other && arm_.equals(other->arm_, tol) &&
           Base::equals(expected, tol);
  }
};

}  // namespace gtsam::gnss
