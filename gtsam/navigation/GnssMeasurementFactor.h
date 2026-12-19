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
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace gtsam::gnss {

/// Prepare the observation model and clock arguments shared by a batch.
template <class Model>
struct Epoch;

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
              Arm, typename Epoch<Model>::ArmStates, std::tuple<Vector3>>,
          class Clocks = typename Epoch<Model>::Clocks,
          class Policy = Epoch<Model>>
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
  using Row = Observation<Model>;
  std::vector<Row> observations_;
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

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  MeasurementFactor(const SharedNoiseModel& model,
                    const std::array<Key, widths.size()>& sharedKeys,
                    const RowKeys& rowKeys, Row row,
                    const ArmStorage<Arm>& storage = {},
                    const Policy& epoch = {})
      : MeasurementFactor(sharedKeys, nullptr, storage, epoch) {
    if (model && model->dim() != 1)
      throw std::invalid_argument("Expected a scalar GNSS noise model");
    double sigma = 1.0;
    const auto robust = std::dynamic_pointer_cast<noiseModel::Robust>(model);
    const auto inner = robust ? robust->noise() : model;
    if (const auto gaussian =
            std::dynamic_pointer_cast<noiseModel::Gaussian>(inner);
        gaussian && !gaussian->isConstrained()) {
      extractScalarNoiseModel(model, sigma, this->robust_);
    }
    row.sigma = sigma;
    appendObservation(rowKeys, std::move(row));
    this->noiseModel_ = model;
  }

  const Row& observation() const { return observations_.at(0); }
#endif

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

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store prepared observations in the receiver frame.
  template <class Archive>
  void serializeObservations(Archive& ar, bool allowZeroFirst = false) {
    ar& BOOST_SERIALIZATION_NVP(observations_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
    if constexpr (Archive::is_loading::value) {
      for (auto& row : observations_) {
        if (!std::isfinite(row.sigma) || row.sigma < 0.0 ||
            (row.sigma == 0.0 && !(allowZeroFirst && &row == observations_.data()))) {
          throw std::invalid_argument(
              "GNSS batch sigma must be finite and positive");
        }
      }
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

  /// Append an observation with independent per-row noise.
  void addIndependent(const RowKeys& keys, const Row& row) {
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
    if (observations_.size() == 1) {
      double sigma;
      Robust robust;
      extractScalarNoiseModel(this->noiseModel_, sigma, robust);
      if (!(sigma > 0.0) || !std::isfinite(sigma))
        throw std::invalid_argument(
            "Cannot batch a constrained GNSS observation");
      appendObservation(keys, row);
      observations_.front().sigma = sigma;
      robust_ = std::move(robust);
      updateIndependentNoise();
      return;
    }
#endif
    appendObservation(keys, row);
    updateIndependentNoise();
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
  void add(const Row& observation) {
    addIndependent({}, observation);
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
    return robustEquals(robust_, other->robust_, tol) &&
           std::equal(observations_.begin(), observations_.end(),
                      other->observations_.begin(), other->observations_.end(),
                      [tol](const Row& a, const Row& b) {
                        return a.equals(b, tol);
                      });
  }

  /// Return unwhitened rows and one Jacobian block per distinct key.
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    return batchUnwhitened(values, H);
  }

  /// Evaluate cost with the weighting appropriate to the row layout.
  double error(const Values& values) const override {
    if (observations_.empty() || !this->active(values)) return 0.0;
    return this->NoiseModelFactor::error(values);
  }

  /// Assemble and weight the augmented Jacobian.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (observations_.empty()) return std::make_shared<JacobianFactor>();
    if (!this->active(values)) return nullptr;
    return linearizeWithNoise(values, assemble(values));
  }

 protected:
  VerticalBlockMatrix assemble(const Values& values) const {
    const auto n = static_cast<Eigen::Index>(observations_.size());
    auto Ab = [&] {
      if constexpr (rowKeyCount == 0) {
        return VerticalBlockMatrix(widths, n, true);
      } else {
#if EIGEN_VERSION_AT_LEAST(3, 4, 0)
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
    const auto writeBlock = [&](Eigen::Index i, size_t j, const auto& row) {
      constexpr int width = std::decay_t<decltype(row)>::ColsAtCompileTime;
      const size_t column = j < widths.size()
                                ? columnOffsets[j]
                                : columnOffsets.back() + j - widths.size();
      if constexpr (width == 1) {
        matrix(i, column) = row(0, 0);
      } else {
        matrix.template block<1, width>(i, column) = row;
      }
    };
    withValues(
        values,
        [&](const States&... states, const Clocks&... clocks) {
          const auto clock = epoch_.clock(clocks...);
          const auto fillRows = [&](const Vector3& antenna,
                                    const auto& writeState) {
            for (Eigen::Index i = 0; i < n; ++i) {
              Matrix13 gradient;
              std::array<Matrix1, rowKeyCount> derivatives;
              b(i, 0) = -rowResidual(observations_[i], i, antenna, clock.first,
                                     &gradient, &values, &derivatives);
              writeState(i, gradient);
              size_t j = sizeof...(States);
              auto coefficients = clock.second;
              if constexpr (Policy::rowDependentSharedJacobian) {
                epoch_.sharedDerivatives(observations_[i], coefficients);
              }
              for (double coefficient : coefficients) {
                writeBlock(i, j++, Matrix1::Constant(coefficient));
              }
              if constexpr (rowKeyCount != 0) {
                for (size_t role = 0; role < rowKeyCount; ++role) {
                  writeBlock(i, Slots::column(widths.size(), i, role),
                             derivatives[role]);
                }
              }
            }
          };
          if constexpr (Arm) {
            evaluateArm(states..., fillRows, writeBlock);
          } else {
            fillRows(states..., [&](Eigen::Index i, const Matrix13& g) {
              writeBlock(i, 0, g);
            });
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
      const Row& row, size_t index, const Vector3& antenna, Clock clock,
      Matrix13* H, const Values* values = nullptr,
      std::array<Matrix1, rowKeyCount>* derivatives = nullptr) const {
    std::array<double, rowKeyCount> scalars;
    if constexpr (rowKeyCount != 0) {
      for (size_t j = 0; j < rowKeyCount; ++j)
        scalars[j] = values->at<double>(
            this->keys_[Slots::column(widths.size(), index, j)]);
    }
    return epoch_.residual(row, antenna, clock, scalars, H, derivatives);
  }

  // A position measurement depends on all six pose coordinates.
  template <class Rows, class Block>
  void evaluateArm(const Pose3& pose, const Rows& rows,
                   const Block& block) const {
    Matrix36 Dpose;
    const Point3 p = antennaPosition(pose, &Dpose);
    rows(p, [&](Eigen::Index i, const Matrix13& g) { block(i, 0, g * Dpose); });
  }

  // A velocity measurement depends on rotation and the separate velocity key.
  template <class Rows, class Block>
  void evaluateArm(const Pose3& pose, const Vector3& velocity, const Rows& rows,
                   const Block& block) const {
    Matrix3 Drotation;
    const Vector3 v = this->arm_(pose, velocity, &Drotation);
    rows(v, [&](Eigen::Index i, const Matrix13& g) {
      Matrix16 Hpose;
      Hpose.head<3>() = g * Drotation;
      Hpose.tail<3>().setZero();
      block(i, 0, Hpose);
      block(i, 1, g);
    });
  }
};

/// An epoch of differential ranges with an explicit or eliminated clock.
template <class Model, size_t KeyCount>
struct DifferentialEpoch {
  static constexpr size_t rowKeyCount = KeyCount;
  static constexpr bool rowDependentSharedJacobian = false;

  static auto clock(double bias) {
    return std::make_pair(bias, std::array{C_LIGHT});
  }

  static auto clock() { return std::make_pair(0.0, std::array<double, 0>{}); }

  static void prepare(Observation<Model>&, const LeverArm&) {}

  static double residual(const Observation<Model>& row, const Point3& antenna,
                         double clock,
                         const std::array<double, KeyCount>& scalars,
                         Matrix13* H,
                         std::array<Matrix1, KeyCount>* derivatives) {
    return residual(row, antenna, clock, scalars, H, derivatives,
                    std::make_index_sequence<KeyCount>{});
  }

 private:
  template <size_t... I>
  static double residual(const Observation<Model>& row, const Point3& antenna,
                         double clock,
                         const std::array<double, KeyCount>& scalars,
                         Matrix13* H,
                         std::array<Matrix1, KeyCount>* derivatives,
                         std::index_sequence<I...>) {
    if constexpr (std::tuple_size_v<typename Model::Variables> ==
                  KeyCount + 1) {
      return row.residual(antenna, clock, scalars[I]..., H, nullptr,
                          (derivatives ? &(*derivatives)[I] : nullptr)...);
    } else {
      return row.residual(antenna, scalars[I]..., H,
                          (derivatives ? &(*derivatives)[I] : nullptr)...) +
             C_LIGHT * clock;
    }
  }
};

/// An epoch that eliminates the receiver clock before applying its noise model.
template <class Model, bool Arm, size_t KeyCount,
          class Policy = DifferentialEpoch<Model, KeyCount>>
class ClockEliminatingMeasurementFactor
    : public MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                               std::tuple<>, Policy> {
  using Base = MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                                 std::tuple<>, Policy>;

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

  void appendClockObservation(const RowKeys& keys, Row row) {
    if (!doubleDifferenceMode()) {
      if (inverseSigmas_.size() == inverseSigmas_.capacity())
        inverseSigmas_.reserve(std::max(size_t{1}, 2 * inverseSigmas_.size()));
    }
    Base::appendObservation(
        keys, std::move(row),
        this->observations_.empty() && doubleDifferenceMode());
    if (!doubleDifferenceMode())
      inverseSigmas_.push_back(1.0 / this->observations_.back().sigma);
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

 protected:
  ClockEliminatingMeasurementFactor() = default;

  ClockEliminatingMeasurementFactor(Key key, ClockElimination mode,
                                    const Robust& robust,
                                    const ArmStorage<Arm>& arm = {})
      : Base({key}, robust, arm), mode_(mode) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  ClockEliminatingMeasurementFactor(const SharedNoiseModel& noise, Key key,
                                    const RowKeys& refKeys,
                                    const Row& reference,
                                    const RowKeys& targetKeys,
                                    const Row& target,
                                    const ArmStorage<Arm>& arm = {})
      : ClockEliminatingMeasurementFactor(
            key, ClockElimination::DoubleDifference, nullptr, arm) {
    if (noise && noise->dim() != 1)
      throw std::invalid_argument("Expected a scalar DD noise model");
    appendClockObservation(refKeys, reference);
    appendClockObservation(targetKeys, target);
    this->noiseModel_ = noise;
  }
#endif

  bool doubleDifferenceMode() const {
    return mode_ == ClockElimination::DoubleDifference;
  }

  /// Append one observation and update the clock-eliminated noise model.
  void addClockEliminated(const RowKeys& keys, const Row& row) {
    if (this->keys_.empty())
      throw std::logic_error("Use an epoch constructor to add observations");
    Row checked = row;
    Base::prepare(checked,
                  this->observations_.empty() && doubleDifferenceMode());
#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
    if (doubleDifferenceMode() && this->observations_.size() == 2 &&
        this->observations_.front().sigma == 0.0) {
      double sigma;
      Robust robust;
      extractScalarNoiseModel(this->noiseModel_, sigma, robust);
      if (!(sigma > 0.0) || !std::isfinite(sigma))
        throw std::invalid_argument(
            "Cannot extend a constrained DD observation");
      SharedNoiseModel noise =
          sharedReferenceNoise(0.0, Vector2(sigma, checked.sigma), robust);
      appendClockObservation(keys, std::move(checked));
      this->observations_[1].sigma = sigma;
      this->robust_ = std::move(robust);
      this->noiseModel_ = std::move(noise);
      return;
    }
#endif
    SharedNoiseModel noise = noiseWith(checked);
    appendClockObservation(keys, std::move(checked));
    this->noiseModel_ = std::move(noise);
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

  /// Return the receiver-clock elimination mode for this epoch.
  ClockElimination clockElimination() const { return mode_; }

  size_t dim() const override {
    const size_t n = this->observations_.size();
    return doubleDifferenceMode() && n ? n - 1 : n;
  }

  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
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

/// Bind a satellite correction before any ordinary observation-specific keys.
template <class Model>
struct CorrectionEpoch
    : DifferentialEpoch<Model, std::tuple_size_v<typename Model::Variables>> {
  static constexpr size_t rowKeyCount =
      std::tuple_size_v<typename Model::Variables>;

  template <class... Args>
  static double correctedResidual(const Observation<Model>& row,
                                  const Point3& antenna, double clock,
                                  double correction,
                                  OptionalJacobian<1, 1> Hcorrection,
                                  Args&&... args) {
    if (Hcorrection) (*Hcorrection)(0, 0) = -1.0;
    return row.residual(antenna, clock, std::forward<Args>(args)...) -
           correction;
  }

  static double residual(const Observation<Model>& row, const Point3& antenna,
                         double clock,
                         const std::array<double, rowKeyCount>& scalars,
                         Matrix13* H,
                         std::array<Matrix1, rowKeyCount>* derivatives) {
    return evaluate(row, antenna, clock, scalars, H, derivatives,
                    std::make_index_sequence<rowKeyCount - 1>{});
  }

 private:
  template <size_t... I>
  static double evaluate(const Observation<Model>& row, const Point3& antenna,
                         double clock,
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

/// PPP batches share the clock and zenith wet delay across satellites.
template <class Model>
struct PppEpoch {
  static constexpr bool phase = std::is_same_v<Model, AtmosphericCarrierPhase>;
  static constexpr size_t rowKeyCount = phase ? 2 : 1;
  static constexpr bool rowDependentSharedJacobian = true;

  static auto clock(double bias, double wet) {
    return std::make_pair(std::array{bias, wet}, std::array{C_LIGHT, 0.0});
  }

  static void sharedDerivatives(const Observation<Model>& row,
                                std::array<double, 2>& coefficients) {
    coefficients[1] = row.model.tropoMapping;
  }

  static void prepare(Observation<Model>&, const LeverArm&) {}

  static double residual(const Observation<Model>& row, const Point3& position,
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

template <class Model, bool Arm>
using CorrectedMeasurementBatch =
    MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                      std::tuple<double>, CorrectionEpoch<Model>>;

template <bool Arm>
using CarrierPhaseBatch =
    MeasurementFactor<CarrierPhase, Arm, std::tuple<PositionState<Arm>>,
                      std::tuple<double>, DifferentialEpoch<CarrierPhase, 1>>;

template <class Model, bool Arm>
using PppBatch =
    MeasurementFactor<Model, Arm, std::tuple<PositionState<Arm>>,
                      std::tuple<double, double>, PppEpoch<Model>>;

}  // namespace gtsam::gnss

namespace gtsam {
/// Alias for the shared Python and MATLAB enum.
using ClockElimination = gnss::ClockElimination;
}  // namespace gtsam
