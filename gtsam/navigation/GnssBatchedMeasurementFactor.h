/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssBatchedMeasurementFactor.h
 * Independent GNSS observations sharing a receiver at one epoch.
 */
#pragma once

#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/navigation/GnssBatchNoise.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>
#include <gtsam/navigation/GnssModifiers.h>
#include <gtsam/navigation/GnssObservation.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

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

/**
 * Independent scalar observations of the same antenna position or velocity.
 *
 * Receiver::States supplies the leading keys. Epoch<Model> supplies the
 * epoch interval when needed and computes shared clock terms once per call.
 *
 * @tparam Model Scalar prediction at the receiver antenna.
 * @tparam Receiver Maps graph variables to the antenna coordinates used by the
 * observations.
 * @tparam States Tuple of receiver variable types in key order.
 * @tparam Clocks Tuple of clock bias types following the receiver variables.
 */
template <class Model, class Receiver, class States = typename Receiver::States,
          class Clocks = typename Epoch<Model>::Clocks>
class BatchedMeasurementFactor;

/// Expand the receiver and clock signatures into one typed evaluation.
template <class Model, class Receiver, class... States, class... Clocks>
class BatchedMeasurementFactor<Model, Receiver, std::tuple<States...>,
                               std::tuple<Clocks...>> : public NonlinearFactor {
 protected:
  using Base = NonlinearFactor;
  using Input = typename Epoch<Model>::Input;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;
  using Variables = std::tuple<States..., Clocks...>;
  inline static constexpr std::array<int, sizeof...(States) + sizeof...(Clocks)>
      widths{traits<States>::dimension..., traits<Clocks>::dimension...};

  using Row = Observation<Model>;
  std::vector<Row> observations_;
  Receiver receiver_;
  Epoch<Model> epoch_;
  Robust robust_;

  BatchedMeasurementFactor() = default;

  BatchedMeasurementFactor(const std::array<Key, widths.size()>& keys,
                           std::vector<Input> observations,
                           const Robust& robust, const Receiver& receiver = {},
                           const Epoch<Model>& epoch = {})
      : Base(KeyVector(keys.begin(), keys.end())),
        receiver_(receiver),
        epoch_(epoch),
        robust_(robust) {
    if constexpr (std::is_same_v<Input, Row>) {
      observations_ = std::move(observations);
      for (auto& row : observations_) prepare(row);
    } else {
      observations_.reserve(observations.size());
      for (const auto& input : observations) add(input);
    }
  }

  // Validate mutable input fields as well as constructor arguments.
  void prepare(Row& row) const {
    if (!(row.sigma > 0.0) || !std::isfinite(row.sigma)) {
      throw std::invalid_argument(
          "GNSS batch sigma must be finite and positive");
    }
    if constexpr (std::is_same_v<Model, ClockDifference<RangeRate>>) {
      auto& gradient = row.model.rangeRate.velocityGradient;
      gradient = receiver_.velocityGradient(gradient);
    } else if constexpr (std::is_same_v<Model, BetweenSatellites<RangeRate>>) {
      auto& gradient = row.model.difference.velocityGradient;
      gradient = receiver_.velocityGradient(gradient);
    }
  }

  /// Evaluate unwhitened rows in insertion order with optional Jacobian blocks.
  Vector evaluateRows(const States&... states, const Clocks&... clocks,
                      Jacobian<States>... Hstates,
                      Jacobian<Clocks>... Hclocks) const {
    const auto n = static_cast<Eigen::Index>(dim());
    Vector errors(n);
    const std::array<Matrix*, widths.size()> blocks{Hstates..., Hclocks...};
    for (size_t j = 0; j < blocks.size(); ++j) {
      if (blocks[j]) blocks[j]->resize(n, widths[j]);
    }
    if (!((Hstates != nullptr) || ...)) {
      // No state derivatives. A requested clock column is constant across rows.
      const Vector3 antenna = receiver_(states..., nullptr);
      const auto [term, coefficients] = epoch_.clock(clocks...);
      for (Eigen::Index i = 0; i < n; ++i)
        errors(i) = residualAt(observations_[i], antenna, term, nullptr);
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
    evaluate(states..., clocks..., store, block);
    return errors;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store prepared observations in the receiver frame.
  template <class Archive>
  void serializeObservations(Archive& ar) {
    ar& BOOST_SERIALIZATION_NVP(observations_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
  }

  /// Preserve the direct archive relationship to NonlinearFactor.
  template <class Archive, class Derived>
  static void serializeBase(Archive& ar, Derived& factor) {
    ar& boost::serialization::make_nvp(
        "Base", boost::serialization::base_object<Base>(factor));
  }
#endif

 public:
  /// Append an observation to the same receiver epoch.
  void add(const Input& observation) {
    Row row = epoch_.observation(observation);
    prepare(row);
    observations_.push_back(std::move(row));
  }

  /// Return the number of observations.
  size_t dim() const override { return observations_.size(); }

  /// Prepared rows in residual order, with gradients in the receiver frame.
  const std::vector<Row>& observations() const { return observations_; }

  /// Return the optional estimator applied independently to each row.
  const Robust& robust() const { return robust_; }

  /// Print the keys, measurement data and receiver configuration.
  void print(
      const std::string& s = "",
      const KeyFormatter& formatter = DefaultKeyFormatter) const override {
    Base::print(s, formatter);
    if constexpr (!std::is_empty_v<Epoch<Model>>) epoch_.print();
    if constexpr (!std::is_empty_v<Receiver>) receiver_.print();
    std::cout << "  observations: " << dim() << '\n';
    for (const auto& row : observations_)
      std::cout << "  measured " << row.measured << ", sigma " << row.sigma
                << '\n';
    if (robust_) robust_->print("  robust: ");
  }

  /// Compare the keys, receiver, model and independent observations.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other =
        dynamic_cast<const BatchedMeasurementFactor*>(&expected);
    if (!other || !Base::equals(*other, tol)) return false;
    if constexpr (!std::is_empty_v<Epoch<Model>>) {
      if (!epoch_.equals(other->epoch_, tol)) return false;
    }
    if constexpr (!std::is_empty_v<Receiver>) {
      if (!receiver_.equals(other->receiver_, tol)) return false;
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

  /// Sum losses without constructing a residual vector.
  double error(const Values& values) const override {
    if (observations_.empty()) return 0.0;
    return withValues(
        values,
        [&](const States&... states, const Clocks&... clocks) {
          const Vector3 antenna = receiver_(states..., nullptr);
          const auto clock = epoch_.clock(clocks...);
          return batchedError(observations_, robust_, [&](const auto& row) {
            return residualAt(row, antenna, clock.first, nullptr);
          });
        },
        std::make_index_sequence<widths.size()>{});
  }

  /// Write the whitened rows directly into one Jacobian factor.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (observations_.empty()) return std::make_shared<JacobianFactor>();
    const auto n = static_cast<Eigen::Index>(dim());
    VerticalBlockMatrix Ab{widths, n, true};
    auto b = Ab(widths.size());
    withValues(
        values,
        [&](const States&... states, const Clocks&... clocks) {
          evaluate(
              states..., clocks...,
              [&](Eigen::Index i, double residual) {
                return whitenRow(residual, observations_[i].sigma, robust_,
                                 b(i, 0));
              },
              [&](Eigen::Index i, size_t j, const auto& row) {
                // Keep the known row width when writing to a dynamic block.
                constexpr int width =
                    std::decay_t<decltype(row)>::ColsAtCompileTime;
                assert(width == widths[j]);
                Ab(j).template block<1, width>(i, 0) = row;
              });
        },
        std::make_index_sequence<widths.size()>{});
    return std::make_shared<JacobianFactor>(keys_, std::move(Ab), nullptr);
  }

 private:
  template <class Function, size_t... I>
  decltype(auto) withValues(const Values& values, Function function,
                            std::index_sequence<I...>) const {
    return function(values.at<std::tuple_element_t<I, Variables>>(keys_[I])...);
  }

  // A satellite pair has no clock argument.
  template <class Clock>
  static double residualAt(const Observation<Model>& row,
                           const Vector3& antenna, Clock clock, Matrix13* H) {
    if constexpr (sizeof...(Clocks) == 0) {
      return row.residual(antenna, H);
    } else {
      return row.residual(antenna, clock, H);
    }
  }

  // Both evaluation paths use the same chain rule. The residual writer
  // returns one for raw rows and the row scale for a linearization.
  template <class Residual, class Block>
  void evaluate(const States&... states, const Clocks&... clocks,
                Residual residual, Block block) const {
    typename Receiver::Frame frame;
    const Vector3 antenna = receiver_(states..., &frame);
    const auto [term, coefficients] = epoch_.clock(clocks...);
    const auto n = static_cast<Eigen::Index>(dim());
    for (Eigen::Index i = 0; i < n; ++i) {
      Matrix13 gradient;
      const double error =
          residualAt(observations_[i], antenna, term, &gradient);
      const double scale = residual(i, error);
      size_t j = 0;
      gradient *= scale;
      receiver_.project(gradient, frame,
                        [&](const auto& row) { block(i, j++, row); });
      for (double coefficient : coefficients) {
        block(i, j++, Matrix1::Constant(scale * coefficient));
      }
    }
  }
};

}  // namespace gtsam::gnss
