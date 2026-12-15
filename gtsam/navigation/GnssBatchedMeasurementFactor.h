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
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <array>
#include <cassert>
#include <iostream>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace gtsam::gnss {

/**
 * Per-model interface between a stored observation and an independent batch.
 *
 * Measurement names the stored row. Clocks lists its receiver clock variables.
 * clock() computes the shared clock input and the residual derivatives
 * with respect to the clock keys once per epoch. residual() evaluates one
 * row with an optional antenna derivative.
 * Traits and receivers with stored parameters supply print() and equals().
 */
template <class Model>
struct BatchTraits;

/**
 * Independent scalar observations of the same antenna position or velocity.
 *
 * Receiver::States supplies the leading keys. BatchTraits<Model>::Clocks
 * appends the clock keys. Each evaluation reads these values once and
 * computes the antenna coordinates and clock term shared by the rows.
 * A batch owns one observation vector. Each row retains its own standard
 * deviation and optional robust weight.
 *
 * @tparam Model The observation model supplying the batch traits.
 * @tparam Receiver Maps graph variables to antenna coordinates in ECEF.
 * @tparam States Tuple of receiver variable types in key order.
 * @tparam Clocks Tuple of clock bias types following the receiver variables.
 */
template <class Model, class Receiver, class States = typename Receiver::States,
          class Clocks = typename BatchTraits<Model>::Clocks>
class BatchedMeasurementFactor;

/// Expand the receiver and clock signatures into one typed evaluation.
template <class Model, class Receiver, class... States, class... Clocks>
class BatchedMeasurementFactor<Model, Receiver, std::tuple<States...>,
                               std::tuple<Clocks...>> : public NonlinearFactor {
 protected:
  using Base = NonlinearFactor;
  using Traits = BatchTraits<Model>;
  using Measurement = typename Traits::Measurement;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;
  using Variables = std::tuple<States..., Clocks...>;
  inline static constexpr std::array<int, sizeof...(States) + sizeof...(Clocks)>
      widths{traits<States>::dimension..., traits<Clocks>::dimension...};

  Receiver receiver_;
  Traits model_;
  std::vector<Measurement> measurements_;
  Robust robust_;

  BatchedMeasurementFactor() = default;

  BatchedMeasurementFactor(const std::array<Key, widths.size()>& keys,
                           std::vector<Measurement> measurements,
                           const Robust& robust, const Receiver& receiver = {},
                           const Traits& model = {})
      : Base(KeyVector(keys.begin(), keys.end())),
        receiver_(receiver),
        model_(model),
        measurements_(std::move(measurements)),
        robust_(robust) {}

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
    const bool derivatives =
        ((Hstates != nullptr) || ...) || ((Hclocks != nullptr) || ...);
    evaluate(
        states..., clocks..., derivatives,
        [&](Eigen::Index i, double error) {
          errors(i) = error;
          return 1.0;
        },
        [&](Eigen::Index i, size_t j, const auto& row) {
          if (blocks[j]) blocks[j]->row(i) = row;
        });
    return errors;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Preserve the direct archive relationship to NonlinearFactor.
  template <class Archive, class Derived>
  static void serializeBase(Archive& ar, Derived& factor) {
    ar& boost::serialization::make_nvp(
        "Base", boost::serialization::base_object<Base>(factor));
  }
#endif

 public:
  /// Append an observation to the same receiver epoch.
  void add(const Measurement& measurement) {
    measurements_.push_back(measurement);
  }

  /// Return the number of observations.
  size_t dim() const override { return measurements_.size(); }

  /// Return the measurements in residual order.
  const std::vector<Measurement>& measurements() const { return measurements_; }

  /// Return the optional estimator applied independently to each row.
  const Robust& robust() const { return robust_; }

  /// Print the keys, measurement data and receiver configuration.
  void print(
      const std::string& s = "",
      const KeyFormatter& formatter = DefaultKeyFormatter) const override {
    Base::print(s, formatter);
    if constexpr (!std::is_empty_v<Traits>) model_.print();
    if constexpr (!std::is_empty_v<Receiver>) receiver_.print();
    std::cout << "  measurements: " << dim() << '\n';
    for (const auto& row : measurements_) row.print();
    if (robust_) robust_->print("  robust: ");
  }

  /// Compare the keys, receiver, model and independent observations.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other =
        dynamic_cast<const BatchedMeasurementFactor*>(&expected);
    if (!other || !Base::equals(*other, tol)) return false;
    if constexpr (!std::is_empty_v<Traits>) {
      if (!model_.equals(other->model_, tol)) return false;
    }
    if constexpr (!std::is_empty_v<Receiver>) {
      if (!receiver_.equals(other->receiver_, tol)) return false;
    }
    return measurementsEqual(measurements_, other->measurements_, tol) &&
           robustEquals(robust_, other->robust_, tol);
  }

  /// Sum losses without constructing a residual vector.
  double error(const Values& values) const override {
    if (measurements_.empty()) return 0.0;
    return withValues(
        values,
        [&](const States&... states, const Clocks&... clocks) {
          const Vector3 antenna = receiver_(states..., nullptr);
          const auto clock = model_.clock(clocks...);
          return batchedError(
              measurements_, robust_, [&](const Measurement& row) {
                return model_.residual(row, antenna, clock.first, nullptr);
              });
        },
        std::make_index_sequence<widths.size()>{});
  }

  /// Write the whitened rows directly into one Jacobian factor.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (measurements_.empty()) return std::make_shared<JacobianFactor>();
    const auto n = static_cast<Eigen::Index>(dim());
    VerticalBlockMatrix Ab{widths, n, true};
    auto b = Ab(widths.size());
    withValues(
        values,
        [&](const States&... states, const Clocks&... clocks) {
          evaluate(
              states..., clocks..., true,
              [&](Eigen::Index i, double residual) {
                return whitenRow(residual, measurements_[i].sigma, robust_,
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

  // Both evaluation paths use the same chain rule. The residual writer
  // returns one for raw rows and the row scale for a linearization.
  template <class Residual, class Block>
  void evaluate(const States&... states, const Clocks&... clocks,
                bool derivatives, Residual residual, Block block) const {
    typename Receiver::Frame frame;
    const Vector3 antenna =
        receiver_(states..., derivatives ? &frame : nullptr);
    const auto [term, coefficients] = model_.clock(clocks...);
    const auto n = static_cast<Eigen::Index>(measurements_.size());
    for (Eigen::Index i = 0; i < n; ++i) {
      Matrix13 gradient;
      const double error = model_.residual(measurements_[i], antenna, term,
                                           derivatives ? &gradient : nullptr);
      const double scale = residual(i, error);
      if (!derivatives) continue;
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
