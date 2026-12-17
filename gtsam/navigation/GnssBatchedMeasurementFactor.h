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

/// The first keys describe an ECEF position or velocity, or the body states
/// needed to compute them. Epoch<Model> supplies the remaining clock keys.
template <class Model, bool Arm = false,
          class States = std::conditional_t<
              Arm, typename Epoch<Model>::ArmStates, std::tuple<Vector3>>,
          class Clocks = typename Epoch<Model>::Clocks>
class BatchedMeasurementFactor;

/// Expand the state and clock signatures into one typed evaluation.
template <class Model, bool Arm, class... States, class... Clocks>
class BatchedMeasurementFactor<Model, Arm, std::tuple<States...>,
                               std::tuple<Clocks...>>
    : public NonlinearFactor, protected ArmStorage<Arm> {
 protected:
  using Base = NonlinearFactor;
  using Input = typename Epoch<Model>::Input;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;
  using Variables = std::tuple<States..., Clocks...>;
  inline static constexpr std::array<int, sizeof...(States) + sizeof...(Clocks)>
      widths{traits<States>::dimension..., traits<Clocks>::dimension...};

  using Row = Observation<Model>;
  std::vector<Row> observations_;
  Epoch<Model> epoch_;
  Robust robust_;

  BatchedMeasurementFactor() = default;

  BatchedMeasurementFactor(const std::array<Key, widths.size()>& keys,
                           std::vector<Input> observations,
                           const Robust& robust,
                           const ArmStorage<Arm>& storage = {},
                           const Epoch<Model>& epoch = {})
      : Base(KeyVector(keys.begin(), keys.end())),
        ArmStorage<Arm>(storage),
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
    if constexpr (Arm) epoch_.prepare(row, this->arm_);
  }

  Vector3 antennaState(const States&... states) const {
    if constexpr (Arm)
      return this->arm_(states...);
    else
      return Vector3(states...);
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
      const Vector3 antenna = antennaState(states...);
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
    evaluate(states..., clocks..., store, block, blocks[0] != nullptr);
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
    if constexpr (Arm) this->arm_.print();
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
    if constexpr (Arm) {
      if (!this->arm_.equals(other->arm_, tol)) return false;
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
          const Vector3 antenna = antennaState(states...);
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

  // Both evaluation paths share this loop. The residual writer returns one
  // for raw rows and the whitening scale for a linearization.
  template <class Residual, class Block>
  void evaluate(const States&... states, const Clocks&... clocks,
                Residual residual, Block block, bool needPose = true) const {
    const auto clock = epoch_.clock(clocks...);
    const auto rows = [&](const Vector3& antenna, const auto& writeState) {
      const auto n = static_cast<Eigen::Index>(dim());
      for (Eigen::Index i = 0; i < n; ++i) {
        Matrix13 gradient;
        const double error =
            residualAt(observations_[i], antenna, clock.first, &gradient);
        const double scale = residual(i, error);
        gradient *= scale;
        writeState(i, gradient);
        size_t j = sizeof...(States);
        for (double coefficient : clock.second) {
          block(i, j++, Matrix1::Constant(scale * coefficient));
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
    const Point3 p = this->arm_(pose, &Dpose);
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

}  // namespace gtsam::gnss
