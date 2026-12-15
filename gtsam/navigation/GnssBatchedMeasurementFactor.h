/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssBatchedMeasurementFactor.h
 * Independent GNSS observations sharing a receiver and clock at one epoch.
 */
#pragma once

#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>

#include <array>
#include <iostream>
#include <utility>
#include <vector>

namespace gtsam::gnss {

/**
 * Connect a stored measurement record to its unwhitened model.
 *
 * A specialization names the record type Measurement and provides model()
 * to build the corresponding model from one record. The standard deviation
 * stays in the record, separate from the range equation.
 */
template <class Model>
struct BatchTraits;

/**
 * Evaluate independent satellite observations with a shared receiver and clock.
 *
 * The first key holds a point or body pose and the second a clock bias in
 * seconds. Each observation supplies one scalar residual. All rows use the
 * same antenna position and receiver Jacobian, computed once per evaluation.
 *
 * The factor stores the original measurement vector. error() sums the losses
 * without constructing a residual vector. linearize() writes the whitened
 * rows directly into one JacobianFactor. Each row uses its own standard
 * deviation and, when supplied, its own weight from the shared robust loss.
 *
 * @tparam Model A callable with one clock variable after the antenna position.
 * @tparam Receiver PointReceiver or PoseReceiver, defining the first key.
 */
template <class Model, class Receiver>
class BatchedMeasurementFactor : public NonlinearFactor {
 protected:
  using Base = NonlinearFactor;
  using State = typename Receiver::State;
  using Measurement = typename BatchTraits<Model>::Measurement;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;
  static constexpr int kDim = traits<State>::dimension;
  using ReceiverJacobian = Eigen::Matrix<double, 3, kDim>;

  static_assert(std::is_same_v<typename Model::Variables, std::tuple<double>>,
                "Each row must share just the receiver and clock keys.");

  Receiver receiver_;
  std::vector<Measurement> measurements_;
  Robust robust_;

  BatchedMeasurementFactor() = default;

  BatchedMeasurementFactor(Key stateKey, Key clockKey,
                           std::vector<Measurement> measurements,
                           const Robust& robust, const Receiver& receiver = {})
      : Base(KeyVector{stateKey, clockKey}),
        receiver_(receiver),
        measurements_(std::move(measurements)),
        robust_(robust) {}

  /// Evaluate unwhitened rows in insertion order with optional Jacobian blocks.
  Vector evaluateRows(const State& state, double clock, Matrix* Hstate,
                      Matrix* Hclock) const {
    const auto n = static_cast<Eigen::Index>(dim());
    Vector errors(n);
    if (Hstate) Hstate->resize(n, kDim);
    if (Hclock) Hclock->resize(n, 1);
    ReceiverJacobian Hreceiver;
    const Point3 antenna = receiver_(state, Hstate ? &Hreceiver : nullptr);
    for (Eigen::Index i = 0; i < n; ++i) {
      const Model model = BatchTraits<Model>::model(measurements_[i]);
      Matrix13 gradient;
      Matrix1 derivative;
      errors(i) = model(antenna, clock, Hstate ? &gradient : nullptr,
                        Hclock ? &derivative : nullptr);
      if (Hstate) {
        Hstate->row(i) = receiverJacobian<Receiver>(gradient, Hreceiver);
      }
      if (Hclock) (*Hclock)(i, 0) = derivative(0, 0);
    }
    return errors;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Store the nonlinear base and the original flat measurement fields.
  template <class Archive, class Derived>
  static void serializeBatch(Archive& ar, Derived& factor) {
    using boost::serialization::make_nvp;
    ar& make_nvp("Base", boost::serialization::base_object<Base>(factor));
    if constexpr (std::is_same_v<Receiver, PoseReceiver>) {
      ar& make_nvp("bL_", factor.receiver_.arm.b);
      ar& make_nvp("ecef_T_nav_", factor.receiver_.arm.ecef_T_nav);
    }
    ar& make_nvp("measurements_", factor.measurements_);
    ar& make_nvp("robust_", factor.robust_);
  }
#endif

 public:
  /// Append one satellite observation to this epoch.
  void add(const Measurement& measurement) {
    measurements_.push_back(measurement);
  }

  /// Return the number of satellite observations.
  size_t dim() const override { return measurements_.size(); }

  /// Return the measurements in residual order.
  const std::vector<Measurement>& measurements() const { return measurements_; }

  /// Return the optional estimator applied independently to each row.
  const Robust& robust() const { return robust_; }

  /// Print the keys, measurements, antenna geometry and robust estimator.
  void print(
      const std::string& s = "",
      const KeyFormatter& keyFormatter = DefaultKeyFormatter) const override {
    Base::print(s, keyFormatter);
    std::cout << "  measurements: " << dim() << '\n';
    for (const auto& row : measurements_) row.print();
    if constexpr (std::is_same_v<Receiver, PoseReceiver>) {
      const auto& arm = receiver_.arm;
      gtsam::print(Vector(arm.b), "lever arm (body frame meters): ");
      if (arm.ecef_T_nav) arm.ecef_T_nav->print("ecef_T_nav: ");
    }
    if (robust_) robust_->print("  robust: ");
  }

  /// Compare keys, receiver geometry, observations and noise.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* other =
        dynamic_cast<const BatchedMeasurementFactor*>(&expected);
    if (!other || !Base::equals(*other, tol)) return false;
    if constexpr (std::is_same_v<Receiver, PoseReceiver>) {
      if (!receiver_.arm.equals(other->receiver_.arm, tol)) return false;
    }
    return measurementsEqual(measurements_, other->measurements_, tol) &&
           robustEquals(robust_, other->robust_, tol);
  }

  /// Sum the independent negative log likelihoods for this epoch.
  double error(const Values& values) const override {
    if (measurements_.empty()) return 0.0;
    const Point3 antenna = receiver_(values.at<State>(keys_[0]), nullptr);
    const double clock = values.at<double>(keys_[1]);
    return batchedError(measurements_, robust_, [&](const Measurement& row) {
      return BatchTraits<Model>::model(row)(antenna, clock, {}, {});
    });
  }

  /// Assemble one whitened Jacobian factor, with one row per satellite.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (measurements_.empty()) return std::make_shared<JacobianFactor>();
    ReceiverJacobian Hreceiver;
    const Point3 antenna = receiver_(values.at<State>(keys_[0]), Hreceiver);
    const double clock = values.at<double>(keys_[1]);
    const auto n = static_cast<Eigen::Index>(dim());
    VerticalBlockMatrix Ab{std::array{kDim, 1}, n, true};
    auto position = Ab(0), bias = Ab(1), b = Ab(2);
    for (Eigen::Index i = 0; i < n; ++i) {
      const auto& row = measurements_[i];
      Matrix13 gradient;
      Matrix1 derivative;
      const Model model = BatchTraits<Model>::model(row);
      const double residual = model(antenna, clock, gradient, derivative);
      const double scale = whitenRow(residual, row.sigma, robust_, b(i, 0));
      gradient *= scale;
      position.row(i) = receiverJacobian<Receiver>(gradient, Hreceiver);
      bias(i, 0) = scale * derivative(0, 0);
    }
    return std::make_shared<JacobianFactor>(keys_, std::move(Ab), nullptr);
  }
};

}  // namespace gtsam::gnss
