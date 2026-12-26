/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/expressions.h>

#include <optional>

namespace gtsam::internal {

/// Keep the expression graph and its block layout, never a value or derivative.
/// The factory must own its captures. A cloned factor can outlive its source.
template <class T>
class SensorExpression {
  struct Model : Expression<T> {
    KeyVector keys;
    FastVector<int> widths;

    Model(const Expression<T>& expression, const KeyVector& order)
        : Expression<T>(expression), keys(order) {
      std::map<Key, int> dims;
      this->dims(dims);
      for (Key key : keys) widths.push_back(dims.at(key));
    }

    T evaluate(const Values& values, OptionalMatrixVecType H) const {
      if (!H) return this->value(values);
      H->resize(keys.size());
      return this->valueAndDerivatives(values, keys, widths, *H);
    }
  };

  mutable std::shared_ptr<const Model> model_;

 public:
  SensorExpression() = default;
  SensorExpression(const SensorExpression& other)
      : model_(std::atomic_load(&other.model_)) {}
  SensorExpression& operator=(const SensorExpression& other) {
    std::atomic_store(&model_, std::atomic_load(&other.model_));
    return *this;
  }

  template <class Build>
  T evaluate(const Values& values, const KeyVector& keys,
             OptionalMatrixVecType H, Build build) const {
    auto model = std::atomic_load(&model_);
    if (!model || model->keys != keys) {
      model = std::make_shared<const Model>(build(), keys);
      std::atomic_store(&model_, model);
    }
    return model->evaluate(values, H);
  }
};

/// Project a landmark through the estimated camera pose and intrinsics.
/// The projection supplies only its local derivatives. Expression applies
/// the pose composition and places all blocks in factor order.
template <class Error, class Point, class Pose, class Calibration,
          class Project>
Expression<Error> cameraExpression(
    const KeyVector& keys, const std::optional<Pose>& mount,
    const std::shared_ptr<Calibration>& calibration, Project project) {
  Expression<Pose> sensor(keys[0]);
  if (keys.size() > (calibration ? 2u : 3u))
    sensor = compose(sensor, Expression<Pose>(keys.back()));
  else if (mount)
    sensor = compose(sensor, Expression<Pose>(*mount));
  const auto K = calibration ? Expression<Calibration>(*calibration)
                             : Expression<Calibration>(keys[2]);
  const Expression<Error> residual(
      [project](const Pose& pose, const Point& point,
                const Calibration& intrinsics, auto Dpose, auto Dpoint,
                auto Dcal) -> Error {
        Matrix A, B, C;
        const auto error =
            project(pose, point, intrinsics, Dpose ? &A : nullptr,
                    Dpoint ? &B : nullptr, Dcal ? &C : nullptr);
        if (Dpose) *Dpose = A;
        if (Dpoint) *Dpoint = B;
        if (Dcal) *Dcal = C;
        return error;
      },
      sensor, Expression<Point>(keys[1]), K);
  return residual;
}

/// Fixed mounts keep the native analytic projection path.
template <class Pose, class Predict>
auto mountedError(const Pose& body, const Pose* mount, OptionalMatrixType Hbody,
                  Predict predict) {
  if (!mount) return predict(body, Hbody);
  Matrix Dbody;
  const Pose sensor = body.compose(*mount, Hbody ? &Dbody : nullptr);
  auto error = predict(sensor, Hbody);
  if (Hbody) *Hbody *= Dbody;
  return error;
}

}  // namespace gtsam::internal
