/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/DopplerFactor.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/slam/expressions.h>

namespace gtsam::gnss {

/// Bind the first (ECEF position or velocity) input of a clock-eliminating
/// batch to an expression. Remaining keys are scalar observations, including
/// ambiguities. The batch retains its projection and robust weighting rules.
template <class Batch>
class AntennaExpressionFactor final : public NoiseModelFactor {
  Batch batch_;
  Vector3_ antenna_;
  size_t inputs_;
  std::vector<int> widths_;

  Values batchValues(const Values& values, std::vector<Matrix>* H) const {
    Values local;
    local.insert(batch_.keys().front(), antenna_.value(values, H));
    for (size_t i = 1; i < batch_.size(); ++i) {
      Key key = batch_.keys()[i];
      local.insert(key, values.at<double>(key));
    }
    return local;
  }

 public:
  /// The batch's first key is local to the batch. Only expression keys and
  /// observation keys are exposed to the optimizer.
  AntennaExpressionFactor(Batch batch, const Vector3_& antenna)
      : batch_(std::move(batch)), antenna_(antenna) {
    if (batch_.size() == 0)
      throw std::invalid_argument("Missing antenna input");
    std::map<Key, int> dims;
    antenna_.dims(dims);
    for (auto [key, width] : dims) {
      keys_.push_back(key);
      widths_.push_back(width);
    }
    inputs_ = keys_.size();
    syncKeys();
  }

 private:
  void syncKeys() {
    const size_t firstNew = 1 + keys_.size() - inputs_;
    for (auto it = batch_.begin() + firstNew; it != batch_.end(); ++it) {
      if (std::binary_search(keys_.begin(), keys_.begin() + inputs_, *it))
        throw std::invalid_argument(
            "Observation key overlaps antenna expression");
      keys_.push_back(*it);
    }
    widths_.resize(keys_.size(), 1);
    noiseModel_ = batch_.noiseModel();
  }

 public:
  /// Append a satellite using the underlying batch's add signature.
  template <class... Args>
  void add(Args&&... args) {
    batch_.add(std::forward<Args>(args)...);
    syncKeys();
  }

  bool equals(const NonlinearFactor& other, double tol = 1e-9) const override {
    const auto* rhs = dynamic_cast<const AntennaExpressionFactor*>(&other);
    return rhs && antenna_.root() == rhs->antenna_.root() &&
           batch_.equals(rhs->batch_, tol);
  }

  size_t dim() const override { return batch_.dim(); }
  /// Read the original satellite observations.
  const auto& epoch() const { return batch_.epoch(); }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<AntennaExpressionFactor>(*this);
  }

  using NoiseModelFactor::unwhitenedError;
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    if (!dim()) {
      if (H) {
        H->resize(size());
        for (size_t i = 0; i < size(); ++i) (*H)[i].resize(0, widths_[i]);
      }
      return Vector(0);
    }
    if (!H) return batch_.unwhitenedError(batchValues(values, nullptr));
    std::vector<Matrix> D(inputs_), blocks;
    Vector residual = batch_.unwhitenedError(batchValues(values, &D), blocks);
    H->resize(size());
    for (size_t j = 0; j < inputs_; ++j) (*H)[j].noalias() = blocks[0] * D[j];
    for (size_t j = 1; j < blocks.size(); ++j)
      (*H)[inputs_ + j - 1] = std::move(blocks[j]);
    return residual;
  }

  double error(const Values& values) const override {
    return dim() ? batch_.error(batchValues(values, nullptr)) : 0.0;
  }

  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    if (!dim()) return std::make_shared<JacobianFactor>();
    std::vector<Matrix> D(inputs_);
    auto linear = std::dynamic_pointer_cast<JacobianFactor>(
        batch_.linearize(batchValues(values, &D)));
    if (!linear) throw std::logic_error("Expected a GNSS Jacobian factor");
    // Chain the antenna block after the batch has applied its row weights.
    VerticalBlockMatrix Ab(widths_, linear->rows(), true);
    for (size_t i = 0; i < inputs_; ++i)
      Ab(i).noalias() = linear->getA(linear->begin()) * D[i];
    Ab.range(inputs_, size() + 1) =
        linear->matrixObject().range(1, batch_.size() + 1);
    return std::make_shared<JacobianFactor>(keys_, std::move(Ab),
                                            linear->get_model());
  }
};

/// Build a range or phase batch with a fixed body-frame offset (m).
template <class ArmBatch, class... Args>
ArmBatch positionBatch(Key pose, const Point3& arm, Args&&... args) {
  return ArmBatch(pose, LeverArm(arm), std::forward<Args>(args)...);
}

/// Estimate a body-frame offset (m) from an ECEF body pose.
template <class ArmBatch, class... Args>
auto positionBatch(Key pose, Key arm, Args&&... args) {
  using Batch = typename ArmBatch::AntennaBatch;
  return AntennaExpressionFactor<Batch>(
      Batch(pose, std::forward<Args>(args)...),
      transformFrom(Pose3_(pose), Point3_(arm)));
}

/// Build a Doppler batch with a fixed body-frame offset (m) and body rate
/// (rad/s).
template <class... Args>
auto dopplerBatch(Key pose, Key velocity, const Point3& arm,
                  const Vector3& omega, Args&&... args) {
  return SingleDifferenceDopplerFactorArm(pose, velocity, LeverArm(arm, omega),
                                          std::forward<Args>(args)...);
}

/// Estimate a body-frame offset (m) from ECEF states and body rate (rad/s).
template <class... Args>
auto dopplerBatch(Key pose, Key velocity, Key arm, const Vector3& omega,
                  Args&&... args) {
  auto antenna =
      Vector3_(velocity) +
      rotate(rotation(Pose3_(pose)), cross(Point3_(omega), Point3_(arm)));
  return AntennaExpressionFactor<SingleDifferenceDopplerFactor>(
      SingleDifferenceDopplerFactor(velocity, std::forward<Args>(args)...),
      antenna);
}

}  // namespace gtsam::gnss
