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

  void syncBatch(size_t firstNewKey) {
    noiseModel_ = batch_.noiseModel();
    for (auto it = batch_.begin() + firstNewKey; it != batch_.end(); ++it) {
      if (std::binary_search(begin(), begin() + inputs_, *it))
        throw std::invalid_argument(
            "Observation key overlaps antenna expression");
      keys_.push_back(*it);
    }
  }

 public:
  /// Only expression keys and observation keys enter the graph.
  AntennaExpressionFactor(Batch batch, const Vector3_& antenna)
      : NoiseModelFactor(batch.noiseModel(), antenna.keys()),
        batch_(std::move(batch)),
        antenna_(antenna),
        inputs_(size()) {
    if (!batch_.size()) throw std::invalid_argument("Missing antenna input");
    syncBatch(1);
  }

  /// Append one observation. An ambiguity cannot also be an antenna input.
  template <class... Args>
  void add(Args&&... args) {
    const size_t previousSize = batch_.size();
    batch_.add(std::forward<Args>(args)...);
    syncBatch(previousSize);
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
        H->clear();
        std::map<Key, int> dims;
        antenna_.dims(dims);
        for (Key key : keys_)
          H->emplace_back(0, dims.count(key) ? dims.at(key) : 1);
      }
      return Vector(0);
    }
    std::vector<Matrix> D(H ? inputs_ : 0);
    Values local;
    local.insert(batch_.keys().front(),
                 antenna_.value(values, H ? &D : nullptr));
    for (auto it = batch_.begin() + 1; it != batch_.end(); ++it)
      local.insert(*it, values.at<double>(*it));
    if (!H) return batch_.unwhitenedError(local);

    // Only the antenna block needs the chain rule. NoiseModelFactor handles
    // whitening and robust weights for the complete linearized epoch.
    std::vector<Matrix> blocks;
    Vector residual = batch_.unwhitenedError(local, blocks);
    H->resize(size());
    for (size_t j = 0; j < inputs_; ++j)
      (*H)[j].noalias() = blocks.front() * D[j];
    std::move(blocks.begin() + 1, blocks.end(), H->begin() + inputs_);
    return residual;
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
