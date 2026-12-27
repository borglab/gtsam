/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file OptionalKey.h
 * @brief An optional factor input indexed into the factor's own key vector.
 */
#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace gtsam::internal {

/// Resolve a value and its derivative block from the same key slot.
template <class T>
std::pair<T, OptionalMatrixType> valueAndJacobian(const Values& values,
                                                  const KeyVector& keys,
                                                  OptionalMatrixVecType H,
                                                  size_t index) {
  return {values.at<T>(keys.at(index)), H ? &H->at(index) : nullptr};
}

/**
 * An unbound input uses a constant supplied by the factor. Store a one-based
 * slot so rekeying the factor also changes the lookup and Jacobian ordering.
 */
template <class T>
class OptionalKey {
  size_t slot_ = 0;

 public:
  /// Append this parameter after the required state keys during construction.
  void bind(KeyVector& keys, Key key) {
    if (slot_ || std::find(keys.begin(), keys.end(), key) != keys.end()) {
      throw std::invalid_argument("Duplicate factor input");
    }
    keys.push_back(key);
    slot_ = keys.size();
  }

  explicit operator bool() const { return slot_ != 0; }

  /// A constant has no derivative block in the linearized factor.
  std::pair<T, OptionalMatrixType> resolve(const Values& values,
                                           const KeyVector& keys,
                                           OptionalMatrixVecType H,
                                           const T& fixed) const {
    if (!slot_) return {fixed, nullptr};
    return valueAndJacobian<T>(values, keys, H, slot_ - 1);
  }

  bool operator==(const OptionalKey& other) const {
    return slot_ == other.slot_;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_NVP(slot_);
  }
#endif
};

}  // namespace gtsam::internal
