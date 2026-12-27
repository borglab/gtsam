/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace gtsam::internal {

/// Resolve a value and its derivative block from the same key slot.
template <class T>
auto valueAndJacobian(const Values& values, const KeyVector& keys,
                      OptionalMatrixVecType H, size_t index) {
  return std::pair{values.at<T>(keys.at(index)), H ? &H->at(index) : nullptr};
}

/// Store a one-based key slot so rekey() preserves the Jacobian mapping.
/// Slot zero denotes a constant supplied by the factor.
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

  std::pair<T, OptionalMatrixType> resolve(const Values& values,
                                           const KeyVector& keys,
                                           OptionalMatrixVecType H,
                                           const T& fixed) const {
    if (!slot_) return {fixed, nullptr};
    return valueAndJacobian<T>(values, keys, H, slot_ - 1);
  }

  bool operator==(const OptionalKey& rhs) const { return slot_ == rhs.slot_; }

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
