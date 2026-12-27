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

namespace gtsam::internal {

/// Return the Jacobian block for a zero-based key index, if requested.
inline OptionalMatrixType jacobian(OptionalMatrixVecType H, size_t index) {
  return H ? &(*H)[index] : nullptr;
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
    keys.push_back(key);
    slot_ = keys.size();
  }

  explicit operator bool() const { return slot_ != 0; }

  T valueOr(const Values& values, const KeyVector& keys, const T& fixed) const {
    return slot_ ? values.at<T>(keys[slot_ - 1]) : fixed;
  }

  OptionalMatrixType jacobian(OptionalMatrixVecType H) const {
    return slot_ ? internal::jacobian(H, slot_ - 1) : nullptr;
  }

  bool operator==(const OptionalKey& other) const { return slot_ == other.slot_; }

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
