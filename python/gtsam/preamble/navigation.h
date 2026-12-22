/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415. All Rights Reserved. See LICENSE.
 * -------------------------------------------------------------------------- */

#include <gtsam/navigation/ChebyshevScenario.h>
#include <pybind11/stl.h>

#include <cmath>

/* Please refer to:
 * https://pybind11.readthedocs.io/en/stable/advanced/cast/stl.html
 * These are required to save one copy operation on Python calls.
 *
 * NOTES
 * =================
 *
 * `PYBIND11_MAKE_OPAQUE` will mark the type as "opaque" for the pybind11
 * automatic STL binding, such that the raw objects can be accessed in Python.
 * Without this they will be automatically converted to a Python object, and all
 * mutations on Python side will not be reflected on C++.
 */

// TODO(fan): This is to fix the Argument-dependent lookup (ADL) of std::pair.
// We should find a way to NOT do this.
namespace std {
using gtsam::operator<<;
}

#include "python/gtsam/preamble/arg_policies.h"

namespace pybind11::detail {

// Validate timestamps before insertion. A NaN key can compare equivalent to
// any existing key in std::map and disappear before the scenario sees it.
template <>
struct type_caster<gtsam::NavStateSequence>
    : map_caster<gtsam::NavStateSequence, double, gtsam::NavState> {
  bool load(handle source, bool convert) {
    if (!isinstance<dict>(source)) {
      if (!convert || !PyMapping_Check(source.ptr())) return false;
      const auto items = getattr(source, "items", none());
      if (!PyCallable_Check(items.ptr())) return false;
      return load(dict(items()), convert);
    }

    value.clear();
    for (const auto& item : reinterpret_borrow<dict>(source)) {
      key_conv key;
      value_conv state;
      if (!key.load(item.first, convert) || !state.load(item.second, convert)) {
        return false;
      }
      const double time = cast_op<double>(key);
      if (!std::isfinite(time)) {
        throw value_error("Expected finite navigation timestamps");
      }
      if (!value.emplace(time, cast_op<const gtsam::NavState&>(state)).second) {
        throw value_error("Expected distinct navigation timestamps");
      }
    }
    return true;
  }
};

}  // namespace pybind11::detail
