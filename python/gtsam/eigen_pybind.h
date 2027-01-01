/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file eigen_pybind.h
 * @brief Direct conversion between NumPy arrays and Eigen vectors and matrices
 *
 * To convert a vector, pybind11 creates two or three NumPy arrays, which takes
 * longer than most functions of GTSAM. DirectEigenCaster copies the numbers
 * itself. It accepts the same arguments as the caster of pybind11, and returns
 * equal arrays.
 *
 * All files of a module have to use the same caster for a type, so both module
 * templates include this header.
 */

#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <pybind11/eigen.h>

#include <algorithm>
#include <cstring>
#include <type_traits>
#include <utility>

namespace pybind11 {
namespace detail {

/// Returns whether `source` is an array of doubles in the byte order of C++.
inline bool isArrayOfDoubles(handle source) {
  if (!isinstance<array>(source)) return false;
  const dtype type = reinterpret_borrow<array>(source).dtype();
  return type.num() == npy_api::NPY_DOUBLE_ && type.byteorder() == '=';
}

/// Converts an Eigen vector or matrix of doubles from and to a NumPy array.
template <typename EigenType>
struct DirectEigenCaster {
  using Type = EigenType;
  using props = EigenProps<Type>;
  static_assert(!Type::IsRowMajor, "Only for vectors or column-major matrices");

  static constexpr auto name = props::descriptor;
  template <typename T>
  using cast_op_type = movable_cast_op_type<T>;

  operator Type*() { return &value_; }
  operator Type&() { return value_; }
  operator Type&&() && { return std::move(value_); }

  bool load(handle source, bool convert) {
    return copyArray(source) || convertArray(source, convert);
  }

  static handle cast(Type&& result, return_value_policy, handle) {
    // Give a large matrix to NumPy instead of copying it.
    if (!props::fixed && result.size() > 1000)
      return eigen_encapsulate<props>(new Type(std::move(result)));
    return newArray(result);
  }
  static handle cast(const Type&& result, return_value_policy, handle) {
    const handle values = newArray(result);
    array_proxy(values.ptr())->flags &= ~npy_api::NPY_ARRAY_WRITEABLE_;
    return values;
  }
  static handle cast(Type& result, return_value_policy policy, handle parent) {
    return castReference(result, policy, parent);
  }
  static handle cast(const Type& result, return_value_policy policy,
                     handle parent) {
    return castReference(result, policy, parent);
  }
  static handle cast(Type* result, return_value_policy policy, handle parent) {
    return castPointer(result, policy, parent);
  }
  static handle cast(const Type* result, return_value_policy policy,
                     handle parent) {
    return castPointer(result, policy, parent);
  }

 protected:
  Type value_;

 private:
  /// Copies an array of doubles with the right shape, which is the usual case.
  bool copyArray(handle source) {
    if (!isArrayOfDoubles(source)) return false;
    const auto values = reinterpret_borrow<array_t<double>>(source);
    if (!(values.flags() & npy_api::NPY_ARRAY_ALIGNED_)) return false;
    if (values.ndim() != (props::vector ? 1 : 2)) return false;
    const ssize_t rows = values.shape(0);
    const ssize_t cols = props::vector ? 1 : values.shape(1);
    if (props::fixed_rows && rows != props::rows) return false;
    if (props::fixed_cols && cols != props::cols) return false;

    value_.resize(rows, cols);
    if (values.flags() & array::f_style) {
      std::copy_n(values.data(), values.size(), value_.data());
    } else if constexpr (props::vector) {
      const auto x = values.template unchecked<1>();
      for (ssize_t i = 0; i < rows; ++i) value_(i) = x(i);
    } else {
      const auto A = values.template unchecked<2>();
      for (ssize_t j = 0; j < cols; ++j)
        for (ssize_t i = 0; i < rows; ++i) value_(i, j) = A(i, j);
    }
    return true;
  }

  /// Lets NumPy convert anything else that fits, such as a list.
  bool convertArray(handle source, bool convert) {
    if (!convert && !isinstance<array_t<double>>(source)) return false;
    auto values = array::ensure(source);
    if (!values) return false;
    const auto fits = props::conformable(values);
    if (!fits) return false;

    value_.resize(fits.rows, fits.cols);
    auto target = reinterpret_steal<array>(viewOf(value_, none()));
    if (values.ndim() == 1) {
      target = target.squeeze();
    } else if (target.ndim() == 1) {
      values = values.squeeze();
    }
    if (npy_api::get().PyArray_CopyInto_(target.ptr(), values.ptr()) < 0) {
      PyErr_Clear();
      return false;
    }
    return true;
  }

  /// Creates an array with the shape of `value`, around `data` if it is given.
  static array createArray(const Type& value, const double* data, int flags) {
    const auto& api = npy_api::get();
    const Py_intptr_t shape[] = {value.rows(), value.cols()};
    auto values = reinterpret_steal<array>(api.PyArray_NewFromDescr_(
        api.PyArray_Type_, dtype::of<double>().release().ptr(),
        props::vector ? 1 : 2, shape, nullptr, const_cast<double*>(data),
        array::f_style | flags, nullptr));
    if (!values) throw error_already_set();
    return values;
  }

  /// Returns an array with a copy of the numbers.
  static handle newArray(const Type& value) {
    array values = createArray(value, nullptr, 0);
    std::copy_n(value.data(), value.size(),
                static_cast<double*>(values.mutable_data()));
    return values.release();
  }

  /// Returns an array that shares the numbers with `value`, and keeps `parent`.
  template <typename CType>
  static handle viewOf(CType& value, handle parent) {
    constexpr int kFlags =
        std::is_const_v<CType> ? 0 : npy_api::NPY_ARRAY_WRITEABLE_;
    array values = createArray(value, value.data(), kFlags);
    // For empty Eigen objects data() may be null, so NumPy allocates a
    // writable array regardless of the flags passed to createArray.
    if constexpr (std::is_const_v<CType>) {
      array_proxy(values.ptr())->flags &= ~npy_api::NPY_ARRAY_WRITEABLE_;
    }
    if (npy_api::get().PyArray_SetBaseObject_(values.ptr(),
                                             parent.inc_ref().ptr()) < 0) {
      throw error_already_set();
    }
    return values.release();
  }

  template <typename CType>
  static handle castReference(CType& result, return_value_policy policy,
                              handle parent) {
    switch (policy) {
      case return_value_policy::reference:
        return viewOf(result, none());
      case return_value_policy::reference_internal:
        // Without an object to keep alive, only a copy is safe.
        return parent ? viewOf(result, parent) : newArray(result);
      default:
        return newArray(result);
    }
  }

  template <typename CType>
  static handle castPointer(CType* result, return_value_policy policy,
                            handle parent) {
    if (!result) return none().release();
    switch (policy) {
      case return_value_policy::automatic:
      case return_value_policy::take_ownership:
        return eigen_encapsulate<props>(result);
      case return_value_policy::automatic_reference:
        return viewOf(*result, none());
      default:
        return castReference(*result, policy, parent);
    }
  }
};

/// Copies `value` to an array that the caller passed for it, if the shape fits.
template <typename Type>
void copyToArray(const Type& value, handle target) {
  if (!isArrayOfDoubles(target)) return;
  auto values = reinterpret_borrow<array>(target);
  if (!values.writeable() || values.ndim() != 2) return;
  if (values.shape(0) != value.rows() || values.shape(1) != value.cols()) return;
  // NumPy permits byte strides and offsets that are not aligned for doubles.
  auto* data = static_cast<char*>(values.mutable_data());
  const auto* strides = values.strides();
  for (ssize_t j = 0; j < value.cols(); ++j) {
    for (ssize_t i = 0; i < value.rows(); ++i) {
      std::memcpy(data + i * strides[0] + j * strides[1], &value(i, j),
                  sizeof(double));
    }
  }
}

// The types of fixed size in the interface files. Any other size still works,
// but with the caster of pybind11.
#define GTSAM_DIRECT_EIGEN_CASTER(TYPE) \
  template <>                           \
  struct type_caster<gtsam::TYPE> : DirectEigenCaster<gtsam::TYPE> {}

GTSAM_DIRECT_EIGEN_CASTER(Vector1);
GTSAM_DIRECT_EIGEN_CASTER(Vector2);
GTSAM_DIRECT_EIGEN_CASTER(Vector3);
GTSAM_DIRECT_EIGEN_CASTER(Vector4);
GTSAM_DIRECT_EIGEN_CASTER(Vector5);
GTSAM_DIRECT_EIGEN_CASTER(Vector6);
GTSAM_DIRECT_EIGEN_CASTER(Vector7);
GTSAM_DIRECT_EIGEN_CASTER(Vector9);
GTSAM_DIRECT_EIGEN_CASTER(Vector10);
GTSAM_DIRECT_EIGEN_CASTER(Vector15);
GTSAM_DIRECT_EIGEN_CASTER(Matrix2);
GTSAM_DIRECT_EIGEN_CASTER(Matrix3);
GTSAM_DIRECT_EIGEN_CASTER(Matrix4);
GTSAM_DIRECT_EIGEN_CASTER(Matrix5);
GTSAM_DIRECT_EIGEN_CASTER(Matrix6);
GTSAM_DIRECT_EIGEN_CASTER(Matrix7);
GTSAM_DIRECT_EIGEN_CASTER(Matrix9);

#undef GTSAM_DIRECT_EIGEN_CASTER

}  // namespace detail
}  // namespace pybind11
