/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file pybind_eigen.h
 * @brief Direct conversion between NumPy arrays and Eigen vectors and matrices
 *
 * To convert a vector, pybind11 creates two or three NumPy arrays, which takes
 * longer than many of the functions that it calls. DirectEigenCaster copies the
 * numbers itself. It accepts the same arguments and returns equal arrays.
 *
 * To use it, include this header in the module template, and list the types of
 * the interface. All others still use the caster of pybind11.
 *
 *     GTWRAP_DIRECT_EIGEN_CASTER(Eigen::MatrixXd);
 *     GTWRAP_DIRECT_EIGEN_CASTER(Eigen::Matrix<double, 6, 1>);
 */

#pragma once

#include <pybind11/eigen.h>

#include <algorithm>
#include <type_traits>
#include <utility>

PYBIND11_NAMESPACE_BEGIN(PYBIND11_NAMESPACE)
PYBIND11_NAMESPACE_BEGIN(detail)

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
  static_assert(std::is_same<typename Type::Scalar, double>::value,
                "DirectEigenCaster is only for vectors and matrices of double");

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
    return readOnly(newArray(result));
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
  /// The flag of an array with the same order of numbers as in `Type`
  static constexpr int kSameOrder =
      props::row_major ? array::c_style : array::f_style;

  /// Copies an array of doubles with the right shape, which is the usual case.
  bool copyArray(handle source) {
    if (!isArrayOfDoubles(source)) return false;
    const auto values = reinterpret_borrow<array>(source);
    if (!(values.flags() & npy_api::NPY_ARRAY_ALIGNED_)) return false;
    if (values.ndim() != (props::vector ? 1 : 2)) return false;

    // The numbers of a vector can be its rows or its columns.
    const ssize_t n = values.shape(0);
    const bool isRow = props::vector && props::rows == 1;
    const ssize_t rows = isRow ? 1 : n;
    const ssize_t cols = isRow ? n : props::vector ? 1 : values.shape(1);
    if (props::fixed_rows && rows != props::rows) return false;
    if (props::fixed_cols && cols != props::cols) return false;

    value_.resize(rows, cols);
    const auto* first = static_cast<const double*>(values.data());
    if (values.flags() & kSameOrder) {
      std::copy_n(first, values.size(), value_.data());
      return true;
    }
    const auto* bytes = reinterpret_cast<const char*>(first);
    const ssize_t rowStride = values.strides(0);
    const ssize_t colStride = props::vector ? rowStride : values.strides(1);
    for (ssize_t j = 0; j < cols; ++j)
      for (ssize_t i = 0; i < rows; ++i)
        value_(i, j) = *reinterpret_cast<const double*>(bytes + i * rowStride +
                                                        j * colStride);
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
  static array createArray(const Type& value, const double* data) {
    // NumPy takes any flag for the order of Fortran if it allocates the data.
    const int flags = (data ? npy_api::NPY_ARRAY_WRITEABLE_ : 0) |
                      (props::row_major ? 0 : array::f_style);
    const auto& api = npy_api::get();
    const Py_intptr_t shape[] = {props::vector ? value.size() : value.rows(),
                                 value.cols()};
    auto values = reinterpret_steal<array>(api.PyArray_NewFromDescr_(
        api.PyArray_Type_, dtype::of<double>().release().ptr(),
        props::vector ? 1 : 2, shape, nullptr, const_cast<double*>(data), flags,
        nullptr));
    if (!values) throw error_already_set();
    return values;
  }

  /// Returns an array with a copy of the numbers.
  static handle newArray(const Type& value) {
    array values = createArray(value, nullptr);
    std::copy_n(value.data(), value.size(),
                static_cast<double*>(values.mutable_data()));
    return values.release();
  }

  /// Returns an array that shares the numbers with `value`, and keeps `parent`.
  template <typename CType>
  static handle viewOf(CType& value, handle parent) {
    array values = createArray(value, value.data());
    // This takes over the reference to `parent`, even if it fails.
    const int status = npy_api::get().PyArray_SetBaseObject_(
        values.ptr(), parent.inc_ref().ptr());
    if (status < 0) throw error_already_set();
    const handle result = values.release();
    return std::is_const<CType>::value ? readOnly(result) : result;
  }

  static handle readOnly(handle values) {
    array_proxy(values.ptr())->flags &= ~npy_api::NPY_ARRAY_WRITEABLE_;
    return values;
  }

  template <typename CType>
  static handle castReference(CType& result, return_value_policy policy,
                              handle parent) {
    switch (policy) {
      case return_value_policy::take_ownership:
        return eigen_encapsulate<props>(&result);
      case return_value_policy::move:
        return eigen_encapsulate<props>(new CType(std::move(result)));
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

PYBIND11_NAMESPACE_END(detail)
PYBIND11_NAMESPACE_END(PYBIND11_NAMESPACE)

/// Converts a type directly. All files of a module have to use the same list,
/// so it belongs in the module template. C++ doesn't allow a rule for all types
/// at once, because pybind11 already has one.
#define GTWRAP_DIRECT_EIGEN_CASTER(...)                                \
  PYBIND11_NAMESPACE_BEGIN(PYBIND11_NAMESPACE)                         \
  PYBIND11_NAMESPACE_BEGIN(detail)                                     \
  template <>                                                          \
  struct type_caster<__VA_ARGS__> : DirectEigenCaster<__VA_ARGS__> {}; \
  PYBIND11_NAMESPACE_END(detail)                                       \
  PYBIND11_NAMESPACE_END(PYBIND11_NAMESPACE)                           \
  static_assert(true, "")  // so that it needs a semicolon
