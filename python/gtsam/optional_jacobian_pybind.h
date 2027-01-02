/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/base/OptionalJacobian.h>

#include <cstring>
#include <optional>
#include <type_traits>
#include <utility>
#include <vector>

#include "python/gtsam/eigen_pybind.h"

/* gtsam::OptionalMatrixVecType is std::vector<gtsam::Matrix>*, an input/output
 * argument used by NoiseModelFactor::unwhitenedError and by CustomFactor's
 * error callback. It must be opaque so that mutations on the Python side are
 * visible to C++, and so that the `= nullptr` default can round-trip through
 * None during function registration.
 *
 * This lives here rather than in a per-module preamble because every .i file is
 * generated into its own translation unit including only its own preamble,
 * whereas this header is included by both module templates. pybind11 requires
 * PYBIND11_MAKE_OPAQUE to be visible in every translation unit of a module that
 * touches the type; declaring it per-preamble made it opaque in custom.cpp and
 * transparent everywhere else.
 */
PYBIND11_MAKE_OPAQUE(std::vector<gtsam::Matrix>); // JacobianVector

namespace pybind11 {
namespace detail {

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

template <typename MatrixType>
class MutableEigenArgument {
 public:
  bool load(handle source) {
    if (source.is_none()) return true;
    if (!isArrayOfDoubles(source)) return false;

    const auto values = reinterpret_borrow<array>(source);
    if (!values.writeable() || values.ndim() != 2) return false;

    const ssize_t rows = values.shape(0);
    const ssize_t cols = values.shape(1);
    if constexpr (MatrixType::RowsAtCompileTime != Eigen::Dynamic) {
      if (rows != MatrixType::RowsAtCompileTime) return false;
    }
    if constexpr (MatrixType::ColsAtCompileTime != Eigen::Dynamic) {
      if (cols != MatrixType::ColsAtCompileTime) return false;
    }

    matrix_.resize(rows, cols);
    // Avoid dereferencing an unaligned double in a NumPy view.
    const auto* data = static_cast<const char*>(values.data());
    const auto* strides = values.strides();
    for (ssize_t col = 0; col < cols; ++col) {
      for (ssize_t row = 0; row < rows; ++row) {
        std::memcpy(&matrix_(row, col),
                    data + row * strides[0] + col * strides[1],
                    sizeof(double));
      }
    }
    array_ = reinterpret_borrow<object>(source);
    return true;
  }

  ~MutableEigenArgument() {
    if (hasValue()) copyToArray(matrix_, array_);
  }

  bool hasValue() const { return static_cast<bool>(array_); }
  MatrixType& matrix() { return matrix_; }

 private:
  object array_;  // not py::array, which would create an empty array
  MatrixType matrix_;
};

/// A dynamic vector or matrix can also be an output argument: the array gets
/// the result if C++ takes a pointer, which may be None, or a reference that is
/// not const.
template <typename EigenType>
struct MutableEigenCaster : DirectEigenCaster<EigenType> {
  using Type = EigenType;

  template <typename T>
  using cast_op_type =
      conditional_t<std::is_same<T, const Type&>::value, const Type&,
                    movable_cast_op_type<T>>;

  bool load(handle source, bool convert) {
    source_ = reinterpret_borrow<object>(source);
    return source.is_none() ||
           DirectEigenCaster<Type>::load(source, convert);
  }

  ~MutableEigenCaster() {
    if (write_back_) copyToArray(this->value_, source_);
  }

  operator Type*() {
    write_back_ = !source_.is_none();
    return write_back_ ? &this->value_ : nullptr;
  }
  operator Type&() {
    rejectNoneForValue();
    write_back_ = true;
    return this->value_;
  }
  operator const Type&() {
    rejectNoneForValue();
    return this->value_;
  }
  operator Type&&() && {
    rejectNoneForValue();
    return std::move(this->value_);
  }

 private:
  void rejectNoneForValue() const {
    if (source_.is_none()) {
      throw cast_error("None is only valid for an optional Matrix pointer");
    }
  }

  object source_;
  bool write_back_ = false;
};

template <>
struct type_caster<gtsam::Matrix> : MutableEigenCaster<gtsam::Matrix> {};

template <>
struct type_caster<gtsam::Vector> : MutableEigenCaster<gtsam::Vector> {};

template <int Rows, int Cols>
struct type_caster<gtsam::OptionalJacobian<Rows, Cols>> {
  using Type = gtsam::OptionalJacobian<Rows, Cols>;
  using Matrix = typename Type::Jacobian;
  static constexpr auto name = const_name("numpy.ndarray | None");

  bool load(handle source, bool) {
    if (!argument_.load(source)) return false;
    if (argument_.hasValue()) {
      value_.emplace(argument_.matrix());
    } else {
      value_.emplace();
    }
    return true;
  }

  operator Type*() { return &*value_; }
  operator Type&() { return *value_; }

  // OptionalJacobian is an input/output argument. Casting is only needed to
  // materialize its empty default as Python None during function registration.
  static handle cast(const Type&, return_value_policy, handle) {
    return none().release();
  }
  template <typename T>
  using cast_op_type = pybind11::detail::cast_op_type<T>;

 private:
  MutableEigenArgument<Matrix> argument_;
  std::optional<Type> value_;
};

}  // namespace detail
}  // namespace pybind11
