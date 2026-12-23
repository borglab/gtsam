/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)
 * See LICENSE for the license information
 * -------------------------------------------------------------------------- */

/**
 * @file AugmentedPoint.h
 * @brief N-Dimensional Euclidean point with a lifted QCQP representation.
 * @author Oluwatodimu Afolayan
 * @author Frederike Dümbgen
 * @author Frank Dellaert
 */
#pragma once

#include <gtsam/base/VectorSpace.h>
#include <gtsam/constrained/QcqpProblem.h>

#include <Eigen/Core>
#include <iostream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace gtsam {

/**
 * An N-dimensional Euclidean point supporting a quadratic QCQP lift.
 *
 * AugmentedPoint<N> represents the same Euclidean coordinates as a standard
 * fixed-size Eigen vector (e.g., Point3 for N=3). Both can be used with
 * conventional nonlinear optimization in GTSAM.
 *
 * Unlike Point3, AugmentedPoint<N> also provides QCQP traits that allow
 * compatible factors to be converted into a quadratically constrained
 * quadratic program (QCQP), which can subsequently be relaxed to an SDP.
 * Use Point3 for ordinary nonlinear optimization and AugmentedPoint<3>
 * when QCQP conversion is required.
 *
 * Its tangent space has dimension N. For D=1, its lifted representation is
 * X = [x.transpose(), u].transpose(); the canonical lift has u = x.dot(x).
 * The N+1 QCQP coordinates are not tangent coordinates.
 *
 * @tparam N Number of Euclidean coordinates (strictly positive).
 * @ingroup geometry
 */
template <int N>
class AugmentedPoint {
 public:
  static_assert(N > 0, "AugmentedPoint requires N > 0");

  using VectorType = Eigen::Matrix<double, N, 1>;
  static constexpr int dimension = N;  ///< Euclidean tangent dimension.

  /// Construct the origin.
  AugmentedPoint() : point_(VectorType::Zero()) {}

  /// Construct from a fixed-size Euclidean coordinate vector.
  explicit AugmentedPoint(const VectorType& point) : point_(point) {}

  /// Construct from an Eigen vector expression, checking its dimensions.
  template <typename Derived>
  explicit AugmentedPoint(const Eigen::MatrixBase<Derived>& point) {
    if (point.rows() != N || point.cols() != 1) {
      throw std::invalid_argument("AugmentedPoint: invalid point dimension.");
    }
    point_ = point;
  }

  /// Return the additive identity.
  static AugmentedPoint Identity() { return AugmentedPoint(); }

  /// Add two points in the underlying vector space.
  AugmentedPoint operator+(const AugmentedPoint& other) const {
    return AugmentedPoint(point_ + other.point_);
  }

  /// Add an Eigen tangent vector or vector expression of dimension N.
  template <typename Derived>
  AugmentedPoint operator+(const Eigen::MatrixBase<Derived>& delta) const {
    if (delta.rows() != N || delta.cols() != 1) {
      throw std::invalid_argument(
          "AugmentedPoint: tangent dimension mismatch.");
    }
    return AugmentedPoint(point_ + delta);
  }

  /// Subtract two points in the underlying vector space.
  AugmentedPoint operator-(const AugmentedPoint& other) const {
    return AugmentedPoint(point_ - other.point_);
  }

  /// Return the additive inverse.
  AugmentedPoint operator-() const { return AugmentedPoint(-point_); }

  /// Multiply by a scalar on the right.
  AugmentedPoint operator*(double scalar) const {
    return AugmentedPoint(point_ * scalar);
  }

  /// Multiply by a scalar on the left.
  friend AugmentedPoint operator*(double scalar, const AugmentedPoint& point) {
    return AugmentedPoint(scalar * point.point_);
  }

  /// Return the Euclidean dimension.
  int dim() const { return N; }

  /// Return the Euclidean norm.
  double norm() const { return point_.norm(); }

  /// Return the Euclidean inner product.
  double dot(const AugmentedPoint& other) const {
    return point_.dot(other.point_);
  }

  /// Return the underlying Euclidean coordinates.
  VectorType vector() const { return point_; }

  /// Print the coordinates, optionally preceded by a label.
  void print(const std::string& s = "") const {
    if (!s.empty()) {
      std::cout << s << " ";
    }
    std::cout << point_.transpose() << '\n';
  }

  /// Compare coordinates using a component-wise absolute tolerance.
  bool equals(const AugmentedPoint& other, double tol = 1e-9) const {
    return (point_ - other.point_).cwiseAbs().maxCoeff() <= tol;
  }

 private:
  VectorType point_;  ///< Euclidean point coordinates.
};

/// Aliases for the wrapped dimensions. The wrappers name template arguments of
/// free functions with plain type names, e.g. interpolateFactorGraph.
using AugmentedPoint2 = AugmentedPoint<2>;
using AugmentedPoint3 = AugmentedPoint<3>;

/**
 * GTSAM vector-space traits and D=1 QCQP lift for AugmentedPoint<N>.
 *
 * The lifted variable X = [x.transpose(), u].transpose() satisfies
 * x.dot(x) - u = 0.
 *
 * @tparam N Euclidean point dimension.
 */
template <int N>
struct traits<AugmentedPoint<N>>
    : public internal::VectorSpace<AugmentedPoint<N>> {
  using Point = AugmentedPoint<N>;
  using VectorType = typename Point::VectorType;

  /// Number of rows in the D=1 lifted QCQP variable.
  static constexpr int QcqpVectorDim = N + 1;

  /**
   * Lift a point to [x.transpose(), x.dot(x)].transpose().
   *
   * @tparam D Number of QCQP columns; only D=1 is supported.
   * @throws std::invalid_argument for D other than 1.
   */
  template <int D = 1>
  static Matrix QcqpValue(const Point& value) {
    if constexpr (D == 1) {
      Eigen::Matrix<double, QcqpVectorDim, 1> X;
      X.template head<N>() = value.vector();
      X(N) = value.dot(value);
      return X;
    } else {
      throw std::invalid_argument(
          "traits<AugmentedPoint>::QcqpValue only supports D=1.");
    }
  }

  /**
   * Return the D=1 lift equality as an (A, a, b) triple.
   *
   * The equality X.transpose() * A * X + 2 * a.dot(X) = b enforces
   * x.dot(x) - u = 0 for X = [x.transpose(), u].transpose().
   *
   * Only D=1 is supported; other values throw std::invalid_argument.
   */
  template <int D = 1>
  static std::vector<std::tuple<Matrix, Vector, double>> QcqpConstraints() {
    if constexpr (D == 1) {
      std::vector<std::tuple<Matrix, Vector, double>> constraints;
      constraints.reserve(1);

      Matrix quadraticLiftConstraint =
          Matrix::Zero(QcqpVectorDim, QcqpVectorDim);
      quadraticLiftConstraint.block(0, 0, N, N).setIdentity();

      Vector linearLiftConstraint = Vector::Zero(QcqpVectorDim);
      linearLiftConstraint(N) = -0.5;  // 2 * a.dot(X) = -u.

      constraints.emplace_back(quadraticLiftConstraint, linearLiftConstraint,
                               0.0);
      return constraints;
    } else {
      throw std::invalid_argument(
          "traits<AugmentedPoint>::QcqpConstraints only supports D=1.");
    }
  }

  /**
   * Recover an AugmentedPoint from a D=1 QCQP column [x, u].
   *
   * Returns the first N entries as the point coordinates. This does not
   * check whether u equals x.dot(x) or whether the entries are finite.
   *
   * Throws std::invalid_argument for unsupported D or invalid dimensions.
   */
  template <int D = 1>
  static Point FromQcqpValue(const Matrix& X) {
    if constexpr (D == 1) {
      if (X.rows() != QcqpVectorDim || X.cols() != 1) {
        throw std::invalid_argument(
            "traits<AugmentedPoint>::FromQcqpValue: " + std::to_string(N) +
            "-dimensional AugmentedPoint requires a " +
            std::to_string(QcqpVectorDim) + "-by-1 vector.");
      }

      const VectorType coordinates = X.col(0).segment<N>(0);
      return Point(coordinates);
    } else {
      throw std::invalid_argument(
          "traits<AugmentedPoint>::FromQcqpValue only supports D=1.");
    }
  }
};

/// Preserve vector-space traits for const-qualified points.
template <int N>
struct traits<const AugmentedPoint<N>> : public traits<AugmentedPoint<N>> {};

/** Insert an augmented point into Values, rejecting an existing key. */
template <int N>
void insertAugmentedPoint(Key key, const AugmentedPoint<N>& point,
                          Values& values) {
  values.insert(key, point);
}

/** Update an existing augmented point in Values. */
template <int N>
void updateAugmentedPoint(Key key, const AugmentedPoint<N>& point,
                          Values& values) {
  values.update(key, point);
}

/** Insert or replace an augmented point in Values. */
template <int N>
void insertOrAssignAugmentedPoint(Key key, const AugmentedPoint<N>& point,
                                  Values& values) {
  values.insert_or_assign(key, point);
}

/** Return a copy of the augmented point stored under key in Values. */
template <int N>
AugmentedPoint<N> atAugmentedPoint(Key key, const Values& values) {
  return values.at<AugmentedPoint<N>>(key);
}

/// Return the exact QCQP column for an N-dimensional augmented point.
template <int N>
Matrix qcqpValue(const AugmentedPoint<N>& typedValue) {
  return qcqpValue<AugmentedPoint<N>>(typedValue);
}

/// Insert an N-dimensional augmented point as an exact QCQP column.
template <int N>
void insertQcqpValue(Key key, const AugmentedPoint<N>& typedValue,
                     Values& qcqpValues) {
  insertQcqpValue<AugmentedPoint<N>>(key, typedValue, qcqpValues);
}

/// Recover an N-dimensional augmented point from an exact QCQP column.
template <int N>
AugmentedPoint<N> fromQcqpValue(const Matrix& qcqpValue) {
  return fromQcqpValue<AugmentedPoint<N>>(qcqpValue);
}

/// Recover N-dimensional augmented points from matching exact QCQP columns.
template <int N>
Values extractQcqpValues(const Values& qcqpValues) {
  return extractQcqpValues<AugmentedPoint<N>>(qcqpValues);
}

}  // namespace gtsam
