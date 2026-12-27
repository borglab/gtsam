/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    QpCost.cpp
 * @brief   Affine quadratic cost factor for QP and QCQP problems.
 * @author  Frank Dellaert
 */

#include <gtsam/base/GenericValue.h>
#include <gtsam/constrained/QpCost.h>

#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace gtsam {
namespace {

/* ************************************************************************* */
Eigen::Map<const Vector> VectorOrMatrixValue(const Values& values, Key key) {
  const Value& value = values.at(key);
  if (const auto* vectorValue =
          dynamic_cast<const GenericValue<Vector>*>(&value)) {
    const Vector& v = vectorValue->value();
    return Eigen::Map<const Vector>(v.data(), v.size());
  }
  if (const auto* matrixValue =
          dynamic_cast<const GenericValue<Matrix>*>(&value)) {
    const Matrix& matrix = matrixValue->value();
    return Eigen::Map<const Vector>(matrix.data(), matrix.size());
  }
  throw std::invalid_argument(
      "QpCost: only Vector and Matrix Values entries are supported.");
}

/* ************************************************************************* */
VectorValues DirectVectorValues(const Values& values,
                                const GaussianFactor& factor) {
  VectorValues result;
  for (auto it = factor.begin(); it != factor.end(); ++it) {
    const Vector vector = VectorOrMatrixValue(values, *it);
    if (factor.getDim(it) != vector.size()) {
      throw std::invalid_argument(
          "QpCost: Gaussian block dimension does not match value dimension.");
    }
    result.insert(*it, vector);
  }
  return result;
}

/* ************************************************************************* */
// Stack in factor key order without building an intermediate VectorValues.
Vector DirectVector(const Values& values, const HessianFactor& factor) {
  Vector x(factor.linearTerm().rows());
  DenseIndex offset = 0;
  for (auto it = factor.begin(); it != factor.end(); ++it) {
    const auto value = VectorOrMatrixValue(values, *it);
    const DenseIndex dim = factor.getDim(it);
    if (value.size() != dim) {
      throw std::invalid_argument(
          "QpCost: Gaussian block dimension does not match value dimension.");
    }
    x.segment(offset, dim) = value;
    offset += dim;
  }
  return x;
}

}  // namespace

// Only costs with identical keys and rank can share a cached Hessian.
struct QpCost::Expansion {
  explicit Expansion(size_t columns) : columns(columns) {}
  size_t columns;
  std::once_flag once;
  HessianFactor::shared_ptr hessian;
};

/* ************************************************************************* */
QpCost::QpCost(const KeyVector& keys, const SymmetricBlockMatrix& Q,
               size_t columnDim)
    : Base(keys) {
  if (keys.size() != static_cast<size_t>(Q.nBlocks())) {
    throw std::invalid_argument(
        "QpCost: number of keys must match Q block count.");
  }
  if (columnDim == 0) {
    throw std::invalid_argument("QpCost: columnDim must be positive.");
  }

  // Vector QPs and lifted SDPs already use Q at its original dimension.
  // Store just the augmented Hessian, with zero linear and constant terms.
  if (columnDim == 1) {
    std::vector<DenseIndex> dims(keys.size());
    for (DenseIndex i = 0; i < Q.nBlocks(); ++i) dims[i] = Q.getDim(i);
    SymmetricBlockMatrix info(dims, true);
    info.setAllZero();
    auto augmented = info.selfadjointView().nestedExpression();
    augmented.topLeftCorner(Q.rows(), Q.rows()) = Q.selfadjointView();
    hessianFactor_ = std::make_shared<HessianFactor>(keys, std::move(info));
    return;
  }
  rowSpace_ = std::make_shared<SymmetricBlockMatrix>(Q);
  expansion_ = std::make_shared<Expansion>(columnDim);
}

/* ************************************************************************* */
QpCost::shared_ptr QpCost::withColumnDimension(size_t columnDim) const {
  if (!rowSpace_ || columnDim == 0) {
    throw std::invalid_argument(
        "QpCost: changing rank requires a row-space cost and positive rank.");
  }
  if (columnDim == 1) return std::make_shared<QpCost>(keys(), *rowSpace_);
  auto result = std::make_shared<QpCost>(*this);
  result->expansion_ = std::make_shared<Expansion>(columnDim);
  return result;
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/* ************************************************************************* */
NonlinearFactor::shared_ptr QpCost::rekey(
    const std::map<Key, Key>& mapping) const {
  KeyVector newKeys = keys();
  for (Key& key : newKeys) {
    const auto it = mapping.find(key);
    if (it != mapping.end()) key = it->second;
  }
  return rekey(newKeys);
}

/* ************************************************************************* */
NonlinearFactor::shared_ptr QpCost::rekey(const KeyVector& newKeys) const {
  if (newKeys.size() != size()) {
    throw std::invalid_argument("QpCost: rekey requires the same key count.");
  }
  auto result = std::static_pointer_cast<QpCost>(Base::rekey(newKeys));
  // The expanded Hessian includes its keys, even when it has yet to be built.
  if (expansion_) {
    result->expansion_ = std::make_shared<Expansion>(expansion_->columns);
  }
  if (hessianFactor_) {
    result->hessianFactor_ = std::make_shared<HessianFactor>(*hessianFactor_);
    result->hessianFactor_->keys() = newKeys;
  }
  if (jacobianFactor_) {
    result->jacobianFactor_ =
        std::make_shared<JacobianFactor>(*jacobianFactor_);
    result->jacobianFactor_->keys() = newKeys;
  }
  return result;
}
#endif

/* ************************************************************************* */
const HessianFactor& QpCost::hessianFactor() const {
  if (!rowSpace_) return *hessianFactor_;
  std::call_once(expansion_->once, [&] {
    const auto& Q = *rowSpace_;
    // Leave room for the augmented column of the expanded Hessian.
    constexpr auto maxIndex = std::numeric_limits<DenseIndex>::max();
    if (expansion_->columns > static_cast<size_t>(maxIndex) ||
        (Q.rows() && expansion_->columns >
                         static_cast<size_t>((maxIndex - 1) / Q.rows()))) {
      throw std::invalid_argument(
          "QpCost: expanded dimension exceeds DenseIndex.");
    }
    const auto columns = static_cast<DenseIndex>(expansion_->columns);
    std::vector<DenseIndex> dims(size());
    for (DenseIndex i = 0; i < Q.nBlocks(); ++i) {
      dims[i] = Q.getDim(i) * columns;
    }
    SymmetricBlockMatrix info(dims, true);
    info.setAllZero();
    for (DenseIndex i = 0; i < Q.nBlocks(); ++i) {
      for (DenseIndex j = i; j < Q.nBlocks(); ++j) {
        const Matrix block = Q.block(i, j);
        auto expanded = i == j ? info.diagonalBlock(i).nestedExpression()
                               : info.aboveDiagonalRange(i, i + 1, j, j + 1);
        for (DenseIndex k = 0; k < columns; ++k) {
          expanded.block(k * block.rows(), k * block.cols(), block.rows(),
                         block.cols()) = block;
        }
      }
    }
    expansion_->hessian =
        std::make_shared<HessianFactor>(keys(), std::move(info));
  });
  return *expansion_->hessian;
}

/* ************************************************************************* */
void QpCost::print(const std::string& s, const KeyFormatter& formatter) const {
  Base::print(s + "QpCost", formatter);
  hessianFactor().print("  Hessian factor: ", formatter);
}

/* ************************************************************************* */
bool QpCost::equals(const NonlinearFactor& other, double tol) const {
  const auto* expected = dynamic_cast<const QpCost*>(&other);
  return expected != nullptr && Base::equals(other, tol) &&
         hessianFactor().equals(expected->hessianFactor(), tol);
}

/* ************************************************************************* */
double QpCost::error(const Values& values) const {
  if (jacobianFactor_) {
    return jacobianFactor_->error(DirectVectorValues(values, *jacobianFactor_));
  }
  const auto& hessian = hessianFactor();
  if (empty()) return 0.5 * hessian.constantTerm();
  const Vector x = DirectVector(values, hessian);
  return 0.5 *
         (hessian.constantTerm() - 2.0 * x.dot(hessian.linearTerm().col(0)) +
          x.dot(hessian.informationView() * x));
}

/* ************************************************************************* */
GaussianFactor::shared_ptr QpCost::linearize(const Values& values) const {
  if (jacobianFactor_) {
    auto shifted = std::make_shared<JacobianFactor>(*jacobianFactor_);
    shifted->getb() = -jacobianFactor_->unweighted_error(
        DirectVectorValues(values, *jacobianFactor_));
    return shifted;
  }
  auto shifted = std::make_shared<HessianFactor>(hessianFactor());
  const Vector valueVector = DirectVector(values, *shifted);
  const auto informationView = shifted->informationView();
  const Vector Gx = informationView * valueVector;
  const Vector linearTerm = shifted->linearTerm().col(0);
  shifted->constantTerm() +=
      valueVector.dot(Gx) - 2.0 * valueVector.dot(linearTerm);
  shifted->linearTerm() -= Gx;
  return shifted;
}

}  // namespace gtsam
