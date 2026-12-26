/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <gtsam/linear/BatchJacobianFactor.h>
#include <gtsam/linear/FlatGaussianFactor.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/nonlinear/ExpressionInputFactor.h>

namespace gtsam::internal {
namespace {

// One row per original key, with one block per dependency.
using TangentRows = std::vector<std::vector<std::pair<size_t, Matrix>>>;

// Apply D' H D without building the camera-camera blocks of the Schur
// complement.
class MappedOperator final : public GaussianFactor, public FlatGaussianFactor {
  GaussianFactor::shared_ptr inner_;
  TangentRows rows_;
  std::vector<DenseIndex> dims_;

  VectorValues forward(const VectorValues& x) const {
    VectorValues u;
    for (size_t i = 0; i < rows_.size(); ++i) {
      Vector v = Vector::Zero(inner_->getDim(inner_->begin() + i));
      for (const auto& [j, D] : rows_[i]) v.noalias() += D * x.at(keys_[j]);
      u.insert(inner_->keys()[i], v);
    }
    return u;
  }

  void transposeAdd(const VectorValues& v, VectorValues& y) const {
    for (size_t i = 0; i < rows_.size(); ++i) {
      for (const auto& [j, D] : rows_[i]) {
        if (!y.exists(keys_[j])) y.insert(keys_[j], Vector::Zero(dims_[j]));
        y.at(keys_[j]).noalias() +=
            D.transpose().lazyProduct(v.at(inner_->keys()[i]));
      }
    }
  }

  void scatter(const VectorValues& v, const std::vector<size_t>& offsets,
               double* out) const {
    for (size_t i = 0; i < size(); ++i)
      Eigen::Map<Vector>(out + offsets.at(i), dims_[i]) += v.at(keys_[i]);
  }

  VectorValues zero() const {
    VectorValues x;
    for (size_t i = 0; i < size(); ++i)
      x.insert(keys_[i], Vector::Zero(dims_[i]));
    return x;
  }

  // Apply the operator only to the columns requested by the caller.
  template <class Store>
  void probe(VectorValues& x, size_t j, Store store) const {
    Vector& basis = x.at(keys_[j]);
    for (DenseIndex c = 0; c < basis.size(); ++c) {
      basis[c] = 1.;
      VectorValues y;
      multiplyHessianAdd(1., x, y);
      basis[c] = 0.;
      store(c, y);
    }
  }

  HessianFactor dense() const {
    auto x = zero();
    const Vector g = gradientAtZero().vector(keys_);
    const DenseIndex n = g.size();
    Matrix H(n + 1, n + 1);
    DenseIndex column = 0;
    for (size_t j = 0; j < size(); ++j) {
      probe(x, j, [&](DenseIndex, const VectorValues& y) {
        H.col(column++).head(n) = y.vector(keys_);
      });
    }
    H.col(n).head(n) = -g;
    H(n, n) = 2. * error(x);
    return HessianFactor(keys_, SymmetricBlockMatrix(dims_, H, true));
  }

 public:
  MappedOperator(const KeyVector& keys, GaussianFactor::shared_ptr inner,
                 TangentRows rows)
      : GaussianFactor(keys),
        inner_(std::move(inner)),
        rows_(std::move(rows)),
        dims_(size(), 0) {
    if (!inner_ || rows_.size() != inner_->size())
      throw std::invalid_argument("Invalid operator row count");
    for (size_t i = 0; i < rows_.size(); ++i) {
      for (const auto& [j, D] : rows_[i]) {
        if (D.rows() != inner_->getDim(inner_->begin() + i) ||
            (dims_.at(j) && dims_[j] != D.cols()))
          throw std::invalid_argument("Inconsistent tangent dimensions");
        dims_[j] = D.cols();
      }
    }
  }
  DenseIndex getDim(const_iterator it) const override {
    return dims_.at(it - begin());
  }
  double error(const VectorValues& x) const override {
    return inner_->error(forward(x));
  }
  void multiplyHessianAdd(double alpha, const VectorValues& x,
                          VectorValues& y) const override {
    VectorValues v;
    inner_->multiplyHessianAdd(alpha, forward(x), v);
    transposeAdd(v, y);
  }
  VectorValues gradientAtZero() const override {
    VectorValues g;
    transposeAdd(inner_->gradientAtZero(), g);
    return g;
  }
  Vector gradient(Key key, const VectorValues& x) const override {
    auto g = gradientAtZero();
    multiplyHessianAdd(1., x, g);
    return g.at(key);
  }
  std::map<Key, Matrix> hessianBlockDiagonal() const override {
    // A shared input also needs the off-diagonal contributions between views.
    auto diagonal = inner_->hessianBlockDiagonal();
    std::map<Key, Matrix> result;
    std::vector<size_t> count(size());
    for (size_t i = 0; i < rows_.size(); ++i) {
      for (const auto& [j, D] : rows_[i]) {
        if (++count[j] == 1) {
          result[keys_[j]] = D.transpose() * diagonal.at(inner_->keys()[i]) * D;
        }
      }
    }
    auto x = zero();
    for (size_t j = 0; j < size(); ++j) {
      if (count[j] > 1) {
        probe(x, j, [&](DenseIndex c, const VectorValues& y) {
          result.at(keys_[j]).col(c) = y.at(keys_[j]);
        });
      }
    }
    return result;
  }
  void hessianDiagonalAdd(VectorValues& d) const override {
    for (const auto& [key, B] : hessianBlockDiagonal()) {
      if (d.exists(key)) {
        d.at(key) += B.diagonal();
      } else {
        d.insert(key, B.diagonal());
      }
    }
  }
  void multiplyHessianAdd(double alpha, const std::vector<size_t>& offsets,
                          const double* x, double* y) const override {
    VectorValues u, v;
    for (size_t i = 0; i < size(); ++i)
      u.insert(keys_[i], Eigen::Map<const Vector>(x + offsets.at(i), dims_[i]));
    multiplyHessianAdd(alpha, u, v);
    scatter(v, offsets, y);
  }
  void gradientAtZeroAdd(const std::vector<size_t>& offsets,
                         double* g) const override {
    scatter(gradientAtZero(), offsets, g);
  }
  void hessianBlockDiagonalAdd(const std::vector<size_t>& slots,
                               std::vector<Matrix>* blocks) const override {
    auto d = hessianBlockDiagonal();
    for (size_t i = 0; i < size(); ++i)
      blocks->at(slots.at(i)) += d.at(keys_[i]);
  }
  void print(const std::string& s, const KeyFormatter& f) const override {
    dense().print(s, f);
  }
  bool equals(const GaussianFactor& other, double tol) const override {
    return keys_ == other.keys() &&
           equal_with_abs_tol(augmentedInformation(),
                              other.augmentedInformation(), tol);
  }
  GaussianFactor::shared_ptr clone() const override {
    return std::make_shared<MappedOperator>(*this);
  }
  GaussianFactor::shared_ptr negate() const override {
    return dense().negate();
  }
  Matrix information() const override { return dense().information(); }
  Matrix augmentedInformation() const override {
    return dense().augmentedInformation();
  }
  Matrix augmentedJacobian() const override {
    return dense().augmentedJacobian();
  }
  std::pair<Matrix, Vector> jacobian() const override {
    return dense().jacobian();
  }
  void updateHessian(const KeyVector& keys,
                     SymmetricBlockMatrix* info) const override {
    dense().updateHessian(keys, info);
  }
  void updateHessian(const KeyVector& keys, SymmetricBlockMatrix* info,
                     DenseIndex a, DenseIndex b) const override {
    dense().updateHessian(keys, info, a, b);
  }
  // Raw arrays indexed by key require a fixed variable width. PCG supplies
  // explicit offsets through FlatGaussianFactor for mixed dimensions.
  void gradientAtZero(double*) const override {
    throw std::logic_error("Mapped gradients require explicit offsets");
  }
  void hessianDiagonal(double*) const override {
    throw std::logic_error("Mapped diagonals require explicit block slots");
  }
};
}  // namespace

GaussianFactor::shared_ptr InputEvaluation::transform(
    const KeyVector& keys, const std::map<Key, size_t>& columns,
    const GaussianFactor::shared_ptr& linear) const {
  const auto& gf = *linear;
  if (dynamic_cast<const BatchJacobianFactorBase*>(&gf))
    return transform(keys, columns, std::make_shared<JacobianFactor>(gf));
  if (const auto* J = dynamic_cast<const JacobianFactor*>(&gf)) {
    auto blocks = pullback(columns, J->keys(),
                           [&](size_t i) { return J->getA(J->begin() + i); });
    std::vector<std::pair<Key, Matrix>> terms;
    for (size_t i = 0; i < keys.size(); ++i)
      terms.emplace_back(keys[i], std::move(blocks[i]));
    return std::make_shared<JacobianFactor>(terms, J->getb(), J->get_model());
  }
  // Preserve a potentially rank-deficient Hessian without a square root.
  if (const auto* H = dynamic_cast<const HessianFactor*>(&gf)) {
    const Matrix G = H->information();
    const Vector g = H->linearTerm();
    auto D = pullback(columns, H->keys(), [&](size_t i) {
      return Matrix::Identity(G.rows(), G.cols())
          .middleCols(
              H->info().blockScalarOffset(i) - H->info().blockScalarOffset(0),
              H->info().getDim(i));
    });
    std::vector<Matrix> blocks;
    std::vector<Vector> linear;
    for (size_t i = 0; i < keys.size(); ++i) {
      linear.emplace_back(D[i].transpose() * g);
      const Matrix left = D[i].transpose() * G;
      for (size_t j = i; j < keys.size(); ++j) blocks.emplace_back(left * D[j]);
    }
    return std::make_shared<HessianFactor>(keys, blocks, linear,
                                           H->constantTerm());
  }
  TangentRows rows(gf.size());
  forEachBlock(gf.keys(), columns, [&](size_t i, size_t j, const Matrix* D) {
    const auto n = gf.getDim(gf.begin() + i);
    if (D) {
      rows[i].emplace_back(j, *D);
    } else {
      rows[i].emplace_back(j, Matrix::Identity(n, n));
    }
  });
  return std::make_shared<MappedOperator>(keys, linear, std::move(rows));
}
}  // namespace gtsam::internal
