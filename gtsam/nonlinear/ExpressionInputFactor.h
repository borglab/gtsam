/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/nonlinear/Expression.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

namespace gtsam {

/// Replace one key of a NoiseModelFactor with an expression of the same type.
/// The wrapped factor must use ordinary NoiseModelFactor whitening and depend
/// only on its declared keys. Its key order must be stable across appends.
template <class FactorType, class T>
class ExpressionInputFactor final : public NoiseModelFactor {
  FactorType factor_;
  Expression<T> input_;
  size_t slot_, inputs_;
  std::vector<size_t> columns_;

  void sync() {
    noiseModel_ = factor_.noiseModel();
    for (size_t i = columns_.size(); i < factor_.size(); ++i) {
      const Key key = factor_.keys()[i];
      const auto it = std::lower_bound(begin(), begin() + inputs_, key);
      const bool shared = it != begin() + inputs_ && *it == key;
      columns_.push_back(shared ? it - begin() : size());
      if (i != slot_ && !shared) keys_.push_back(key);
    }
  }

 public:
  ExpressionInputFactor(FactorType factor, Key key, const Expression<T>& input)
      : NoiseModelFactor(factor.noiseModel(), input.keys()),
        factor_(std::move(factor)),
        input_(input),
        inputs_(size()) {
    slot_ = std::find(factor_.begin(), factor_.end(), key) - factor_.begin();
    if (slot_ == factor_.size())
      throw std::invalid_argument("Expression input key missing from factor");
    sync();
  }

  /// Forward observations to append-only batches before graph insertion.
  template <class... Args>
  void add(Args&&... args) {
    factor_.add(std::forward<Args>(args)...);
    sync();
  }

  const FactorType& factor() const { return factor_; }

  bool equals(const NonlinearFactor& other, double tol = 1e-9) const override {
    const auto* rhs = dynamic_cast<const ExpressionInputFactor*>(&other);
    return rhs && slot_ == rhs->slot_ && input_.root() == rhs->input_.root() &&
           factor_.equals(rhs->factor_, tol);
  }

  size_t dim() const override { return factor_.dim(); }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<ExpressionInputFactor>(*this);
  }

  using NoiseModelFactor::unwhitenedError;
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    if (!dim()) {
      if (H) {
        H->clear();
        std::map<Key, int> dims;
        input_.dims(dims);
        for (Key key : keys_)
          H->emplace_back(
              0, dims.count(key) ? dims.at(key) : values.at(key).dim());
      }
      return Vector(0);
    }

    std::vector<Matrix> D(H ? inputs_ : 0);
    Values local;
    const Key replaced = factor_.keys()[slot_];
    local.insert(replaced, input_.value(values, H ? &D : nullptr));
    for (Key key : factor_.keys())
      if (key != replaced) local.insert(key, values.at(key));
    const NoiseModelFactor& base = factor_;
    if (!H) return base.unwhitenedError(local);

    std::vector<Matrix> blocks(factor_.size());
    Vector residual = base.unwhitenedError(local, blocks);
    H->resize(size());
    for (size_t j = 0; j < inputs_; ++j)
      (*H)[j].noalias() = blocks[slot_] * D[j];
    // A key used both directly and through the expression contributes twice.
    for (size_t i = 0; i < blocks.size(); ++i) {
      if (i == slot_) continue;
      const size_t j = columns_[i];
      if (j < inputs_)
        (*H)[j] += blocks[i];
      else
        (*H)[j] = std::move(blocks[i]);
    }
    return residual;
  }
};

}  // namespace gtsam
