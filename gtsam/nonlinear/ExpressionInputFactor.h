/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/linear/BatchJacobianFactor.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/MappedGaussianFactor.h>
#include <gtsam/nonlinear/Expression.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

namespace gtsam {

/// A typed expression erased only at the boundary with Values.
class FactorInput {
 public:
  KeyVector keys;
  std::map<Key, int> dimensions;
  std::shared_ptr<const void> root;
  std::function<void(const Values&, Values&, Key, std::vector<Matrix>*)> insert;

  template <class T>
  FactorInput(const Expression<T>& expression) : root(expression.root()) {
    expression.dims(dimensions);
    for (const auto& item : dimensions) keys.push_back(item.first);
    insert = [expression](const Values& x, Values& local, Key key,
                          std::vector<Matrix>* D) {
      local.insert(key, expression.value(x, D));
    };
  }
};

using FactorInputs = std::map<Key, FactorInput>;

namespace internal {
/// One evaluation of a simultaneous substitution. Entries refer to the original
/// graph values, even if a dependency is itself a replaced key.
struct InputEvaluation {
  Values local;
  std::map<Key, std::vector<Matrix>> derivatives;
  const FactorInputs& inputs;

  InputEvaluation(const NonlinearFactor& factor, const FactorInputs& inputs,
                  const Values& x, bool differentiate)
      : inputs(inputs) {
    for (Key key : factor.keys()) {
      auto it = inputs.find(key);
      if (it == inputs.end()) {
        local.insert(key, x.at(key));
      } else {
        const auto& input = it->second;
        std::vector<Matrix>* D = nullptr;
        if (differentiate && !input.keys.empty()) {
          D = &derivatives[key];
          D->resize(input.keys.size());
        }
        input.insert(x, local, key, D);
      }
    }
  }

  // Apply the chain rule only to substituted columns. Shared paths add.
  template <class Block>
  std::vector<Matrix> pullback(const std::map<Key, size_t>& outer,
                               const KeyVector& inner, Block block) const {
    std::vector<Matrix> result(outer.size());
    auto add = [&](Key key, const auto& value) {
      const auto it = outer.find(key);
      if (it == outer.end())
        throw std::invalid_argument("Unexpected linearized factor key");
      Matrix& A = result[it->second];
      if (A.cols())
        A.noalias() += value;
      else
        A.noalias() = value;
    };
    for (size_t i = 0; i < inner.size(); ++i) {
      auto it = inputs.find(inner[i]);
      if (it == inputs.end()) {
        add(inner[i], block(i));
      } else {
        const auto& deps = it->second.keys;
        for (size_t j = 0; j < deps.size(); ++j)
          add(deps[j], block(i) * derivatives.at(inner[i])[j]);
      }
    }
    return result;
  }

  GaussianFactor::shared_ptr transform(
      const KeyVector& keys, const std::map<Key, size_t>& columns,
      const GaussianFactor::shared_ptr& linear) const {
    const auto& gf = *linear;
    if (const auto* batch = dynamic_cast<const BatchJacobianFactorBase*>(&gf))
      return transform(
          keys, columns,
          std::make_shared<JacobianFactor>(batch->toJacobianFactor()));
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
      std::vector<Eigen::Index> offsets{0};
      for (auto it = H->begin(); it != H->end(); ++it)
        offsets.push_back(offsets.back() + H->getDim(it));
      auto D = pullback(columns, H->keys(), [&](size_t i) {
        return Matrix::Identity(G.rows(), G.cols())
            .middleCols(offsets[i], offsets[i + 1] - offsets[i]);
      });
      std::vector<Matrix> blocks;
      std::vector<Vector> linear;
      for (size_t i = 0; i < keys.size(); ++i) {
        linear.emplace_back(D[i].transpose() * g);
        const Matrix left = D[i].transpose() * G;
        for (size_t j = i; j < keys.size(); ++j)
          blocks.emplace_back(left * D[j]);
      }
      return std::make_shared<HessianFactor>(keys, blocks, linear,
                                             H->constantTerm());
    }
    TangentRows rows(gf.size());
    for (size_t i = 0; i < gf.size(); ++i) {
      const Key key = gf.keys()[i];
      const auto it = inputs.find(key);
      if (it == inputs.end()) {
        const auto n = gf.getDim(gf.begin() + i);
        rows[i].emplace_back(columns.at(key), Matrix::Identity(n, n));
      } else {
        const auto& deps = it->second.keys;
        for (size_t j = 0; j < deps.size(); ++j)
          rows[i].emplace_back(columns.at(deps[j]), derivatives.at(key)[j]);
      }
    }
    return mapOperator(keys, linear, std::move(rows));
  }
};
}  // namespace internal

/// Delegate evaluation and linearization to an existing factor. The native
/// Key-only path does not construct this adapter.
template <class F>
class ExpressionInputFactor final
    : public std::conditional_t<std::is_base_of_v<NoiseModelFactor, F>,
                                NoiseModelFactor, NonlinearFactor> {
  std::shared_ptr<F> factor_;
  FactorInputs inputs_;
  KeyVector original_;

  std::map<Key, size_t> columns_;
  size_t slots_ = 0;

  void sync() {
    if constexpr (std::is_base_of_v<NoiseModelFactor, F>)
      this->noiseModel_ = factor_->noiseModel();
    auto append = [&](Key key) {
      if (columns_.emplace(key, original_.size()).second) {
        original_.push_back(key);
        this->keys_.push_back(key);
      }
    };
    for (; slots_ < factor_->size(); ++slots_) {
      const Key key = factor_->keys()[slots_];
      auto it = inputs_.find(key);
      if (it == inputs_.end())
        append(key);
      else
        for (Key dependency : it->second.keys) append(dependency);
    }
  }

  internal::InputEvaluation evaluate(const Values& x, bool derivatives) const {
    if (slots_ != factor_->size())
      throw std::logic_error("Factor keys changed after binding");
    if (original_ == this->keys_) return {*factor_, inputs_, x, derivatives};
    Values remapped;
    for (size_t i = 0; i < original_.size(); ++i)
      remapped.insert(original_[i], x.at(this->keys_[i]));
    return {*factor_, inputs_, remapped, derivatives};
  }

 public:
  ExpressionInputFactor(std::shared_ptr<F> factor, FactorInputs inputs)
      : factor_(std::move(factor)), inputs_(std::move(inputs)) {
    if (!factor_) throw std::invalid_argument("Missing factor");
    for (const auto& item : inputs_)
      if (factor_->find(item.first) == factor_->end())
        throw std::invalid_argument("Expression input key missing from factor");
    sync();
  }

  ExpressionInputFactor(F factor, FactorInputs inputs)
      : ExpressionInputFactor(std::make_shared<F>(std::move(factor)),
                              std::move(inputs)) {}

  ExpressionInputFactor(F factor, Key key, FactorInput input)
      : ExpressionInputFactor(std::move(factor),
                              FactorInputs{{key, std::move(input)}}) {}

  template <class... Args>
  void add(Args&&... args) {
    if (this->keys_ != original_)
      throw std::logic_error("Cannot append after rekey");
    if (!factor_.unique()) factor_ = std::make_shared<F>(*factor_);
    factor_->add(std::forward<Args>(args)...);
    sync();
  }

  const F& factor() const { return *factor_; }
  size_t dim() const override { return factor_->dim(); }
  bool sendable() const override { return factor_->sendable(); }
  bool active(const Values& x) const override {
    return !dim() || factor_->active(evaluate(x, false).local);
  }
  double error(const Values& x) const override {
    return dim() ? factor_->error(evaluate(x, false).local) : 0.;
  }
  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<ExpressionInputFactor>(*this);
  }
  bool equals(const NonlinearFactor& other, double tol = 1e-9) const override {
    const auto* rhs = dynamic_cast<const ExpressionInputFactor*>(&other);
    if (!rhs || this->keys_ != rhs->keys_ ||
        inputs_.size() != rhs->inputs_.size() ||
        !factor_->equals(*rhs->factor_, tol))
      return false;
    for (const auto& [key, input] : inputs_) {
      auto it = rhs->inputs_.find(key);
      if (it == rhs->inputs_.end() || it->second.root != input.root)
        return false;
    }
    return true;
  }

  Vector unwhitenedError(const Values& x,
                         OptionalMatrixVecType H = nullptr) const {
    if constexpr (std::is_base_of_v<NoiseModelFactor, F>) {
      if (!dim()) {
        if (H) {
          H->clear();
          std::map<Key, int> dims;
          for (const auto& item : inputs_)
            dims.insert(item.second.dimensions.begin(),
                        item.second.dimensions.end());
          for (size_t i = 0; i < original_.size(); ++i) {
            const auto it = dims.find(original_[i]);
            H->emplace_back(
                0, it == dims.end() ? x.at(this->keys_[i]).dim() : it->second);
          }
        }
        return Vector(0);
      }
      auto evaluation = evaluate(x, H != nullptr);
      const NoiseModelFactor& base = *factor_;
      if (!H) return base.unwhitenedError(evaluation.local);
      std::vector<Matrix> blocks(factor_->size());
      Vector r = base.unwhitenedError(evaluation.local, blocks);
      *H = evaluation.pullback(
          columns_, factor_->keys(),
          [&](size_t i) -> const Matrix& { return blocks[i]; });
      return r;
    }
    throw std::logic_error("No noise model");
  }

  GaussianFactor::shared_ptr linearize(const Values& x) const override {
    if (!dim()) {
      if constexpr (std::is_base_of_v<NoiseModelFactor, F>)
        return NoiseModelFactor::linearize(x);
      return std::make_shared<JacobianFactor>();
    }
    auto evaluation = evaluate(x, true);
    auto linear = factor_->linearize(evaluation.local);
    if (!linear) return nullptr;
    auto result = evaluation.transform(original_, columns_, linear);
    result->keys() = this->keys_;
    return result;
  }
};
}  // namespace gtsam
