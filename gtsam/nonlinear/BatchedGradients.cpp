/* GTSAM Copyright 2026, Georgia Tech Research Corporation. See LICENSE. */
#include <gtsam/nonlinear/BatchedGradients.h>
#include <gtsam/nonlinear/internal/BatchGraphTopology.h>

#include <stdexcept>
#include <string>

namespace gtsam {
namespace {

// Save only declared metadata. The reference graph owns the ordered key lists
// throughout construction. No factors are evaluated to establish compatibility.
std::vector<internal::BatchFactorShape> referenceShape(
    const NonlinearFactorGraph& graph, const KeyInfo& columns) {
  std::vector<internal::BatchFactorShape> shape;
  shape.reserve(graph.size());
  std::vector<size_t> lastSlot(columns.size(), graph.size());
  std::vector<bool> covered(columns.size(), false);
  for (size_t slot = 0; slot < graph.size(); ++slot) {
    const auto& factor = graph[slot];
    if (!factor) {
      shape.push_back({});
      continue;
    }
    const size_t rows = internal::batchResidualDimension(*factor, slot);
    shape.push_back({true, factor->size(), rows, factor->sendable()});
    for (Key key : factor->keys()) {
      const auto entry = columns.find(key);
      if (entry == columns.end()) {
        throw std::invalid_argument("factor[" + std::to_string(slot) +
                                    "]: missing key " +
                                    DefaultKeyFormatter(key));
      }
      if (!entry->second.dim) {
        throw std::invalid_argument("key " + DefaultKeyFormatter(key) +
                                    " has zero tangent dimension");
      }
      const size_t column = entry->second.index;
      if (lastSlot[column] == slot) {
        throw std::invalid_argument("factor[" + std::to_string(slot) +
                                    "]: repeated key " +
                                    DefaultKeyFormatter(key));
      }
      lastSlot[column] = slot;
      if (rows) covered[column] = true;
    }
  }
  for (const auto& [key, entry] : columns) {
    if (!covered[entry.index]) {
      throw std::invalid_argument("uncovered key " + DefaultKeyFormatter(key));
    }
  }
  return shape;
}

template <typename Input, typename Query>
auto queryEach(const std::vector<Gradients>& gradients,
               const std::vector<Input>& inputs, Query query) {
  if (inputs.size() != gradients.size()) {
    throw std::invalid_argument(
        "BatchedGradients requires one input per graph");
  }
  std::vector<decltype(query(size_t{0}, gradients.front(), inputs.front()))>
      results;
  results.reserve(inputs.size());
  for (size_t i = 0; i < inputs.size(); ++i) {
    results.push_back(query(i, gradients[i], inputs[i]));
  }
  return results;
}

void checkParameterDimension(const std::optional<Vector>& contribution,
                             size_t batch, const ParameterTag& tag,
                             size_t request,
                             std::optional<DenseIndex>& dimension) {
  if (!contribution) return;
  if (dimension && contribution->size() != *dimension) {
    throw std::invalid_argument(
        "batch[" + std::to_string(batch) + "]: parameter[" +
        std::to_string(request) + "] ('" + tag.name() +
        "'): expected dimension " + std::to_string(*dimension) + ", got " +
        std::to_string(contribution->size()));
  }
  dimension = contribution->size();
}

}  // namespace

BatchedGradients::BatchedGradients(
    const std::vector<NonlinearFactorGraph>& graphs,
    const std::vector<Values>& solutions,
    Gradients::Factorization factorization) {
  if (graphs.size() != solutions.size()) {
    throw std::invalid_argument(
        "BatchedGradients requires one solution per graph");
  }
  if (graphs.empty()) return;
  const auto& reference = graphs.front();
  const KeyInfo columns(solutions.front().dims());
  std::vector<internal::BatchFactorShape> shape;
  for (size_t i = 0; i < graphs.size(); ++i) {
    try {
      if (i == 0) {
        shape = referenceShape(reference, columns);
      } else {
        internal::validateBatchValues(columns, solutions[i]);
        internal::validateBatchFactorCount(shape.size(), graphs[i].size());
        for (size_t slot = 0; slot < shape.size(); ++slot) {
          internal::validateBatchFactor(
              slot, graphs[i][slot].get(), shape[slot],
              [&](size_t k) { return reference[slot]->keys()[k]; });
        }
      }
    } catch (const std::invalid_argument& e) {
      throw std::invalid_argument("batch[" + std::to_string(i) +
                                  "]: " + e.what());
    }
  }
  gradients_.reserve(graphs.size());
  for (size_t i = 0; i < graphs.size(); ++i) {
    try {
      gradients_.push_back(Gradients(graphs[i], solutions[i], factorization,
                                     std::nullopt, &shape));
    } catch (const std::invalid_argument& e) {
      throw std::invalid_argument("batch[" + std::to_string(i) +
                                  "]: " + e.what());
    }
  }
}

std::vector<VectorValues> BatchedGradients::adjoint(
    const std::vector<VectorValues>& seeds) const {
  return queryEach(
      gradients_, seeds,
      [](size_t, const auto& g, const auto& seed) { return g.adjoint(seed); });
}

std::vector<Errors> BatchedGradients::pullback(
    const std::vector<VectorValues>& seeds) const {
  return queryEach(
      gradients_, seeds,
      [](size_t, const auto& g, const auto& seed) { return g.pullback(seed); });
}

std::vector<VectorValues> BatchedGradients::pushforward(
    const std::vector<Errors>& directions) const {
  return queryEach(gradients_, directions,
                   [](size_t, const auto& g, const auto& direction) {
                     return g.pushforward(direction);
                   });
}

std::vector<std::optional<Vector>> BatchedGradients::parameterGradient(
    const std::vector<VectorValues>& seeds,
    const ParameterTag& parameter) const {
  std::optional<DenseIndex> dimension;
  return queryEach(
      gradients_, seeds, [&](size_t i, const auto& g, const auto& seed) {
        auto contribution = g.parameterGradient(seed, parameter);
        checkParameterDimension(contribution, i, parameter, 0, dimension);
        return contribution;
      });
}

std::vector<std::optional<Vector>> BatchedGradients::noiseGradient(
    const std::vector<VectorValues>& seeds,
    const SharedNoiseModel& model) const {
  return queryEach(gradients_, seeds,
                   [&](size_t, const auto& g, const auto& seed) {
                     return g.noiseGradient(seed, model);
                   });
}

std::vector<BatchGradientContributions> BatchedGradients::backward(
    const std::vector<VectorValues>& seeds,
    const std::vector<ParameterTag>& parameterTags,
    const std::vector<SharedNoiseModel>& noiseModels) const {
  std::vector<std::optional<DenseIndex>> dimensions(parameterTags.size());
  return queryEach(
      gradients_, seeds,
      [&](size_t i, const Gradients& g, const VectorValues& seed) {
        const Errors residualCotangents = g.pullback(seed);
        BatchGradientContributions result;
        result.parameters.reserve(parameterTags.size());
        result.noise.reserve(noiseModels.size());
        for (size_t j = 0; j < parameterTags.size(); ++j) {
          const auto& tag = parameterTags[j];
          result.parameters.push_back(
              g.accumulateParameter(residualCotangents, tag));
          checkParameterDimension(result.parameters.back(), i, tag, j,
                                  dimensions[j]);
        }
        for (const auto& model : noiseModels) {
          result.noise.push_back(g.accumulateNoise(
              residualCotangents, Gradients::diagonalParameter(model)));
        }
        return result;
      });
}

}  // namespace gtsam
