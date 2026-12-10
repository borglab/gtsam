/* GTSAM Copyright 2026, Georgia Tech Research Corporation. See LICENSE. */
#include <gtsam/nonlinear/BatchedGradients.h>

#include <stdexcept>

namespace gtsam {
namespace {

template <typename Input, typename Query>
auto queryEach(const std::vector<Gradients>& gradients,
               const std::vector<Input>& inputs, Query query) {
  if (inputs.size() != gradients.size())
    throw std::invalid_argument(
        "BatchedGradients requires one input per graph");
  std::vector<decltype(query(gradients.front(), inputs.front()))> results;
  results.reserve(inputs.size());
  for (size_t i = 0; i < inputs.size(); ++i)
    results.push_back(query(gradients[i], inputs[i]));
  return results;
}

}  // namespace

BatchedGradients::BatchedGradients(
    const std::vector<NonlinearFactorGraph>& graphs,
    const std::vector<Values>& solutions,
    Gradients::Factorization factorization) {
  if (graphs.size() != solutions.size())
    throw std::invalid_argument(
        "BatchedGradients requires one solution per graph");
  gradients_.reserve(graphs.size());
  for (size_t i = 0; i < graphs.size(); ++i)
    gradients_.emplace_back(graphs[i], solutions[i], factorization);
}

std::vector<VectorValues> BatchedGradients::adjoint(
    const std::vector<VectorValues>& seeds) const {
  return queryEach(gradients_, seeds, [](const auto& g, const auto& seed) {
    return g.adjoint(seed);
  });
}

std::vector<Errors> BatchedGradients::pullback(
    const std::vector<VectorValues>& seeds) const {
  return queryEach(gradients_, seeds, [](const auto& g, const auto& seed) {
    return g.pullback(seed);
  });
}

std::vector<VectorValues> BatchedGradients::pushforward(
    const std::vector<Errors>& directions) const {
  return queryEach(gradients_, directions,
                   [](const auto& g, const auto& direction) {
                     return g.pushforward(direction);
                   });
}

std::vector<std::optional<Vector>> BatchedGradients::parameterGradient(
    const std::vector<VectorValues>& seeds,
    const ParameterTag& parameter) const {
  return queryEach(gradients_, seeds, [&](const auto& g, const auto& seed) {
    return g.parameterGradient(seed, parameter);
  });
}

std::vector<std::optional<Vector>> BatchedGradients::noiseGradient(
    const std::vector<VectorValues>& seeds,
    const SharedNoiseModel& model) const {
  return queryEach(gradients_, seeds, [&](const auto& g, const auto& seed) {
    return g.noiseGradient(seed, model);
  });
}

std::vector<BatchGradientContributions> BatchedGradients::backward(
    const std::vector<VectorValues>& seeds,
    const std::vector<ParameterTag>& parameterTags,
    const std::vector<SharedNoiseModel>& noiseModels) const {
  return queryEach(
      gradients_, seeds, [&](const Gradients& g, const VectorValues& seed) {
        const Errors residualCotangents = g.pullback(seed);
        BatchGradientContributions result;
        result.parameters.reserve(parameterTags.size());
        result.noise.reserve(noiseModels.size());
        for (const auto& tag : parameterTags)
          result.parameters.push_back(
              g.accumulateParameter(residualCotangents, tag));
        for (const auto& model : noiseModels)
          result.noise.push_back(g.accumulateNoise(
              residualCotangents, Gradients::diagonalParameter(model)));
        return result;
      });
}

}  // namespace gtsam
