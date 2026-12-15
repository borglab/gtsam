/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    HybridSmoother.cpp
 * @brief   An incremental smoother for hybrid factor graphs
 * @author  Varun Agrawal
 * @date    October 2022
 */

#include <gtsam/discrete/TableFactor.h>
#include <gtsam/hybrid/HybridSmoother.h>

#include <algorithm>
#include <cassert>
#include <unordered_set>

// #define DEBUG_SMOOTHER

namespace gtsam {

/* ************************************************************************* */
void HybridSmoother::reInitialize(HybridBayesNet&& hybridBayesNet) {
  hybridBayesNet_ = std::move(hybridBayesNet);
}

/* ************************************************************************* */
void HybridSmoother::reInitialize(HybridBayesNet& hybridBayesNet) {
  this->reInitialize(std::move(hybridBayesNet));
}

/* ************************************************************************* */
Ordering HybridSmoother::getOrdering(const HybridGaussianFactorGraph& factors,
                                     const KeySet& lastKeysToEliminate) {
  // Get all the discrete keys from the factors
  KeySet allDiscrete = factors.discreteKeySet();

  // Create KeyVector with continuous keys followed by discrete keys.
  KeyVector lastKeys;

  // Insert continuous keys first.
  for (auto& k : lastKeysToEliminate) {
    if (!allDiscrete.exists(k)) {
      lastKeys.push_back(k);
    }
  }

  // Insert discrete keys at the end
  std::copy(allDiscrete.begin(), allDiscrete.end(),
            std::back_inserter(lastKeys));

  // Get an ordering where the new keys are eliminated last
  Ordering ordering = Ordering::ColamdConstrainedLast(
      factors, KeyVector(lastKeys.begin(), lastKeys.end()), true);

  return ordering;
}

/* ************************************************************************* */
Ordering HybridSmoother::maybeComputeOrdering(
    const HybridGaussianFactorGraph& updatedGraph,
    const std::optional<Ordering> givenOrdering) {
  Ordering ordering;
  // If no ordering provided, then we compute one
  if (!givenOrdering.has_value()) {
    // Get the keys from the new factors
    KeySet continuousKeysToInclude;  // Scheme 1: empty, 15sec/2000, 64sec/3000
                                     // (69s without TF)
    // continuousKeysToInclude = newFactors.keys();  // Scheme 2: all,
    // 8sec/2000, 160sec/3000 continuousKeysToInclude = updatedGraph.keys();  //
    // Scheme 3: all, stopped after 80sec/2000

    // Since updatedGraph now has all the connected conditionals,
    // we can get the correct ordering.
    ordering = this->getOrdering(updatedGraph, continuousKeysToInclude);
  } else {
    ordering = *givenOrdering;
  }

  return ordering;
}

/* ************************************************************************* */
HybridGaussianFactorGraph HybridSmoother::removeFixedValues(
    const HybridGaussianFactorGraph& graph,
    const HybridGaussianFactorGraph& newFactors) {
  // Initialize graph
  HybridGaussianFactorGraph updatedGraph(graph);

  if (!marginalThreshold_) return updatedGraph;
  for (DiscreteKey dkey : newFactors.discreteKeys()) {
    Key key = dkey.first;
    if (fixedValues_.find(key) != fixedValues_.end()) {
      // Add corresponding discrete factor to reintroduce the information
      std::vector<double> probabilities(
          dkey.second, (1 - *marginalThreshold_) / dkey.second);
      probabilities[fixedValues_[key]] = *marginalThreshold_;
      DiscreteConditional dc(dkey, DiscreteKeys{}, probabilities);
      updatedGraph.push_back(dc);

      // Remove fixed value
      fixedValues_.erase(key);
    }
  }

  return updatedGraph;
}

/* ************************************************************************* */
/* Eliminate `graph` for an update that will be pruned.
 * The default ordering puts all discrete keys last, and sequential elimination
 * would split their joint into a chain, e.g. P(m1 | m2, m3) P(m2 | m3) P(m3),
 * which pruning then multiplies straight back into a joint over (m1, m2, m3).
 * Instead, eliminate the continuous keys first, and if one TableFactor already
 * spans every remaining discrete key and at most one other factor is left,
 * eliminate all discrete keys in one step into a single joint conditional.
 * Otherwise, e.g. when the discrete keys form independent groups, eliminate
 * them sequentially so no joint is formed across the groups.
 * Used only when the caller passes no ordering.
 */
static HybridBayesNet eliminateForPruning(
    const HybridGaussianFactorGraph& graph, const Ordering& ordering) {
  const size_t count = graph.discreteKeySet().size();
  if (count < 2 || count >= ordering.size())
    return *graph.eliminateSequential(ordering);

  const auto split =
      ordering.end() - static_cast<Ordering::difference_type>(count);
  auto [net, remaining] =
      graph.eliminatePartialSequential(Ordering(ordering.begin(), split));
  const Ordering discrete(split, ordering.end());
  // A full-scope table bounds the product's support. Keep sequential scaling
  // for longer products and avoid forming a joint across independent scopes.
  const bool hasJoint = std::any_of(
      remaining->begin(), remaining->end(), [count](const auto& factor) {
        return factor && factor->size() == count &&
               dynamic_cast<const TableFactor*>(factor.get());
      });
  if (hasJoint && remaining->size() <= 2) {
    net->push_back(EliminateHybrid(*remaining, discrete).first);
  } else {
    const auto suffix = remaining->eliminateSequential(discrete);
    for (const auto& conditional : *suffix) net->push_back(conditional);
  }
  return *net;
}

/* ************************************************************************* */
void HybridSmoother::update(const HybridNonlinearFactorGraph& newFactors,
                            const Values& initial,
                            std::optional<size_t> maxNrLeaves,
                            const std::optional<Ordering> given_ordering) {
  /* Only new keys take their values from `initial`. Existing keys keep the
   * stored linearization point, because the Bayes net's conditionals on them
   * are corrections from it; after relinearize it is no longer the caller's
   * guess, and linearizing the new factors at that guess would combine
   * corrections from different points.
   */
  for (const auto keyValue : initial) {
    if (!linearizationPoint_.exists(keyValue.key)) {
      linearizationPoint_.insert(keyValue.key, keyValue.value);
    }
  }
  HybridGaussianFactorGraph linearizedFactors =
      *newFactors.linearize(linearizationPoint_);

  // Record the new nonlinear factors for relinearization
  allFactors_.push_back(newFactors);

  const KeySet originalNewFactorKeys = newFactors.keys();
#ifdef DEBUG_SMOOTHER
  std::cout << "hybridBayesNet_ size before: " << hybridBayesNet_.size()
            << std::endl;
  std::cout << "newFactors size: " << newFactors.size() << std::endl;
#endif
  HybridGaussianFactorGraph updatedGraph;
  // Add the necessary conditionals from the previous timestep(s).
  std::tie(updatedGraph, hybridBayesNet_) =
      addConditionals(linearizedFactors, hybridBayesNet_);
#ifdef DEBUG_SMOOTHER
  // print size of newFactors, updatedGraph, hybridBayesNet_
  std::cout << "updatedGraph size: " << updatedGraph.size() << std::endl;
  std::cout << "hybridBayesNet_ size after: " << hybridBayesNet_.size()
            << std::endl;
  std::cout << "total size: " << updatedGraph.size() + hybridBayesNet_.size()
            << std::endl;
#endif

  if (marginalThreshold_) {
    // Reintroduce discrete keys for previously fixed values.
    // These discrete keys are introduced in newFactors.
    updatedGraph = removeFixedValues(updatedGraph, newFactors);
  }

  Ordering ordering = this->maybeComputeOrdering(updatedGraph, given_ordering);

#if GTSAM_HYBRID_TIMING
  gttic_(HybridSmootherEliminate);
#endif
  // Eliminate.
  HybridBayesNet bayesNetFragment =
      maxNrLeaves && !given_ordering
          ? eliminateForPruning(updatedGraph, ordering)
          : *updatedGraph.eliminateSequential(ordering);
#if GTSAM_HYBRID_TIMING
  gttoc_(HybridSmootherEliminate);
#endif

#ifdef DEBUG_SMOOTHER
  // Print discrete keys in the bayesNetFragment:
  std::cout << "Discrete keys in bayesNetFragment: ";
  for (auto& key : HybridFactorGraph(bayesNetFragment).discreteKeySet()) {
    std::cout << DefaultKeyFormatter(key) << " ";
  }
#endif

  /// Prune
  if (maxNrLeaves) {
#if GTSAM_HYBRID_TIMING
    gttic_(HybridSmootherPrune);
#endif
    // `pruneBayesNet` sets the leaves with 0 in discreteFactor to nullptr in
    // all the conditionals with the same keys in bayesNetFragment.
    DiscreteValues newlyFixedValues;
    bayesNetFragment = bayesNetFragment.prune(*maxNrLeaves, marginalThreshold_,
                                              &newlyFixedValues, tiePolicy_);
    // Insert or assign so it updates existing fixed values
    // instead of replacing them.
    fixedValues_.insert_or_assign(newlyFixedValues);

    // Pruning only restricted the conditionals that were just eliminated.
    // Older conditionals (hybrid and discrete) that pruning didn't touch
    // can still depend on a newly fixed mode, so we restrict them to the fixed
    // value as well. Otherwise they keep components for all values of the mode,
    // and choosing among them fails, or contradicts the fixed value, because
    // the mode no longer appears in any discrete conditional.
    if (!newlyFixedValues.empty()) {
      for (auto& conditional : hybridBayesNet_) {
        // Check if previous conditional has newly fixed discrete key, and only
        // restrict if it does so we don't unnecessarily reallocate.
        const DiscreteKeys& modes = conditional->discreteKeys();
        const bool dependsOnFixedMode = std::any_of(
            modes.begin(), modes.end(), [&](const DiscreteKey& mode) {
              return newlyFixedValues.count(mode.first) > 0;
            });
        // This conditional doesn't need to be updated so continue on.
        if (!dependsOnFixedMode) continue;

        if (conditional->isHybrid()) {
          conditional = std::static_pointer_cast<HybridConditional>(
              conditional->restrict(newlyFixedValues));
        } else if (auto discrete = conditional->asDiscrete()) {
          // A fixed mode can only be a parent here and the conditional with it
          // as a frontal was part of this update.
          // `choose` would silently ignore a fixed frontal, so check the
          // assumption in debug builds.
          assert(std::none_of(
              discrete->beginFrontals(), discrete->endFrontals(),
              [&](Key key) { return newlyFixedValues.count(key) > 0; }));
          conditional = std::make_shared<HybridConditional>(
              discrete->choose(newlyFixedValues));
        }
      }
    }
#if GTSAM_HYBRID_TIMING
    gttoc_(HybridSmootherPrune);
#endif
  }

#ifdef DEBUG_SMOOTHER
  // Print discrete keys in the bayesNetFragment:
  std::cout << "\nAfter pruning: ";
  for (auto& key : HybridFactorGraph(bayesNetFragment).discreteKeySet()) {
    std::cout << DefaultKeyFormatter(key) << " ";
  }
  std::cout << std::endl << std::endl;
#endif

  // Add the partial bayes net to the posterior bayes net.
  hybridBayesNet_.add(bayesNetFragment);
}

/* ************************************************************************* */
std::pair<HybridGaussianFactorGraph, HybridBayesNet>
HybridSmoother::addConditionals(const HybridGaussianFactorGraph& newFactors,
                                const HybridBayesNet& hybridBayesNet) const {
  HybridGaussianFactorGraph graph(newFactors);
  HybridBayesNet updatedHybridBayesNet(hybridBayesNet);

  KeySet involvedKeys = newFactors.keys();
  auto involved = [](const KeySet& involvedKeys, const Key& key) {
    return involvedKeys.find(key) != involvedKeys.end();
  };

  // If hybridBayesNet is not empty,
  // it means we have conditionals to add to the factor graph.
  if (!hybridBayesNet.empty()) {
    // We add all relevant hybrid conditionals on the last continuous variable
    // in the previous `hybridBayesNet` to the graph

    // New conditionals to add to the graph
    HybridBayesNet newConditionals;

    // NOTE(Varun) Using a for-range loop doesn't work since some of the
    // conditionals are invalid pointers

    // First get all the keys involved.
    // We do this by iterating over all conditionals, and checking if their
    // frontals are involved in the factor graph. If yes, then also make the
    // parent keys involved in the factor graph.
    for (size_t i = 0; i < hybridBayesNet.size(); i++) {
      auto conditional = hybridBayesNet.at(i);

      for (auto& key : conditional->frontals()) {
        if (involved(involvedKeys, key)) {
          // Add the conditional parents to involvedKeys
          // so we add those conditionals too.
          for (auto&& parentKey : conditional->parents()) {
            involvedKeys.insert(parentKey);
          }
          // Break so we don't add parents twice.
          break;
        }
      }
    }
#ifdef DEBUG_SMOOTHER
    PrintKeySet(involvedKeys);
#endif

    for (size_t i = 0; i < hybridBayesNet.size(); i++) {
      auto conditional = hybridBayesNet.at(i);

      for (auto& key : conditional->frontals()) {
        if (involved(involvedKeys, key)) {
          newConditionals.push_back(conditional);

          // Remove the conditional from the updated Bayes net
          auto it = find(updatedHybridBayesNet.begin(),
                         updatedHybridBayesNet.end(), conditional);
          updatedHybridBayesNet.erase(it);

          break;
        }
      }
    }

    graph.push_back(newConditionals);
  }

  return {graph, updatedHybridBayesNet};
}

/* ************************************************************************* */
HybridGaussianConditional::shared_ptr HybridSmoother::gaussianMixture(
    size_t index) const {
  return hybridBayesNet_.at(index)->asHybrid();
}

/* ************************************************************************* */
const HybridBayesNet& HybridSmoother::hybridBayesNet() const {
  return hybridBayesNet_;
}

/* ************************************************************************* */
HybridValues HybridSmoother::optimize() const {
  // Solve for the MPE
  DiscreteValues mpe = hybridBayesNet_.mpe();

  // Add fixed values to the MPE.
  mpe.insert(fixedValues_);

  // Given the MPE, compute the optimal continuous values.
  const VectorValues continuous = hybridBayesNet_.optimize(mpe);

  return HybridValues(continuous, mpe);
}

/* ************************************************************************* */
void HybridSmoother::relinearize(const std::optional<Ordering> givenOrdering) {
  /* Move the linearization point to the current estimate before linearizing.
   * The Bayes net's conditionals are on corrections from the point it was
   * linearized at. Moving the point by its solution while keeping that net
   * leaves the two out of step: later updates combine it with factors
   * linearized at the new point, and its solution would be added again.
   */
  Values point = linearizationPoint_.retract(optimize().continuous());

  // Build the new state in locals and install it only once elimination
  // succeeds, so a failure leaves the old point and Bayes net in step.
  HybridNonlinearFactorGraph factors = allFactors_.restrict(fixedValues_);
  HybridGaussianFactorGraph::shared_ptr linearized = factors.linearize(point);

  // Compute ordering if not given
  Ordering ordering = this->maybeComputeOrdering(*linearized, givenOrdering);

  HybridBayesNet::shared_ptr bayesNet =
      linearized->eliminateSequential(ordering);

  // Assign linearization point and all factors after elimination succeeds.
  linearizationPoint_ = std::move(point);
  allFactors_ = std::move(factors);

  reInitialize(*bayesNet);
}

/* ************************************************************************* */
Values HybridSmoother::linearizationPoint() const {
  return linearizationPoint_;
}

/* ************************************************************************* */
HybridNonlinearFactorGraph HybridSmoother::allFactors() const {
  return allFactors_;
}

/* ************************************************************************* */
double HybridSmoother::error(const HybridValues& x) const {
  return hybridBayesNet_.error(x);
}

/* ************************************************************************* */
double HybridSmoother::error(const VectorValues& x) const {
  DiscreteValues discreteAssignment = hybridBayesNet_.mpe();
  discreteAssignment.insert(fixedValues_);
  return hybridBayesNet_.error(HybridValues{x, discreteAssignment});
}

}  // namespace gtsam
