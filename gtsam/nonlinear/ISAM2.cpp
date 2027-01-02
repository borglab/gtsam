/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    ISAM2.cpp
 * @brief   Incremental update functionality (ISAM2) for BayesTree, with fluid
 * relinearization.
 * @author  Michael Kaess, Richard Roberts, Frank Dellaert
 */

#include <gtsam/nonlinear/ISAM2-impl.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/ISAM2Result.h>

#include <gtsam/base/debug.h>
#include <gtsam/base/timing.h>
#include <gtsam/inference/BayesTree-inst.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/linear/internal/PivotCheck.h>
#include <gtsam/linear/GaussianBayesTreeQueries.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/nonlinear/internal/RobustLinearization.h>

#include <algorithm>
#include <map>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>
#include <cassert>

using namespace std;

namespace gtsam {

// Use the same normalized pivot thresholds as the batch optimizers.
static double pivotTolerance(const ISAM2Params& params) {
  return params.factorization == ISAM2Params::QR
             ? GaussianBayesNet::qrPivotTolerance
             : GaussianBayesNet::choleskyPivotTolerance;
}

// Existing smart factors whose keys were extended must be relinearized in
// both the incremental and batch paths.
static void invalidateAugmentedFactorCache(const ISAM2UpdateParams& updateParams,
                                           GaussianFactorGraph* linearFactors) {
  if (!updateParams.newAffectedKeys) return;
  for (const auto& factorAddedKeys : *updateParams.newAffectedKeys) {
    linearFactors->at(factorAddedKeys.first).reset();
  }
}

// Instantiate base class
template class BayesTree<ISAM2Clique>;

/* ************************************************************************* */
ISAM2::ISAM2(const ISAM2Params& params)
    : params_(params), update_count_(0), nnzAfterLastReorder_(0) {
  if (std::holds_alternative<ISAM2DoglegParams>(params_.optimizationParams)) {
    doglegDelta_ =
        std::get<ISAM2DoglegParams>(params_.optimizationParams).initialDelta;
  }
}

/* ************************************************************************* */
ISAM2::ISAM2() : update_count_(0), nnzAfterLastReorder_(0) {
  if (std::holds_alternative<ISAM2DoglegParams>(params_.optimizationParams)) {
    doglegDelta_ =
        std::get<ISAM2DoglegParams>(params_.optimizationParams).initialDelta;
  }
}

/* ************************************************************************* */
bool ISAM2::equals(const ISAM2& other, double tol) const {
  return Base::equals(other, tol) && theta_.equals(other.theta_, tol) &&
         variableIndex_.equals(other.variableIndex_, tol) &&
         nonlinearFactors_.equals(other.nonlinearFactors_, tol) &&
         fixedVariables_ == other.fixedVariables_;
}

/* ************************************************************************* */
size_t ISAM2::treeNnz() const {
  size_t nnz = 0;
  for (const auto& root : roots_) root->nnz_internal(&nnz);
  return nnz;
}

/* ************************************************************************* */
GaussianFactorGraph ISAM2::relinearizeAffectedFactors(
    const ISAM2UpdateParams& updateParams, const FastList<Key>& affectedKeys,
    const KeySet& relinKeys, GaussianFactorGraph* crossingFactors) {
  gttic(relinearizeAffectedFactors);
  FactorIndexSet candidates =
      UpdateImpl::GetAffectedFactors(affectedKeys, variableIndex_);

  gttic(affectedKeysSet);
  // for fast lookup below
  KeySet affectedKeysSet;
  affectedKeysSet.insert(affectedKeys.begin(), affectedKeys.end());
  gttoc(affectedKeysSet);

  gttic(check_candidates_and_linearize);
  GaussianFactorGraph linearized;
  for (const FactorIndex idx : candidates) {
    bool inside = true;
    bool useCachedLinear = params_.cacheLinearizedFactors;
    for (Key key : nonlinearFactors_[idx]->keys()) {
      if (affectedKeysSet.find(key) == affectedKeysSet.end()) {
        inside = false;
        break;
      }
      if (useCachedLinear && relinKeys.find(key) != relinKeys.end())
        useCachedLinear = false;
    }
    if (inside) {
      // Robust weights on fixed variables follow the estimate, so the cached
      // linear factor is out of date.
      const NoiseModelFactor* reweighted =
          internal::asRobustOn(reweightedVariables(), nonlinearFactors_[idx]);
      GaussianFactor::shared_ptr linearFactor;
      if (useCachedLinear && !reweighted && linearFactors_[idx]) {
#ifdef GTSAM_EXTRA_CONSISTENCY_CHECKS
        assert(linearFactors_[idx]->keys() == nonlinearFactors_[idx]->keys());
#endif
        linearFactor = linearFactors_[idx];
      } else {
        linearFactor =
            reweighted ? internal::linearizeRobust(*reweighted, theta_, delta_)
                       : nonlinearFactors_[idx]->linearize(theta_);
#ifdef GTSAM_EXTRA_CONSISTENCY_CHECKS
        assert(!linearFactor ||
               linearFactor->keys() == nonlinearFactors_[idx]->keys());
#endif
        linearFactors_[idx] = linearFactor;
      }
      if (linearFactor) linearized.push_back(linearFactor);
    } else if (crossingFactors && params_.cacheLinearizedFactors &&
               linearFactors_[idx]) {
      // The candidate set contains each incident factor index only once.
      crossingFactors->push_back(linearFactors_[idx]);
    }
  }
  gttoc(check_candidates_and_linearize);

  return linearized;
}

/* ************************************************************************* */
void ISAM2::recalculate(const ISAM2UpdateParams& updateParams,
                        const KeySet& relinKeys, ISAM2Result* result) {
  gttic(recalculate);
  UpdateImpl::LogRecalculateKeys(*result);

  if (!result->markedKeys.empty() || !result->observedKeys.empty()) {
    // Remove top of Bayes tree and convert to a factor graph:
    // (a) For each affected variable, remove the corresponding clique and all
    // parents up to the root. (b) Store orphaned sub-trees \BayesTree_{O} of
    // removed cliques.
    GaussianBayesNet affectedBayesNet;
    Cliques orphans;
    this->removeTop(
        KeyVector(result->markedKeys.begin(), result->markedKeys.end()),
        &affectedBayesNet, &orphans);

    // FactorGraph<GaussianFactor> factors(affectedBayesNet);
    // bug was here: we cannot reuse the original factors, because then the
    // cached factors get messed up [all the necessary data is actually
    // contained in the affectedBayesNet, including what was passed in from the
    // boundaries, so this would be correct; however, in the process we also
    // generate new cached_ entries that will be wrong (ie. they don't contain
    // what would be passed up at a certain point if batch elimination was done,
    // but that's what we need); we could choose not to update cached_ from
    // here, but then the new information (and potentially different variable
    // ordering) is not reflected in the cached_ values which again will be
    // wrong] so instead we have to retrieve the original linearized factors AND
    // add the cached factors from the boundary

    // ordering provides all keys in conditionals, there cannot be others
    // because path to root included
    gttic(affectedKeys);
    FastList<Key> affectedKeys;
    for (const auto& conditional : affectedBayesNet)
      affectedKeys.insert(affectedKeys.end(), conditional->beginFrontals(),
                          conditional->endFrontals());
    gttoc(affectedKeys);

    KeySet affectedKeysSet;
    static const double kBatchThreshold = 0.65;
    const bool batch = affectedKeys.size() >= theta_.size() * kBatchThreshold;

    // Robust factors on fixed variables take their weights at the estimate. So
    // bring delta up to date for all factors that are linearized again: solve
    // the removed cliques, which removeTop() lists from the root down. A batch
    // step linearizes every factor, and needs the rest of the tree as well.
    // With ISAM2DoglegLineSearchParams, this is the full Gauss-Newton step.
    if (!deltaReplacedMask_.empty() && !reweightedVariables().empty()) {
      gttic(solve_for_robust_weights);
      for (const auto& conditional : affectedBayesNet)
        delta_.update(conditional->solve(delta_));
      if (batch) {
        Roots rest(orphans.begin(), orphans.end());
        rest.insert(rest.end(), roots_.begin(), roots_.end());
        DeltaImpl::UpdateGaussNewtonDelta(rest, KeySet(), 0.0, &delta_);
      }
    }

    if (batch) {
      // Reorder and re-eliminate the whole graph. The nonlinear
      // linearization points of unmarked variables have not changed.
      recalculateBatch(updateParams, relinKeys, &affectedKeysSet, result);
      result->batchReorderTriggered = true;
    } else {
      recalculateIncremental(updateParams, relinKeys, affectedKeys,
                             &affectedKeysSet, &orphans, result);
    }

    // Root clique variables for detailed results
    if (result->detail && params_.enableDetailedResults) {
      for (const auto& root : roots_)
        for (Key var : *root->conditional())
          result->detail->variableStatus[var].inRootClique = true;
    }

    // Update replaced keys mask (accumulates until back-substitution happens)
    deltaReplacedMask_.insert(affectedKeysSet.begin(), affectedKeysSet.end());
  }
}

/* ************************************************************************* */
void ISAM2::recalculateBatch(const ISAM2UpdateParams& updateParams,
                             const KeySet& relinKeys, KeySet* affectedKeysSet,
                             ISAM2Result* result) {
  gttic(recalculateBatch);

  gttic(add_keys);

  // copy the keys from the variableIndex_ to the affectedKeysSet
  for (const auto& [key, _] : variableIndex_) {
    affectedKeysSet->insert(key);
  }
  // Reuse the index unless removal requires a filtered copy. Batch reorders
  // without factor removal need no duplicate of the entire variable index.
  std::optional<VariableIndex> filteredVariableIndex;
  if (!result->unusedKeys.empty()) {
    filteredVariableIndex.emplace(variableIndex_);
    filteredVariableIndex->removeUnusedVariables(result->unusedKeys.begin(),
                                                  result->unusedKeys.end());
  }
  const VariableIndex& affectedFactorsVarIndex =
      filteredVariableIndex ? *filteredVariableIndex : variableIndex_;

  for (const Key key : result->unusedKeys) {
    affectedKeysSet->erase(key);
  }
  gttoc(add_keys);

  gttic(ordering);
  Ordering order;
  if (updateParams.constrainedKeys) {
    // Need to check for unusedKeys and filter them out from constrainedKeys
    FastMap<Key, int> constraintGroups;
    if (result->unusedKeys.empty()) {
      // All keys being used, no need to filter
      constraintGroups = *updateParams.constrainedKeys;
    } else {
      // Remove unused keys from the constraints
      for (auto it = updateParams.constrainedKeys->begin(),
                last = updateParams.constrainedKeys->end();
           it != last; it++) {
        if (result->unusedKeys.find(it->first) == result->unusedKeys.end()) {
          constraintGroups.insert(*it);
        }
      }
    }
    order =
        Ordering::ColamdConstrained(affectedFactorsVarIndex, constraintGroups);
  } else {
    if (theta_.size() > result->observedKeys.size()) {
      // Only if some variables are unconstrained
      FastMap<Key, int> constraintGroups;
      for (Key var : result->observedKeys) constraintGroups[var] = 1;
      order = Ordering::ColamdConstrained(affectedFactorsVarIndex,
                                          constraintGroups);
    } else {
      order = Ordering::Colamd(affectedFactorsVarIndex);
    }
  }
  gttoc(ordering);

  gttic(linearize);
  linearizeBatch(relinKeys, result->newFactorsIndices);
  gttoc(linearize);

  gttic(eliminate);
  ISAM2BayesTree::shared_ptr bayesTree =
      ISAM2JunctionTree(
          GaussianEliminationTree(linearFactors_, affectedFactorsVarIndex,
                                  order))
          .eliminate(params_.getEliminationFunction())
          .first;
  internal::HardColumns hardColumns;
  const auto diagonal =
      internal::unconstrainedHessianDiagonal(linearFactors_, &hardColumns);
  internal::checkTreePivots(*bayesTree, diagonal, pivotTolerance(params_),
                            &hardColumns);
  gttoc(eliminate);

  gttic(insert);
  roots_.clear();
  roots_.insert(roots_.end(), bayesTree->roots().begin(),
                bayesTree->roots().end());
  nodes_.clear();
  nodes_.insert(bayesTree->nodes().begin(), bayesTree->nodes().end());
  // This tree owns the cliques now, so spare the temporary one a teardown walk.
  bayesTree->clear();
  gttoc(insert);

  result->variablesReeliminated = affectedKeysSet->size();
  result->factorsRecalculated = nonlinearFactors_.size();

  // Reeliminated keys for detailed results
  if (result->detail && params_.enableDetailedResults) {
    for (Key key : theta_.keys()) {
      result->detail->variableStatus[key].isReeliminated = true;
    }
  }
}

/* ************************************************************************* */
void ISAM2::recalculateIncremental(const ISAM2UpdateParams& updateParams,
                                   const KeySet& relinKeys,
                                   const FastList<Key>& affectedKeys,
                                   KeySet* affectedKeysSet, Cliques* orphans,
                                   ISAM2Result* result) {
  gttic(recalculateIncremental);
  const bool debug = ISDEBUG("ISAM2 recalculate");

  // 2. Add the new factors \Factors' into the resulting factor graph
  FastList<Key> affectedAndNewKeys;
  affectedAndNewKeys.insert(affectedAndNewKeys.end(), affectedKeys.begin(),
                            affectedKeys.end());
  affectedAndNewKeys.insert(affectedAndNewKeys.end(),
                            result->observedKeys.begin(),
                            result->observedKeys.end());
  // Cached factors that connect affected keys to orphan subtrees contribute
  // to the original diagonal for pivot checks only. Adding them to the solve
  // would double-count their contribution through the cached Schur complements.
  GaussianFactorGraph crossingFactors;
  GaussianFactorGraph factors = relinearizeAffectedFactors(
      updateParams, affectedAndNewKeys, relinKeys, &crossingFactors);

  // Before adding Schur summaries, gather the original information incident
  // on the new frontals. Without a cache an orphan can hide original rows.
  const bool checkOriginal = params_.cacheLinearizedFactors || orphans->empty();
  VectorValues originalDiagonal;
  internal::HardColumns hardColumns;
  if (checkOriginal) {
    originalDiagonal =
        internal::unconstrainedHessianDiagonal(factors, &hardColumns);
    internal::addUnconstrainedDiagonal(crossingFactors, 0, originalDiagonal,
                                       &hardColumns);
  }

  if (debug) {
    factors.print("Relinearized factors: ");
    std::cout << "Affected keys: ";
    for (const Key key : affectedKeys) {
      std::cout << key << " ";
    }
    std::cout << std::endl;
  }

  // Reeliminated keys for detailed results
  if (result->detail && params_.enableDetailedResults) {
    for (Key key : affectedAndNewKeys) {
      result->detail->variableStatus[key].isReeliminated = true;
    }
  }

  result->variablesReeliminated = affectedAndNewKeys.size();
  result->factorsRecalculated = factors.size();

  gttic(cached);
  // Add the cached intermediate results from the boundary of the orphans...
  GaussianFactorGraph cachedBoundary =
      UpdateImpl::GetCachedBoundaryFactors(*orphans);
  if (debug) cachedBoundary.print("Boundary factors: ");
  factors.push_back(cachedBoundary);
  gttoc(cached);

  gttic(orphans);
  // Add the orphaned subtrees
  for (const auto& orphan : *orphans)
    factors.emplace_shared<BayesTreeOrphanWrapper<ISAM2::Clique> >(orphan);
  gttoc(orphans);

  // 3. Re-order and eliminate the factor graph into a Bayes net (Algorithm
  // [alg:eliminate]), and re-assemble into a new Bayes tree (Algorithm
  // [alg:BayesTree])

  gttic(reorder_and_eliminate);

  gttic(list_to_set);
  // create a partial reordering for the new and contaminated factors
  // result->markedKeys are passed in: those variables will be forced to the
  // end in the ordering
  affectedKeysSet->insert(result->markedKeys.begin(), result->markedKeys.end());
  affectedKeysSet->insert(affectedKeys.begin(), affectedKeys.end());
  gttoc(list_to_set);

  VariableIndex affectedFactorsVarIndex(factors);

  gttic(ordering_constraints);
  // Create ordering constraints
  FastMap<Key, int> constraintGroups;
  if (updateParams.constrainedKeys) {
    constraintGroups = *updateParams.constrainedKeys;
  } else {
    constraintGroups = FastMap<Key, int>();
    const int group =
        result->observedKeys.size() < affectedFactorsVarIndex.size() ? 1 : 0;
    for (Key var : result->observedKeys)
      constraintGroups.emplace(var, group);
  }

  // Remove unaffected keys from the constraints
  for (FastMap<Key, int>::iterator iter = constraintGroups.begin();
       iter != constraintGroups.end();
       /*Incremented in loop ++iter*/) {
    if (result->unusedKeys.exists(iter->first) ||
        !affectedKeysSet->exists(iter->first))
      constraintGroups.erase(iter++);
    else
      ++iter;
  }
  gttoc(ordering_constraints);

  // Generate ordering
  gttic(Ordering);
  const Ordering ordering =
      Ordering::ColamdConstrained(affectedFactorsVarIndex, constraintGroups);
  gttoc(Ordering);

  // Do elimination
  GaussianEliminationTree etree(factors, affectedFactorsVarIndex, ordering);
  auto bayesTree = ISAM2JunctionTree(etree)
                       .eliminate(params_.getEliminationFunction())
                       .first;
  // The new tree's node index excludes the reattached orphan subtrees.
  if (checkOriginal) {
    internal::checkTreePivots(*bayesTree, originalDiagonal,
                              pivotTolerance(params_), &hardColumns);
  }
  gttoc(reorder_and_eliminate);

  gttic(reassemble);
  roots_.insert(roots_.end(), bayesTree->roots().begin(),
                bayesTree->roots().end());
  nodes_.insert(bayesTree->nodes().begin(), bayesTree->nodes().end());
  // This tree owns the cliques now, so spare the temporary one a teardown walk.
  bayesTree->clear();
  gttoc(reassemble);

  // 4. The orphans have already been inserted during elimination
}

/* ************************************************************************* */
void ISAM2::addVariables(const Values& newTheta,
                         ISAM2Result::DetailedResults* detail) {
  gttic(addNewVariables);
  if (newTheta.empty()) return;

  theta_.insert(newTheta);
  if (ISDEBUG("ISAM2 AddVariables")) newTheta.print("The new variables are: ");
  // Add zeros into the VectorValues
  delta_.insert(newTheta.zeroVectors());
  deltaNewton_.insert(newTheta.zeroVectors());
  RgProd_.insert(newTheta.zeroVectors());

  // New keys for detailed results
  if (detail && params_.enableDetailedResults) {
    for (Key key : newTheta.keys()) {
      detail->variableStatus[key].isNew = true;
    }
  }
}

/* ************************************************************************* */
bool ISAM2::anyRobust(const NonlinearFactorGraph& factors) {
  return std::any_of(factors.begin(), factors.end(), internal::asRobust);
}

/* ************************************************************************* */
const KeySet& ISAM2::reweightedVariables() const {
  static const KeySet none;
  const bool dogleg =
      std::holds_alternative<ISAM2DoglegParams>(params_.optimizationParams);
  return hasRobustFactors_ && !dogleg ? fixedVariables_ : none;
}

/* ************************************************************************* */
void ISAM2::linearizeAll() {
  linearFactors_ = *internal::linearize(nonlinearFactors_, theta_, delta_,
                                        reweightedVariables());
}

/* ************************************************************************* */
void ISAM2::linearizeBatch(const KeySet& relinKeys,
                           const FactorIndices& newFactorsIndices) {
  // If every linearization point moved and there are no new factors, there
  // is nothing to gain from checking individual cache entries.
  if (!params_.cacheLinearizedFactors ||
      (newFactorsIndices.empty() && relinKeys.size() == theta_.size())) {
    linearizeAll();
    return;
  }

  // New factors were already linearized at the updated theta by
  // linearizeNewFactors(), even if they touch a relinearized key. Removed
  // indices are cleared by pushBackFactors(), and reused slots hold the new
  // factor's linearization, not that of their previous occupant.
  assert(linearFactors_.size() == nonlinearFactors_.size());
  // Use the existing variable-to-factor index instead of inspecting every
  // factor's keys, especially when only a small subset was relinearized.
  std::vector<bool> stale(nonlinearFactors_.size(), false);
  for (Key key : relinKeys) {
    const auto it = variableIndex_.find(key);
    if (it != variableIndex_.end()) {
      for (const auto index : it->second) stale[index] = true;
    }
  }
  for (const auto index : newFactorsIndices) stale[index] = false;

  NonlinearFactorGraph dirty;
  FactorIndices dirtyIndices;
  const KeySet& fixed = reweightedVariables();
  for (size_t i = 0; i < nonlinearFactors_.size(); ++i) {
    const auto& factor = nonlinearFactors_[i];
    if (!factor) {
      linearFactors_[i].reset();
      continue;
    }

    // Smart factor cache entries have already been invalidated by update().
    // Robust factors on fixed variables use the estimate's delta for their
    // weights, even when theta did not change.
    const bool reweighted = !fixed.empty() && internal::asRobustOn(fixed, factor);
    if (!linearFactors_[i] || reweighted || stale[i]) {
      dirty.push_back(factor);
      dirtyIndices.push_back(i);
    }
  }

  // Keep the ordinary graph linearization (including its parallel path and
  // fixed-variable robust reweighting). Scatter back into the original factor
  // slots so VariableIndex and GaussianEliminationTree see the same graph.
  if (dirty.empty()) return;
  const auto linearized = internal::linearize(dirty, theta_, delta_, fixed);
  for (size_t j = 0; j < dirtyIndices.size(); ++j) {
    linearFactors_[dirtyIndices[j]] = (*linearized)[j];
  }
}

/* ************************************************************************* */
void ISAM2::removeVariables(const KeySet& unusedKeys) {
  gttic(removeVariables);

  // Values added before any factor references them have no VariableIndex
  // entry, but still need the remaining ISAM2 state removed.
  KeySet indexedUnusedKeys;
  for (Key key : unusedKeys) {
    if (variableIndex_.find(key) != variableIndex_.end()) {
      indexedUnusedKeys.insert(key);
    }
  }
  variableIndex_.removeUnusedVariables(indexedUnusedKeys.begin(),
                                       indexedUnusedKeys.end());
  for (Key key : unusedKeys) {
    delta_.erase(key);
    deltaNewton_.erase(key);
    RgProd_.erase(key);
    deltaReplacedMask_.erase(key);
    Base::nodes_.unsafe_erase(key);
    theta_.erase(key);
    fixedVariables_.erase(key);
  }
}

/* ************************************************************************* */
ISAM2Result ISAM2::update(
    const NonlinearFactorGraph& newFactors, const Values& newTheta,
    const FactorIndices& removeFactorIndices,
    const std::optional<FastMap<Key, int> >& constrainedKeys,
    const std::optional<FastList<Key> >& noRelinKeys,
    const std::optional<FastList<Key> >& extraReelimKeys,
    bool force_relinearize) {
  ISAM2UpdateParams params;
  params.constrainedKeys = constrainedKeys;
  params.extraReelimKeys = extraReelimKeys;
  params.force_relinearize = force_relinearize;
  params.noRelinKeys = noRelinKeys;
  params.removeFactorIndices = removeFactorIndices;

  return update(newFactors, newTheta, params);
}

/* ************************************************************************* */
ISAM2Result ISAM2::update(const NonlinearFactorGraph& newFactors,
                          const Values& newTheta,
                          const ISAM2UpdateParams& updateParams) {
  gttic(ISAM2_update);
  this->update_count_ += 1;
  UpdateImpl::LogStartingUpdate(newFactors, *this);
  ISAM2Result result(params_.enableDetailedResults);
  UpdateImpl update(params_, updateParams);

  // Initialize any new variables \Theta_{new} and add
  // \Theta:=\Theta\cup\Theta_{new}.
  // Needed before delta update if using Dogleg optimizer.
  addVariables(newTheta, result.details());

  // Update delta if we need it to check relinearization later
  if (update.relinarizationNeeded(update_count_) && !deltaReplacedMask_.empty())
    updateDelta(updateParams.forceFullSolve);

  // 1. Add any new factors \Factors:=\Factors\cup\Factors'.
  hasRobustFactors_ = hasRobustFactors_ || anyRobust(newFactors);
  update.pushBackFactors(newFactors, &nonlinearFactors_, &linearFactors_,
                         &variableIndex_, &result.newFactorsIndices,
                         &result.keysWithRemovedFactors);
  update.computeUnusedKeys(newFactors, variableIndex_,
                           result.keysWithRemovedFactors, &result.unusedKeys);

  // 2. Compute new error to check for relinearization
  if (params_.evaluateNonlinearError)
    update.error(nonlinearFactors_, calculateEstimate(), &result.errorBefore);

  // 3. Mark linear update
  update.gatherInvolvedKeys(newFactors, nonlinearFactors_,
                            result.keysWithRemovedFactors, &result.markedKeys);
  update.updateKeys(result.markedKeys, &result);

  KeySet relinKeys;
  result.variablesRelinearized = 0;
  if (update.relinarizationNeeded(update_count_)) {
    // 4. Mark keys in \Delta above threshold \beta:
    relinKeys = update.gatherRelinearizeKeys(roots_, delta_, fixedVariables_,
                                             &result.markedKeys);
    update.recordRelinearizeDetail(relinKeys, result.details());
    if (!relinKeys.empty()) {
      // 5. Mark cliques that involve marked variables \Theta_{J} and ancestors.
      update.findFluid(roots_, relinKeys, &result.markedKeys, result.details());
      // 6. Update linearization point for marked variables:
      // \Theta_{J}:=\Theta_{J}+\Delta_{J}.
      theta_.retractMasked(delta_, relinKeys);
      // Robust weights need theta + delta to stay at the estimate.
      if (!reweightedVariables().empty()) {
        for (Key key : relinKeys) delta_.at(key).setZero();
      }
    }
    result.variablesRelinearized = result.markedKeys.size();
  }

  // 7. Linearize new factors
  update.linearizeNewFactors(newFactors, theta_, nonlinearFactors_.size(),
                             result.newFactorsIndices, &linearFactors_);
  update.augmentVariableIndex(newFactors, result.newFactorsIndices,
                              &variableIndex_);

  invalidateAugmentedFactorCache(updateParams, &linearFactors_);

  // 8. Check whether adaptive reorder should force a batch recalculation.
  // If fill-in has grown past the threshold, mark all keys so that
  // recalculate() takes the batch path.
  if (params_.enableAdaptiveReorder && nnzAfterLastReorder_ > 0 &&
      !roots_.empty()) {
    const size_t currentNnz = treeNnz();
    if (static_cast<double>(currentNnz) / static_cast<double>(nnzAfterLastReorder_)
        > params_.adaptiveReorderThreshold) {
      for (const auto& [key, _] : variableIndex_) {
        result.markedKeys.insert(key);
      }
      result.batchReorderTriggered = true;
    }
  }

  // 9. Redo top of Bayes tree and update data structures
  recalculate(updateParams, relinKeys, &result);
  if (!result.unusedKeys.empty()) removeVariables(result.unusedKeys);
  result.cliques = this->nodes().size();

  // Counting nonzeros traverses every clique. Keep this global work out of
  // ordinary incremental updates unless the caller requests it.
  if (params_.enableAdaptiveReorder || params_.enableDetailedResults) {
    result.treeNnz = treeNnz();
    // Update baseline on first update or after any batch reorder (adaptive or
    // the existing 65% affected-variables threshold).
    if (nnzAfterLastReorder_ == 0 || result.batchReorderTriggered) {
      nnzAfterLastReorder_ = result.treeNnz;
    }
  }

  if (params_.evaluateNonlinearError)
    update.error(nonlinearFactors_, calculateEstimate(), &result.errorAfter);
  return result;
}

/* ************************************************************************* */
void ISAM2::marginalizeLeaves(
    const FastList<Key>& leafKeysList,
    FactorIndices* marginalFactorsIndices,
    FactorIndices* deletedFactorsIndices) {
  // Convert to ordered set
  KeySet leafKeys(leafKeysList.begin(), leafKeysList.end());

  // Keep track of marginal factors - map from clique to the marginal factors
  // that should be incorporated into it, passed up from it's children.
  //  multimap<sharedClique, GaussianFactor::shared_ptr> marginalFactors;
  map<Key, vector<GaussianFactor::shared_ptr> > marginalFactors;

  // Keep track of variables removed in subtrees
  KeySet leafKeysRemoved;

  // Keep track of factors that get summarized by removing cliques
  FactorIndexSet factorIndicesToRemove;

  // Remove the subtree and throw away the cliques
  auto trackingRemoveSubtree = [&](const sharedClique& subtreeRoot) {
    const Cliques removedCliques = this->removeSubtree(subtreeRoot);
    for (const sharedClique& removedClique : removedCliques) {
      auto cg = removedClique->conditional();
      marginalFactors.erase(cg->front());
      leafKeysRemoved.insert(cg->beginFrontals(), cg->endFrontals());
      for (Key frontal : cg->frontals()) {
        // Add to factors to remove
        const auto& involved = variableIndex_[frontal];
        factorIndicesToRemove.insert(involved.begin(), involved.end());
#if !defined(NDEBUG)
        // Check for non-leaf keys
        if (!leafKeys.exists(frontal))
          throw std::runtime_error(
              "Requesting to marginalize variables that are not leaves, "
              "the ISAM2 object is now in an inconsistent state so should "
              "no longer be used.");
#endif
      }
    }
    return removedCliques;
  };

  // Remove each variable and its subtrees
  for (Key j : leafKeys) {
    if (!leafKeysRemoved.exists(j)) {  // If the index was not already removed
                                       // by removing another subtree

      // Traverse up the tree to find the root of the marginalized subtree
      sharedClique clique = nodes_[j];
      while (clique->parent_.use_count() != 0) {
        // Check if parent contains a marginalized leaf variable.  Only need to
        // check the first variable because it is the closest to the leaves.
        sharedClique parent = clique->parent();
        if (!leafKeys.exists(parent->conditional()->front())) break;
        // Processing the parent only removes (and summarizes) this clique if
        // it depends on a marginalized variable. Otherwise, e.g. a leaf whose
        // separator holds only kept variables below a parent that mixes
        // marginalized and kept frontals, marginalize it here.
        const auto parents = clique->conditional()->parents();
        if (std::none_of(parents.begin(), parents.end(),
                         [&](Key key) { return leafKeys.exists(key); }))
          break;
        clique = parent;
      }

      // See if we should remove the whole clique
      bool marginalizeEntireClique = true;
      for (Key frontal : clique->conditional()->frontals()) {
        if (!leafKeys.exists(frontal)) {
          marginalizeEntireClique = false;
          break;
        }
      }

      // Remove either the whole clique or part of it
      if (marginalizeEntireClique) {
        // Remove the whole clique and its subtree, and keep the marginal
        // factor.
        auto marginalFactor = clique->cachedFactor();
        // We do not need the marginal factors associated with this clique
        // because their information is already incorporated in the new
        // marginal factor.  So, now associate this marginal factor with the
        // parent of this clique. If the clique is a root and has no parent, then
        // we can discard it without keeping track of the marginal factor.
        if (clique->parent()) {
            marginalFactors[clique->parent()->conditional()->front()].push_back(
                    marginalFactor);
        }
        // Now remove this clique and its subtree - all of its marginal
        // information has been stored in marginalFactors.
        trackingRemoveSubtree(clique);
      } else {
        // Reeliminate the current clique and the marginals from its children,
        // then keep only the marginal on the non-marginalized variables.  We
        // get the childrens' marginals from any existing children, plus
        // the marginals from the marginalFactors multimap, which come from any
        // subtrees already marginalized out.

        // Add child marginals and remove marginalized subtrees
        GaussianFactorGraph graph;
        KeySet factorsInSubtreeRoot;
        Cliques subtreesToRemove;
        for (const sharedClique& child : clique->children) {
          // Remove subtree if child depends on any marginalized keys
          for (Key parent : child->conditional()->parents()) {
            if (leafKeys.exists(parent)) {
              subtreesToRemove.push_back(child);
              graph.push_back(child->cachedFactor());  // Add child marginal
              break;
            }
          }
        }
        Cliques childrenRemoved;
        for (const sharedClique& subtree : subtreesToRemove) {
          const Cliques removed = trackingRemoveSubtree(subtree);
          childrenRemoved.insert(childrenRemoved.end(), removed.begin(),
                                 removed.end());
        }

        // Add the factors that are pulled into the current clique by the
        // marginalized variables. These are the factors that involve
        // *marginalized* frontal variables in this clique but do not involve
        // frontal variables of any of its children.
        // TODO(dellaert): reuse cached linear factors
        KeySet factorsFromMarginalizedInClique_step1;
        for (Key frontal : clique->conditional()->frontals()) {
          if (leafKeys.exists(frontal))
            factorsFromMarginalizedInClique_step1.insert(
                variableIndex_[frontal].begin(), variableIndex_[frontal].end());
        }
        // Remove any factors in subtrees that we're removing at this step
        for (const sharedClique& removedChild : childrenRemoved) {
          for (Key indexInClique : removedChild->conditional()->frontals()) {
            for (Key factorInvolving : variableIndex_[indexInClique]) {
              factorsFromMarginalizedInClique_step1.erase(factorInvolving);
            }
          }
        }
        // Create factor graph from factor indices. Linearizing a reweighted
        // factor again would change its weights, so take the linear factor that
        // the clique was eliminated with.
        for (const auto index : factorsFromMarginalizedInClique_step1) {
          const auto& factor = nonlinearFactors_[index];
          graph.push_back(internal::asRobustOn(reweightedVariables(), factor)
                              ? linearFactors_[index]
                              : factor->linearize(theta_));
        }

        // Reeliminate the linear graph to get the marginal and discard the
        // conditional
        auto cg = clique->conditional();
        const KeySet cliqueFrontals(cg->beginFrontals(), cg->endFrontals());
        KeyVector cliqueFrontalsToEliminate;
        std::set_intersection(cliqueFrontals.begin(), cliqueFrontals.end(),
                              leafKeys.begin(), leafKeys.end(),
                              std::back_inserter(cliqueFrontalsToEliminate));
        auto eliminationResult1 = params_.getEliminationFunction()(
            graph, Ordering(cliqueFrontalsToEliminate));

        // Add the resulting marginal
        if (eliminationResult1.second)
          marginalFactors[cg->front()].push_back(eliminationResult1.second);

        // Split the current clique
        // Find the position of the last leaf key in this clique
        DenseIndex nToRemove = 0;
        while (leafKeys.exists(cg->keys()[nToRemove])) ++nToRemove;

        // Make the clique's matrix appear as a subset
        const DenseIndex oldRowStart = cg->matrixObject().rowStart();
        const DenseIndex dimToRemove = cg->matrixObject().offset(nToRemove);
        cg->matrixObject().firstBlock() += nToRemove;
        cg->matrixObject().rowStart() = dimToRemove;

        // The noise model holds one sigma per row of the original conditional.
        // Drop the sigmas of the rows that were removed, so that each remaining
        // row keeps its own (a Constrained model would otherwise mark soft rows
        // as hard). offset() is absolute, so subtract the old rowStart(): an
        // earlier split has already hidden (and dropped) the rows before it.
        if (cg->get_model() && dimToRemove > oldRowStart) {
          const Vector sigmas = cg->get_model()->sigmas();
          const Vector remaining =
              sigmas.tail(sigmas.size() - (dimToRemove - oldRowStart));
          cg->setModel((remaining.array() == 0.0).any(), remaining);
        }

        // Change the keys in the clique
        KeyVector originalKeys;
        originalKeys.swap(cg->keys());
        cg->keys().assign(originalKeys.begin() + nToRemove, originalKeys.end());
        cg->nrFrontals() -= nToRemove;

        // Add to factorIndicesToRemove any factors involved in frontals of
        // current clique
        for (Key frontal : cliqueFrontalsToEliminate) {
          const auto& involved = variableIndex_[frontal];
          factorIndicesToRemove.insert(involved.begin(), involved.end());
        }

        // Add removed keys
        leafKeysRemoved.insert(cliqueFrontalsToEliminate.begin(),
                               cliqueFrontalsToEliminate.end());
      }
    }
  }

  // At this point we have updated the BayesTree, now update the remaining iSAM2
  // data structures

  // Remove the factors to remove that will be summarized in marginal factors
  NonlinearFactorGraph removedFactors;
  for (const auto index : factorIndicesToRemove) {
    removedFactors.push_back(nonlinearFactors_[index]);
    nonlinearFactors_.remove(index);
    linearFactors_.remove(index);
  }
  variableIndex_.remove(factorIndicesToRemove.begin(),
                        factorIndicesToRemove.end(), removedFactors);

  // Gather factors to add - the new marginal factors
  GaussianFactorGraph factorsToAdd{};
  NonlinearFactorGraph nonlinearFactorsToAdd{};
  for (const auto& key_factors : marginalFactors) {
    for (const auto& factor : key_factors.second) {
      if (factor) {
        factorsToAdd.push_back(factor);
        nonlinearFactorsToAdd.emplace_shared<LinearContainerFactor>(factor);
        for (Key factorKey : *factor) {
          fixedVariables_.insert(factorKey);
        }
      }
    }
  }
  // Add the nonlinear factors and keep track of the new factor indices
  auto newFactorIndices = nonlinearFactors_.add_factors(nonlinearFactorsToAdd,
                                                        params_.findUnusedFactorSlots);
  // Add cached linear factors.
  linearFactors_.resize(nonlinearFactors_.size());
  for (std::size_t i = 0; i < nonlinearFactorsToAdd.size(); ++i){
    linearFactors_[newFactorIndices[i]] = factorsToAdd[i];
  }
  // Augment the variable index
  variableIndex_.augment(factorsToAdd, newFactorIndices);

  // Remove the marginalized variables
  removeVariables(KeySet(leafKeys.begin(), leafKeys.end()));

  if (deletedFactorsIndices) {
    deletedFactorsIndices->assign(factorIndicesToRemove.begin(),
                                  factorIndicesToRemove.end());
  }
  if (marginalFactorsIndices){
    *marginalFactorsIndices = std::move(newFactorIndices);
  }
}

/** An added function specifically to return the marginalFactorIndices
 * and deletedFactorIndices. Made for the python wrapping
 * of marginalizeLeaves
 */
std::pair<FactorIndices, FactorIndices> ISAM2::marginalizeLeavesWithIndices(const FastList<Key>& leafKeys) {
  FactorIndices marginal;
  FactorIndices deleted;

  marginalizeLeaves(
      leafKeys,
      &marginal,
      &deleted);

  return {marginal, deleted};
}

/* ************************************************************************* */
// Marked const but actually changes mutable delta
void ISAM2::updateDelta(bool forceFullSolve) const {
  gttic(updateDelta);
  if (std::holds_alternative<ISAM2GaussNewtonParams>(params_.optimizationParams)) {
    // If using Gauss-Newton, update with wildfireThreshold
    const ISAM2GaussNewtonParams& gaussNewtonParams =
        std::get<ISAM2GaussNewtonParams>(params_.optimizationParams);
    const double effectiveWildfireThreshold =
        forceFullSolve ? 0.0 : gaussNewtonParams.wildfireThreshold;
    gttic(Wildfire_update);
    DeltaImpl::UpdateGaussNewtonDelta(roots_, deltaReplacedMask_,
                                      effectiveWildfireThreshold, &delta_);
    deltaReplacedMask_.clear();
    gttoc(Wildfire_update);

  } else if (std::holds_alternative<ISAM2DoglegParams>(params_.optimizationParams)) {
    if (!doglegDelta_) {
      throw std::logic_error("iSAM2: missing Dogleg trust region radius");
    }
    const ISAM2DoglegParams& doglegParams =
        std::get<ISAM2DoglegParams>(params_.optimizationParams);
    const double effectiveWildfireThreshold =
        forceFullSolve ? 0.0 : doglegParams.wildfireThreshold;

    // Do one Dogleg iteration
    gttic(Dogleg_Iterate);

    // Compute Newton's method step
    gttic(Wildfire_update);
    DeltaImpl::UpdateGaussNewtonDelta(
        roots_, deltaReplacedMask_, effectiveWildfireThreshold, &deltaNewton_);
    gttoc(Wildfire_update);

    // Compute steepest descent step
    const VectorValues gradAtZero = this->gradientAtZero();  // Compute gradient
    DeltaImpl::UpdateRgProd(roots_, deltaReplacedMask_, gradAtZero,
                            &RgProd_);  // Update RgProd
    const VectorValues dx_u =
        VectorValues::Zero(deltaNewton_)
            .update(DeltaImpl::ComputeGradientSearch(gradAtZero, RgProd_));
    // Clear replaced keys mask because now we've updated deltaNewton_ and
    // RgProd_
    deltaReplacedMask_.clear();

    // Compute dogleg point
    DoglegOptimizerImpl::IterationResult doglegResult(
        DoglegOptimizerImpl::Iterate(
            *doglegDelta_, doglegParams.adaptationMode, dx_u, deltaNewton_,
            *this, nonlinearFactors_, theta_, nonlinearFactors_.error(theta_),
            doglegParams.verbose));
    gttoc(Dogleg_Iterate);

    gttic(Copy_dx_d);
    // Update Delta and linear step
    doglegDelta_ = doglegResult.delta;
    // Copy the VectorValues containing with the linear solution
    delta_ = doglegResult.dx_d;
    gttoc(Copy_dx_d);
  } else if (std::holds_alternative<ISAM2DoglegLineSearchParams>(
                 params_.optimizationParams)) {
    const ISAM2DoglegLineSearchParams& isamDllsParams =
        std::get<ISAM2DoglegLineSearchParams>(params_.optimizationParams);
    const double effectiveWildfireThreshold =
        forceFullSolve ? 0.0 : isamDllsParams.getWildfireThreshold();

    // Timer start
    gttic(DoglegLineSearch_Iterate);

    // Compute Newton's method step
    gttic(Wildfire_update);
    DeltaImpl::UpdateGaussNewtonDelta(
        roots_, deltaReplacedMask_, effectiveWildfireThreshold, &deltaNewton_);
    gttoc(Wildfire_update);

    // Compute steepest descent step
    const VectorValues gradAtZero = this->gradientAtZero();
    DeltaImpl::UpdateRgProd(roots_, deltaReplacedMask_, gradAtZero, &RgProd_);
    const VectorValues dx_u =
        VectorValues::Zero(deltaNewton_)
            .update(DeltaImpl::ComputeGradientSearch(gradAtZero, RgProd_));
    deltaReplacedMask_.clear();

    // Do the DogLeg Line Search
    DoglegOptimizerImpl::IterationResult doglegResult(
        DoglegLineSearchImpl::Iterate(isamDllsParams.dllsParams, dx_u,
                                      deltaNewton_, *this, nonlinearFactors_,
                                      theta_));

    // Update Delta and linear step
    delta_ = doglegResult.dx_d;
    gttoc(DoglegLineSearch_Iterate);
  } else {
    throw std::runtime_error("iSAM2: unknown ISAM2Params type");
  }
}

/* ************************************************************************* */
Values ISAM2::calculateEstimate() const {
  gttic(ISAM2_calculateEstimate);
  const VectorValues& delta(getDelta());
  gttic(Expmap);
  return theta_.retract(delta);
  gttoc(Expmap);
}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/* ************************************************************************* */
const Value& ISAM2::calculateEstimate(Key key) const {
  const Vector& delta = getDelta()[key];
  return *theta_.at(key).retract_(delta);
}
#endif

/* ************************************************************************* */
Values ISAM2::calculateEstimate(const KeyVector& keys) const {
  return theta_.retract(getDelta(), keys);
}

/* ************************************************************************* */
Values ISAM2::calculateBestEstimate() const {
  updateDelta(true);  // Force full solve when updating delta_
  return theta_.retract(delta_);
}

/* ************************************************************************* */
Matrix ISAM2::marginalInformation(Key key) const {
  return internal::marginalInformation(*this, key,
                                       params_.getEliminationFunction());
}

/* ************************************************************************* */
Matrix ISAM2::marginalCovariance(Key key) const {
  return internal::jointMarginalCovariance(*this, KeyVector{key},
                                           params_.getEliminationFunction())
      .fullMatrix();
}

/* ************************************************************************* */
KeyMatrixMap ISAM2::marginalCovariances(const KeySet& queryKeys) const {
  return internal::marginalCovariances(*this, queryKeys);
}

/* ************************************************************************* */
JointMarginal ISAM2::jointMarginalCovariance(
    const KeyVector& queryKeys) const {
  return internal::jointMarginalCovariance(*this, queryKeys,
                                           params_.getEliminationFunction());
}

/* ************************************************************************* */
JointMarginal ISAM2::jointMarginalInformation(
    const KeyVector& queryKeys) const {
  return internal::jointMarginalInformation(*this, queryKeys,
                                            params_.getEliminationFunction());
}

/* ************************************************************************* */
const VectorValues& ISAM2::getDelta() const {
  if (!deltaReplacedMask_.empty()) updateDelta();
  return delta_;
}

/* ************************************************************************* */
double ISAM2::error(const VectorValues& x) const {
  return GaussianFactorGraph(*this).error(x);
}

/* ************************************************************************* */
VectorValues ISAM2::gradientAtZero() const {
  // Create result
  VectorValues g;
  bool hasConstrainedConditional = false;

  // Sum up contributions for each clique
  for (const auto& root : this->roots())
    root->addGradientAtZero(&g, &hasConstrainedConditional);

  if (!hasConstrainedConditional) return g;

  // A constrained conditional makes the corresponding frontal gradient
  // components undefined. Find those components only for constrained trees.
  FastMap<Key, std::vector<char>> constrainedComponents;
  for (const auto& [key, clique] : this->nodes()) {
    const auto& conditional = clique->conditional();
    if (key != conditional->firstFrontalKey()) continue;

    const auto& model = conditional->get_model();
    if (!model || !model->isConstrained()) continue;
    const auto constrainedModel =
        std::dynamic_pointer_cast<noiseModel::Constrained>(model);
    if (!constrainedModel) continue;

    DenseIndex position = 0;
    for (auto it = conditional->beginFrontals();
         it != conditional->endFrontals(); ++it) {
      const DenseIndex dim = conditional->getDim(it);
      auto& mask = constrainedComponents[*it];
      if (mask.empty()) mask.assign(static_cast<size_t>(dim), 0);
      for (DenseIndex i = 0; i < dim; ++i) {
        mask[static_cast<size_t>(i)] =
            constrainedModel->constrained(static_cast<size_t>(position + i));
      }
      position += dim;
    }
  }

  for (const auto& [key, mask] : constrainedComponents) {
    Vector& gradient = g.at(key);
    for (size_t i = 0; i < mask.size(); ++i) {
      if (mask[i]) gradient(static_cast<DenseIndex>(i)) = 0.0;
    }
  }

  return g;
}

/* ************************************************************************* */
std::pair<KeySet, bool> ISAM2::predictUpdateInfo(
    const NonlinearFactorGraph& newFactors, const Values& newTheta,
    const ISAM2UpdateParams& updateParams) const {
  // Temp variables required by inputs below
  ISAM2Result result;
  UpdateImpl update(params_, updateParams);

  // Note: increment by one as we are performing a one step look ahead
  const bool relinearize = update.relinarizationNeeded(update_count_ + 1);
  if (relinearize && !deltaReplacedMask_.empty())
    updateDelta(updateParams.forceFullSolve);

  // Gather the Keys involved from update params
  update.computeUnusedKeys(newFactors, variableIndex_,
                           result.keysWithRemovedFactors, &result.unusedKeys);
  update.gatherInvolvedKeys(newFactors, nonlinearFactors_,
                            result.keysWithRemovedFactors, &result.markedKeys);
  update.updateKeys(result.markedKeys, &result);

  // Gather keys involved due to relinearization threshold
  KeySet relinKeys;
  if (relinearize) {
    relinKeys = update.gatherRelinearizeKeys(roots_, delta_, fixedVariables_,
                                             &result.markedKeys);
    if (!relinKeys.empty())
      update.findFluid(roots_, relinKeys, &result.markedKeys, result.details());
  }
  // Get the top of the bayes tree affected by all the involved keys
  KeySet affectedKeys = collectAffectedKeys(
      KeyVector(result.markedKeys.begin(), result.markedKeys.end()));
  // Add the new keys to get the entire set of keys affected by the update
  KeySet newKeys = newFactors.keys();
  affectedKeys.insert(newKeys.begin(), newKeys.end());
  // Return the affected keys and whether or not this will be a batch update
  return {affectedKeys, affectedKeys.size() >= theta_.size() * 0.65};
}

}  // namespace gtsam
