/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    HybridBayesTree.cpp
 * @brief   Hybrid Bayes Tree, the result of eliminating a
 * HybridJunctionTree
 * @date Mar 11, 2022
 * @author  Fan Jiang, Varun Agrawal
 */

#include <gtsam/base/treeTraversal-inst.h>
#include <gtsam/discrete/DiscreteBayesNet.h>
#include <gtsam/discrete/DiscreteFactorGraph.h>
#include <gtsam/discrete/TableFactor.h>
#include <gtsam/hybrid/HybridBayesNet.h>
#include <gtsam/hybrid/HybridBayesTree.h>
#include <gtsam/hybrid/HybridConditional.h>
#include <gtsam/inference/BayesTree-inst.h>
#include <gtsam/inference/BayesTreeCliqueBase-inst.h>
#include <gtsam/linear/GaussianJunctionTree.h>

#include <atomic>
#include <memory>
#include <stdexcept>

namespace gtsam {

// Instantiate base class
template class BayesTreeCliqueBase<HybridBayesTreeClique,
                                   HybridGaussianFactorGraph>;
template class BayesTree<HybridBayesTreeClique>;

/* ************************************************************************* */
bool HybridBayesTree::equals(const This& other, double tol) const {
  return Base::equals(other, tol);
}

/* ************************************************************************* */
DiscreteValues HybridBayesTree::discreteMaxProduct(
    const DiscreteFactorGraph& dfg) const {
  DiscreteFactor::shared_ptr product = dfg.scaledProduct();

  return product->toTableFactor().argmax();
}

/* ************************************************************************* */
DiscreteValues HybridBayesTree::mpe() const {
  DiscreteFactorGraph discrete_fg;
  DiscreteValues mpe;

  auto root = roots_.at(0);
  // Access the clique and get the underlying hybrid conditional
  HybridConditional::shared_ptr root_conditional = root->conditional();

  //  The root should be discrete only, we compute the MPE
  if (root_conditional->isDiscrete()) {
    discrete_fg.push_back(root_conditional->asDiscrete());
    mpe = discreteMaxProduct(discrete_fg);
  } else {
    mpe = DiscreteValues();
  }

  return mpe;
}

/* ************************************************************************* */
HybridValues HybridBayesTree::optimize() const {
  DiscreteValues mpe = this->mpe();

  VectorValues values = optimize(mpe);
  return HybridValues(values, mpe);
}

/* ************************************************************************* */
/**
 * @brief Helper class for Depth First Forest traversal on the HybridBayesTree.
 *
 * When traversing the tree, the pre-order visitor will receive an instance of
 * this class with the parent clique data.
 */
struct HybridAssignmentData {
  const DiscreteValues assignment_;
  GaussianBayesTree::sharedNode parentClique_;
  // The gaussian bayes tree that will be recursively created.
  GaussianBayesTree* gaussianbayesTree_;
  // Set when any clique's component for the assignment was pruned.
  // Every clique's data points to this one flag, owned by `choose`, because a
  // clique can only mark its parent's data and `choose` reads only the root's.
  // Atomic since sibling subtrees may be visited on different threads.
  std::atomic<bool>* pruned_;

  /**
   * @brief Construct a new Hybrid Assignment Data object.
   *
   * @param assignment The MPE assignment for the optimal Gaussian cliques.
   * @param parentClique The clique from the parent node of the current node.
   * @param gbt The Gaussian Bayes Tree being generated during tree traversal.
   * @param pruned The flag set when a pruned component is selected.
   */
  HybridAssignmentData(const DiscreteValues& assignment,
                       const GaussianBayesTree::sharedNode& parentClique,
                       GaussianBayesTree* gbt, std::atomic<bool>* pruned)
      : assignment_(assignment),
        parentClique_(parentClique),
        gaussianbayesTree_(gbt),
        pruned_(pruned) {}

  /**
   * @brief A function used during tree traversal that operates on each node
   * before visiting the node's children.
   *
   * @param node The current node being visited.
   * @param parentData The HybridAssignmentData from the parent node.
   * @return HybridAssignmentData which is passed to the children.
   */
  static HybridAssignmentData AssignmentPreOrderVisitor(
      const HybridBayesTree::sharedNode& node,
      HybridAssignmentData& parentData) {
    // Extract the gaussian conditional from the Hybrid clique
    HybridConditional::shared_ptr hybrid_conditional = node->conditional();

    GaussianConditional::shared_ptr conditional;
    if (hybrid_conditional->isHybrid()) {
      conditional = (*hybrid_conditional->asHybrid())(parentData.assignment_);
    } else if (hybrid_conditional->isContinuous()) {
      conditional = hybrid_conditional->asGaussian();
    } else {
      // Discrete only conditional, so we set to empty gaussian conditional
      conditional = std::make_shared<GaussianConditional>();
    }

    GaussianBayesTree::sharedNode clique;
    if (conditional) {
      // Create the GaussianClique for the current node
      clique = std::make_shared<GaussianBayesTree::Node>(conditional);
      // Add the current clique to the GaussianBayesTree.
      parentData.gaussianbayesTree_->addClique(clique,
                                               parentData.parentClique_);
    } else {
      *parentData.pruned_ = true;
    }

    // Create new HybridAssignmentData where the current node is the parent
    // This will be passed down to the children nodes
    HybridAssignmentData data(parentData.assignment_, clique,
                              parentData.gaussianbayesTree_,
                              parentData.pruned_);
    return data;
  }
};

/* ************************************************************************* */
GaussianBayesTree HybridBayesTree::choose(
    const DiscreteValues& assignment) const {
  GaussianBayesTree gbt;
  std::atomic<bool> pruned(false);
  HybridAssignmentData rootData(assignment, nullptr, &gbt, &pruned);
  {
    treeTraversal::no_op visitorPost;
    // Limits OpenMP threads since we're mixing TBB and OpenMP
    TbbOpenMPMixedScope threadLimiter;
    treeTraversal::DepthFirstForestParallel(
        *this, rootData, HybridAssignmentData::AssignmentPreOrderVisitor,
        visitorPost);
  }

  if (pruned) {
    return GaussianBayesTree();
  }
  return gbt;
}

/* ************************************************************************* */
double HybridBayesTree::error(const HybridValues& values) const {
  return HybridGaussianFactorGraph(*this).error(values);
}

/* ************************************************************************* */
VectorValues HybridBayesTree::optimize(const DiscreteValues& assignment) const {
  // An empty tree has nothing to solve and nothing pruning could remove.
  if (roots_.empty()) {
    return VectorValues();
  }

  GaussianBayesTree gbt = this->choose(assignment);
  // Otherwise, an empty GaussianBayesTree means the assignment selects a pruned
  // component, so we throw.
  if (gbt.size() == 0) {
    throw std::runtime_error(
        "HybridBayesTree::optimize: the assignment selects a pruned component");
  }

  return gbt.optimize();
}

/* ************************************************************************* */
void HybridBayesTree::prune(const size_t maxNrLeaves,
                            PruneTiePolicy tiePolicy) {
  if (!this->roots_.at(0)->conditional()->asDiscrete()) {
    // Root of the BayesTree is not a discrete clique, so we do nothing.
    return;
  }

  auto discreteProbs = this->roots_.at(0)->conditional()->asDiscrete();

  // Prune the discrete probabilities and store them back in the root.
  auto prunedDiscreteProbs = std::static_pointer_cast<DiscreteConditional>(
      discreteProbs->prune(maxNrLeaves, tiePolicy));
  this->roots_.at(0)->conditional() =
      std::make_shared<HybridConditional>(prunedDiscreteProbs);

  /// Helper struct for pruning the hybrid bayes tree.
  struct HybridPrunerData {
    /// The discrete decision tree after pruning.
    DiscreteConditional::shared_ptr prunedDiscreteProbs;
    HybridPrunerData(const DiscreteConditional::shared_ptr& prunedDiscreteProbs,
                     const HybridBayesTree::sharedNode& parentClique)
        : prunedDiscreteProbs(prunedDiscreteProbs) {}

    /**
     * @brief A function used during tree traversal that operates on each node
     * before visiting the node's children.
     *
     * @param node The current node being visited.
     * @param parentData The data from the parent node.
     * @return HybridPrunerData which is passed to the children.
     */
    static HybridPrunerData AssignmentPreOrderVisitor(
        const HybridBayesTree::sharedNode& clique,
        HybridPrunerData& parentData) {
      // Get the conditional
      HybridConditional::shared_ptr conditional = clique->conditional();

      // If conditional is hybrid, we prune it.
      if (conditional->isHybrid()) {
        auto hybridGaussianCond = conditional->asHybrid();

        if (!hybridGaussianCond->pruned()) {
          // Imperative
          clique->conditional() = std::make_shared<HybridConditional>(
              hybridGaussianCond->prune(*parentData.prunedDiscreteProbs));
        }
      }
      return parentData;
    }
  };

  HybridPrunerData rootData(prunedDiscreteProbs, 0);
  {
    treeTraversal::no_op visitorPost;
    // Limits OpenMP threads since we're mixing TBB and OpenMP
    TbbOpenMPMixedScope threadLimiter;
    treeTraversal::DepthFirstForestParallel(
        *this, rootData, HybridPrunerData::AssignmentPreOrderVisitor,
        visitorPost);
  }
}

}  // namespace gtsam
