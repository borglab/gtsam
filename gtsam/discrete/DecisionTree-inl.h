/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    DecisionTree.h
 * @brief   Decision Tree for use in DiscreteFactors
 * @author  Frank Dellaert
 * @author  Can Erdogan
 * @date    Jan 30, 2012
 */

#pragma once

#include <gtsam/config.h>  // for GTSAM_USE_TBB
#include <gtsam/discrete/DecisionTree.h>

#include <cassert>
#include <exception>
#include <fstream>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#ifdef GTSAM_USE_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#endif

#if defined(__APPLE__)
#include <TargetConditionals.h>  // for TARGET_OS_IPHONE in DecisionTree::dot()
#endif

namespace gtsam {

  /****************************************************************************/
  // Node
  /****************************************************************************/
#ifdef DT_DEBUG_MEMORY
  template<typename L, typename Y>
  int DecisionTree<L, Y>::Node::nrNodes = 0;
#endif

  /****************************************************************************/
  // Leaf
  /****************************************************************************/
  template <typename L, typename Y>
  struct DecisionTree<L, Y>::Leaf : public DecisionTree<L, Y>::Node {
    /** constant stored in this leaf */
    Y constant_;

    /// Default constructor for serialization.
    Leaf() {}

    /// Constructor from constant
    Leaf(const Y& constant) : constant_(constant) {}

    /// Return the constant
    const Y& constant() const {
      return constant_;
    }

    /// Leaf-Leaf equality
    bool sameLeaf(const Leaf& q) const override {
      return constant_ == q.constant_;
    }

    /// polymorphic equality: is q a leaf and is it the same as this leaf?
    bool sameLeaf(const Node& q) const override {
      return (q.isLeaf() && q.sameLeaf(*this));
    }

    /// equality up to tolerance
    bool equals(const Node& q, const CompareFunc& compare) const override {
      if (!q.isLeaf()) return false;
      const Leaf* other = static_cast<const Leaf*>(&q);
      return compare(this->constant_, other->constant_);
    }

    /// print
    void print(const std::string& s, const LabelFormatter& labelFormatter,
               const ValueFormatter& valueFormatter) const override {
      std::cout << s << " Leaf " << valueFormatter(constant_) << std::endl;
    }

    /** Write graphviz format to stream `os`. */
    void dot(std::ostream& os, const LabelFormatter& labelFormatter,
             const ValueFormatter& valueFormatter,
             bool showZero) const override {
      const std::string value = valueFormatter(constant_);
      if (showZero || value.compare("0"))
        os << "\"" << this->id() << "\" [label=\"" << value
           << "\", shape=box, rank=sink, height=0.35, fixedsize=true]\n";
    }

    /** evaluate */
    const Y& operator()(const Assignment<L>& x) const override {
      return constant_;
    }

    /** apply unary operator */
    NodePtr apply(const Unary& op) const override {
      NodePtr f(new Leaf(op(constant_)));
      return f;
    }

    /// Apply unary operator with assignment
    NodePtr apply(const UnaryAssignment& op,
                  const Assignment<L>& assignment) const override {
      NodePtr f(new Leaf(op(assignment, constant_)));
      return f;
    }

    // Apply binary operator "h = f op g" on Leaf node
    // Note op is not assumed commutative so we need to keep track of order
    // Simply calls apply on argument to call correct virtual method:
    // fL.apply_f_op_g(gL) -> gL.apply_g_op_fL(fL) (below)
    // fL.apply_f_op_g(gC) -> gC.apply_g_op_fL(fL) (Choice)
    NodePtr apply_f_op_g(const Node& g, const Binary& op) const override {
      return g.apply_g_op_fL(*this, op);
    }

    // Applying binary operator to two leaves results in a leaf
    NodePtr apply_g_op_fL(const Leaf& fL, const Binary& op) const override {
      // fL op gL
      NodePtr h(new Leaf(op(fL.constant_, constant_)));
      return h;
    }

    // If second argument is a Choice node, call it's apply with leaf as second
    NodePtr apply_g_op_fC(const Choice& fC, const Binary& op) const override {
      return fC.apply_fC_op_gL(*this, op);  // operand order back to normal
    }

    /** choose a branch, create new memory ! */
    NodePtr choose(const L& label, size_t index) const override {
      return NodePtr(new Leaf(constant()));
    }

    bool isLeaf() const override { return true; }

   private:
    using Base = DecisionTree<L, Y>::Node;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
    /** Serialization function */
    friend class boost::serialization::access;
    template <class ARCHIVE>
    void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
      ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
      ar& BOOST_SERIALIZATION_NVP(constant_);
    }
#endif
  };  // Leaf

  /****************************************************************************/
  // Choice
  /****************************************************************************/
  template<typename L, typename Y>
  struct DecisionTree<L, Y>::Choice: public DecisionTree<L, Y>::Node {
    /** the label of the variable on which we split */
    L label_;

    /** The children of this Choice node. */
    std::vector<NodePtr> branches_;

   private:
    /**
     * Incremental allSame.
     * Records if all the branches are the same leaf.
     */
    size_t allSame_;

    using ChoicePtr = std::shared_ptr<const Choice>;

   public:
    /// Default constructor for serialization.
    Choice() {}

    ~Choice() override {
#ifdef DT_DEBUG_MEMORY
      std::cout << Node::nrNodes << " destructing (Choice) " << this->id()
                     << std::endl;
#endif
    }

    /**
     * @brief Merge branches with equal leaf values for every choice node in a
     * decision tree. If all branches are the same (i.e. have the same leaf
     * value), replace the choice node with the equivalent leaf node. A choice
     * node with a single branch is replaced by that branch.
     *
     * This function applies the branch merging (if enabled) recursively on the
     * decision tree represented by the root node passed in as the argument. It
     * recurses to the leaf nodes and merges branches with equal leaf values in
     * a bottom-up fashion.
     *
     * Thus, if all branches of a choice node `f` are the same,
     * just return a single branch at each recursion step.
     *
     * @param node The root node of the decision tree.
     * @return NodePtr
     */
    #ifdef GTSAM_DT_MERGING

    static NodePtr Unique(const NodePtr& node) {
      if (node->isLeaf()) return node;  // Leaf node, return as is

      auto choice = std::static_pointer_cast<const Choice>(node);
      // Choice node, we recurse!
      // Make non-const copy so we can update
      auto f = std::make_shared<Choice>(choice->label(), choice->nrChoices());

      // Iterate over all the branches
      for (const auto& branch : choice->branches_) {
        f->push_back(Unique(branch));
      }

      // A label with a single choice doesn't split anything, so its branch,
      // leaf or subtree replaces it. This must come before the allSame_ check:
      // allSame_ is only updated from the second branch onward, so it stays
      // true here even when the one branch is a Choice, not a Leaf.
      if (f->nrChoices() == 1) return f->branches_[0];

      // If all the branches are the same, we can merge them into one
      if (f->allSame_) {
        assert(f->branches().size() > 0);
        auto f0 = std::static_pointer_cast<const Leaf>(f->branches_[0]);
        return std::make_shared<Leaf>(f0->constant());
      }

      return f;
    }

    /**
     * Merge a just-built node whose branches are already merged, as when a
     * tree is built bottom-up. Unlike Unique, it does not revisit the
     * branches, so building a tree this way stays linear in its size.
     */
    static NodePtr MergeBranches(const std::shared_ptr<Choice>& f) {
      // Same order as in Unique: allSame_ is meaningless with one branch.
      assert(f->nrChoices() > 0);
      if (f->nrChoices() == 1 || f->allSame_) return f->branches_[0];
      return f;
    }

    #else

    static NodePtr Unique(const NodePtr& node) {
      // No-op when GTSAM_DT_MERGING is not defined
      return node;
    }

    static NodePtr MergeBranches(const std::shared_ptr<Choice>& f) {
      return f;
    }

    #endif
    bool isLeaf() const override { return false; }

    /// Constructor, given choice label and mandatory expected branch count.
    Choice(const L& label, size_t count) :
      label_(label), allSame_(true) {
      branches_.reserve(count);
    }

    /// Construct from applying binary op to two Choice nodes.
    Choice(const Choice& f, const Choice& g, const Binary& op) :
      allSame_(true) {
      // Choose what to do based on label
      if (f.label() > g.label()) {
        // f higher than g
        label_ = f.label();
        size_t count = f.nrChoices();
        branches_.reserve(count);
        for (size_t i = 0; i < count; i++) {
          NodePtr newBranch = f.branches_[i]->apply_f_op_g(g, op);
          push_back(std::move(newBranch));
        }
      } else if (g.label() > f.label()) {
        // f lower than g
        label_ = g.label();
        size_t count = g.nrChoices();
        branches_.reserve(count);
        for (size_t i = 0; i < count; i++) {
          NodePtr newBranch = g.branches_[i]->apply_g_op_fC(f, op);
          push_back(std::move(newBranch));
        }
      } else {
        // f same level as g
        label_ = f.label();
        size_t count = f.nrChoices();
        branches_.reserve(count);
        for (size_t i = 0; i < count; i++) {
          NodePtr newBranch = f.branches_[i]->apply_f_op_g(*g.branches_[i], op);
          push_back(std::move(newBranch));
        }
      }
    }

    /// Return the label of this choice node.
    const L& label() const {
      return label_;
    }

    size_t nrChoices() const {
      return branches_.size();
    }

    const std::vector<NodePtr>& branches() const {
      return branches_;
    }

    std::vector<NodePtr>& branches() {
      return branches_;
    }

    /** add a branch: TODO merge into constructor */
    void push_back(NodePtr&& node) {
      // allSame_ is restricted to leaf nodes in a decision tree
      if (allSame_ && !branches_.empty()) {
        allSame_ = node->sameLeaf(*branches_.back());
      }
      branches_.push_back(std::move(node));
    }

    /// print (as a tree).
    void print(const std::string& s, const LabelFormatter& labelFormatter,
               const ValueFormatter& valueFormatter) const override {
      std::cout << s << " Choice(";
      std::cout << labelFormatter(label_) << ") " << std::endl;
      for (size_t i = 0; i < branches_.size(); i++) {
        branches_[i]->print(s + " " + std::to_string(i), labelFormatter, valueFormatter);
      }
    }

    /** output to graphviz (as a a graph) */
    void dot(std::ostream& os, const LabelFormatter& labelFormatter,
             const ValueFormatter& valueFormatter,
             bool showZero) const override {
      const std::string label = labelFormatter(label_);
      os << "\"" << this->id() << "\" [shape=circle, label=\"" << label
          << "\"]\n";
      size_t B = branches_.size();
      for (size_t i = 0; i < B; i++) {
        const NodePtr& branch = branches_[i];

        // Check if zero
        if (!showZero && branch->isLeaf()) {
            auto leaf = std::static_pointer_cast<const Leaf>(branch);
          if (valueFormatter(leaf->constant()).compare("0")) continue;
        }

        os << "\"" << this->id() << "\" -> \"" << branch->id() << "\"";
        if (B == 2 && i == 0) os << " [style=dashed]";
        os << std::endl;
        branch->dot(os, labelFormatter, valueFormatter, showZero);
      }
    }

    /// Choice-Leaf equality: always false
    bool sameLeaf(const Leaf& q) const override {
      return false;
    }

    /// polymorphic equality: if q is a leaf, could be...
    bool sameLeaf(const Node& q) const override {
      return (q.isLeaf() && q.sameLeaf(*this));
    }

    /// equality
    bool equals(const Node& q, const CompareFunc& compare) const override {
      if (q.isLeaf()) return false;
      const Choice* other = static_cast<const Choice*>(&q);
      if (this->label_ != other->label_) return false;
      if (branches_.size() != other->branches_.size()) return false;
      // we don't care about shared pointers being equal here
      for (size_t i = 0; i < branches_.size(); i++)
        if (!(branches_[i]->equals(*(other->branches_[i]), compare)))
          return false;
      return true;
    }

    /// evaluate
    const Y& operator()(const Assignment<L>& x) const override {
#ifndef NDEBUG
      typename Assignment<L>::const_iterator it = x.find(label_);
      if (it == x.end()) {
        std::cout << "Trying to find value for " << label_ << std::endl;
        throw std::invalid_argument(
            "DecisionTree::operator(): value undefined for a label");
      }
#endif
      size_t index = x.at(label_);
      NodePtr child = branches_[index];
      return (*child)(x);
    }

    /// Construct from applying unary op to a Choice node.
    Choice(const L& label, const Choice& f, const Unary& op) :
      label_(label), allSame_(true) {
      branches_.reserve(f.branches_.size());  // reserve space
      for (const NodePtr& branch : f.branches_) {
        push_back(branch->apply(op));
      }
    }

    /**
     * @brief Constructor which accepts a UnaryAssignment op and the
     * corresponding assignment.
     *
     * @param label The label for this node.
     * @param f The original choice node to apply the op on.
     * @param op Function to apply on the choice node. Takes Assignment and
     * value as arguments.
     * @param assignment The Assignment that will go to op.
     */
    Choice(const L& label, const Choice& f, const UnaryAssignment& op,
           const Assignment<L>& assignment)
        : label_(label), allSame_(true) {
      branches_.reserve(f.branches_.size());  // reserve space

      Assignment<L> assignment_ = assignment;

      for (size_t i = 0; i < f.branches_.size(); i++) {
        assignment_[label_] = i;  // Set assignment for label to i

        const NodePtr branch = f.branches_[i];
        push_back(branch->apply(op, assignment_));

        // Remove the assignment so we are backtracking
        auto assignment_it = assignment_.find(label_);
        assignment_.erase(assignment_it);
      }
    }

    /// apply unary operator.
    NodePtr apply(const Unary& op) const override {
      auto r = std::make_shared<Choice>(label_, *this, op);
      return MergeBranches(r);
    }

    /// Apply unary operator with assignment
    NodePtr apply(const UnaryAssignment& op,
                  const Assignment<L>& assignment) const override {
      auto r = std::make_shared<Choice>(label_, *this, op, assignment);
      return MergeBranches(r);
    }

    // Apply binary operator "h = f op g" on Choice node
    // Note op is not assumed commutative so we need to keep track of order
    // Simply calls apply on argument to call correct virtual method:
    // fC.apply_f_op_g(gL) -> gL.apply_g_op_fC(fC) -> (Leaf)
    // fC.apply_f_op_g(gC) -> gC.apply_g_op_fC(fC) -> (below)
    NodePtr apply_f_op_g(const Node& g, const Binary& op) const override {
      return g.apply_g_op_fC(*this, op);
    }

    // If second argument of binary op is Leaf node, recurse on branches
    NodePtr apply_g_op_fL(const Leaf& fL, const Binary& op) const override {
      auto h = std::make_shared<Choice>(label(), nrChoices());
      for (auto&& branch : branches_)
        h->push_back(fL.apply_f_op_g(*branch, op));
      return MergeBranches(h);
    }

    // If second argument of binary op is Choice, call constructor
    NodePtr apply_g_op_fC(const Choice& fC, const Binary& op) const override {
      auto h = std::make_shared<Choice>(fC, *this, op);
      return MergeBranches(h);
    }

    // If second argument of binary op is Leaf
    template<typename OP>
    NodePtr apply_fC_op_gL(const Leaf& gL, OP op) const {
      auto h = std::make_shared<Choice>(label(), nrChoices());
      for (auto&& branch : branches_)
        h->push_back(branch->apply_f_op_g(gL, op));
      return MergeBranches(h);
    }

    /** choose a branch, recursively */
    NodePtr choose(const L& label, size_t index) const override {
      if (label_ == label) return branches_[index];  // choose branch

      // second case, not label of interest, just recurse
      auto r = std::make_shared<Choice>(label_, branches_.size());
      for (auto&& branch : branches_) {
        r->push_back(branch->choose(label, index));
      }

      return MergeBranches(r);
    }

   private:
    using Base = DecisionTree<L, Y>::Node;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
    /** Serialization function */
    friend class boost::serialization::access;
    template <class ARCHIVE>
    void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
      ar & BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
      ar& BOOST_SERIALIZATION_NVP(label_);
      ar& BOOST_SERIALIZATION_NVP(branches_);
      ar& BOOST_SERIALIZATION_NVP(allSame_);
    }
#endif
  };  // Choice

  /****************************************************************************/
  // DecisionTree
  /****************************************************************************/
  template <typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree() : root_(nullptr) {}

  template<typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree(const NodePtr& root) :
    root_(root) {}

  /****************************************************************************/
  template<typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree(const Y& y)  {
    root_ = NodePtr(new Leaf(y));
  }

  /****************************************************************************/
  template <typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree(const L& label, const Y& y1, const Y& y2) {
    auto a = std::make_shared<Choice>(label, 2);
    NodePtr l1(new Leaf(y1)), l2(new Leaf(y2));
    a->push_back(std::move(l1));
    a->push_back(std::move(l2));
    root_ = Choice::Unique(std::move(a));
  }

  /****************************************************************************/
  template <typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree(const LabelC& labelC, const Y& y1,
                                   const Y& y2) {
    if (labelC.second != 2) throw std::invalid_argument(
        "DecisionTree: binary constructor called with non-binary label");
    auto a = std::make_shared<Choice>(labelC.first, 2);
    NodePtr l1(new Leaf(y1)), l2(new Leaf(y2));
    a->push_back(std::move(l1));
    a->push_back(std::move(l2));
    root_ = Choice::Unique(std::move(a));
  }
  /****************************************************************************/
  template<typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree(const std::vector<LabelC>& labelCs,
      const std::vector<Y>& ys) {
    // call recursive Create
    root_ = create(labelCs.begin(), labelCs.end(), ys.begin(), ys.end());
  }

  /****************************************************************************/
  template<typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree(const std::vector<LabelC>& labelCs,
      const std::string& table) {
    // Convert std::string to values of type Y
    std::vector<Y> ys;
    std::istringstream iss(table);
    copy(std::istream_iterator<Y>(iss), std::istream_iterator<Y>(),
         back_inserter(ys));

    // now call recursive Create
    root_ = create(labelCs.begin(), labelCs.end(), ys.begin(), ys.end());
  }

  /****************************************************************************/
  template<typename L, typename Y>
  template<typename Iterator> DecisionTree<L, Y>::DecisionTree(
      Iterator begin, Iterator end, const L& label) {
    root_ = compose(begin, end, label);
  }

  /****************************************************************************/
  template<typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree(const L& label,
      const DecisionTree& f0, const DecisionTree& f1)  {
    const std::vector<DecisionTree> functions{f0, f1};
    root_ = compose(functions.begin(), functions.end(), label);
  }

  /****************************************************************************/
  template <typename L, typename Y>
  DecisionTree<L, Y>::DecisionTree(const Unary& op,
                                   DecisionTree&& other) noexcept
      : root_(std::move(other.root_)) {
    // Apply the unary operation directly to each leaf in the tree
    if (root_) {
      // Define a helper function to traverse and apply the operation
      struct ApplyUnary {
        const Unary& op;
        void operator()(typename DecisionTree<L, Y>::NodePtr& node) const {
          if (node->isLeaf()) {
            // Apply the unary operation to the leaf's constant value
            auto leaf = std::static_pointer_cast<Leaf>(node);
            leaf->constant_ = op(leaf->constant_);
          } else {
            // Recurse into the choice branches
            auto choice = std::static_pointer_cast<Choice>(node);
            for (NodePtr& branch : choice->branches()) {
              (*this)(branch);
            }
          }
        }
      };

      ApplyUnary applyUnary{op};
      applyUnary(root_);
    }
    // Reset the other tree's root to nullptr to avoid dangling references
    other.root_ = nullptr;
  }

  /****************************************************************************/
  template <typename L, typename Y>
  template <typename X, typename Func>
  DecisionTree<L, Y>::DecisionTree(const DecisionTree<L, X>& other,
                                   Func Y_of_X) {
    root_ = convertFrom<X>(other.root_, Y_of_X);
  }

  /****************************************************************************/
  template <typename L, typename Y>
  template <typename M, typename X, typename Func>
  DecisionTree<L, Y>::DecisionTree(const DecisionTree<M, X>& other,
                                   const std::map<M, L>& map, Func Y_of_X) {
    auto L_of_M = [&map](const M& label) -> L { return map.at(label); };
    root_ = convertFrom<M, X>(other.root_, L_of_M, Y_of_X);
  }

  /****************************************************************************/
  // Called by two constructors above.
  // Takes a label and a corresponding range of decision trees, and creates a
  // new decision tree. However, the order of the labels needs to be respected,
  // so we cannot just create a root Choice node on the label: if the label is
  // not the highest label, we need a complicated/ expensive recursive call.
  template <typename L, typename Y>
  template <typename Iterator>
  typename DecisionTree<L, Y>::NodePtr DecisionTree<L, Y>::compose(
      Iterator begin, Iterator end, const L& label) {
    // find highest label among branches
    std::optional<L> highestLabel;
    size_t nrChoices = 0;
    for (Iterator it = begin; it != end; it++) {
      if (it->root_->isLeaf())
        continue;
      auto c = std::static_pointer_cast<const Choice>(it->root_);
      if (!highestLabel || c->label() > *highestLabel) {
        highestLabel = c->label();
        nrChoices = c->nrChoices();
      }
    }

    // if label is already in correct order, just put together a choice on label
    if (!nrChoices || !highestLabel || label > *highestLabel) {
      auto choiceOnLabel = std::make_shared<Choice>(label, end - begin);
      for (Iterator it = begin; it != end; it++) {
        NodePtr root = it->root_;
        choiceOnLabel->push_back(std::move(root));
      }
      // If no reordering, no need to call Choice::Unique
      return choiceOnLabel;
    } else {
      // Set up a new choice on the highest label
      auto choiceOnHighestLabel =
          std::make_shared<Choice>(*highestLabel, nrChoices);
      // now, for all possible values of highestLabel
      for (size_t index = 0; index < nrChoices; index++) {
        // make a new set of functions for composing by iterating over the given
        // functions, and selecting the appropriate branch.
        std::vector<DecisionTree> functions;
        for (Iterator it = begin; it != end; it++) {
          // by restricting the input functions to value i for labelBelow
          DecisionTree chosen = it->choose(*highestLabel, index);
          functions.push_back(chosen);
        }
        // We then recurse, for all values of the highest label
        NodePtr fi = compose(functions.begin(), functions.end(), label);
        choiceOnHighestLabel->push_back(std::move(fi));
      }
      return choiceOnHighestLabel;
    }
  }

  /****************************************************************************/
  // "build" is a bit of a complicated thing, but very useful.
  // It takes a range of labels and a corresponding range of values,
  // and builds a decision tree, as follows:
  // - if there is only one label, creates a choice node with values in leaves
  // - otherwise, it evenly splits up the range of values and creates a tree for
  //   each sub-range, and assigns that tree to first label's choices
  // Example:
  // build([B A],[1 2 3 4]) would call
  //   build([A],[1 2])
  //   build([A],[3 4])
  // and produce
  // B=0
  //  A=0: 1
  //  A=1: 2
  // B=1
  //  A=0: 3
  //  A=1: 4
  // Note, through the magic of "compose", create([A B],[1 3 2 4]) will produce
  // exactly the same tree as above: the highest label is always the root.
  // However, it will be *way* faster if labels are given highest to lowest.
  template<typename L, typename Y>
  template<typename It, typename ValueIt>
  typename DecisionTree<L, Y>::NodePtr DecisionTree<L, Y>::build(
      It begin, It end, ValueIt beginY, ValueIt endY) {
    // get crucial counts
    size_t nrChoices = begin->second;
    size_t size = endY - beginY;

    // Find the next key to work on
    It labelC = begin + 1;
    if (labelC == end) {
      // Base case: only one key left
      // Create a simple choice node with values as leaves.
      if (size != nrChoices) {
        std::cout << "Trying to create DD on " << begin->first << std::endl;
        std::cout << "DecisionTree::create: expected " << nrChoices
                  << " values but got " << size << " instead" << std::endl;
        throw std::invalid_argument("DecisionTree::create invalid argument");
      }
      auto choice = std::make_shared<Choice>(begin->first, endY - beginY);
      for (ValueIt y = beginY; y != endY; y++) {
        choice->push_back(NodePtr(new Leaf(*y)));
      }
      return choice;
    }

    // Recursive case: perform "Shannon expansion"
    // Creates one tree (i.e.,function) for each choice of current key
    // by calling create recursively, and then puts them all together.
    std::vector<DecisionTree> functions;
    functions.reserve(nrChoices);
    size_t split = size / nrChoices;
    for (size_t i = 0; i < nrChoices; i++, beginY += split) {
      NodePtr f = build<It, ValueIt>(labelC, end, beginY, beginY + split);
      functions.emplace_back(f);
    }
    return compose(functions.begin(), functions.end(), begin->first);
  }

  /****************************************************************************/
  // Top-level factory method, which takes a range of labels and a corresponding
  // range of values, and creates a decision tree.
  template<typename L, typename Y>
  template<typename It, typename ValueIt>
  typename DecisionTree<L, Y>::NodePtr DecisionTree<L, Y>::create(
      It begin, It end, ValueIt beginY, ValueIt endY) {
    auto node = build(begin, end, beginY, endY);
    return Choice::Unique(node);
  }

  /****************************************************************************/
  template <typename L, typename Y>
  template <typename X>
  typename DecisionTree<L, Y>::NodePtr DecisionTree<L, Y>::convertFrom(
      const typename DecisionTree<L, X>::NodePtr& f,
      std::function<Y(const X&)> Y_of_X) {
    using LXLeaf = typename DecisionTree<L, X>::Leaf;
    using LXChoice = typename DecisionTree<L, X>::Choice;

    // If leaf, apply unary conversion "op" and create a unique leaf.
    if (f->isLeaf()) {
      auto leaf = std::static_pointer_cast<LXLeaf>(f);
      return NodePtr(new Leaf(Y_of_X(leaf->constant())));
    }

    // Now a Choice!
    auto choice = std::static_pointer_cast<const LXChoice>(f);

    // Create a new Choice node with the same label
    auto newChoice = std::make_shared<Choice>(choice->label(), choice->nrChoices());

    // Convert each branch recursively
    for (auto&& branch : choice->branches()) {
      newChoice->push_back(convertFrom<X>(branch, Y_of_X));
    }

    return Choice::MergeBranches(newChoice);
  }

  /****************************************************************************/
  template <typename L, typename Y>
  template <typename M, typename X>
  typename DecisionTree<L, Y>::NodePtr DecisionTree<L, Y>::convertFrom(
      const typename DecisionTree<M, X>::NodePtr& f,
      std::function<L(const M&)> L_of_M, std::function<Y(const X&)> Y_of_X) {
    using LY = DecisionTree<L, Y>;
    using MXLeaf = typename DecisionTree<M, X>::Leaf;
    using MXChoice = typename DecisionTree<M, X>::Choice;

    // If leaf, apply unary conversion "op" and create a unique leaf.
    if (f->isLeaf()) {
      auto leaf = std::static_pointer_cast<const MXLeaf>(f);
      return NodePtr(new Leaf(Y_of_X(leaf->constant())));
    }

    // Now is Choice!
    auto choice = std::static_pointer_cast<const MXChoice>(f);

    // get new label
    const M oldLabel = choice->label();
    const L newLabel = L_of_M(oldLabel);

    // Shannon expansion in this context involves:
    // 1. Creating separate subtrees (functions) for each possible value of the new label.
    // 2. Combining these subtrees using the 'compose' method, which implements the expansion.
    // This approach guarantees that the resulting tree maintains the correct variable ordering
    // based on the new labels (L) after translation from the old labels (M).
    // Simply creating a Choice node here would not work because it wouldn't account for the
    // potentially new ordering of variables resulting from the label translation,
    // which is crucial for maintaining consistency and efficiency in the converted tree.
    std::vector<LY> functions;
    for (auto&& branch : choice->branches()) {
      functions.emplace_back(convertFrom<M, X>(branch, L_of_M, Y_of_X));
    }
    return Choice::Unique(
        LY::compose(functions.begin(), functions.end(), newLabel));
  }

  /****************************************************************************/
  /**
   * Functor performing depth-first visit to each leaf with the leaf value as
   * the argument.
   *
   * NOTE: We differentiate between leaves and assignments. Concretely, a 3
   * binary variable tree will have 2^3=8 assignments, but based on pruning, it
   * can have less than 8 leaves. For example, if a tree has all assignment
   * values as 1, then pruning will cause the tree to have only 1 leaf yet 8
   * assignments.
   */
  template <typename L, typename Y>
  struct Visit {
    using F = std::function<void(const Y&)>;
    explicit Visit(F f) : f(f) {}  ///< Construct from folding function.
    F f;                           ///< folding function object.

    /// Do a depth-first visit on the tree rooted at node.
    void operator()(const typename DecisionTree<L, Y>::NodePtr& node) const {
      using Leaf = typename DecisionTree<L, Y>::Leaf;
      using Choice = typename DecisionTree<L, Y>::Choice;

      if (node->isLeaf()) {
        auto leaf = std::static_pointer_cast<const Leaf>(node);
        return f(leaf->constant());
      }

      auto choice = std::static_pointer_cast<const Choice>(node);
      for (auto&& branch : choice->branches()) (*this)(branch);  // recurse!
    }
  };

  template <typename L, typename Y>
  template <typename Func>
  void DecisionTree<L, Y>::visit(Func f) const {
    Visit<L, Y> visit(f);
    visit(root_);
  }

  /****************************************************************************/
  /**
   * Functor performing depth-first visit to each leaf with the Leaf object
   * passed as an argument.
   *
   * NOTE: We differentiate between leaves and assignments. Concretely, a 3
   * binary variable tree will have 2^3=8 assignments, but based on pruning, it
   * can have <8 leaves. For example, if a tree has all assignment values as 1,
   * then pruning will cause the tree to have only 1 leaf yet 8 assignments.
   */
  template <typename L, typename Y>
  struct VisitLeaf {
    using F = std::function<void(const typename DecisionTree<L, Y>::Leaf&)>;
    explicit VisitLeaf(F f) : f(f) {}  ///< Construct from folding function.
    F f;                           ///< folding function object.

    /// Do a depth-first visit on the tree rooted at node.
    void operator()(const typename DecisionTree<L, Y>::NodePtr& node) const {
      using Leaf = typename DecisionTree<L, Y>::Leaf;
      using Choice = typename DecisionTree<L, Y>::Choice;

      if (node->isLeaf()) {
        auto leaf = std::static_pointer_cast<const Leaf>(node);
        return f(*leaf);
      }

      auto choice = std::static_pointer_cast<const Choice>(node);
      for (auto&& branch : choice->branches()) (*this)(branch);  // recurse!
    }
  };

  template <typename L, typename Y>
  template <typename Func>
  void DecisionTree<L, Y>::visitLeaf(Func f) const {
    VisitLeaf<L, Y> visit(f);
    visit(root_);
  }

  /****************************************************************************/
  /**
   * Functor performing depth-first visit to each leaf with the leaf's
   * `Assignment<L>` and value passed as arguments.
   *
   * NOTE: Follows the same pruning semantics as `visit`.
   */
  template <typename L, typename Y>
  struct VisitWith {
    using F = std::function<void(const Assignment<L>&, const Y&)>;
    explicit VisitWith(F f) : f(f) {}  ///< Construct from folding function.
    Assignment<L> assignment;  ///< Assignment, mutating through recursion.
    F f;                       ///< folding function object.

    /// Do a depth-first visit on the tree rooted at node.
    void operator()(const typename DecisionTree<L, Y>::NodePtr& node) {
      using Leaf = typename DecisionTree<L, Y>::Leaf;
      using Choice = typename DecisionTree<L, Y>::Choice;

      if (node->isLeaf()) {
        auto leaf = std::static_pointer_cast<const Leaf>(node);
        return f(assignment, leaf->constant());
      }



      auto choice = std::static_pointer_cast<const Choice>(node);
      for (size_t i = 0; i < choice->nrChoices(); i++) {
        assignment[choice->label()] = i;  // Set assignment for label to i

        (*this)(choice->branches()[i]);  // recurse!

        // Remove the choice so we are backtracking
        auto choice_it = assignment.find(choice->label());
        assignment.erase(choice_it);
      }
    }
  };

  template <typename L, typename Y>
  template <typename Func>
  void DecisionTree<L, Y>::visitWith(Func f) const {
    VisitWith<L, Y> visit(f);
    visit(root_);
  }

  /****************************************************************************/
  template <typename L, typename Y>
  size_t DecisionTree<L, Y>::nrLeaves() const {
    size_t total = 0;
    visit([&total](const Y& node) { total += 1; });
    return total;
  }

  /****************************************************************************/
  // fold is just done with a visit
  template <typename L, typename Y>
  template <typename Func, typename X>
  X DecisionTree<L, Y>::fold(Func f, X x0) const {
    visit([&](const Y& y) { x0 = f(y, x0); });
    return x0;
  }

  /* ************************************************************************ */
  namespace internal {

  /**
   * Combine several trees into one, leaf by leaf, in a single walk.
   *
   * The walk descends all input trees together, splitting on the highest
   * remaining label as binary apply does, so each output leaf corresponds to
   * one assignment and sees the matching leaf of every input. There,
   * `combine(values, &output)` receives pointers to those input leaves, in
   * input order, and fills the output leaf in place, avoiding copies of
   * potentially large leaf values. If any input leaf on the way is
   * `absorbing`, e.g. a pruned (null) factor, the whole subtree below becomes
   * `Z{}` and nothing is combined for it.
   *
   * This is useful when building a tree from multiple input trees by saving on
   * intermediate tree construction and being pruned-branch aware.
   *
   * For example, combining h (a single leaf), f(m1) and g(m1, m2) builds the
   * four (m1, m2) leaves directly, where folding the inputs in pairs would
   * first build the two-leaf tree for h and f. If g is pruned at
   * (m1 = 1, m2 = 0), that output leaf is `Z{}`.
   */
  template <class Z, class L, class Y, class Combine, class Absorbing>
  DecisionTree<L, Z> applyAll(const std::vector<DecisionTree<L, Y>>& trees,
                             Combine combine, Absorbing absorbing) {
    using Tree = DecisionTree<L, Y>;
    using Output = DecisionTree<L, Z>;
    using Split = typename Output::Choice;
    using Result = typename Output::Leaf;
    using Choice = typename Tree::Choice;
    using Leaf = typename Tree::Leaf;
    using Nodes = std::vector<const typename Tree::Node*>;
    Nodes roots;
    for (const auto& tree : trees) {
      if (tree.empty()) throw std::invalid_argument("applyAll: empty tree");
      roots.push_back(tree.root_.get());
    }
    std::vector<const Y*> values(trees.size());
    auto walk = [&](const auto& self,
                    const Nodes& nodes) -> typename Output::NodePtr {
      const Choice* split = nullptr;
      for (size_t i = 0; i < nodes.size(); ++i) {
        const auto* node = nodes[i];
        if (node->isLeaf()) {
          values[i] = &static_cast<const Leaf*>(node)->constant();
          if (absorbing(*values[i])) return std::make_shared<Result>(Z{});
        } else {
          const auto* choice = static_cast<const Choice*>(node);
          if (!split || choice->label() > split->label()) split = choice;
        }
      }
      if (!split) {
        auto leaf = std::make_shared<Result>();
        combine(values, &leaf->constant_);
        return leaf;
      }

      auto result = std::make_shared<Split>(split->label(), split->nrChoices());
      Nodes next(nodes);
      for (size_t b = 0; b < split->nrChoices(); ++b) {
        for (size_t i = 0; i < nodes.size(); ++i) {
          if (nodes[i]->isLeaf()) continue;
          const auto* choice = static_cast<const Choice*>(nodes[i]);
          if (choice->label() == split->label())
            next[i] = choice->branches().at(b).get();
        }
        result->push_back(self(self, next));
      }
      return Split::MergeBranches(result);
    };
    return Output(walk(walk, roots));
  }

  /**
   * Transform the leaves that a sparse set of assignments reaches, and replace
   * every other leaf with `missing`.
   *
   * `support` lists the assignments, each encoded as an `Index`, e.g. the
   * linear index of a nonzero TableFactor entry, and `branch(label, index)`
   * returns that assignment's value for `label`. The walk starts with all of
   * `support` at the root and, at each split, hands every assignment to the
   * branch for its value; a branch that receives none is unreachable and
   * becomes `missing`. Labels the tree does not split on are ignored, and a
   * merged leaf survives if any assignment reaches it. The work therefore
   * grows with the size of `support` times the tree depth, not with the
   * number of assignments the labels allow.
   *
   * For example, take a tree on binary (m1, m2) and support rows
   * (m1, m2, m3) = 000, 001 and 101. The root sends {000, 001} to m1 = 0 and
   * {101} to m1 = 1, and both groups then go to m2 = 0, so the leaves
   * (0, 0) and (1, 0) are transformed and (0, 1) and (1, 1) become `missing`.
   */
  template <class L, class Y, class Index, class Branch, class Transform>
  DecisionTree<L, Y> applySparse(const DecisionTree<L, Y>& tree,
                                 const std::vector<Index>& support,
                                 Branch branch, Transform transform,
                                 const Y& missing) {
    using Tree = DecisionTree<L, Y>;
    using Leaf = typename Tree::Leaf;
    using Choice = typename Tree::Choice;
    using NodePtr = typename Tree::NodePtr;
    auto walk = [&](const auto& self, const NodePtr& node,
                    const std::vector<Index>& indices) -> NodePtr {
      if (indices.empty()) return std::make_shared<Leaf>(missing);
      if (node->isLeaf())
        return std::make_shared<Leaf>(
            transform(static_cast<const Leaf&>(*node).constant()));
      const auto& choice = static_cast<const Choice&>(*node);
      std::vector<std::vector<Index>> groups(choice.nrChoices());
      for (const auto& index : indices)
        groups.at(branch(choice.label(), index)).push_back(index);
      auto result =
          std::make_shared<Choice>(choice.label(), choice.nrChoices());
      for (size_t i = 0; i < groups.size(); ++i)
        result->push_back(self(self, choice.branches()[i], groups[i]));
      return Choice::MergeBranches(result);
    };
    return Tree(walk(walk, tree.root_, support));
  }

  }  // namespace internal

  /* ************************************************************************ */
  template <typename L, typename Y>
  template <typename Func>
  auto DecisionTree<L, Y>::parallelMap(
      Func&& func, [[maybe_unused]] size_t minLeaves,
      [[maybe_unused]] size_t grainSize) const {
    using Z = std::decay_t<std::invoke_result_t<Func, const Y&>>;
    if (!root_) return DecisionTree<L, Z>();
#ifdef GTSAM_USE_TBB
    std::vector<const Y*> leaves;
    visit([&](const Y& leaf) { leaves.push_back(&leaf); });
    if (leaves.size() >= minLeaves) {
      // Enforce one slot per leaf: std::vector<bool> would pack neighbouring
      // results into one word, so threads writing different leaves could race.
      auto results = std::make_unique<Z[]>(leaves.size());
      // Keep every leaf's exception and rethrow the one a sequential
      // conversion would have thrown first, so it does not depend on timing.
      std::vector<std::exception_ptr> errors(leaves.size());
      {
        TbbOpenMPMixedScope threadLimiter;  // Limits OpenMP threads under TBB
        tbb::parallel_for(
            tbb::blocked_range<size_t>(0, leaves.size(), grainSize),
            [&](const tbb::blocked_range<size_t>& range) {
              for (size_t i = range.begin(); i != range.end(); ++i) {
                try {
                  results[i] = func(*leaves[i]);
                } catch (...) {
                  errors[i] = std::current_exception();
                }
              }
            });
      }
      for (const auto& error : errors) {
        if (error) std::rethrow_exception(error);
      }
      // The converting constructor visits leaves in the same depth-first
      // order as visit, so each result goes back to the leaf it came from.
      size_t next = 0;
      return DecisionTree<L, Z>(
          *this, [&](const Y&) { return std::move(results[next++]); });
    }
#endif
    return DecisionTree<L, Z>(*this, func);
  }

  /****************************************************************************/
  /**
   * Get (partial) labels by performing a visit.
   *
   * This method performs a depth-first search to go to every leaf and records
   * the keys assignment which leads to that leaf. Since the tree can be pruned,
   * there might be a leaf at a lower depth which results in a partial
   * assignment (i.e. not all keys are specified).
   *
   * E.g. given a tree with 3 keys, there may be a branch where the 3rd key has
   * the same values for all the leaves. This leads to the branch being pruned
   * so we get a leaf which is arrived at by just the first 2 keys and their
   * assignments.
   */
  template <typename L, typename Y>
  std::set<L> DecisionTree<L, Y>::labels() const {
    std::set<L> unique;
    auto f = [&](const Assignment<L>& assignment, const Y&) {
      for (auto&& kv : assignment) {
        unique.insert(kv.first);
      }
    };
    visitWith(f);
    return unique;
  }

/****************************************************************************/
  template <typename L, typename Y>
  bool DecisionTree<L, Y>::equals(const DecisionTree& other,
                                  const CompareFunc& compare) const {
    return root_->equals(*other.root_, compare);
  }

  template <typename L, typename Y>
  void DecisionTree<L, Y>::print(const std::string& s,
                                 const LabelFormatter& labelFormatter,
                                 const ValueFormatter& valueFormatter) const {
    root_->print(s, labelFormatter, valueFormatter);
  }

  template<typename L, typename Y>
  bool DecisionTree<L, Y>::operator==(const DecisionTree& other) const {
    return root_->equals(*other.root_);
  }

  /****************************************************************************/
  template<typename L, typename Y>
  const Y& DecisionTree<L, Y>::operator()(const Assignment<L>& x) const {
    if (root_ == nullptr)
      throw std::invalid_argument(
          "DecisionTree::operator() called on empty tree");
    return root_->operator ()(x);
  }

  /****************************************************************************/
  template<typename L, typename Y>
  DecisionTree<L, Y> DecisionTree<L, Y>::apply(const Unary& op) const {
    // It is unclear what should happen if tree is empty:
    if (empty()) {
      throw std::runtime_error(
          "DecisionTree::apply(unary op) undefined for empty tree.");
    }
    return DecisionTree(root_->apply(op));
  }

  /****************************************************************************/
  /// Apply unary operator with assignment
  template <typename L, typename Y>
  DecisionTree<L, Y> DecisionTree<L, Y>::apply(
      const UnaryAssignment& op) const {
    // It is unclear what should happen if tree is empty:
    if (empty()) {
      throw std::runtime_error(
          "DecisionTree::apply(unary op) undefined for empty tree.");
    }
    Assignment<L> assignment;
    return DecisionTree(root_->apply(op, assignment));
  }

  /****************************************************************************/
  template<typename L, typename Y>
  DecisionTree<L, Y> DecisionTree<L, Y>::apply(const DecisionTree& g,
      const Binary& op) const {
    // It is unclear what should happen if either tree is empty:
    if (empty() || g.empty()) {
      throw std::runtime_error(
          "DecisionTree::apply(binary op) undefined for empty trees.");
    }
    // apply the operation on the root of both diagrams
    NodePtr h = root_->apply_f_op_g(*g.root_, op);
    // create a new class with the resulting root "h"
    DecisionTree result(h);
    return result;
  }

  /****************************************************************************/
  // The way this works:
  // We have an ADT, picture it as a tree.
  // At a certain depth, we have a branch on "label".
  // The function "choose(label,index)" will return a tree of one less depth,
  // where there is no more branch on "label": only the subtree under that
  // branch point corresponding to the value "index" is left instead.
  // The function below get all these smaller trees and "ops" them together.
  // This implements marginalization in Darwiche09book, pg 330
  template<typename L, typename Y>
  DecisionTree<L, Y> DecisionTree<L, Y>::combine(const L& label,
      size_t cardinality, const Binary& op) const {
    DecisionTree result = choose(label, 0);
    for (size_t index = 1; index < cardinality; index++) {
      DecisionTree chosen = choose(label, index);
      result = result.apply(chosen, op);
    }
    return result;
  }

  /****************************************************************************/
  template <typename L, typename Y>
  void DecisionTree<L, Y>::dot(std::ostream& os,
                               const LabelFormatter& labelFormatter,
                               const ValueFormatter& valueFormatter,
                               bool showZero) const {
    os << "digraph G {\n";
    root_->dot(os, labelFormatter, valueFormatter, showZero);
    os << " [ordering=out]}" << std::endl;
  }

  template <typename L, typename Y>
  void DecisionTree<L, Y>::dot(const std::string& name,
                               const LabelFormatter& labelFormatter,
                               const ValueFormatter& valueFormatter,
                               bool showZero) const {
    std::ofstream os((name + ".dot").c_str());
    dot(os, labelFormatter, valueFormatter, showZero);
#if defined(__APPLE__) && TARGET_OS_IPHONE
    // iOS marks std::system() unavailable, breaking the build. The PDF
    // rendering is a debug convenience over the always-emitted .dot file;
    // callers who want a PDF on iOS-targeted builds can run
    // `dot -Tpdf <name>.dot -o <name>.pdf` themselves on a host with a shell.
#else
    int result =
        system(("dot -Tpdf " + name + ".dot -o " + name + ".pdf >& /dev/null")
                   .c_str());
    if (result == -1)
      throw std::runtime_error("DecisionTree::dot system call failed");
#endif
  }

  template <typename L, typename Y>
  std::string DecisionTree<L, Y>::dot(const LabelFormatter& labelFormatter,
                                      const ValueFormatter& valueFormatter,
                                      bool showZero) const {
    std::stringstream ss;
    dot(ss, labelFormatter, valueFormatter, showZero);
    return ss.str();
  }

  /******************************************************************************/
  template <typename L, typename Y>
  template <typename A, typename B>
  std::pair<DecisionTree<L, A>, DecisionTree<L, B>> DecisionTree<L, Y>::split(
      std::function<std::pair<A, B>(const Y&)> AB_of_Y) const {
    using AB = std::pair<A, B>;
    const DecisionTree<L, AB> ab(*this, AB_of_Y);
    const DecisionTree<L, A> a(ab, [](const AB& p) { return p.first; });
    const DecisionTree<L, B> b(ab, [](const AB& p) { return p.second; });
    return {a, b};
  }

  /******************************************************************************/

  }  // namespace gtsam
