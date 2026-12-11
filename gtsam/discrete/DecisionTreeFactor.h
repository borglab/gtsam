/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file DecisionTreeFactor.h
 * @date Feb 14, 2011
 * @author Duy-Nguyen Ta
 * @author Frank Dellaert
 */

#pragma once

#include <gtsam/discrete/AlgebraicDecisionTree.h>
#include <gtsam/discrete/DiscreteFactor.h>
#include <gtsam/discrete/DiscreteKey.h>
#include <gtsam/discrete/Ring.h>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace gtsam {

  class DiscreteConditional;
  class HybridValues;

  /**
   * A discrete probabilistic factor.
   *
   * @ingroup discrete
   */
  class GTSAM_EXPORT DecisionTreeFactor : public DiscreteFactor,
                                          public AlgebraicDecisionTree<Key> {
   public:
    // typedefs needed to play nice with gtsam
    typedef DecisionTreeFactor This;
    typedef DiscreteFactor Base;  ///< Typedef to base class
    typedef std::shared_ptr<DecisionTreeFactor> shared_ptr;
    typedef AlgebraicDecisionTree<Key> ADT;

    // Needed since we have definitions in both DiscreteFactor and DecisionTree
    using Base::Binary;
    using Base::Unary;
    using Base::UnaryAssignment;

    /// @name Standard Constructors
    /// @{

    /** Default constructor for I/O */
    DecisionTreeFactor();

    /** Constructor from DiscreteKeys and AlgebraicDecisionTree */
    DecisionTreeFactor(const DiscreteKeys& keys, const ADT& potentials);

    /**
     * @brief Constructor from doubles
     *
     * @param keys The discrete keys.
     * @param table The table of values.
     *
     * @throw std::invalid_argument if the size of `table` does not match the
     * number of assignments.
     *
     * Example:
     * @code{.cpp}
     * DiscreteKey X(0,2), Y(1,3);
     * const std::vector<double> table {2, 5, 3, 6, 4, 7};
     * DecisionTreeFactor f1({X, Y}, table);
     * @endcode
     *
     * The values in the table should be laid out so that the first key varies
     * the slowest, and the last key the fastest.
     */
    DecisionTreeFactor(const DiscreteKeys& keys,
                       const std::vector<double>& table);

    /**
     * @brief Constructor from string
     *
     * @param keys The discrete keys.
     * @param table The table of values.
     *
     * @throw std::invalid_argument if the size of `table` does not match the
     * number of assignments.
     *
     * Example:
     * @code{.cpp}
     * DiscreteKey X(0,2), Y(1,3);
     * DecisionTreeFactor factor({X, Y}, "2 5 3 6 4 7");
     * @endcode
     *
     * The values in the table should be laid out so that the first key varies
     * the slowest, and the last key the fastest.
     */
    DecisionTreeFactor(const DiscreteKeys& keys, const std::string& table);

    /// Single-key specialization
    template <class SOURCE>
    DecisionTreeFactor(const DiscreteKey& key, SOURCE table)
        : DecisionTreeFactor(DiscreteKeys{key}, table) {}

    /// Single-key specialization, with vector of doubles.
    DecisionTreeFactor(const DiscreteKey& key, const std::vector<double>& row)
        : DecisionTreeFactor(DiscreteKeys{key}, row) {}

    /** Construct from a DiscreteConditional type */
    explicit DecisionTreeFactor(const DiscreteConditional& c);

    /// @}
    /// @name Testable
    /// @{

    /// equality
    bool equals(const DiscreteFactor& other, double tol = 1e-9) const override;

    // print
    void print(
        const std::string& s = "DecisionTreeFactor:\n",
        const KeyFormatter& formatter = DefaultKeyFormatter) const override;

    /// @}
    /// @name Standard Interface
    /// @{

    /// Calculate probability for given values, 
    /// is just look up in AlgebraicDecisionTree.
    virtual double evaluate(const Assignment<Key>& values) const override {
      return ADT::operator()(values);
    }

    /// Disambiguate to use DiscreteFactor version. Mainly for wrapper
    using DiscreteFactor::operator();

    /// Calculate error for DiscreteValues `x`, is -log(probability).
    double error(const DiscreteValues& values) const override;

    /**
     * @brief Multiply factors, DiscreteFactor::shared_ptr edition.
     *
     * This method accepts `DiscreteFactor::shared_ptr` and uses dynamic
     * dispatch and specializations to perform the most efficient
     * multiplication.
     *
     * While converting a DecisionTreeFactor to a TableFactor is efficient, the
     * reverse is not. Hence we specialize the code to return a TableFactor if
     * `f` is a TableFactor, and DecisionTreeFactor otherwise.
     *
     * @param f The factor to multiply with.
     * @return DiscreteFactor::shared_ptr
     */
    virtual DiscreteFactor::shared_ptr multiply(
        const DiscreteFactor::shared_ptr& f) const override;

    /// multiply with a scalar
    DiscreteFactor::shared_ptr operator*(double s) const override {
      return std::make_shared<DecisionTreeFactor>(
          apply([s](const double& a) { return Ring::mul(a, s); }));
    }

    /// multiply two factors
    DecisionTreeFactor operator*(const DecisionTreeFactor& f) const override {
      return apply(f, Ring::mul);
    }

    /// Multiply with a conditional, e.g., to apply Bayes' rule.
    DecisionTreeFactor operator*(const DiscreteConditional& c) const;

    static double safe_div(const double& a, const double& b);

    /**
     * @brief Divide by factor f (safely).
     * Division of a factor \f$f(x, y)\f$ by another factor \f$g(y, z)\f$
     * results in a function which involves all keys
     * \f$(\frac{f}{g})(x, y, z) = f(x, y) / g(y, z)\f$
     * 
     * @param f The DecisinTreeFactor to divide by.
     * @return DecisionTreeFactor 
     */
    DecisionTreeFactor operator/(const DecisionTreeFactor& f) const {
      return apply(f, safe_div);
    }

    /// divide by DiscreteFactor::shared_ptr f (safely)
    DiscreteFactor::shared_ptr operator/(
        const DiscreteFactor::shared_ptr& f) const override;

    /// Convert into a decision tree
    DecisionTreeFactor toDecisionTreeFactor() const override { return *this; }

    /// Convert directly into a sparse table.
    TableFactor toTableFactor() const override;

    /// Use sum() from AlgebraicDecisionTree
    using ADT::sum;

    /// Create new factor by summing all values with the same separator values
    DiscreteFactor::shared_ptr sum(size_t nrFrontals) const override {
      return combine(nrFrontals, Ring::add);
    }

    /// Create new factor by summing all values with the same separator values
    DiscreteFactor::shared_ptr sum(const Ordering& keys) const override {
      return combine(keys, Ring::add);
    }

    /// Find the maximum value in the factor.
    double max() const override { return ADT::max(); };

    /// Create new factor by maximizing over all values with the same separator.
    DiscreteFactor::shared_ptr max(size_t nrFrontals) const override {
      return combine(nrFrontals, Ring::max);
    }

    /// Create new factor by maximizing over all values with the same separator.
    DiscreteFactor::shared_ptr max(const Ordering& keys) const override {
      return combine(keys, Ring::max);
    }

    /// Restrict the factor to the given assignment.
    DiscreteFactor::shared_ptr restrict(
        const DiscreteValues& assignment) const override;
        
    /// @}
    /// @name Advanced Interface
    /// @{

    /**
     * Apply unary operator (*this) "op" f
     * @param op a unary operator that operates on AlgebraicDecisionTree
     */
    DecisionTreeFactor apply(Unary op) const;

    /**
     * Apply unary operator (*this) "op" f
     * @param op a unary operator that operates on AlgebraicDecisionTree. Takes
     * both the assignment and the value.
     */
    DecisionTreeFactor apply(UnaryAssignment op) const;

    /**
     * Apply binary operator (*this) "op" f
     * @param f the second argument for op
     * @param op a binary operator that operates on AlgebraicDecisionTree
     */
    DecisionTreeFactor apply(const DecisionTreeFactor& f, Binary op) const;

    /**
     * Combine frontal variables using binary operator "op"
     * @param nrFrontals nr. of frontal to combine variables in this factor
     * @param op a binary operator that operates on AlgebraicDecisionTree
     * @return shared pointer to newly created DecisionTreeFactor
     */
    shared_ptr combine(size_t nrFrontals, Binary op) const;

    /**
     * Combine frontal variables in an Ordering using binary operator "op"
     * @param nrFrontals nr. of frontal to combine variables in this factor
     * @param op a binary operator that operates on AlgebraicDecisionTree
     * @return shared pointer to newly created DecisionTreeFactor
     */
    shared_ptr combine(const Ordering& keys, Binary op) const;

    /// Get all the probabilities in order of assignment values
    std::vector<double> probabilities() const;

    /**
     * @brief Compute the `N`-th largest value over all assignments, counting
     * duplicates.
     *
     * This is the threshold used by prune(). A leaf counts once for every
     * assignment it covers, including assignments of keys the tree no longer
     * branches on after compression. Returns 0 when the factor has fewer than
     * `N` assignments, and infinity when `N` is 0.
     *
     * @param N The number of assignments to keep post pruning.
     */
    double computeThreshold(const size_t N) const;

    /**
     * @brief Keep the `maxNrAssignments` assignments with the largest values
     * and set all others to 0.
     *
     * The result never has more than `maxNrAssignments` nonzero assignments.
     * When several assignments have the same value and not all of them fit,
     * the ones that come first in the tree are kept. For example, pruning
     * (0.2, 0.2, 0.1, 0.2, 0.3) to 3 assignments keeps 0.3 and the first two
     * 0.2s, giving (0.2, 0.2, 0, 0, 0.3). Pruning a factor whose values are
     * all equal to N assignments keeps N of them.
     *
     * TableFactor::prune keeps the same number of assignments, but when
     * values are equal it may keep different ones.
     *
     * @param maxNrAssignments The maximum number of assignments to keep.
     * @return The pruned DecisionTreeFactor.
     */
    [[nodiscard]] DiscreteFactor::shared_ptr prune(
        size_t maxNrAssignments) const override;

    /// Return true if prune(maxNrAssignments) has to choose among equal values.
    bool pruneBreaksTies(size_t maxNrAssignments) const override;

    /**
     * Get the number of non-zero values contained in this factor.
     * It could be much smaller than `prod_{key}(cardinality(key))`.
     */
    uint64_t nrValues() const override { return nrLeaves(); }

    /// @}
    /// @name Wrapper support
    /// @{

    /** output to graphviz format, stream version */
    void dot(std::ostream& os,
            const KeyFormatter& keyFormatter = DefaultKeyFormatter,
            bool showZero = true) const;

    /** output to graphviz format, open a file */
    void dot(const std::string& name,
            const KeyFormatter& keyFormatter = DefaultKeyFormatter,
            bool showZero = true) const;

    /** output to graphviz format string */
    std::string dot(const KeyFormatter& keyFormatter = DefaultKeyFormatter,
                    bool showZero = true) const;

    /**
     * @brief Render as markdown table
     *
     * @param keyFormatter GTSAM-style Key formatter.
     * @param names optional, category names corresponding to choices.
     * @return std::string a markdown string.
     */
    std::string markdown(const KeyFormatter& keyFormatter = DefaultKeyFormatter,
                        const Names& names = {}) const override;

    /**
     * @brief Render as html table
     *
     * @param keyFormatter GTSAM-style Key formatter.
     * @param names optional, category names corresponding to choices.
     * @return std::string a html string.
     */
    std::string html(const KeyFormatter& keyFormatter = DefaultKeyFormatter,
                    const Names& names = {}) const override;

  /// @}
  /// @name HybridValues methods.
  /// @{

  /**
   * Calculate error for HybridValues `x`, is -log(probability)
   * Simply dispatches to DiscreteValues version.
   */
  double error(const HybridValues& values) const override;

  /// @}

   private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
    /** Serialization function */
    friend class boost::serialization::access;
    template <class ARCHIVE>
    void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
      ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
      ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(ADT);
    }
#endif
  };

// traits
template <>
struct traits<DecisionTreeFactor> : public Testable<DecisionTreeFactor> {};
}  // namespace gtsam
