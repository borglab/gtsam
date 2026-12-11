/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file DecisionTreeFactor.cpp
 * @brief discrete factor
 * @date Feb 14, 2011
 * @author Duy-Nguyen Ta
 * @author Frank Dellaert
 */

#include <gtsam/base/FastSet.h>
#include <gtsam/discrete/DecisionTreeFactor.h>
#include <gtsam/discrete/DiscreteConditional.h>
#include <gtsam/discrete/TableFactor.h>
#include <gtsam/hybrid/HybridValues.h>
#include <gtsam/inference/Ordering.h>

#include <functional>
#include <limits>
#include <optional>
#include <queue>
#include <utility>
#include <vector>

using namespace std;

namespace gtsam {

  /* ************************************************************************ */
  DecisionTreeFactor::DecisionTreeFactor() {}

  /* ************************************************************************ */
  DecisionTreeFactor::DecisionTreeFactor(const DiscreteKeys& keys,
                                         const ADT& potentials)
      : DiscreteFactor(keys.indices(), keys.cardinalities()), ADT(potentials) {}

  /* ************************************************************************ */
  DecisionTreeFactor::DecisionTreeFactor(const DiscreteConditional& c)
      : DiscreteFactor(c.keys(), c.cardinalities()),
        AlgebraicDecisionTree<Key>(c.toDecisionTreeFactor()) {}

  /* ************************************************************************ */
  DecisionTreeFactor DecisionTreeFactor::operator*(
      const DiscreteConditional& c) const {
    return *this * c.toDecisionTreeFactor();
  }

  /* ************************************************************************ */
  bool DecisionTreeFactor::equals(const DiscreteFactor& other,
                                  double tol) const {
    if (!dynamic_cast<const DecisionTreeFactor*>(&other)) {
      return false;
    } else {
      const auto& f(static_cast<const DecisionTreeFactor&>(other));
      return Base::equals(other, tol) && ADT::equals(f, tol);
    }
  }

  /* ************************************************************************ */
  double DecisionTreeFactor::error(const DiscreteValues& values) const {
    return -std::log(evaluate(values));
  }
  
  /* ************************************************************************ */
  double DecisionTreeFactor::error(const HybridValues& values) const {
    return error(values.discrete());
  }

  /* ************************************************************************ */
  DiscreteFactor::shared_ptr DecisionTreeFactor::multiply(
      const DiscreteFactor::shared_ptr& f) const {
    DiscreteFactor::shared_ptr result;
    if (auto tf = std::dynamic_pointer_cast<TableFactor>(f)) {
      // If f is a TableFactor, use the virtual conversion so derived decision
      // tree factors can provide their actual sparse representation.
      result = std::make_shared<TableFactor>((*tf) * toTableFactor());

    } else if (auto dtf = std::dynamic_pointer_cast<DecisionTreeFactor>(f)) {
      // If `f` is a DecisionTreeFactor, simply call operator*.
      result = std::make_shared<DecisionTreeFactor>(this->operator*(*dtf));

    } else {
      // Simulate double dispatch in C++
      // Useful for other classes which inherit from DiscreteFactor and have
      // only `operator*(DecisionTreeFactor)` defined. Thus, other classes don't
      // need to be updated.
      result = std::make_shared<DecisionTreeFactor>(f->operator*(*this));
    }
    return result;
  }

  /* ************************************************************************ */
  TableFactor DecisionTreeFactor::toTableFactor() const {
    return TableFactor(*this);
  }

  /* ************************************************************************ */
  DiscreteFactor::shared_ptr DecisionTreeFactor::operator/(
      const DiscreteFactor::shared_ptr& f) const {
    if (auto tf = std::dynamic_pointer_cast<TableFactor>(f)) {
      // If `f` is a TableFactor, divide as tables, which is cheaper. Use the
      // virtual conversion so derived decision tree factors can provide their
      // actual sparse representation.
      return std::make_shared<TableFactor>(toTableFactor() / *tf);

    } else if (auto dtf = std::dynamic_pointer_cast<DecisionTreeFactor>(f)) {
      // If `f` is a DecisionTreeFactor, divide normally.
      return std::make_shared<DecisionTreeFactor>(this->operator/(*dtf));

    } else {
      // Else, convert `f` to a DecisionTreeFactor so we can divide
      return std::make_shared<DecisionTreeFactor>(
          this->operator/(f->toDecisionTreeFactor()));
    }
  }

  /* ************************************************************************ */
  double DecisionTreeFactor::safe_div(const double& a, const double& b) {
    // The use for safe_div is when we divide the product factor by the sum
    // factor. If the product or sum is zero, we accord zero probability to the
    // event.
    return (a == 0 || b == 0) ? 0 : (a / b);
  }

  /* ************************************************************************ */
  void DecisionTreeFactor::print(const string& s,
                                 const KeyFormatter& formatter) const {
    cout << s;
    cout << " f[";
    for (auto&& key : keys()) {
      cout << " (" << formatter(key) << "," << cardinality(key) << "),";
    }
    cout << " ]" << endl;
    ADT::print("", formatter);
  }

  /* ************************************************************************ */
  DecisionTreeFactor DecisionTreeFactor::apply(Unary op) const {
    // apply operand
    ADT result = ADT::apply(op);
    // Make a new factor
    return DecisionTreeFactor(discreteKeys(), result);
  }

  /* ************************************************************************ */
  DecisionTreeFactor DecisionTreeFactor::apply(UnaryAssignment op) const {
    // apply operand
    ADT result = ADT::apply(op);
    // Make a new factor
    return DecisionTreeFactor(discreteKeys(), result);
  }

  /* ************************************************************************ */
  DecisionTreeFactor DecisionTreeFactor::apply(const DecisionTreeFactor& f,
                                               Binary op) const {
    map<Key, size_t> cs;  // new cardinalities
    // make unique key-cardinality map
    for (Key j : keys()) cs[j] = cardinality(j);
    for (Key j : f.keys()) cs[j] = f.cardinality(j);
    // Convert map into keys
    DiscreteKeys keys;
    keys.reserve(cs.size());
    for (const auto& key : cs) {
      keys.emplace_back(key);
    }
    // apply operand
    ADT result = ADT::apply(f, op);
    // Make a new factor
    return DecisionTreeFactor(keys, result);
  }

  /* ************************************************************************ */
  DecisionTreeFactor::shared_ptr DecisionTreeFactor::combine(size_t nrFrontals,
                                                             Binary op) const {
    if (nrFrontals > size()) {
      throw invalid_argument(
          "DecisionTreeFactor::combine: invalid number of frontal "
          "keys " +
          std::to_string(nrFrontals) + ", nr.keys=" + std::to_string(size()));
    }

    // sum over nrFrontals keys
    size_t i;
    ADT result(*this);
    for (i = 0; i < nrFrontals; i++) {
      Key j = keys_[i];
      result = result.combine(j, cardinality(j), op);
    }

    // Create new factor, note we start with keys after nrFrontals:
    DiscreteKeys dkeys;
    for (; i < keys_.size(); i++) {
      Key j = keys_[i];
      dkeys.push_back(DiscreteKey(j, cardinality(j)));
    }
    return std::make_shared<DecisionTreeFactor>(dkeys, result);
  }

  /* ************************************************************************ */
  DecisionTreeFactor::shared_ptr DecisionTreeFactor::combine(
      const Ordering& frontalKeys, Binary op) const {
    if (frontalKeys.size() > size()) {
      throw invalid_argument(
          "DecisionTreeFactor::combine: invalid number of frontal "
          "keys " +
          std::to_string(frontalKeys.size()) + ", nr.keys=" +
          std::to_string(size()));
    }

    // sum over nrFrontals keys
    size_t i;
    ADT result(*this);
    for (i = 0; i < frontalKeys.size(); i++) {
      Key j = frontalKeys[i];
      result = result.combine(j, cardinality(j), op);
    }

    /*
    Create new factor, note we collect keys that are not in frontalKeys.
    
    Due to branch merging, the labels in `result` may be missing some keys.
    E.g. After branch merging, we may get a ADT like:
      Leaf [2] 1.0204082

    Hence, code below traverses the original keys and omits those in
    frontalKeys. We loop over cardinalities, which is O(n) even for a map, and
    then "contains" is a binary search on a small vector.
    */
    DiscreteKeys dkeys;
    for (auto&& [key, cardinality] : cardinalities_) {
      if (!frontalKeys.contains(key)) { 
        dkeys.push_back(DiscreteKey(key, cardinality));
      }
    }
    return std::make_shared<DecisionTreeFactor>(dkeys, result);
  }

  /* ************************************************************************ */
  std::vector<double> DecisionTreeFactor::probabilities() const {
    // Set of all keys
    KeySet allKeys(keys().begin(), keys().end());

    std::vector<double> probs;

    /* An operation that takes each leaf probability, and computes the
     * nrAssignments by checking the difference between the keys in the factor
     * and the keys in the assignment.
     * The nrAssignments is then used to append
     * the correct number of leaf probability values to the `probs` vector
     * defined above.
     */
    auto op = [&](const Assignment<Key>& a, double p) {
      // Get all the keys in the current assignment
      KeySet assignment_keys;
      for (auto&& [k, _] : a) {
        assignment_keys.insert(k);
      }

      // Find the keys missing in the assignment
      std::vector<Key> diff;
      std::set_difference(allKeys.begin(), allKeys.end(),
                          assignment_keys.begin(), assignment_keys.end(),
                          std::back_inserter(diff));

      // Compute the total number of assignments in the (pruned) subtree
      size_t nrAssignments = 1;
      for (auto&& k : diff) {
        nrAssignments *= cardinalities_.at(k);
      }
      // Add p `nrAssignments` times to the probs vector.
      probs.insert(probs.end(), nrAssignments, p);

      return p;
    };

    // Go through the tree
    this->visitWith(op);

    return probs;
  }

  /* ************************************************************************ */
  static std::string valueFormatter(const double& v) {
    std::stringstream ss;
    ss << std::setw(4) << std::setprecision(2) << std::fixed << v;
    return ss.str();
  }

  /** output to graphviz format, stream version */
  void DecisionTreeFactor::dot(std::ostream& os,
                               const KeyFormatter& keyFormatter,
                               bool showZero) const {
    ADT::dot(os, keyFormatter, valueFormatter, showZero);
  }

  /** output to graphviz format, open a file */
  void DecisionTreeFactor::dot(const std::string& name,
                              const KeyFormatter& keyFormatter,
                              bool showZero) const {
    ADT::dot(name, keyFormatter, valueFormatter, showZero);
  }

  /** output to graphviz format string */
  std::string DecisionTreeFactor::dot(const KeyFormatter& keyFormatter,
                                      bool showZero) const {
    return ADT::dot(keyFormatter, valueFormatter, showZero);
  }

  // Print out header.
  /* ************************************************************************ */
  string DecisionTreeFactor::markdown(const KeyFormatter& keyFormatter,
                                      const Names& names) const {
    stringstream ss;

    // Print out header.
    ss << "|";
    for (auto& key : keys()) {
      ss << keyFormatter(key) << "|";
    }
    ss << "value|\n";

    // Print out separator with alignment hints.
    ss << "|";
    for (size_t j = 0; j < size(); j++) ss << ":-:|";
    ss << ":-:|\n";

    // Print out all rows.
    auto rows = enumerate();
    for (const auto& kv : rows) {
      ss << "|";
      auto assignment = kv.first;
      for (auto& key : keys()) {
        size_t index = assignment.at(key);
        ss << DiscreteValues::Translate(names, key, index) << "|";
      }
      ss << kv.second << "|\n";
    }
    return ss.str();
  }

  /* ************************************************************************ */
  string DecisionTreeFactor::html(const KeyFormatter& keyFormatter,
                                  const Names& names) const {
    stringstream ss;

    // Print out preamble.
    ss << "<div>\n<table class='DecisionTreeFactor'>\n  <thead>\n";

    // Print out header row.
    ss << "    <tr>";
    for (auto& key : keys()) {
      ss << "<th>" << keyFormatter(key) << "</th>";
    }
    ss << "<th>value</th></tr>\n";

    // Finish header and start body.
    ss << "  </thead>\n  <tbody>\n";

    // Print out all rows.
    auto rows = enumerate();
    for (const auto& kv : rows) {
      ss << "    <tr>";
      auto assignment = kv.first;
      for (auto& key : keys()) {
        size_t index = assignment.at(key);
        ss << "<th>" << DiscreteValues::Translate(names, key, index) << "</th>";
      }
      ss << "<td>" << kv.second << "</td>";  // value
      ss << "</tr>\n";
    }
    ss << "  </tbody>\n</table>\n</div>";
    return ss.str();
  }

  /* ************************************************************************ */
  DecisionTreeFactor::DecisionTreeFactor(const DiscreteKeys& keys,
                                         const vector<double>& table)
      : DiscreteFactor(keys.indices(), keys.cardinalities()),
        AlgebraicDecisionTree<Key>(keys, table) {}

  /* ************************************************************************ */
  DecisionTreeFactor::DecisionTreeFactor(const DiscreteKeys& keys,
                                         const string& table)
      : DiscreteFactor(keys.indices(), keys.cardinalities()),
        AlgebraicDecisionTree<Key>(keys, table) {}

  /** Min-heap of (value, nrAssignments) pairs holding the N largest values.
   * Each leaf adds one entry weighted by the assignments it covers, rather than
   * one copy per assignment, and the heap drops its smallest entries once the
   * rest cover N. It therefore holds at most min(N, #leaves) + 1 entries,
   * whether N is small or a leaf covers billions of assignments.
   */
  using WeightedValue = std::pair<double, size_t>;
  using WeightedMinHeap =
      std::priority_queue<WeightedValue, std::vector<WeightedValue>,
                          std::greater<WeightedValue>>;

  namespace {
  /**
   * Return how many assignments of the factor share the leaf at the end of
   * `path`.
   *
   * `path` holds the key values chosen on the way from the root to the leaf.
   * Any key not on the path can take every value and still reach the same
   * leaf. For example, with binary keys A, B and C and a path that sets only
   * A, the leaf holds the value for all 4 combinations of B and C.
   *
   * We loop over the factor's keys rather than the tree's keys, because the
   * tree leaves out any key whose value never changes the result.
   *
   * If the count would exceed `cap`, `cap` is returned instead, so that the
   * multiplication cannot overflow.
   */
  size_t nrAssignmentsCovered(const std::map<Key, size_t>& cardinalities,
                              const Assignment<Key>& path, size_t cap) {
    size_t nrAssignments = 1;
    for (auto&& [key, cardinality] : cardinalities) {
      if (path.count(key) > 0) continue;
      nrAssignments =
          nrAssignments > cap / cardinality ? cap : nrAssignments * cardinality;
    }
    return nrAssignments;
  }

  /**
   * Build a tree over `keys[index:]` that is 1 for the first `count`
   * assignments and 0 for the rest.
   *
   * Assignments are listed like the digits of a counter: `keys[index]` is the
   * leftmost digit and the last key is the rightmost. For example, with binary
   * keys A and B and `count` = 3, the tree is 1 for (A, B) = (0, 0), (0, 1)
   * and (1, 0), and 0 for (1, 1).
   *
   * `count` must be smaller than the total number of assignments of these
   * keys.
   */
  AlgebraicDecisionTree<Key> firstAssignments(const DiscreteKeys& keys,
                                              size_t index, size_t count) {
    if (count == 0) return AlgebraicDecisionTree<Key>(0.0);

    // nrRest is the number of assignments of the keys after keys[index]. We
    // stop counting once it exceeds count, since any larger value gives the
    // same result below.
    size_t nrRest = 1;
    for (size_t j = index + 1; j < keys.size(); ++j) {
      nrRest =
          nrRest > count / keys[j].second ? count + 1 : nrRest * keys[j].second;
    }

    // For keys[index], every value below q is kept with all assignments of
    // the later keys. Value q is kept only with the first `remainder` of
    // those assignments, and values above q are not kept.
    const DiscreteKey& key = keys[index];
    const size_t q = count / nrRest, remainder = count % nrRest;
    std::vector<double> below(key.second, 0.0);
    std::fill_n(below.begin(), q, 1.0);

    AlgebraicDecisionTree<Key> indicator({key}, below);
    if (remainder > 0) {
      std::vector<double> atQ(key.second, 0.0);
      atQ[q] = 1.0;
      indicator = indicator + AlgebraicDecisionTree<Key>({key}, atQ) *
                                  firstAssignments(keys, index + 1, remainder);
    }
    return indicator;
  }
  }  // namespace

  /* ************************************************************************ */
  double DecisionTreeFactor::computeThreshold(const size_t N) const {
    // With nothing to keep, no value can reach the threshold.
    if (N == 0) return std::numeric_limits<double>::infinity();

    WeightedMinHeap min_heap;
    // The min_heap's total count is tracked as its gap from N rather than as a
    // sum, which could overflow when N is close to SIZE_MAX.
    // While the heap covers fewer than N assignments, nrMissing is the
    // shortfall; afterwards nrSurplus is the excess, which stays below the
    // smallest entry's count since that entry could otherwise be dropped.
    size_t nrMissing = N, nrSurplus = 0;

    auto op = [&](const Assignment<Key>& a, double p) {
      // A full min_heap only takes values above its smallest one.
      if (nrMissing == 0 && p <= min_heap.top().first) return p;

      // Counts beyond N don't change the threshold, so saturate at N.
      const size_t nrAssignments = nrAssignmentsCovered(cardinalities_, a, N);

      min_heap.emplace(p, nrAssignments);
      if (nrAssignments < nrMissing) {
        nrMissing -= nrAssignments;
        return p;
      }

      // The heap now covers N, with nrSurplus + nrPending to spare. Drop the
      // smallest entries while the rest still cover N. The new entry is never
      // dropped: each drop shrinks nrPending below its count.
      size_t nrPending = nrAssignments - nrMissing;
      nrMissing = 0;
      while (nrPending >= min_heap.top().second - nrSurplus) {
        nrPending -= min_heap.top().second - nrSurplus;
        nrSurplus = 0;
        min_heap.pop();
      }
      // Below the smallest entry's count by the loop condition, so no overflow.
      nrSurplus += nrPending;
      return p;
    };
    this->visitWith(op);

    // The factor has fewer than N assignments in total.
    if (nrMissing > 0) return 0.0;
    return min_heap.top().first;
  }

  /* ************************************************************************ */
  bool DecisionTreeFactor::pruneBreaksTies(size_t maxNrAssignments) const {
    const size_t N = maxNrAssignments;
    const double threshold = computeThreshold(N);

    // A threshold of 0 means at most N assignments are positive, and N = 0
    // gives an infinite threshold that drops everything: no choice either way.
    if (threshold <= 0.0 || N == 0) return false;

    // At least N assignments are at or above the N-th largest value, and ties
    // break if more than N are. Each leaf's count saturates at
    // std::numeric_limits<size_t>::max() rather than at N, so one leaf covering
    // more than N assignments is caught, and it is compared with the room left
    // before adding, so the sum cannot overflow.
    constexpr size_t maxCapacit = std::numeric_limits<size_t>::max();
    size_t nrAtOrAbove = 0;
    bool exceedsN = false;
    this->visitWith([&](const Assignment<Key>& path, const double& value) {
      if (exceedsN || value < threshold) return;
      const size_t nrAssignments =
          nrAssignmentsCovered(cardinalities_, path, maxCapacit);
      if (nrAssignments > N - nrAtOrAbove) {
        exceedsN = true;
      } else {
        nrAtOrAbove += nrAssignments;
      }
    });
    return exceedsN;
  }

  /* ************************************************************************ */
  DiscreteFactor::shared_ptr DecisionTreeFactor::prune(
      size_t maxNrAssignments) const {
    const size_t N = maxNrAssignments;
    const double threshold = computeThreshold(N);

    // A threshold of 0 means fewer than N assignments have a positive value,
    // so there is nothing to prune.
    if (threshold <= 0.0) return std::make_shared<DecisionTreeFactor>(*this);

    // Every assignment with a value above the threshold is kept. There are
    // fewer than N of them, because the threshold is the N-th largest value.
    // The remaining nrTiesToKeep places go to assignments whose value equals
    // the threshold. Limiting these is what stops a factor whose values are
    // all equal from being kept in full.
    constexpr size_t kNoCap = std::numeric_limits<size_t>::max();
    size_t nrTiesToKeep = N;
    this->visitWith([&](const Assignment<Key>& path, const double& value) {
      if (value > threshold)
        nrTiesToKeep -= nrAssignmentsCovered(cardinalities_, path, kNoCap);
    });

    // Walk the leaves in tree order and keep leaves equal to the threshold
    // until nrTiesToKeep places are used. One leaf can hold the value for many
    // assignments. If such a leaf has more assignments than places left, we
    // set it to 0 here and add back just enough of its assignments below.
    std::optional<Assignment<Key>> splitPath;
    size_t nrSplitKept = 0;
    AlgebraicDecisionTree<Key> pruned = this->apply(
        [&](const Assignment<Key>& path, const double& value) -> double {
          if (value > threshold) return value;
          if (value < threshold || nrTiesToKeep == 0) return 0.0;
          const size_t nrAssignments =
              nrAssignmentsCovered(cardinalities_, path, kNoCap);
          if (nrAssignments <= nrTiesToKeep) {
            nrTiesToKeep -= nrAssignments;
            return value;
          }
          splitPath = path;
          nrSplitKept = nrTiesToKeep;
          nrTiesToKeep = 0;
          return 0.0;
        });

    // Add back nrSplitKept of that leaf's assignments. The leaf's assignments
    // are those matching splitPath, with any values for the keys not on the
    // path. We keep the first nrSplitKept of them, listing the missing keys in
    // increasing key order.
    if (splitPath) {
      AlgebraicDecisionTree<Key> split(threshold);
      DiscreteKeys missingKeys;
      for (auto&& [key, cardinality] : cardinalities_) {
        auto it = splitPath->find(key);
        if (it == splitPath->end()) {
          missingKeys.emplace_back(key, cardinality);
          continue;
        }
        std::vector<double> oneHot(cardinality, 0.0);
        oneHot[it->second] = 1.0;
        split =
            split * AlgebraicDecisionTree<Key>({{key, cardinality}}, oneHot);
      }
      pruned = pruned + split * firstAssignments(missingKeys, 0, nrSplitKept);
    }

    return std::make_shared<DecisionTreeFactor>(this->discreteKeys(), pruned);
  }

/* ************************************************************************ */
DiscreteFactor::shared_ptr DecisionTreeFactor::restrict(
    const DiscreteValues& assignment) const {
  ADT restricted_tree = ADT::restrict(assignment);
  // Get all the keys that are not restricted by the assignment, in order.
  // This ensures that the new restricted factor doesn't have keys
  // for which the information has been removed.
  DiscreteKeys restricted_keys;
  restricted_keys.reserve(keys_.size());
  for (Key key : keys_) {
    if (assignment.find(key) == assignment.end()) {
      restricted_keys.emplace_back(key, cardinality(key));
    }
  }
  // Create the restricted factor with the appropriate keys and tree.
  return std::make_shared<DecisionTreeFactor>(restricted_keys, restricted_tree);
}

  /* ************************************************************************ */
}  // namespace gtsam
