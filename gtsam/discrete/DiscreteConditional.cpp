/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file DiscreteConditional.cpp
 *  @date Feb 14, 2011
 *  @author Duy-Nguyen Ta
 *  @author Frank Dellaert
 */

#include <gtsam/base/Testable.h>
#include <gtsam/base/debug.h>
#include <gtsam/base/utilities.h>
#include <gtsam/discrete/DiscreteConditional.h>
#include <gtsam/discrete/Signature.h>
#include <gtsam/discrete/TableFactor.h>
#include <gtsam/hybrid/HybridValues.h>
#include <gtsam/inference/Ordering.h>

#include <algorithm>
#include <cassert>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace std;
using std::pair;
using std::stringstream;
using std::vector;
namespace gtsam {

// Instantiate base class
template class GTSAM_EXPORT Conditional<DiscreteFactor, DiscreteConditional>;

/* ************************************************************************** */
/// Return the stored factor if `f` is a conditional, so that products and
/// quotients use its representation.
static DiscreteFactor::shared_ptr StoredFactor(
    const DiscreteFactor::shared_ptr& f) {
  if (auto conditional = std::dynamic_pointer_cast<DiscreteConditional>(f)) {
    return conditional->factor();
  }
  return f;
}

/* ************************************************************************** */
/// Return `factor` with its keys in the order of `keys`, keeping the
/// representation of tables. Decision trees do not depend on key order, so
/// only their keys change.
/// Throws if `keys` is not a permutation of the
/// factor's keys and cardinalities.
static DiscreteFactor::shared_ptr InKeyOrder(
    const DiscreteFactor::shared_ptr& factor, const DiscreteKeys& keys) {
  const KeyVector& factorKeys = factor->keys();
  // Equal sizes and cardinality maps rule out duplicate keys as well.
  if (keys.size() != factorKeys.size() ||
      keys.cardinalities() != factor->cardinalities()) {
    throw std::invalid_argument(
        "DiscreteConditional: potentials keys and cardinalities must match.");
  }
  if (std::equal(factorKeys.begin(), factorKeys.end(), keys.begin(),
                 keys.end(), [](Key key, const DiscreteKey& discreteKey) {
                   return key == discreteKey.first;
                 })) {
    return factor;
  }
  if (auto table = std::dynamic_pointer_cast<TableFactor>(factor)) {
    return std::make_shared<TableFactor>(table->reorder(keys));
  }
  return std::make_shared<DecisionTreeFactor>(keys,
                                              factor->toDecisionTreeFactor());
}

/* ************************************************************************** */
DiscreteConditional::DiscreteConditional()
    : factor_(std::make_shared<DecisionTreeFactor>()) {}

/* ************************************************************************** */
DiscreteConditional::DiscreteConditional(const size_t nrFrontals,
                                         const DiscreteFactor& f)
    : DiscreteConditional(nrFrontals, f.discreteKeys(),
                          f / f.sum(nrFrontals)) {}

/* ************************************************************************** */
DiscreteConditional::DiscreteConditional(size_t nrFrontals,
                                         const DiscreteKeys& keys,
                                         const ADT& potentials)
    : BaseFactor(keys.indices(), keys.cardinalities()),
      BaseConditional(nrFrontals),
      factor_(std::make_shared<DecisionTreeFactor>(keys, potentials)) {}

/* ************************************************************************** */
DiscreteConditional::DiscreteConditional(
    size_t nrFrontals, const DiscreteKeys& keys,
    const DiscreteFactor::shared_ptr& potentials)
    : BaseFactor(keys.indices(), keys.cardinalities()),
      BaseConditional(nrFrontals) {
  if (!potentials) {
    throw std::invalid_argument(
        "DiscreteConditional: the potentials factor must not be null.");
  }
  factor_ = InKeyOrder(StoredFactor(potentials), keys);
}

/* ************************************************************************** */
DiscreteConditional::DiscreteConditional(const DecisionTreeFactor& joint,
                                         const DecisionTreeFactor& marginal)
    : BaseConditional(joint.size() - marginal.size()),
      factor_(std::make_shared<DecisionTreeFactor>(joint / marginal)) {
  keys_ = factor_->keys();
  cardinalities_ = factor_->cardinalities();
}

/* ************************************************************************** */
DiscreteConditional::DiscreteConditional(const DecisionTreeFactor& joint,
                                         const DecisionTreeFactor& marginal,
                                         const Ordering& orderedKeys)
    : DiscreteConditional(joint, marginal) {
  DiscreteKeys keys;
  for (Key key : orderedKeys) keys.emplace_back(key, cardinality(key));
  keys_ = keys.indices();
  factor_ = InKeyOrder(factor_, keys);
}

/* ************************************************************************** */
DiscreteConditional::DiscreteConditional(const Signature& signature)
    : DiscreteConditional(1, signature.discreteKeys(),
                          std::make_shared<DecisionTreeFactor>(
                              signature.discreteKeys(), signature.cpt())) {}

/* ************************************************************************** */
DiscreteConditional DiscreteConditional::operator*(
    const DiscreteConditional& other) const {
  // Take union of frontal keys
  KeySet newFrontals;
  for (auto&& key : this->frontals()) newFrontals.insert(key);
  for (auto&& key : other.frontals()) newFrontals.insert(key);

  // Check if frontals overlapped
  if (nrFrontals() + other.nrFrontals() > newFrontals.size())
    throw std::invalid_argument(
        "DiscreteConditional::operator* called with overlapping frontal keys.");

  // Now, add cardinalities.
  DiscreteKeys discreteKeys;
  for (auto&& key : frontals())
    discreteKeys.emplace_back(key, cardinality(key));
  for (auto&& key : other.frontals())
    discreteKeys.emplace_back(key, other.cardinality(key));

  // Sort
  std::sort(discreteKeys.begin(), discreteKeys.end());

  // Add parents to set, to make them unique
  std::set<DiscreteKey> parents;
  for (auto&& key : this->parents())
    if (!newFrontals.count(key)) parents.emplace(key, cardinality(key));
  for (auto&& key : other.parents())
    if (!newFrontals.count(key)) parents.emplace(key, other.cardinality(key));

  // Finally, add parents to keys, in order
  for (auto&& dk : parents) discreteKeys.push_back(dk);

  // Multiply the stored factors, so the product keeps their representation.
  return DiscreteConditional(newFrontals.size(), discreteKeys,
                             factor_->multiply(other.factor_));
}

/* ************************************************************************** */
DiscreteConditional DiscreteConditional::marginal(Key key) const {
  if (nrParents() > 0)
    throw std::invalid_argument(
        "DiscreteConditional::marginal: single argument version only valid for "
        "fully specified joint distributions (i.e., no parents).");

  // Calculate the keys as the frontal keys without the given key.
  DiscreteKeys discreteKeys{{key, cardinality(key)}};

  // Sum out all other frontal keys
  Ordering summedKeys;
  for (Key k : frontals())
    if (k != key) summedKeys.push_back(k);
  return DiscreteConditional(1, discreteKeys, sum(summedKeys));
}

/* ************************************************************************** */
void DiscreteConditional::print(const string& s,
                                const KeyFormatter& formatter) const {
  cout << s << " P( ";
  for (const_iterator it = beginFrontals(); it != endFrontals(); ++it) {
    cout << formatter(*it) << " ";
  }
  if (nrParents()) {
    cout << "| ";
    for (const_iterator it = beginParents(); it != endParents(); ++it) {
      cout << formatter(*it) << " ";
    }
  }
  cout << "):\n";
  printValues(formatter);
  cout << endl;
}

/* ************************************************************************** */
void DiscreteConditional::printValues(const KeyFormatter& formatter) const {
  // Print just the tree for decision trees, matching the historical output.
  if (auto tree = std::dynamic_pointer_cast<DecisionTreeFactor>(factor_)) {
    tree->ADT::print("", formatter);
  } else {
    factor_->print("", formatter);
  }
}

/* ************************************************************************** */
bool DiscreteConditional::equals(const DiscreteFactor& other,
                                 double tol) const {
  const auto* conditional = dynamic_cast<const DiscreteConditional*>(&other);
  if (!conditional) return false;
  // Compare values as decision trees, so that conditionals stored in
  // different representations can be equal.
  return DiscreteFactor::equals(other, tol) &&
         BaseConditional::equals(*conditional, tol) &&
         ADT(toDecisionTreeFactor()).equals(conditional->toDecisionTreeFactor(),
                                            tol);
}

/* ************************************************************************** */
DiscreteFactor::shared_ptr DiscreteConditional::multiply(
    const DiscreteFactor::shared_ptr& f) const {
  return factor_->multiply(StoredFactor(f));
}

/* ************************************************************************** */
DiscreteFactor::shared_ptr DiscreteConditional::operator/(
    const DiscreteFactor::shared_ptr& f) const {
  return *factor_ / StoredFactor(f);
}

/* ************************************************************************** */
TableFactor DiscreteConditional::toTableFactor() const {
  return factor_->toTableFactor();
}

/* ************************************************************************** */
/// Return the entries of `given` whose keys are in `keys`, skipping the rest.
template <typename KEYS>
static DiscreteValues SelectValues(const DiscreteValues& given,
                                   const KEYS& keys) {
  DiscreteValues selected;
  for (Key key : keys) {
    auto it = given.find(key);
    if (it != given.end()) selected[key] = it->second;
  }
  return selected;
}

/* ************************************************************************** */
void DiscreteConditional::checkParents(const DiscreteValues& given) const {
  for (Key key : parents()) {
    if (given.find(key) == given.end()) {
      given.print("parentsValues: ");
      throw runtime_error("DiscreteConditional::choose: parent value missing");
    }
  }
}

/* ************************************************************************** */
DiscreteValues DiscreteConditional::parentValues(const DiscreteValues& given,
                                                 bool forceComplete) const {
  if (forceComplete) checkParents(given);
  return SelectValues(given, parents());
}

/* ************************************************************************** */
DiscreteConditional::shared_ptr DiscreteConditional::choose(
    const DiscreteValues& given) const {
  // P(F|S=given)
  const DiscreteFactor::shared_ptr restricted =
      restrict(parentValues(given, false));

  // Collect all keys not in given.
  DiscreteKeys dKeys;
  for (Key j : frontals()) {
    dKeys.emplace_back(j, this->cardinality(j));
  }
  for (size_t i = nrFrontals(); i < size(); i++) {
    Key j = keys_[i];
    if (given.count(j) == 0) {
      dKeys.emplace_back(j, this->cardinality(j));
    }
  }
  return std::make_shared<DiscreteConditional>(nrFrontals(), dKeys,
                                               restricted);
}

/* ************************************************************************** */
DecisionTreeFactor::shared_ptr DiscreteConditional::likelihood(
    const DiscreteValues& frontalValues) const {
  const DiscreteValues selected = SelectValues(frontalValues, frontals());
  if (selected.size() < nrFrontals()) {
    frontalValues.print("frontalValues: ");
    throw runtime_error("DiscreteConditional::choose: frontal value missing");
  }
  const DiscreteFactor::shared_ptr restricted = restrict(selected);

  // Restricting keeps the remaining keys in order, so these are the parents.
  if (auto tree = std::dynamic_pointer_cast<DecisionTreeFactor>(restricted)) {
    return tree;
  }

  // Convert to a factor on the parents.
  DiscreteKeys discreteKeys;
  for (Key j : parents()) {
    discreteKeys.emplace_back(j, this->cardinality(j));
  }
  return std::make_shared<DecisionTreeFactor>(
      discreteKeys, restricted->toDecisionTreeFactor());
}

/* ****************************************************************************/
DecisionTreeFactor::shared_ptr DiscreteConditional::likelihood(
    size_t frontal) const {
  if (nrFrontals() != 1)
    throw std::invalid_argument(
        "Single value likelihood can only be invoked on single-variable "
        "conditional");
  DiscreteValues values;
  values.emplace(keys_[0], frontal);
  return likelihood(values);
}

/* ************************************************************************** */
size_t DiscreteConditional::argmax(const DiscreteValues& parentsValues) const {
  checkParents(parentsValues);

  // Initialize
  size_t maxValue = 0;
  double maxP = 0;
  DiscreteValues values = parentsValues;

  assert(nrFrontals() == 1);
  Key j = firstFrontalKey();
  for (size_t value = 0; value < cardinality(j); value++) {
    values[j] = value;
    double pValueS = (*this)(values);
    // Update MPE solution if better
    if (pValueS > maxP) {
      maxP = pValueS;
      maxValue = value;
    }
  }
  return maxValue;
}

/* ************************************************************************** */
void DiscreteConditional::sampleInPlace(DiscreteValues* values,
                                        std::mt19937_64* rng) const {
  // throw if more than one frontal:
  if (nrFrontals() != 1) {
    throw std::invalid_argument(
        "DiscreteConditional::sampleInPlace can only be called on single "
        "variable conditionals");
  }
  Key j = firstFrontalKey();
  // throw if values already contains j:
  if (values->count(j) > 0) {
    throw std::invalid_argument(
        "DiscreteConditional::sampleInPlace: values already contains j");
  }
  size_t sampled = sample(*values, rng);  // Sample variable given parents
  (*values)[j] = sampled;                 // store result in partial solution
}

/* ************************************************************************** */
size_t DiscreteConditional::sample(const DiscreteValues& parentsValues,
                                   std::mt19937_64* rng) const {
  checkParents(parentsValues);

  // TODO(Duy): only works for one key now, seems horribly slow this way
  if (nrFrontals() != 1) {
    throw std::invalid_argument(
        "DiscreteConditional::sample can only be called on single variable "
        "conditionals");
  }
  Key key = firstFrontalKey();
  size_t nj = cardinality(key);
  vector<double> p(nj);
  DiscreteValues values = parentsValues;
  for (size_t value = 0; value < nj; value++) {
    values[key] = value;
    p[value] = (*this)(values);  // P(F=value|S=parentsValues)
    if (p[value] == 1.0) {
      return value;  // shortcut exit
    }
  }

  // Check if rng is nullptr, then assign default
  rng = (rng == nullptr) ? &internal::defaultRandomNumberGenerator() : rng;

  std::discrete_distribution<size_t> distribution(p.begin(), p.end());
  return distribution(*rng);
}

/* ************************************************************************** */
size_t DiscreteConditional::sample(size_t parent_value,
                                   std::mt19937_64* rng) const {
  if (nrParents() != 1)
    throw std::invalid_argument(
        "Single value sample() can only be invoked on single-parent "
        "conditional");
  DiscreteValues values;
  values.emplace(keys_.back(), parent_value);
  return sample(values, rng);
}

/* ************************************************************************** */
size_t DiscreteConditional::sample(std::mt19937_64* rng) const {
  if (nrParents() != 0)
    throw std::invalid_argument(
        "sample() can only be invoked on no-parent prior");
  DiscreteValues values;
  return sample(values, rng);
}

/* ************************************************************************* */
vector<DiscreteValues> DiscreteConditional::frontalAssignments() const {
  vector<pair<Key, size_t>> pairs;
  for (Key key : frontals()) pairs.emplace_back(key, cardinalities_.at(key));
  vector<pair<Key, size_t>> rpairs(pairs.rbegin(), pairs.rend());
  return DiscreteValues::CartesianProduct(rpairs);
}

/* ************************************************************************* */
vector<DiscreteValues> DiscreteConditional::allAssignments() const {
  vector<pair<Key, size_t>> pairs;
  for (Key key : parents()) pairs.emplace_back(key, cardinalities_.at(key));
  for (Key key : frontals()) pairs.emplace_back(key, cardinalities_.at(key));
  vector<pair<Key, size_t>> rpairs(pairs.rbegin(), pairs.rend());
  return DiscreteValues::CartesianProduct(rpairs);
}

/* ************************************************************************* */
// Print out signature.
static void streamSignature(const DiscreteConditional& conditional,
                            const KeyFormatter& keyFormatter,
                            stringstream* ss) {
  *ss << "P(";
  bool first = true;
  for (Key key : conditional.frontals()) {
    if (!first) *ss << ",";
    *ss << keyFormatter(key);
    first = false;
  }
  if (conditional.nrParents() > 0) {
    *ss << "|";
    bool first = true;
    for (Key parent : conditional.parents()) {
      if (!first) *ss << ",";
      *ss << keyFormatter(parent);
      first = false;
    }
  }
  *ss << "):";
}

/* ************************************************************************* */
std::string DiscreteConditional::markdown(const KeyFormatter& keyFormatter,
                                          const Names& names) const {
  stringstream ss;
  ss << " *";
  streamSignature(*this, keyFormatter, &ss);
  ss << "*\n" << std::endl;
  if (nrParents() == 0) {
    // We have no parents, call factor method.
    ss << factor_->markdown(keyFormatter, names);
    return ss.str();
  }

  // Print out header.
  ss << "|";
  for (Key parent : parents()) {
    ss << "*" << keyFormatter(parent) << "*|";
  }

  auto frontalAssignments = this->frontalAssignments();
  for (const auto& a : frontalAssignments) {
    for (auto&& it = beginFrontals(); it != endFrontals(); ++it) {
      size_t index = a.at(*it);
      ss << DiscreteValues::Translate(names, *it, index);
    }
    ss << "|";
  }
  ss << "\n";

  // Print out separator with alignment hints.
  ss << "|";
  size_t n = frontalAssignments.size();
  for (size_t j = 0; j < nrParents() + n; j++) ss << ":-:|";
  ss << "\n";

  // Print out all rows.
  size_t count = 0;
  for (const auto& a : allAssignments()) {
    if (count == 0) {
      ss << "|";
      for (auto&& it = beginParents(); it != endParents(); ++it) {
        size_t index = a.at(*it);
        ss << DiscreteValues::Translate(names, *it, index) << "|";
      }
    }
    ss << operator()(a) << "|";
    count = (count + 1) % n;
    if (count == 0) ss << "\n";
  }
  return ss.str();
}

/* ************************************************************************ */
string DiscreteConditional::html(const KeyFormatter& keyFormatter,
                                 const Names& names) const {
  stringstream ss;
  ss << "<div>\n<p>  <i>";
  streamSignature(*this, keyFormatter, &ss);
  ss << "</i></p>\n";
  if (nrParents() == 0) {
    // We have no parents, call factor method.
    ss << factor_->html(keyFormatter, names);
    return ss.str();
  }

  // Print out preamble.
  ss << "<table class='DiscreteConditional'>\n  <thead>\n";

  // Print out header row.
  ss << "    <tr>";
  for (Key parent : parents()) {
    ss << "<th><i>" << keyFormatter(parent) << "</i></th>";
  }
  auto frontalAssignments = this->frontalAssignments();
  for (const auto& a : frontalAssignments) {
    ss << "<th>";
    for (auto&& it = beginFrontals(); it != endFrontals(); ++it) {
      size_t index = a.at(*it);
      ss << DiscreteValues::Translate(names, *it, index);
    }
    ss << "</th>";
  }
  ss << "</tr>\n";

  // Finish header and start body.
  ss << "  </thead>\n  <tbody>\n";

  // Output all rows, one per assignment:
  size_t count = 0, n = frontalAssignments.size();
  for (const auto& a : allAssignments()) {
    if (count == 0) {
      ss << "    <tr>";
      for (auto&& it = beginParents(); it != endParents(); ++it) {
        size_t index = a.at(*it);
        ss << "<th>" << DiscreteValues::Translate(names, *it, index) << "</th>";
      }
    }
    ss << "<td>" << operator()(a) << "</td>";  // value
    count = (count + 1) % n;
    if (count == 0) ss << "</tr>\n";
  }

  // Finish up
  ss << "  </tbody>\n</table>\n</div>";
  return ss.str();
}

/* ************************************************************************* */
double DiscreteConditional::evaluate(const HybridValues& x) const {
  return this->operator()(x.discrete());
}

/* ************************************************************************* */
DiscreteFactor::shared_ptr DiscreteConditional::prune(
    size_t maxNrAssignments) const {
  // Construct from the pruned factor, which renormalizes it.
  return std::make_shared<DiscreteConditional>(
      nrFrontals(), *factor_->prune(maxNrAssignments));
}

/* ************************************************************************* */
DiscreteFactor::shared_ptr DiscreteConditional::prune(
    size_t maxNrAssignments, PruneTiePolicy tiePolicy) const {
  checkPruneTies(maxNrAssignments, tiePolicy);
  // Virtual call, so derived classes such as TableDistribution keep their type.
  return prune(maxNrAssignments);
}

/* ************************************************************************ */
void DiscreteConditional::removeDiscreteModes(const DiscreteValues& given) {
  const DiscreteFactor::shared_ptr restricted = restrict(given);

  // Get the leftover DiscreteKey frontals
  DiscreteKeys frontals;
  std::for_each(this->frontals().begin(), this->frontals().end(), [&](Key key) {
    // Check if frontal key exists in given, if not add to new frontals
    if (given.count(key) == 0) {
      frontals.emplace_back(key, this->cardinalities_.at(key));
    }
  });
  // Get the leftover DiscreteKey parents
  DiscreteKeys parents;
  std::for_each(this->parents().begin(), this->parents().end(), [&](Key key) {
    // Check if parent key exists in given, if not add to new parents
    if (given.count(key) == 0) {
      parents.emplace_back(key, this->cardinalities_.at(key));
    }
  });

  DiscreteKeys allDkeys(frontals);
  allDkeys.insert(allDkeys.end(), parents.begin(), parents.end());

  // Update the conditional
  this->keys_ = allDkeys.indices();
  this->cardinalities_ = allDkeys.cardinalities();
  this->factor_ = InKeyOrder(restricted, allDkeys);
  this->nrFrontals_ = frontals.size();
}

/* ************************************************************************* */
double DiscreteConditional::negLogConstant() const { return 0.0; }

/* ************************************************************************* */

}  // namespace gtsam
