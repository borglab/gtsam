#pragma once

#include <algorithm>
#include <cctype>
#include <forward_list>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace containers {

struct Node {
  explicit Node(int id) : id(id) {}
  int id;
};

using Nodes = std::vector<std::shared_ptr<Node>>;

using Stack = std::forward_list<int>;

struct IgnoreCase {
  bool operator()(const std::string& a, const std::string& b) const {
    return std::lexicographical_compare(
        a.begin(), a.end(), b.begin(), b.end(),
        [](char x, char y) { return std::tolower(x) < std::tolower(y); });
  }
};

using Names = std::set<std::string, IgnoreCase>;

// Doesn't derive from a standard container
class Weights {
 public:
  void insert(const std::string& name, double weight) {
    weights_[name] = weight;
  }
  double at(const std::string& name) const {
    if (!weights_.count(name)) {
      throw std::out_of_range("There is no weight for " + name);
    }
    return weights_.at(name);
  }
  size_t size() const { return weights_.size(); }

  using const_iterator = std::map<std::string, double>::const_iterator;
  const_iterator begin() const { return weights_.begin(); }
  const_iterator end() const { return weights_.end(); }
  const_iterator find(const std::string& name) const {
    return weights_.find(name);
  }

 private:
  std::map<std::string, double> weights_;
};

}  // namespace containers
