// containers.i
// MATLAB container proxies. Python uses native lists and dictionaries.
// Author: Frank Dellaert (ChebyshevScenario containers)
namespace std {
#include <vector>
template<T>
class vector {
  vector();
  size_t size() const;
  T at(size_t pos) const;
  void push_back(const T& value);
};
typedef std::vector<double> vectordouble;
typedef std::vector<gtsam::Vector> vectorVector;
typedef std::vector<gtsam::AugmentedLagrangianSolverState> vectorAugmentedLagrangianSolverState;
typedef std::vector<gtsam::AmbiguityEdge> vectorAmbiguityEdge;
typedef std::vector<gtsam::Gal3> vectorGal3;
typedef std::vector<size_t> vectorsize_t;
}

namespace gtsam {
class KeyMatrixMap {
  KeyMatrixMap();
  size_t size() const;
  gtsam::Matrix at(gtsam::Key key) const;
};

class NavStateSequence {
  NavStateSequence();
  size_t size() const;
  gtsam::NavState at(double time) const;
  void emplace(double time, const gtsam::NavState& state);
};
}
