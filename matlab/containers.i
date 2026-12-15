// MATLAB container proxies. Python uses native lists through STL conversion.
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
typedef std::vector<gtsam::PseudorangeMeasurement> vectorPseudorangeMeasurement;
typedef std::vector<gtsam::SingleDifferencePseudorangeMeasurement> vectorSingleDifferencePseudorangeMeasurement;
typedef std::vector<gtsam::DopplerMeasurement> vectorDopplerMeasurement;
typedef std::vector<gtsam::SingleDifferenceDopplerMeasurement> vectorSingleDifferenceDopplerMeasurement;
typedef std::vector<gtsam::AmbiguityEdge> vectorAmbiguityEdge;
typedef std::vector<size_t> vectorsize_t;
}
