//*************************************************************************
// base
//*************************************************************************

namespace gtsam {

#include <gtsam/geometry/Cal3Bundler.h>
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Cal3Fisheye.h>
#include <gtsam/geometry/Cal3Unified.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/CalibratedCamera.h>
#include <gtsam/geometry/EssentialMatrix.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot2.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/navigation/ImuBias.h>

// #####

#include <gtsam/base/debug.h>
bool isDebugVersion();

#include <gtsam/base/DSFMap.h>
class IndexPair {
  IndexPair();
  IndexPair(size_t i, size_t j);
  size_t i() const;
  size_t j() const;
};

template<KEY = {gtsam::IndexPair}>
class DSFMap {
  DSFMap();
  KEY find(const KEY& key) const;
  void merge(const KEY& x, const KEY& y);
  std::map<KEY, This::Set> sets() const;
};

// Used in Matlab wrapper
class IndexPairSet {
  IndexPairSet();
  // common STL methods
  size_t size() const;
  bool empty() const;
  void clear();

  // structure specific methods
  void insert(gtsam::IndexPair key);
  bool erase(gtsam::IndexPair key);        // returns true if value was removed
  bool count(gtsam::IndexPair key) const;  // returns true if value exists
};

// Used in Matlab wrapper
class IndexPairVector {
  IndexPairVector();
  IndexPairVector(const gtsam::IndexPairVector& other);

  // common STL methods
  size_t size() const;
  bool empty() const;
  void clear();

  // structure specific methods
  gtsam::IndexPair at(size_t i) const;
  void push_back(gtsam::IndexPair key) const;
};

gtsam::IndexPairVector IndexPairSetAsArray(gtsam::IndexPairSet& set);

// Used in Matlab wrapper
class IndexPairSetMap {
  IndexPairSetMap();
  // common STL methods
  size_t size() const;
  bool empty() const;
  void clear();

  // structure specific methods
  gtsam::IndexPairSet at(gtsam::IndexPair& key);
};

#include <gtsam/base/Matrix.h>
#include <gtsam/base/MatrixSerialization.h>
bool linear_independent(const gtsam::Matrix& A, const gtsam::Matrix& B,
                        double tol = 1e-9);

#include <gtsam/base/Value.h>
virtual class Value {
  // No constructors because this is an abstract class

  // Testable
  void print(string str = "") const;

  // Manifold
  size_t dim() const;
};

#include <gtsam/base/GenericValue.h>
template <T = {gtsam::Vector, gtsam::Matrix, gtsam::Point2, gtsam::Point3, gtsam::Rot2,
               gtsam::Rot3, gtsam::Pose2, gtsam::Pose3, gtsam::StereoPoint2,
               gtsam::Cal3_S2, gtsam::Cal3DS2, gtsam::Cal3Bundler,
               gtsam::Cal3Fisheye, gtsam::Cal3Unified, gtsam::EssentialMatrix,
               gtsam::CalibratedCamera, gtsam::imuBias::ConstantBias}>
virtual class GenericValue : gtsam::Value {
  void serializable() const;
};

#include <gtsam/base/Lattice.h>
enum class LatticeReduction { None, LLL, KZ };

class LatticePoint {
  LatticePoint();
  LatticePoint(const gtsam::Vector& coordinates, const gtsam::Vector& point,
               double squaredDistance);
  gtsam::Vector coordinates;
  gtsam::Vector point;
  double squaredDistance;
  void print(string s = "") const;
  bool equals(const gtsam::LatticePoint& other, double tol = 1e-9) const;
};

class KClosestPointsResult {
  KClosestPointsResult();
  KClosestPointsResult(const gtsam::Matrix& coordinates,
                       const gtsam::Matrix& points,
                       const gtsam::Vector& squaredDistances,
                       const gtsam::Vector& weights);
  gtsam::Matrix coordinates;
  gtsam::Matrix points;
  gtsam::Vector squaredDistances;
  gtsam::Vector weights;
  size_t size() const;
  void print(string s = "") const;
  bool equals(const gtsam::KClosestPointsResult& other,
              double tol = 1e-9) const;
};

class Lattice {
  Lattice(const gtsam::Matrix& generator,
          gtsam::LatticeReduction reduction = gtsam::LatticeReduction::LLL);
  static gtsam::Lattice FromCovariance(
      const gtsam::Matrix& covariance,
      gtsam::LatticeReduction reduction = gtsam::LatticeReduction::LLL);
  static gtsam::Lattice FromInformation(
      const gtsam::Matrix& information,
      gtsam::LatticeReduction reduction = gtsam::LatticeReduction::LLL);

  gtsam::LatticePoint closestPoint(const gtsam::Vector& x) const;
  gtsam::KClosestPointsResult kClosestPoints(const gtsam::Vector& x,
                                             size_t k) const;
  gtsam::LatticePoint closestInteger(const gtsam::Vector& uHat) const;
  gtsam::KClosestPointsResult kClosestIntegers(const gtsam::Vector& uHat,
                                               size_t k) const;
  gtsam::LatticePoint shortestVector() const;

  size_t dimension() const;
  size_t ambientDimension() const;
  gtsam::LatticeReduction reduction() const;
  const gtsam::Matrix& generator() const;
  const gtsam::Matrix& reducedGenerator() const;
  const gtsam::Matrix& unimodularTransform() const;
  const gtsam::Matrix& lowerTriangular() const;
  const gtsam::Matrix& rotation() const;
  const gtsam::Matrix& inverseLowerTriangular() const;
  bool isLllReduced(double delta = 0.75, double tol = 1e-9) const;
  bool isKzReduced(double tol = 1e-9) const;
  void print(string s = "") const;
  bool equals(const gtsam::Lattice& other, double tol = 1e-9) const;
};

}  // namespace gtsam
