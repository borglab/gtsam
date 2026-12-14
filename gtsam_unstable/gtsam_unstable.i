/**
 * Matlab toolbox interface definition for gtsam_unstable
 */

// specify the classes from gtsam we are using
virtual class gtsam::Value;
class gtsam::Vector6;
class gtsam::Point2;
class gtsam::Point2Vector;
class gtsam::Rot2;
class gtsam::Pose2;
class gtsam::Point3;
class gtsam::StereoCamera;
class gtsam::SO3;
class gtsam::SO4;
class gtsam::SOn;
class gtsam::Rot3;
class gtsam::Pose3;
class gtsam::StereoCamera;
class gtsam::SmartProjectionParams;
class gtsam::SmartStereoProjectionFactor;
virtual class gtsam::noiseModel::Base;
virtual class gtsam::noiseModel::Gaussian;
virtual class gtsam::noiseModel::Isotropic;
virtual class gtsam::imuBias::ConstantBias;
virtual class gtsam::NonlinearFactor;
virtual class gtsam::NoiseModelFactor;
virtual class gtsam::NoiseModelFactorN;
virtual class gtsam::GaussianProposal;
virtual class gtsam::GaussianFactor;
virtual class gtsam::HessianFactor;
virtual class gtsam::JacobianFactor;
class gtsam::Cal3_S2;
class gtsam::Cal3DS2;
class gtsam::Cal3_S2Stereo;
class gtsam::GaussianFactorGraph;
class gtsam::NonlinearFactorGraph;
class gtsam::Ordering;
class gtsam::Values;
class gtsam::StateData;
class gtsam::Key;
class gtsam::VectorValues;
class gtsam::KeyList;
class gtsam::KeySet;
class gtsam::KeyVector;
class gtsam::VectorField;
class gtsam::Pose2Transition;
class gtsam::LevenbergMarquardtParams;
class gtsam::ISAM2Params;
class gtsam::GaussianDensity;
class gtsam::LevenbergMarquardtOptimizer;
class gtsam::FixedLagSmoother;
class gtsam::StereoPoint2;

namespace gtsam {

#include <gtsam_unstable/geometry/AugmentedPoint.h>
// Only the wrappers restrict spatial dimensions to 2 and 3.
template <N = {2, 3}>
class AugmentedPoint {
  // Standard Constructors
  AugmentedPoint();
  AugmentedPoint(const gtsam::Vector& point);

  // Group
  static gtsam::AugmentedPoint<N> Identity();

  // Standard Interface
  int dim() const;
  double norm() const;
  double dot(const gtsam::AugmentedPoint<N>& other) const;

  // MATLAB needs a numeric vector type; the lambda preserves the C++ return type.
  @pybind_lambda
  gtsam::Vector vector() const;

  // Testable
  void print(const std::string& s = "") const;
  bool equals(const gtsam::AugmentedPoint<N>& other, double tol = 1e-9) const;
};

// Typed access belongs to unstable rather than the stable Values wrapper.
template <N = {2, 3}>
void insertAugmentedPoint(gtsam::Key key, const gtsam::AugmentedPoint<N>& point,
                          gtsam::Values& values);

template <N = {2, 3}>
void updateAugmentedPoint(gtsam::Key key, const gtsam::AugmentedPoint<N>& point,
                          gtsam::Values& values);

template <N = {2, 3}>
void insertOrAssignAugmentedPoint(gtsam::Key key,
                                  const gtsam::AugmentedPoint<N>& point,
                                  gtsam::Values& values);

template <N = {2, 3}>
gtsam::AugmentedPoint<N> atAugmentedPoint(gtsam::Key key,
                                         const gtsam::Values& values);

// Dimension overloads avoid nested type arguments in wrapped free functions.
template <N = {2, 3}>
gtsam::Matrix qcqpValue(const gtsam::AugmentedPoint<N>& typedValue);

template <N = {2, 3}>
void insertQcqpValue(gtsam::Key key,
                     const gtsam::AugmentedPoint<N>& typedValue,
                     gtsam::Values& qcqpValues);

template <N = {2, 3}>
gtsam::AugmentedPoint<N> fromQcqpValue(const gtsam::Matrix& qcqpValue);

template <N = {2, 3}>
gtsam::Values extractQcqpValues(const gtsam::Values& qcqpValues);

#include <gtsam_unstable/geometry/Pose3Upright.h>
class Pose3Upright {
  Pose3Upright();
  Pose3Upright(const gtsam::Pose3Upright& other);
  Pose3Upright(const gtsam::Rot2& bearing, const gtsam::Point3& t);
  Pose3Upright(double x, double y, double z, double theta);
  Pose3Upright(const gtsam::Pose2& pose, double z);

  void print(string s = "") const;
  bool equals(const gtsam::Pose3Upright& pose, double tol) const;

  double x() const;
  double y() const;
  double z() const;
  double theta() const;

  gtsam::Point2 translation2() const;
  gtsam::Point3 translation() const;
  gtsam::Rot2 rotation2() const;
  gtsam::Rot3 rotation() const;
  gtsam::Pose2 pose2() const;
  gtsam::Pose3 pose() const;

  size_t dim() const;
  gtsam::Pose3Upright retract(const gtsam::Vector& v) const;
  gtsam::Vector localCoordinates(const gtsam::Pose3Upright& p2) const;

  static gtsam::Pose3Upright Identity();
  gtsam::Pose3Upright inverse(
      gtsam::OptionalJacobian<4, 4> H1 = nullptr) const;
  gtsam::Pose3Upright compose(
      const gtsam::Pose3Upright& p2,
      gtsam::OptionalJacobian<4, 4> H1 = nullptr,
      gtsam::OptionalJacobian<4, 4> H2 = nullptr) const;
  gtsam::Pose3Upright between(
      const gtsam::Pose3Upright& p2,
      gtsam::OptionalJacobian<4, 4> H1 = nullptr,
      gtsam::OptionalJacobian<4, 4> H2 = nullptr) const;

  static gtsam::Pose3Upright Expmap(const gtsam::Vector& xi);
  static gtsam::Vector Logmap(const gtsam::Pose3Upright& p);

  void serializable() const; // enabling serialization functionality
}; // \class Pose3Upright

#include <gtsam_unstable/geometry/SimWall2D.h>
class SimWall2D {
  SimWall2D();
  SimWall2D(const gtsam::Point2& a, const gtsam::Point2& b);
  SimWall2D(double ax, double ay, double bx, double by);

  void print(string s = "") const;
  bool equals(const gtsam::SimWall2D& other, double tol) const;

  gtsam::Point2 a() const;
  gtsam::Point2 b() const;

  gtsam::SimWall2D scale(double s) const;
  double length() const;
  gtsam::Point2 midpoint() const;

  bool intersects(
      const gtsam::SimWall2D& wall, gtsam::Point2@ pt = nullptr) const;

  gtsam::Point2 norm() const;
  gtsam::Rot2 reflection(const gtsam::Point2& init, const gtsam::Point2& intersection) const;
};

#include <gtsam_unstable/geometry/SimPolygon2D.h>
class SimPolygon2D {
   static void seedGenerator(size_t seed);
   static gtsam::SimPolygon2D createTriangle(const gtsam::Point2& pA, const gtsam::Point2& pB, const gtsam::Point2& pC);
   static gtsam::SimPolygon2D createRectangle(const gtsam::Point2& p, double height, double width);

   static gtsam::SimPolygon2D randomTriangle(double side_len, double mean_side_len, double sigma_side_len,
       double min_vertex_dist, double min_side_len, const gtsam::SimPolygon2DVector& existing_polys);
   static gtsam::SimPolygon2D randomRectangle(double side_len, double mean_side_len, double sigma_side_len,
       double min_vertex_dist, double min_side_len, const gtsam::SimPolygon2DVector& existing_polys);

   const gtsam::Point2& landmark(size_t i) const;
   size_t size() const;
   const gtsam::Point2Vector& vertices() const;

   bool equals(const gtsam::SimPolygon2D& p, double tol) const;
   void print(string s = "") const;

   gtsam::SimWall2DVector walls() const;
   bool contains(const gtsam::Point2& p) const;
   bool overlaps(const gtsam::SimPolygon2D& p) const;

   static bool anyContains(const gtsam::Point2& p, const gtsam::SimPolygon2DVector& obstacles);
   static bool anyOverlaps(const gtsam::SimPolygon2D& p, const gtsam::SimPolygon2DVector& obstacles);
   static bool insideBox(double s, const gtsam::Point2& p);
   static bool nearExisting(const gtsam::Point2Vector& S,
       const gtsam::Point2& p, double threshold);

   static gtsam::Point2 randomPoint2(double s);
   static gtsam::Rot2 randomAngle();
   static double randomDistance(
       double mu, double sigma, double min_dist = -1.0);
   static gtsam::Point2 randomBoundedPoint2(double boundary_size,
       const gtsam::Point2Vector& landmarks, double min_landmark_dist);
   static gtsam::Point2 randomBoundedPoint2(double boundary_size,
       const gtsam::Point2Vector& landmarks,
       const gtsam::SimPolygon2DVector& obstacles, double min_landmark_dist);
   static gtsam::Point2 randomBoundedPoint2(double boundary_size,
       const gtsam::SimPolygon2DVector& obstacles);
   static gtsam::Point2 randomBoundedPoint2(
       const gtsam::Point2& LL_corner, const gtsam::Point2& UR_corner,
       const gtsam::Point2Vector& landmarks,
       const gtsam::SimPolygon2DVector& obstacles, double min_landmark_dist);
   static gtsam::Pose2 randomFreePose(double boundary_size, const gtsam::SimPolygon2DVector& obstacles);
 };

 // std::vector<gtsam::SimWall2D>
 class SimWall2DVector
 {
   //Capacity
   size_t size() const;
   size_t max_size() const;
   void resize(size_t sz);
   size_t capacity() const;
   bool empty() const;
   void reserve(size_t n);

   //Element access
   gtsam::SimWall2D at(size_t n) const;
   gtsam::SimWall2D front() const;
   gtsam::SimWall2D back() const;

   //Modifiers
   void assign(size_t n, const gtsam::SimWall2D& u);
   void push_back(const gtsam::SimWall2D& x);
   void pop_back();
 };

 // std::vector<gtsam::SimPolygon2D>
 class SimPolygon2DVector
 {
   //Capacity
   size_t size() const;
   size_t max_size() const;
   void resize(size_t sz);
   size_t capacity() const;
   bool empty() const;
   void reserve(size_t n);

   //Element access
   gtsam::SimPolygon2D at(size_t n) const;
   gtsam::SimPolygon2D front() const;
   gtsam::SimPolygon2D back() const;

   //Modifiers
   void assign(size_t n, const gtsam::SimPolygon2D& u);
   void push_back(const gtsam::SimPolygon2D& x);
   void pop_back();
 };

#include <gtsam_unstable/slam/BetweenFactorEM.h>
template<T = {gtsam::Pose2}>
virtual class BetweenFactorEM : gtsam::NonlinearFactor {
  BetweenFactorEM(gtsam::Key key1, gtsam::Key key2, const T& relativePose,
      const gtsam::noiseModel::Gaussian* model_inlier, const gtsam::noiseModel::Gaussian* model_outlier,
      double prior_inlier, double prior_outlier);

  BetweenFactorEM(gtsam::Key key1, gtsam::Key key2, const T& relativePose,
        const gtsam::noiseModel::Gaussian* model_inlier, const gtsam::noiseModel::Gaussian* model_outlier,
        double prior_inlier, double prior_outlier,  bool flag_bump_up_near_zero_probs);

  gtsam::Vector whitenedError(
      const gtsam::Values& x,
      gtsam::OptionalMatrixVecType H = nullptr) const;
  gtsam::Vector unwhitenedError(const gtsam::Values& x) const;
  gtsam::Vector calcIndicatorProb(const gtsam::Values& x) const;
  const gtsam::Pose2& measured() const; // TODO: figure out how to output a template instead
  void set_flag_bump_up_near_zero_probs(bool flag);
  bool get_flag_bump_up_near_zero_probs() const;

  void updateNoiseModels(const gtsam::Values& values, const gtsam::NonlinearFactorGraph& graph);
  void updateNoiseModels_givenCovs(const gtsam::Values& values,
      const gtsam::Matrix& cov1, const gtsam::Matrix& cov2,
      const gtsam::Matrix& cov12);
  gtsam::Matrix get_model_inlier_cov() const;
  gtsam::Matrix get_model_outlier_cov() const;

  void serializable() const; // enabling serialization functionality
};

#include <gtsam_unstable/slam/TransformBtwRobotsUnaryFactorEM.h>
template<T = {gtsam::Pose2}>
virtual class TransformBtwRobotsUnaryFactorEM : gtsam::NonlinearFactor {
  TransformBtwRobotsUnaryFactorEM(gtsam::Key key, const T& relativePose, gtsam::Key keyA, gtsam::Key keyB,
      const gtsam::Values& valA, const gtsam::Values& valB,
      const gtsam::noiseModel::Gaussian* model_inlier, const gtsam::noiseModel::Gaussian* model_outlier,
      double prior_inlier, double prior_outlier);

  TransformBtwRobotsUnaryFactorEM(gtsam::Key key, const T& relativePose, gtsam::Key keyA, gtsam::Key keyB,
        const gtsam::Values& valA, const gtsam::Values& valB,
        const gtsam::noiseModel::Gaussian* model_inlier, const gtsam::noiseModel::Gaussian* model_outlier,
        double prior_inlier, double prior_outlier, bool flag_bump_up_near_zero_probs, bool start_with_M_step);

  gtsam::Vector whitenedError(
      const gtsam::Values& x,
      gtsam::OptionalMatrixVecType H = nullptr) const;
  gtsam::Vector unwhitenedError(const gtsam::Values& x) const;
  gtsam::Vector calcIndicatorProb(const gtsam::Values& x) const;
  void setValAValB(
      const gtsam::Values& valA, const gtsam::Values& valB);

  void updateNoiseModels(const gtsam::Values& values, const gtsam::NonlinearFactorGraph& graph);
  void updateNoiseModels_givenCovs(const gtsam::Values& values,
      const gtsam::Matrix& cov1, const gtsam::Matrix& cov2,
      const gtsam::Matrix& cov12);
  gtsam::Matrix get_model_inlier_cov() const;
  gtsam::Matrix get_model_outlier_cov() const;

  void serializable() const; // enabling serialization functionality
};

#include <gtsam_unstable/slam/TransformBtwRobotsUnaryFactor.h>
template<T = {gtsam::Pose2}>
virtual class TransformBtwRobotsUnaryFactor : gtsam::NonlinearFactor {
  TransformBtwRobotsUnaryFactor(gtsam::Key key, const T& relativePose, gtsam::Key keyA, gtsam::Key keyB,
      const gtsam::Values& valA, const gtsam::Values& valB,
      const gtsam::noiseModel::Gaussian* model);

  gtsam::Vector whitenedError(
      const gtsam::Values& x,
      gtsam::OptionalMatrixVecType H = nullptr) const;
  gtsam::Vector unwhitenedError(const gtsam::Values& x) const;
  void setValAValB(
      const gtsam::Values& valA, const gtsam::Values& valB);

  void serializable() const; // enabling serialization functionality
};

#include <gtsam_unstable/slam/KnownLandmarkSquaredRangeFactor.h>

// Instantiate the supported position types.
template <POSITION>
virtual class KnownLandmarkSquaredRangeFactor : gtsam::NoiseModelFactor {
  KnownLandmarkSquaredRangeFactor(
      gtsam::Key key, const gtsam::Vector& wL, double measuredRange,
      const gtsam::noiseModel::Base* model);

  gtsam::Vector evaluateError(const POSITION& wX) const;
};

// Ordinary nonlinear factors.
typedef gtsam::KnownLandmarkSquaredRangeFactor<gtsam::Vector2>
    KnownLandmarkSquaredRangeFactor2;
typedef gtsam::KnownLandmarkSquaredRangeFactor<gtsam::Vector3>
    KnownLandmarkSquaredRangeFactor3;

// Factors supporting both nonlinear optimization and QCQP conversion.
typedef gtsam::KnownLandmarkSquaredRangeFactor<gtsam::AugmentedPoint<2>>
    KnownLandmarkSquaredRangeFactorAugmentedPoint2;
typedef gtsam::KnownLandmarkSquaredRangeFactor<gtsam::AugmentedPoint<3>>
    KnownLandmarkSquaredRangeFactorAugmentedPoint3;

#include <gtsam_unstable/slam/SmartRangeFactor.h>
virtual class SmartRangeFactor : gtsam::NoiseModelFactor {
  SmartRangeFactor(double s);

  void addRange(gtsam::Key key, double measuredRange);
  gtsam::Point2 triangulate(const gtsam::Values& x) const;
  //void print(string s) const;

};

class TimeOfArrival {
  TimeOfArrival();
  TimeOfArrival(double speed);
  double measure(const gtsam::Event& event, const gtsam::Point3& sensor) const;
};

#include <gtsam_unstable/slam/TOAFactor.h>
virtual class TOAFactor : gtsam::NoiseModelFactor {
  // For now, because of overload issues, we only expose constructor with known sensor coordinates:
  TOAFactor(gtsam::Key key1, gtsam::Point3 sensor, double measured,
            const gtsam::noiseModel::Base* noiseModel);
  static void InsertEvent(gtsam::Key key, const gtsam::Event& event, gtsam::Values* values);
};

//*************************************************************************
// nonlinear
//*************************************************************************
#include <gtsam/nonlinear/FixedLagSmoother.h>

#include <gtsam_unstable/nonlinear/ConcurrentFilteringAndSmoothing.h>
virtual class ConcurrentFilter {
  void print(string s = "Concurrent Filter:\n") const;
  bool equals(const gtsam::ConcurrentFilter& rhs, double tol) const;
};

virtual class ConcurrentSmoother {
  void print(string s = "Concurrent Smoother:\n") const;
  bool equals(const gtsam::ConcurrentSmoother& rhs, double tol) const;
};

// Synchronize function
void synchronize(gtsam::ConcurrentFilter& filter, gtsam::ConcurrentSmoother& smoother);

#include <gtsam_unstable/nonlinear/ConcurrentBatchFilter.h>
class ConcurrentBatchFilterResult {
  size_t getIterations() const;
  size_t getLambdas() const;
  size_t getNonlinearVariables() const;
  size_t getLinearVariables() const;
  double getError() const;
};

virtual class ConcurrentBatchFilter : gtsam::ConcurrentFilter {
  ConcurrentBatchFilter();
  ConcurrentBatchFilter(const gtsam::LevenbergMarquardtParams& parameters);

  const gtsam::NonlinearFactorGraph& getFactors() const;
  const gtsam::Values& getLinearizationPoint() const;
  const gtsam::Ordering& getOrdering() const;
  const gtsam::VectorValues& getDelta() const;

  gtsam::ConcurrentBatchFilterResult update(
      const gtsam::NonlinearFactorGraph& newFactors =
          gtsam::NonlinearFactorGraph(),
      const gtsam::Values& newTheta = gtsam::Values(),
      const std::optional<gtsam::KeyList>& keysToMove = std::nullopt,
      const std::optional<std::vector<size_t>>& removeFactorIndices =
          std::nullopt);
  gtsam::Values calculateEstimate() const;
};

#include <gtsam_unstable/nonlinear/ConcurrentBatchSmoother.h>
class ConcurrentBatchSmootherResult {
  size_t getIterations() const;
  size_t getLambdas() const;
  size_t getNonlinearVariables() const;
  size_t getLinearVariables() const;
  double getError() const;
};

virtual class ConcurrentBatchSmoother : gtsam::ConcurrentSmoother {
  ConcurrentBatchSmoother();
  ConcurrentBatchSmoother(const gtsam::LevenbergMarquardtParams& parameters);

  const gtsam::NonlinearFactorGraph& getFactors() const;
  const gtsam::Values& getLinearizationPoint() const;
  const gtsam::Ordering& getOrdering() const;
  const gtsam::VectorValues& getDelta() const;

  gtsam::ConcurrentBatchSmootherResult update(
      const gtsam::NonlinearFactorGraph& newFactors =
          gtsam::NonlinearFactorGraph(),
      const gtsam::Values& newTheta = gtsam::Values(),
      const std::optional<std::vector<size_t>>& removeFactorIndices =
          std::nullopt);
  gtsam::Values calculateEstimate() const;
};

// WNOA motion and interpolation factors for AugmentedPoint positions. The
// interpolator for these positions is instantiated in gtsam_unstable.
#include <gtsam/nonlinear/WnoaFactor.h>
template <POSE>
virtual class WnoaMotionFactor : gtsam::NoiseModelFactor {
  WnoaMotionFactor(const gtsam::StateData& state_k,
                   const gtsam::StateData& state_kp1,
                   const gtsam::Vector& q_psd_diag);
};

typedef gtsam::WnoaMotionFactor<gtsam::AugmentedPoint<2>>
    WnoaMotionFactorAugmentedPoint2;
typedef gtsam::WnoaMotionFactor<gtsam::AugmentedPoint<3>>
    WnoaMotionFactorAugmentedPoint3;

// WNOA motion factor with QCQP conversion, for QcqpProblem and SDP relaxations.
#include <gtsam_unstable/nonlinear/WnoaQcqpMotionFactor.h>
template <POSE>
virtual class WnoaQcqpMotionFactor : gtsam::NoiseModelFactor {
  WnoaQcqpMotionFactor(const gtsam::StateData& state_k,
                       const gtsam::StateData& state_kp1,
                       const gtsam::Vector& q_psd_diag);
};

typedef gtsam::WnoaQcqpMotionFactor<gtsam::AugmentedPoint<2>>
    WnoaQcqpMotionFactorAugmentedPoint2;
typedef gtsam::WnoaQcqpMotionFactor<gtsam::AugmentedPoint<3>>
    WnoaQcqpMotionFactorAugmentedPoint3;

#include <gtsam/nonlinear/WnoaInterpFactor.h>
template <POSE>
virtual class WnoaInterpFactor : gtsam::NoiseModelFactor {
  WnoaInterpFactor(gtsam::NoiseModelFactor* inner_factor,
                   const gtsam::StateDataSet estimated_states,
                   const gtsam::StateDataSet interp_states,
                   const gtsam::Vector q_psd_diag,
                   const bool fixed_noise_model = false,
                   const bool precomp_interp_mats = true);
};

typedef gtsam::WnoaInterpFactor<gtsam::AugmentedPoint<2>>
    WnoaInterpFactorAugmentedPoint2;
typedef gtsam::WnoaInterpFactor<gtsam::AugmentedPoint<3>>
    WnoaInterpFactorAugmentedPoint3;

// Graph interpolation helpers for AugmentedPoint positions, mirroring the Point
// and Pose instantiations in gtsam/nonlinear/nonlinear_continuous_time.i. The
// AugmentedPoint2/3 aliases are declared in AugmentedPoint.h.
#include <gtsam/nonlinear/WnoaFactorGraph.h>
template <POSE = {gtsam::AugmentedPoint2, gtsam::AugmentedPoint3}>
gtsam::NonlinearFactorGraph interpolateFactorGraph(
    const gtsam::NonlinearFactorGraph& graph,
    const gtsam::StateDataSet& estimated_states,
    const gtsam::StateDataSet& interp_states, gtsam::Vector q_psd_diag,
    bool fixed_noise = false);

template <POSE = {gtsam::AugmentedPoint2, gtsam::AugmentedPoint3}>
gtsam::Values updateInterpValues(
    const gtsam::NonlinearFactorGraph& interp_graph,
    const gtsam::Values& values, const gtsam::StateDataSet& estim_states,
    const gtsam::StateDataSet& interp_states,
    const gtsam::Vector q_psd_diag);

//*************************************************************************
// slam
//*************************************************************************
#include <gtsam_unstable/slam/RelativeElevationFactor.h>
virtual class RelativeElevationFactor: gtsam::NoiseModelFactor {
  RelativeElevationFactor();
  RelativeElevationFactor(gtsam::Key poseKey, gtsam::Key pointKey, double measured,
      const gtsam::noiseModel::Base* model);

  double measured() const;
  //void print(string s) const;
};

#include <gtsam_unstable/slam/BiasedGPSFactor.h>
virtual class BiasedGPSFactor : gtsam::NoiseModelFactor {
  BiasedGPSFactor(gtsam::Key posekey, gtsam::Key biaskey, const gtsam::Point3& measured,
                  const gtsam::noiseModel::Base* model);
  const gtsam::Point3& measured() const;
};

#include <gtsam_unstable/slam/InvDepthFactorVariant1.h>
virtual class InvDepthFactorVariant1 : gtsam::NoiseModelFactor {
  InvDepthFactorVariant1(gtsam::Key poseKey, gtsam::Key landmarkKey, const gtsam::Point2& measured, const gtsam::Cal3_S2* K, const gtsam::noiseModel::Base* model);
};

#include <gtsam_unstable/slam/InvDepthFactorVariant2.h>
virtual class InvDepthFactorVariant2 : gtsam::NoiseModelFactor {
  InvDepthFactorVariant2(gtsam::Key poseKey, gtsam::Key landmarkKey, const gtsam::Point2& measured, const gtsam::Cal3_S2* K, const gtsam::Point3& referencePoint, const gtsam::noiseModel::Base* model);
};

#include <gtsam_unstable/slam/InvDepthFactorVariant3.h>
virtual class InvDepthFactorVariant3a : gtsam::NoiseModelFactor {
  InvDepthFactorVariant3a(gtsam::Key poseKey, gtsam::Key landmarkKey, const gtsam::Point2& measured, const gtsam::Cal3_S2* K, const gtsam::noiseModel::Base* model);
};
virtual class InvDepthFactorVariant3b : gtsam::NoiseModelFactor {
  InvDepthFactorVariant3b(gtsam::Key poseKey1, gtsam::Key poseKey2, gtsam::Key landmarkKey, const gtsam::Point2& measured, const gtsam::Cal3_S2* K, const gtsam::noiseModel::Base* model);
};

#include <gtsam_unstable/slam/GaussMarkov1stOrderFactor.h>
template <VALUE = {gtsam::Vector, gtsam::Point3}>
virtual class GaussMarkov1stOrderFactor : gtsam::NoiseModelFactor {
  GaussMarkov1stOrderFactor(gtsam::Key key1, gtsam::Key key2, double delta_t,
                            const gtsam::Vector& tau,
                            const gtsam::noiseModel::Gaussian* model);
};


// Tectonic SAM Factors

#include <gtsam_unstable/slam/TSAMFactors.h>
//typedef gtsam::NoiseModelFactorN<gtsam::Pose2, gtsam::Point2> NLPosePose;
virtual class DeltaFactor : gtsam::NoiseModelFactor {
  DeltaFactor(gtsam::Key i, gtsam::Key j, const gtsam::Point2& measured,
      const gtsam::noiseModel::Base* noiseModel);
  //void print(string s) const;
};

//typedef gtsam::NoiseModelFactorN<gtsam::Pose2, gtsam::Pose2, gtsam::Pose2,
//    gtsam::Point2> NLPosePosePosePoint;
virtual class DeltaFactorBase : gtsam::NoiseModelFactor {
  DeltaFactorBase(gtsam::Key b1, gtsam::Key i, gtsam::Key b2, gtsam::Key j,
      const gtsam::Point2& measured, const gtsam::noiseModel::Base* noiseModel);
  //void print(string s) const;
};

//typedef gtsam::NoiseModelFactorN<gtsam::Pose2, gtsam::Pose2, gtsam::Pose2,
//    gtsam::Pose2> NLPosePosePosePose;
virtual class OdometryFactorBase : gtsam::NoiseModelFactor {
  OdometryFactorBase(gtsam::Key b1, gtsam::Key i, gtsam::Key b2, gtsam::Key j,
      const gtsam::Pose2& measured, const gtsam::noiseModel::Base* noiseModel);
  //void print(string s) const;
};

#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam_unstable/slam/ProjectionFactorPPP.h>
#include <gtsam/geometry/Cal3Fisheye.h>
template<POSE, LANDMARK, CALIBRATION>
virtual class ProjectionFactorPPP : gtsam::NoiseModelFactor {
  ProjectionFactorPPP(const gtsam::Point2& measured, const gtsam::noiseModel::Base* noiseModel,
    gtsam::Key poseKey, gtsam::Key transformKey, gtsam::Key pointKey, const CALIBRATION* k);

  ProjectionFactorPPP(const gtsam::Point2& measured, const gtsam::noiseModel::Base* noiseModel,
      gtsam::Key poseKey, gtsam::Key transformKey, gtsam::Key pointKey, const CALIBRATION* k, bool throwCheirality, bool verboseCheirality);

  const gtsam::Point2& measured() const;
  const std::shared_ptr<CALIBRATION> calibration() const;
  bool verboseCheirality() const;
  bool throwCheirality() const;

  // enabling serialization functionality
  void serialize() const;
};
typedef gtsam::ProjectionFactorPPP<gtsam::Pose3, gtsam::Point3, gtsam::Cal3_S2> ProjectionFactorPPPCal3_S2;
typedef gtsam::ProjectionFactorPPP<gtsam::Pose3, gtsam::Point3, gtsam::Cal3DS2> ProjectionFactorPPPCal3DS2;
typedef gtsam::ProjectionFactorPPP<gtsam::Pose3, gtsam::Point3, gtsam::Cal3Fisheye> ProjectionFactorPPPCal3Fisheye;

#include <gtsam_unstable/slam/ProjectionFactorPPPC.h>
template<POSE, LANDMARK, CALIBRATION>
virtual class ProjectionFactorPPPC : gtsam::NoiseModelFactor {
  ProjectionFactorPPPC(const gtsam::Point2& measured, const gtsam::noiseModel::Base* noiseModel,
    gtsam::Key poseKey, gtsam::Key transformKey, gtsam::Key pointKey, gtsam::Key calibKey);

  ProjectionFactorPPPC(const gtsam::Point2& measured, const gtsam::noiseModel::Base* noiseModel,
      gtsam::Key poseKey, gtsam::Key transformKey, gtsam::Key pointKey, gtsam::Key calibKey, bool throwCheirality, bool verboseCheirality);

  const gtsam::Point2& measured() const;
  bool verboseCheirality() const;
  bool throwCheirality() const;

  // enabling serialization functionality
  void serialize() const;
};
typedef gtsam::ProjectionFactorPPPC<gtsam::Pose3, gtsam::Point3, gtsam::Cal3_S2> ProjectionFactorPPPCCal3_S2;
typedef gtsam::ProjectionFactorPPPC<gtsam::Pose3, gtsam::Point3, gtsam::Cal3DS2> ProjectionFactorPPPCCal3DS2;
typedef gtsam::ProjectionFactorPPPC<gtsam::Pose3, gtsam::Point3, gtsam::Cal3Fisheye> ProjectionFactorPPPCCal3Fisheye;

#include <gtsam_unstable/slam/SmartStereoProjectionFactor.h>
virtual class SmartStereoProjectionFactor : gtsam::NonlinearFactor {
  SmartStereoProjectionFactor(const gtsam::noiseModel::Base* sharedNoiseModel,
      const gtsam::SmartProjectionParams& params,
      const gtsam::Pose3& body_P_sensor);
  SmartStereoProjectionFactor(const gtsam::noiseModel::Base* sharedNoiseModel,
      const gtsam::SmartProjectionParams& params);
  SmartStereoProjectionFactor(const gtsam::noiseModel::Base* sharedNoiseModel);

  void print(string s = "") const;

  gtsam::TriangulationResult point() const;
  gtsam::TriangulationResult point(const gtsam::Values& values) const;

  bool isValid() const;
  bool isDegenerate() const;
  bool isPointBehindCamera() const;
  bool isOutlier() const;
  bool isFarPoint() const;

  gtsam::GaussianFactor* linearizeDamped(
      const gtsam::CameraSet<gtsam::StereoCamera>& cameras,
      const double _lambda = 0.0) const;
  gtsam::GaussianFactor* linearizeDamped(
      const gtsam::Values& values, const double _lambda = 0.0) const;
};

#include <gtsam_unstable/slam/SmartStereoProjectionPoseFactor.h>
virtual class SmartStereoProjectionPoseFactor : gtsam::SmartStereoProjectionFactor {
  SmartStereoProjectionPoseFactor(const gtsam::noiseModel::Base* sharedNoiseModel,
      const gtsam::SmartProjectionParams& params,
      const gtsam::Pose3& body_P_sensor);
  SmartStereoProjectionPoseFactor(const gtsam::noiseModel::Base* sharedNoiseModel,
      const gtsam::SmartProjectionParams& params);
  SmartStereoProjectionPoseFactor(const gtsam::noiseModel::Base* sharedNoiseModel);

  void add(const gtsam::StereoPoint2& measured, const gtsam::Key& poseKey,
      const std::shared_ptr<gtsam::Cal3_S2Stereo>& K);
  void add(const std::vector<gtsam::StereoPoint2>& measurements,
      const gtsam::KeyVector& poseKeys,
      const std::vector<std::shared_ptr<gtsam::Cal3_S2Stereo>>& Ks);
  void add(const std::vector<gtsam::StereoPoint2>& measurements,
      const gtsam::KeyVector& poseKeys,
      const std::shared_ptr<gtsam::Cal3_S2Stereo>& K);

  std::vector<std::shared_ptr<gtsam::Cal3_S2Stereo>> calibration() const;
};

#include <gtsam_unstable/slam/ProjectionFactorRollingShutter.h>
virtual class ProjectionFactorRollingShutter : gtsam::NoiseModelFactor {
  ProjectionFactorRollingShutter(const gtsam::Point2& measured, double alpha, const gtsam::noiseModel::Base* noiseModel,
      gtsam::Key poseKey_a, gtsam::Key poseKey_b, gtsam::Key pointKey, const gtsam::Cal3_S2* K);

  ProjectionFactorRollingShutter(const gtsam::Point2& measured, double alpha, const gtsam::noiseModel::Base* noiseModel,
    gtsam::Key poseKey_a, gtsam::Key poseKey_b, gtsam::Key pointKey, const gtsam::Cal3_S2* K, gtsam::Pose3& body_P_sensor);

  ProjectionFactorRollingShutter(const gtsam::Point2& measured, double alpha, const gtsam::noiseModel::Base* noiseModel,
        gtsam::Key poseKey_a, gtsam::Key poseKey_b, gtsam::Key pointKey, const gtsam::Cal3_S2* K, bool throwCheirality,
        bool verboseCheirality);

  ProjectionFactorRollingShutter(const gtsam::Point2& measured, double alpha, const gtsam::noiseModel::Base* noiseModel,
      gtsam::Key poseKey_a, gtsam::Key poseKey_b, gtsam::Key pointKey, const gtsam::Cal3_S2* K, bool throwCheirality,
      bool verboseCheirality, gtsam::Pose3& body_P_sensor);

  const gtsam::Point2& measured() const;
  double alpha() const;
  const std::shared_ptr<gtsam::Cal3_S2> calibration() const;
  bool verboseCheirality() const;
  bool throwCheirality() const;

  // enabling serialization functionality
  void serialize() const;
};

//*************************************************************************
// navigation (EqVIO)
//*************************************************************************
#include <gtsam_unstable/navigation/VioEqFState.h>
#include <gtsam_unstable/navigation/VioEqF.h>
namespace eqvio {

class IMUInput {
  IMUInput();
  double stamp;
  gtsam::Vector3 gyr;
  gtsam::Vector3 acc;
  gtsam::Vector3 gyrBiasVel;
  gtsam::Vector3 accBiasVel;
};

class State {
  State();
  gtsam::imuBias::ConstantBias bias;
  gtsam::Pose3 cameraOffset;
  size_t n() const;
  int dim() const;
  gtsam::Pose3 pose() const;
  gtsam::Vector3 velocity() const;
  gtsam::Vector3 gravityDir() const;
};

class VioEqFParams {
  VioEqFParams();
  double initialPointDepth;
  double initialPointVariance;
  double outlierThresholdAbs;
  double featureRetention;
  double biasOmegaProcessVariance;
  double biasAccelProcessVariance;
  double attitudeProcessVariance;
  double positionProcessVariance;
  double velocityProcessVariance;
  double cameraAttitudeProcessVariance;
  double cameraPositionProcessVariance;
  double pointProcessVariance;
  gtsam::Matrix inputNoise;
};

class VioEqF {
  VioEqF(const gtsam::eqvio::VioEqFParams& params);
  VioEqF(const gtsam::eqvio::State& xi_ref, const gtsam::Matrix& Sigma,
         const gtsam::KeyVector& landmarkKeys,
         const gtsam::eqvio::VioEqFParams& params);
  void initializeFromIMU(const gtsam::eqvio::IMUInput& imu);
  void predict(const gtsam::eqvio::IMUInput& imu, double dt);
  void update(const std::map<gtsam::Key, gtsam::Point2>& measurement,
              const std::shared_ptr<const gtsam::eqvio::CameraModel>& camera,
              const gtsam::Matrix& R);

  bool isInitialized() const;
  size_t landmarkCount() const;
  gtsam::Point3 position() const;
  gtsam::Vector3 velocity() const;
};

}  // namespace eqvio

//*************************************************************************
// navigation (Galilean EqF, GNSS with unknown delay)
//*************************************************************************
#include <gtsam_unstable/navigation/Gal3GnssEqF.h>
namespace galilean {

class IMUInput {
  IMUInput();
  IMUInput(const gtsam::Vector3& gyr_, const gtsam::Vector3& acc_,
           double stamp_ = -1.0);
  double stamp;
  gtsam::Vector3 gyr;
  gtsam::Vector3 acc;
  gtsam::Vector10 extended() const;
};

class GnssMeasurement {
  GnssMeasurement();
  GnssMeasurement(const gtsam::Point3& position_,
                  const gtsam::Matrix3& covariance_, double stamp_ = -1.0);
  double stamp;
  gtsam::Point3 position;
  gtsam::Matrix3 covariance;
};

gtsam::Vector10 EarthInput(const gtsam::Vector3& gravity,
                           const gtsam::Vector3& earthRate);

class UpsilonBuffer {
  UpsilonBuffer(double window = 0.6);
  void push(const gtsam::Vector10& wTilde, double dt);
  gtsam::Gal3 at(double delta) const;
  double span() const;
  bool empty() const;
  size_t size() const;
  double window() const;
};

class GalileanFilterParams {
  GalileanFilterParams();
  gtsam::Vector3 gravity;
  gtsam::Vector3 earthRate;
  gtsam::Point3 antennaLever;
  double bufferWindow;
  double initialDelay;
  double initialAttitudeSigma;
  double initialVelocitySigma;
  double initialPositionSigma;
  double initialDelaySigma;
  double initialGyroBiasSigma;
  double initialAccelBiasSigma;
  double initialVirtualBiasSigma;
  double gyroNoiseDensity;
  double accelNoiseDensity;
  double gyroBiasRandomWalk;
  double accelBiasRandomWalk;
  double virtualInputNoise;
  double virtualBiasRandomWalk;
  double attitudeProcessVariance;
  double velocityProcessVariance;
  double positionProcessVariance;
  double delayProcessVariance;
  bool resetStep;
  double gnssOutlierThreshold;
  int gnssGateWarmup;
  int gnssMaxConsecutiveRejections;
  gtsam::galilean::Matrix20 inputNoise() const;
  gtsam::galilean::Matrix20 stateProcessNoise() const;
  gtsam::galilean::Matrix20 initialCovariance() const;
};

class GalileanFilter {
  GalileanFilter(const gtsam::galilean::GalileanFilterParams& params);
  GalileanFilter(const gtsam::galilean::GalileanFilterParams& params,
                 const gtsam::Gal3& navState, double delay,
                 const gtsam::Vector10& bias,
                 const gtsam::galilean::Matrix20& P0);
  void initializeFromIMU(const gtsam::galilean::IMUInput& imu);
  void initialize(const gtsam::Gal3& navState, const gtsam::Vector10& bias);
  void predict(const gtsam::galilean::IMUInput& imu, double dt);
  bool update(const gtsam::galilean::GnssMeasurement& measurement);

  bool isInitialized() const;
  gtsam::Gal3 navState() const;
  gtsam::Gal3 delayedNavState() const;
  gtsam::Rot3 attitude() const;
  gtsam::Vector3 velocity() const;
  gtsam::Point3 position() const;
  double delay() const;
  double delaySigma() const;
  gtsam::Vector3 gyroBias() const;
  gtsam::Vector3 accelBias() const;
  double lastNis() const;
  int acceptedUpdates() const;
  int consecutiveRejections() const;
  const gtsam::galilean::Matrix20& errorCovariance() const;
  gtsam::Gal3 Gamma(double delta) const;
  gtsam::galilean::Matrix3x20 measurementMatrixC() const;
  const gtsam::galilean::UpsilonBuffer& buffer() const;
};

}  // namespace galilean

#include <gtsam_unstable/slam/LocalOrientedPlane3Factor.h>

virtual class LocalOrientedPlane3Factor : gtsam::NoiseModelFactor {
  LocalOrientedPlane3Factor(const gtsam::Vector4& z,
                            const gtsam::noiseModel::Base* noiseModel,
                            gtsam::Key poseKey,
                            gtsam::Key anchorPoseKey,
                            gtsam::Key landmarkKey);
  LocalOrientedPlane3Factor(const gtsam::OrientedPlane3& z,
                            const gtsam::noiseModel::Base* noiseModel,
                            gtsam::Key poseKey,
                            gtsam::Key anchorPoseKey,
                            gtsam::Key landmarkKey);
  void serialize() const;
};

//*************************************************************************
// tg_eqf (TG-EqF biased INS filter)
//*************************************************************************
#include <gtsam_unstable/navigation/TGGeometry.h>
#include <gtsam_unstable/navigation/TGEqF.h>
namespace tgeqf {

class State {
  State();
  gtsam::ExtendedPose3<2> T;
  gtsam::Vector9 b;
  static gtsam::tgeqf::State identity();
  gtsam::Matrix5 navigationMatrix() const;
  gtsam::tgeqf::State retract(
      const gtsam::tgeqf::State::TangentVector& delta) const;
  gtsam::tgeqf::State::TangentVector localCoordinates(
      const gtsam::tgeqf::State& other) const;
};

class TGElement {
  TGElement();
  gtsam::ExtendedPose3<2> first;
  gtsam::Vector9 second;
  static gtsam::tgeqf::TGElement Identity();
  gtsam::tgeqf::TGElement operator*(const gtsam::tgeqf::TGElement& Y) const;
  gtsam::tgeqf::TGElement inverse() const;
  static gtsam::tgeqf::TGElement Expmap(
      const gtsam::tgeqf::TGElement::TangentVector& xi,
      gtsam::tgeqf::TGElement::ChartJacobian H = nullptr);
  static gtsam::tgeqf::TGElement::TangentVector Logmap(
      const gtsam::tgeqf::TGElement& X,
      gtsam::tgeqf::TGElement::ChartJacobian H = nullptr);
  gtsam::tgeqf::TGElement retract(
      const gtsam::tgeqf::TGElement::TangentVector& xi,
      gtsam::tgeqf::TGElement::ChartJacobian H1 = nullptr,
      gtsam::tgeqf::TGElement::ChartJacobian H2 = nullptr) const;
  gtsam::tgeqf::TGElement::TangentVector localCoordinates(
      const gtsam::tgeqf::TGElement& other,
      gtsam::tgeqf::TGElement::ChartJacobian H1 = nullptr,
      gtsam::tgeqf::TGElement::ChartJacobian H2 = nullptr) const;
};

gtsam::tgeqf::State phi(const gtsam::tgeqf::TGElement& X,
                        const gtsam::tgeqf::State& xi);
gtsam::tgeqf::TGElement phiInverse(const gtsam::tgeqf::State& xi_ref,
                                   const gtsam::tgeqf::State& xi_est);

class Input {
  Input();
  gtsam::Vector3 w;
  gtsam::Vector3 a;
  gtsam::Vector3 v;
  gtsam::Vector3 tau_w;
  gtsam::Vector3 tau_a;
  gtsam::Vector3 tau_v;
  gtsam::Vector3 g_vec;
  gtsam::tgeqf::Input::Vector21 vector() const;
  static gtsam::tgeqf::Input fromVector(
      const gtsam::tgeqf::Input::Vector21& v);
};

class Lift {
  Lift(const gtsam::tgeqf::Input& u);

  gtsam::tgeqf::State::TangentVector operator()(
      const gtsam::tgeqf::State& xi) const;
};

class InputOrbit {
  InputOrbit(const gtsam::tgeqf::Input& u);
  
  gtsam::tgeqf::Input operator()(const gtsam::tgeqf::TGElement& X) const;
};

class PositionMeasurement {
  static gtsam::Vector3 predict(const gtsam::tgeqf::State& xi,
                                const gtsam::Vector3& pi);
  static gtsam::Vector3 predictAtOrigin(const gtsam::tgeqf::State& xi_ref,
                                        const gtsam::tgeqf::TGElement& g,
                                        const gtsam::Vector3& pi);
  static gtsam::tgeqf::PositionMeasurement::Jacobian jacobianC0(
      const gtsam::tgeqf::State& xi_ref, const gtsam::Vector3& pi);
  static gtsam::tgeqf::PositionMeasurement::Jacobian jacobianCstar(
      const gtsam::tgeqf::State& xi_ref, const gtsam::tgeqf::TGElement& g,
      const gtsam::Vector3& pi);
  static gtsam::Vector3 outputAction(const gtsam::tgeqf::TGElement& X,
                                     const gtsam::Vector3& y);
};

class DVLMeasurement {
  static gtsam::Vector3 predict(const gtsam::tgeqf::State& xi);
  static gtsam::tgeqf::DVLMeasurement::Jacobian jacobianC0(
      const gtsam::tgeqf::State& xi_ref);
  static gtsam::tgeqf::DVLMeasurement::Jacobian jacobianCstar(
      const gtsam::tgeqf::State& xi_ref, const gtsam::tgeqf::TGElement& g,
      const gtsam::Vector3& z_dvl);
  static gtsam::Vector3 outputAction(const gtsam::tgeqf::TGElement& X,
                                     const gtsam::Vector3& y);
  static gtsam::Vector3 inverseOutputAction(const gtsam::tgeqf::TGElement& X,
                                            const gtsam::Vector3& y);
};

class DepthMeasurement {
  static double predict(const gtsam::tgeqf::State& xi);
  static gtsam::tgeqf::DepthMeasurement::Jacobian jacobianC(
      const gtsam::tgeqf::State& xi_ref, const gtsam::tgeqf::TGElement& g);
};

class ImuNoise {
  ImuNoise();
  gtsam::Vector3 gyro;
  gtsam::Vector3 accel;
  gtsam::Vector3 gyro_rw;
  gtsam::Vector3 accel_rw;
};

class TGEqF {
  static gtsam::tgeqf::TGEqF::Covariance18 initialCovariance(
      const gtsam::tgeqf::State& xi_hat0,
      const gtsam::tgeqf::TGEqF::Covariance15& Sigma_navigation);

  TGEqF(const gtsam::tgeqf::State& xi_ref,
        const gtsam::tgeqf::TGEqF::Covariance18& Sigma0);
  TGEqF(const gtsam::tgeqf::State& xi_ref,
        const gtsam::tgeqf::TGEqF::Covariance18& Sigma0,
        const gtsam::tgeqf::TGElement& X0);

  void setResetStep(bool enable);

  gtsam::tgeqf::TGEqF::MatrixM resetMatrix(
      const gtsam::tgeqf::TGEqF::TangentVector& delta_xi,
      const gtsam::tgeqf::TGEqF::TangentVector& delta_x) const;

  void propagate(const gtsam::Vector3& w_meas, const gtsam::Vector3& a_meas,
                 const gtsam::Vector3& g_vec,
                 const gtsam::tgeqf::TGEqF::Covariance18& Qc, double dt);
  void propagate(const gtsam::Vector3& w_meas, const gtsam::Vector3& a_meas,
                 const gtsam::Vector3& g_vec, const gtsam::tgeqf::ImuNoise& noise,
                 double dt);
  gtsam::tgeqf::TGEqF::Covariance18 inputNoiseCov(
      const gtsam::tgeqf::ImuNoise& noise) const;

  void updateDvl(const gtsam::Vector3& z_dvl,
                 const gtsam::tgeqf::TGEqF::Covariance3& R_dvl);
  void updatePosition(const gtsam::Vector3& pi,
                      const gtsam::tgeqf::TGEqF::Covariance3& R_pos);
  void updateDepth(double z_depth,
                   const gtsam::tgeqf::TGEqF::Covariance1& R_depth,
                   double horizontal_variance);
  void updateDepthDirect(double z_depth,
                         const gtsam::tgeqf::TGEqF::Covariance1& R_depth);

  gtsam::tgeqf::State errorState(const gtsam::tgeqf::State& xi_true) const;
  gtsam::tgeqf::TGEqF::TangentVector errorStateVector(
      const gtsam::tgeqf::State& xi_true) const;

  gtsam::Rot3 attitude() const;
  gtsam::Vector3 velocity() const;
  gtsam::Vector3 position() const;
  gtsam::Vector3 biasGyro() const;
  gtsam::Vector3 biasAccel() const;
  gtsam::Vector3 biasVel() const;
  gtsam::ExtendedPose3<2> extendedPose() const;
  gtsam::Vector9 biases() const;

  // Inherited from gtsam::EquivariantFilter<State, TGSymmetry>.
  // state() and groupEstimate() return copies: State and TGElement have writable
  // fields, so a reference would let Python change the estimate without updating
  // its covariance.
  @pybind_lambda
  gtsam::tgeqf::State state() const;
  gtsam::tgeqf::TGEqF::CovarianceM covariance() const;
  const gtsam::tgeqf::TGEqF::CovarianceM& errorCovariance() const;
  @pybind_lambda
  gtsam::tgeqf::TGElement groupEstimate() const;
  gtsam::tgeqf::TGEqF::MatrixM actionDifferential() const;
};

}  // namespace tgeqf

//*************************************************************************
// mekf (multiplicative EKF biased INS baseline)
//*************************************************************************
#include <gtsam_unstable/navigation/MEKFGeometry.h>
#include <gtsam_unstable/navigation/MEKF.h>
namespace mekf {

class MEKFState {
  MEKFState();
  MEKFState(const gtsam::Rot3& R, const gtsam::Vector3& v,
            const gtsam::Vector3& p, const gtsam::Vector3& b_gyro,
            const gtsam::Vector3& b_accel);
  gtsam::Rot3 R;
  gtsam::Vector3 v;
  gtsam::Vector3 p;
  gtsam::Vector3 b_gyro;
  gtsam::Vector3 b_accel;
  static gtsam::mekf::MEKFState identity();
};

class ImuInput {
  ImuInput();
  gtsam::Vector3 omega;
  gtsam::Vector3 accel;
  gtsam::Vector3 g_vec;
};

gtsam::mekf::MEKFState propagateMean(const gtsam::mekf::MEKFState& X,
                                     const gtsam::mekf::ImuInput& u,
                                     double dt);
gtsam::mekf::MEKFState::Jacobian transitionJacobian(
    const gtsam::mekf::MEKFState& X, const gtsam::mekf::ImuInput& u,
    double dt);

class BodyVelocityOutput {
  static gtsam::Vector3 predict(const gtsam::mekf::MEKFState& X);
  static gtsam::mekf::BodyVelocityOutput::Jacobian jacobian(
      const gtsam::mekf::MEKFState& X);
};

class PositionOutput {
  static gtsam::Vector3 predict(const gtsam::mekf::MEKFState& X);
  static gtsam::mekf::PositionOutput::Jacobian jacobian();
};

class DepthOutput {
  static double predict(const gtsam::mekf::MEKFState& X);
  // Python receives this 1x15 row as a 1-D array. Restore the row before
  // passing it to MEKF.updateWithVector():
  //   H = mekf.DepthOutput.jacobian().reshape(1, -1)
  static gtsam::mekf::DepthOutput::Jacobian jacobian();
};

class ImuNoise {
  ImuNoise();
  gtsam::Vector3 gyro;
  gtsam::Vector3 accel;
  gtsam::Vector3 gyro_rw;
  gtsam::Vector3 accel_rw;
};

class MEKF {
  MEKF(const gtsam::mekf::MEKFState& X0,
       const gtsam::mekf::MEKF::Covariance& P0);

  static gtsam::mekf::MEKF::Covariance initialCovariance(
      const gtsam::mekf::MEKFState& X0,
      const gtsam::mekf::MEKF::Covariance& Sigma_navigation);

  void propagate(const gtsam::Vector3& omega, const gtsam::Vector3& accel,
                 const gtsam::Vector3& g_vec,
                 const gtsam::mekf::MEKF::Covariance& Qc, double dt);
  void propagate(const gtsam::Vector3& omega, const gtsam::Vector3& accel,
                 const gtsam::Vector3& g_vec,
                 const gtsam::mekf::ImuNoise& noise, double dt);

  void updatePosition(const gtsam::Vector3& pi,
                      const gtsam::mekf::MEKF::Covariance3& R_pos);
  void updateDvl(const gtsam::Vector3& z_dvl,
                 const gtsam::mekf::MEKF::Covariance3& R_dvl);
  void updateDepth(
      double z_depth, const gtsam::mekf::MEKF::Covariance1& R_depth,
      double horizontal_variance = gtsam::mekf::MEKF::kDefaultHorizontalVariance);
  void updateDepthDirect(double z_depth,
                         const gtsam::mekf::MEKF::Covariance1& R_depth);

  gtsam::mekf::MEKF::TangentVector errorStateVector(
      const gtsam::mekf::MEKFState& X_true) const;

  gtsam::Rot3 attitude() const;
  gtsam::Vector3 velocity() const;
  gtsam::Vector3 position() const;
  gtsam::Vector3 biasGyro() const;
  gtsam::Vector3 biasAccel() const;

  static gtsam::mekf::MEKF::Jacobian resetJacobian(
      const gtsam::mekf::MEKF::TangentVector& eta);

  // Inherited from gtsam::ManifoldEKF<MEKFState>.
  // state() returns a copy: MEKFState has writable fields, so a reference would
  // let Python change the estimate without updating its covariance.
  @pybind_lambda
  gtsam::mekf::MEKFState state() const;
  // In Python this is a read-only view that follows the filter. Use
  // covariance().copy() to save a history.
  const gtsam::mekf::MEKF::Covariance& covariance() const;
  size_t dimension() const;
  void predict(const gtsam::mekf::MEKFState& X_next,
               const gtsam::mekf::MEKF::Jacobian& F,
               const gtsam::mekf::MEKF::Covariance& Q);
  void updateWithVector(const gtsam::Vector& prediction, const gtsam::Matrix& H,
                        const gtsam::Vector& z, const gtsam::Matrix& R);
};

}  // namespace mekf

// Dynamics models and factors for the point-mass and unicycle examples.
#include <gtsam_unstable/planning/dynamics/models/PointMass.h>
class PointMass {
  PointMass(double dt);
  static gtsam::Vector dynamics(const gtsam::Vector& state, const gtsam::Vector& control);
  @pybind_lambda
  gtsam::Vector predict(const gtsam::Vector& state, const gtsam::Vector& control) const;
};
virtual class PointMassDynamicsFactor : gtsam::NoiseModelFactor {
  PointMassDynamicsFactor(gtsam::Key stateKey, gtsam::Key controlKey, gtsam::Key nextStateKey,
                          const gtsam::PointMass* dynamics, const gtsam::noiseModel::Base* noiseModel);
};
#include <gtsam_unstable/planning/dynamics/models/Unicycle.h>
class Unicycle {
  Unicycle(double dt);
  @pybind_lambda
  gtsam::Pose2 predict(const gtsam::Pose2& state, const gtsam::Vector2& control) const;
};
virtual class UnicycleDynamicsFactor : gtsam::NoiseModelFactor {
  UnicycleDynamicsFactor(gtsam::Key stateKey, gtsam::Key controlKey, gtsam::Key nextStateKey,
                         const gtsam::Unicycle* dynamics, const gtsam::noiseModel::Base* noiseModel);
};
#include <gtsam_unstable/planning/wrap/ModelBindings.h>
gtsam::VectorField pointMassVectorField();
gtsam::Pose2Transition unicycleTransition(const gtsam::Unicycle& model);

#include <gtsam_unstable/planning/GenerativePredictiveControl.h>

class GPCTrainingParams {
  GPCTrainingParams();
  size_t episodeLength;
  size_t gaussianSamples;
  size_t policySamples;
  double explorationStddev;
  double warmStart;
  size_t flowSteps;
  size_t gradientSteps;
  size_t batchSize;
  double learningRate;
  double cosineWeight;
  bool useAdamW;
};

class GenerativePredictiveControl {
  GenerativePredictiveControl(size_t observationDim, size_t controlDim,
      size_t horizon, size_t hiddenDim, size_t seed);
  gtsam::Matrix generate(const gtsam::Vector& observation,
      const gtsam::Matrix& previous, double warmStart, size_t flowSteps) const;
  gtsam::Matrix candidates(const gtsam::Vector& observation,
      const gtsam::Matrix& previous, size_t gaussianSamples, size_t policySamples,
      double explorationStddev, double warmStart, size_t flowSteps) const;
  double fit(const gtsam::Matrix& observations, const gtsam::Matrix& previousPlans,
      const gtsam::Matrix& targets, size_t gradientSteps, size_t batchSize,
      double learningRate, double cosineWeight);
  double fitAdamW(const gtsam::Matrix& observations, const gtsam::Matrix& previousPlans,
      const gtsam::Matrix& targets, size_t gradientSteps, size_t batchSize,
      double learningRate, double cosineWeight);
  static gtsam::Vector riskCosts(const gtsam::Matrix& domainCosts, double tailFraction);
  size_t controlDim() const;
};

#include <gtsam_unstable/planning/PolicyAugmentedProposal.h>
virtual class PolicyAugmentedProposal : gtsam::GaussianProposal {
};

virtual class GPCProposal : gtsam::PolicyAugmentedProposal {
  GPCProposal(gtsam::GenerativePredictiveControl* policy,
              const gtsam::Vector& observation, const gtsam::Matrix& covariance,
              size_t gaussianSamples, size_t policySamples, double warmStart,
              size_t flowSteps, size_t seed = 42);
};

#include <gtsam_unstable/planning/PolicyOptimizationMPC.h>

class PolicyOptimizationMPCParams {
  PolicyOptimizationMPCParams();
  size_t horizon;
  size_t samples;
  size_t policySamples;
  size_t elites;
  size_t iterations;
  size_t hiddenSize;
  size_t valueBins;
  size_t replayCapacity;
  size_t batchSize;
  size_t updateInterval;
  size_t reanalyzeInterval;
  size_t warmupSteps;
  size_t seed;
  double temperature;
  double minStddev;
  double maxStddev;
  double discount;
  double temporalDecay;
  double klWeight;
  double entropyWeight;
  double learningRate;
  double targetMix;
  double valueLimit;
  double actionLimit;
  bool learnedPrior;
  bool forwardPriorKL;
  bool useAdam;
};

class PolicyOptimizationPlan {
  PolicyOptimizationPlan();
  gtsam::Vector action;
  gtsam::Matrix mean;
  gtsam::Matrix stddev;
  size_t modelRollouts;
};

class PolicyOptimizationMPC {
  PolicyOptimizationMPC(size_t stateDim, size_t controlDim,
                        const gtsam::PolicyOptimizationMPCParams& params);
  gtsam::PolicyOptimizationPlan plan(const gtsam::Vector& state);
  gtsam::PolicyOptimizationPlan plan(const gtsam::Vector& state,
                                    const gtsam::NonlinearFactorGraph& taskCost);
  gtsam::PolicyOptimizationPlan planFrom(const gtsam::Vector& state,
                                        const gtsam::Matrix& nominal);
  gtsam::PolicyOptimizationPlan searchFrom(const gtsam::Vector& state,
      const gtsam::Matrix& nominal, const gtsam::GaussianNoiseSampler& sampler,
      size_t policySamples, const gtsam::EliteMPPI& update, size_t iterations);
  gtsam::PolicyOptimizationMPC* fork(size_t seed) const;
  gtsam::Vector predict(const gtsam::Vector& state, const gtsam::Vector& action) const;
  void observe(const gtsam::Vector& state, const gtsam::PolicyOptimizationPlan& plan,
               double reward, const gtsam::Vector& nextState, bool terminal);
  void train(size_t updates);
  void reset();
  size_t replaySize() const;
  gtsam::Vector policyMean(const gtsam::Vector& state) const;
  double bootstrapValue(const gtsam::Vector& state, const gtsam::Vector& action) const;
  double regularizedValue(const gtsam::Vector& state, const gtsam::Vector& action) const;
};

} //\namespace gtsam
