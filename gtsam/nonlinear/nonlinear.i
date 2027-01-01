//*************************************************************************
// nonlinear
//*************************************************************************

namespace gtsam {

#include <gtsam/geometry/Cal3Bundler.h>
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Cal3Fisheye.h>
#include <gtsam/geometry/Cal3Unified.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/CalibratedCamera.h>
#include <gtsam/geometry/EssentialMatrix.h>
#include <gtsam/geometry/FundamentalMatrix.h>
#include <gtsam/geometry/Gal3.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot2.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/SL4.h>
#include <gtsam/geometry/SO3.h>
#include <gtsam/geometry/SO4.h>
#include <gtsam/geometry/SOn.h>
#include <gtsam/geometry/Similarity2.h>
#include <gtsam/geometry/Similarity3.h>
#include <gtsam/geometry/SphericalCamera.h>
#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/nonlinear/GraphvizFormatting.h>
class GraphvizFormatting : gtsam::DotWriter {
  GraphvizFormatting();

  enum Axis { X, Y, Z, NEGX, NEGY, NEGZ };
  gtsam::GraphvizFormatting::Axis paperHorizontalAxis;
  gtsam::GraphvizFormatting::Axis paperVerticalAxis;

  double scale;
  bool mergeSimilarFactors;
};

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
virtual class NonlinearFactorGraph {
  NonlinearFactorGraph();
  NonlinearFactorGraph(const gtsam::NonlinearFactorGraph& graph);

  // FactorGraph
  void print(string s = "NonlinearFactorGraph: ",
             const gtsam::KeyFormatter& keyFormatter =
                 gtsam::DefaultKeyFormatter) const;
  bool equals(const gtsam::NonlinearFactorGraph& other, double tol) const;
  size_t size() const;
  bool empty() const;
  void remove(size_t i);
  void replace(size_t i, gtsam::NonlinearFactor* factors);
  void resize(size_t size);
  size_t nrFactors() const;
  const std::shared_ptr<gtsam::NonlinearFactor> at(size_t idx) const;
  void push_back(const gtsam::NonlinearFactorGraph& factors);
  void push_back(gtsam::NonlinearFactor* factor);
  void add(gtsam::NonlinearFactor* factor);
  bool exists(size_t idx) const;
  gtsam::KeySet keys() const;
  gtsam::KeyVector keyVector() const;

  template <T = {double,
                 gtsam::Vector,
                 gtsam::Point2,
                 gtsam::StereoPoint2,
                 gtsam::Point3,
                 gtsam::Gal3,
                 gtsam::Rot2,
                 gtsam::SO3,
                 gtsam::SO4,
                 gtsam::SL4,
                 gtsam::Rot3,
                 gtsam::Pose2,
                 gtsam::Pose3,
                 gtsam::Similarity2,
                 gtsam::Similarity3,
                 gtsam::Cal3_S2,
                 gtsam::Cal3f,
                 gtsam::Cal3Bundler,
                 gtsam::Cal3Fisheye,
                 gtsam::Cal3Unified,
                 gtsam::CalibratedCamera,
                 gtsam::EssentialMatrix,
                 gtsam::FundamentalMatrix,
                 gtsam::SimpleFundamentalMatrix,
                 gtsam::PinholeCamera<gtsam::Cal3_S2>,
                 gtsam::PinholeCamera<gtsam::Cal3f>,
                 gtsam::PinholeCamera<gtsam::Cal3Bundler>,
                 gtsam::PinholeCamera<gtsam::Cal3Fisheye>,
                 gtsam::PinholeCamera<gtsam::Cal3Unified>,
                 gtsam::PinholeCamera<gtsam::CalibratedCamera>,
                 gtsam::imuBias::ConstantBias}>
  void addPrior(gtsam::Key key, const T& prior,
                const gtsam::noiseModel::Base* noiseModel);

  // NonlinearFactorGraph
  void printErrors(const gtsam::Values& values,
                   const string& str = "NonlinearFactorGraph: ",
                   const gtsam::KeyFormatter& keyFormatter =
                       gtsam::DefaultKeyFormatter,
                   const gtsam::FactorErrorPredicate& printCondition =
                       gtsam::FactorErrorPredicate{
                           [](const gtsam::Factor*, double, size_t) {
                             return true;
                           }})
      const;
  double error(const gtsam::Values& values) const;
  double probPrime(const gtsam::Values& values) const;
  gtsam::Ordering orderingCOLAMD() const;
  // Ordering* orderingCOLAMDConstrained(const gtsam::Values& c, const
  // std::map<gtsam::Key,int>& constraints) const;
  gtsam::GaussianFactorGraph* linearize(
      const gtsam::Values& linearizationPoint) const;
  gtsam::NonlinearFactorGraph clone() const;

  string dot(
      const gtsam::Values& values,
      const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter,
      const gtsam::GraphvizFormatting& writer = gtsam::GraphvizFormatting())
      const;
  void saveGraph(
      const string& s, const gtsam::Values& values,
      const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter,
      const gtsam::GraphvizFormatting& writer =
          gtsam::GraphvizFormatting()) const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/nonlinear/ParameterTag.h>
class ParameterTag {
  ParameterTag(string name = "");
  ParameterTag(const gtsam::ParameterTag& other);
  const string& name() const;
  bool equals(const gtsam::ParameterTag& other) const;
  size_t hash() const;
  void print(string prefix = "ParameterTag: ") const;
};

#include <gtsam/nonlinear/NonlinearFactor.h>
virtual class NonlinearFactor : gtsam::Factor {
  // NonlinearFactor
  bool equals(const gtsam::NonlinearFactor& f, double tol) const;
  double error(const gtsam::Values& c) const;
  double error(const gtsam::HybridValues& c) const;
  size_t dim() const;
  bool active(const gtsam::Values& c) const;
  gtsam::GaussianFactor* linearize(const gtsam::Values& c) const;
  gtsam::NonlinearFactor* clone() const;
};

#include <gtsam/nonlinear/NonlinearFactor.h>
virtual class NoiseModelFactor : gtsam::NonlinearFactor {
  const std::shared_ptr<gtsam::noiseModel::Base>& noiseModel() const;
  gtsam::NoiseModelFactor* cloneWithNewNoiseModel(
      gtsam::noiseModel::Base* newNoise) const;
  gtsam::Vector unwhitenedError(
      const gtsam::Values& x,
      gtsam::OptionalMatrixVecType H = nullptr) const;
  gtsam::Vector whitenedError(const gtsam::Values& c) const;
  std::optional<gtsam::Vector> parameterVjp(
      const gtsam::Values& values, const gtsam::ParameterTag& parameter,
      const gtsam::Vector& factorResidualCotangent) const;
};

#include <gtsam/nonlinear/Marginals.h>
class Marginals {
  Marginals(const gtsam::NonlinearFactorGraph& graph,
            const gtsam::Values& solution);
  Marginals(const gtsam::GaussianFactorGraph& gfgraph,
            const gtsam::Values& solution);
  Marginals(const gtsam::GaussianFactorGraph& gfgraph,
            const gtsam::VectorValues& solutionvec);

  void print(string s = "Marginals: ", const gtsam::KeyFormatter& keyFormatter =
                                           gtsam::DefaultKeyFormatter) const;
  gtsam::Matrix marginalCovariance(gtsam::Key variable) const;
  std::vector<gtsam::Matrix> marginalCovariances(
      const gtsam::KeyVector& variables) const;
  gtsam::Matrix marginalInformation(gtsam::Key variable) const;
  gtsam::JointMarginal jointMarginalCovariance(
      const gtsam::KeyVector& variables) const;
  gtsam::JointMarginal jointMarginalInformation(
      const gtsam::KeyVector& variables) const;
  void deleteCachedShortcuts();
};

#include <gtsam/nonlinear/Gradients.h>
class Gradients {
  enum Factorization { CHOLESKY, QR };

  Gradients(const gtsam::NonlinearFactorGraph& graph,
            const gtsam::Values& solution,
            gtsam::Gradients::Factorization factorization =
                gtsam::Gradients::Factorization::CHOLESKY);
  Gradients(const gtsam::NonlinearFactorGraph& graph,
            const gtsam::Values& solution, const gtsam::Ordering& ordering,
            gtsam::Gradients::Factorization factorization =
                gtsam::Gradients::Factorization::CHOLESKY);
  Gradients(const gtsam::GaussianFactorGraph& graph,
            gtsam::Gradients::Factorization factorization =
                gtsam::Gradients::Factorization::CHOLESKY);
  Gradients(const gtsam::GaussianFactorGraph& graph,
            const gtsam::Ordering& ordering,
            gtsam::Gradients::Factorization factorization =
                gtsam::Gradients::Factorization::CHOLESKY);
  Gradients(const gtsam::GaussianFactorGraph& linearizedGraph,
            const gtsam::GaussianBayesTree& bayesTree);

  gtsam::VectorValues adjoint(const gtsam::VectorValues& stateCotangents) const;
  std::optional<gtsam::Vector> parameterGradient(
      const gtsam::VectorValues& stateCotangents,
      const gtsam::ParameterTag& parameter) const;
  std::optional<gtsam::Vector> noiseGradient(
      const gtsam::VectorValues& stateCotangents,
      const gtsam::noiseModel::Base* model) const;
  gtsam::VectorValues pushforward(const gtsam::Errors& factorResidualDirection) const;
  gtsam::Errors pullback(const gtsam::VectorValues& stateCotangents) const;
  void print(string prefix = "Gradients: ") const;
};

#include <gtsam/nonlinear/BatchedGradients.h>

class BatchGradientContributions {
  std::vector<std::optional<gtsam::Vector>> parameters;
  std::vector<std::optional<gtsam::Vector>> noise;
};

class BatchedGradients {
  BatchedGradients(const std::vector<gtsam::NonlinearFactorGraph>& graphs,
                   const std::vector<gtsam::Values>& solutions,
                   gtsam::Gradients::Factorization factorization =
                       gtsam::Gradients::Factorization::CHOLESKY);
  std::vector<gtsam::VectorValues> adjoint(const std::vector<gtsam::VectorValues>& seeds) const;
  std::vector<gtsam::Errors> pullback(const std::vector<gtsam::VectorValues>& seeds) const;
  std::vector<gtsam::VectorValues> pushforward(const std::vector<gtsam::Errors>& directions) const;
  std::vector<std::optional<gtsam::Vector>> parameterGradient(
      const std::vector<gtsam::VectorValues>& seeds, const gtsam::ParameterTag& parameter) const;
  std::vector<std::optional<gtsam::Vector>> noiseGradient(
      const std::vector<gtsam::VectorValues>& seeds, const gtsam::SharedNoiseModel& model) const;
  std::vector<gtsam::BatchGradientContributions> backward(
      const std::vector<gtsam::VectorValues>& seeds,
      const std::vector<gtsam::ParameterTag>& parameterTags,
      const std::vector<gtsam::SharedNoiseModel>& noiseModels) const;
};

#include <gtsam/nonlinear/LinearContainerFactor.h>
virtual class LinearContainerFactor : gtsam::NonlinearFactor {
  LinearContainerFactor(
      const std::shared_ptr<gtsam::GaussianFactor>& factor,
      const gtsam::Values& linearizationPoint = gtsam::Values());

  const std::shared_ptr<gtsam::GaussianFactor>& factor() const;
  //  const std::optional<Values>& linearizationPoint() const;

  bool isJacobian() const;
  gtsam::JacobianFactor* toJacobian() const;
  gtsam::HessianFactor* toHessian() const;

  static gtsam::NonlinearFactorGraph ConvertLinearGraph(
      const gtsam::GaussianFactorGraph& linear_graph,
      const gtsam::Values& linearizationPoint = gtsam::Values());

  // enabling serialization functionality
  void serializable() const;
};  // \class LinearContainerFactor

//*************************************************************************
// Nonlinear optimizers
//*************************************************************************
#include <gtsam/nonlinear/NonlinearOptimizerParams.h>
virtual class NonlinearOptimizerParams {
  enum Verbosity { SILENT, TERMINATION, ERROR, VALUES, DELTA, LINEAR };
  enum LinearSolverType {
    MULTIFRONTAL_SOLVER,
    MULTIFRONTAL_CHOLESKY,
    MULTIFRONTAL_QR,
    SEQUENTIAL_CHOLESKY,
    SEQUENTIAL_QR,
    Iterative,
    CHOLMOD
  };

  NonlinearOptimizerParams();
  void print(string str = "") const;

  size_t getMaxIterations() const;
  double getRelativeErrorTol() const;
  double getAbsoluteErrorTol() const;
  double getErrorTol() const;
  string getVerbosity() const;

  void setMaxIterations(int value);
  void setRelativeErrorTol(double value);
  void setAbsoluteErrorTol(double value);
  void setErrorTol(double value);
  void setVerbosity(const string& src);

  string getLinearSolverType() const;
  void setLinearSolverType(const string& solver);
  gtsam::NonlinearOptimizerParams::LinearSolverType getLinearSolver() const;
  void setLinearSolver(
      gtsam::NonlinearOptimizerParams::LinearSolverType solver);

  void setIterativeParams(gtsam::IterativeOptimizationParameters* params);
  void setOrdering(const gtsam::Ordering& ordering);
  string getOrderingType() const;
  void setOrderingType(const string& ordering);

  bool isMultifrontal() const;
  bool isSequential() const;
  bool isCholmod() const;
  bool isIterative() const;

  // Imperative multifrontal settings, also used by Gaussian/nonlinear ALM.
  gtsam::MultifrontalParameters multifrontalParams;

  // This only applies to python since matlab does not have lambda machinery.
  gtsam::NonlinearOptimizerParams::IterationHook iterationHook;
};

bool checkConvergence(
    double relativeErrorThreshold, double absoluteErrorThreshold,
    double errorThreshold, double currentError, double newError,
    gtsam::NonlinearOptimizerParams::Verbosity verbosity =
        gtsam::NonlinearOptimizerParams::SILENT);
bool checkConvergence(const gtsam::NonlinearOptimizerParams& params,
                      double currentError, double newError);

#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
virtual class GaussNewtonParams : gtsam::NonlinearOptimizerParams {
  GaussNewtonParams();
};

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
virtual class LevenbergMarquardtParams : gtsam::NonlinearOptimizerParams {
  LevenbergMarquardtParams();

  bool getDiagonalDamping() const;
  double getlambdaFactor() const;
  double getlambdaInitial() const;
  double getlambdaLowerBound() const;
  double getlambdaUpperBound() const;
  bool getUseFixedLambdaFactor();
  string getLogFile() const;
  string getVerbosityLM() const;

  void setDiagonalDamping(bool flag);
  void setlambdaFactor(double value);
  void setlambdaInitial(double value);
  void setlambdaLowerBound(double value);
  void setlambdaUpperBound(double value);
  void setUseFixedLambdaFactor(bool flag);
  void setLogFile(const string& s);
  void setVerbosityLM(const string& s);

  static gtsam::LevenbergMarquardtParams LegacyDefaults();
  static gtsam::LevenbergMarquardtParams CeresDefaults();

  static gtsam::LevenbergMarquardtParams EnsureHasOrdering(
      gtsam::LevenbergMarquardtParams params,
      const gtsam::NonlinearFactorGraph& graph);
  static gtsam::LevenbergMarquardtParams ReplaceOrdering(
      gtsam::LevenbergMarquardtParams params, const gtsam::Ordering& ordering);
};

#include <gtsam/nonlinear/DoglegOptimizer.h>
virtual class DoglegParams : gtsam::NonlinearOptimizerParams {
  DoglegParams();

  double getDeltaInitial() const;
  string getVerbosityDL() const;

  void setDeltaInitial(double deltaInitial);
  void setVerbosityDL(const string& verbosityDL);
};

#include <gtsam/nonlinear/GncParams.h>
enum GncLossType {
  GM /*Geman McClure*/,
  TLS /*Truncated least squares*/
};

enum GncScheduler { Linear, SuperLinear };

template <PARAMS>
virtual class GncParams {
  GncParams(const PARAMS& baseOptimizerParams);
  GncParams();
  PARAMS baseOptimizerParams;
  gtsam::GncLossType lossType;
  size_t maxIterations;
  double lambdaStep;
  double relativeCostTol;
  double weightsTol;
  double lambdaMax;
  gtsam::This::Verbosity verbosity;
  gtsam::This::IndexVector knownInliers;
  gtsam::This::IndexVector knownOutliers;
  bool allowNonNoiseModelFactors;
  gtsam::GncScheduler scheduler;

  void setLossType(const gtsam::GncLossType type);
  void setMaxIterations(const size_t maxIter);
  void setLambdaStep(const double step);
  void setRelativeCostTol(double value);
  void setWeightsTol(double value);
  void setVerbosityGNC(const gtsam::This::Verbosity value);
  void setKnownInliers(const gtsam::This::IndexVector& knownIn);
  void setKnownOutliers(const gtsam::This::IndexVector& knownOut);
  void setAllowNonNoiseModelFactors(bool allow);
  void setScheduler(const gtsam::GncScheduler scheduler);
  void print(const string& str = "GncParams: ") const;

  enum Verbosity { SILENT, SUMMARY, LAMBDA, WEIGHTS, VALUES };
};

typedef gtsam::GncParams<gtsam::GaussNewtonParams> GncGaussNewtonParams;
typedef gtsam::GncParams<gtsam::LevenbergMarquardtParams> GncLMParams;

#include <gtsam/nonlinear/NonlinearOptimizer.h>
virtual class NonlinearOptimizer {
  const gtsam::Values& optimize();
  const gtsam::Values& optimizeSafely();
  double error() const;
  size_t iterations() const;
  const gtsam::Values& values() const;
  const gtsam::NonlinearFactorGraph& graph() const;
  gtsam::GaussianFactorGraph* iterate();
};

#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
virtual class GaussNewtonOptimizer : gtsam::NonlinearOptimizer {
  GaussNewtonOptimizer(const gtsam::NonlinearFactorGraph& graph,
                       const gtsam::Values& initialValues);
  GaussNewtonOptimizer(const gtsam::NonlinearFactorGraph& graph,
                       const gtsam::Values& initialValues,
                       const gtsam::GaussNewtonParams& params);
};

#include <gtsam/nonlinear/DoglegOptimizer.h>
virtual class DoglegOptimizer : gtsam::NonlinearOptimizer {
  DoglegOptimizer(const gtsam::NonlinearFactorGraph& graph,
                  const gtsam::Values& initialValues);
  DoglegOptimizer(const gtsam::NonlinearFactorGraph& graph,
                  const gtsam::Values& initialValues,
                  const gtsam::DoglegParams& params);
  double getDelta() const;
};

// TODO(dellaert): This will only work when GTSAM_USE_BOOST_FEATURES is true.
#include <gtsam/nonlinear/GncOptimizer.h>
template <PARAMS>
virtual class GncOptimizer {
  GncOptimizer(const gtsam::NonlinearFactorGraph& graph,
               const gtsam::Values& initialValues, const PARAMS& params);
  void setInlierCostThresholds(const double inth);
  const gtsam::Vector& getInlierCostThresholds() const;
  void setInlierCostThresholdsAtProbability(const double alpha);
  void setWeights(const gtsam::Vector w);
  const gtsam::Vector& getWeights() const;
  gtsam::Values optimize();
};

typedef gtsam::GncOptimizer<gtsam::GncParams<gtsam::GaussNewtonParams>>
    GncGaussNewtonOptimizer;
typedef gtsam::GncOptimizer<gtsam::GncParams<gtsam::LevenbergMarquardtParams>>
    GncLMOptimizer;

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
virtual class LevenbergMarquardtOptimizer : gtsam::NonlinearOptimizer {
  LevenbergMarquardtOptimizer(const gtsam::NonlinearFactorGraph& graph,
                              const gtsam::Values& initialValues,
                              const gtsam::LevenbergMarquardtParams& params =
                                  gtsam::LevenbergMarquardtParams());
  LevenbergMarquardtOptimizer(const gtsam::NonlinearFactorGraph& graph,
                              const gtsam::Values& initialValues,
                              const gtsam::Ordering& ordering,
                              const gtsam::LevenbergMarquardtParams& params =
                                  gtsam::LevenbergMarquardtParams());

  double lambda() const;
  void print(string str = "") const;
};

#include <gtsam/nonlinear/ISAM2.h>
class ISAM2GaussNewtonParams {
  ISAM2GaussNewtonParams(double _wildfireThreshold = 0.001);

  void print(string str = "") const;

  /** Getters and Setters for all properties */
  double getWildfireThreshold() const;
  void setWildfireThreshold(double wildfireThreshold);
};

class ISAM2DoglegParams {
  ISAM2DoglegParams();

  void print(string str = "") const;

  /** Getters and Setters for all properties */
  double getWildfireThreshold() const;
  void setWildfireThreshold(double wildfireThreshold);
  double getInitialDelta() const;
  void setInitialDelta(double initialDelta);
  string getAdaptationMode() const;
  void setAdaptationMode(const string& adaptationMode);
  bool isVerbose() const;
  void setVerbose(bool verbose);
};

class ISAM2DoglegLineSearchParams {
  ISAM2DoglegLineSearchParams();

  void print(const std::string str = "") const;

  /** Getters and Setters for all properties */
  double getMinDelta() const;
  double getMaxDelta() const;
  double getStepSize() const;
  double getSufficientDecreaseCoeff() const;
  bool isVerbose() const;
  double getWildfireThreshold() const;
  void setMinDelta(double min_delta);
  void setMaxDelta(double max_delta);
  void setStepSize(double step_size);
  void setSufficientDecreaseCoeff(double sufficient_decrease_coeff);
  void setVerbose(bool verbose);
  void setWildfireThreshold(double wildfire_threshold);
};

class ISAM2ThresholdMapValue {
  ISAM2ThresholdMapValue(char c, gtsam::Vector thresholds);
  ISAM2ThresholdMapValue(const gtsam::ISAM2ThresholdMapValue& other);
};

class ISAM2ThresholdMap {
  ISAM2ThresholdMap();
  ISAM2ThresholdMap(const gtsam::ISAM2ThresholdMap& other);

  // Note: no print function

  // common STL methods
  size_t size() const;
  bool empty() const;
  void clear();

  // structure specific methods
  @pybind_lambda
  void insert(const gtsam::ISAM2ThresholdMapValue& value);
};

class ISAM2Params {
  ISAM2Params();

  void print(string str = "") const;

  /** Getters and Setters for all properties */
  void setOptimizationParams(
      const gtsam::ISAM2Params::OptimizationParams& optimizationParams);
  void setRelinearizeThreshold(
      const gtsam::ISAM2Params::RelinearizationThreshold&
          relinearizeThreshold);
  string getFactorization() const;
  void setFactorization(const string& factorization);

  int relinearizeSkip;
  bool enableRelinearization;
  bool evaluateNonlinearError;
  bool cacheLinearizedFactors;
  bool enableDetailedResults;
  bool enablePartialRelinearizationCheck;
  bool findUnusedFactorSlots;
  bool enableAdaptiveReorder;
  double adaptiveReorderThreshold;

  enum Factorization { CHOLESKY, QR };
  gtsam::ISAM2Params::Factorization factorization;
};

class ISAM2Clique {
  // Constructors
  ISAM2Clique();

  // Standard Interface
  const gtsam::Vector& gradientContribution() const;
  void print(string s = "",
             gtsam::KeyFormatter keyFormatter = gtsam::DefaultKeyFormatter);
};

class ISAM2Result {
  ISAM2Result();

  void print(string str = "") const;

  /** Getters and Setters for all properties */
  size_t getVariablesRelinearized() const;
  size_t getVariablesReeliminated() const;
  gtsam::FactorIndices getNewFactorsIndices() const;
  size_t getCliques() const;
  size_t getTreeNnz() const;
  bool getBatchReorderTriggered() const;
  double getErrorBefore() const;
  double getErrorAfter() const;
  size_t getFactorsRecalculated() const;
  const gtsam::KeySet& getUnusedKeys() const;
  const gtsam::KeyVector& getObservedKeys() const;
  const gtsam::KeySet& getKeysWithRemovedFactors() const;
  const gtsam::KeySet& getMarkedKeys() const;
};

class ISAM2UpdateParams {
  ISAM2UpdateParams();

  gtsam::FactorIndices removeFactorIndices;
  std::optional<gtsam::KeyGroupMap> constrainedKeys;
  std::optional<gtsam::KeyList> noRelinKeys;
  std::optional<gtsam::KeyList> extraReelimKeys;
  bool force_relinearize;
  bool forceFullSolve;
};

class ISAM2 {
  ISAM2();
  ISAM2(const gtsam::ISAM2Params& params);
  ISAM2(const gtsam::ISAM2& other);

  bool equals(const gtsam::ISAM2& other, double tol) const;
  void print(string s = "", const gtsam::KeyFormatter& keyFormatter =
                                gtsam::DefaultKeyFormatter) const;
  size_t size() const;
  bool empty() const;
  size_t numCachedSeparatorMarginals() const;
  void printStats() const;
  void saveGraph(
      const string& filename,
      const gtsam::KeyFormatter& keyFormatter = gtsam::DefaultKeyFormatter)
      const;
  std::shared_ptr<gtsam::GaussianConditional> marginalFactor(
      gtsam::Key j,
      const gtsam::GaussianFactorGraph::Eliminate& function =
          gtsam::GaussianFactorGraph::Eliminate(
              gtsam::GaussianFactorGraph::EliminationTraitsType::DefaultEliminate))
      const;
  std::shared_ptr<gtsam::GaussianFactorGraph> joint(
      gtsam::Key j1, gtsam::Key j2,
      const gtsam::GaussianFactorGraph::Eliminate& function =
          gtsam::GaussianFactorGraph::Eliminate(
              gtsam::GaussianFactorGraph::EliminationTraitsType::DefaultEliminate))
      const;
  std::shared_ptr<gtsam::GaussianFactorGraph> joint(
      const gtsam::KeyVector& keys,
      const gtsam::GaussianFactorGraph::Eliminate& function =
          gtsam::GaussianFactorGraph::Eliminate(
              gtsam::GaussianFactorGraph::EliminationTraitsType::DefaultEliminate))
      const;
  std::shared_ptr<gtsam::GaussianBayesNet> jointBayesNet(
      gtsam::Key j1, gtsam::Key j2,
      const gtsam::GaussianFactorGraph::Eliminate& function =
          gtsam::GaussianFactorGraph::Eliminate(
              gtsam::GaussianFactorGraph::EliminationTraitsType::DefaultEliminate))
      const;
  std::shared_ptr<gtsam::GaussianBayesNet> jointBayesNet(
      const gtsam::KeyVector& keys,
      const gtsam::GaussianFactorGraph::Eliminate& function =
          gtsam::GaussianFactorGraph::Eliminate(
              gtsam::GaussianFactorGraph::EliminationTraitsType::DefaultEliminate))
      const;
  void deleteCachedShortcuts();

  gtsam::ISAM2Result update(
      const gtsam::NonlinearFactorGraph& newFactors =
          gtsam::NonlinearFactorGraph(),
      const gtsam::Values& newTheta = gtsam::Values(),
      const gtsam::FactorIndices& removeFactorIndices =
          gtsam::FactorIndices(),
      const std::optional<gtsam::KeyGroupMap>& constrainedKeys = std::nullopt,
      const std::optional<gtsam::KeyList>& noRelinKeys = std::nullopt,
      const std::optional<gtsam::KeyList>& extraReelimKeys = std::nullopt,
      bool force_relinearize = false);

  gtsam::ISAM2Result update(const gtsam::NonlinearFactorGraph& newFactors,
                            const gtsam::Values& newTheta,
                            const gtsam::ISAM2UpdateParams& updateParams);

  double error(const gtsam::VectorValues& x) const;

  const gtsam::Values& getLinearizationPoint() const;
  bool valueExists(gtsam::Key key) const;
  gtsam::Values calculateEstimate() const;
  gtsam::Values calculateEstimate(const gtsam::KeyVector& keys) const;
  template <VALUE = {double,
                     gtsam::Point2,
                     gtsam::Rot2,
                     gtsam::Pose2,
                     gtsam::Point3,
                     gtsam::Gal3,
                     gtsam::Rot3,
                     gtsam::Pose3,
                     gtsam::NavState,
                     gtsam::SL4,
                     gtsam::Similarity2,
                     gtsam::Similarity3,
                     gtsam::Cal3_S2,
                     gtsam::Cal3DS2,
                     gtsam::Cal3f,
                     gtsam::Cal3Bundler,
                     gtsam::imuBias::ConstantBias,
                     gtsam::EssentialMatrix,
                     gtsam::FundamentalMatrix,
                     gtsam::SimpleFundamentalMatrix,
                     gtsam::PinholeCamera<gtsam::Cal3_S2>,
                     gtsam::PinholeCamera<gtsam::Cal3Bundler>,
                     gtsam::PinholeCamera<gtsam::Cal3Fisheye>,
                     gtsam::PinholeCamera<gtsam::Cal3Unified>,
                     gtsam::Vector,
                     gtsam::Matrix}>
  VALUE calculateEstimate(gtsam::Key key) const;
  gtsam::Matrix marginalInformation(gtsam::Key key) const;
  gtsam::Matrix marginalCovariance(gtsam::Key key) const;
  std::vector<gtsam::Matrix> marginalCovariances(
      const gtsam::KeyVector& queryKeys) const;
  gtsam::JointMarginal jointMarginalCovariance(
      const gtsam::KeyVector& queryKeys) const;
  gtsam::JointMarginal jointMarginalInformation(
      const gtsam::KeyVector& queryKeys) const;
  gtsam::Values calculateBestEstimate() const;
  const gtsam::VectorValues& getDelta() const;
  double error(const gtsam::VectorValues& x) const;
  const gtsam::NonlinearFactorGraph& getFactorsUnsafe() const;
  const gtsam::VariableIndex& getVariableIndex() const;
  const gtsam::KeySet& getFixedVariables() const;
  const gtsam::ISAM2Params& params() const;
  size_t treeNnz() const;

  gtsam::VectorValues gradientAtZero() const;
  std::pair<gtsam::KeySet, bool> predictUpdateInfo(
      const gtsam::NonlinearFactorGraph& newFactors,
      const gtsam::Values& newTheta,
      const gtsam::ISAM2UpdateParams& updateParams) const;

  string dot(const gtsam::KeyFormatter& keyFormatter =
                 gtsam::DefaultKeyFormatter) const;
  void marginalizeLeaves(const gtsam::FastList<gtsam::Key>& leafKeys);
  std::pair<gtsam::FactorIndices, gtsam::FactorIndices>
  marginalizeLeavesWithIndices(const gtsam::FastList<gtsam::Key>& leafKeys);
};

#include <gtsam/nonlinear/NonlinearISAM.h>
class NonlinearISAM {
  NonlinearISAM();
  NonlinearISAM(int reorderInterval);
  void print(string s = "", const gtsam::KeyFormatter& keyFormatter =
                                gtsam::DefaultKeyFormatter) const;
  void printStats() const;
  void saveGraph(
      const string& s,
      const gtsam::KeyFormatter& keyFormatter =
          gtsam::DefaultKeyFormatter) const;
  gtsam::Values estimate() const;
  gtsam::Matrix marginalCovariance(gtsam::Key key) const;
  int reorderInterval() const;
  int reorderCounter() const;
  void update(const gtsam::NonlinearFactorGraph& newFactors,
              const gtsam::Values& initialValues);
  void reorder_relinearize();

  // These might be expensive as instead of a reference the wrapper will make a
  // copy
  const gtsam::GaussianISAM& bayesTree() const;
  const gtsam::Values& getLinearizationPoint() const;
  const gtsam::NonlinearFactorGraph& getFactorsUnsafe() const;
};
}  // namespace gtsam
