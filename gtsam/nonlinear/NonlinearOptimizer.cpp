/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file NonlinearOptimizer.cpp
 * @brief Convergence functions not dependent on graph types
 * @author Frank Dellaert
 * @date Jul 17, 2010
 */

#include <gtsam/nonlinear/NonlinearOptimizer.h>
#include <gtsam/nonlinear/NonlinearMultifrontalSolver.h>
#include <gtsam/nonlinear/internal/NonlinearOptimizerState.h>
#include <gtsam/nonlinear/LevenbergMarquardtParams.h>
#include <gtsam/linear/GaussianEliminationTree.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/linear/SubgraphSolver.h>
#include <gtsam/linear/PCGSolver.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/GaussianBayesTree.h>
#include <gtsam/linear/internal/CholmodSolver.h>
#include <gtsam/linear/internal/PivotCheck.h>
#include <gtsam/symbolic/IndexedJunctionTree.h>


#include <stdexcept>
#include <iostream>
#include <iomanip>
#include <vector>

using namespace std;

namespace gtsam {

/// Cache only the symbolic inputs; numerical factors are read at each solve.
struct NonlinearOptimizer::IndexedJunctionTreeCache {
  Ordering ordering;
  std::vector<KeyVector> factorKeys;
  IndexedJunctionTree tree;

  /// Snapshot the factor slots and ordering used to build the tree.
  IndexedJunctionTreeCache(const GaussianFactorGraph& graph,
                           const Ordering& ordering)
      : ordering(ordering), tree(graph.buildIndexedJunctionTree(ordering)) {
    factorKeys.reserve(graph.size());
    for (const auto& factor : graph) {
      factorKeys.push_back(factor ? factor->keys() : KeyVector{});
    }
  }

  /// Compare exact symbolic inputs without allocating or checking numeric data.
  bool matches(const GaussianFactorGraph& graph,
               const Ordering& requestedOrdering) const {
    if (ordering != requestedOrdering || factorKeys.size() != graph.size()) {
      return false;
    }
    for (size_t i = 0; i < graph.size(); ++i) {
      if (graph[i]) {
        if (factorKeys[i] != graph[i]->keys()) return false;
      } else if (!factorKeys[i].empty()) {
        return false;
      }
    }
    return true;
  }
};

/* ************************************************************************* */
// NOTE(frank): unique_ptr by-value takes ownership, as discussed in
// http://stackoverflow.com/questions/8114276/
NonlinearOptimizer::NonlinearOptimizer(const NonlinearFactorGraph& graph,
                                       std::unique_ptr<internal::NonlinearOptimizerState> state)
    : graph_(graph.cloneShared()), state_(std::move(state)) {}

/* ************************************************************************* */
NonlinearOptimizer::~NonlinearOptimizer() {}

/* ************************************************************************* */
double NonlinearOptimizer::error() const {
  return state_->error;
}

size_t NonlinearOptimizer::iterations() const {
  return state_->iterations;
}

const Values& NonlinearOptimizer::values() const {
  return state_->values;
}

/* ************************************************************************* */
void NonlinearOptimizer::defaultOptimize() {
  const NonlinearOptimizerParams& params = _params();
  double currentError = error();

  // check if we're already close enough
  if (currentError <= params.errorTol) {
    if (params.verbosity >= NonlinearOptimizerParams::ERROR)
      cout << "Exiting, as error = " << currentError << " < " << params.errorTol << endl;
    return;
  }

  // Maybe show output
  if (params.verbosity >= NonlinearOptimizerParams::VALUES)
    values().print("Initial values");
  if (params.verbosity >= NonlinearOptimizerParams::ERROR)
    cout << "Initial error: " << currentError << endl;

  // Return if we already have too many iterations
  if (iterations() >= params.maxIterations) {
    if (params.verbosity >= NonlinearOptimizerParams::TERMINATION) {
      cout << "iterations: " << iterations() << " >? " << params.maxIterations << endl;
    }
    return;
  }

  // Iterative loop
  double newError = currentError; // used to avoid repeated calls to error()
  do {
    // Do next iteration
    currentError = newError;
    iterate();
    tictoc_finishedIteration();

    // Update newError for either printouts or conditional-end checks:
    newError = error();

    // User hook:
    if (params.iterationHook)
      params.iterationHook(iterations(), currentError, newError);

    // Maybe show output
    if (params.verbosity >= NonlinearOptimizerParams::VALUES)
      values().print("newValues");
    if (params.verbosity >= NonlinearOptimizerParams::ERROR)
      cout << "newError: " << newError << endl;
  } while (iterations() < params.maxIterations &&
           !checkConvergence(params.relativeErrorTol, params.absoluteErrorTol, params.errorTol,
                             currentError, newError, params.verbosity) && std::isfinite(currentError));

  // Printing if verbose
  if (params.verbosity >= NonlinearOptimizerParams::TERMINATION) {
    cout << "iterations: " << iterations() << " >? " << params.maxIterations << endl;
    if (iterations() >= params.maxIterations)
      cout << "Terminating because reached maximum iterations" << endl;
  }
}

/* ************************************************************************* */
const Values& NonlinearOptimizer::optimizeSafely() {
  static const Values empty;
  try {
    defaultOptimize();
    return values();
  } catch (...) {
    // uncaught exception, returning empty result
    return empty;
  }
}

/* ************************************************************************* */
VectorValues NonlinearOptimizer::solve(const GaussianFactorGraph& gfg,
                                       const NonlinearOptimizerParams& params) const {
  // solution of linear solver is an update to the linearization point
  VectorValues delta;

  const auto pivotDiagonal = [&]() {
    return pivotReference_ ? pivotReference_->forGraph(gfg)
                           : internal::unconstrainedHessianDiagonal(gfg);
  };

  // Check which solver we are using
  if (params.isMultifrontal()) {
    // Multifrontal QR or Cholesky (decided by params.getEliminationFunction())
    GaussianBayesTree::shared_ptr bayesTree;
    if (params.ordering) {
      if (!indexedJunctionTreeCache_ ||
          !indexedJunctionTreeCache_->matches(gfg, *params.ordering)) {
        indexedJunctionTreeCache_ =
            std::make_unique<IndexedJunctionTreeCache>(gfg, *params.ordering);
      }

      bayesTree = gfg.eliminateMultifrontal(indexedJunctionTreeCache_->tree,
                                            params.getEliminationFunction());
    } else {
      bayesTree = gfg.eliminateMultifrontal(params.orderingType,
                                            params.getEliminationFunction());
    }
    // Each clique only sees what earlier cliques left behind, so check
    // frontal pivots against the original system as well.
    const bool qr =
        params.linearSolverType == NonlinearOptimizerParams::MULTIFRONTAL_QR;
    const VectorValues diagonal = pivotDiagonal();
    const double minimumPivot = bayesTree->checkPivots(
        diagonal, qr ? GaussianBayesNet::qrPivotTolerance
                     : GaussianBayesNet::choleskyPivotTolerance);
    // Every pivot can pass on a singular system.
    internal::checkScaledSmallestEigenvalue(
        *bayesTree, diagonal, minimumPivot,
        qr ? internal::ScaledEigenvalueCheck::qrTolerance
           : internal::ScaledEigenvalueCheck::choleskyTolerance);
    delta = bayesTree->optimize();
  } else if (params.isSequential()) {
    // Sequential QR or Cholesky (decided by params.getEliminationFunction())
    const GaussianBayesNet::shared_ptr bayesNet =
        params.ordering
            ? gfg.eliminateSequential(*params.ordering,
                                      params.getEliminationFunction())
            : gfg.eliminateSequential(params.orderingType,
                                      params.getEliminationFunction());
    // Each sequential step only sees what earlier steps left behind, so check
    // the pivots against the original system as well.
    const bool qr =
        params.linearSolverType == NonlinearOptimizerParams::SEQUENTIAL_QR;
    const VectorValues diagonal = pivotDiagonal();
    const double minimumPivot = bayesNet->checkPivots(
        diagonal, qr ? GaussianBayesNet::qrPivotTolerance
                     : GaussianBayesNet::choleskyPivotTolerance);
    // Every pivot can pass on a singular system.
    internal::checkScaledSmallestEigenvalue(
        *bayesNet, diagonal, minimumPivot,
        qr ? internal::ScaledEigenvalueCheck::qrTolerance
           : internal::ScaledEigenvalueCheck::choleskyTolerance);
    delta = bayesNet->optimize();
  } else if (params.isIterative()) {
    // Conjugate Gradient -> needs params.iterativeParams
    if (!params.iterativeParams)
      throw std::runtime_error(
          "NonlinearOptimizer::solve: cg parameter has to be assigned ...");

    if (auto pcg = std::dynamic_pointer_cast<PCGSolverParameters>(
            params.iterativeParams)) {
      delta = PCGSolver(*pcg).optimize(gfg);
    } else if (auto spcg =
                   std::dynamic_pointer_cast<SubgraphSolverParameters>(
                       params.iterativeParams)) {
      if (!params.ordering)
        throw std::runtime_error("SubgraphSolver needs an ordering");
      delta = SubgraphSolver(gfg, *spcg, *params.ordering).optimize();
    } else {
      throw std::runtime_error(
          "NonlinearOptimizer::solve: special cg parameter type is not handled in LM solver ...");
    }
  } else if (params.isCholmod()) {
    if (!params.ordering) {
      throw std::runtime_error("CHOLMOD requires a variable ordering");
    }
    if (!cholmodSolver_) {
      cholmodSolver_ = std::make_unique<internal::CholmodSolver>();
    }
    delta = cholmodSolver_->solve(gfg, *params.ordering);
  } else {
    throw std::runtime_error("NonlinearOptimizer::solve: Optimization parameter is invalid");
  }

  // return update
  return delta;
}

/* ************************************************************************* */
bool checkConvergence(double relativeErrorThreshold,
                      double absoluteErrorThreshold, double errorThreshold,
                      double currentError, double newError,
                      NonlinearOptimizerParams::Verbosity verbosity) {
  if (verbosity >= NonlinearOptimizerParams::ERROR) {
    if (newError <= errorThreshold)
      cout << "errorThreshold: " << newError << " < " << errorThreshold << endl;
    else
      cout << "errorThreshold: " << newError << " > " << errorThreshold << endl;
  }

  if (newError <= errorThreshold)
    return true;

  // check if diverges
  double absoluteDecrease = currentError - newError;
  if (verbosity >= NonlinearOptimizerParams::ERROR) {
    if (absoluteDecrease <= absoluteErrorThreshold)
      cout << "absoluteDecrease: " << setprecision(12) << absoluteDecrease << " < "
           << absoluteErrorThreshold << endl;
    else
      cout << "absoluteDecrease: " << setprecision(12) << absoluteDecrease
           << " >= " << absoluteErrorThreshold << endl;
  }

  // calculate relative error decrease and update currentError
  double relativeDecrease = absoluteDecrease / currentError;
  if (verbosity >= NonlinearOptimizerParams::ERROR) {
    if (relativeDecrease <= relativeErrorThreshold)
      cout << "relativeDecrease: " << setprecision(12) << relativeDecrease << " < "
           << relativeErrorThreshold << endl;
    else
      cout << "relativeDecrease: " << setprecision(12) << relativeDecrease
           << " >= " << relativeErrorThreshold << endl;
  }
  bool converged = (relativeErrorThreshold && (relativeDecrease <= relativeErrorThreshold)) ||
                   (absoluteDecrease <= absoluteErrorThreshold);
  if (verbosity >= NonlinearOptimizerParams::TERMINATION && converged) {
    if (absoluteDecrease >= 0.0)
      cout << "converged" << endl;
    else
      cout << "Warning:  stopping nonlinear iterations because error increased" << endl;

    cout << "errorThreshold: " << newError << " <? " << errorThreshold << endl;
    cout << "absoluteDecrease: " << setprecision(12) << absoluteDecrease << " <? "
         << absoluteErrorThreshold << endl;
    cout << "relativeDecrease: " << setprecision(12) << relativeDecrease << " <? "
         << relativeErrorThreshold << endl;
  }
  return converged;
}

/* ************************************************************************* */
GTSAM_EXPORT bool checkConvergence(const NonlinearOptimizerParams& params, double currentError,
                                   double newError) {
  return checkConvergence(params.relativeErrorTol, params.absoluteErrorTol, params.errorTol,
                          currentError, newError, params.verbosity);
}
/* ************************************************************************* */
bool NonlinearOptimizer::ensureMultifrontalSolver(
    const NonlinearOptimizerParams& params, const Values& values) const {
  if (params.linearSolverType != NonlinearOptimizerParams::MULTIFRONTAL_SOLVER)
    return false;
  if (!nonlinearMultifrontalSolver_) {
    NonlinearMultifrontalSolver::DampingParams dampingParams;
    if (auto lmParams =
            dynamic_cast<const LevenbergMarquardtParams*>(&params)) {
      dampingParams.exactHessianDiagonal =
          lmParams->dampingParams.exactHessianDiagonal;
      dampingParams.diagonalDamping = lmParams->dampingParams.diagonalDamping;
      dampingParams.minDiagonal = lmParams->dampingParams.minDiagonal;
      dampingParams.maxDiagonal = lmParams->dampingParams.maxDiagonal;
    }

    // Lazily create the solver.
    // Use default ordering or create one.
    Ordering ordering;
    if (params.ordering)
      ordering = *params.ordering;
    else
      ordering = Ordering::Create(params.orderingType, graph());

    // Construct it (may throw if unsupported).
    nonlinearMultifrontalSolver_ =
        std::make_unique<NonlinearMultifrontalSolver>(
            graph(), values, ordering, params.multifrontalParams, dampingParams);
  }
  return true;
}
} // namespace gtsam
