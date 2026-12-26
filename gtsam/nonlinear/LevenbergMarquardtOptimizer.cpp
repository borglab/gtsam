/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    LevenbergMarquardtOptimizer.cpp
 * @brief   A nonlinear optimizer that uses the Levenberg-Marquardt trust-region scheme
 * @author  Richard Roberts
 * @author  Frank Dellaert
 * @author  Luca Carlone
 * @date    Feb 26, 2012
 */

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearMultifrontalSolver.h>
#include <gtsam/nonlinear/internal/LevenbergMarquardtState.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/linearExceptions.h>
#include <gtsam/linear/internal/PivotCheck.h>
#include <gtsam/base/Vector.h>
#if GTSAM_USE_BOOST_FEATURES
#include <gtsam/base/timing.h>
#endif

#include <cmath>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <limits>
#include <string>

using namespace std;

namespace gtsam {

typedef internal::LevenbergMarquardtState State;

/* ************************************************************************* */
LevenbergMarquardtOptimizer::LevenbergMarquardtOptimizer(const NonlinearFactorGraph& graph,
                                                         const Values& initialValues,
                                                         const LevenbergMarquardtParams& params)
    : NonlinearOptimizer(
          graph, std::unique_ptr<State>(new State(initialValues, graph.error(initialValues),
                                                  params.lambdaInitial, params.lambdaFactor))),
      params_(LevenbergMarquardtParams::EnsureHasOrdering(params, graph)) {}

LevenbergMarquardtOptimizer::LevenbergMarquardtOptimizer(const NonlinearFactorGraph& graph,
                                                         const Values& initialValues,
                                                         const Ordering& ordering,
                                                         const LevenbergMarquardtParams& params)
    : NonlinearOptimizer(
          graph, std::unique_ptr<State>(new State(initialValues, graph.error(initialValues),
                                                  params.lambdaInitial, params.lambdaFactor))),
      params_(LevenbergMarquardtParams::ReplaceOrdering(params, ordering)) {}

/* ************************************************************************* */
void LevenbergMarquardtOptimizer::initTime() {
  // use chrono to measure time in microseconds
  startTime_ = std::chrono::high_resolution_clock::now();
}

/* ************************************************************************* */
double LevenbergMarquardtOptimizer::lambda() const {
  auto currentState = static_cast<const State*>(state_.get());
  return currentState->lambda;
}

/* ************************************************************************* */
int LevenbergMarquardtOptimizer::getInnerIterations() const {
  auto currentState = static_cast<const State*>(state_.get());
  return currentState->totalNumberInnerIterations;
}

/* ************************************************************************* */
GaussianFactorGraph::shared_ptr LevenbergMarquardtOptimizer::linearize() const {
  return graph().linearize(state_->values);
}

/* ************************************************************************* */
GaussianFactorGraph LevenbergMarquardtOptimizer::buildDampedSystem(
    const GaussianFactorGraph& linear, const VectorValues& sqrtHessianDiagonal) const {
  gttic(damp);
  auto currentState = static_cast<const State*>(state_.get());

  if (params_.verbosityLM >= LevenbergMarquardtParams::DAMPED)
    std::cout << "building damped system with lambda " << currentState->lambda << std::endl;

  if (params_.dampingParams.diagonalDamping)
    return currentState->buildDampedSystem(linear, sqrtHessianDiagonal);
  else
    return currentState->buildDampedSystem(linear);
}

/* ************************************************************************* */
double LevenbergMarquardtOptimizer::linearDeltaError(
    const GaussianFactorGraph& linear, const VectorValues& delta,
    double* oldError, double* newError) const {
  return linear.deltaError(delta, oldError, newError);
}

/* ************************************************************************* */
// Log current error/lambda to file
inline void LevenbergMarquardtOptimizer::writeLogFile(double currentError){
  auto currentState = static_cast<const State*>(state_.get());

  if (!params_.logFile.empty()) {
    ofstream os(params_.logFile.c_str(), ios::app);
    // use chrono to measure time in microseconds
    auto currentTime = std::chrono::high_resolution_clock::now();
    // Get the time spent in seconds and print it
    double timeSpent = std::chrono::duration_cast<std::chrono::microseconds>(currentTime - startTime_).count() / 1e6;
    os << /*inner iterations*/ currentState->totalNumberInnerIterations << ","
        << timeSpent << ","
        << /*current error*/ currentError << "," << currentState->lambda << ","
        << /*outer iterations*/ currentState->iterations << endl;
  }
}

/* ************************************************************************* */
bool LevenbergMarquardtOptimizer::tryLambda(const GaussianFactorGraph& linear,
                                            const VectorValues& sqrtHessianDiagonal) {
  auto currentState = static_cast<const State*>(state_.get());
  bool verbose = (params_.verbosityLM >= LevenbergMarquardtParams::TRYLAMBDA);
  auto solveStart = std::chrono::high_resolution_clock::now();

  if (verbose)
    cout << "trying lambda = " << currentState->lambda << endl;


  // Try solving
  double modelFidelity = 0.0;
  bool step_is_successful = false;
  bool stopSearchingLambda = false;
  double newError = numeric_limits<double>::infinity();
  double costChange = 0.0;
  Values newValues;
  VectorValues delta;

  bool systemSolvedSuccessfully;
  Key failedKey = 0;
  const double trialLambda = currentState->lambda;
  try {
    // ============ This is where most computation happens !! =================
    if (nonlinearMultifrontalSolver_) {
      nonlinearMultifrontalSolver_->eliminateInPlace(currentState->lambda);
      if (pivotReference_ && &pivotReference_->linear == &linear) {
        nonlinearMultifrontalSolver_->checkPivots(pivotReference_->diagonal);
      } else {
        nonlinearMultifrontalSolver_->checkPivots(linear);
      }
      delta = nonlinearMultifrontalSolver_->updateSolution();
    } else {
      // Build damped system for this lambda (adds prior factors that make it
      // like gradient descent)
      GaussianFactorGraph dampedSystem =
          buildDampedSystem(linear, sqrtHessianDiagonal);
      delta = solve(dampedSystem, params_);
    }
    systemSolvedSuccessfully = true;
    // ========================================================================
  } catch (const IndeterminateSystemException& failure) {
    failedKey = failure.nearbyVariable();
    systemSolvedSuccessfully = false;
  }

  if (systemSolvedSuccessfully) {
    if (verbose)
      cout << "linear delta norm = " << delta.norm() << endl;
    if (params_.verbosityLM >= LevenbergMarquardtParams::TRYDELTA)
      delta.print("delta");

    // Compute the old linearized error as it is not the same
    // as the nonlinear error when robust noise models are used.
    double oldLinearizedError = 0.0;
    double newLinearizedError = 0.0;
    double linearizedCostChange = 0.0;
    if (nonlinearMultifrontalSolver_) {
      linearizedCostChange = nonlinearMultifrontalSolver_->deltaError(
          &oldLinearizedError, &newLinearizedError);
    } else {
      linearizedCostChange = linearDeltaError(
          linear, delta, &oldLinearizedError, &newLinearizedError);
    }

    // cost change in the linearized system (old - new)
    if (verbose)
      cout << "newLinearizedError = " << newLinearizedError
           << "  linearizedCostChange = " << linearizedCostChange << endl;

    if (linearizedCostChange >= 0) {  // step is valid
      // update values
      gttic(retract);
      // ============ This is where the solution is updated ====================
      newValues = currentState->values.retract(delta);
      // =======================================================================
      gttoc(retract);

      // compute new error
      gttic(compute_error);
      if (verbose)
        cout << "calculating error:" << endl;
      newError = graph().error(newValues);
      gttoc(compute_error);

      if (verbose)
        cout << "old error (" << currentState->baselineError << ") new (tentative) error (" << newError
             << ")" << endl;

      // cost change in the original, nonlinear system (old - new)
      costChange = currentState->baselineError - newError;

      if (linearizedCostChange > std::numeric_limits<double>::epsilon() * oldLinearizedError) {
        // the (linear) error has to decrease to satisfy this condition
        // fidelity of linearized model VS original system between
        modelFidelity = costChange / linearizedCostChange;
        // if we decrease the error in the nonlinear system and modelFidelity is above threshold
        step_is_successful = modelFidelity > params_.minModelFidelity;
        if (verbose)
          cout << "modelFidelity: " << modelFidelity << endl;
      }  // else we consider the step non successful and we either increase lambda or stop if error
         // change is small

      double minAbsoluteTolerance = params_.relativeErrorTol * currentState->baselineError;
      // if the change is small we terminate
      if (std::abs(costChange) < minAbsoluteTolerance) {
        if (verbose)
          cout << "abs(costChange)=" << std::abs(costChange)
               << "  minAbsoluteTolerance=" << minAbsoluteTolerance
               << " (relativeErrorTol=" << params_.relativeErrorTol << ")" << endl;
        stopSearchingLambda = true;
      }
    }
  } // if (systemSolvedSuccessfully)

  lastSolveTime_ =
      std::chrono::duration<double>(std::chrono::high_resolution_clock::now() -
                                     solveStart)
          .count();
  if (params_.verbosityLM == LevenbergMarquardtParams::SUMMARY) {
    double iterationTime =
        std::chrono::duration<double>(std::chrono::high_resolution_clock::now() -
                                       iterationStart_)
            .count();
    if (currentState->iterations == 0) {
      cout << "iter      cost      cost_change    lambda  success "
              "lin_time  solve_time total_time"
           << endl;
    }
    cout << setw(4) << currentState->iterations << " " << setw(12) << newError << " " << setw(12) << setprecision(2)
         << costChange << " " << setw(10) << setprecision(2) << currentState->lambda << " " << setw(6)
         << systemSolvedSuccessfully << " " << setw(10) << setprecision(2) << lastLinearizeTime_ << " "
         << setw(10) << setprecision(2) << lastSolveTime_ << " " << setw(10) << setprecision(2) << iterationTime
         << endl;
  }
  if (step_is_successful) {
    // we have successfully decreased the cost and we have good modelFidelity
    // NOTE(frank): As we return immediately after this, we move the newValues
    // TODO(frank): make Values actually support move. Does not seem to happen now.
    state_ = currentState->decreaseLambda(params_, modelFidelity, std::move(newValues), newError);
    return true;
  } else if (!stopSearchingLambda) {  // we failed to solved the system or had no decrease in cost
    if (verbose)
      cout << "increasing lambda" << endl;
    State* modifiedState = static_cast<State*>(state_.get());
    modifiedState->increaseLambda(params_); // TODO(frank): make this functional with Values move

    // check if lambda is too big
    if (modifiedState->lambda >= params_.lambdaUpperBound) {
      if (params_.verbosity >= NonlinearOptimizerParams::TERMINATION ||
          params_.verbosityLM >= LevenbergMarquardtParams::SUMMARY) {
        if (!systemSolvedSuccessfully) {
          cout << "Warning: Levenberg-Marquardt reached the damping limit "
                  "after an indeterminate solve near variable "
               << DefaultKeyFormatter(failedKey)
               << " at lambda = " << trialLambda << endl;
        } else {
          cout << "Warning:  Levenberg-Marquardt giving up because "
                  "cannot decrease error with maximum lambda"
               << endl;
        }
      }
      return true;
    } else {
      return false;  // only case where we will keep trying
    }
  } else {  // the change in the cost is very small and it is not worth trying bigger lambdas
    if (verbose)
      cout << "Levenberg-Marquardt: stopping as relative cost reduction is small" << endl;
    return true;
  }
}

/* ************************************************************************* */
GaussianFactorGraph::shared_ptr LevenbergMarquardtOptimizer::iterate() {
  auto currentState = static_cast<State*>(state_.get());

  gttic(LM_iterate);

  iterationStart_ = std::chrono::high_resolution_clock::now();
  auto linStart = iterationStart_;
  // Linearize graph
  if (params_.verbosityLM >= LevenbergMarquardtParams::DAMPED)
    cout << "linearizing = " << endl;
  GaussianFactorGraph::shared_ptr linear = linearize();
  lastLinearizeTime_ =
      std::chrono::duration<double>(std::chrono::high_resolution_clock::now() -
                                     linStart)
          .count();

  if (params_.recomputeError) {
    // Hold these correspondences fixed across all lambda trials.
    iterationStartError_ = graph().error(currentState->values);
    currentState->baselineError = iterationStartError_;
    if (iterationStartError_ <= params_.errorTol) return linear;
  }

  const bool useMultifrontal =
      ensureMultifrontalSolver(params_, currentState->values);
  if (useMultifrontal) {
    nonlinearMultifrontalSolver_->load(*linear);
  }

  if(currentState->totalNumberInnerIterations==0) { // write initial error
    writeLogFile(currentState->baselineError);

    if (params_.verbosityLM == LevenbergMarquardtParams::SUMMARY) {
      cout << "Initial error: " << currentState->baselineError
           << ", values: " << currentState->values.size() << std::endl;
    }
  }

  // Reuse exact damping data except when the pivot reference must omit
  // hard constraint rows. Local damping depends on the current Schur update.
  const bool checkPivots = params_.isMultifrontal() || params_.isSequential();
  const bool buildDiagonal =
      params_.dampingParams.diagonalDamping && !useMultifrontal;
  VectorValues undamped, sqrtHessianDiagonal;
  const VectorValues* exact =
      useMultifrontal ? nonlinearMultifrontalSolver_->exactHessianDiagonal()
                      : nullptr;
  if (buildDiagonal) {
    undamped = linear->hessianDiagonal();
    exact = &undamped;
    sqrtHessianDiagonal = undamped;
    for (auto& [key, value] : sqrtHessianDiagonal) {
      value = value.cwiseMax(params_.dampingParams.minDiagonal)
                  .cwiseMin(params_.dampingParams.maxDiagonal)
                  .cwiseSqrt();
    }
  }
  if (checkPivots && (!exact || hasConstraints(*linear))) {
    undamped = internal::unconstrainedHessianDiagonal(*linear);
    exact = &undamped;
  }

  // Keep the reference alive only for this search. In particular, a public
  // tryLambda() call after iterate() must not reuse the previous graph.
  const internal::PivotReference reference{*linear, exact ? *exact : undamped};
  struct ResetReference {
    const internal::PivotReference*& active;
    ~ResetReference() { active = nullptr; }
  } reset{pivotReference_};
  pivotReference_ = checkPivots ? &reference : nullptr;

  // Keep increasing lambda until we make progress
  while (!tryLambda(*linear, sqrtHessianDiagonal)) {
    auto newState = static_cast<const State*>(state_.get());
    writeLogFile(newState->baselineError);
  }

  return linear;
}

} /* namespace gtsam */
