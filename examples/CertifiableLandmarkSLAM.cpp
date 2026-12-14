/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    CertifiableLandmarkSLAM.cpp
 * @brief   Certifiable landmark SLAM via the Riemannian
 *          Staircase. Minimizes
 *          Sum_ij kappa_ij ||R_j - R_i R_ij||^2_F + tau_ij ||t_j - t_i - R_i
 * t_ij||^2
 *          + Sum_ik nu_ik ||l_k - t_i - R_i v_ik||^2
 *          over R_i in O(d), t_i in R^d, l_k in R^d.
 * @author  Zhexin Xu
 *
 * Usage:
 *   ./CertifiableLandmarkSLAM --data=<g2o file> --dim=<2|3>
 *       [--initialization=<fast-sync|random>]
 *       [--solver=<staircase|mosek-monolithic|mosek-chordal>]
 */

#include <gtsam/certifiable/RiemannianStaircaseOptimizer.h>
#include <gtsam/constrained/QcqpProblem.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/FastSync.h>
#include <gtsam/slam/FrobeniusFactor.h>
#include <gtsam/slam/RelativeTranslationFactor.h>
#include <gtsam/slam/dataset.h>

#include <Eigen/SVD>
#include <chrono>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <set>
#include <string>
#include <type_traits>

#include "CertifiableMosek.h"
#include "CertifiablePoseGraph.h"

using namespace gtsam;
using examples::rotationKey;
using examples::translationKey;
using RSO = RiemannianStaircaseOptimizer;

namespace {

constexpr unsigned int kSeed = 60;

enum class InitializationMethod { FastSync, Random };

const char* initializationName(InitializationMethod method) {
  switch (method) {
    case InitializationMethod::FastSync:
      return "fast-sync";
    case InitializationMethod::Random:
      return "random";
  }
  throw std::invalid_argument("Unknown initialization method");
}

/// Certifiable methods optimize over O(d), which has two components, det = +1
/// and det = -1, so the rounded rotations can come out reflected.
template <int d>
void alignBlockDetSigns(Values& values, const std::set<Key>& poseIndices) {
  size_t negative = 0;
  for (Key poseIndex : poseIndices)
    if (values.at<Matrix>(rotationKey(poseIndex)).determinant() < 0) ++negative;
  if (negative <= poseIndices.size() / 2) return;
  for (const auto& [key, M] : values.extract<Matrix>()) {
    Matrix flipped = M;
    flipped.col(M.cols() - 1) *= -1.0;
    values.update(key, flipped);
  }
}

Matrix randomBlock(int rows, int p, std::mt19937& rng, bool orthonormal) {
  std::normal_distribution<double> normal(0.0, 1.0);
  Matrix X(rows, p);
  for (int r = 0; r < rows; ++r)
    for (int c = 0; c < p; ++c) X(r, c) = normal(rng);
  if (!orthonormal) return X;
  Eigen::JacobiSVD<Matrix> svd(X, Eigen::ComputeThinU | Eigen::ComputeThinV);
  return svd.matrixU() * svd.matrixV().transpose();
}

template <int d>
int runCertifiableLandmarkSLAM(const std::string& path,
                               InitializationMethod initializationMethod,
                               examples::CertifiableSolver solver) {
  using Point = Eigen::Matrix<double, d, 1>;
  using RotT = typename std::conditional<d == 2, Rot2, Rot3>::type;

  auto [graph, poseIndices, odometryEdges] =
      examples::makeCertifiablePoseGraph<d>(*readG2o(path, d == 3).first);

  std::set<Key> landmarkKeys;
  size_t landmarkEdges = 0;
  if constexpr (d == 2) {
    const auto observations = parseMeasurements<Point2>(path);
    landmarkEdges = observations.size();
    for (const auto& observation : observations) {
      const Key i = observation.key1(), landmark = observation.key2();
      landmarkKeys.insert(landmark);
      if (!poseIndices.count(i)) continue;

      const auto& gaussian =
          dynamic_cast<const noiseModel::Gaussian&>(*observation.noiseModel());
      const double nu = 2.0 / gaussian.covariance().trace();
      graph.template emplace_shared<RelativeTranslationFactor<2>>(
          rotationKey(i), translationKey(i), landmark, observation.measured(),
          nu);
    }
  }

  if (graph.empty()) {
    std::cerr << "no BetweenFactor edges in " << path << "\n";
    return 1;
  }

  std::cout << path.substr(path.find_last_of('/') + 1) << "  d=" << d
            << "  odometry edges=" << odometryEdges
            << "  landmark edges=" << landmarkEdges
            << "  poses=" << poseIndices.size()
            << "  landmarks=" << landmarkKeys.size()
            << "  init=" << initializationName(initializationMethod) << "\n";

  if (solver != examples::CertifiableSolver::Staircase) {
    const Key anchor = *poseIndices.begin();
    const QcqpProblem problem = examples::makeAnchoredQcqp<RotT, Point>(
        graph, rotationKey(anchor), translationKey(anchor));
    const examples::MosekExampleResult result =
        examples::solveMosek(problem, solver);
    if (!result.solved) {
      examples::printMosekSummary(result, solver,
                                  std::numeric_limits<double>::quiet_NaN());
      return 1;
    }

    Values rounded;
    for (Key poseIndex : poseIndices) {
      rounded.insert(rotationKey(poseIndex),
                     traits<RotT>::template FromQcqpValue<1>(
                         result.qcqpValues.at<Matrix>(rotationKey(poseIndex))));
      rounded.insert(
          translationKey(poseIndex),
          traits<Point>::template FromQcqpValue<1>(
              result.qcqpValues.at<Matrix>(translationKey(poseIndex))));
    }
    for (Key landmark : landmarkKeys) {
      rounded.insert(landmark, traits<Point>::template FromQcqpValue<1>(
                                   result.qcqpValues.at<Matrix>(landmark)));
    }
    examples::printMosekSummary(result, solver, graph.error(rounded));
    return result.solved ? 0 : 1;
  }

  const int p = d;
  std::mt19937 rng(kSeed);

  // Initialization
  const auto initializationStart = std::chrono::steady_clock::now();
  Values initial;
  if (initializationMethod == InitializationMethod::FastSync) {
    // fastSync consumes the isotropic rotation edges; translations and
    // landmarks are unconstrained by it and still need a guess.
    NonlinearFactorGraph rotationGraph;
    for (const auto& factor : graph) {
      if (std::dynamic_pointer_cast<FrobeniusBetweenFactor<RotT>>(factor))
        rotationGraph.push_back(factor);
    }
    for (const auto& [key, rotation] :
         fastSync<RotT>(rotationGraph).template extract<RotT>()) {
      insertQcqpValue<RotT, d>(key, rotation, &initial);
    }
    for (Key poseIndex : poseIndices)
      initial.insert(translationKey(poseIndex), randomBlock(1, p, rng, false));
  } else {
    for (Key poseIndex : poseIndices) {
      initial.insert(rotationKey(poseIndex), randomBlock(d, p, rng, true));
      initial.insert(translationKey(poseIndex), randomBlock(1, p, rng, false));
    }
  }

  for (Key landmark : landmarkKeys)
    initial.insert(landmark, randomBlock(1, p, rng, false));
  const double initializationSeconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    initializationStart)
          .count();

  // Certifiable solver
  RiemannianStaircaseParams params;
  params.pMin = d;
  params.pMax = 10;
  params.eta = 1e-4;
  params.verbose = true;
  params.almParams->maxIterations = 100;
  params.almParams->absoluteViolationTolerance = 1e-10;
  params.almParams->absoluteStationarityTolerance = 1e-8;
  params.almParams->lmParams.maxIterations = 1000;
  params.almParams->lmParams.relativeErrorTol = 1e-12;
  params.almParams->lmParams.absoluteErrorTol = 1e-12;
  params.almParams->verbose = false;

  const auto solveStart = std::chrono::steady_clock::now();
  const auto result = RSO(graph, initial, params).optimize();
  const double solveSeconds = std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() - solveStart)
                                  .count();

  // Rounding and extracting solution
  const auto roundingStart = std::chrono::steady_clock::now();
  Values rounded;
  if (result.rounded) {
    Values atRankD = result.layout.unstack(result.rounded->Yd);
    alignBlockDetSigns<d>(atRankD, poseIndices);
    for (auto& [key, R] : extractQcqpValues<RotT, d>(atRankD))
      rounded.insert(key, R);
    for (Key poseIndex : poseIndices) {
      const Matrix row = atRankD.at<Matrix>(translationKey(poseIndex));
      rounded.insert(translationKey(poseIndex), Point(row.row(0).transpose()));
    }
    for (Key landmark : landmarkKeys) {
      const Matrix row = atRankD.at<Matrix>(landmark);
      rounded.insert(landmark, Point(row.row(0).transpose()));
    }
  }

  const double roundingSeconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                    roundingStart)
          .count();

  std::cout << "\n========== Result ==========\n"
            << "Certified:         " << (result.certified ? "yes" : "no")
            << "\n"
            << "Final rank:        " << result.finalRank << "\n";
  if (rounded.empty()) {
    std::cout << "Rounded objective: n/a\n";
  } else {
    std::cout << "Rounded objective: " << graph.error(rounded) << "\n";
  }
  const double buildSeconds =
      std::accumulate(result.qcqpBuildTimePerLevel.begin(),
                      result.qcqpBuildTimePerLevel.end(), 0.0);
  const double nlpSeconds = std::accumulate(result.nlpTimePerLevel.begin(),
                                            result.nlpTimePerLevel.end(), 0.0);
  const double verifySeconds = std::accumulate(
      result.verifyTimePerLevel.begin(), result.verifyTimePerLevel.end(), 0.0);
  std::cout << "Initialization:    " << initializationName(initializationMethod)
            << "\n"
            << "Initialization time: " << initializationSeconds << " s\n"
            << "QCQP build time:    " << buildSeconds << " s\n"
            << "Local solve time:  " << nlpSeconds << " s\n"
            << "Certificate time:  " << verifySeconds << " s\n"
            << "Rounding time:     " << roundingSeconds << " s\n"
            << "Total BM time:     " << result.totalTime << " s\n"
            << "Solve wall time:   " << solveSeconds << " s\n"
            << "End-to-end time:   " << initializationSeconds + solveSeconds
            << " s\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  std::string dataPath;
  std::string initialization = "random";
  std::string solverName = "staircase";
  int dim = 3;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg.rfind("--data=", 0) == 0) {
      dataPath = arg.substr(7);
    } else if (arg.rfind("--dim=", 0) == 0) {
      dim = std::stoi(arg.substr(6));
    } else if (arg.rfind("--initialization=", 0) == 0) {
      initialization = arg.substr(17);
    } else if (arg.rfind("--solver=", 0) == 0) {
      solverName = arg.substr(9);
    }
  }
  InitializationMethod initializationMethod;
  if (initialization == "fast-sync") {
    initializationMethod = InitializationMethod::FastSync;
  } else if (initialization == "random") {
    initializationMethod = InitializationMethod::Random;
  } else {
    std::cerr << "Unknown initialization method: " << initialization << "\n";
    return 2;
  }
  examples::CertifiableSolver solver;
  try {
    solver = examples::parseCertifiableSolver(solverName);
  } catch (const std::invalid_argument& error) {
    std::cerr << error.what() << "\n";
    return 2;
  }
  if (dataPath.empty() || (dim != 2 && dim != 3)) {
    std::cerr << "Usage: " << argv[0]
              << " --data=<g2o file> --dim=<2|3> "
                 "[--initialization=<fast-sync|random>] "
                 "[--solver=<staircase|mosek-monolithic|mosek-chordal>]\n";
    return 2;
  }

  if (dim == 3) {
    return runCertifiableLandmarkSLAM<3>(dataPath, initializationMethod,
                                         solver);
  } else {
    return runCertifiableLandmarkSLAM<2>(dataPath, initializationMethod,
                                         solver);
  }
}
