/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * ChebyshevScenario.cpp
 * Fit and evaluate a Gal(3) trajectory and its analytical rates.
 * Author: Frank Dellaert
 */

#include <gtsam/basis/Chebyshev2.h>
#include <gtsam/navigation/ChebyshevScenario.h>

#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace gtsam {
namespace {

std::vector<Gal3> toGal3(const NavStateSequence& samples) {
  std::vector<Gal3> states;
  states.reserve(samples.size());
  for (const auto& [time, state] : samples) {
    states.emplace_back(state.attitude(), state.position(), state.velocity(),
                        time);
  }
  return states;
}

}  // namespace

ChebyshevScenario::ChebyshevScenario(const NavStateSequence& samples)
    : ChebyshevScenario(toGal3(samples)) {}

ChebyshevScenario::ChebyshevScenario(const std::vector<Gal3>& samples) {
  const size_t n = samples.size();
  if (n < 2) {
    throw std::invalid_argument("Expected at least two navigation states");
  }
  origin_ = samples.front();
  end_ = samples.back().time();
  if (!(duration() > 0) || !std::isfinite(duration())) {
    throw std::invalid_argument("Expected a finite positive time interval");
  }

  // Use elapsed time in the group difference to avoid subtracting large
  // velocity-times-timestamp products when the clock is far from zero.
  const Gal3 initial(origin_.rotation(), origin_.position(), origin_.velocity(),
                     0.0);
  Vector times(n);
  Eigen::Matrix<double, 9, Eigen::Dynamic> observations(9, n);
  for (size_t j = 0; j < n; ++j) {
    const Gal3& sample = samples[j];
    if (!sample.matrix().allFinite() ||
        (j > 0 && sample.time() <= samples[j - 1].time())) {
      throw std::invalid_argument(
          "Expected finite states with strictly increasing times");
    }
    const double dt = sample.time() - origin_.time();
    const Gal3 state(sample.rotation(), sample.position(), sample.velocity(),
                     dt);
    observations.col(j) = initial.logmap(state).head<9>();
    times(j) = dt;
  }

  // Solve for all nine coordinates together. Time is known exactly.
  const Matrix design = Chebyshev2::WeightMatrix(n, times, 0.0, duration());
  Eigen::ColPivHouseholderQR<Matrix> qr(design);
  // Differentiation amplifies roundoff near the endpoints. Use a stricter
  // relative pivot threshold because even a full-rank fit can lose most of
  // its precision before differentiation.
  qr.setThreshold(std::sqrt(std::numeric_limits<double>::epsilon()));
  if (!qr.isInvertible()) {
    throw std::invalid_argument(
        "Ill-conditioned Chebyshev fit. Use fewer samples per interval or "
        "sample at Chebyshev nodes.");
  }
  parameters_.resize(10, n);
  auto spatial = parameters_.topRows<9>();
  spatial = qr.solve(observations.transpose()).transpose();
  parameters_.row(9) = Chebyshev2::Points(n, 0.0, duration()).transpose();

  // Differentiate differences from each node to cancel constant offsets.
  const Matrix D = Chebyshev2::DifferentiationMatrix(n, 0.0, duration());
  derivatives_.resize(9, n);
  for (size_t j = 0; j < n; ++j) {
    derivatives_.col(j) =
        (spatial.colwise() - spatial.col(j)) * D.row(j).transpose();
  }
}

Gal3 ChebyshevScenario::evaluate(double t, Vector10* bodyRate) const {
  if (!std::isfinite(t)) {
    throw std::invalid_argument("Expected a finite scenario time");
  }
  const double dt = std::clamp(t, origin_.time(), end_) - origin_.time();
  const Chebyshev2::ManifoldEvaluationFunctor<Gal3> interpolate(
      parameters_.cols(), dt, 0.0, duration());
  Gal3::Jacobian Jr;
  const Gal3 relative = interpolate.evaluateWithJacobians(
      parameters_, {}, bodyRate ? &Jr : nullptr);
  if (bodyRate) {
    Vector10 xiDot;
    xiDot << derivatives_ * interpolate.weights().transpose(), 1.0;
    *bodyRate = Jr * xiDot;
  }
  return origin_ * relative;
}

Pose3 ChebyshevScenario::pose(double t) const {
  const Gal3 state = evaluate(t);
  return Pose3(state.rotation(), state.position());
}

Vector3 ChebyshevScenario::omega_b(double t) const {
  Vector10 bodyRate;
  evaluate(t, &bodyRate);
  return bodyRate.head<3>();
}

Vector3 ChebyshevScenario::alpha_b(double t) const {
  if (!std::isfinite(t)) {
    throw std::invalid_argument("Expected a finite scenario time");
  }
  const double dt = std::clamp(t, origin_.time(), end_) - origin_.time();
  const size_t n = parameters_.cols();
  const auto weights = Chebyshev2::CalculateWeights(n, dt, 0.0, duration());
  const auto derivativeWeights =
      Chebyshev2::DerivativeWeights(n, dt, 0.0, duration());
  const auto angularRates = derivatives_.topRows<3>();
  const Vector3 phi = parameters_.topRows<3>() * weights.transpose();
  const Vector3 phiDot = angularRates * weights.transpose();
  // Center the rates at the nearest node, as in the nodal differentiation.
  Eigen::Index nearest;
  (parameters_.row(9).array() - dt).abs().minCoeff(&nearest);
  const Vector3 phiDdot =
      (angularRates.colwise() - angularRates.col(nearest)) *
      derivativeWeights.transpose();

  // Differentiate omega_b = J_r(phi) * phiDot using the SO(3) kernel.
  const so3::DexpFunctor rotation(phi);
  Matrix3 D_phi, D_phiDot;
  rotation.Jacobian().applyRight(phiDot, D_phi, D_phiDot);
  return D_phi * phiDot + D_phiDot * phiDdot;
}

Vector3 ChebyshevScenario::velocity_n(double t) const {
  return evaluate(t).velocity();
}

Vector3 ChebyshevScenario::acceleration_n(double t) const {
  Vector10 bodyRate;
  const Gal3 state = evaluate(t, &bodyRate);
  return state.rotation().rotate(bodyRate.segment<3>(3));
}

double ChebyshevScenario::duration() const { return end_ - origin_.time(); }

}  // namespace gtsam
