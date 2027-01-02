/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// RadialInverse-inl.h implements inversion on the central lens branch.
// Authors: Frank Dellaert and OpenAI Codex.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace gtsam::internal {

// Invert h(x) = x + k[0] x^3 + k[1] x^5 + ... on the increasing
// branch containing zero. For Bundler, x is a radius. For fisheye,
// x is an angle and the horizon is an excluded upper bound.
template <std::size_t N>
double invertRadial(double target, const std::array<double, N>& k,
                    double tolerance, double limit) {
  if (!std::isfinite(target) || target < 0 || !(tolerance >= 0))
    throw std::runtime_error("Invalid radial calibration input");
  if (target == 0) return 0;

  const auto value = [&](double x) {
    const double z = x * x;
    double p = k.back();
    for (std::size_t i = N - 1; i > 0; --i) p = k[i - 1] + z * p;
    return x * (1 + z * p);
  };

  // Bound h' on [a,b] by Horner evaluation in z = x^2. For a
  // negative partial coefficient the lower product uses the larger
  // endpoint. Testing just the two endpoint slopes can miss a fold.
  const auto minSlope = [&](double a, double b) {
    const double low = a * a, high = b * b;
    double p = (2 * N + 1) * k.back();
    for (std::size_t i = N - 1; i > 0; --i)
      p = (2 * i + 1) * k[i - 1] + (p < 0 ? high : low) * p;
    return 1 + (p < 0 ? high : low) * p;
  };

  // Advance only through intervals with positive slope. Bisect uncertain
  // intervals from the left so a later root cannot hide an earlier fold.
  double lo = 0, hi = std::isfinite(limit) ? limit : std::max(1.0, target);
  for (int i = 0;; ++i) {
    if (i == 128 || !(lo < hi) || !std::isfinite(hi))
      throw std::runtime_error("Cannot bracket radius on central lens branch");
    if (!(minSlope(lo, hi) > 0)) {
      hi = lo + (hi - lo) * 0.5;
      continue;
    }
    const double upper = value(hi);
    if (!std::isfinite(upper))
      throw std::runtime_error("Nonfinite radial distortion");
    if (upper > target) break;
    if (hi == limit)
      throw std::runtime_error("Ray outside front hemisphere");
    if (upper == target) return hi;
    const double width = hi - lo;
    lo = hi;
    hi = std::min(limit, hi + 2 * width);
  }

  // Keep the root bracketed even when Newton overshoots. After the
  // fast iterations, use only bisection to guarantee interval reduction.
  double x = (lo < target && target < hi) ? target : lo + (hi - lo) * 0.5;
  for (int i = 0; i < 72; ++i) {
    const double error = value(x) - target;
    if (std::abs(error) <= tolerance && x < limit) return x;
    if (error < 0)
      lo = x;
    else
      hi = x;
    if (i < 10) {
      const double slope = minSlope(x, x);
      if (slope > 0) {
        const double next = x - error / slope;
        if (lo < next && next < hi) {
          x = next;
          continue;
        }
      }
    }
    x = lo + (hi - lo) * 0.5;
  }
  throw std::runtime_error("Radial calibration failed to converge");
}

}  // namespace gtsam::internal
