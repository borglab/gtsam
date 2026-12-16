/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssModifiers.h
 * Scalar predictions composed from GNSS primitives.
 */
#pragma once

#include <gtsam/navigation/GnssModels.h>

#include <tuple>
#include <type_traits>

namespace gtsam::gnss {

template <class Model>
struct ClockDifference;

/// Estimate receiver drift from consecutive clock biases in seconds.
template <>
struct ClockDifference<RangeRate> {
  RangeRate rangeRate;
  double dt = 1.0;

  ClockDifference() = default;

  /// Fix the range-rate coefficients and epoch interval in seconds.
  ClockDifference(const RangeRate& rate, double interval)
      : rangeRate(rate), dt(interval) {
    if (!(dt > 0.0) || !std::isfinite(dt)) {
      throw std::invalid_argument(
          "GNSS epoch interval must be finite and positive");
    }
  }

  /// A shared epoch drift already computed from the two biases.
  struct Drift {
    double value;
  };

  /// Reuse the same clock difference for all observations at an epoch.
  double operator()(const Vector3& velocity, Drift drift,
                    OptionalJacobian<1, 3> Hvelocity = {}) const {
    return rangeRate(velocity, drift.value, Hvelocity);
  }

  /// Predict range rate with clock derivatives in previous, current order.
  double operator()(const Vector3& velocity, double previous, double current,
                    OptionalJacobian<1, 3> Hvelocity = {},
                    OptionalJacobian<1, 1> Hprevious = {},
                    OptionalJacobian<1, 1> Hcurrent = {}) const {
    if (Hprevious) (*Hprevious)(0, 0) = -C_LIGHT / dt;
    if (Hcurrent) (*Hcurrent)(0, 0) = C_LIGHT / dt;
    return (*this)(velocity, Drift{(current - previous) / dt}, Hvelocity);
  }
};

/// PPP estimates a zenith wet delay and a slant ionosphere delay in meters.
template <class Model,
          class Ambiguities =
              std::conditional_t<std::is_same_v<Model, CarrierPhase>,
                                 std::tuple<double>, std::tuple<>>>
struct Undifferenced;

/// Only phase appends an ambiguity in cycles after the two atmospheric delays.
template <class Model, class... Ambiguities>
struct Undifferenced<Model, std::tuple<Ambiguities...>> {
  using Variables = std::tuple<double, double, double, Ambiguities...>;
  Model model;
  double tropoMapping = 0.0;
  double ionoCoefficient = 1.0;

  Undifferenced() = default;

  /// Fix the wet mapping and frequency-dependent ionosphere coefficient.
  Undifferenced(const Model& model, double tropoMapping, double ionoCoefficient)
      : model(model),
        tropoMapping(tropoMapping),
        ionoCoefficient(ionoCoefficient) {}

  /// Predict code or phase, forwarding the optional phase derivative.
  double operator()(const Point3& position, double clock, double wet,
                    double iono, Ambiguities... ambiguities,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hwet = {},
                    OptionalJacobian<1, 1> Hiono = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    constexpr bool phase = std::is_same_v<Model, CarrierPhase>;
    const double coefficient = phase ? -ionoCoefficient : ionoCoefficient;
    if (Hwet) (*Hwet)(0, 0) = tropoMapping;
    if (Hiono) (*Hiono)(0, 0) = coefficient;
    const double delay = tropoMapping * wet + coefficient * iono;
    if constexpr (phase) {
      return model(position, clock, ambiguities..., Hposition, Hclock,
                   Hambiguity) +
             delay;
    } else {
      return model(position, clock, Hposition, Hclock) + delay;
    }
  }
};

template <class Model>
struct Differential;

/// One receiver and one satellite with an explicit shared correction in meters.
template <>
struct Differential<Pseudorange> {
  using Variables = std::tuple<double, double>;
  Pseudorange pseudorange;

  Differential() = default;

  /// Use a standalone pseudorange and an explicit satellite correction.
  Differential(const Pseudorange& code) : pseudorange(code) {}

  /// Subtract the satellite correction from the code prediction.
  double operator()(const Point3& position, double clock, double correction,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hclock = {},
                    OptionalJacobian<1, 1> Hcorrection = {}) const {
    if (Hcorrection) (*Hcorrection)(0, 0) = -1.0;
    return pseudorange(position, clock, Hposition, Hclock) - correction;
  }
};

template <class Model>
struct BetweenSatellites;

/// Difference two affine range rates at one receiver, cancelling clock drift.
template <>
struct BetweenSatellites<RangeRate> {
  RangeRate difference;

  BetweenSatellites() = default;

  /// Cache target minus reference in ECEF.
  BetweenSatellites(const RangeRate& target, const RangeRate& reference)
      : difference(target.velocityGradient - reference.velocityGradient,
                   target.satelliteRate - reference.satelliteRate) {}

  /// Predict the range-rate difference in m/s.
  double operator()(const Vector3& velocity,
                    OptionalJacobian<1, 3> Hvelocity = {}) const {
    return difference(velocity, 0.0, Hvelocity);
  }
};

template <class Model>
struct CycleAmbiguity;

/// Rover-minus-base phase for one satellite with a cycle ambiguity.
template <>
struct CycleAmbiguity<SingleDifference> {
  SingleDifference range;
  double wavelength = 1.0;

  /// Default for factor deserialization.
  CycleAmbiguity() = default;

  /// Fix the geometric difference and signal wavelength in m/cycle.
  CycleAmbiguity(const SingleDifference& range, double wavelength)
      : range(range), wavelength(checkedWavelength(wavelength)) {}

  /// Predict phase in meters at the rover antenna.
  double operator()(const Point3& position, double cycles,
                    OptionalJacobian<1, 3> Hposition = {},
                    OptionalJacobian<1, 1> Hambiguity = {}) const {
    if (Hambiguity) (*Hambiguity)(0, 0) = wavelength;
    return range(position, Hposition) + wavelength * cycles;
  }
};

}  // namespace gtsam::gnss
