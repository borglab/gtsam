/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssScenarioRunner.h
 * @brief Simulate short-baseline GNSS observations along navigation scenarios.
 * @author Frank Dellaert
 */
#pragma once

#include <gtsam/navigation/GnssConstellation.h>
#include <gtsam/navigation/Scenario.h>

#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace gtsam {

/// Independent white noise and common errors for a short baseline.
struct GTSAM_EXPORT GnssSimulationParams {
  double sigmaCode = 0.6;           ///< Pseudorange standard deviation (m).
  double sigmaPhase = 0.004;        ///< Phase standard deviation (m).
  double sigmaRate = 0.05;          ///< Range rate standard deviation (m/s).
  double satelliteBiasStep = 0.03;  ///< Common residual walk per epoch (m).
  /// Clock walk standard deviation per epoch (s). Zero selects linear drift.
  /// For a walk, drift is zero at epoch 0 and uses the preceding interval after it.
  double receiverClockStep = 0;
  double minElevation = 0;  ///< Elevation mask at the base (rad).
  bool elevationWeighting =
      false;  ///< Scale variances by 1 + 10 exp(-elevation / 10 degrees).
  /// Standard deviation (m) of the static Galileo/GPS receiver range offset
  /// shared by code and carrier phase.
  double sigmaInterSystemBias = 2.0;
  /// Standard deviation (m) of static receiver code biases per system and band.
  /// GPS L1 is the reference with zero code bias.
  double sigmaReceiverCodeBias = 1.0;
  /// L1 slant ionospheric delay random-walk standard deviation (m/sqrt(s)).
  double ionosphereRandomWalk = 0.01;
};

/// One undifferenced observation, with positive rate for increasing range.
struct GTSAM_EXPORT GnssObservation {
  double code;       ///< Pseudorange (m).
  double phase;      ///< Carrier phase (m).
  double rangeRate;  ///< Doppler expressed as range rate (m/s).
  double scale;      ///< Multiplier on all three noise sigmas.
};

/// Known corrections and latent variables, kept out of the observations.
struct GTSAM_EXPORT GnssSignalTruth {
  size_t arc;              ///< Zero-based lock interval on this link and band.
  int integerAmbiguity;    ///< Whole cycles.
  double receiverPhase;    ///< Receiver hardware bias (cycles).
  double satellitePhase;   ///< Satellite hardware bias (cycles).
  double ionosphere;       ///< Code delay and phase advance (m).
  double commonBias;       ///< Residual common to all receivers (m).
  double interSystemBias;  ///< Common code and phase Galileo/GPS offset (m).
  double receiverCodeBias;  ///< Static code-only receiver/band bias (m).

  /// Carrier ambiguity including fractional hardware biases, in cycles.
  double ambiguity() const {
    return integerAmbiguity + receiverPhase - satellitePhase;
  }
};

/**
 * Immutable result of a simulation. Indices are zero-based, with receiver 0
 * the surveyed base. Signals are identified by their carrier band. Satellite
 * IDs are those of the constellation. Missing samples throw on direct access.
 */
class GTSAM_EXPORT GnssSimulation {
  friend class GnssScenarioRunner;
  using Link = std::tuple<size_t, size_t, size_t, GnssBand>;
  std::vector<std::vector<GnssState>> receivers_;
  std::map<size_t, std::vector<GnssState>> satellites_;
  std::map<Link, std::pair<GnssObservation, GnssSignalTruth>> signals_;

 public:
  /// Antenna state, including the rotating lever arm.
  GnssState receiver(size_t receiverIndex, size_t epoch) const;

  /// Shared satellite state, including during a loss of lock.
  GnssState satellite(size_t id, size_t epoch) const;

  /// Is this link tracked at the given epoch?
  bool hasObservation(size_t receiverIndex, size_t id, size_t epoch,
                      GnssBand band) const;

  /// Return a copy of the sampled observation without drawing fresh noise.
  GnssObservation observation(size_t receiverIndex, size_t id, size_t epoch,
                              GnssBand band) const;

  /// Return the simulated errors and ambiguity for a tracked link.
  GnssSignalTruth truth(size_t receiverIndex, size_t id, size_t epoch,
                        GnssBand band) const;
};

/**
 * Generate a batch at times k * dt after the constellation reference epoch.
 * The base is the ENU origin.
 * All antennas use the same satellite state per epoch, a short-baseline
 * approximation without iteration for signal transit time. The GNSS models
 * include the first-order Sagnac correction.
 */
class GTSAM_EXPORT GnssScenarioRunner {
  GnssConstellation constellation_;
  Pose3 ecef_T_enu_;
  size_t epochs_;
  double dt_;
  GnssSimulationParams params_;
  std::vector<std::vector<GnssState>> receivers_;
  std::map<size_t, std::set<GnssBand>> satellites_;
  std::vector<size_t> satelliteIds_;
  using Event = std::tuple<size_t, size_t, size_t, GnssBand>;
  std::map<Event, int> slips_;
  std::set<Event> outages_;

  void checkEvent(size_t receiverIndex, size_t id, size_t epoch) const;

 public:
  /**
   * Create a simulation with a stationary base at the local origin.
   *
   * @param constellation Satellite orbits and clocks at the reference epoch.
   * @param ecef_T_enu Transform from local ENU to ECEF, with translation in meters.
   * @param epochs Number of samples, including the reference epoch (at least one).
   * @param dt Positive sampling interval in seconds.
   * @param params Noise model and elevation mask in radians.
   * @throws std::invalid_argument if the grid is empty, dt is nonpositive,
   *     epochs * dt is nonfinite, a standard deviation is negative or nonfinite,
   *     or the elevation mask is outside [0, pi/2].
   */
  GnssScenarioRunner(const GnssConstellation& constellation,
                     const Pose3& ecef_T_enu, size_t epochs, double dt,
                     const GnssSimulationParams& params);

  /**
   * Set up the Atlanta short-baseline experiment at Georgia Tech.
   * Track GPS L1 (optionally L2) on satellites spread across azimuth that
   * start above 18 degrees and stay above the requested elevation mask.
   * Each rover follows a different constant body twist in the local frame.
   * Pass zero rovers to add your own trajectories before calling simulate().
   * The seed selects satellite clocks. Use simulate(seed) for receiver noise.
   * @throws std::invalid_argument if the requested satellite count is zero
   *     or exceeds the number visible throughout the experiment.
   */
  static GnssScenarioRunner Atlanta(size_t epochs, double dt, size_t seed,
                                    const GnssSimulationParams& params,
                                    size_t satellites = 7, size_t rovers = 1,
                                    bool dualFrequency = false);

  /// Pose of the local ENU frame in ECEF.
  const Pose3& enuFrame() const { return ecef_T_enu_; }

  /// Number of distinct satellites selected for tracking.
  size_t satelliteCount() const { return satelliteIds_.size(); }

  /// Constellation ID in order of first selection, indexed from zero.
  size_t satelliteId(size_t index) const { return satelliteIds_.at(index); }

  /// Track all supported bands of this satellite.
  void addSatellite(size_t id);

  /// Track only the specified additional band of this satellite.
  void addSatellite(size_t id, GnssBand band);

  /**
   * Sample a trajectory immediately and return the new receiver index.
   * Use the same scenario with different body-frame offsets (m) for a rig.
   */
  size_t addAntenna(const Scenario& scenario, const Point3& offset);

  /// Jump by signed cycles on all bands at a tracked epoch.
  void addSlip(size_t receiverIndex, size_t id, size_t epoch, int cycles);

  /// Jump by signed cycles on one band at a tracked epoch.
  void addSlip(size_t receiverIndex, size_t id, size_t epoch, GnssBand band,
               int cycles);

  /// Suppress all bands over the inclusive interval [first, last].
  void addDropout(size_t receiverIndex, size_t id, size_t first, size_t last);

  /// Suppress one band over the inclusive interval [first, last].
  void addDropout(size_t receiverIndex, size_t id, size_t first, size_t last,
                  GnssBand band);

  /// Generate observations and truth reproducibly from the given seed.
  GnssSimulation simulate(size_t seed) const;
};

}  // namespace gtsam
