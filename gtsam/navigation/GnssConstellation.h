/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssConstellation.h
 * @brief Nominal GPS and Galileo circular orbits for short-baseline experiments.
 * @author Frank Dellaert
 */
#pragma once

#include <gtsam/geometry/Pose3.h>

#include <vector>

namespace gtsam {

enum class GnssSystem { GPS, Galileo };

/// Carrier bands, including Galileo's combined E5 signal.
enum class GnssBand { L1, L2, L5, E1, E5a, E5b, E5, E6 };

/// Satellite or antenna state in the Earth-centered, Earth-fixed frame.
struct GTSAM_EXPORT GnssState {
  Point3 position;    ///< ECEF meters.
  Vector3 velocity;   ///< ECEF meters per second.
  double clockBias;   ///< Seconds.
  double clockDrift;  ///< Seconds per second.
};

/**
 * Nominal circular satellite orbits. GPS has six planes of four satellites
 * and Galileo has three planes of eight satellites. The configurable node
 * longitudes and phase offsets refer to the common reference epoch.
 * IDs are zero-based indices in insertion order, independent of visibility.
 */
class GTSAM_EXPORT GnssConstellation {
  struct Orbit {
    GnssSystem system;
    size_t plane;
    double node, phase, bias, drift;
  };
  size_t seed_;
  double referenceEpoch_;
  std::vector<Orbit> orbits_;

  void addSystem(GnssSystem system, double nodeLongitude,
                 const Vector& planePhases);

 public:
  /**
   * Construct an empty constellation at a common reference epoch.
   *
   * @param seed Random seed for satellite clock biases and drifts.
   * @param referenceEpoch Continuous GPS time in seconds since January 6, 1980.
   * @throws std::invalid_argument if the reference epoch is nonfinite.
   */
  GnssConstellation(size_t seed, double referenceEpoch);

  /// Add the nominal GPS baseline constellation.
  void addGps();

  /// Add GPS with an ECEF node longitude and six plane phase offsets (rad).
  void addGps(double nodeLongitude, const Vector& planePhases);

  /// Add the nominal Galileo Walker 24/3/1 constellation.
  void addGalileo();

  /// Add Galileo with an ECEF node longitude and common phase offset (rad).
  void addGalileo(double nodeLongitude, double phase);

  /// Add Galileo with an ECEF node longitude and one or three offsets (rad).
  void addGalileo(double nodeLongitude, const Vector& planePhases);

  /// Reference epoch in continuous seconds since the GPS time origin.
  double referenceEpoch() const { return referenceEpoch_; }

  /// Number of satellites, including those below the horizon.
  size_t size() const { return orbits_.size(); }

  /// Satellite's navigation system.
  GnssSystem system(size_t id) const;

  /// Zero-based orbital plane within the satellite's system.
  size_t plane(size_t id) const;

  /// Number of supported carrier bands on this satellite.
  size_t bandCount(size_t id) const;

  /// Supported carrier band at a zero-based index.
  GnssBand band(size_t id, size_t index) const;

  /// Carrier frequency in Hz.
  static double frequency(GnssBand band);

  /// Carrier wavelength in meters per cycle.
  static double wavelength(GnssBand band);

  /// Evaluate one orbit and its clock at t seconds after the reference epoch.
  GnssState satellite(size_t id, double t) const;

  /// Evaluate an orbit at an absolute GPS time (seconds).
  GnssState satelliteAt(size_t id, double gpsTime) const;

  /// Elevation in radians at an east-north-up frame's origin.
  double elevation(const Pose3& ecef_T_enu, size_t id, double t) const;
};

}  // namespace gtsam
