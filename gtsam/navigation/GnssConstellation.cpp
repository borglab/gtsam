/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * GnssConstellation.cpp
 * Nominal circular GPS and Galileo orbit propagation in ECEF.
 * Author: Frank Dellaert
 */
#include <gtsam/navigation/GnssConstellation.h>
#include <gtsam/navigation/GnssModels.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <random>
#include <stdexcept>

namespace gtsam {
namespace {
constexpr double degrees = M_PI / 180.0;

// GPS SPS Performance Standard (2020), Table 3.2-1, baseline slots A1-F4.
// https://www.gps.gov/sites/default/files/2025-07/2020-SPS-performance-standard.pdf#page=48
constexpr std::array<std::array<double, 4>, 6> gpsPhases = {{
    {239.54, 133.20, 343.09, 13.22},
    {52.37, 144.75, 281.39, 175.79},
    {83.29, 343.21, 311.08, 212.97},
    {106.64, 236.86, 6.57, 138.77},
    {168.46, 274.01, 37.48, 305.10},
    {210.30, 316.64, 76.62, 106.76},
}};

constexpr std::array<GnssBand, 3> gpsBands = {GnssBand::L1, GnssBand::L2,
                                              GnssBand::L5};
constexpr std::array<GnssBand, 5> galileoBands = {
    GnssBand::E1, GnssBand::E5a, GnssBand::E5b, GnssBand::E5, GnssBand::E6};
}  // namespace

GnssConstellation::GnssConstellation(size_t seed, double referenceEpoch)
    : seed_(seed), referenceEpoch_(referenceEpoch) {
  if (!std::isfinite(referenceEpoch))
    throw std::invalid_argument("Invalid GNSS reference epoch");
}

void GnssConstellation::addGps() {
  // ECEF node longitude of plane A at the GPS standard's defined epoch.
  addGps(188.085 * degrees, Vector::Zero(6));
}

void GnssConstellation::addGps(double nodeLongitude,
                               const Vector& planePhases) {
  addSystem(GnssSystem::GPS, nodeLongitude, planePhases);
}

void GnssConstellation::addGalileo() { addGalileo(0, 0); }

void GnssConstellation::addGalileo(double nodeLongitude, double phase) {
  addSystem(GnssSystem::Galileo, nodeLongitude, Vector::Constant(3, phase));
}

void GnssConstellation::addGalileo(double nodeLongitude,
                                   const Vector& planePhases) {
  // MATLAB also represents a scalar phase as a one-element column vector.
  if (planePhases.size() == 1) {
    addGalileo(nodeLongitude, planePhases[0]);
    return;
  }
  addSystem(GnssSystem::Galileo, nodeLongitude, planePhases);
}

void GnssConstellation::addSystem(GnssSystem system, double nodeLongitude,
                                  const Vector& planePhases) {
  const bool gps = system == GnssSystem::GPS;
  const size_t planes = gps ? 6 : 3, slots = gps ? 4 : 8;
  if (planePhases.size() != static_cast<Eigen::Index>(planes) ||
      !planePhases.allFinite() || !std::isfinite(nodeLongitude))
    throw std::invalid_argument("Invalid GNSS orbital configuration");
  if (std::any_of(orbits_.begin(), orbits_.end(), [system](const Orbit& orbit) {
        return orbit.system == system;
      }))
    throw std::invalid_argument("GNSS system already added");

  // A third seed word separates satellite clocks from the runner's two-word
  // streams, even when both use the same seed. Keep system order irrelevant.
  constexpr unsigned satelliteClockTag = 0x534154u;  // "SAT"
  std::seed_seq seed{static_cast<unsigned>(seed_),
                     static_cast<unsigned>(system), satelliteClockTag};
  std::mt19937 random(seed);
  auto symmetric = [&]() { return 2.0 * random() / random.max() - 1.0; };
  for (size_t plane = 0; plane < planes; ++plane) {
    const double node = nodeLongitude + 2 * M_PI * plane / planes;
    for (size_t slot = 0; slot < slots; ++slot) {
      // Galileo Walker 24/3/1: 45 degrees per slot, 15 per plane.
      const double nominal =
          gps ? gpsPhases[plane][slot] : 45.0 * slot + 15.0 * plane;
      orbits_.push_back({system, plane, node,
                         nominal * degrees + planePhases(plane),
                         5e-4 * symmetric(), 1e-10 * symmetric()});
    }
  }
}

GnssSystem GnssConstellation::system(size_t id) const {
  return orbits_.at(id).system;
}

size_t GnssConstellation::plane(size_t id) const {
  return orbits_.at(id).plane;
}

size_t GnssConstellation::bandCount(size_t id) const {
  return system(id) == GnssSystem::GPS ? gpsBands.size() : galileoBands.size();
}

GnssBand GnssConstellation::band(size_t id, size_t index) const {
  return system(id) == GnssSystem::GPS ? gpsBands.at(index)
                                       : galileoBands.at(index);
}

double GnssConstellation::frequency(GnssBand band) {
  using gnss::FixedSignal;
  constexpr std::array<FixedSignal, 8> signals = {
      FixedSignal::GpsL1,      FixedSignal::GpsL2,
      FixedSignal::GpsL5,      FixedSignal::GalileoE1,
      FixedSignal::GalileoE5a, FixedSignal::GalileoE5b,
      FixedSignal::GalileoE5,  FixedSignal::GalileoE6};
  return gnss::frequency(signals.at(static_cast<size_t>(band)));
}

double GnssConstellation::wavelength(GnssBand band) {
  return gnss::C_LIGHT / frequency(band);
}

GnssState GnssConstellation::satellite(size_t id, double t) const {
  if (!std::isfinite(t)) throw std::invalid_argument("Invalid GNSS time");
  const auto& orbit = orbits_.at(id);
  const bool gps = orbit.system == GnssSystem::GPS;
  const double radius = gps ? 26559800.0 : 29600e3;
  const double mu = gps ? 3.986005e14 : 3.986004418e14;
  const double rate = std::sqrt(mu / (radius * radius * radius));
  const double phase = orbit.phase + rate * t;
  const double node = orbit.node - gnss::OMGE * t;
  const Rot3 rotation = Rot3::Rz(node) * Rot3::Rx((gps ? 55 : 56) * degrees);
  const Point3 position = rotation.rotate(
      Point3(radius * std::cos(phase), radius * std::sin(phase), 0));
  const Vector3 omega =
      rate * rotation.matrix().col(2) - gnss::OMGE * Vector3::UnitZ();
  return {position, omega.cross(position), orbit.bias + t * orbit.drift,
          orbit.drift};
}

GnssState GnssConstellation::satelliteAt(size_t id, double gpsTime) const {
  return satellite(id, gpsTime - referenceEpoch_);
}

double GnssConstellation::elevation(const Pose3& ecef_T_enu, size_t id,
                                    double t) const {
  const Point3 enu = ecef_T_enu.transformTo(satellite(id, t).position);
  return std::atan2(enu.z(), std::hypot(enu.x(), enu.y()));
}

}  // namespace gtsam
