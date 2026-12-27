/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * GnssScenarioRunner.cpp
 * Simulate link observations using the same models as the GNSS factors.
 * Author: Frank Dellaert
 */
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/GnssModels.h>
#include <gtsam/gnss/GnssScenarioRunner.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>

namespace gtsam {
namespace {

// Specify the transform too, since standard library distributions differ
// between platforms. Keep reacquisition draws separate from measurement noise.
class Draws {
  std::mt19937 engine_;

 public:
  Draws(size_t seed, size_t stream) {
    std::seed_seq sequence{static_cast<uint32_t>(seed),
                           static_cast<uint32_t>(stream)};
    engine_.seed(sequence);
  }

  double uniform(double low, double high) {
    return low + (high - low) * ((engine_() + 0.5) / (engine_.max() + 1.0));
  }

  double normal(double sigma) {
    const double radius = std::sqrt(-2 * std::log(uniform(0, 1)));
    return sigma * radius * std::cos(uniform(0, 2 * M_PI));
  }
};

int addCycles(int value, int jump) {
  const int64_t sum = static_cast<int64_t>(value) + jump;
  if (sum > std::numeric_limits<int>::max() ||
      sum < std::numeric_limits<int>::min())
    throw std::overflow_error("GNSS ambiguity overflow");
  return static_cast<int>(sum);
}

struct Lock {
  int cycles;
  size_t arc = 0;
  bool acquired = false, tracked = false;

  void update(bool visible, std::optional<int> slip, Draws& reacquisition) {
    if (visible) {
      if (acquired && (!tracked || slip)) ++arc;
      if (slip) {
        cycles = addCycles(cycles, *slip);
      } else if (acquired && !tracked) {
        const int jump =
            static_cast<int>(std::floor(reacquisition.uniform(-15, 16)));
        cycles = addCycles(cycles, jump);
      }
      acquired = true;
    }
    tracked = visible;
  }
};

GnssObservation measure(const GnssState& rx, const GnssState& sat,
                        const GnssSignalTruth& truth, double wavelength,
                        double scale, const GnssSimulationParams& params,
                        Draws& noise) {
  const gnss::Pseudorange code(sat.position, sat.clockBias);
  const gnss::CarrierPhase phase(wavelength, sat.position, sat.clockBias);
  const gnss::RangeRate rate(sat.position, sat.velocity, rx.position,
                             sat.clockDrift);
  return {
      code(rx.position, rx.clockBias) + truth.commonBias + truth.ionosphere +
          truth.interSystemBias + truth.receiverCodeBias +
          noise.normal(scale * params.sigmaCode),
      phase(rx.position, rx.clockBias, truth.ambiguity()) + truth.commonBias -
          truth.ionosphere + truth.interSystemBias +
          noise.normal(scale * params.sigmaPhase),
      rate(rx.velocity, rx.clockDrift) + noise.normal(scale * params.sigmaRate),
      scale};
}

}  // namespace

GnssState GnssSimulation::receiver(size_t receiverIndex, size_t epoch) const {
  return receivers_.at(receiverIndex).at(epoch);
}

GnssState GnssSimulation::satellite(size_t id, size_t epoch) const {
  return satellites_.at(id).at(epoch);
}

bool GnssSimulation::hasObservation(size_t receiverIndex, size_t id,
                                    size_t epoch, GnssBand band) const {
  return signals_.count({receiverIndex, id, epoch, band}) != 0;
}

GnssObservation GnssSimulation::observation(size_t receiverIndex, size_t id,
                                            size_t epoch, GnssBand band) const {
  return signals_.at({receiverIndex, id, epoch, band}).first;
}

GnssSignalTruth GnssSimulation::truth(size_t receiverIndex, size_t id,
                                      size_t epoch, GnssBand band) const {
  return signals_.at({receiverIndex, id, epoch, band}).second;
}

GnssScenarioRunner::GnssScenarioRunner(const GnssConstellation& constellation,
                                       const Pose3& ecef_T_enu, size_t epochs,
                                       double dt,
                                       const GnssSimulationParams& params)
    : constellation_(constellation),
      ecef_T_enu_(ecef_T_enu),
      epochs_(epochs),
      dt_(dt),
      params_(params) {
  if (!epochs || !(dt > 0) || !std::isfinite(dt * epochs))
    throw std::invalid_argument("Invalid GNSS sampling grid");
  for (double sigma :
       {params.sigmaCode, params.sigmaPhase, params.sigmaRate,
        params.satelliteBiasStep, params.receiverClockStep,
        params.sigmaInterSystemBias, params.sigmaReceiverCodeBias,
        params.ionosphereRandomWalk}) {
    if (!std::isfinite(sigma) || sigma < 0)
      throw std::invalid_argument("Invalid GNSS noise sigma");
  }
  if (!(params.minElevation >= 0 && params.minElevation <= M_PI / 2))
    throw std::invalid_argument("Elevation mask must be in [0, pi/2]");
  const GnssState base{ecef_T_enu.translation(), Vector3::Zero(), 0, 0};
  receivers_.emplace_back(epochs, base);
}

GnssScenarioRunner GnssScenarioRunner::Atlanta(
    size_t epochs, double dt, size_t seed, const GnssSimulationParams& params,
    size_t satellites, size_t rovers, bool dualFrequency) {
  constexpr double lat = 33.7756, lon = -84.3963, rad = M_PI / 180.0;
  const Pose3 frame(gnss::enuRotationFromEcef(lat, lon).inverse(),
                    gnss::ecefFromLla(lat, lon, 290.0));
  GnssConstellation gps(seed + 100, 0.0);
  // Phase the six planes to put eight GPS satellites above Atlanta.
  gps.addGps(192 * rad, Vector::Constant(6, 258 * rad));
  GnssScenarioRunner runner(gps, frame, epochs, dt, params);

  std::vector<std::pair<double, size_t>> visible;
  for (size_t id = 0; id < gps.size(); ++id) {
    if (gps.elevation(frame, id, 0) <= 18 * rad) continue;
    size_t k = 0;
    while (k < epochs && gps.elevation(frame, id, k * dt) > params.minElevation)
      ++k;
    if (k != epochs) continue;
    const Point3 enu = frame.transformTo(gps.satellite(id, 0).position);
    visible.emplace_back(std::atan2(enu.x(), enu.y()), id);
  }
  if (!satellites || satellites > visible.size())
    throw std::invalid_argument("Invalid number of visible GPS satellites");
  std::sort(visible.begin(), visible.end());
  for (size_t i = 0; i < satellites; ++i) {
    const size_t index =
        satellites == 1 ? 0 : i * (visible.size() - 1) / (satellites - 1);
    const size_t id = visible[index].second;
    runner.addSatellite(id, GnssBand::L1);
    if (dualFrequency) runner.addSatellite(id, GnssBand::L2);
  }

  for (size_t i = 0; i < rovers; ++i) {
    const double angle = 0.9 * i + 0.3, r = i + 1.0;
    const Vector3 velocity(1.2 * std::cos(angle), 0.9 * std::sin(angle), 0.05);
    const Pose3 start(Rot3(), Point3(120 * r, -85 * (r - 0.5), 4 * r));
    const ConstantTwistScenario motion(Vector3(0, 0, 0.002), velocity, start);
    runner.addAntenna(motion, Point3::Zero());
  }
  return runner;
}

void GnssScenarioRunner::addSatellite(size_t id) {
  if (id >= constellation_.size() || satellites_.count(id))
    throw std::invalid_argument("Invalid or duplicate satellite ID");
  for (size_t index = 0; index < constellation_.bandCount(id); ++index)
    addSatellite(id, constellation_.band(id, index));
}

void GnssScenarioRunner::addSatellite(size_t id, GnssBand band) {
  if (id >= constellation_.size())
    throw std::invalid_argument("Invalid satellite ID");
  for (size_t index = 0; index < constellation_.bandCount(id); ++index) {
    if (constellation_.band(id, index) == band) {
      auto& bands = satellites_[id];
      if (bands.empty()) satelliteIds_.push_back(id);
      if (!bands.insert(band).second)
        throw std::invalid_argument("Duplicate satellite signal");
      return;
    }
  }
  throw std::invalid_argument("Satellite does not support this band");
}

size_t GnssScenarioRunner::addAntenna(const Scenario& scenario,
                                      const Point3& offset) {
  if (!offset.allFinite())
    throw std::invalid_argument("Invalid antenna offset");
  std::vector<GnssState> trajectory;
  trajectory.reserve(epochs_);
  for (size_t k = 0; k < epochs_; ++k) {
    const double t = k * dt_;
    const Pose3 pose = scenario.pose(t);
    const gnss::LeverArm arm(offset, scenario.omega_b(t));
    const Vector3 velocity = arm(pose, scenario.velocity_n(t));
    trajectory.push_back({ecef_T_enu_.transformFrom(arm(pose)),
                          ecef_T_enu_.rotation().rotate(velocity), 0, 0});
  }
  receivers_.push_back(std::move(trajectory));
  return receivers_.size() - 1;
}

void GnssScenarioRunner::checkEvent(size_t receiverIndex, size_t id,
                                    size_t epoch) const {
  if (receiverIndex >= receivers_.size() || epoch >= epochs_ ||
      !satellites_.count(id))
    throw std::out_of_range("Unknown GNSS link or epoch");
}

void GnssScenarioRunner::addSlip(size_t receiverIndex, size_t id, size_t epoch,
                                 int cycles) {
  checkEvent(receiverIndex, id, epoch);
  // Validate every accumulated jump before mutating any of the bands.
  for (GnssBand band : satellites_.at(id)) {
    const auto slip = slips_.find({receiverIndex, id, epoch, band});
    if (slip != slips_.end()) addCycles(slip->second, cycles);
  }
  for (GnssBand band : satellites_.at(id))
    addSlip(receiverIndex, id, epoch, band, cycles);
}

void GnssScenarioRunner::addSlip(size_t receiverIndex, size_t id, size_t epoch,
                                 GnssBand band, int cycles) {
  checkEvent(receiverIndex, id, epoch);
  if (!satellites_.at(id).count(band))
    throw std::out_of_range("Unknown GNSS signal");
  int& jump = slips_[{receiverIndex, id, epoch, band}];
  jump = addCycles(jump, cycles);
}

void GnssScenarioRunner::addDropout(size_t receiverIndex, size_t id,
                                    size_t first, size_t last) {
  checkEvent(receiverIndex, id, last);
  for (GnssBand band : satellites_.at(id))
    addDropout(receiverIndex, id, first, last, band);
}

void GnssScenarioRunner::addDropout(size_t receiverIndex, size_t id,
                                    size_t first, size_t last, GnssBand band) {
  checkEvent(receiverIndex, id, last);
  if (!satellites_.at(id).count(band))
    throw std::out_of_range("Unknown GNSS signal");
  if (first > last) throw std::invalid_argument("Reversed GNSS dropout");
  for (size_t k = first; k <= last; ++k)
    outages_.emplace(receiverIndex, id, k, band);
}

GnssSimulation GnssScenarioRunner::simulate(size_t seed) const {
  if (satellites_.empty())
    throw std::invalid_argument("Select satellites before simulation");
  GnssSimulation result;
  result.receivers_ = receivers_;
  // A longer run must preserve the prefix, including the noise on each link.
  Draws draws(seed, 0);
  size_t clockStream = 1;
  for (auto& trajectory : result.receivers_) {
    Draws clock(seed, clockStream++);
    trajectory.front().clockBias = clock.uniform(-80e-9, 80e-9);
    const double drift = clock.uniform(-0.5, 0.5) / gnss::C_LIGHT;
    const double step = params_.receiverClockStep;
    trajectory.front().clockDrift = step > 0 ? 0.0 : drift;
    // DopplerFactor uses the interval ending at k, including the last sample.
    for (size_t k = 1; k < epochs_; ++k) {
      auto& rx = trajectory[k];
      rx.clockDrift = step > 0 ? clock.normal(step) / dt_ : drift;
      rx.clockBias = trajectory[k - 1].clockBias + dt_ * rx.clockDrift;
    }
  }

  constexpr size_t bands = static_cast<size_t>(GnssBand::E6) + 1;
  const size_t count = receivers_.size();
  std::vector<double> receiverPhase(bands * count);
  for (double& phase : receiverPhase) phase = draws.uniform(0.05, 0.95);
  std::vector<double> interSystemBias(count);
  for (double& bias : interSystemBias)
    bias = draws.normal(params_.sigmaInterSystemBias);

  // GnssBand identifies both the constellation and signal, even at a shared
  // frequency. Draw for every band regardless of which signals are tracked.
  std::vector<double> receiverCodeBias(bands * count);
  for (double& bias : receiverCodeBias)
    bias = draws.normal(params_.sigmaReceiverCodeBias);
  std::fill_n(
      receiverCodeBias.begin() + static_cast<size_t>(GnssBand::L1) * count,
      count, 0.0);

  for (const auto& [id, selectedBands] : satellites_) {
    // Reserve one atmosphere stream plus three streams for every band.
    const size_t stream = 1 + count + (1 + 3 * bands) * id;
    Draws atmosphere(seed, stream);
    auto& states = result.satellites_[id];
    // Initialize a shared L1 slant delay and evolve it in physical time.
    // Keep the delay nonnegative and apply the band coefficient below.
    const double ionosphereStep = params_.ionosphereRandomWalk * std::sqrt(dt_);
    double delay = atmosphere.uniform(2, 8);
    std::vector<double> ionosphere;
    for (size_t k = 0; k < epochs_; ++k) {
      states.push_back(constellation_.satellite(id, k * dt_));
      ionosphere.push_back(delay);
      delay = std::max(0.0, delay + atmosphere.normal(ionosphereStep));
    }
    for (GnssBand band : selectedBands) {
      const size_t index = static_cast<size_t>(band);
      Draws signal(seed, stream + 1 + 3 * index);
      Draws noise(seed, stream + 2 + 3 * index);
      Draws reacquisition(seed, stream + 3 + 3 * index);
      const double wavelength = GnssConstellation::wavelength(band);
      const double ratio = GnssConstellation::frequency(GnssBand::L1) /
                           GnssConstellation::frequency(band);
      const double ionosphereScale = ratio * ratio;
      const double satellitePhase = signal.uniform(0.05, 0.95);
      double commonBias = signal.uniform(-3.5, 3.5);
      std::vector<Lock> locks(count);
      for (auto& lock : locks)
        lock.cycles = static_cast<int>(std::floor(signal.uniform(-50, 50)));

      for (size_t k = 0; k < epochs_; ++k) {
        const auto& sat = states[k];
        const double sine =
            ecef_T_enu_.transformTo(sat.position).normalized().z();
        const double elevation = std::asin(std::clamp(sine, -1.0, 1.0));
        // Yoder and Humphreys (2023), Table 2. Elevation is in radians.
        constexpr double tenDegrees = M_PI / 18;
        const double scale =
            params_.elevationWeighting
                ? std::sqrt(1 + 10 * std::exp(-elevation / tenDegrees))
                : 1;
        commonBias += signal.normal(params_.satelliteBiasStep);
        for (size_t r = 0; r < count; ++r) {
          auto& lock = locks[r];
          const Event event{r, id, k, band};
          const bool visible =
              elevation >= params_.minElevation && !outages_.count(event);
          const auto slip = slips_.find(event);
          lock.update(visible,
                      slip == slips_.end() ? std::nullopt
                                           : std::optional<int>(slip->second),
                      reacquisition);
          const GnssSignalTruth truth{
              lock.arc,
              lock.cycles,
              receiverPhase[index * count + r],
              satellitePhase,
              ionosphereScale * ionosphere[k],
              commonBias,
              constellation_.system(id) == GnssSystem::Galileo
                  ? interSystemBias[r]
                  : 0.0,
              receiverCodeBias[index * count + r]};
          // Draw even on missing links so the remaining samples stay paired.
          const auto obs = measure(result.receivers_[r][k], sat, truth,
                                   wavelength, scale, params_, noise);
          if (visible) {
            result.signals_.emplace(GnssSimulation::Link{r, id, k, band},
                                    std::make_pair(obs, truth));
          }
        }
      }
    }
  }
  return result;
}

}  // namespace gtsam
