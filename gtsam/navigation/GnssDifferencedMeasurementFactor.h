/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssDifferencedMeasurementFactor.h
 * Reference differencing for code and carrier phase.
 */
#pragma once

#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssModifiers.h>
#include <gtsam/navigation/GnssObservation.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <array>
#include <vector>

namespace gtsam::gnss {

/// Code has one receiver key. Phase also has a key for each ambiguity.
template <class Model, class Receiver>
class DifferencedMeasurementFactor;

/// Evaluate one reference and subtract each target before joint whitening.
template <class Model, class Receiver, class Base>
class DifferencedRows : public Base {
 protected:
  using State = typename Receiver::State;
  using Row = Observation<Model>;
  Row reference_;
  std::vector<Row> targets_;
  Receiver receiver_;

  DifferencedRows() = default;

  DifferencedRows(const SharedNoiseModel& noise,
                  const std::array<Key, Base::N>& keys,
                  const Receiver& receiver)
      : Base(noise, keys), receiver_(receiver) {}

  // The callback supplies the satellite-specific arguments, if any.
  template <class Output, class Evaluate>
  Output differences(const State& state, Matrix* Hstate,
                     Evaluate evaluate) const {
    if (!this->noiseModel_)
      throw std::logic_error("Missing DD reference satellite");
    typename Receiver::Frame frame;
    const Point3 antenna = receiver_(state, Hstate ? &frame : nullptr);
    const auto n = static_cast<Eigen::Index>(targets_.size());
    Output errors(n);
    if (Hstate) Hstate->resize(n, traits<State>::dimension);
    Matrix13 Href, Htarget;
    const double reference =
        evaluate(reference_, antenna, true, Hstate ? &Href : nullptr);
    for (Eigen::Index i = 0; i < n; ++i) {
      errors(i) = reference - evaluate(targets_[i], antenna, false,
                                       Hstate ? &Htarget : nullptr);
      if (Hstate) {
        receiver_.project(Href - Htarget, frame,
                          [&](const auto& row) { Hstate->row(i) = row; });
      }
    }
    return errors;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  static void serializeBase(Archive& ar, Derived& factor) {
    ar& boost::serialization::make_nvp(
        "Base", boost::serialization::base_object<Base>(factor));
  }
#endif
};

/// Phase has one target and two independent ambiguity keys in cycles.
template <class Receiver>
class DifferencedMeasurementFactor<CycleAmbiguity<SingleDifference>, Receiver>
    : public DifferencedRows<
          CycleAmbiguity<SingleDifference>, Receiver,
          NoiseModelFactorT<Vector1, typename Receiver::State, double,
                            double>> {
  using Base = DifferencedRows<
      CycleAmbiguity<SingleDifference>, Receiver,
      NoiseModelFactorT<Vector1, typename Receiver::State, double, double>>;
  using typename Base::Row;
  using typename Base::State;
  // Preserve the four original phases and transmission positions for archives.
  DoubleDifferenceData data_;

  void preparePhase(double wavelength) {
    const auto& d = data_;
    this->reference_ = {{{d.satRefRov, d.satRefBase, d.basePos}, wavelength},
                        d.rovRef - d.baseRef};
    this->targets_ = {
        {{{d.satTargetRov, d.satTargetBase, d.basePos}, wavelength},
         d.rovTarget - d.baseTarget}};
  }

 protected:
  DifferencedMeasurementFactor() = default;

  DifferencedMeasurementFactor(const SharedNoiseModel& noise,
                               const std::array<Key, 3>& keys,
                               const DoubleDifferenceData& data,
                               double wavelength, const Receiver& receiver = {})
      : Base(noise, keys, receiver), data_(data) {
    preparePhase(wavelength);
  }

  double wavelength() const { return this->reference_.model.wavelength; }

  bool samePhase(const DifferencedMeasurementFactor& other, double tol) const {
    return data_.equals(other.data_, tol) &&
           traits<double>::Equals(wavelength(), other.wavelength(), tol);
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive>
  void serializeFields(Archive& ar) {
    using boost::serialization::make_nvp;
    double lambda = wavelength();
    ar& make_nvp("cpRovRef_", data_.rovRef);
    ar& make_nvp("cpBaseRef_", data_.baseRef);
    ar& make_nvp("cpRovTarget_", data_.rovTarget);
    ar& make_nvp("cpBaseTarget_", data_.baseTarget);
    ar& make_nvp("satRefRov_", data_.satRefRov);
    ar& make_nvp("satTargetRov_", data_.satTargetRov);
    ar& make_nvp("satRefBase_", data_.satRefBase);
    ar& make_nvp("satTargetBase_", data_.satTargetBase);
    ar& make_nvp("basePos_", data_.basePos);
    ar& make_nvp("lam_", lambda);
    if constexpr (Archive::is_loading::value) preparePhase(lambda);
  }
#endif

 public:
  using Base::evaluateError;

  /// Reference minus target, including the signs of both ambiguity derivatives.
  Vector1 evaluateError(const State& state, const double& reference,
                        const double& target, Matrix* Hstate,
                        Matrix* Hreference, Matrix* Htarget) const override {
    return this->template differences<Vector1>(
        state, Hstate,
        [&](const Row& row, const Point3& antenna, bool isReference,
            Matrix13* H) {
          if (isReference)
            return row.residual(antenna, reference, H, Hreference);
          const double value = row.residual(antenna, target, H, Htarget);
          if (Htarget) *Htarget *= -1.0;
          return value;
        });
  }
};

}  // namespace gtsam::gnss
