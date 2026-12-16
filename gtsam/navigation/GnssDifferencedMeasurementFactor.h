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

#include <gtsam/navigation/GnssMeasurementFactor.h>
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

  // The same row loop writes unwhitened errors or an augmented system.
  template <bool Derivatives, class Evaluate, class Write>
  void differences(const State& state, Evaluate evaluate, Write write,
                   Matrix* Hstate = nullptr) const {
    if (!this->noiseModel_)
      throw std::logic_error("Missing DD reference satellite");
    typename Receiver::Frame frame;
    const Point3 antenna = receiver_(state, Derivatives ? &frame : nullptr);
    Matrix13 Href, Htarget;
    const double reference =
        evaluate(reference_, antenna, true, Derivatives ? &Href : nullptr);
    const auto n = static_cast<Eigen::Index>(targets_.size());
    for (Eigen::Index i = 0; i < n; ++i) {
      write(i, reference - evaluate(targets_[i], antenna, false,
                                    Derivatives ? &Htarget : nullptr));
      if constexpr (Derivatives) {
        receiver_.project(Href - Htarget, frame, [&](const auto& row) {
          Hstate->template block<1, traits<State>::dimension>(i, 0) = row;
        });
      }
    }
  }

  template <class Output, class Evaluate>
  Output errors(const State& state, Matrix* Hstate, Evaluate evaluate) const {
    const auto n = static_cast<Eigen::Index>(targets_.size());
    Output result(n);
    const auto write = [&](Eigen::Index i, double value) { result(i) = value; };
    if (Hstate) {
      Hstate->resize(n, traits<State>::dimension);
      differences<true>(state, evaluate, write, Hstate);
    } else {
      differences<false>(state, evaluate, write);
    }
    return result;
  }

  template <class Evaluate>
  void fillRows(const State& state, Matrix& Ab, Evaluate evaluate) const {
    differences<true>(
        state, evaluate,
        [&](Eigen::Index i, double value) { Ab(i, Ab.cols() - 1) = -value; },
        &Ab);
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
    if (Hreference) *Hreference = Matrix1::Constant(wavelength());
    if (Htarget) *Htarget = Matrix1::Constant(-wavelength());
    return this->template errors<Vector1>(state, Hstate,
                                          phase(reference, target));
  }

  /// Compute the phase cost without projecting either satellite gradient.
  double error(const Values& values) const override {
    return scalarError(
        *this, values,
        [&](const State& state, double reference, double target) {
          return evaluateError(state, reference, target, nullptr, nullptr,
                               nullptr)[0];
        },
        std::make_index_sequence<Base::N>{});
  }

  /// Write both constant ambiguity columns beside the receiver derivative.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    using Linear = FixedJacobianFactor<1, traits<State>::dimension, 1, 1>;
    return linearizeGaussian<Linear, Base>(
        *this, values, this->targets_.size(),
        [&](const State& state, Matrix& Ab) {
          constexpr int width = traits<State>::dimension;
          Ab(0, width) = wavelength();
          Ab(0, width + 1) = -wavelength();
          this->fillRows(state, Ab,
                         phase(values.at<double>(this->keys_[1]),
                               values.at<double>(this->keys_[2])));
        });
  }

 private:
  static auto phase(double reference, double target) {
    return [reference, target](const Row& row, const Point3& antenna,
                               bool isReference, Matrix13* H) {
      return row.residual(antenna, isReference ? reference : target, H);
    };
  }
};

}  // namespace gtsam::gnss
