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

#include <algorithm>
#include <array>
#include <vector>

namespace gtsam::gnss {

/// Compare the satellite position and the fixed base range.
inline bool sameModel(const SingleDifference& a, const SingleDifference& b,
                      double tol) {
  return traits<Point3>::Equals(a.satelliteAtRover, b.satelliteAtRover, tol) &&
         traits<double>::Equals(a.baseRange, b.baseRange, tol);
}

/// Phase predictions also depend on the signal wavelength.
inline bool sameModel(const CycleAmbiguity<SingleDifference>& a,
                      const CycleAmbiguity<SingleDifference>& b, double tol) {
  return sameModel(a.range, b.range, tol) &&
         traits<double>::Equals(a.wavelength, b.wavelength, tol);
}

#if GTSAM_ENABLE_BOOST_SERIALIZATION
/// Save the prepared geometry without the raw base observations.
template <class Archive>
void serialize(Archive& ar, SingleDifference& model, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("satelliteAtRover", model.satelliteAtRover);
  ar& make_nvp("baseRange", model.baseRange);
}

/// Save the phase geometry and its ambiguity scale.
template <class Archive>
void serialize(Archive& ar, CycleAmbiguity<SingleDifference>& model,
               unsigned int) {
  ar& boost::serialization::make_nvp("range", model.range);
  ar& boost::serialization::make_nvp("wavelength", model.wavelength);
  if constexpr (Archive::is_loading::value) checkedWavelength(model.wavelength);
}
#endif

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

  // The joint noise model accounts for the target variances.
  bool sameRows(const DifferencedRows& other, double tol) const {
    return sameObservation(reference_, other.reference_, tol) &&
           std::equal(targets_.begin(), targets_.end(), other.targets_.begin(),
                      other.targets_.end(), [tol](const Row& a, const Row& b) {
                        return sameObservation(a, b, tol);
                      });
  }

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
  template <class Archive>
  void serializeRows(Archive& ar) {
    ar& BOOST_SERIALIZATION_NVP(reference_);
    ar& BOOST_SERIALIZATION_NVP(targets_);
  }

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

 protected:
  DifferencedMeasurementFactor() = default;

  DifferencedMeasurementFactor(const SharedNoiseModel& noise,
                               const std::array<Key, 3>& keys,
                               const Row& reference, const Row& target,
                               const Receiver& receiver = {})
      : Base(noise, keys, receiver) {
    this->reference_ = reference;
    this->targets_.push_back(target);
  }

  double wavelength() const { return this->reference_.model.wavelength; }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive>
  void serializeFields(Archive& ar) {
    this->serializeRows(ar);
    if constexpr (Archive::is_loading::value) {
      if (this->targets_.size() != 1 ||
          this->targets_.front().model.wavelength != wavelength())
        throw std::invalid_argument("DD phase requires one target with the "
                                    "same wavelength as the reference");
    }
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
