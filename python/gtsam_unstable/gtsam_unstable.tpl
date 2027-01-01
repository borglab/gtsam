/**
 * @file  gtsam.cpp
 * @brief   The auto-generated wrapper C++ source code.
 * @author  Duy-Nguyen Ta, Fan Jiang, Matthew Sklar
 * @date  Aug. 18, 2020
 *
 * ** THIS FILE IS AUTO-GENERATED, DO NOT MODIFY! **
 */

#include <pybind11/eigen.h>
#include <pybind11/stl_bind.h>
#include <pybind11/stl.h>
#include <pybind11/pybind11.h>
#include <pybind11/operators.h>
#include <pybind11/functional.h>
#include <pybind11/iostream.h>
#include "python/gtsam/optional_jacobian_pybind.h"
// Python only saves to text. With serialization.h, Boost would also compile
// each exported class for XML and binary archives.
#include "gtsam/base/textSerialization.h"
#include "gtsam/base/utilities.h"  // for RedirectCout.
#include "python/gtsam/noise_model_serialization.h"

// These are the included headers listed in `gtsam_unstable.i`
{includes}
#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/export.hpp>
#include <gtsam/linear/NoiseModel.h>
#endif

{boost_class_export}

#if GTSAM_ENABLE_BOOST_SERIALIZATION
// Instantiate exports for the noise models serialized by unstable factors.
// Keep these dependencies synchronized with the serializable noise models in
// gtsam/linear/linear.i so unstable factors can serialize their polymorphic
// SharedNoiseModel members.
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::Gaussian)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::Diagonal)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::Constrained)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::Isotropic)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::Unit)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::Robust)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::Null)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::Fair)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::Huber)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::Cauchy)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::Tukey)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::Welsch)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::GemanMcClure)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::TruncatedLeastSquares)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::DCS)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::L2WithDeadZone)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::AsymmetricTukey)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::AsymmetricCauchy)
BOOST_CLASS_EXPORT_IMPLEMENT(gtsam::noiseModel::mEstimator::Custom)
#endif

#include "python/gtsam_unstable/preamble.h"

using namespace std;

namespace py = pybind11;

{submodules}

{declaration_module_def} {{
{wrapped_declarations}
}}

{binding_module_def} {{
{wrapped_bindings}

#include "python/gtsam_unstable/specializations/gtsam_unstable.h"
}}

{module_def} {{
    m_.doc() = "pybind11 wrapper of {module_name}";

    // Note here we need to import the dependent library
    py::module::import("gtsam");

{module_init}

}}
