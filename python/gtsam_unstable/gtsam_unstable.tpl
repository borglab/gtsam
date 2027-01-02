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
#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <gtsam/linear/NoiseModel.h>
#include "linear_boost_keys.h"
#endif

// These are the included headers listed in `gtsam_unstable.i`
{includes}

{boost_class_export}

#if GTSAM_ENABLE_BOOST_SERIALIZATION
// Unstable factors also need local registrations with static Boost.
#include "linear_boost_implement.h"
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
