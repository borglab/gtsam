/* Please refer to:
 * https://pybind11.readthedocs.io/en/stable/advanced/cast/stl.html
 * These are required to save one copy operation on Python calls.
 */

#include <pybind11/functional.h>
#include "python/gtsam/preamble/arg_policies.h"
