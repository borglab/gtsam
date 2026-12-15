/* Please refer to:
 * https://pybind11.readthedocs.io/en/stable/advanced/cast/stl.html
 * These are required to save one copy operation on Python calls.
 */

py::reinterpret_borrow<py::class_<
    gtsam::GnssPartialAmbiguityParams,
    std::shared_ptr<gtsam::GnssPartialAmbiguityParams>>>(
    m_.attr("GnssPartialAmbiguityParams"))
    .def_readwrite("ratioThresholdFn",
                   &gtsam::GnssPartialAmbiguityParams::ratioThresholdFn);

