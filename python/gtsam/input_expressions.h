#pragma once

#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Cal3Fisheye.h>
#include <gtsam/geometry/Cal3Unified.h>
#include <gtsam/geometry/Cal3f.h>
#include <gtsam/nonlinear/ExpressionInputFactor.h>
#include <gtsam/slam/expressions.h>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace gtsam::python {
namespace py = pybind11;

template <class T>
void inputType(py::module_& m, py::class_<FactorInput>& input,
               const char* name) {
  using E = Expression<T>;
  py::class_<E>(m, name)
      .def(py::init<const Key&>())
      .def_static("constant", [](const T& value) { return E(value); });
  input.def(py::init<const E&>());
  py::implicitly_convertible<E, FactorInput>();
}

inline void bindInputExpressions(py::module_& parent) {
  auto m = parent.def_submodule("expressions");
  auto input = py::class_<FactorInput>(m, "FactorInput");
  inputType<Cal3_S2>(m, input, "Cal3_S2");
  inputType<Cal3f>(m, input, "Cal3f");
  inputType<Cal3DS2>(m, input, "Cal3DS2");
  inputType<Cal3Bundler>(m, input, "Cal3Bundler");
  inputType<Cal3Fisheye>(m, input, "Cal3Fisheye");
  inputType<Cal3Unified>(m, input, "Cal3Unified");
  inputType<Pose3>(m, input, "Pose3");
  inputType<Rot3>(m, input, "Rot3");
  inputType<Vector3>(m, input, "Vector3");
  inputType<double>(m, input, "Scalar");
  inputType<Vector2>(m, input, "Vector2");
  inputType<Vector6>(m, input, "Vector6");
  m.def("logmap",
        [](const Pose3_& a, const Pose3_& b) { return logmap(a, b); });
  m.def("tail2", [](const Vector6_& v) { return segment<4, 2>(v); });
  m.def("tail2", [](const Vector3_& v) { return segment<1, 2>(v); });
  m.def("scale", [](const Double_& s, const Vector2_& v) { return s * v; });
  m.def("pose", [](const Rot3_& r, const Vector3_& t) {
    return Pose3_(Pose3::Create, r, t);
  });
  m.def("rotation", [](const Pose3_& x) { return rotation(x); });
  m.def("compose",
        [](const Pose3_& a, const Pose3_& b) { return compose(a, b); });
  m.def("compose",
        [](const Rot3_& a, const Rot3_& b) { return compose(a, b); });
  m.def("transformFrom",
        [](const Pose3_& x, const Vector3_& p) { return transformFrom(x, p); });
  m.def("rotate",
        [](const Rot3_& r, const Vector3_& v) { return rotate(r, v); });
  m.def("unrotate",
        [](const Rot3_& r, const Vector3_& v) { return unrotate(r, v); });
  m.def("cross",
        [](const Vector3_& a, const Vector3_& b) { return cross(a, b); });
  m.def("add",
        [](const Vector3_& a, const Vector3_& b) -> Vector3_ { return a + b; });
  m.def("scale", [](const Double_& s, const Vector3_& v) { return s * v; });
  m.def("bind",
        [](const NonlinearFactor::shared_ptr& factor,
           const FactorInputs& inputs) -> NonlinearFactor::shared_ptr {
          if (!factor) throw std::invalid_argument("Missing factor");
          if (inputs.empty()) return factor;
          return std::make_shared<ExpressionInputFactor<NonlinearFactor>>(
              factor, inputs);
        });
}
}  // namespace gtsam::python
