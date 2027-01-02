// Classes that take and return Eigen types. test_pybind_eigen.py compiles this
// file twice, with the casters of pybind11 and with those of pybind_eigen.h.

#include <pybind11/pybind11.h>

#ifdef GTWRAP_TEST_DIRECT
#include "pybind_eigen.h"
#else
#include <pybind11/eigen.h>
#define GTWRAP_DIRECT_EIGEN_CASTER(...) static_assert(true, "")
#endif

constexpr int kAny = Eigen::Dynamic;
using Vector1 = Eigen::Matrix<double, 1, 1>;
using Matrix23 = Eigen::Matrix<double, 2, 3>;
using MatrixX3 = Eigen::Matrix<double, kAny, 3>;
using Matrix3X = Eigen::Matrix<double, 3, kAny>;
using RowMajor23 = Eigen::Matrix<double, 2, 3, Eigen::RowMajor>;
using RowMajorXX = Eigen::Matrix<double, kAny, kAny, Eigen::RowMajor>;

GTWRAP_DIRECT_EIGEN_CASTER(Vector1);
GTWRAP_DIRECT_EIGEN_CASTER(Eigen::Vector3d);
GTWRAP_DIRECT_EIGEN_CASTER(Eigen::VectorXd);
GTWRAP_DIRECT_EIGEN_CASTER(Eigen::RowVector3d);
GTWRAP_DIRECT_EIGEN_CASTER(Eigen::RowVectorXd);
GTWRAP_DIRECT_EIGEN_CASTER(Eigen::Matrix<double, 3, 3>);
GTWRAP_DIRECT_EIGEN_CASTER(Matrix23);
GTWRAP_DIRECT_EIGEN_CASTER(Eigen::MatrixXd);
GTWRAP_DIRECT_EIGEN_CASTER(MatrixX3);
GTWRAP_DIRECT_EIGEN_CASTER(Matrix3X);
GTWRAP_DIRECT_EIGEN_CASTER(RowMajor23);
GTWRAP_DIRECT_EIGEN_CASTER(RowMajorXX);

namespace py = pybind11;

template <typename Type>
struct Holder {
  explicit Holder(const Type& value) : value(value) {}
  Type value;
};

template <typename Type>
void bind(py::module_& m, const char* name) {
  using Self = Holder<Type>;
  const auto internal = py::return_value_policy::reference_internal;
  py::class_<Self>(m, name, py::module_local())
      .def(py::init<const Type&>())
      .def_static(
          "no_convert", [](const Type& value) { return Self(value); },
          py::arg("value").noconvert())
      .def("value", [](const Self& self) { return self.value; })
      .def("const_value",
           [](const Self& self) -> const Type { return self.value; })
      .def("reference", [](Self& self) -> Type& { return self.value; })
      .def("const_reference",
           [](const Self& self) -> const Type& { return self.value; })
      .def(
          "view", [](Self& self) -> Type& { return self.value; }, internal)
      .def(
          "const_view",
          [](const Self& self) -> const Type& { return self.value; }, internal)
      .def(
          "pointer", [](Self& self) { return &self.value; }, internal)
      .def("new_pointer", [](const Self& self) { return new Type(self.value); })
      .def_readwrite("member", &Self::value);
}

PYBIND11_MODULE(GTWRAP_TEST_MODULE, m) {
  bind<Vector1>(m, "Vector1");
  bind<Eigen::Vector3d>(m, "Vector3");
  bind<Eigen::VectorXd>(m, "VectorX");
  bind<Eigen::RowVector3d>(m, "RowVector3");
  bind<Eigen::RowVectorXd>(m, "RowVectorX");
  bind<Eigen::Matrix3d>(m, "Matrix3");
  bind<Matrix23>(m, "Matrix23");
  bind<Eigen::MatrixXd>(m, "MatrixXX");
  bind<MatrixX3>(m, "MatrixX3");
  bind<Matrix3X>(m, "Matrix3X");
  bind<RowMajor23>(m, "RowMajor23");
  bind<RowMajorXX>(m, "RowMajorXX");
  bind<Eigen::Vector3f>(m, "Vector3f");  // not in the list above

  using Matrix = Eigen::MatrixXd;
  using Box = Holder<Matrix>;
  m.def("move_reference", [](Box& box) -> Matrix& { return box.value; },
        py::return_value_policy::move);
  m.def("move_pointer", [](Box& box) { return &box.value; },
        py::return_value_policy::move);
  m.def("take_reference", [](const Box& box) -> Matrix& {
    return *new Matrix(box.value);
  }, py::return_value_policy::take_ownership);

#ifdef GTWRAP_TEST_DIRECT
  // From now on, NumPy can't keep the object that a view belongs to.
  m.def("break_views", []() {
    py::detail::npy_api::get().PyArray_SetBaseObject_ = [](PyObject*,
                                                           PyObject* base) {
      Py_DECREF(base);
      PyErr_SetString(PyExc_ValueError, "no base");
      return -1;
    };
  });
#endif

  // The first overload that fits has to be the same one.
  m.def("overload", [](const Eigen::Vector3d&) { return "Vector3"; });
  m.def("overload", [](const Eigen::VectorXd&) { return "VectorX"; });
  m.def("overload", [](const Eigen::Matrix3d&) { return "Matrix3"; });
  m.def("overload", [](const Eigen::MatrixXd&) { return "MatrixXX"; });
}
