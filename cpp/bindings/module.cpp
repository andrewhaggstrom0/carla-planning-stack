#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <limits>

#include "carla_plan/geometry.hpp"
#include "carla_plan/path_smoothing.hpp"
#include "carla_plan/reference_path.hpp"

namespace py = pybind11;
using carla_plan::Frenet;
using carla_plan::ReferencePath;

PYBIND11_MODULE(_core, m) {
  m.doc() = "carla_plan C++ core (planning + control)";
  const double inf = std::numeric_limits<double>::infinity();

  m.def("wrap_angle", &carla_plan::wrap_angle, py::arg("angle"),
        "Wrap an angle in radians to [-pi, pi).");

  m.def("resample_polyline", &carla_plan::resample_polyline, py::arg("xs"), py::arg("ys"), py::arg("step"));
  m.def("smooth_polyline", &carla_plan::smooth_polyline, py::arg("xs"), py::arg("ys"),
        py::arg("smoothing_length"), py::arg("step") = 1.0);

  py::class_<Frenet>(m, "Frenet")
      .def_readonly("s", &Frenet::s)
      .def_readonly("d", &Frenet::d)
      .def("__repr__", [](const Frenet& f) {
        return "Frenet(s=" + std::to_string(f.s) + ", d=" + std::to_string(f.d) + ")";
      });

  py::class_<ReferencePath>(m, "ReferencePath")
      .def(py::init<const std::vector<double>&, const std::vector<double>&>(),
           py::arg("xs"), py::arg("ys"))
      .def_property_readonly("length", &ReferencePath::length)
      .def("position", &ReferencePath::position, py::arg("s"))
      .def("tangent", &ReferencePath::tangent, py::arg("s"))
      .def("normal", &ReferencePath::normal, py::arg("s"))
      .def("heading", &ReferencePath::heading, py::arg("s"))
      .def("curvature", &ReferencePath::curvature, py::arg("s"))
      .def("s_knots", &ReferencePath::s_knots)
      .def("project", &ReferencePath::project, py::arg("x"), py::arg("y"),
           py::arg("s_lo") = 0.0, py::arg("s_hi") = inf)
      .def("to_frenet", &ReferencePath::to_frenet, py::arg("x"), py::arg("y"),
           py::arg("s_lo") = 0.0, py::arg("s_hi") = inf)
      .def("to_cartesian", &ReferencePath::to_cartesian, py::arg("s"), py::arg("d"));
}
