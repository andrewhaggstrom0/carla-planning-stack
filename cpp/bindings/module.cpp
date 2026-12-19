#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <limits>

#include "carla_plan/geometry.hpp"
#include "carla_plan/path_smoothing.hpp"
#include "carla_plan/reference_path.hpp"
#include "carla_plan/speed_profile.hpp"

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

  using carla_plan::SpeedLimits;
  using carla_plan::SpeedProfile;
  py::class_<SpeedLimits>(m, "SpeedLimits")
      .def(py::init([](double v_max, double a_lat_max, double a_accel, double a_decel) {
             return SpeedLimits{v_max, a_lat_max, a_accel, a_decel};
           }),
           py::arg("v_max") = 8.33, py::arg("a_lat_max") = 2.5, py::arg("a_accel") = 1.5,
           py::arg("a_decel") = 3.0)
      .def_readwrite("v_max", &SpeedLimits::v_max)
      .def_readwrite("a_lat_max", &SpeedLimits::a_lat_max)
      .def_readwrite("a_accel", &SpeedLimits::a_accel)
      .def_readwrite("a_decel", &SpeedLimits::a_decel);

  py::class_<SpeedProfile>(m, "SpeedProfile")
      .def(py::init<const ReferencePath&, const SpeedLimits&, double, double, double>(),
           py::arg("path"), py::arg("limits"), py::arg("v_start") = 0.0, py::arg("v_end") = 0.0,
           py::arg("ds") = 0.5)
      .def("speed", &SpeedProfile::speed, py::arg("s"))
      .def("accel", &SpeedProfile::accel, py::arg("s"))
      .def("s_grid", &SpeedProfile::s_grid)
      .def("v_grid", &SpeedProfile::v_grid);
}
