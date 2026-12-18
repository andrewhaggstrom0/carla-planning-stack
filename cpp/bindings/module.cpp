#include <pybind11/pybind11.h>

#include "carla_plan/geometry.hpp"

namespace py = pybind11;

PYBIND11_MODULE(_core, m) {
  m.doc() = "carla_plan C++ core (planning + control)";
  m.def("wrap_angle", &carla_plan::wrap_angle, py::arg("angle"),
        "Wrap an angle in radians to [-pi, pi).");
}
