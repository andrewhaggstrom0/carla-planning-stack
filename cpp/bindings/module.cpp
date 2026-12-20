#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <limits>

#include "carla_plan/control.hpp"
#include "carla_plan/frenet_planner.hpp"
#include "carla_plan/geometry.hpp"
#include "carla_plan/trajectory_selection.hpp"
#include "carla_plan/mpc.hpp"
#include "carla_plan/path_smoothing.hpp"
#include "carla_plan/reference_path.hpp"
#include "carla_plan/speed_profile.hpp"
#include "carla_plan/idm.hpp"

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

  using carla_plan::LongitudinalPid;
  using carla_plan::PidGains;
  using carla_plan::StanleyController;
  using carla_plan::StanleyGains;
  using carla_plan::StanleyOutput;
  using carla_plan::VehicleParams;

  py::class_<VehicleParams>(m, "VehicleParams")
      .def(py::init([](double wheelbase, double max_steer) {
             return VehicleParams{wheelbase, max_steer};
           }),
           py::arg("wheelbase") = 2.875, py::arg("max_steer") = 1.22)
      .def_readwrite("wheelbase", &VehicleParams::wheelbase)
      .def_readwrite("max_steer", &VehicleParams::max_steer);

  py::class_<StanleyGains>(m, "StanleyGains")
      .def(py::init([](double k, double k_soft) { return StanleyGains{k, k_soft}; }),
           py::arg("k") = 1.0, py::arg("k_soft") = 1.0)
      .def_readwrite("k", &StanleyGains::k)
      .def_readwrite("k_soft", &StanleyGains::k_soft);

  py::class_<StanleyOutput>(m, "StanleyOutput")
      .def_readonly("steer", &StanleyOutput::steer)
      .def_readonly("delta", &StanleyOutput::delta)
      .def_readonly("cte", &StanleyOutput::cte)
      .def_readonly("heading_err", &StanleyOutput::heading_err)
      .def_readonly("s", &StanleyOutput::s);

  py::class_<StanleyController>(m, "StanleyController")
      .def(py::init<VehicleParams, StanleyGains>(), py::arg("vehicle"), py::arg("gains"))
      .def("compute", &StanleyController::compute, py::arg("path"), py::arg("front_x"),
           py::arg("front_y"), py::arg("yaw"), py::arg("v"), py::arg("s_lo"), py::arg("s_hi"));

  py::class_<PidGains>(m, "PidGains")
      .def(py::init([](double kp, double ki, double kff, double i_max) {
             return PidGains{kp, ki, kff, i_max};
           }),
           py::arg("kp") = 0.5, py::arg("ki") = 0.1, py::arg("kff") = 0.15, py::arg("i_max") = 0.5)
      .def_readwrite("kp", &PidGains::kp)
      .def_readwrite("ki", &PidGains::ki)
      .def_readwrite("kff", &PidGains::kff)
      .def_readwrite("i_max", &PidGains::i_max);

  py::class_<LongitudinalPid>(m, "LongitudinalPid")
      .def(py::init<PidGains>(), py::arg("gains"))
      .def("step", &LongitudinalPid::step, py::arg("v_ref"), py::arg("a_ref"), py::arg("v"),
           py::arg("dt"))
      .def("reset", &LongitudinalPid::reset)
      .def_property_readonly("integral", &LongitudinalPid::integral);

  using carla_plan::MpcController;
  using carla_plan::MpcOutput;
  using carla_plan::MpcParams;

  py::class_<MpcParams>(m, "MpcParams")
      .def(py::init<>())
      .def_readwrite("horizon", &MpcParams::horizon)
      .def_readwrite("dt", &MpcParams::dt)
      .def_readwrite("ctrl_dt", &MpcParams::ctrl_dt)
      .def_readwrite("q_ey", &MpcParams::q_ey)
      .def_readwrite("q_epsi", &MpcParams::q_epsi)
      .def_readwrite("q_terminal", &MpcParams::q_terminal)
      .def_readwrite("r_delta", &MpcParams::r_delta)
      .def_readwrite("r_rate", &MpcParams::r_rate)
      .def_readwrite("max_steer_rate", &MpcParams::max_steer_rate)
      .def_readwrite("v_min", &MpcParams::v_min)
      .def_readwrite("understeer_gain", &MpcParams::understeer_gain);

  py::class_<MpcOutput>(m, "MpcOutput")
      .def_readonly("steer", &MpcOutput::steer)
      .def_readonly("delta", &MpcOutput::delta)
      .def_readonly("ey", &MpcOutput::ey)
      .def_readonly("epsi", &MpcOutput::epsi)
      .def_readonly("s", &MpcOutput::s)
      .def_readonly("solved", &MpcOutput::solved)
      .def_readonly("solve_ms", &MpcOutput::solve_ms)
      .def_readonly("deltas", &MpcOutput::deltas)
      .def_readonly("pred_ey", &MpcOutput::pred_ey);

  py::class_<MpcController>(m, "MpcController")
      .def(py::init<VehicleParams, MpcParams>(), py::arg("vehicle"), py::arg("params"))
      .def("compute", &MpcController::compute, py::arg("path"), py::arg("profile"),
           py::arg("rear_x"), py::arg("rear_y"), py::arg("yaw"), py::arg("v"), py::arg("s_lo"),
           py::arg("s_hi"))
      .def("reset", &MpcController::reset);

#include "planner_bindings.inc"
}
