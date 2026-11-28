// ksu_daq_models from Python: the same code the car computer runs, for kmslap
// (python-data-analysis) to call beside its own Python versions.
//
//   import ksu_daq_models as m
//   params = m.VehicleParams.load("vehicle_params/rwd_emrax.toml")
//   loads = m.estimate_wheel_loads(m.WheelLoadParams.from_params(params), vx, ax, ay)
#include "ksu_daq/models/pack.hpp"
#include "ksu_daq/models/vehicle_params.hpp"
#include "ksu_daq/models/wheel_loads.hpp"

#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <stdexcept>

namespace nb = nanobind;
using namespace ksu_daq::models;

NB_MODULE(ksu_daq_models, m) {
  m.doc() = "ksu_daq's vehicle models and estimators (the car computer's C++)";

  nb::class_<Param>(m, "Param")
    .def_ro("value", &Param::value)
    .def_ro("values", &Param::values)
    .def_ro("unit", &Param::unit)
    .def_ro("source", &Param::source)
    .def_ro("note", &Param::note)
    .def("__repr__", [](const Param& p) {
      return "Param(" + std::to_string(p.value) + " " + p.unit + ", " + p.source + ")";
    });

  nb::class_<VehicleParams>(m, "VehicleParams")
    .def_static(
      "load",
      [](const std::string& path) {
        std::string error;
        auto params = VehicleParams::load(path, error);
        if (!params) {
          throw nb::value_error(error.c_str());
        }
        return *params;
      },
      nb::arg("path"))
    .def_prop_ro("vehicle", &VehicleParams::vehicle)
    .def_prop_ro("generated_by", &VehicleParams::generated_by)
    .def("all", &VehicleParams::all)
    // params["mass"] (a car field) or params["pack.series"]
    .def("__getitem__", [](const VehicleParams& p, const std::string& name) {
      const auto dot = name.find('.');
      const Param* param = dot == std::string::npos ? p.find(name) : p.find(name.substr(0, dot), name.substr(dot + 1));
      if (param == nullptr) {
        throw nb::key_error(name.c_str());
      }
      return *param;
    });

  nb::class_<WheelLoadParams>(m, "WheelLoadParams")
    .def_static(
      "from_params",
      [](const VehicleParams& params) {
        std::string error;
        auto p = WheelLoadParams::from(params, error);
        if (!p) {
          throw nb::value_error(error.c_str());
        }
        return *p;
      },
      nb::arg("params"));

  m.def("estimate_wheel_loads", &estimate_wheel_loads, nb::arg("params"), nb::arg("vx"), nb::arg("ax"), nb::arg("ay"),
        "Wheel loads fl, fr, rl, rr (N) from speed (m/s) and accelerations (m/s^2; ay positive left)");

  nb::class_<PackParams>(m, "PackParams")
    .def_static(
      "from_params",
      [](const VehicleParams& params) {
        std::string error;
        auto p = PackParams::from(params, error);
        if (!p) {
          throw nb::value_error(error.c_str());
        }
        return *p;
      },
      nb::arg("params"));

  nb::class_<PackOperatingPoint>(m, "PackOperatingPoint")
    .def_ro("bus_v", &PackOperatingPoint::bus_v)
    .def_ro("current_a", &PackOperatingPoint::current_a);

  nb::class_<PackState>(m, "PackState")
    .def(nb::init<double, double, double>(), nb::arg("soc") = 1.0, nb::arg("temp_c") = 25.0,
         nb::arg("charge_peak_used") = 0.0)
    .def_rw("soc", &PackState::soc)
    .def_rw("temp_c", &PackState::temp_c)
    .def_rw("charge_peak_used", &PackState::charge_peak_used);

  m.def("pack_ocv", &pack_ocv, nb::arg("params"), nb::arg("soc"));
  m.def("pack_resistance", &pack_resistance, nb::arg("params"), nb::arg("temp_c"));
  m.def("pack_solve_at", &pack_solve_at, nb::arg("params"), nb::arg("soc"), nb::arg("temp_c"), nb::arg("power_w"),
        nb::arg("charge_peak"), "Terminal voltage and current (+ discharging) for power_w (+ out of the pack)");
  m.def("pack_step", &pack_step, nb::arg("params"), nb::arg("state"), nb::arg("current_a"), nb::arg("dt"));
}
