// ksu_daq_models from Python: the same code the car computer runs, for kmslap
// (python-data-analysis) to call beside its own Python versions.
//
//   import ksu_daq_models as m
//   params = m.VehicleParams.load("vehicle_params/rwd_emrax.toml")
//   loads = m.estimate_wheel_loads(m.WheelLoadParams.from_params(params), vx, ax, ay)
#include "ksu_daq/models/vehicle_params.hpp"
#include "ksu_daq/models/wheel_loads.hpp"

#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/string.h>

#include <stdexcept>

namespace nb = nanobind;
using namespace ksu_daq::models;

NB_MODULE(ksu_daq_models, m) {
  m.doc() = "ksu_daq's vehicle models and estimators (the car computer's C++)";

  nb::class_<Param>(m, "Param")
    .def_ro("value", &Param::value)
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
    .def("__getitem__", [](const VehicleParams& p, const std::string& name) {
      const Param* param = p.find(name);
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
}
