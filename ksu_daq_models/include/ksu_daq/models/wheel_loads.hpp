#pragma once

// Wheel loads from speed and acceleration: static weight, longitudinal load transfer, lateral
// load transfer split by front roll stiffness, and downforce. A port of kmslap's
// TorqueController.estimate_fz (python-data-analysis kmslap/vcu/torque_control.py), checked
// against it by vectors it exports.

#include "ksu_daq/models/vehicle_params.hpp"

#include <array>
#include <optional>
#include <string>

namespace ksu_daq::models {

struct WheelLoadParams {
  double mass = 0;                  // kg, car and driver
  double cg_height = 0;             // m
  double wheelbase = 0;             // m
  double front_weight = 0;          // static fraction on the front axle
  double track_front = 0;           // m
  double track_rear = 0;            // m
  double roll_stiffness_front = 0;  // front share of lateral load transfer
  double rho = 0;                   // air density, kg/m^3
  double cla = 0;                   // lift coefficient * area, m^2 (positive: downforce)
  double aero_front = 0;            // front share of downforce

  // Nothing, and the missing names in error, unless params has them all
  static std::optional<WheelLoadParams> from(const VehicleParams& params, std::string& error);
};

// N on fl, fr, rl, rr, each at least 50 N. vx in m/s, ax and ay in m/s^2 (ay positive to the
// left, loading the right wheels)
std::array<double, 4> estimate_wheel_loads(const WheelLoadParams& p, double vx, double ax, double ay);

}  // namespace ksu_daq::models
