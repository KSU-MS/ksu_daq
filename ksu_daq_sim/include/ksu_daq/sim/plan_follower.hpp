#pragma once

// A driver for the virtual car that laps a racing line: kmslap's PathFollower (python-data-
// analysis kmslap/driving/follower.py) following a lap plan kmslap exports (kmslap
// export-plan: plans/<track>_<vehicle>.csv and .json). The plan's steer, body slip and yaw
// rate are the feedforward; speed-scheduled LQR on the path errors corrects the steering;
// speed is the plan's acceleration plus a PI, turned into pedal and brake from the car's
// mass, drag and gearing, lifting as the rear slides. Called at 100 Hz, as kmslap does.

#include "ksu_daq/models/vehicle_params.hpp"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace ksu_daq::sim {

struct Plan {
  std::vector<double> s, x, y, heading, k, v, a_target, steer_ff, beta_ff, yaw_ff;
  double length = 0;  // of the closed loop
  double lap_time = 0;
  // follower gains (the plan's follower.gains). lateral: "lqr" (the speed-scheduled LQR below)
  // or "pid" (k_lateral, k_heading, k_yaw), each with the plan's feedforward and the integral
  std::string lateral = "lqr";
  double k_lateral = 0.08, k_heading = 1.0, k_yaw = 0.06;
  double k_lateral_i = 0.05, speed_preview = 0.3, speed_kp = 2, speed_ki = 1, accel_max = 6, brake_max = 16;
  double peak_torque = 230, max_steering_wheel = 2.0943951023931953, slide_lo = 0.12217304763960307,
         slide_hi = 0.20943951023931956;
  // the LQR's gains [speed][ay fraction][e_lat, e_lat_rate, e_head, yaw error], and the
  // lateral acceleration the tires give at each speed
  std::vector<double> lqr_speeds, lqr_fracs, ay_peak_speeds, ay_peak;
  std::vector<std::vector<std::array<double, 4>>> lqr;

  // json_path is the plan's .json; the .csv beside it has the line
  static std::optional<Plan> load(const std::string& json_path, std::string& error);
};

struct DriverObs {
  double X, Y, psi, vx, vy, r, ay;
};

struct DriverCommand {
  double pedal = 0;           // 0..1
  double brake = 0;           // 0..1
  double steering_wheel = 0;  // rad, + left
};

class PlanFollower {
 public:
  // Nothing, and the missing names in error, unless params has the car's mass, geometry,
  // gearing, aero and brakes
  static std::optional<PlanFollower> create(Plan plan, const models::VehicleParams& params, std::string& error);

  DriverCommand operator()(double t, const DriverObs& obs);

  const Plan& plan() const { return plan_; }
  size_t index() const { return i_; }
  double lateral_error() const { return e_lat_; }
  int laps_done() const { return laps_done_; }
  const std::vector<double>& lap_times() const { return lap_times_; }

 private:
  struct Car {
    double mass, front_weight, wheelbase, steer_ratio, tire_radius, final_drive, driveline_eff, max_brake_torque,
      rho, cda, cla, crr;
  };
  PlanFollower(Plan plan, Car car) : plan_(std::move(plan)), car_(car) {}
  size_t ahead(size_t i, double dist) const;

  Plan plan_;
  Car car_;
  size_t i_ = 0;
  double integral_ = 0, lat_integral_ = 0, e_lat_ = 0;
  std::optional<double> t_last_;
  int laps_done_ = 0;
  std::vector<double> lap_times_;
};

}  // namespace ksu_daq::sim
