#pragma once

// The accumulator as kmslap models it (python-data-analysis kmslap/car/powertrain.py,
// Pack.solve_at and Pack.step, which match its double-track sim's pack tick by tick): series x
// parallel identical cells, each an open-circuit voltage OCV(SOC) behind a resistance that
// falls with temperature; one lumped thermal mass; the BMS's voltage and current limits.
// Checked against vectors kmslap exports.
//
// A placeholder until the BMS's logs calibrate it: the OCV curve isn't measured, R is a
// datasheet upper bound, and there's no polarization (RC) or hysteresis, so a real pack's
// voltage relaxes after a load step where this one jumps.

#include "ksu_daq/models/vehicle_params.hpp"

#include <optional>
#include <string>
#include <vector>

namespace ksu_daq::models {

struct PackParams {
  double series = 0;
  double parallel = 0;
  double capacity_ah = 0;               // the pack's
  std::vector<double> soc_breakpoints;  // of ocv_v
  std::vector<double> ocv_v;            // one cell's, linear between breakpoints
  double cell_resistance = 0;           // ohm at 25 C
  double resistance_temp_coeff = 0;     // 1/K: R(T) = R25 exp(-coeff (T - 25))
  double v_cell_min = 0;                // loaded cell voltage the BMS holds, discharging
  double v_cell_max = 0;                // ... charging
  double discharge_continuous_a = 0;    // per cell
  double charge_continuous_a = 0;       // per cell
  double charge_peak_a = 0;             // per cell, for charge_peak_s
  double charge_peak_s = 0;
  double charge_peak_recovery = 0;  // peak seconds regained per second below the continuous
  double thermal_mass = 0;          // J/K
  double h_a = 0;                   // W/K to ambient
  double ambient_c = 0;
  double coulombic_eff = 0;  // charge stored / charge pushed in (car.regen_coulombic_eff)

  // Nothing, and the missing names in error, unless params has them all
  static std::optional<PackParams> from(const VehicleParams& params, std::string& error);
};

// The pack's open-circuit voltage at soc (clamped to 0-1)
double pack_ocv(const PackParams& p, double soc);
// The pack's resistance at temp_c
double pack_resistance(const PackParams& p, double temp_c);

struct PackOperatingPoint {
  double bus_v = 0;
  double current_a = 0;  // + discharging
};

// Terminal voltage and current for power_w at the terminals (+ out of the pack), within the
// BMS's limits: past one the pack delivers or takes less (bus_v * current_a says how much).
// charge_peak: the charge peak current is still available (PackState::charge_peak_used is
// under charge_peak_s)
PackOperatingPoint pack_solve_at(const PackParams& p, double soc, double temp_c, double power_w, bool charge_peak);

struct PackState {
  double soc = 1;
  double temp_c = 25;
  double charge_peak_used = 0;  // s of the charge peak spent
};

// One explicit Euler step of dt seconds at current_a (+ discharging); soc isn't clamped
PackState pack_step(const PackParams& p, const PackState& s, double current_a, double dt);

}  // namespace ksu_daq::models
