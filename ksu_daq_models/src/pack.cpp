#include "ksu_daq/models/pack.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace ksu_daq::models {

namespace {

// numpy.interp, exactly: linear between breakpoints, the end values outside them
double interp(double x, const std::vector<double>& xp, const std::vector<double>& fp) {
  if (x <= xp.front()) {
    return fp.front();
  }
  if (x >= xp.back()) {
    return fp.back();
  }
  const auto j = static_cast<size_t>(std::upper_bound(xp.begin(), xp.end(), x) - xp.begin()) - 1;
  const double slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
  return slope * (x - xp[j]) + fp[j];
}

}  // namespace

std::optional<PackParams> PackParams::from(const VehicleParams& params, std::string& error) {
  PackParams p;
  const std::pair<const char*, double*> scalars[] = {
    {"series", &p.series},
    {"parallel", &p.parallel},
    {"capacity_ah", &p.capacity_ah},
    {"cell_resistance", &p.cell_resistance},
    {"resistance_temp_coeff", &p.resistance_temp_coeff},
    {"v_cell_min", &p.v_cell_min},
    {"v_cell_max", &p.v_cell_max},
    {"discharge_continuous_a", &p.discharge_continuous_a},
    {"charge_continuous_a", &p.charge_continuous_a},
    {"charge_peak_a", &p.charge_peak_a},
    {"charge_peak_s", &p.charge_peak_s},
    {"charge_peak_recovery", &p.charge_peak_recovery},
    {"thermal_mass", &p.thermal_mass},
    {"h_a", &p.h_a},
    {"ambient_c", &p.ambient_c},
  };
  std::string missing;
  const auto lack = [&](const std::string& name) { missing += missing.empty() ? name : ", " + name; };
  for (const auto& [name, field] : scalars) {
    if (const Param* param = params.find("pack", name)) {
      *field = param->value;
    } else {
      lack(std::string("pack.") + name);
    }
  }
  for (const auto& [name, field] : {std::pair{"soc_breakpoints", &p.soc_breakpoints}, std::pair{"ocv_v", &p.ocv_v}}) {
    const Param* param = params.find("pack", name);
    if (param != nullptr && param->values.size() >= 2) {
      *field = param->values;
    } else {
      lack(std::string("pack.") + name);
    }
  }
  if (const Param* param = params.find("car", "regen_coulombic_eff")) {
    p.coulombic_eff = param->value;
  } else {
    lack("car.regen_coulombic_eff");
  }
  if (missing.empty() && p.soc_breakpoints.size() != p.ocv_v.size()) {
    error = "pack.soc_breakpoints and pack.ocv_v differ in length";
    return std::nullopt;
  }
  if (!missing.empty()) {
    error = "missing " + missing;
    return std::nullopt;
  }
  return p;
}

double pack_ocv(const PackParams& p, double soc) {
  return p.series * interp(std::clamp(soc, 0.0, 1.0), p.soc_breakpoints, p.ocv_v);
}

double pack_resistance(const PackParams& p, double temp_c) {
  return (p.cell_resistance * p.series / p.parallel) * std::exp(-p.resistance_temp_coeff * (temp_c - 25));
}

PackOperatingPoint pack_solve_at(const PackParams& p, double soc, double temp_c, double power_w, bool charge_peak) {
  const double v_oc = pack_ocv(p, soc);
  const double r = pack_resistance(p, temp_c);
  double current = 0;
  if (power_w > 0) {
    const double limit =
      std::min(p.discharge_continuous_a * p.parallel, std::max((v_oc - p.series * p.v_cell_min) / r, 0.0));
    const double disc = v_oc * v_oc - 4 * r * power_w;
    current = disc >= 0 ? (v_oc - std::sqrt(disc)) / (2 * r) : v_oc / (2 * r);
    current = std::min(current, limit);
  } else if (power_w < 0) {
    const double charge = (charge_peak ? p.charge_peak_a : p.charge_continuous_a) * p.parallel;
    const double floor = std::max(-charge, std::min(0.0, (v_oc - p.series * p.v_cell_max) / r));
    current = std::max((v_oc - std::sqrt(v_oc * v_oc - 4 * r * power_w)) / (2 * r), floor);
  }
  return {v_oc - current * r, current};
}

PackState pack_step(const PackParams& p, const PackState& s, double current_a, double dt) {
  PackState next;
  next.soc = s.soc - (current_a < 0 ? current_a * p.coulombic_eff : current_a) * dt / (p.capacity_ah * 3600);
  next.temp_c = s.temp_c +
                dt * (current_a * current_a * pack_resistance(p, s.temp_c) - p.h_a * (s.temp_c - p.ambient_c)) /
                  p.thermal_mass;
  const bool above_continuous = current_a < -p.charge_continuous_a * p.parallel;
  next.charge_peak_used = std::clamp(s.charge_peak_used + dt * (above_continuous ? 1.0 : -p.charge_peak_recovery),
                                     0.0, p.charge_peak_s + 0.1);
  return next;
}

}  // namespace ksu_daq::models
