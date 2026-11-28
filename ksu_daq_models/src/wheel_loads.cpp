#include "ksu_daq/models/wheel_loads.hpp"

#include <algorithm>
#include <utility>

namespace ksu_daq::models {

namespace {

constexpr double kG = 9.81;  // kmslap's G
constexpr double kMinLoad = 50.0;

}  // namespace

std::optional<WheelLoadParams> WheelLoadParams::from(const VehicleParams& params, std::string& error) {
  WheelLoadParams p;
  const std::pair<const char*, double*> fields[] = {
    {"mass", &p.mass},
    {"cg_height", &p.cg_height},
    {"wheelbase", &p.wheelbase},
    {"front_weight", &p.front_weight},
    {"track_front", &p.track_front},
    {"track_rear", &p.track_rear},
    {"roll_stiffness_front", &p.roll_stiffness_front},
    {"rho", &p.rho},
    {"cla", &p.cla},
    {"aero_front", &p.aero_front},
  };
  std::string missing;
  for (const auto& [name, field] : fields) {
    if (const Param* param = params.find(name)) {
      *field = param->value;
    } else {
      missing += missing.empty() ? name : std::string(", ") + name;
    }
  }
  if (!missing.empty()) {
    error = "missing " + missing;
    return std::nullopt;
  }
  return p;
}

std::array<double, 4> estimate_wheel_loads(const WheelLoadParams& p, double vx, double ax, double ay) {
  const double down = 0.5 * p.rho * vx * vx * p.cla;
  const double longitudinal = p.mass * ax * p.cg_height / p.wheelbase;
  const double front = p.mass * kG * p.front_weight - longitudinal + down * p.aero_front;
  const double rear = p.mass * kG * (1 - p.front_weight) + longitudinal + down * (1 - p.aero_front);
  const double lateral = p.mass * ay * p.cg_height;
  const double d_front = p.roll_stiffness_front * lateral / p.track_front;
  const double d_rear = (1 - p.roll_stiffness_front) * lateral / p.track_rear;
  return {std::max(front / 2 - d_front, kMinLoad), std::max(front / 2 + d_front, kMinLoad),
          std::max(rear / 2 - d_rear, kMinLoad), std::max(rear / 2 + d_rear, kMinLoad)};
}

}  // namespace ksu_daq::models
