#pragma once

// A vehicle's parameters, as kmslap (python-data-analysis) exports them: one TOML file per
// vehicle, vehicle_params/<vehicle>.toml, a table per kmslap Car field with its value, unit
// and where it comes from. Loaded once at startup; models take typed structs made from it.

#include <map>
#include <optional>
#include <string>

namespace ksu_daq::models {

struct Param {
  double value = 0;
  std::string unit;
  std::string source;  // measured, datasheet, fitted, estimate or placeholder
  std::string note;
};

struct VehicleParamsReader;

class VehicleParams {
 public:
  // Nothing, and why in error, if the file can't be read or isn't schema 1
  static std::optional<VehicleParams> load(const std::string& path, std::string& error);
  static std::optional<VehicleParams> parse(const std::string& toml, std::string& error);

  const std::string& vehicle() const { return vehicle_; }
  const std::string& generated_by() const { return generated_by_; }
  const std::map<std::string, Param>& all() const { return params_; }
  const Param* find(const std::string& name) const;

 private:
  friend struct VehicleParamsReader;

  std::string vehicle_;
  std::string generated_by_;
  std::map<std::string, Param> params_;
};

}  // namespace ksu_daq::models
