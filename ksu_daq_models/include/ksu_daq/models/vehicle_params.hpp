#pragma once

// A vehicle's parameters, as kmslap (python-data-analysis) exports them: one TOML file per
// vehicle, vehicle_params/<vehicle>.toml, with a table per parameter giving its value, unit
// and where it comes from, in sections: [car.*] (kmslap's Car) and [pack.*] (its Pack).
// Loaded once at startup; models take typed structs made from it.

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace ksu_daq::models {

struct Param {
  double value = 0;            // a number's value (an array's: 0)
  std::vector<double> values;  // an array's elements
  std::string unit;
  std::string source;  // measured, datasheet, fitted, estimate, placeholder, rule, standard, config, numerical
  std::string note;
};

struct VehicleParamsReader;

class VehicleParams {
 public:
  using Section = std::map<std::string, Param>;

  // Nothing, and why in error, if the file can't be read or isn't schema 1
  static std::optional<VehicleParams> load(const std::string& path, std::string& error);
  static std::optional<VehicleParams> parse(const std::string& toml, std::string& error);

  const std::string& vehicle() const { return vehicle_; }
  const std::string& generated_by() const { return generated_by_; }
  // Every section's numbers and arrays (booleans and strings, the drivetrain choices, are
  // left out)
  const std::map<std::string, Section>& all() const { return sections_; }
  const Param* find(const std::string& section, const std::string& name) const;
  const Param* find(const std::string& name) const { return find("car", name); }

 private:
  friend struct VehicleParamsReader;

  std::string vehicle_;
  std::string generated_by_;
  std::map<std::string, Section> sections_;
};

}  // namespace ksu_daq::models
