#include "ksu_daq/models/vehicle_params.hpp"

#include <toml++/toml.hpp>

#include <sstream>

namespace ksu_daq::models {

namespace {

std::string describe(const toml::parse_error& e) {
  std::ostringstream out;
  out << e.description() << " (line " << e.source().begin.line << ")";
  return out.str();
}

}  // namespace

// Fills a VehicleParams from a parsed file
struct VehicleParamsReader {
  static std::optional<VehicleParams> read(const toml::table& root, std::string& error) {
    if (root["schema"].value<int64_t>() != 1) {
      error = "not a schema 1 vehicle parameter file";
      return std::nullopt;
    }
    VehicleParams out;
    out.vehicle_ = root["vehicle"].value_or(std::string());
    out.generated_by_ = root["generated_by"].value_or(std::string());

    const toml::table* car = root["car"].as_table();
    if (car == nullptr) {
      error = "no [car] tables";
      return std::nullopt;
    }
    for (const auto& [key, node] : *car) {
      const toml::table* entry = node.as_table();
      // Booleans and strings (drivetrain choices) aren't numeric parameters; skip them
      const auto value = entry != nullptr ? (*entry)["value"].value<double>() : std::nullopt;
      if (!value || (*entry)["value"].is_boolean()) {
        continue;
      }
      Param p;
      p.value = *value;
      p.unit = (*entry)["unit"].value_or(std::string());
      p.source = (*entry)["source"].value_or(std::string());
      p.note = (*entry)["note"].value_or(std::string());
      out.params_.emplace(std::string(key.str()), std::move(p));
    }
    return out;
  }
};

std::optional<VehicleParams> VehicleParams::load(const std::string& path, std::string& error) {
  try {
    auto params = VehicleParamsReader::read(toml::parse_file(path), error);
    if (!params) {
      error = path + ": " + error;
    }
    return params;
  } catch (const toml::parse_error& e) {
    error = path + ": " + describe(e);
    return std::nullopt;
  }
}

std::optional<VehicleParams> VehicleParams::parse(const std::string& text, std::string& error) {
  try {
    return VehicleParamsReader::read(toml::parse(text), error);
  } catch (const toml::parse_error& e) {
    error = describe(e);
    return std::nullopt;
  }
}

const Param* VehicleParams::find(const std::string& name) const {
  const auto it = params_.find(name);
  return it != params_.end() ? &it->second : nullptr;
}

}  // namespace ksu_daq::models
