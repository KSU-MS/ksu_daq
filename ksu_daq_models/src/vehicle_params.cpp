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

    if (root["car"].as_table() == nullptr) {
      error = "no [car] tables";
      return std::nullopt;
    }
    // Every table of tables but [sources], which only says what the source names mean
    for (const auto& [section_name, section_node] : root) {
      const toml::table* section = section_node.as_table();
      if (section == nullptr || section_name.str() == "sources") {
        continue;
      }
      for (const auto& [key, node] : *section) {
        const toml::table* entry = node.as_table();
        if (entry == nullptr) {
          continue;
        }
        Param p;
        const toml::node_view<const toml::node> value = (*entry)["value"];
        if (value.is_array()) {
          for (const auto& element : *value.as_array()) {
            const auto number = element.value<double>();
            if (!number || element.is_boolean()) {
              error = std::string(section_name.str()) + "." + std::string(key.str()) + ": not an array of numbers";
              return std::nullopt;
            }
            p.values.push_back(*number);
          }
        } else if (value.is_integer() || value.is_floating_point()) {
          p.value = *value.value<double>();
        } else {
          continue;  // booleans and strings: drivetrain choices, not numbers
        }
        p.unit = (*entry)["unit"].value_or(std::string());
        p.source = (*entry)["source"].value_or(std::string());
        p.note = (*entry)["note"].value_or(std::string());
        out.sections_[std::string(section_name.str())].emplace(std::string(key.str()), std::move(p));
      }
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

const Param* VehicleParams::find(const std::string& section, const std::string& name) const {
  const auto s = sections_.find(section);
  if (s == sections_.end()) {
    return nullptr;
  }
  const auto it = s->second.find(name);
  return it != s->second.end() ? &it->second : nullptr;
}

}  // namespace ksu_daq::models
