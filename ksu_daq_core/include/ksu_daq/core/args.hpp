#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace ksu_daq::core {

struct Args {
  std::vector<std::string> can_interfaces;
  std::filesystem::path recordings_dir = "recordings";
  bool record = true;
  uint64_t rotate_bytes = uint64_t{1} << 30;
  std::string host = "0.0.0.0";
  uint16_t port = 8765;
  std::chrono::seconds stats_interval{60};
};

// Parses the command line; prints usage or an error and returns nothing when the program
// should exit instead (exit_code says how).
std::optional<Args> parse_args(int argc, char** argv, int& exit_code);

}  // namespace ksu_daq::core
