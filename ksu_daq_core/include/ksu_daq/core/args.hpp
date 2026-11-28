#pragma once

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace ksu_daq::core {

struct Args {
  std::vector<std::string> can_interfaces;
  std::chrono::seconds stats_interval{10};
};

// Parses the command line; prints usage or an error and returns nothing when the program
// should exit instead (exit_code says how).
std::optional<Args> parse_args(int argc, char** argv, int& exit_code);

}  // namespace ksu_daq::core
