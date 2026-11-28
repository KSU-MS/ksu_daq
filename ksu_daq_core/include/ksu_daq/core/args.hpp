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

  // Set the clock from the VectorNav: its vectornav_time frames go to chrony at this socket
  std::string chrony_sock;
  // What vectornav_time counts from: the Unix epoch (UTC), or the GPS epoch (1980-01-06, no
  // leap seconds)
  bool vectornav_gps_epoch = false;
};

// Parses the command line; prints usage or an error and returns nothing when the program
// should exit instead (exit_code says how).
std::optional<Args> parse_args(int argc, char** argv, int& exit_code);

}  // namespace ksu_daq::core
