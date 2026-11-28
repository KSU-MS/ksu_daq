#include "ksu_daq/core/args.hpp"

#include <getopt.h>

#include <charconv>
#include <iostream>
#include <string_view>

namespace ksu_daq::core {

namespace {

void usage(const char* program, std::ostream& out) {
  out << "Usage: " << program << " [options]\n"
      << "\n"
      << "  -c, --can-interface NAME   SocketCAN interface to read (repeatable; default can0)\n"
      << "  -s, --stats-interval SEC   seconds between log lines with frame counts (default 10, 0 = off)\n"
      << "  -h, --help                 show this help\n";
}

}  // namespace

std::optional<Args> parse_args(int argc, char** argv, int& exit_code) {
  static const option options[] = {
    {"can-interface", required_argument, nullptr, 'c'},
    {"stats-interval", required_argument, nullptr, 's'},
    {"help", no_argument, nullptr, 'h'},
    {nullptr, 0, nullptr, 0},
  };

  Args args;
  optind = 1;
  int opt = 0;
  while ((opt = getopt_long(argc, argv, "c:s:h", options, nullptr)) != -1) {
    switch (opt) {
      case 'c':
        args.can_interfaces.emplace_back(optarg);
        break;
      case 's': {
        const std::string_view text(optarg);
        long seconds = 0;
        const auto [end, err] = std::from_chars(text.data(), text.data() + text.size(), seconds);
        if (err != std::errc() || end != text.data() + text.size() || seconds < 0) {
          std::cerr << argv[0] << ": --stats-interval takes a whole number of seconds\n";
          exit_code = 2;
          return std::nullopt;
        }
        args.stats_interval = std::chrono::seconds(seconds);
        break;
      }
      case 'h':
        usage(argv[0], std::cout);
        exit_code = 0;
        return std::nullopt;
      default:
        usage(argv[0], std::cerr);
        exit_code = 2;
        return std::nullopt;
    }
  }
  if (optind < argc) {
    std::cerr << argv[0] << ": unexpected argument '" << argv[optind] << "'\n";
    usage(argv[0], std::cerr);
    exit_code = 2;
    return std::nullopt;
  }
  if (args.can_interfaces.empty()) {
    args.can_interfaces.emplace_back("can0");
  }
  return args;
}

}  // namespace ksu_daq::core
