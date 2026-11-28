#include "ksu_daq/core/args.hpp"

#include <getopt.h>

#include <charconv>
#include <iostream>
#include <limits>
#include <string_view>

namespace ksu_daq::core {

namespace {

void usage(const char* program, std::ostream& out) {
  out << "Usage: " << program << " [options]\n"
      << "\n"
      << "  -c, --can-interface NAME   SocketCAN interface to read (repeatable; default can0)\n"
      << "  -r, --recordings DIR       where MCAP files go (default ./recordings)\n"
      << "      --no-record            don't record until /ksu_daq/start_recording is called\n"
      << "      --rotate-mib N         start a new file past N MiB (default 1024)\n"
      << "      --host ADDR            Foxglove server address (default 0.0.0.0)\n"
      << "  -p, --port PORT            Foxglove server port (default 8765)\n"
      << "  -s, --stats-interval SEC   seconds between log lines with counts (default 60, 0 = off)\n"
      << "      --chrony-sock PATH     send the VectorNav's time (vectornav_time frames) to chrony\n"
      << "      --vectornav-epoch E    what vectornav_time counts from: unix (default) or gps\n"
      << "  -h, --help                 show this help\n";
}

template <typename T>
bool parse_number(const char* text, T max, T& out) {
  const std::string_view view(text);
  uint64_t value = 0;
  const auto [end, err] = std::from_chars(view.data(), view.data() + view.size(), value);
  if (err != std::errc() || end != view.data() + view.size() || value > static_cast<uint64_t>(max)) {
    return false;
  }
  out = static_cast<T>(value);
  return true;
}

enum Long { NoRecord = 1000, RotateMib, Host, ChronySock, VectornavEpoch };

}  // namespace

std::optional<Args> parse_args(int argc, char** argv, int& exit_code) {
  static const option options[] = {
    {"can-interface", required_argument, nullptr, 'c'},
    {"recordings", required_argument, nullptr, 'r'},
    {"no-record", no_argument, nullptr, NoRecord},
    {"rotate-mib", required_argument, nullptr, RotateMib},
    {"host", required_argument, nullptr, Host},
    {"port", required_argument, nullptr, 'p'},
    {"stats-interval", required_argument, nullptr, 's'},
    {"chrony-sock", required_argument, nullptr, ChronySock},
    {"vectornav-epoch", required_argument, nullptr, VectornavEpoch},
    {"help", no_argument, nullptr, 'h'},
    {nullptr, 0, nullptr, 0},
  };

  const auto fail = [&](const std::string& message) {
    std::cerr << argv[0] << ": " << message << "\n";
    exit_code = 2;
    return std::nullopt;
  };

  Args args;
  optind = 1;
  int opt = 0;
  while ((opt = getopt_long(argc, argv, "c:r:p:s:h", options, nullptr)) != -1) {
    switch (opt) {
      case 'c':
        args.can_interfaces.emplace_back(optarg);
        break;
      case 'r':
        args.recordings_dir = optarg;
        break;
      case NoRecord:
        args.record = false;
        break;
      case RotateMib: {
        uint64_t mib = 0;
        if (!parse_number<uint64_t>(optarg, uint64_t{1} << 30, mib) || mib == 0) {
          return fail("--rotate-mib takes a positive whole number");
        }
        args.rotate_bytes = mib << 20;
        break;
      }
      case ChronySock:
        args.chrony_sock = optarg;
        break;
      case VectornavEpoch:
        if (std::string_view(optarg) != "unix" && std::string_view(optarg) != "gps") {
          return fail("--vectornav-epoch takes unix or gps");
        }
        args.vectornav_gps_epoch = std::string_view(optarg) == "gps";
        break;
      case Host:
        args.host = optarg;
        break;
      case 'p':
        if (!parse_number<uint16_t>(optarg, std::numeric_limits<uint16_t>::max(), args.port)) {
          return fail("--port takes a port number");
        }
        break;
      case 's': {
        uint32_t seconds = 0;
        if (!parse_number<uint32_t>(optarg, 86400, seconds)) {
          return fail("--stats-interval takes a whole number of seconds");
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
    return fail(std::string("unexpected argument '") + argv[optind] + "'");
  }
  if (args.can_interfaces.empty()) {
    args.can_interfaces.emplace_back("can0");
  }
  return args;
}

}  // namespace ksu_daq::core
