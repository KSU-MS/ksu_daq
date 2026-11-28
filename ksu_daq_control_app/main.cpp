// ksu_daq_control: the car computer's controller. Sends the VCU a torque ceiling
// (pi_torque_command) on the DAQ bus at a fixed rate and follows the VCU's view of it
// (vcu_pi_status). A process of its own, apart from the logger, so a stuck logger can't
// starve it (kms-vcu docs/pi-supervisor.md).
//
// For now the controller is the simplest one that exercises the whole path: a fixed ceiling,
// asking for control throughout. The default, 240 Nm, is the VCU's own MAX_TORQUE_LIMIT_NM,
// so it takes no torque away. A real controller (kms-vcu lib/vcu_control, or kmslap's) would
// work from the status the reader keeps and go in the control loop.
#include "ksu_daq/comms/socket_can.hpp"
#include "ksu_daq/control/pi_command.hpp"
#include "ksu_daq/core/signals.hpp"

#include <spdlog/spdlog.h>

#include <getopt.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <cstring>
#include <ctime>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

namespace {

using ksu_daq::comms::CanFrame;
using ksu_daq::comms::SocketCanReader;
using ksu_daq::comms::SocketCanSender;
using namespace ksu_daq::control;

struct Options {
  std::string interface = "can0";
  double ceiling_nm = 240;
  bool engage = true;
  unsigned rate_hz = 100;
  int rt_priority = 0;
  std::chrono::seconds stats_interval{60};
};

void usage(const char* program, std::ostream& out) {
  out << "Usage: " << program << " [options]\n"
      << "\n"
      << "  -c, --can-interface NAME   the DAQ bus (default can0)\n"
      << "      --ceiling NM           torque ceiling to send (default 240, the VCU's maximum)\n"
      << "      --no-engage            send frames without asking for control\n"
      << "      --rate HZ              frames per second (default 100; the VCU falls back after 30 ms)\n"
      << "      --rt-priority N        run the control loop SCHED_FIFO at this priority (1-99)\n"
      << "  -s, --stats-interval SEC   seconds between log lines with counts (default 60, 0 = off)\n"
      << "  -h, --help                 show this help\n";
}

template <typename T>
bool parse(const char* text, T& out) {
  const std::string_view view(text);
  const auto [end, err] = std::from_chars(view.data(), view.data() + view.size(), out);
  return err == std::errc() && end == view.data() + view.size();
}

enum Long { Ceiling = 1000, NoEngage, Rate, RtPriority };

std::optional<Options> parse_options(int argc, char** argv, int& exit_code) {
  static const option options[] = {
    {"can-interface", required_argument, nullptr, 'c'},
    {"ceiling", required_argument, nullptr, Ceiling},
    {"no-engage", no_argument, nullptr, NoEngage},
    {"rate", required_argument, nullptr, Rate},
    {"rt-priority", required_argument, nullptr, RtPriority},
    {"stats-interval", required_argument, nullptr, 's'},
    {"help", no_argument, nullptr, 'h'},
    {nullptr, 0, nullptr, 0},
  };
  const auto fail = [&](const std::string& message) {
    std::cerr << argv[0] << ": " << message << "\n";
    exit_code = 2;
    return std::nullopt;
  };

  Options o;
  int opt = 0;
  while ((opt = getopt_long(argc, argv, "c:s:h", options, nullptr)) != -1) {
    switch (opt) {
      case 'c':
        o.interface = optarg;
        break;
      case Ceiling:
        if (!parse(optarg, o.ceiling_nm) || o.ceiling_nm < 0 || o.ceiling_nm > 6553.5) {
          return fail("--ceiling takes newton-meters, 0 to 6553.5");
        }
        break;
      case NoEngage:
        o.engage = false;
        break;
      case Rate:
        if (!parse(optarg, o.rate_hz) || o.rate_hz < 1 || o.rate_hz > 1000) {
          return fail("--rate takes 1 to 1000 Hz");
        }
        break;
      case RtPriority:
        if (!parse(optarg, o.rt_priority) || o.rt_priority < 1 || o.rt_priority > 99) {
          return fail("--rt-priority takes 1 to 99");
        }
        break;
      case 's': {
        unsigned seconds = 0;
        if (!parse(optarg, seconds) || seconds > 86400) {
          return fail("--stats-interval takes a whole number of seconds");
        }
        o.stats_interval = std::chrono::seconds(seconds);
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
  return o;
}

int64_t monotonic_ns() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return int64_t{ts.tv_sec} * 1'000'000'000 + ts.tv_nsec;
}

timespec to_timespec(int64_t ns) {
  return {static_cast<time_t>(ns / 1'000'000'000), static_cast<long>(ns % 1'000'000'000)};
}

}  // namespace

int main(int argc, char** argv) {
  ksu_daq::core::block_shutdown_signals();

  int exit_code = 0;
  const auto options = parse_options(argc, argv, exit_code);
  if (!options) {
    return exit_code;
  }
  const Options o = *options;
  spdlog::info("ksu_daq_control on {}: ceiling {} Nm, {}, {} Hz", o.interface, o.ceiling_nm,
               o.engage ? "asking for control" : "not asking for control", o.rate_hz);

  if (o.rt_priority > 0 && mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    spdlog::warn("can't lock memory ({}): page faults may delay the control loop", std::strerror(errno));
  }

  // The latest vcu_pi_status, its 8 bytes as one word, so the control loop could read it
  // without a lock
  std::atomic<uint64_t> status_raw{0};
  std::atomic<uint64_t> status_frames{0};
  SocketCanReader reader(o.interface, [&](const CanFrame& frame) {
    if (!frame.extended && frame.id == vcu_pi_status_id() && frame.len == 8) {
      uint64_t raw = 0;
      std::memcpy(&raw, frame.data.data(), sizeof(raw));
      status_raw.store(raw, std::memory_order_release);
      status_frames.fetch_add(1, std::memory_order_release);
    }
  });

  SocketCanSender sender(o.interface);
  std::atomic<int> sched_error{-1};  // -1 until the loop has set itself up
  std::atomic<int64_t> max_late_ns{0};
  std::atomic<uint64_t> overruns{0};

  std::jthread control([&](std::stop_token stop) {
    if (o.rt_priority > 0) {
      sched_param param{};
      param.sched_priority = o.rt_priority;
      sched_error.store(pthread_setschedparam(pthread_self(), SCHED_FIFO, &param));
    } else {
      sched_error.store(0);
    }

    const int64_t period = 1'000'000'000 / o.rate_hz;
    uint8_t counter = 0;
    const auto send = [&](bool engage) {
      const auto data = pi_torque_command(o.ceiling_nm, engage, counter);
      // Only a frame that went out moves the counter on, so the VCU sees it step by 1
      if (sender.send(pi_torque_command_id(), false, data.data(), data.size())) {
        ++counter;
      }
    };

    int64_t next = monotonic_ns();
    const auto wait_for_period = [&] {
      next += period;
      const timespec wake = to_timespec(next);
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wake, nullptr);

      const int64_t late = monotonic_ns() - next;
      if (late > max_late_ns.load(std::memory_order_relaxed)) {
        max_late_ns.store(late, std::memory_order_relaxed);
      }
      if (late > period) {
        // Missed whole periods: start again from now rather than sending a burst
        overruns.fetch_add(1, std::memory_order_relaxed);
        next = monotonic_ns();
      }
    };

    while (!stop.stop_requested()) {
      wait_for_period();
      send(o.engage);
    }
    // Hand control back by saying so for a moment (the VCU's status then says why it took
    // over), rather than by going silent
    for (unsigned i = 0; i < std::max(1u, o.rate_hz / 10); ++i) {
      wait_for_period();
      send(false);
    }
  });

  reader.start();

  while (sched_error.load() < 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (sched_error.load() != 0) {
    spdlog::warn("can't run the control loop SCHED_FIFO {} ({}): running it as an ordinary thread", o.rt_priority,
                 std::strerror(sched_error.load()));
  } else if (o.rt_priority > 0) {
    spdlog::info("control loop SCHED_FIFO {}", o.rt_priority);
  }

  // Watch the VCU's side and the counts; nothing here can hold up the control loop
  std::optional<VcuPiStatus> shown;
  uint64_t frames_seen = 0, failed_seen = 0;
  bool sending = true;
  auto quiet_since = std::chrono::steady_clock::now();
  bool quiet_warned = false;
  auto next_stats = std::chrono::steady_clock::now() + o.stats_interval;
  int sig = 0;
  while ((sig = ksu_daq::core::wait_for_shutdown_signal(std::chrono::milliseconds(100))) == 0) {
    const auto now = std::chrono::steady_clock::now();

    const uint64_t frames = status_frames.load(std::memory_order_acquire);
    if (frames != frames_seen) {
      frames_seen = frames;
      quiet_since = now;
      quiet_warned = false;
      const uint64_t raw = status_raw.load(std::memory_order_acquire);
      VcuPiStatus status;
      if (unpack_vcu_pi_status(reinterpret_cast<const uint8_t*>(&raw), 8, status) &&
          (!shown || status.pi_in_control != shown->pi_in_control || status.reason != shown->reason)) {
        if (status.pi_in_control) {
          spdlog::info("VCU: the Pi is in control, ceiling {:.1f} Nm", status.ceiling_nm);
        } else {
          spdlog::info("VCU: local control ({}), {} frames rejected", vcu_pi_reason_name(status.reason),
                       status.rejected_frames);
        }
        shown = status;
      }
    } else if (!quiet_warned && now - quiet_since > std::chrono::seconds(1)) {
      spdlog::warn("{}: no vcu_pi_status for a second; is the VCU on this bus?", o.interface);
      quiet_warned = true;
      shown.reset();
    }

    if (sending && sender.failed() != failed_seen) {
      spdlog::warn("{}: can't send ({})", o.interface, std::strerror(sender.last_error()));
      sending = false;
    } else if (!sending && sender.last_error() == 0) {
      spdlog::info("{}: sending again, {} frames not sent", o.interface, sender.failed() - failed_seen);
      sending = true;
    }
    if (sending) {
      failed_seen = sender.failed();
    }

    if (o.stats_interval.count() > 0 && now >= next_stats) {
      next_stats = now + o.stats_interval;
      spdlog::info("{}: {} sent, {} not sent, {} vcu_pi_status; loop up to {:.2f} ms late, {} overruns", o.interface,
                   sender.sent(), sender.failed(), frames, static_cast<double>(max_late_ns.exchange(0)) / 1e6,
                   overruns.load());
    }
  }

  spdlog::info("{}: stopping", strsignal(sig));
  control.request_stop();
  control.join();
  reader.stop();
  return 0;
}
