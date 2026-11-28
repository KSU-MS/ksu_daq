// ksu_daq: the car computer's logger. For now it reads the CAN interfaces and reports frame
// counts; decoding, recording and the live view come next.
#include "ksu_daq/comms/socket_can.hpp"
#include "ksu_daq/core/args.hpp"
#include "ksu_daq/core/signals.hpp"

#include <spdlog/spdlog.h>

#include <csignal>
#include <cstring>
#include <memory>
#include <vector>

namespace {

void log_stats(const std::vector<std::unique_ptr<ksu_daq::comms::SocketCanReader>>& readers,
               std::vector<ksu_daq::comms::SocketCanStats>& last, std::chrono::seconds interval) {
  for (size_t i = 0; i < readers.size(); ++i) {
    const auto now = readers[i]->stats();
    const double rate = static_cast<double>(now.frames - last[i].frames) / static_cast<double>(interval.count());
    spdlog::info("{}: {:.0f} frames/s, {} frames, {} dropped by the kernel, {} reopens", readers[i]->interface(), rate,
                 now.frames, now.kernel_drops, now.reopens);
    last[i] = now;
  }
}

}  // namespace

int main(int argc, char** argv) {
  // Before any thread starts, so that only the main loop below ever sees them
  ksu_daq::core::block_shutdown_signals();

  int exit_code = 0;
  const auto args = ksu_daq::core::parse_args(argc, argv, exit_code);
  if (!args) {
    return exit_code;
  }

  std::vector<std::unique_ptr<ksu_daq::comms::SocketCanReader>> readers;
  for (const auto& name : args->can_interfaces) {
    readers.push_back(std::make_unique<ksu_daq::comms::SocketCanReader>(name, [](const ksu_daq::comms::CanFrame&) {}));
    readers.back()->start();
  }

  std::vector<ksu_daq::comms::SocketCanStats> last(readers.size());
  const auto tick = args->stats_interval.count() > 0 ? std::chrono::milliseconds(args->stats_interval)
                                                      : std::chrono::milliseconds(1000);
  int sig = 0;
  while ((sig = ksu_daq::core::wait_for_shutdown_signal(tick)) == 0) {
    if (args->stats_interval.count() > 0) {
      log_stats(readers, last, args->stats_interval);
    }
  }

  spdlog::info("{}: stopping", strsignal(sig));
  for (auto& reader : readers) {
    reader->stop();
  }
  return 0;
}
