// ksu_daq: the car computer's logger. Reads the CAN interfaces, decodes every frame into the
// vehicle's protobuf messages, and logs them to an MCAP recording and the live Foxglove view.
#include "ksu_daq/comms/socket_can.hpp"
#include "ksu_daq/core/args.hpp"
#include "ksu_daq/core/signals.hpp"
#include "ksu_daq/logging/logger.hpp"

#include "ksu_can_decode.hpp"

#include <google/protobuf/descriptor.h>
#include <spdlog/spdlog.h>

#include <atomic>
#include <csignal>
#include <cstring>
#include <memory>
#include <unordered_set>
#include <vector>

#ifndef KSU_VEHICLE
#define KSU_VEHICLE "unknown"
#endif
#ifndef KSU_DAQ_REV
#define KSU_DAQ_REV "unknown"
#endif
#ifndef KSU_DBC_REV
#define KSU_DBC_REV "unknown"
#endif

namespace {

using ksu_daq::comms::CanFrame;
using ksu_daq::comms::SocketCanReader;

// One per CAN interface: its reader thread decodes with its own Decoder and hands each
// message to the logger
struct Bus {
  ksu_can::Decoder decoder;
  std::unordered_set<uint32_t> unknown_ids;  // reader thread only
  std::atomic<uint64_t> unknown{0};
  std::unique_ptr<SocketCanReader> reader;
};

}  // namespace

int main(int argc, char** argv) {
  // Before any thread starts, so that only the main loop below ever sees them
  ksu_daq::core::block_shutdown_signals();

  int exit_code = 0;
  const auto args = ksu_daq::core::parse_args(argc, argv, exit_code);
  if (!args) {
    return exit_code;
  }

  const auto* schema = google::protobuf::DescriptorPool::generated_pool()->FindFileByName("ksu_can.proto");
  if (schema == nullptr) {
    spdlog::critical("ksu_can.proto is not compiled in");
    return 1;
  }
  spdlog::info("ksu_daq {} for vehicle {} (ksu-ms-dbc {}), {} CAN messages", KSU_DAQ_REV, KSU_VEHICLE, KSU_DBC_REV,
               ksu_can::messages().size());

  std::vector<std::unique_ptr<Bus>> buses;
  std::unique_ptr<ksu_daq::logging::Logger> logger;
  for (const auto& name : args->can_interfaces) {
    auto& bus = *buses.emplace_back(std::make_unique<Bus>());
    bus.reader = std::make_unique<SocketCanReader>(name, [&bus, &logger, name](const CanFrame& frame) {
      auto* message = bus.decoder.decode(frame.id, frame.extended, frame.data.data(), frame.len);
      if (message == nullptr) {
        bus.unknown.fetch_add(1, std::memory_order_relaxed);
        const uint32_t key = frame.extended ? (frame.id | 0x80000000u) : frame.id;
        if (bus.unknown_ids.insert(key).second) {
          spdlog::warn("{}: frames with ID 0x{:x}{} aren't in the DBC (or don't decode); counting them", name,
                       frame.id, frame.extended ? " (extended)" : "");
        }
        return;
      }
      logger->log(*message, frame.rx_time_ns);
    });
  }

  ksu_daq::logging::LoggerOptions options;
  options.schema = schema;
  options.recordings_dir = args->recordings_dir;
  options.record_on_start = args->record;
  options.rotate_bytes = args->rotate_bytes;
  options.host = args->host;
  options.port = args->port;
  options.metadata = {{"vehicle", KSU_VEHICLE},
                      {"ksu_daq_revision", KSU_DAQ_REV},
                      {"ksu_ms_dbc_revision", KSU_DBC_REV}};
  options.attachments = {{"car.dbc", "text/plain", ksu_can::dbc_text()},
                         {"ksu_can.proto", "text/plain", ksu_can::proto_text()}};

  // Created after buses is complete: the status source reads it from the logger thread
  logger = ksu_daq::logging::Logger::create(std::move(options), [&buses] {
    std::vector<std::pair<std::string, uint64_t>> counts;
    for (const auto& bus : buses) {
      const auto stats = bus->reader->stats();
      const auto& name = bus->reader->interface();
      counts.emplace_back(name + "_frames", stats.frames);
      counts.emplace_back(name + "_unknown_frames", bus->unknown.load(std::memory_order_relaxed));
      counts.emplace_back(name + "_kernel_drops", stats.kernel_drops);
      counts.emplace_back(name + "_reopens", stats.reopens);
    }
    return counts;
  });
  if (!logger) {
    return 1;
  }

  for (auto& bus : buses) {
    bus->reader->start();
  }

  const auto interval = args->stats_interval;
  std::vector<uint64_t> last(buses.size(), 0);
  int sig = 0;
  while ((sig = ksu_daq::core::wait_for_shutdown_signal(
            interval.count() > 0 ? std::chrono::milliseconds(interval) : std::chrono::milliseconds(1000))) == 0) {
    if (interval.count() == 0) {
      continue;
    }
    for (size_t i = 0; i < buses.size(); ++i) {
      const auto stats = buses[i]->reader->stats();
      spdlog::info("{}: {:.0f} frames/s; {} frames, {} unknown, {} dropped by the kernel", buses[i]->reader->interface(),
                   static_cast<double>(stats.frames - last[i]) / static_cast<double>(interval.count()), stats.frames,
                   buses[i]->unknown.load(), stats.kernel_drops);
      last[i] = stats.frames;
    }
  }

  spdlog::info("{}: stopping", strsignal(sig));
  for (auto& bus : buses) {
    bus->reader->stop();
  }
  logger->stop();  // drains what the readers queued, then closes the recording
  return 0;
}
