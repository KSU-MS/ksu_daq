#pragma once

#include "ksu_daq/logging/queue.hpp"
#include "ksu_daq/logging/recorder.hpp"

#include <foxglove/channel.hpp>
#include <foxglove/service.hpp>
#include <foxglove/websocket.hpp>

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ksu_daq::logging {

struct LoggerOptions {
  // Every message in this file gets a channel, topic <message>_data
  const google::protobuf::FileDescriptor* schema = nullptr;

  std::filesystem::path recordings_dir;
  bool record_on_start = true;
  uint64_t rotate_bytes = uint64_t{1} << 30;
  std::chrono::milliseconds flush_interval{1000};
  size_t queue_capacity = 1 << 16;

  std::string host = "0.0.0.0";
  uint16_t port = 8765;

  std::map<std::string, std::string> metadata;
  std::vector<RecordingAttachment> attachments;
};

// Extra counters for the status topic, read on the logger thread
using StatusSource = std::function<std::vector<std::pair<std::string, uint64_t>>()>;

// The logger thread and what it feeds: a channel per schema message on the default Foxglove
// context, the MCAP recording, the live WebSocket server and its recording services, and a
// /ksu_daq/status topic.
//
// log() is called from the CAN reader threads; it only serializes and queues. Everything
// that can stall (Zstd, the disk, rotating files) happens on the logger thread.
class Logger {
 public:
  static std::unique_ptr<Logger> create(LoggerOptions options, StatusSource status_source);
  ~Logger();  // stop()

  Logger(const Logger&) = delete;
  Logger& operator=(const Logger&) = delete;

  // Thread-safe. False if the message isn't in the schema or the queue is full.
  bool log(const google::protobuf::Message& message, uint64_t log_time);

  // Drains the queue, closes the recording and stops the server. Call after the producers stop.
  void stop();

 private:
  enum class Command { Start, Stop, Rotate };
  struct Pending {
    Command command;
    foxglove::ServiceResponder responder;
  };

  explicit Logger(LoggerOptions options, StatusSource status_source);
  bool init();
  bool add_service(const std::string& name, Command command);
  void run(std::stop_token stop);
  void tick();
  void execute(Command command, std::optional<foxglove::ServiceResponder> responder);
  void publish_status();

  LoggerOptions options_;
  StatusSource status_source_;

  std::string schema_data_;  // the serialized FileDescriptorSet every channel's schema points at
  std::vector<foxglove::RawChannel> channels_;
  std::unordered_map<const google::protobuf::Descriptor*, uint32_t> channel_of_;
  std::optional<foxglove::RawChannel> status_channel_;

  BoundedQueue queue_;
  Recorder recorder_;
  std::optional<foxglove::WebSocketServer> server_;
  std::vector<std::unique_ptr<foxglove::ServiceHandler>> handlers_;  // the server keeps references

  std::mutex pending_mutex_;
  std::vector<Pending> pending_;

  uint64_t logged_ = 0;
  int64_t clock_offset_ns_ = 0;  // realtime - monotonic, to notice the clock being set
  std::jthread thread_;
};

}  // namespace ksu_daq::logging
