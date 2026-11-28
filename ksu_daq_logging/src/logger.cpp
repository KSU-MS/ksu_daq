#include "ksu_daq/logging/logger.hpp"

#include <spdlog/spdlog.h>

#include <google/protobuf/descriptor.pb.h>

#include <ctime>
#include <sstream>

namespace ksu_daq::logging {

namespace {

constexpr auto kPollInterval = std::chrono::milliseconds(100);
// A clock change bigger than this (chrony stepping to GPS time) starts a new file
constexpr int64_t kClockStepNs = 1'000'000'000;

int64_t clock_ns(clockid_t clock) {
  timespec ts{};
  clock_gettime(clock, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

std::string json_string(std::string_view text) {
  std::string out = "\"";
  for (char c : text) {
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out + "\"";
}

std::vector<std::byte> bytes(const std::string& text) {
  const auto* data = reinterpret_cast<const std::byte*>(text.data());
  return {data, data + text.size()};
}

void respond(foxglove::ServiceResponder&& responder, bool success, const std::string& message) {
  std::move(responder).respondOk(
    bytes("{\"success\": " + std::string(success ? "true" : "false") + ", \"message\": " + json_string(message) + "}"));
}

constexpr std::string_view kStatusSchema = R"({
  "type": "object",
  "properties": {
    "recording": {"type": "boolean"},
    "file": {"type": "string"},
    "file_bytes": {"type": "integer"},
    "messages_logged": {"type": "integer"},
    "queue_drops": {"type": "integer"},
    "clients": {"type": "integer"}
  },
  "additionalProperties": {"type": "integer"}
})";

}  // namespace

std::unique_ptr<Logger> Logger::create(LoggerOptions options, StatusSource status_source) {
  std::unique_ptr<Logger> logger(new Logger(std::move(options), std::move(status_source)));
  if (!logger->init()) {
    return nullptr;
  }
  return logger;
}

Logger::Logger(LoggerOptions options, StatusSource status_source)
    : options_(std::move(options)),
      status_source_(std::move(status_source)),
      queue_(options_.queue_capacity),
      recorder_(options_.recordings_dir, options_.metadata, options_.attachments) {}

Logger::~Logger() { stop(); }

bool Logger::init() {
  // The whole schema file is every channel's schema, as the Python logger has it
  google::protobuf::FileDescriptorSet set;
  options_.schema->CopyTo(set.add_file());
  schema_data_ = set.SerializeAsString();

  for (int i = 0; i < options_.schema->message_type_count(); ++i) {
    const auto* message = options_.schema->message_type(i);
    foxglove::Schema schema;
    schema.name = std::string(message->full_name());
    schema.encoding = "protobuf";
    schema.data = reinterpret_cast<const std::byte*>(schema_data_.data());
    schema.data_len = schema_data_.size();
    auto channel = foxglove::RawChannel::create(std::string(message->name()) + "_data", "protobuf", std::move(schema));
    if (!channel.has_value()) {
      spdlog::error("channel for {}: {}", message->name(), foxglove::strerror(channel.error()));
      return false;
    }
    channel_of_[message] = static_cast<uint32_t>(channels_.size());
    channels_.push_back(std::move(channel.value()));
  }

  foxglove::Schema status_schema;
  status_schema.name = "ksu_daq.Status";
  status_schema.encoding = "jsonschema";
  status_schema.data = reinterpret_cast<const std::byte*>(kStatusSchema.data());
  status_schema.data_len = kStatusSchema.size();
  auto status = foxglove::RawChannel::create("/ksu_daq/status", "json", std::move(status_schema));
  if (status.has_value()) {
    status_channel_.emplace(std::move(status.value()));
  }

  foxglove::WebSocketServerOptions server_options = {};
  server_options.name = "ksu_daq";
  server_options.host = options_.host;
  server_options.port = options_.port;
  server_options.capabilities = foxglove::WebSocketServerCapabilities::Services;
  server_options.supported_encodings = {"json"};
  auto server = foxglove::WebSocketServer::create(std::move(server_options));
  if (!server.has_value()) {
    spdlog::error("Foxglove server on {}:{}: {}", options_.host, options_.port, foxglove::strerror(server.error()));
    return false;
  }
  server_.emplace(std::move(server.value()));
  spdlog::info("Foxglove server on {}:{}, {} channels", options_.host, options_.port, channels_.size());

  if (!add_service("/ksu_daq/start_recording", Command::Start) ||
      !add_service("/ksu_daq/stop_recording", Command::Stop) || !add_service("/ksu_daq/rotate", Command::Rotate)) {
    return false;
  }

  if (options_.record_on_start) {
    recorder_.start();
  } else {
    spdlog::info("not recording until /ksu_daq/start_recording is called");
  }

  clock_offset_ns_ = clock_ns(CLOCK_REALTIME) - clock_ns(CLOCK_MONOTONIC);
  thread_ = std::jthread([this](std::stop_token stop) { run(stop); });
  return true;
}

bool Logger::add_service(const std::string& name, Command command) {
  // The handler only queues the request: the logger thread owns the recording, and answers
  // once it has acted
  auto& handler = handlers_.emplace_back(std::make_unique<foxglove::ServiceHandler>(
    [this, command](const foxglove::ServiceRequest&, foxglove::ServiceResponder&& responder) {
      std::lock_guard lock(pending_mutex_);
      pending_.push_back({command, std::move(responder)});
    }));
  foxglove::ServiceSchema schema{"std_srvs/Trigger"};
  auto service = foxglove::Service::create(name, schema, *handler);
  if (!service.has_value()) {
    spdlog::error("service {}: {}", name, foxglove::strerror(service.error()));
    return false;
  }
  if (const auto err = server_->addService(std::move(service.value())); err != foxglove::FoxgloveError::Ok) {
    spdlog::error("service {}: {}", name, foxglove::strerror(err));
    return false;
  }
  return true;
}

bool Logger::log(const google::protobuf::Message& message, uint64_t log_time) {
  const auto it = channel_of_.find(message.GetDescriptor());
  if (it == channel_of_.end()) {
    return false;
  }
  Record record{it->second, log_time, {}};
  if (!message.SerializeToString(&record.data)) {
    return false;
  }
  return queue_.push(std::move(record));
}

void Logger::run(std::stop_token stop) {
  std::vector<Record> batch;
  auto next_tick = std::chrono::steady_clock::now() + options_.flush_interval;

  const auto log_batch = [&] {
    for (const auto& record : batch) {
      channels_[record.channel].log(reinterpret_cast<const std::byte*>(record.data.data()), record.data.size(),
                                    record.log_time);
    }
    logged_ += batch.size();
  };

  while (!stop.stop_requested()) {
    queue_.pop_all(batch, kPollInterval);
    log_batch();

    std::vector<Pending> pending;
    {
      std::lock_guard lock(pending_mutex_);
      pending.swap(pending_);
    }
    for (auto& p : pending) {
      execute(p.command, std::move(p.responder));
    }

    if (std::chrono::steady_clock::now() >= next_tick) {
      tick();
      next_tick += options_.flush_interval;
    }
  }

  // The producers have stopped: whatever they queued still goes into the file
  do {
    queue_.pop_all(batch, std::chrono::milliseconds(0));
    log_batch();
  } while (!batch.empty());
  recorder_.stop();
}

void Logger::tick() {
  recorder_.flush();

  const int64_t offset = clock_ns(CLOCK_REALTIME) - clock_ns(CLOCK_MONOTONIC);
  if (std::abs(offset - clock_offset_ns_) > kClockStepNs) {
    spdlog::info("the clock moved by {:.1f} s", static_cast<double>(offset - clock_offset_ns_) / 1e9);
    clock_offset_ns_ = offset;
    if (recorder_.recording()) {
      recorder_.start();  // a new file, named and timed from the new clock
    }
  }

  if (recorder_.recording() && recorder_.bytes() >= options_.rotate_bytes) {
    recorder_.start();
  }

  publish_status();
}

void Logger::execute(Command command, std::optional<foxglove::ServiceResponder> responder) {
  bool ok = true;
  std::string message;
  switch (command) {
    case Command::Start:
      if (recorder_.recording()) {
        message = "already recording to " + recorder_.path().string();
      } else {
        ok = recorder_.start();
        message = ok ? "recording to " + recorder_.path().string() : "can't open a recording; see the journal";
      }
      break;
    case Command::Stop:
      if (recorder_.recording()) {
        const auto path = recorder_.path().string();
        recorder_.stop();
        message = "stopped; closed " + path;
      } else {
        message = "not recording";
      }
      break;
    case Command::Rotate:
      if (recorder_.recording()) {
        const auto old = recorder_.path().string();
        ok = recorder_.start();
        message = ok ? "closed " + old + ", recording to " + recorder_.path().string()
                     : "closed " + old + "; can't open the next file";
      } else {
        ok = false;
        message = "not recording";
      }
      break;
  }
  publish_status();
  if (responder) {
    respond(std::move(*responder), ok, message);
  }
}

void Logger::publish_status() {
  if (!status_channel_) {
    return;
  }
  std::ostringstream json;
  json << "{\"recording\": " << (recorder_.recording() ? "true" : "false")
       << ", \"file\": " << json_string(recorder_.recording() ? recorder_.path().string() : "")
       << ", \"file_bytes\": " << (recorder_.recording() ? recorder_.bytes() : 0) << ", \"messages_logged\": " << logged_
       << ", \"queue_drops\": " << queue_.drops() << ", \"clients\": " << (server_ ? server_->clientCount() : 0);
  if (status_source_) {
    for (const auto& [name, value] : status_source_()) {
      json << ", " << json_string(name) << ": " << value;
    }
  }
  json << "}";
  const std::string text = json.str();
  status_channel_->log(reinterpret_cast<const std::byte*>(text.data()), text.size(),
                       static_cast<uint64_t>(clock_ns(CLOCK_REALTIME)));
}

void Logger::stop() {
  if (thread_.joinable()) {
    thread_.request_stop();
    thread_.join();
  }
  if (server_) {
    server_->stop();
    server_.reset();
  }
}

}  // namespace ksu_daq::logging
