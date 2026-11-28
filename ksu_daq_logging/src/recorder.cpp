#include "ksu_daq/logging/recorder.hpp"

#include <spdlog/spdlog.h>

#include <chrono>
#include <ctime>
#include <system_error>

namespace ksu_daq::logging {

namespace {

uint64_t now_ns() {
  return static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count());
}

std::filesystem::path new_file(const std::filesystem::path& dir) {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char stamp[32];
  std::strftime(stamp, sizeof(stamp), "%m_%d_%Y_%H_%M_%S", &local);

  auto path = dir / (std::string(stamp) + ".mcap");
  // Two files in the same second (a rotation right after a start)
  for (int i = 1; std::filesystem::exists(path); ++i) {
    path = dir / (std::string(stamp) + "_" + std::to_string(i) + ".mcap");
  }
  return path;
}

}  // namespace

Recorder::Recorder(std::filesystem::path dir, std::map<std::string, std::string> metadata,
                   std::vector<RecordingAttachment> attachments)
    : dir_(std::move(dir)), metadata_(std::move(metadata)), attachments_(std::move(attachments)) {}

Recorder::~Recorder() { stop(); }

bool Recorder::start() {
  stop();
  std::error_code err;
  std::filesystem::create_directories(dir_, err);

  const auto path = new_file(dir_);
  const std::string path_text = path.string();
  foxglove::McapWriterOptions options = {};
  options.path = path_text;
  auto writer = foxglove::McapWriter::create(options);
  if (!writer.has_value()) {
    spdlog::error("can't record to {}: {}", path_text, foxglove::strerror(writer.error()));
    return false;
  }
  writer_.emplace(std::move(writer.value()));
  path_ = path;

  const std::vector<std::pair<std::string, std::string>> metadata(metadata_.begin(), metadata_.end());
  writer_->writeMetadata("ksu_daq", metadata.begin(), metadata.end());
  const uint64_t now = now_ns();
  for (const auto& a : attachments_) {
    foxglove::Attachment attachment;
    attachment.log_time = now;
    attachment.create_time = now;
    attachment.name = a.name;
    attachment.media_type = a.media_type;
    attachment.data = reinterpret_cast<const std::byte*>(a.data.data());
    attachment.data_len = a.data.size();
    writer_->attach(attachment);
  }
  spdlog::info("recording to {}", path_text);
  return true;
}

void Recorder::stop() {
  if (!writer_) {
    return;
  }
  // Writes the summary and footer: the file is complete
  if (const auto err = writer_->close(); err != foxglove::FoxgloveError::Ok) {
    spdlog::error("closing {}: {}", path_.string(), foxglove::strerror(err));
  } else {
    spdlog::info("closed {} ({} bytes)", path_.string(), bytes());
  }
  writer_.reset();
}

void Recorder::flush() {
  if (writer_) {
    writer_->flush();
  }
}

uint64_t Recorder::bytes() const {
  std::error_code err;
  const auto size = std::filesystem::file_size(path_, err);
  return err ? 0 : size;
}

}  // namespace ksu_daq::logging
