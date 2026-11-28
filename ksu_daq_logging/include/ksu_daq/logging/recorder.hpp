#pragma once

#include <foxglove/mcap.hpp>

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace ksu_daq::logging {

struct RecordingAttachment {
  std::string name;
  std::string media_type;
  std::string_view data;  // must outlive the Recorder
};

// The current MCAP file. Every channel on the default Foxglove context goes to it while it is
// open; opening a new one re-advertises them. Not thread-safe: the logger thread owns it.
class Recorder {
 public:
  Recorder(std::filesystem::path dir, std::map<std::string, std::string> metadata,
           std::vector<RecordingAttachment> attachments);
  ~Recorder();

  // Opens a new file named for the local time (the Python logger's MM_DD_YYYY_HH_MM_SS.mcap);
  // false, with the reason logged, if it can't
  bool start();
  void stop();
  bool recording() const { return writer_.has_value(); }

  // Finishes the current chunk, so a power cut loses at most what came after
  void flush();

  const std::filesystem::path& path() const { return path_; }
  uint64_t bytes() const;

 private:
  std::filesystem::path dir_;
  std::map<std::string, std::string> metadata_;
  std::vector<RecordingAttachment> attachments_;
  std::optional<foxglove::McapWriter> writer_;
  std::filesystem::path path_;
};

}  // namespace ksu_daq::logging
