#pragma once

#include <cstdint>
#include <string>

namespace ksu_daq::comms {

// Feeds time samples to chrony through a SOCK reference clock, e.g. in chrony.conf
//   refclock SOCK /run/ksu_daq/chrony.sock refid GPS
// Each sample says how far the system clock was from the true time at one moment. Sending
// never blocks; while chrony isn't listening, samples are dropped.
class ChronySock {
 public:
  explicit ChronySock(std::string path);
  ~ChronySock();

  ChronySock(const ChronySock&) = delete;
  ChronySock& operator=(const ChronySock&) = delete;

  // system_ns: the system clock (CLOCK_REALTIME) at the moment; true_ns: the true time then
  bool send(uint64_t system_ns, uint64_t true_ns);

 private:
  std::string path_;
  int fd_ = -1;
  bool warned_ = false;
};

}  // namespace ksu_daq::comms
