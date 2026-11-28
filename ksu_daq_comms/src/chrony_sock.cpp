#include "ksu_daq/comms/chrony_sock.hpp"

#include <spdlog/spdlog.h>

#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace ksu_daq::comms {

namespace {

// chrony's refclock_sock.c
constexpr int kSockMagic = 0x534f434b;
struct SockSample {
  timeval tv;     // system time of the measurement
  double offset;  // true time - system time, seconds
  int pulse;      // nonzero for a PPS pulse
  int leap;       // 0 normal, 1 insert, 2 delete a leap second
  int pad;
  int magic;
};

}  // namespace

ChronySock::ChronySock(std::string path) : path_(std::move(path)) {
  fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
}

ChronySock::~ChronySock() {
  if (fd_ >= 0) {
    close(fd_);
  }
}

bool ChronySock::send(uint64_t system_ns, uint64_t true_ns) {
  if (fd_ < 0 || path_.size() >= sizeof(sockaddr_un::sun_path)) {
    return false;
  }
  SockSample sample{};
  sample.tv.tv_sec = static_cast<time_t>(system_ns / 1'000'000'000u);
  sample.tv.tv_usec = static_cast<suseconds_t>((system_ns % 1'000'000'000u) / 1000u);
  sample.offset = (static_cast<double>(static_cast<int64_t>(true_ns - system_ns))) / 1e9;
  sample.magic = kSockMagic;

  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  std::memcpy(addr.sun_path, path_.c_str(), path_.size() + 1);
  if (sendto(fd_, &sample, sizeof(sample), 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    if (!warned_) {
      spdlog::warn("chrony isn't taking time samples on {} ({}); still trying", path_, std::strerror(errno));
      warned_ = true;
    }
    return false;
  }
  if (warned_) {
    spdlog::info("chrony is taking time samples on {}", path_);
    warned_ = false;
  }
  return true;
}

}  // namespace ksu_daq::comms
