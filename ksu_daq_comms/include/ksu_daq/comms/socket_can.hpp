#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

namespace ksu_daq::comms {

// One classic CAN frame as received.
struct CanFrame {
  uint32_t id = 0;        // 11 or 29 bits, flags stripped
  bool extended = false;  // 29-bit identifier
  uint8_t len = 0;
  std::array<uint8_t, 8> data{};
  uint64_t rx_time_ns = 0;  // kernel receive time, CLOCK_REALTIME
};

struct SocketCanStats {
  uint64_t frames = 0;        // data frames handed to the handler
  uint64_t kernel_drops = 0;  // frames the socket queue dropped (SO_RXQ_OVFL)
  uint64_t reopens = 0;       // times the interface went away and came back
};

// Reads one SocketCAN interface on its own thread and calls the handler there for every
// data frame (RTR and error frames are skipped). The interface may be missing or down at
// start, or vanish later (a USB adapter unplugged): the reader keeps retrying until stopped.
class SocketCanReader {
 public:
  using Handler = std::function<void(const CanFrame&)>;

  SocketCanReader(std::string interface, Handler handler);
  ~SocketCanReader();  // stops and joins

  SocketCanReader(const SocketCanReader&) = delete;
  SocketCanReader& operator=(const SocketCanReader&) = delete;

  void start();
  void stop();

  const std::string& interface() const { return interface_; }
  SocketCanStats stats() const;

 private:
  void run(std::stop_token stop);
  int open_socket() const;
  bool read_batch(int fd);

  std::string interface_;
  Handler handler_;
  std::jthread thread_;

  std::atomic<uint64_t> frames_{0};
  std::atomic<uint64_t> kernel_drops_{0};
  std::atomic<uint64_t> reopens_{0};
  uint32_t last_overflow_ = 0;  // the open socket's drop count so far; reader thread only
};

}  // namespace ksu_daq::comms
